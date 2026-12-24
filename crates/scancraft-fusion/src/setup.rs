//! Removal of a recorded scanning setup (table, board, marker blocks, fixtures) from a pass.
//!
//! A setup is recorded once as a point cloud with normals. A later pass tracked against the same
//! marker map lies in the same frame, off by a small error. [`remove_setup`] flags the pass points
//! that lie on the setup's surface, so a Clean step can delete them in one step:
//!
//! 1. **Fine placement.** A small rigid correction (at most [`SetupConfig::max_correction_mm`]
//!    and [`SetupConfig::max_correction_deg`], otherwise the removal is refused with the reason)
//!    is fitted from the pass points that lie on the setup: trimmed point-to-plane ICP against
//!    the setup cloud. Matches must face the same way as the setup surface they lie on, and
//!    matches far off the surface are trimmed out, so the part cannot pull the correction even
//!    when the pass sees only a fifth of the setup.
//! 2. **Which points are setup.** A pass point is setup when it lies near the setup's surface
//!    measured **along that surface's normal**, within a limit that follows the measured noise,
//!    and faces the same way. Side walls (normal well away from the table's) and undersides
//!    (facing down) therefore stay, and so does a thin plate's top a few millimetres above the
//!    table.
//! 3. **Where the setup was not seen** when it was recorded (behind a fixture, under a block
//!    that has since moved) there is no surface to lie on: nothing is removed there.
//! 4. **Crumbs.** Loose leftover pieces of setup (under [`SetupConfig::crumb_max_points`]
//!    points, no larger kept piece within [`SetupConfig::crumb_part_gap_mm`], close to the setup
//!    surface) are flagged separately in [`SetupRemoval::crumb`].
//!
//! Refusals (wrong setup, an offset beyond the limits, too little of the setup visible) flag
//! nothing. Missing or placeholder normals degrade the facing test and the along-normal measure
//! to plain distance; empty, NaN or duplicate input never panics.

use crate::cluster::{cell_components, usable, voxel_key};
use glam::{Quat, Vec3};
use rayon::prelude::*;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};

/// The small rigid correction [`remove_setup`] found: it maps pass points into the setup's frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SetupCorrection {
    /// Rotation mapping pass points into the setup's frame.
    pub rotation: Quat,
    /// Translation mapping pass points into the setup's frame: `rotation * p + translation`.
    pub translation: Vec3,
}

impl SetupCorrection {
    /// The rotation's angle in degrees.
    pub fn angle_deg(&self) -> f32 {
        angle_deg(self.rotation)
    }

    /// Where a pass point lies in the setup's frame.
    pub fn apply(&self, p: Vec3) -> Vec3 {
        self.rotation * p + self.translation
    }

    /// Where a pass direction lies in the setup's frame (translation does not affect it).
    pub fn apply_direction(&self, v: Vec3) -> Vec3 {
        self.rotation * v
    }

    /// Displacement of the correction at `pivot`, rather than at the frame origin.
    pub fn displacement_at(&self, pivot: Vec3) -> Vec3 {
        self.apply(pivot) - pivot
    }
}

/// Angle of a rotation in degrees. Normalising and using the vector part in f64 keeps small
/// angles accurate; `2*acos(w)` in f32 rounds every sufficiently small rotation to zero.
fn angle_deg(q: Quat) -> f32 {
    let norm = (q.x as f64).hypot(q.y as f64).hypot(q.z as f64).hypot(q.w as f64);
    if norm == 0.0 || !norm.is_finite() {
        return f32::NAN;
    }
    let x = q.x as f64 / norm;
    let y = q.y as f64 / norm;
    let z = q.z as f64 / norm;
    let vector = (x * x + y * y + z * z).sqrt().clamp(0.0, 1.0);
    (2.0 * vector.asin().to_degrees()) as f32
}

/// Tunables of [`remove_setup`].
#[derive(Debug, Clone, PartialEq)]
pub struct SetupConfig {
    /// First correspondence gate of the fine placement (mm). Must cover the expected offset and
    /// noise, but stay below the gap of any part face parallel to the setup (a plate's top), so
    /// the part cannot match the setup at all.
    pub coarse_gate_mm: f32,
    /// Correspondence gate once the fit is close (mm).
    pub fine_gate_mm: f32,
    /// Gate of the diagnostic probe that runs when the fit finds too little (mm). It only
    /// chooses the refusal reason.
    pub probe_gate_mm: f32,
    /// Most ICP iterations of the fine placement.
    pub icp_iterations: usize,
    /// Voxel cell (mm) subsampling the pass for the fit.
    pub fit_sample_mm: f32,
    /// Most pass points the fit uses.
    pub fit_max_points: usize,
    /// Fewer matching points than this refuse the removal.
    pub min_correspondences: usize,
    /// A correction beyond this translation (mm), measured at the matched pivot, refuses.
    /// The raw frame-origin translation would include the lever arm of a small rotation.
    pub max_correction_mm: f32,
    /// A correction beyond this rotation (degrees) refuses.
    pub max_correction_deg: f32,
    /// Share of the best-matching residuals used for the final correspondence count. This does
    /// not set the noise scale; the robust scale is measured over all matches.
    pub trim_share: f32,
    /// Matches this many robust sigmas off the fit are dropped from it.
    pub trim_sigma: f32,
    /// ...but the trim never gets tighter than this (mm). Small: the trim must follow the
    /// measured noise down, otherwise at low noise a part face a fraction of a millimetre off
    /// the setup survives it and pulls the correction.
    pub min_trim_mm: f32,
    /// Measured noise above this (mm) refuses: the pass does not lie on the setup.
    pub max_noise_mm: f32,
    /// The removal limit is this many measured sigmas...
    pub limit_sigma: f32,
    /// ...clamped to this range (mm). The upper end stays below a thin plate's top.
    pub min_limit_mm: f32,
    pub max_limit_mm: f32,
    /// Extra search radius beyond the limit (mm); also the most a match may sit to the side of
    /// the setup normal it is measured on. Follows the cloud's sampling pitch.
    pub search_slack_mm: f32,
    /// Radius (mm) of the local plane fitted to the setup around a match for the fine
    /// placement. Several times the sampling pitch, so the plane averages the setup cloud's own
    /// noise out.
    pub plane_fit_mm: f32,
    /// Radius (mm) of the local plane fit used to classify points. Small, so a part face a few
    /// millimetres above the setup (a thin plate's top) is not pulled onto the setup's plane.
    pub class_plane_mm: f32,
    /// Facing test: a point is setup only where its normal agrees with the setup normal it lies
    /// on by at least this cosine. Negative disables the test.
    pub facing_cos_min: f32,
    /// Crumb rule: kept pieces under this many points, with no larger kept piece within
    /// [`SetupConfig::crumb_part_gap_mm`] and within [`SetupConfig::crumb_setup_mm`] of the setup
    /// surface, are flagged as crumbs. 0 disables the rule.
    pub crumb_max_points: usize,
    /// No larger kept piece within this distance (mm) of a crumb.
    pub crumb_part_gap_mm: f32,
    /// A crumb lies within this distance (mm) of the setup surface.
    pub crumb_setup_mm: f32,
    /// Voxel cell (mm) of the crumb pieces.
    pub crumb_voxel_mm: f32,
    /// Wrong-setup check: this share of the setup's feature points (away from its dominant
    /// plane) must be covered by removed pass points, or the removal is refused. 0 disables.
    pub min_feature_coverage: f32,
    /// A setup point this far (mm) from the setup's dominant plane counts as a feature.
    pub feature_plane_mm: f32,
    /// Fewer feature points than this skip the wrong-setup check.
    pub min_feature_points: usize,
    /// Observability: a correction direction is held when the noise over the square root of its
    /// eigenvalue of the scaled normal matrix is at most this (mm, in the scaled space where
    /// rotation lever arms are multiplied by the seen area's size). Directions the data do not
    /// hold are left at zero instead of following noise.
    pub held_std_mm: f32,
}

impl Default for SetupConfig {
    fn default() -> Self {
        Self {
            coarse_gate_mm: 2.5,
            fine_gate_mm: 1.2,
            probe_gate_mm: 8.0,
            icp_iterations: 40,
            fit_sample_mm: 0.5,
            fit_max_points: 20000,
            min_correspondences: 200,
            max_correction_mm: 1.5,
            max_correction_deg: 0.5,
            trim_share: 0.4,
            trim_sigma: 3.0,
            min_trim_mm: 0.05,
            max_noise_mm: 0.8,
            limit_sigma: 4.0,
            min_limit_mm: 0.2,
            max_limit_mm: 1.0,
            search_slack_mm: 1.0,
            plane_fit_mm: 3.0,
            class_plane_mm: 1.5,
            facing_cos_min: 0.5,
            crumb_max_points: 30,
            crumb_part_gap_mm: 3.0,
            crumb_setup_mm: 1.5,
            crumb_voxel_mm: 1.5,
            min_feature_coverage: 0.10,
            feature_plane_mm: 2.0,
            min_feature_points: 500,
            held_std_mm: 0.02,
        }
    }
}

/// Counts of a [`remove_setup`] run.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SetupCounts {
    /// Points of the pass.
    pub pass_points: usize,
    /// Pass points that are finite and near the origin (the rest are never flagged).
    pub usable_pass_points: usize,
    /// Points of the setup cloud.
    pub setup_points: usize,
    /// Matches the fine placement ended with.
    pub correspondences: usize,
    /// Matches inside the final robust residual threshold (the reported correspondence subset,
    /// not necessarily the exact weighted set of the last solved iteration).
    pub fit_inliers: usize,
    /// Points flagged as setup ([`SetupRemoval::setup`]).
    pub removed: usize,
    /// Points flagged as crumbs ([`SetupRemoval::crumb`]).
    pub crumbs: usize,
    /// Points with no flag. Filled on every return, including refusals and cancellation.
    pub kept: usize,
    /// Whether the classification used the facing test (both clouds had usable normals).
    pub facing_test_used: bool,
    /// Whether the wrong-setup feature check ran; `false` means it was not possible, not passed.
    pub setup_check_done: bool,
}

/// Which correction directions the seen setup data hold, from the eigenvalues of the scaled
/// 6x6 normal matrix of the point-to-plane fit (rotation lever arms scaled by [`Observability::scale_mm`],
/// the RMS distance of the matched points from the pivot, so rotation and translation directions
/// are comparable). A direction is held when the measured noise over the square root of its
/// eigenvalue is at most [`SetupConfig::held_std_mm`]; unheld directions are left at zero
/// instead of following noise (a pass that sees only a flat table cannot measure a shift along
/// the table or a turn about its normal, and must not pretend to).
#[derive(Debug, Clone, PartialEq)]
pub struct Observability {
    /// The point the linearised rotation is taken about (the matched points' centroid).
    pub pivot: Vec3,
    /// RMS distance of the matched points from the pivot (mm); rotation directions are scaled
    /// by this to compare them with translation directions.
    pub scale_mm: f32,
    /// Held unit directions in the scaled space (first three components: rotation about x, y, z
    /// multiplied by `scale_mm`; last three: translation x, y, z in mm). An update projected onto
    /// these keeps only what the data hold.
    pub held: Vec<[f32; 6]>,
    /// Expected error of the correction per axis from the noise: rotation about x, y, z in
    /// degrees, translation x, y, z in mm (marginal, from the diagonal of the scaled covariance).
    pub axis_std: [f32; 6],
    /// Displacement of the correction at the pivot after projection onto the held directions.
    pub held_displacement_mm: f32,
    /// Rotation of the correction after projection onto the held directions, in degrees.
    pub held_rotation_deg: f32,
}

/// What [`remove_setup`] decided for every pass point.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SetupRemoval {
    /// Main flag per pass point: the point lies on the recorded setup surface.
    pub setup: Vec<bool>,
    /// Separate flag per pass point: a loose crumb of setup (a small kept piece near the setup
    /// surface with no larger kept piece near it).
    pub crumb: Vec<bool>,
    /// The small rigid correction found, mapping pass points into the setup's frame. `None`
    /// when the removal was refused or cancelled.
    pub correction: Option<SetupCorrection>,
    /// Plain reason when the removal was refused; nothing is flagged then.
    pub refused: Option<String>,
    /// The cancellation flag was set; nothing is flagged.
    pub cancelled: bool,
    /// Counts of the run.
    pub counts: SetupCounts,
    /// Measured noise of the pass against the setup surface (mm); 0 when the fit did not run.
    pub noise_mm: f32,
    /// The removal limit that follows the measured noise (mm); 0 when the fit did not run.
    pub limit_mm: f32,
    /// Which correction directions the seen data hold; `None` when the fit did not run.
    pub observability: Option<Observability>,
}

impl SetupRemoval {
    /// Whether a point is removed by either flag.
    pub fn removed(&self, i: usize) -> bool {
        self.setup[i] || self.crumb[i]
    }
}

/// Why a fine placement stopped.
enum FitError {
    Cancelled,
    Refused(String),
}

/// Uniform grid over a cloud for radius queries. Owns a copy of the usable points.
///
/// CSR layout: points are stored grouped by cell (each cell's points contiguous, in insertion
/// order) and the occupied cells in a sorted key array with start offsets. A radius query then
/// reads near-sequential memory instead of chasing random indices through a HashMap of Vecs -
/// at a million points that random access cost more than the whole fit (measured: the
/// classification of 1M points went from 16 s to 4 s). The SEQUENCE of points a query visits is
/// unchanged (same cell loop order, same per-cell order), so every result is bit-identical.
struct Grid {
    cell: f32,
    pts: Vec<Vec3>,
    /// Index of each grid point in the slice it was built from.
    src: Vec<u32>,
    /// Occupied cell keys, sorted; `starts[k]..starts[k+1]` is the point range of `keys[k]`.
    keys: Vec<[i32; 3]>,
    starts: Vec<u32>,
}

impl Grid {
    /// Grid over `points` (unusable points are skipped), cell `cell` mm.
    fn build(points: &[Vec3], cell: f32) -> Grid {
        Self::build_over(points, &(0..points.len() as u32).collect::<Vec<u32>>(), cell)
    }

    /// Grid over the given indices of `points`.
    fn build_over(points: &[Vec3], indices: &[u32], cell: f32) -> Grid {
        // Pass 1: count the usable points per cell.
        let mut counts: HashMap<[i32; 3], u32> = HashMap::new();
        let mut total = 0u32;
        for &i in indices {
            let p = points[i as usize];
            if !usable(p) {
                continue;
            }
            *counts.entry(voxel_key(p, cell)).or_default() += 1;
            total += 1;
        }
        // Sorted keys and start offsets (CSR).
        let mut keys: Vec<[i32; 3]> = counts.keys().copied().collect();
        keys.sort();
        let mut starts = Vec::with_capacity(keys.len() + 1);
        let mut acc = 0u32;
        for k in &keys {
            starts.push(acc);
            acc += counts[k];
        }
        starts.push(acc);
        // Pass 2: place the points, each cell's points in insertion order.
        let mut pts = Vec::with_capacity(total as usize);
        let mut src = Vec::with_capacity(total as usize);
        pts.resize(total as usize, Vec3::ZERO);
        src.resize(total as usize, 0);
        let mut cursor = starts[..keys.len()].to_vec();
        let mut slot: HashMap<[i32; 3], usize> = keys
            .iter()
            .enumerate()
            .map(|(k, key)| (*key, k))
            .collect();
        for &i in indices {
            let p = points[i as usize];
            if !usable(p) {
                continue;
            }
            let key = voxel_key(p, cell);
            let k = slot[&key];
            let at = cursor[k] as usize;
            cursor[k] += 1;
            pts[at] = p;
            src[at] = i;
        }
        let _ = &mut slot;
        Grid { cell, pts, src, keys, starts }
    }

    /// The point range of the cell `key`, when the cell is occupied.
    fn cell_range(&self, key: &[i32; 3]) -> Option<(u32, u32)> {
        let k = self.keys.binary_search(key).ok()?;
        Some((self.starts[k], self.starts[k + 1]))
    }

    fn is_empty(&self) -> bool {
        self.pts.is_empty()
    }

    /// Call `f` with (grid position, point) of every point within `radius` of `p`.
    fn for_each_within(&self, p: Vec3, radius: f32, mut f: impl FnMut(u32, Vec3)) {
        let reach = (radius / self.cell).ceil() as i32;
        let base = voxel_key(p, self.cell);
        let r2 = radius * radius;
        let cell = self.cell;
        // A cell whose box lies entirely beyond `radius` cannot hold a point within it; skipping
        // it is exact (no visited cell changes order, no point is dropped). At a million points
        // most of the 27 visited cells are corner cells mostly out of range - skipping them cut
        // the query visits by more than half (measured).
        let pa = [p.x, p.y, p.z];
        let ba = [base[0] as f32 * cell, base[1] as f32 * cell, base[2] as f32 * cell];
        for dx in -reach..=reach {
            for dy in -reach..=reach {
                for dz in -reach..=reach {
                    let d = [dx, dy, dz];
                    let mut min2 = 0f32;
                    for ax in 0..3 {
                        let lo = ba[ax] + d[ax] as f32 * cell;
                        let hi = lo + cell;
                        let dist = if pa[ax] < lo {
                            lo - pa[ax]
                        } else if pa[ax] > hi {
                            pa[ax] - hi
                        } else {
                            0.0
                        };
                        min2 += dist * dist;
                    }
                    if min2 > r2 {
                        continue;
                    }
                    let key = [
                        base[0].saturating_add(dx),
                        base[1].saturating_add(dy),
                        base[2].saturating_add(dz),
                    ];
                    if let Some((a, b)) = self.cell_range(&key) {
                        for i in a..b {
                            let q = self.pts[i as usize];
                            if q.distance_squared(p) <= r2 {
                                f(i, q);
                            }
                        }
                    }
                }
            }
        }
    }

    /// Whether any point lies within `radius` of `p`.
    fn any_within(&self, p: Vec3, radius: f32) -> bool {
        let mut found = false;
        self.for_each_within(p, radius, |_, _| found = true);
        found
    }
}

/// A local plane fitted to the setup points around `q`: centroid and unit normal (smallest
/// principal axis). `None` when there are too few neighbours or the patch is not sheet-like.
fn local_plane(grid: &Grid, ctx: &Ctx, q: Vec3, radius: f32, orient: Option<Vec3>) -> Option<(Vec3, Vec3)> {
    // The neighbourhood points go into a reused thread-local buffer: a fresh Vec per call cost
    // more than the fit itself at a million points (measured). The math is unchanged: same f32
    // sum in grid order, same f64 covariance over the same points in the same order.
    thread_local! {
        static BUF: std::cell::RefCell<Vec<Vec3>> = const { std::cell::RefCell::new(Vec::new()) };
    }
    let mut sum = Vec3::ZERO;
    let mut n = 0usize;
    BUF.with(|buf| {
        let mut pts = buf.borrow_mut();
        pts.clear();
        grid.for_each_within(q, radius, |_, p| {
            sum += p;
            pts.push(p);
            n += 1;
        });
        local_plane_fit(&pts, n, sum, grid, ctx, q, orient)
    })
}

fn local_plane_fit(
    pts: &[Vec3],
    n: usize,
    sum: Vec3,
    grid: &Grid,
    ctx: &Ctx,
    q: Vec3,
    orient: Option<Vec3>,
) -> Option<(Vec3, Vec3)> {
    // Few neighbours make the fitted plane follow the noise instead of the surface (at the
    // cloud's border a 3 mm disc can hold 3 points); fall back to the point then.
    if n < 10 {
        return None;
    }
    let c = sum / n as f32;
    // Only the six unique entries are accumulated and the matrix mirrored: d[i]*d[j] is
    // commutative in IEEE and both triangles accumulated in the same point order, so the values
    // are bit-identical to the full 3x3 loop, at a third of the work (measured: the
    // classification of 1M points lost ~2 s to this loop).
    let mut cov = [[0f64; 3]; 3];
    for p in pts {
        let d = *p - c;
        let dx = d.x as f64;
        let dy = d.y as f64;
        let dz = d.z as f64;
        cov[0][0] += dx * dx;
        cov[0][1] += dx * dy;
        cov[0][2] += dx * dz;
        cov[1][1] += dy * dy;
        cov[1][2] += dy * dz;
        cov[2][2] += dz * dz;
    }
    cov[1][0] = cov[0][1];
    cov[2][0] = cov[0][2];
    cov[2][1] = cov[1][2];
    let m = cov.map(|row| row.map(|v| v / n as f64));
    let values = symmetric_eigenvalues(m);
    // Sheet-like: the smallest spread clearly below the middle one (an edge or corner
    // neighbourhood is not a plane and must not be fitted as one).
    if values[2].sqrt() > 0.35 * values[1].sqrt() + 1e-6 {
        return None;
    }
    let normal = eigenvector(m, values[2]);
    // Orient the normal like the setup normal at the nearest point, when there is one. The
    // caller usually already holds the normal at `q` itself, which is what the nearest-point
    // query would return (distance 0 wins); only when that normal is unusable does the query
    // run (a neighbour's normal can then orient the plane).
    let n = match orient {
        Some(nq) => {
            if normal.dot(nq) < 0.0 { -normal } else { normal }
        }
        None if ctx.setup_normals.is_none() => normal,
        None => match nearest_normal(grid, ctx, q) {
            Some(nq) => {
                if normal.dot(nq) < 0.0 { -normal } else { normal }
            }
            None => normal,
        },
    };
    Some((c, n))
}

/// The setup normal of the grid point nearest to `q`.
fn nearest_normal(grid: &Grid, ctx: &Ctx, q: Vec3) -> Option<Vec3> {
    let mut best: Option<(f32, Vec3)> = None;
    grid.for_each_within(q, grid.cell * 2.0, |i, p| {
        let d2 = p.distance_squared(q);
        if best.map(|(b, _)| d2 < b).unwrap_or(true) {
            let oi = grid.src[i as usize];
            if let Some(nq) = ctx.setup_normal(oi) {
                best = Some((d2, nq));
            }
        }
    });
    best.map(|(_, n)| n)
}

/// A finite normal of roughly unit length.
fn valid_normal(n: Vec3) -> bool {
    n.is_finite() && n.length_squared() >= 0.25 && n.length_squared() <= 4.0
}

/// Normals are usable when the slice matches the cloud, most entries are valid, and they are not
/// all one placeholder value (project-loaded clouds carry `[0, 0, 1]` for every point).
fn usable_normals(normals: Option<&[Vec3]>, n: usize) -> Option<&[Vec3]> {
    let ns = normals?;
    if ns.len() != n || n == 0 {
        return None;
    }
    let first = ns[0];
    let mut valid = 0usize;
    let mut all_same = true;
    let mut placeholders = 0usize;
    for v in ns {
        if valid_normal(*v) {
            valid += 1;
        }
        if *v != first {
            all_same = false;
        }
        if *v == Vec3::ZERO || *v == Vec3::Z {
            placeholders += 1;
        }
    }
    // As in the app, nearly-all placeholder normals are no normals, even when one entry
    // differs. Treating that cloud as measured normals invents facing constraints.
    if valid * 2 < n || all_same || placeholders * 20 >= n * 19 {
        None
    } else {
        Some(ns)
    }
}

/// Indices of a voxel subsample of `indices`, in input order, at most `cap` (by stride).
fn voxel_subsample(points: &[Vec3], indices: &[u32], cell: f32, cap: usize) -> Vec<u32> {
    // One point per voxel, chosen by a hash of its index rather than by render order: the first
    // point in render order comes from the earliest view and carries that view's systematic
    // displacement, which biased the fit (measured: 2 mm first-per-voxel subsample converged
    // 0.15 mm off; a 0.5 mm subsample - effectively no selection - converges to 0.008 mm).
    let mut best: HashMap<[i32; 3], (u64, u32)> = HashMap::new();
    for &i in indices {
        let p = points[i as usize];
        if !usable(p) {
            continue;
        }
        let key = voxel_key(p, cell);
        let h = hash_u64(i as u64);
        match best.get(&key) {
            Some(&(bh, _)) if bh <= h => {}
            _ => {
                best.insert(key, (h, i));
            }
        }
    }
    let mut out: Vec<u32> = best.into_values().map(|(_, i)| i).collect();
    out.sort_unstable();
    if cap > 0 && out.len() > cap {
        let step = out.len() / cap + 1;
        out = out.into_iter().step_by(step).collect();
    }
    out
}

/// Deterministic hash (splitmix64) for order-independent picks.
fn hash_u64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E3779B97F4A7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D049BB133111EB);
    x ^ (x >> 31)
}

/// Every `step`-th element, keeping the first.
fn stride<T: Copy>(v: &[T], cap: usize) -> Vec<T> {
    if cap == 0 || v.len() <= cap {
        return v.to_vec();
    }
    let step = v.len() / cap + 1;
    v.iter().copied().step_by(step).collect()
}

/// Median of a slice (lower middle for even lengths).
fn median(v: &mut [f32]) -> f32 {
    v.sort_by(f32::total_cmp);
    v[v.len() / 2]
}

/// One match of a pass point to a setup point, in the setup's frame.
#[derive(Clone, Copy)]
struct Match {
    /// Corrected pass point.
    pc: Vec3,
    /// Setup point.
    q: Vec3,
    /// Setup normal at `q` (zero when the setup has no usable normals).
    nq: Vec3,
    /// Residual of the current transform: along the mean of the two normals (point-to-plane)
    /// or the distance.
    r: f32,
}

/// The matching context: setup cloud, grids and normals.
struct Ctx<'a> {
    points: &'a [Vec3],
    setup_points: &'a [Vec3],
    pass_normals: Option<&'a [Vec3]>,
    setup_normals: Option<&'a [Vec3]>,
    facing_cos_min: f32,
    plane_fit_mm: f32,
    class_plane_mm: f32,
}

impl<'a> Ctx<'a> {
    /// The pass point's normal, when usable.
    fn pass_normal(&self, i: usize) -> Option<Vec3> {
        let n = self.pass_normals?[i];
        if valid_normal(n) {
            Some(n)
        } else {
            None
        }
    }

    /// The setup normal at original index `i`, when usable.
    fn setup_normal(&self, i: u32) -> Option<Vec3> {
        let n = self.setup_normals?[i as usize];
        if valid_normal(n) {
            Some(n)
        } else {
            None
        }
    }

    /// The setup surface a corrected pass point lies on: facing-compatible candidates within
    /// `radius`; the distance is measured **along the local plane fitted to the setup** around
    /// the candidate (its centroid and normal), which averages the setup cloud's own noise out.
    /// Among the candidates the smallest along-normal distance wins. Without setup normals this
    /// degrades to the nearest point's distance.
    fn match_on(
        &self,
        grid: &Grid,
        planes: &[Option<(Vec3, Vec3)>],
        pc: Vec3,
        n_p: Option<Vec3>,
        radius: f32,
        tang_cap: f32,
    ) -> Option<f32> {
        // Candidates nearest first; the first facing-compatible one whose local plane is within
        // reach decides. Looking at further candidates only makes a part face above the setup
        // match the setup's plane from further away.
        let mut cands: Vec<(f32, Vec3, u32)> = Vec::new();
        nearest_candidates(grid, pc, radius, 8, &mut cands);
        for (_, q, oi) in cands.into_iter() {
            // No recorded normal at this setup point means no recorded facing direction. Use
            // plain distance: a PCA normal's arbitrary sign must not reject the candidate.
            let Some(own) = self.setup_normal(oi) else {
                return Some((pc - q).length());
            };
            // The plane around q is precomputed under q's own index (see classify): the fit is
            // a pure function of the grid and q, so the lookup returns exactly what the inline
            // fit returned. Measured against a lazy per-thread cache: the precompute won
            // (6.3-7.6 s vs 9-10.5 s for 1M vs 1M) - the per-candidate HashMap lookups cost
            // more than the planes never looked up.
            let (c, nq) = match planes[oi as usize] {
                Some((c, n)) if (c - q).length() <= 0.5 * self.class_plane_mm && n.dot(own) > 0.7 => (c, n),
                _ => (q, own),
            };
            if let Some(np) = n_p {
                if np.dot(nq) < self.facing_cos_min {
                    continue;
                }
            }
            let d = pc - c;
            let a = d.dot(nq);
            if (d - nq * a).length() > tang_cap {
                continue;
            }
            return Some(a.abs());
        }
        None
    }

    /// The setup surface point a corrected pass point lies on, for the fit: among
    /// facing-compatible candidates within `gate`, the one with the smallest distance
    /// **along its own normal** (to its local plane when the neighbourhood is sheet-like).
    /// Nearest-by-euclidean-distance instead prefers whichever noisy point happens to sit
    /// highest, which biases the fit towards the setup cloud's noise; the along-normal measure
    /// is symmetric between the two clouds.
    fn match_surface(
        &self,
        grid: &Grid,
        plane_grid: &Grid,
        plane_cache: &mut HashMap<u32, Option<(Vec3, Vec3)>>,
        pc: Vec3,
        n_p: Option<Vec3>,
        gate: f32,
    ) -> Option<(u32, Vec3, Vec3)> {
        // Nearest first: a far candidate is only tried when the near ones do not face the same
        // way, and looking further only risks matching a part face onto the setup from afar.
        let mut cands: Vec<(f32, Vec3, u32)> = Vec::new();
        nearest_candidates(grid, pc, gate, 12, &mut cands);
        // The NEAREST facing-compatible candidate, not the one with the smallest along-normal
        // distance: picking the minimum |residual| zeroes the residual by construction, so the
        // fit sees no signal whatever the transform (measured: median residual 0.0001 mm at
        // every iteration and ICP covering ~10 % of a 0.3 mm offset in 12 steps). The noise is
        // averaged out by the local plane fitted around the candidate, not by the selection.
        for (_, q, oi) in cands.into_iter() {
            let own = self.setup_normal(oi).unwrap_or(Vec3::ZERO);
            if own == Vec3::ZERO {
                return Some((oi, q, own));
            }
            if let Some(np) = n_p {
                if np.dot(own) < self.facing_cos_min {
                    continue;
                }
            }
            // The plane is fitted on the FULL-resolution setup cloud: on the subsampled fit
            // grid a 3 mm disc holds ~7 points, below the neighbour minimum, so the fit always
            // fell back to the raw noisy point and the residual kept the point noise (measured:
            // 0.06 mm correction error at zero offset with 0.15 mm noise, where the
            // true-correspondence floor is 0.02 mm).
            // The local plane around a setup point does not depend on the transform, so it is
            // computed once per setup point and cached across the iterations (the PCA fit is
            // the most expensive part of a match). Measured against precomputing every fit-grid
            // point's plane up front: the precompute fits planes the fit never looks at (only a
            // fraction of the grid is ever matched) and cost more than it saved.
            let plane = plane_cache
                .entry(oi)
                .or_insert_with(|| local_plane(plane_grid, self, q, self.plane_fit_mm, Some(own)));
            let (c, nq) = match plane {
                Some((c, n)) if n.dot(own) > 0.7 => (*c, *n),
                _ => (q, own),
            };
            return Some((oi, c, nq));
        }
        None
    }
}


/// The `k` nearest candidates within `radius`, in the order a stable sort by squared distance
/// would give them (ties keep the visitation order). Bounded insertion into a fixed array
/// instead of collecting and sorting every point in the radius: at a million points the full
/// sort cost more than the fit itself, and the Vec insert/memmove per candidate cost more than
/// the shift loop here (measured). The order is exactly the stable-sort order, so every result
/// is bit-identical to the Vec version.
fn nearest_candidates(
    grid: &Grid,
    pc: Vec3,
    radius: f32,
    k: usize,
    out: &mut Vec<(f32, Vec3, u32)>,
) {
    out.clear();
    // Fixed-capacity insertion list on the stack; k <= 12 at every call site.
    debug_assert!(k <= 16);
    let mut buf: [(f32, Vec3, u32); 16] = [(0.0, Vec3::ZERO, 0); 16];
    let mut len = 0usize;
    grid.for_each_within(pc, radius, |i, q| {
        let d2 = q.distance_squared(pc);
        if len < k {
            // Insert after existing equals (stable order), before the first larger.
            let mut pos = len;
            while pos > 0 && buf[pos - 1].0 > d2 {
                pos -= 1;
            }
            // Shift right from pos..len.
            let mut j = len;
            while j > pos {
                buf[j] = buf[j - 1];
                j -= 1;
            }
            buf[pos] = (d2, q, grid.src[i as usize]);
            len += 1;
        } else if d2 < buf[k - 1].0 {
            let mut pos = k - 1;
            while pos > 0 && buf[pos - 1].0 > d2 {
                pos -= 1;
            }
            let mut j = k - 1;
            while j > pos {
                buf[j] = buf[j - 1];
                j -= 1;
            }
            buf[pos] = (d2, q, grid.src[i as usize]);
        }
    });
    out.extend_from_slice(&buf[..len]);
}

/// Robust center, scale and trim threshold of residuals: measured on the best `trim_share` by
/// |r|, so a minority of far-off matches (the part) cannot inflate the scale.
fn robust_scale(rs: &[f32], trim_share: f32, trim_sigma: f32, min_trim: f32) -> (f32, f32, f32) {
    let mut pairs: Vec<(f32, f32)> = rs.iter().map(|r| (r.abs(), *r)).collect();
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let head = (pairs.len() as f32 * trim_share).round() as usize;
    let head = head.clamp(1, pairs.len());
    let mut signed: Vec<f32> = pairs[..head].iter().map(|p| p.1).collect();
    let center = median(&mut signed);
    let mut dev: Vec<f32> = signed.iter().map(|r| (r - center).abs()).collect();
    let sigma = 1.4826 * median(&mut dev);
    let threshold = (trim_sigma * sigma).max(min_trim);
    (center, sigma, threshold)
}

/// Solve the linearised rigid update (rotation vector, translation) minimising the matches'
/// residuals around the current transform. Point-to-plane when `point_to_plane`, else
/// point-to-point. Unobservable directions stay at zero (Tikhonov).
/// Weighted centroid of the matched pass points: the pivot the linearised rotation is taken
/// about (see solve_update).
fn matched_pivot(matches: &[&Match], weights: &[f32]) -> Vec3 {
    let mut wsum = 0f64;
    let mut csum = Vec3::ZERO;
    for (mi, m) in matches.iter().enumerate() {
        let w = weights[mi] as f64;
        if w <= 0.0 {
            continue;
        }
        wsum += w;
        csum += m.pc * w as f32;
    }
    if wsum > 0.0 { csum / wsum as f32 } else { Vec3::ZERO }
}

fn solve_update(
    matches: &[&Match],
    weights: Option<&[f32]>,
    point_to_plane: bool,
) -> (Vec3, Vec3, [[f64; 6]; 6]) {
    // The linearised rotation is taken about the centroid of the matched pass points. About the
    // world origin the lever arms are tens of millimetres, which scales the rotation block of the
    // normal equations by ~1000 against the translation block; the tiny Tikhonov term then damps
    // the translation steps so hard that ICP crawls (measured: 12 iterations covered ~15 % of a
    // 0.3 mm offset). About the centroid the two blocks are comparable and each step is the full
    // linearised correction.
    let pivot = match weights {
        Some(ws) => matched_pivot(matches, ws),
        None => {
            let ws: Vec<f32> = vec![1.0; matches.len()];
            matched_pivot(matches, &ws)
        }
    };
    let mut ata = [[0f64; 6]; 6];
    let mut atb = [0f64; 6];
    let mut accumulate = |a: [f64; 6], b: f64, w: f64| {
        for i in 0..6 {
            atb[i] += w * a[i] * b;
            for j in 0..6 {
                ata[i][j] += w * a[i] * a[j];
            }
        }
    };
    for (mi, m) in matches.iter().enumerate() {
        let w = weights.map(|ws| ws[mi] as f64).unwrap_or(1.0);
        if w <= 0.0 {
            continue;
        }
        let d = m.q - m.pc;
        if point_to_plane {
            // residual = ((pc - pivot) x nq) . omega + nq . dt - nq . d
            let c = (m.pc - pivot).cross(m.nq);
            accumulate(
                [c.x as f64, c.y as f64, c.z as f64, m.nq.x as f64, m.nq.y as f64, m.nq.z as f64],
                m.nq.dot(d) as f64,
                w,
            );
        } else {
            // residual_k = ((pc - pivot) x e_k) . omega + dt_k - d_k
            for k in 0..3 {
                let e = [Vec3::X, Vec3::Y, Vec3::Z][k];
                let c = (m.pc - pivot).cross(e);
                let mut a = [0f64; 6];
                a[0] = c.x as f64;
                a[1] = c.y as f64;
                a[2] = c.z as f64;
                a[3 + k] = 1.0;
                accumulate(a, d[k] as f64, w);
            }
        }
    }
    let raw = ata;
    let trace: f64 = (0..6).map(|i| ata[i][i]).sum();
    let lambda = trace * 1e-9 + 1e-12;
    for i in 0..6 {
        ata[i][i] += lambda;
    }
    let step = match solve6(ata, atb) {
        Some(x) => (
            Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32),
            Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32),
        ),
        None => (Vec3::ZERO, Vec3::ZERO),
    };
    (step.0, step.1, raw)
}

/// Eigen-decomposition of a symmetric 6x6 matrix by cyclic Jacobi rotations. Returns the
/// eigenvalues and the eigenvectors as columns of `vecs` (`vecs[row][col]` = row `row` of
/// eigenvector `col`).
fn jacobi_eigen_6(mut a: [[f64; 6]; 6]) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut vecs = [[0f64; 6]; 6];
    for i in 0..6 {
        vecs[i][i] = 1.0;
    }
    for _ in 0..100 {
        let mut off = 0f64;
        for i in 0..6 {
            for j in (i + 1)..6 {
                off += a[i][j] * a[i][j];
            }
        }
        if off < 1e-20 {
            break;
        }
        for p in 0..6 {
            for q in (p + 1)..6 {
                if a[p][q].abs() < 1e-18 {
                    continue;
                }
                let theta = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
                let c = theta.cos();
                let sn = theta.sin();
                for k in 0..6 {
                    let akp = a[k][p];
                    let akq = a[k][q];
                    a[k][p] = c * akp - sn * akq;
                    a[k][q] = sn * akp + c * akq;
                }
                for k in 0..6 {
                    let apk = a[p][k];
                    let aqk = a[q][k];
                    a[p][k] = c * apk - sn * aqk;
                    a[q][k] = sn * apk + c * aqk;
                }
                for k in 0..6 {
                    let vkp = vecs[k][p];
                    let vkq = vecs[k][q];
                    vecs[k][p] = c * vkp - sn * vkq;
                    vecs[k][q] = sn * vkp + c * vkq;
                }
            }
        }
    }
    let mut values = [0f64; 6];
    for i in 0..6 {
        values[i] = a[i][i];
    }
    (values, vecs)
}

/// The observability of the correction from the normal matrix of the fit: which directions the
/// seen data hold, and the expected error per axis. `ata` is the raw (unregularised) normal
/// matrix of the linearised point-to-plane fit about `pivot`, `sigma` the measured noise (mm).
///
/// The rotation lever arms are scaled by `L`, the RMS distance of the matched points from the
/// pivot (the size of the seen area), so rotation and translation directions are comparable in
/// the scaled space. A direction is held when `sigma / sqrt(eigenvalue)` is at most
/// `cfg.held_std_mm`; the update is then projected onto the held directions, leaving what the
/// data do not hold at zero instead of following noise.
fn observability(
    ata: &[[f64; 6]; 6],
    pivot: Vec3,
    matches: &[&Match],
    weights: &[f32],
    sigma: f32,
    cfg: &SetupConfig,
) -> Observability {
    // RMS distance of the matched points from the pivot: the size of the seen area.
    let mut wsum = 0f64;
    let mut r2 = 0f64;
    for (mi, m) in matches.iter().enumerate() {
        let w = weights[mi] as f64;
        if w <= 0.0 {
            continue;
        }
        wsum += w;
        r2 += w * (m.pc - pivot).length_squared() as f64;
    }
    let scale = if wsum > 0.0 { (r2 / wsum).sqrt() as f32 } else { 1.0 };
    let scale = scale.max(1e-3);
    // Scaled normal matrix: rotation rows multiplied by 1/scale... the update vector is
    // x' = (scale * omega, dt), so the rows scale by (1/scale, 1) and M' = D^-1 M D^-1 with
    // D = diag(scale, scale, scale, 1, 1, 1).
    let mut m = [[0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            let di = if i < 3 { scale as f64 } else { 1.0 };
            let dj = if j < 3 { scale as f64 } else { 1.0 };
            m[i][j] = ata[i][j] / (di * dj);
        }
    }
    let (values, vecs) = jacobi_eigen_6(m);
    let sigma = sigma.max(1e-6) as f64;
    let mut held: Vec<[f32; 6]> = Vec::new();
    for col in 0..6 {
        let lambda = values[col].max(0.0);
        if lambda <= 0.0 {
            continue;
        }
        let std = sigma / lambda.sqrt();
        if std <= cfg.held_std_mm as f64 {
            let mut v = [0f32; 6];
            let mut norm = 0f64;
            for row in 0..6 {
                norm += vecs[row][col] * vecs[row][col];
            }
            let norm = norm.sqrt().max(1e-12);
            for row in 0..6 {
                v[row] = (vecs[row][col] / norm) as f32;
            }
            held.push(v);
        }
    }
    // Expected error per axis, marginal from the diagonal of the scaled covariance sigma^2 M'^-1.
    // Computed by solving M' x = e_k for each axis (cheap 6x6 solves).
    let mut axis_std = [0f32; 6];
    for k in 0..6 {
        let mut e = [0f64; 6];
        e[k] = 1.0;
        let mut mm = m;
        let trace: f64 = (0..6).map(|i| mm[i][i]).sum();
        for i in 0..6 {
            mm[i][i] += trace * 1e-12 + 1e-18;
        }
        if let Some(x) = solve6(mm, e) {
            let var = sigma * sigma * x[k].max(0.0);
            let std = var.sqrt() as f32;
            axis_std[k] = if k < 3 {
                // rotation axis: scaled std is scale * omega, so omega std = std / scale (rad)
                (std / scale).to_degrees()
            } else {
                std
            };
        } else {
            axis_std[k] = f32::INFINITY;
        }
    }
    Observability { pivot, scale_mm: scale, held, axis_std, held_displacement_mm: 0.0, held_rotation_deg: 0.0 }
}

/// The part of a correction the seen data hold, expressed about the observability pivot.
fn held_correction_motion(correction: &SetupCorrection, obs: &Observability) -> (f32, f32) {
    let x = correction_vector(correction, obs.pivot);
    let held = project_held(x, obs);
    let projected = correction_from_vector(held, obs.pivot);
    (
        projected.displacement_at(obs.pivot).length(),
        projected.angle_deg(),
    )
}

/// Project a linearised update (rotation vector about the pivot, translation) onto the held
/// directions of `obs`, in the scaled space. Unheld directions are left at zero.
fn project_held(x: [f64; 6], obs: &Observability) -> [f64; 6] {
    let scale = obs.scale_mm as f64;
    let mut xs = [0f64; 6];
    for i in 0..6 {
        xs[i] = if i < 3 { x[i] * scale } else { x[i] };
    }
    let mut out = [0f64; 6];
    for v in &obs.held {
        let mut dot = 0f64;
        for i in 0..6 {
            dot += v[i] as f64 * xs[i];
        }
        for i in 0..6 {
            out[i] += dot * v[i] as f64;
        }
    }
    for i in 0..6 {
        out[i] = if i < 3 { out[i] / scale } else { out[i] };
    }
    out
}

/// Solve a 6x6 system by Gaussian elimination with partial pivoting.
fn solve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let mut piv = col;
        for r in (col + 1)..6 {
            if a[r][col].abs() > a[piv][col].abs() {
                piv = r;
            }
        }
        if a[piv][col].abs() < 1e-18 {
            return None;
        }
        if piv != col {
            a.swap(piv, col);
            b.swap(piv, col);
        }
        for r in (col + 1)..6 {
            let f = a[r][col] / a[col][col];
            if f == 0.0 {
                continue;
            }
            for c in col..6 {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0f64; 6];
    for col in (0..6).rev() {
        let mut s = b[col];
        for c in (col + 1)..6 {
            s -= a[col][c] * x[c];
        }
        x[col] = s / a[col][col];
    }
    Some(x)
}

/// The outcome of a fine placement.
struct FitOutcome {
    correction: SetupCorrection,
    sigma: f32,
    correspondences: usize,
    inliers: usize,
    observability: Observability,
}

/// Trimmed ICP of the pass sample onto the setup cloud. `coarse_gate`/`fine_gate` schedule the
/// correspondence gate (the first two iterations use the coarse one).
fn fit_correction(
    ctx: &Ctx,
    fit_grid: &Grid,
    plane_grid: &Grid,
    sample: &[u32],
    cfg: &SetupConfig,
    coarse_gate: f32,
    fine_gate: f32,
    cancel: Option<&AtomicBool>,
) -> Result<FitOutcome, FitError> {
    let cancelled = |c: Option<&AtomicBool>| c.map(|c| c.load(Ordering::Relaxed)).unwrap_or(false);
    if cancelled(cancel) {
        return Err(FitError::Cancelled);
    }
    let mut rot = Quat::IDENTITY;
    let mut trans = Vec3::ZERO;
    let correction = |rot: Quat, trans: Vec3| SetupCorrection { rotation: rot, translation: trans };
    // The first two iterations use the coarse gate; from the fine gate on, the residual is
    // the point-to-plane distance to the local surface.
    let coarse_iters = 2;
    // Returns the matches of the current transform at `gate`. Each match is against the local
    // plane fitted to the setup around the nearest facing-compatible point: the plane's centroid
    // and normal average the setup cloud's own noise out, which a single point's position and
    // normal do not.
    let matches_at = |rot: Quat, trans: Vec3, gate: f32| -> Vec<Match> {
        // In sample order: each chunk matches its points in order and the chunks concatenate
        // in order, so the match list is exactly the serial one (the robust statistics and the
        // normal matrix sum over it in order - order matters for bit-identical floats).
        sample
            .par_chunks(1024)
            .map(|chunk| {
                // A plane cache per thread: the cache only avoids refitting a plane, it never
                // changes a match, so per-thread caches give the same matches as one shared
                // cache (a Mutex around a shared cache serialised every match - measured).
                let mut cache: HashMap<u32, Option<(Vec3, Vec3)>> = HashMap::new();
                let mut out = Vec::new();
                for &pi in chunk {
                    let p = ctx.points[pi as usize];
                    let pc = rot * p + trans;
                    let n_p = ctx.pass_normal(pi as usize).map(|n| correction(rot, trans).apply_direction(n));
                    let np = n_p.unwrap_or(Vec3::ZERO);
                    let Some((oi, c, nq)) = ctx.match_surface(fit_grid, plane_grid, &mut cache, pc, n_p, gate) else {
                        continue;
                    };
                    let q = ctx.setup_points[oi as usize];
                    // Point-to-plane along the SETUP surface normal only. The pass normal is used for
                    // the facing check, not for the residual direction: averaging the two normals
                    // injects the pass normal noise into every residual and biased the converged
                    // correction (measured: fixed point 0.16 mm off at 0.15 mm noise; with the setup
                    // normal alone a standalone probe converges to 0.013 mm). Without usable setup
                    // normals this degrades to the pass normal, then to the point distance.
                    let nm = if nq != Vec3::ZERO {
                        nq
                    } else {
                        np
                    };
                    let r = if nm != Vec3::ZERO { (pc - c).dot(nm) } else { (pc - q).length() };
                    out.push(Match { pc, q: c, nq: nm, r });
                }
                out
            })
            .collect::<Vec<Vec<Match>>>()
            .concat()
    };
    let too_few = |n: usize| {
        FitError::Refused(format!(
            "too little of the setup is visible in the pass ({n} matching points)"
        ))
    };
    for iter in 0..cfg.icp_iterations {
        if cancelled(cancel) {
            return Err(FitError::Cancelled);
        }
        let gate = if iter < coarse_iters { coarse_gate } else { fine_gate };
        let matches = matches_at(rot, trans, gate);
        if matches.len() < cfg.min_correspondences {
            return Err(too_few(matches.len()));
        }
        let rs: Vec<f32> = matches.iter().map(|m| m.r).collect();
        // Bulk statistics over ALL matches (median / MAD), not the best-fitting head: trimming
        // the best 40 % by |r| selects the noise-lucky subset and centers the trim near zero
        // whatever the transform, which eats the offset signal itself (measured: at a 0.3 mm
        // offset with 0.15 mm noise the trimmed center sat at -0.01 mm while the genuine
        // matches centered at +0.13..+0.19 mm, and ICP converged 0.35 mm off). The gate and the
        // facing check already exclude most part points; the trim only cuts the rest.
        let (center, sigma, _) = robust_scale(&rs, 1.0, cfg.trim_sigma, cfg.min_trim_mm);
        // Hard-trim: a part face parallel to the setup (a plate's top over the table) matches
        // the setup plane from millimetres away. Huber weights alone only downweight such
        // matches; with thousands of them they still pull the correction off. The trim
        // threshold follows the measured noise, so at low noise even a 1 mm offset is cut.
        let hard = (cfg.trim_sigma * sigma).max(cfg.min_trim_mm);
        let inliers: Vec<&Match> = matches
            .iter()
            .filter(|m| (m.r - center).abs() <= hard)
            .collect();
        if inliers.len() < cfg.min_correspondences {
            return Err(too_few(inliers.len()));
        }
        // Huber weights on the survivors, so the noisiest matches (grazing views) pull less.
        let huber = (1.5 * sigma).max(1e-4);
        let weights: Vec<f32> = inliers
            .iter()
            .map(|m| {
                let a = (m.r - center).abs();
                if a <= huber {
                    1.0
                } else {
                    huber / a
                }
            })
            .collect();
        let (omega, dt, ata) = solve_update(&inliers, Some(&weights), ctx.setup_normals.is_some());
        // The solver linearised about the matched centroid; apply the rotation about the same
        // point so the applied step is the solved step.
        let pivot = matched_pivot(&inliers, &weights);
        // Leave the directions the data do not hold at zero instead of following noise: project
        // the update onto the held eigen-directions of the scaled normal matrix.
        let obs = observability(&ata, pivot, &inliers, &weights, sigma, cfg);
        let x = project_held(
            [omega.x as f64, omega.y as f64, omega.z as f64, dt.x as f64, dt.y as f64, dt.z as f64],
            &obs,
        );
        let omega = Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32);
        let dt = Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32);
        let dq = if omega.length_squared() < 1e-24 {
            Quat::IDENTITY
        } else {
            Quat::from_scaled_axis(omega)
        };
        rot = dq * rot;
        trans = dq * (trans - pivot) + pivot + dt;
        // Convergence: the probe runs reach the true correction within ~6 iterations; continuing
        // past 0.1 µm steps only burns time (each iteration re-matches the whole sample).
        if omega.length() < 1e-7 && dt.length() < 1e-4 {
            break;
        }
    }
    // Final measurement with the converged transform.
    let matches = matches_at(rot, trans, fine_gate);
    if matches.len() < cfg.min_correspondences {
        return Err(too_few(matches.len()));
    }
    let rs: Vec<f32> = matches.iter().map(|m| m.r).collect();
    let (center, _, threshold) = robust_scale(&rs, cfg.trim_share, cfg.trim_sigma, cfg.min_trim_mm);
    let inlier_rs: Vec<f32> = matches
        .iter()
        .map(|m| m.r)
        .filter(|r| (*r - center).abs() <= threshold)
        .collect();
    if inlier_rs.len() < cfg.min_correspondences {
        return Err(too_few(inlier_rs.len()));
    }
    // Noise of the whole correspondence set (the trimmed head underestimates it, which made
    // the removal limit too tight at high noise).
    let (_, sigma, _) = robust_scale(&rs, 1.0, cfg.trim_sigma, cfg.min_trim_mm);
    // Final observability from the converged transform's normal matrix, and the correction
    // projected onto the held directions (the loop already projected every step; this also
    // covers the case where the loop broke before any projection).
    let hard = (cfg.trim_sigma * sigma).max(cfg.min_trim_mm);
    let inliers: Vec<&Match> = matches
        .iter()
        .filter(|m| (m.r - center).abs() <= hard)
        .collect();
    if inliers.len() < cfg.min_correspondences {
        return Err(too_few(inliers.len()));
    }
    let huber = (1.5 * sigma).max(1e-4);
    let weights: Vec<f32> = inliers
        .iter()
        .map(|m| {
            let a = (m.r - center).abs();
            if a <= huber {
                1.0
            } else {
                huber / a
            }
        })
        .collect();
    let pivot = matched_pivot(&inliers, &weights);
    let (_, _, ata) = solve_update(&inliers, Some(&weights), ctx.setup_normals.is_some());
    let obs = observability(&ata, pivot, &inliers, &weights, sigma, cfg);
    if obs.held.is_empty() {
        return Err(FitError::Refused(
            "the seen setup does not constrain the correction in any direction; nothing was removed"
                .to_string(),
        ));
    }
    // Project the accumulated correction onto the held directions: decompose the correction's
    // error from identity about the pivot, keep the held part.
    let corr = SetupCorrection { rotation: rot, translation: trans };
    let x = correction_vector(&corr, pivot);
    let xh = project_held(x, &obs);
    let corr = correction_from_vector(xh, pivot);
    let (held_displacement_mm, held_rotation_deg) = held_correction_motion(&corr, &obs);
    let mut obs = obs;
    obs.held_displacement_mm = held_displacement_mm;
    obs.held_rotation_deg = held_rotation_deg;
    Ok(FitOutcome {
        correction: corr,
        sigma,
        correspondences: matches.len(),
        inliers: inlier_rs.len(),
        observability: obs,
    })
}

/// The linearised 6-vector of a correction about `pivot`: rotation vector, and the translation
/// that together with the rotation about the pivot reproduces the correction.
fn correction_vector(c: &SetupCorrection, pivot: Vec3) -> [f64; 6] {
    let omega = c.rotation.to_scaled_axis();
    // c.apply(p) = R p + t = pivot + R (p - pivot) + [t + (R - I) pivot]
    let dt = c.translation + (c.rotation * pivot - pivot);
    [
        omega.x as f64,
        omega.y as f64,
        omega.z as f64,
        dt.x as f64,
        dt.y as f64,
        dt.z as f64,
    ]
}

/// The correction back from its linearised 6-vector about `pivot` (inverse of
/// [`correction_vector`]).
fn correction_from_vector(x: [f64; 6], pivot: Vec3) -> SetupCorrection {
    let omega = Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32);
    let rot = if omega.length_squared() < 1e-24 {
        Quat::IDENTITY
    } else {
        Quat::from_scaled_axis(omega)
    };
    let dt = Vec3::new(x[3] as f32, x[4] as f32, x[5] as f32);
    // t = dt - (R - I) pivot
    let translation = dt - (rot * pivot - pivot);
    SetupCorrection { rotation: rot, translation }
}

/// Flags per pass point of the main rule, and the limit used.
fn classify(
    ctx: &Ctx,
    grid: &Grid,
    planes: &[Option<(Vec3, Vec3)>],
    correction: SetupCorrection,
    limit: f32,
    cfg: &SetupConfig,
    cancel: Option<&AtomicBool>,
) -> Result<Vec<bool>, FitError> {
    let n = ctx.points.len();
    let radius = limit + cfg.search_slack_mm;
    let tang_cap = if ctx.setup_normals.is_some() { cfg.search_slack_mm } else { f32::INFINITY };
    let mut flags = vec![false; n];
    let aborted = AtomicBool::new(false);
    let chunk = 1usize << 16;
    flags
        .par_chunks_mut(chunk)
        .enumerate()
        .for_each(|(ci, out)| {
            if aborted.load(Ordering::Relaxed) {
                return;
            }
            if cancel.map(|c| c.load(Ordering::Relaxed)).unwrap_or(false) {
                aborted.store(true, Ordering::Relaxed);
                return;
            }
            let base = ci * chunk;
            for (j, f) in out.iter_mut().enumerate() {
                let i = base + j;
                let p = ctx.points[i];
                if !usable(p) {
                    continue;
                }
                let pc = correction.apply(p);
                let n_p = ctx.pass_normal(i).map(|n| correction.apply_direction(n));
                if let Some(along) = ctx.match_on(grid, planes, pc, n_p, radius, tang_cap) {
                    *f = along <= limit;
                }
            }
        });
    if aborted.load(Ordering::Relaxed) {
        return Err(FitError::Cancelled);
    }
    Ok(flags)
}

/// Crumb flags: small kept pieces near the setup surface with no larger kept piece near them.
fn flag_crumbs(
    ctx: &Ctx,
    grid: &Grid,
    main: &[bool],
    correction: SetupCorrection,
    cfg: &SetupConfig,
    cancel: Option<&AtomicBool>,
) -> Result<Vec<bool>, FitError> {
    let n = ctx.points.len();
    let mut crumb = vec![false; n];
    if cfg.crumb_max_points == 0 {
        return Ok(crumb);
    }
    let cancelled = |c: Option<&AtomicBool>| c.map(|c| c.load(Ordering::Relaxed)).unwrap_or(false);
    // Kept points by voxel cell (corrected positions).
    let mut cell_points: HashMap<[i32; 3], Vec<u32>> = HashMap::new();
    for i in 0..n {
        if main[i] || !usable(ctx.points[i]) {
            continue;
        }
        let pc = correction.apply(ctx.points[i]);
        cell_points.entry(voxel_key(pc, cfg.crumb_voxel_mm)).or_default().push(i as u32);
    }
    if cell_points.is_empty() {
        return Ok(crumb);
    }
    let occupancy: HashMap<[i32; 3], usize> = cell_points.iter().map(|(k, v)| (*k, v.len())).collect();
    let comps = cell_components(&occupancy, 1, 1);
    // Points of the large kept pieces (the part and any large leftover): crumbs keep away.
    let mut large_pts: Vec<Vec3> = Vec::new();
    let mut small: HashMap<usize, Vec<u32>> = HashMap::new();
    for (cell, id) in &comps.label {
        let members = &cell_points[cell];
        if comps.sizes[*id] >= cfg.crumb_max_points {
            for &i in members {
                large_pts.push(correction.apply(ctx.points[i as usize]));
            }
        } else {
            small.entry(*id).or_default().extend(members.iter().copied());
        }
    }
    let part_grid = Grid::build(&large_pts, cfg.crumb_part_gap_mm.max(0.1));
    for (_, idxs) in small {
        if cancelled(cancel) {
            return Err(FitError::Cancelled);
        }
        let mut ok = !idxs.is_empty();
        for &i in &idxs {
            let pc = correction.apply(ctx.points[i as usize]);
            if !grid.any_within(pc, cfg.crumb_setup_mm) || part_grid.any_within(pc, cfg.crumb_part_gap_mm) {
                ok = false;
                break;
            }
        }
        if ok {
            for &i in &idxs {
                crumb[i as usize] = true;
            }
        }
    }
    Ok(crumb)
}

/// Share of the setup's feature points (away from its dominant plane) covered by flagged pass
/// points. `None` when the check does not apply (no usable setup normals, no dominant plane, too
/// few features).
fn feature_coverage(
    ctx: &Ctx,
    setup_usable: &[u32],
    flagged_sample: &[(Vec3, Option<Vec3>)],
    radius: f32,
    cfg: &SetupConfig,
) -> Option<f32> {
    let ns = ctx.setup_normals?;
    if flagged_sample.is_empty() || cfg.min_feature_coverage <= 0.0 {
        return None;
    }
    // Dominant normal and plane of the setup, from a coarse subsample.
    let sub = voxel_subsample(ctx.setup_points, setup_usable, 5.0, 20_000);
    if sub.len() < 50 {
        return None;
    }
    // Dominant plane, refined iteratively: the plain mean normal is pulled off the table by the
    // fixture's horizontal normals (measured: n0 tilted 8 deg, which made table points 80 mm out
    // count as "features" - 103k of them - and the wrong-setup check passed at 94 % coverage).
    // Re-fitting on the inliers of the current plane converges to the table plane.
    let mut n0 = Vec3::ZERO;
    for &i in &sub {
        let n = ns[i as usize];
        if valid_normal(n) {
            n0 += n;
        }
    }
    if n0.length() < 0.5 * sub.len() as f32 {
        return None;
    }
    n0 = n0.normalize();
    let mut offset = 0.0f32;
    for _ in 0..4 {
        // Inliers of the current plane AND facing like it: the table's own side faces lie within
        // the plane band but carry horizontal normals, and including them tilted n0 by ~1 deg,
        // which over the 160 mm table moved edge points 2 mm off the plane - enough to count them
        // as features (measured: 103k "features", wrong-setup coverage 94 %).
        let mut offs: Vec<f32> = sub
            .iter()
            .filter(|&&i| {
                let n = ns[i as usize];
                valid_normal(n) && n.dot(n0) > 0.9
            })
            .map(|&i| n0.dot(ctx.setup_points[i as usize]))
            .collect();
        if offs.len() < 50 {
            return None;
        }
        offset = median(&mut offs);
        let mut sum = Vec3::ZERO;
        let mut cnt = 0usize;
        for &i in &sub {
            let n = ns[i as usize];
            if valid_normal(n) && n.dot(n0) > 0.9
                && (n0.dot(ctx.setup_points[i as usize]) - offset).abs() <= cfg.feature_plane_mm
            {
                sum += n;
                cnt += 1;
            }
        }
        if cnt < 50 || sum.length() < 0.5 * cnt as f32 {
            break;
        }
        n0 = sum.normalize();
    }
    // Features are the setup's structures ABOVE its dominant plane (blocks, fixtures): one-sided,
    // because the table's own side faces lie below the plane and are identical between a right and
    // a wrong setup - two-sided features were dominated by them (measured: 21k features, 93 %
    // covered even for the wrong setup, whose blocks sit 25 mm off).
    let features: Vec<u32> = setup_usable
        .iter()
        .copied()
        .filter(|&i| n0.dot(ctx.setup_points[i as usize]) - offset > cfg.feature_plane_mm)
        .collect();
    if features.len() < cfg.min_feature_points {
        return None;
    }
    // Grid over the flagged pass points (corrected positions) with their normals.
    let mut cells: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
    for (i, (p, _)) in flagged_sample.iter().enumerate() {
        cells.entry(voxel_key(*p, radius)).or_default().push(i);
    }
    let reach = 1i32;
    let covered = |q: Vec3, nq: Vec3| -> bool {
        let base = voxel_key(q, radius);
        let r2 = radius * radius;
        for dx in -reach..=reach {
            for dy in -reach..=reach {
                for dz in -reach..=reach {
                    let key = [
                        base[0].saturating_add(dx),
                        base[1].saturating_add(dy),
                        base[2].saturating_add(dz),
                    ];
                    if let Some(list) = cells.get(&key) {
                        for &i in list {
                            let (p, n_p) = flagged_sample[i];
                            if p.distance_squared(q) > r2 {
                                continue;
                            }
                            let facing = match n_p {
                                Some(np) => np.dot(nq) >= ctx.facing_cos_min,
                                None => true,
                            };
                            if facing {
                                return true;
                            }
                        }
                    }
                }
            }
        }
        false
    };
    let fsub = stride(&features, 5_000);
    let mut hits = 0usize;
    for &fi in &fsub {
        let q = ctx.setup_points[fi as usize];
        let nq = ns[fi as usize];
        if !valid_normal(nq) {
            continue;
        }
        if covered(q, nq) {
            hits += 1;
        }
    }
    Some(hits as f32 / fsub.len() as f32)
}



/// Precompute the local plane around every point of `grid` (in the grid's CSR order, in
/// parallel) on `plane_grid`, stored by setup index. The fit around a point is a pure function
/// of the grid and the point, so this returns bit-identical planes to fitting lazily per match -
/// but in a cache-friendly order and without a HashMap lookup per match (measured: 1M vs 1M
/// classify+planes went from 9-10.5 s lazy to 6.3-7.6 s precomputed).
fn precompute_planes(
    ctx: &Ctx,
    grid: &Grid,
    plane_grid: &Grid,
    radius: f32,
    out: &mut [Option<(Vec3, Vec3)>],
) {
    // Disjoint parallel writes: each grid point maps to a distinct setup index and the chunks
    // cover disjoint grid ranges, so no two threads ever write the same entry. The base pointer
    // travels as a usize (Send + Sync); every write goes through it.
    let base = out.as_mut_ptr() as usize;
    let len = out.len();
    let n_pts = grid.pts.len();
    let chunk = 1usize << 14;
    (0..n_pts)
        .into_par_iter()
        .chunks(chunk)
        .for_each(|range| {
            for gi in range {
                let q = grid.pts[gi];
                let oi = grid.src[gi] as usize;
                let own = ctx.setup_normal(oi as u32).unwrap_or(Vec3::ZERO);
                let hint = if own != Vec3::ZERO { Some(own) } else { None };
                let plane = local_plane(plane_grid, ctx, q, radius, hint);
                unsafe {
                    // Safety: oi is distinct per gi (src is a permutation) and chunks are
                    // disjoint, so this write is exclusive; oi < len by construction.
                    debug_assert!(oi < len);
                    *(base as *mut Option<(Vec3, Vec3)>).add(oi) = plane;
                }
            }
        });
}

/// Flag the pass points that lie on the recorded setup, and find the small rigid correction
/// between the pass and the setup.
///
/// * `points`, `normals` — the pass, in its own frame (the frame the setup was recorded in, off
///   by a small error). `normals` may be `None` or hold placeholders; the facing test and the
///   along-normal measure then degrade to plain distance.
/// * `setup_points`, `setup_normals` — the setup recorded once, in its own frame.
/// * `cancel` — when set, the run stops and flags nothing.
///
/// The result carries one flag per pass point ([`SetupRemoval::setup`], plus the separate
/// [`SetupRemoval::crumb`]), the correction found, counts, and a plain reason when the removal
/// is refused (wrong setup, an offset beyond [`SetupConfig::max_correction_mm`] /
/// [`SetupConfig::max_correction_deg`], too little of the setup visible). A refusal flags
/// nothing. Empty, NaN or duplicate input never panics.
///
/// A moved fixture is not detected as such: the rule removes what lies on the RECORDED setup
/// surface, so the part of a moved block that still lies on the old surface (its bottom face on
/// the recorded table strip, its top where it is coplanar with the old block's top) is removed
/// with the rest; only its points away from every recorded surface stay.
pub fn remove_setup(
    points: &[Vec3],
    normals: Option<&[Vec3]>,
    setup_points: &[Vec3],
    setup_normals: Option<&[Vec3]>,
    config: &SetupConfig,
    cancel: Option<&AtomicBool>,
) -> SetupRemoval {
    let n = points.len();
    let mut result = SetupRemoval {
        setup: vec![false; n],
        crumb: vec![false; n],
        ..Default::default()
    };
    result.counts.pass_points = n;
    result.counts.setup_points = setup_points.len();
    result.counts.kept = n;
    let cancelled = |c: Option<&AtomicBool>| c.map(|c| c.load(Ordering::Relaxed)).unwrap_or(false);
    if n == 0 {
        return result;
    }
    if cancelled(cancel) {
        result.cancelled = true;
        return result;
    }
    let time_it = std::env::var("SCANCRAFT_SETUP_TIME").is_ok();
    let t0 = std::time::Instant::now();
    let lap = |name: &str| {
        if time_it {
            eprintln!("[setup-time] {}: {:.3}s", name, t0.elapsed().as_secs_f64());
        }
    };
    let pass_usable: Vec<u32> = (0..n as u32).filter(|&i| usable(points[i as usize])).collect();
    result.counts.usable_pass_points = pass_usable.len();
    let setup_usable: Vec<u32> = (0..setup_points.len() as u32)
        .filter(|&i| usable(setup_points[i as usize]))
        .collect();
    if setup_usable.is_empty() {
        result.refused = Some("the setup cloud has no usable points; nothing was removed".to_string());
        return result;
    }
    let pass_normals = usable_normals(normals, n);
    let setup_normals = usable_normals(setup_normals, setup_points.len());
    result.counts.facing_test_used = pass_normals.is_some() && setup_normals.is_some();
    let ctx = Ctx {
        points,
        setup_points,
        pass_normals,
        setup_normals,
        facing_cos_min: config.facing_cos_min,
        plane_fit_mm: config.plane_fit_mm,
        class_plane_mm: config.class_plane_mm,
    };
    // Grids: the fit works on a subsampled setup, the classification on all of it.
    // The fit sample is capped: at 0.5 mm a 1M-point setup cloud would put ~1M points in the fit
    // grid and the per-iteration matching over them blew the time bound (measured: 15.6 s for
    // 1M vs 1M). The cap strides over the sorted fine subsample, so it keeps the fine resolution
    // that the correction accuracy needs (a coarse voxel subsample biased the fit, see
    // voxel_subsample) while bounding the work.
    let setup_sub = voxel_subsample(setup_points, &setup_usable, config.fit_sample_mm, 200_000);
    let fit_grid = Grid::build_over(setup_points, &setup_sub, config.coarse_gate_mm.max(0.1));
    // Full-resolution grid for the local plane fits of the matching (see match_surface).
    let plane_grid = Grid::build_over(
        setup_points,
        &setup_usable,
        config.plane_fit_mm.max(0.5),
    );
    let sample = voxel_subsample(points, &pass_usable, config.fit_sample_mm, config.fit_max_points);
    lap("grids+subsample");
    if sample.len() < config.min_correspondences {
        result.refused = Some(format!(
            "too little of the pass is usable ({} points); nothing was removed",
            sample.len()
        ));
        return result;
    }
    // Fine placement.
    let fit = match fit_correction(
        &ctx,
        &fit_grid,
        &plane_grid,
        &sample,
        config,
        config.coarse_gate_mm,
        config.fine_gate_mm,
        cancel,
    ) {
        Ok(f) => f,
        Err(FitError::Cancelled) => {
            result.cancelled = true;
            return result;
        }
        Err(FitError::Refused(reason)) => {
            // A wide-gate probe only chooses a plainer reason.
            let probe = fit_correction(
                &ctx,
                &fit_grid,
                &plane_grid,
                &sample,
                config,
                config.probe_gate_mm,
                config.probe_gate_mm,
                cancel,
            );
            let probe = match probe {
                Err(FitError::Cancelled) => {
                    result.cancelled = true;
                    return result;
                }
                other => other.ok(),
            };
            result.refused = Some(match probe {
                Some(pf)
                    if pf.observability.held_displacement_mm > config.max_correction_mm
                        || pf.observability.held_rotation_deg > config.max_correction_deg =>
                {
                    format!(
                        "the pass lies {:.2} mm and {:.2}° off the setup in the directions the seen surface holds, beyond the limit of {:.1} mm and {:.1}°; nothing was removed",
                        pf.observability.held_displacement_mm,
                        pf.observability.held_rotation_deg,
                        config.max_correction_mm,
                        config.max_correction_deg
                    )
                }
                Some(pf) if pf.sigma > config.max_noise_mm => format!(
                    "the pass does not lie on the setup surface (residual noise {:.2} mm); nothing was removed",
                    pf.sigma
                ),
                _ => format!("{reason}; nothing was removed"),
            });
            return result;
        }
    };
    lap("fit");
    let correction = fit.correction;
    result.counts.correspondences = fit.correspondences;
    result.counts.fit_inliers = fit.inliers;
    let correction_mm = fit.observability.held_displacement_mm;
    let correction_deg = fit.observability.held_rotation_deg;
    result.observability = Some(fit.observability);
    if correction_mm > config.max_correction_mm || correction_deg > config.max_correction_deg {
        result.refused = Some(format!(
            "the pass lies {:.2} mm and {:.2}° off the setup in the directions the seen surface holds, beyond the limit of {:.1} mm and {:.1}°; nothing was removed",
            correction_mm,
            correction_deg,
            config.max_correction_mm,
            config.max_correction_deg
        ));
        return result;
    }
    if fit.sigma > config.max_noise_mm {
        result.refused = Some(format!(
            "the pass does not lie on the setup surface (residual noise {:.2} mm); nothing was removed",
            fit.sigma
        ));
        return result;
    }
    let limit = (config.limit_sigma * fit.sigma).clamp(config.min_limit_mm, config.max_limit_mm);
    result.correction = Some(correction);
    result.noise_mm = fit.sigma;
    result.limit_mm = limit;
    // The classification grid's cell covers both the search radius and the plane-fit radius, so
    // every radius query visits the 27 surrounding cells (reach 1) instead of 125. The cell size
    // changes the order points are visited in, and the plane fit's f32 sum is order-dependent:
    // measured on the seed-1 matrix, one borderline point in ~10 million classifications moved
    // between the main and crumb flags, every target metric unchanged.
    let class_grid = Grid::build_over(
        setup_points,
        &setup_usable,
        (limit + config.search_slack_mm).max(config.class_plane_mm).max(0.1),
    );
    if class_grid.is_empty() {
        result.refused = Some("the setup cloud has no usable points; nothing was removed".to_string());
        result.correction = None;
        return result;
    }
    lap("class_grid");
    // Local planes around every setup point for the classification (see precompute_planes):
    // measured against lazy per-thread fits, the precompute won (the per-candidate HashMap
    // lookups cost more than the planes never looked up).
    let mut planes: Vec<Option<(Vec3, Vec3)>> = vec![None; setup_points.len()];
    precompute_planes(&ctx, &class_grid, &class_grid, config.class_plane_mm, &mut planes);
    lap("planes");
    // Which points are setup.
    let main = match classify(&ctx, &class_grid, &planes, correction, limit, config, cancel) {
        Ok(f) => f,
        Err(FitError::Cancelled) => {
            result.cancelled = true;
            result.correction = None;
            return result;
        }
        Err(FitError::Refused(reason)) => {
            result.refused = Some(reason);
            result.correction = None;
            return result;
        }
    };
    lap("classify");
    // Wrong-setup check: the setup's features must be covered by removed pass points.
    let flagged_sample: Vec<(Vec3, Option<Vec3>)> = sample
        .iter()
        .filter(|&&i| main[i as usize])
        .map(|&i| {
            (
                correction.apply(points[i as usize]),
                ctx.pass_normal(i as usize).map(|n| correction.apply_direction(n)),
            )
        })
        .collect();
    let feature_radius = (2.5 * config.fit_sample_mm).max(limit + config.search_slack_mm);
    if let Some(coverage) = feature_coverage(&ctx, &setup_usable, &flagged_sample, feature_radius, config) {
        result.counts.setup_check_done = true;
        if coverage < config.min_feature_coverage {
            result.refused = Some(format!(
                "the setup's features (blocks, fixtures) are not where the pass sees them (covered {:.0} %); wrong setup? nothing was removed",
                coverage * 100.0
            ));
            result.correction = None;
            return result;
        }
    }
    lap("feature_check");
    result.setup = main;
    // Crumbs.
    match flag_crumbs(&ctx, &class_grid, &result.setup, correction, config, cancel) {
        Ok(c) => result.crumb = c,
        Err(FitError::Cancelled) => {
            result.cancelled = true;
            result.setup = vec![false; n];
            result.correction = None;
            return result;
        }
        Err(FitError::Refused(reason)) => {
            result.refused = Some(reason);
            result.setup = vec![false; n];
            result.correction = None;
            return result;
        }
    }
    lap("crumbs");
    result.counts.removed = result.setup.iter().filter(|&&f| f).count();
    result.counts.crumbs = result.crumb.iter().filter(|&&f| f).count();
    result.counts.kept = n - result.counts.removed - result.counts.crumbs;
    result
}


/// Eigenvalues of a symmetric 3x3 matrix, largest first (closed form, after `cluster.rs`).
fn symmetric_eigenvalues(a: [[f64; 3]; 3]) -> [f64; 3] {
    let p1 = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
    if p1 <= 1e-30 {
        let mut d = [a[0][0], a[1][1], a[2][2]];
        d.sort_by(|x, y| y.total_cmp(x));
        return d;
    }
    let q = (a[0][0] + a[1][1] + a[2][2]) / 3.0;
    let p2 = (a[0][0] - q).powi(2) + (a[1][1] - q).powi(2) + (a[2][2] - q).powi(2) + 2.0 * p1;
    let p = (p2 / 6.0).sqrt();
    let b = |i: usize, j: usize| (a[i][j] - if i == j { q } else { 0.0 }) / p;
    let det = b(0, 0) * (b(1, 1) * b(2, 2) - b(1, 2) * b(2, 1))
        - b(0, 1) * (b(1, 0) * b(2, 2) - b(1, 2) * b(2, 0))
        + b(0, 2) * (b(1, 0) * b(2, 1) - b(1, 1) * b(2, 0));
    let phi = (det / 2.0).clamp(-1.0, 1.0).acos() / 3.0;
    let largest = q + 2.0 * p * phi.cos();
    let smallest = q + 2.0 * p * (phi + 2.0 * std::f64::consts::FRAC_PI_3).cos();
    [largest, 3.0 * q - largest - smallest, smallest]
}

/// Unit eigenvector of the symmetric matrix `a` for eigenvalue `l`.
fn eigenvector(a: [[f64; 3]; 3], l: f64) -> Vec3 {
    let r = |i: usize| {
        glam::DVec3::new(
            a[i][0] - if i == 0 { l } else { 0.0 },
            a[i][1] - if i == 1 { l } else { 0.0 },
            a[i][2] - if i == 2 { l } else { 0.0 },
        )
    };
    let candidates = [r(0).cross(r(1)), r(0).cross(r(2)), r(1).cross(r(2))];
    let best = candidates
        .into_iter()
        .max_by(|x, y| x.length_squared().total_cmp(&y.length_squared()))
        .unwrap_or(glam::DVec3::Z);
    best.try_normalize().unwrap_or(glam::DVec3::Z).as_vec3()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_held_direction_projects_an_update_to_zero() {
        let obs = Observability {
            pivot: Vec3::ZERO,
            scale_mm: 10.0,
            held: Vec::new(),
            axis_std: [f32::INFINITY; 6],
            held_displacement_mm: 0.0,
            held_rotation_deg: 0.0,
        };
        assert_eq!(project_held([1.0; 6], &obs), [0.0; 6]);
    }

    #[test]
    fn corrected_pass_normal_is_in_the_setup_frame() {
        let correction = SetupCorrection {
            rotation: Quat::from_rotation_z(std::f32::consts::FRAC_PI_2),
            translation: Vec3::ZERO,
        };
        let rotated = correction.apply_direction(Vec3::X);
        assert!(rotated.dot(Vec3::Y) > 0.999);
        assert!(Vec3::X.dot(Vec3::Y) < 0.001);
    }

    #[test]
    fn small_correction_angles_do_not_round_to_zero() {
        for degrees in [1e-5f32, 1e-4, 1e-3, 0.01, 0.03] {
            let correction = SetupCorrection {
                rotation: Quat::from_rotation_z(degrees.to_radians()),
                translation: Vec3::ZERO,
            };
            let measured = correction.angle_deg();
            assert!((measured - degrees).abs() <= degrees * 1e-5, "{degrees} degrees measured as {measured}");
        }
    }

    #[test]
    fn missing_own_normal_skips_facing_despite_an_opposing_pca_normal() {
        let setup_points = vec![Vec3::ZERO];
        let pass_points = vec![Vec3::new(0.0, 0.0, 0.1)];
        let setup_normals = vec![Vec3::ZERO];
        let pass_normals = vec![Vec3::Z];
        let ctx = Ctx {
            points: &pass_points,
            setup_points: &setup_points,
            pass_normals: Some(&pass_normals),
            setup_normals: Some(&setup_normals),
            facing_cos_min: 0.5,
            plane_fit_mm: 3.0,
            class_plane_mm: 1.5,
        };
        let grid = Grid::build(&setup_points, 1.0);
        let planes = vec![Some((Vec3::ZERO, Vec3::NEG_Z))];
        let distance = ctx.match_on(&grid, &planes, pass_points[0], Some(Vec3::Z), 1.0, 1.0);
        assert_eq!(distance, Some(0.1));
    }

    #[test]
    fn jacobi_returns_eigenpairs_of_the_input_matrix() {
        let mut a = [[0.0; 6]; 6];
        for i in 0..6 {
            a[i][i] = (i + 1) as f64;
        }
        a[0][0] = 1.0;
        a[0][1] = 1.0;
        a[1][0] = 1.0;
        a[1][1] = 2.0;
        let (values, vecs) = jacobi_eigen_6(a);
        for col in 0..6 {
            let mut residual = [0.0; 6];
            let mut av_norm = 0.0;
            for row in 0..6 {
                let mut av = 0.0;
                for k in 0..6 {
                    av += a[row][k] * vecs[k][col];
                }
                residual[row] = av - values[col] * vecs[row][col];
                av_norm += av * av;
            }
            let residual_norm = residual.iter().map(|v| v * v).sum::<f64>().sqrt();
            assert!(
                residual_norm <= 1e-10 * av_norm.sqrt().max(1.0),
                "column {col}: eigenvalue {}, residual {residual_norm}",
                values[col]
            );
        }
    }
}
