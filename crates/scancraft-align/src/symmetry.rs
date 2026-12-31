//! Symmetric alternatives to an alignment.
//!
//! A flat part, a plate with a symmetric outline or a shell scanned from both sides can be placed
//! half way round (or turned over onto its own other face) with the same overlap and the same
//! fit: the geometry that RANSAC and ICP see is the same, and only fine features (stickers,
//! screws, ribs) tell the placements apart. Feature matching proposes such placements in whatever
//! order its random samples fall; [`alternates`] proposes them on purpose: the pass rotated about
//! its overlap by the part's likely symmetries (a quarter, half and three quarters turn about
//! the dominant surface normal, a half turn about the second one and about axes lying in the
//! dominant surface). The caller refines and scores them like any other candidate; an alternative
//! that scores about as well as the best one makes the result ambiguous.
//!
//! Those turns keep the overlap where it is, so they never reach the placement of a part that was
//! *turned over* between two scans: its two faces lie a whole thickness apart, and the passes meet
//! only at the rim. [`turned_over`] starts there directly, from the outlines and the thickness.

use glam::{Mat3, Quat, Vec2, Vec3};
use rayon::prelude::*;
use scancraft_core::Transform;
use scancraft_slam::point_to_plane::{align, PlaneTarget};

use crate::cloud::Index;
use crate::outline::footprint;
use crate::overlap::facing_groups;
use crate::quality::dominant_direction;
use crate::{compose, rigid, Oriented, PassCloud, Plane};

/// Normals within this angle of a group's axis belong to it, degrees.
const GROUP_DEG: f32 = 25.0;
/// A direction counts as a dominant surface direction with this share of the samples.
const MIN_SHARE: f32 = 0.05;
/// Step between the axes lying in the dominant surface, degrees.
const IN_PLANE_STEP_DEG: f32 = 15.0;

/// What an alternative does to the placement it is derived from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Symmetry {
    /// Turned by `degrees` about the dominant surface normal (through the overlap).
    Spin { degrees: f32 },
    /// Turned over (half turn) about an axis lying in the dominant surface, `degrees` from the
    /// reference direction: the part's other face meets the other pass.
    Flip { axis_degrees: f32 },
    /// Half turn about the second most common surface direction.
    SecondAxis,
    /// Moved along the dominant surface to where the fine detail (stickers, screws, ribs) of
    /// both passes agrees: the surfaces alone let a flat overlap slide.
    Slide,
    /// [`Symmetry::Spin`], then [`Symmetry::Slide`].
    SpinSlide { degrees: f32 },
}

/// Fine tolerance of the slide search's conflict count, mm.
const SLIDE_TOLERANCE_MM: f32 = 0.12;
/// Local maxima of the slide search handed on per starting pose.
const SLIDE_KEEP: usize = 3;
/// Largest shift the slide search tries, in cells, along each direction.
const SLIDE_MAX_CELLS: i32 = 90;
/// Cells of the moved map compared per shift (an even subset when it has more).
const SLIDE_CELL_BUDGET: usize = 1500;

/// A height map over the dominant surface: the mean height along the normal per cell.
struct HeightMap {
    cell: f32,
    u0: f32,
    v0: f32,
    cols: usize,
    rows: usize,
    sum: Vec<f32>,
    count: Vec<u16>,
}

impl HeightMap {
    fn new(cell: f32, u0: f32, v0: f32, cols: usize, rows: usize) -> Self {
        HeightMap { cell, u0, v0, cols, rows, sum: vec![0.0; cols * rows], count: vec![0; cols * rows] }
    }

    fn add(&mut self, u: f32, v: f32, h: f32) {
        let (i, j) = (((u - self.u0) / self.cell).floor(), ((v - self.v0) / self.cell).floor());
        if i >= 0.0 && j >= 0.0 && (i as usize) < self.cols && (j as usize) < self.rows {
            let k = j as usize * self.cols + i as usize;
            self.sum[k] += h;
            self.count[k] = self.count[k].saturating_add(1);
        }
    }

    /// (column, row, mean height) of every occupied cell.
    fn cells(&self) -> Vec<(i32, i32, f32)> {
        (0..self.cols * self.rows).filter(|&k| self.count[k] > 0).map(|k| ((k % self.cols) as i32, (k / self.cols) as i32, self.sum[k] / self.count[k] as f32)).collect()
    }

    fn at(&self, i: i32, j: i32) -> Option<f32> {
        if i < 0 || j < 0 || i as usize >= self.cols || j as usize >= self.rows {
            return None;
        }
        let k = j as usize * self.cols + i as usize;
        (self.count[k] > 0).then(|| self.sum[k] / self.count[k] as f32)
    }
}

/// Translations of `start` (target <- source) along the dominant surface (direction `n1`) that
/// bring the fine detail of both passes into agreement. Both passes are rastered into height
/// maps over the surface (1 mm cells, the mean height along `n1`; only surface facing like `n1`);
/// every shift of the moved map over the target map is scored by the share of the moved cells it
/// overlaps times the [`crate::quality::FineMatch::factor`] of the cells whose heights disagree
/// beyond the tolerance, after taking out their mean difference (ICP finds that anyway). A flat
/// overlap lets the surfaces alone slide freely; the stickers, screws and ribs are what pin it.
/// Returns up to [`SLIDE_KEEP`] local maxima, best first, as poses.
pub fn slide_search(src: &[Oriented], tgt: &[Oriented], start: &Transform, n1: Vec3) -> Vec<Transform> {
    let m = start.to_mat4();
    let helper = if n1.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let e1 = n1.cross(helper).normalize();
    let e2 = n1.cross(e1);
    let facing = |n: Vec3| n.dot(n1) > 0.7;
    let moved: Vec<Vec3> = src.iter().filter(|(_, n)| facing(start.rotation * *n)).map(|(p, _)| m.transform_point3(*p)).collect();
    let target: Vec<Vec3> = tgt.iter().filter(|(_, n)| facing(*n)).map(|(p, _)| *p).collect();
    if moved.len() < 200 || target.len() < 200 {
        return Vec::new();
    }
    let bounds = |pts: &[Vec3]| {
        pts.iter().fold((f32::MAX, f32::MIN, f32::MAX, f32::MIN), |(u0, u1, v0, v1), p| {
            let (u, v) = (p.dot(e1), p.dot(e2));
            (u0.min(u), u1.max(u), v0.min(v), v1.max(v))
        })
    };
    let (tb, mb) = (bounds(&target), bounds(&moved));
    let extent = (tb.1 - tb.0).max(tb.3 - tb.2).max(mb.1 - mb.0).max(mb.3 - mb.2);
    let cell = (extent / 90.0).max(1.0);
    let raster = |pts: &[Vec3], b: (f32, f32, f32, f32)| {
        let mut map = HeightMap::new(cell, b.0, b.2, ((b.1 - b.0) / cell) as usize + 1, ((b.3 - b.2) / cell) as usize + 1);
        for p in pts {
            map.add(p.dot(e1), p.dot(e2), p.dot(n1));
        }
        map
    };
    let (tmap, mmap) = (raster(&target, tb), raster(&moved, mb));
    let all_cells = mmap.cells();
    let cells: Vec<(i32, i32, f32)> = all_cells.iter().step_by((all_cells.len() / SLIDE_CELL_BUDGET).max(1)).copied().collect();
    if cells.len() < 100 {
        return Vec::new();
    }
    // The moved map's cell (i, j) lies at u = mb.0 + i cell; shifting it by (di, dj) cells puts it
    // over the target's cell ((mb.0 - tb.0)/cell + i + di, ...).
    let base_i = ((mb.0 - tb.0) / cell).round() as i32;
    let base_j = ((mb.2 - tb.2) / cell).round() as i32;
    let range = (tmap.cols.max(tmap.rows).max(mmap.cols).max(mmap.rows) as i32).min(SLIDE_MAX_CELLS);
    let shifts: Vec<(i32, i32)> = (-range..=range).flat_map(|di| (-range..=range).map(move |dj| (di, dj))).collect();
    let side = (2 * range + 1) as usize;
    let values: Vec<(f32, f32)> = shifts
        .par_iter()
        .map(|&(di, dj)| {
            let (mut n, mut sum) = (0usize, 0.0f32);
            for &(i, j, h) in &cells {
                if let Some(ht) = tmap.at(i + base_i + di, j + base_j + dj) {
                    n += 1;
                    sum += ht - h;
                }
            }
            if n < 100 || (n as f32) < 0.03 * cells.len() as f32 {
                return (0.0, 0.0);
            }
            let mean = sum / n as f32;
            let mut conflicts = 0usize;
            for &(i, j, h) in &cells {
                if let Some(ht) = tmap.at(i + base_i + di, j + base_j + dj) {
                    if (ht - h - mean).abs() > SLIDE_TOLERANCE_MM {
                        conflicts += 1;
                    }
                }
            }
            let fine = crate::quality::FineMatch { pairs: n, tolerance_mm: SLIDE_TOLERANCE_MM, conflict: conflicts as f32 / n as f32, ..crate::quality::FineMatch::NONE };
            (n as f32 / cells.len() as f32 * fine.factor(), mean)
        })
        .collect();
    let at = |a: i32, b: i32| -> f32 {
        if a < -range || b < -range || a > range || b > range { 0.0 } else { values[(a + range) as usize * side + (b + range) as usize].0 }
    };
    let mut peaks: Vec<(f32, i32, i32)> = Vec::new();
    for &(di, dj) in &shifts {
        let v = at(di, dj);
        if v <= 0.03 {
            continue;
        }
        if (-1..=1).all(|a| (-1..=1).all(|b| (a, b) == (0, 0) || at(di + a, dj + b) <= v)) {
            peaks.push((v, di, dj));
        }
    }
    peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut kept: Vec<(f32, i32, i32)> = Vec::new();
    let apart = (6.0 / cell).ceil() as i32;
    for p in peaks {
        if kept.iter().all(|k| (k.1 - p.1).abs().max((k.2 - p.2).abs()) > apart) {
            kept.push(p);
        }
        if kept.len() == SLIDE_KEEP {
            break;
        }
    }
    kept.into_iter()
        .map(|(_, di, dj)| {
            // Cell (i + base + d) of the target holds the surface that cell i of the moved map
            // covers after moving by (base - (mb - tb)/cell + d) cells.
            let mean = values[(di + range) as usize * side + (dj + range) as usize].1;
            let u = (base_i + di) as f32 * cell - (mb.0 - tb.0);
            let v = (base_j + dj) as f32 * cell - (mb.2 - tb.2);
            let t = e1 * u + e2 * v + n1 * mean;
            compose(&rigid(Quat::IDENTITY, t), start)
        })
        .collect()
}

/// Unit directions of the dominant surfaces (largest first, at most two, no direction twice).
fn dominant_axes(tgt: &[Oriented], moved_normals: &[Vec3]) -> Vec<Vec3> {
    let step = ((tgt.len() + moved_normals.len()) / 20_000).max(1);
    let normals: Vec<Vec3> = tgt.iter().map(|p| p.1).chain(moved_normals.iter().copied()).step_by(step).collect();
    let min = ((normals.len() as f32 * MIN_SHARE) as usize).max(50);
    let mut axes: Vec<Vec3> = Vec::new();
    for group in facing_groups(&normals, GROUP_DEG, min) {
        let axis = group.iter().map(|&i| normals[i]).sum::<Vec3>().normalize_or_zero();
        if axis != Vec3::ZERO && axes.iter().all(|a| a.dot(axis).abs() < 0.85) {
            axes.push(axis);
        }
        if axes.len() == 2 {
            break;
        }
    }
    axes
}

/// Rotation by `angle` about the axis through `c`, as a transform.
fn about(axis: Vec3, angle: f32, c: Vec3) -> Transform {
    let q = Quat::from_axis_angle(axis, angle);
    rigid(q, c - q * c)
}

/// The alternatives to `base` (target <- source) as `(pose, what changed)`. `src`, `tgt` are the
/// subsampled surfaces, `index` is over `tgt`; `gate_mm` decides what overlaps. Empty when no
/// dominant surface direction can be found.
pub fn alternates(src: &[Oriented], tgt: &[Oriented], index: &Index, base: &Transform, gate_mm: f32) -> Vec<(Transform, Symmetry)> {
    let m = base.to_mat4();
    let gate_sq = gate_mm * gate_mm;
    let step = (src.len() / 8000).max(1);
    let moved: Vec<Vec3> = src.iter().step_by(step).map(|(p, _)| m.transform_point3(*p)).collect();
    let moved_normals: Vec<Vec3> = src.iter().step_by(step).map(|(_, n)| (base.rotation * *n).normalize_or_zero()).collect();
    let overlapping: Vec<Vec3> = moved.iter().copied().filter(|p| index.nearest(*p).is_some_and(|(d, _)| d <= gate_sq)).collect();
    let pool = if overlapping.len() >= 50 { &overlapping } else { &moved };
    if pool.is_empty() {
        return Vec::new();
    }
    let centre = pool.iter().copied().sum::<Vec3>() / pool.len() as f32;
    let axes = dominant_axes(tgt, &moved_normals);
    let Some(&n1) = axes.first() else { return Vec::new() };
    let mut out: Vec<(Transform, Symmetry)> = Vec::new();
    for degrees in [90.0f32, 180.0, 270.0] {
        out.push((compose(&about(n1, degrees.to_radians(), centre), base), Symmetry::Spin { degrees }));
    }
    if let Some(&n2) = axes.get(1) {
        out.push((compose(&about(n2, std::f32::consts::PI, centre), base), Symmetry::SecondAxis));
    }
    // Each of those and the placement itself, slid to where the fine detail agrees.
    let spins: Vec<(Transform, Symmetry)> = out.iter().filter(|a| matches!(a.1, Symmetry::Spin { .. })).copied().collect();
    out.extend(slide_search(src, tgt, base, n1).into_iter().map(|t| (t, Symmetry::Slide)));
    for (pose, what) in spins {
        let Symmetry::Spin { degrees } = what else { continue };
        out.extend(slide_search(src, tgt, &pose, n1).into_iter().map(|t| (t, Symmetry::SpinSlide { degrees })));
    }
    // Axes lying in the dominant surface.
    let helper = if n1.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let e1 = n1.cross(helper).normalize();
    let e2 = n1.cross(e1);
    let steps = (180.0 / IN_PLANE_STEP_DEG) as usize;
    for k in 0..steps {
        let a = (k as f32 * IN_PLANE_STEP_DEG).to_radians();
        let axis = e1 * a.cos() + e2 * a.sin();
        out.push((compose(&about(axis, std::f32::consts::PI, centre), base), Symmetry::Flip { axis_degrees: k as f32 * IN_PLANE_STEP_DEG }));
    }
    out
}

/// Cell of the footprints [`turned_over`] compares, mm.
const FOOTPRINT_CELL_MM: f32 = 2.0;
/// Step between the in-plane angles [`turned_over`] compares, degrees.
const TURN_STEP_DEG: f32 = 3.0;
/// The footprints have to cover each other this well (shared over united area) for a start.
const MIN_FOOTPRINT_MATCH: f32 = 0.6;
/// In-plane angles [`turned_over`] hands on at most (a plate fits its outline two or four ways).
const TURNS_KEPT: usize = 4;
/// A part thinner than this is a sheet: its rim cannot hold a placement
/// ([`crate::thin_wall`] looks for those).
const MIN_THICKNESS_MM: f32 = 3.0;
/// Heights are tried this far apart when no table plane gives the thickness, mm.
const HEIGHT_STEP_MM: f32 = 1.0;

/// The point of `tgt` nearest to `q`, if it is within `reach_mm`. [`Index::nearest`] finds the same
/// one, but takes long for points far from the target, and in a part turned over most of them are.
fn nearest_within(tgt: &[Oriented], index: &Index, q: Vec3, reach_mm: f32) -> Option<usize> {
    index.within(q, reach_mm).into_iter().min_by(|&i, &j| tgt[i].0.distance_squared(q).total_cmp(&tgt[j].0.distance_squared(q)))
}

/// Height above the table (or along `up`) that `share` of `points` stay below.
fn height_quantile(points: &[Oriented], up: Vec3, share: f32) -> f32 {
    let mut h: Vec<f32> = points.iter().step_by((points.len() / 20_000).max(1)).map(|(p, _)| p.dot(up)).collect();
    if h.is_empty() {
        return 0.0;
    }
    let k = ((h.len() - 1) as f32 * share) as usize;
    *h.select_nth_unstable_by(k, f32::total_cmp).1
}

/// Starts (target <- source) for a part that was turned over between the passes: the source's seen
/// face looks away from the target's, one part thickness below it, with the outlines on each other.
///
/// The faces look along each pass's table normal, or its [`dominant_direction`] without a table.
/// Every in-plane angle lays the source's footprint (mirrored by the turn) on the target's, centre
/// on centre; the local best few that cover each other well go on. The thickness follows from a
/// table plane: the part lay on it, so the other face is there. Without any plane the heights
/// between the taller pass and both together are compared by how much surface of the two passes
/// meets facing the same way. Such a start is a few millimetres off at most, which ICP can close;
/// from the overlap of the wrong faces it cannot. Empty for thin sheets and for passes that do not
/// both show the whole outline.
pub fn turned_over(source: &PassCloud, target: &PassCloud, src: &[Oriented], tgt: &[Oriented], index: &Index, gate_mm: f32) -> Vec<Transform> {
    let up = |pass: &PassCloud, points: &[Oriented]| pass.support.map(|s| s.normal).or_else(|| dominant_direction(points));
    let (Some(us), Some(ut)) = (up(source, src), up(target, tgt)) else { return Vec::new() };
    // The part between its 2nd and 98th height percentiles: single features stand out of the faces.
    let (s_low, s_high) = (height_quantile(src, us, 0.02), height_quantile(src, us, 0.98));
    let (t_low, t_high) = (height_quantile(tgt, ut, 0.02), height_quantile(tgt, ut, 0.98));
    // The moved source's point at height `s` along `us` comes to `level - s` along `ut`.
    let mut levels: Vec<f32> = Vec::new();
    // On the target's table lies the face the source sees; on the source's table the target's.
    if let Some(table) = target.support {
        levels.push(s_high - table.d);
    }
    if let Some(table) = source.support {
        let level = t_high - table.d;
        if levels.iter().all(|l| (l - level).abs() > HEIGHT_STEP_MM) {
            levels.push(level);
        }
    }
    let (thinnest, thickest) = ((t_high - t_low).max(s_high - s_low), (t_high - t_low) + (s_high - s_low));
    if thinnest < MIN_THICKNESS_MM {
        return Vec::new();
    }
    if levels.is_empty() {
        let steps = ((thickest - thinnest) / HEIGHT_STEP_MM).ceil().min(60.0) as usize;
        levels = (0..=steps).map(|k| t_high + s_high - thinnest - k as f32 * (thickest - thinnest) / steps.max(1) as f32).collect();
    }

    let basis = |n: Vec3| {
        let e1 = n.any_orthonormal_vector();
        (e1, n.cross(e1))
    };
    let ((s1, s2), (t1, t2)) = (basis(us), basis(ut));
    let (s_foot, t_foot) = (footprint(src, s1, s2, FOOTPRINT_CELL_MM), footprint(tgt, t1, t2, FOOTPRINT_CELL_MM));
    if s_foot.len() < 20 || t_foot.len() < 20 {
        return Vec::new();
    }
    let mean = |c: &[Vec2]| c.iter().copied().sum::<Vec2>() / c.len() as f32;
    let (s_mid, t_mid) = (mean(&s_foot), mean(&t_foot));
    let cell = |p: Vec2| (p / FOOTPRINT_CELL_MM).floor().as_ivec2();
    let covered: std::collections::HashSet<glam::IVec2> = t_foot.iter().map(|p| cell(*p)).collect();
    // The turn mirrors the footprint (`s2` changes sign), then it is spun by `a`.
    let turn = |a: f32, p: Vec2| Vec2::from_angle(a).rotate(Vec2::new(p.x - s_mid.x, s_mid.y - p.y)) + t_mid;
    let count = (360.0 / TURN_STEP_DEG) as usize;
    let fits: Vec<f32> = (0..count)
        .into_par_iter()
        .map(|k| {
            let a = (k as f32 * TURN_STEP_DEG).to_radians();
            let shared = s_foot.iter().filter(|p| covered.contains(&cell(turn(a, **p)))).count();
            shared as f32 / (s_foot.len() + t_foot.len() - shared.min(s_foot.len())) as f32
        })
        .collect();
    let mut angles: Vec<usize> = (0..count).filter(|&k| fits[k] >= MIN_FOOTPRINT_MATCH && fits[k] >= fits[(k + 1) % count] && fits[k] > fits[(k + count - 1) % count]).collect();
    angles.sort_by(|&a, &b| fits[b].total_cmp(&fits[a]));
    angles.truncate(TURNS_KEPT);

    // The surface that meets at a start: same-facing neighbours of a sample of the source.
    let probe: Vec<Oriented> = src.iter().step_by((src.len() / 1500).max(1)).copied().collect();
    let meets = |t: &Transform| {
        let m = t.to_mat4();
        probe.iter().filter(|(p, n)| nearest_within(tgt, index, m.transform_point3(*p), 2.0 * gate_mm).is_some_and(|i| (t.rotation * *n).dot(tgt[i].1) > 0.5)).count()
    };
    angles
        .into_par_iter()
        .filter_map(|k| {
            let a = (k as f32 * TURN_STEP_DEG).to_radians();
            // Where the source's axes go: s1 -> x, s2 -> -y (mirrored), us -> down.
            let (sin, cos) = a.sin_cos();
            let (x, y) = (t1 * cos + t2 * sin, t2 * cos - t1 * sin);
            let rotation = Quat::from_mat3(&(Mat3::from_cols(x, -y, -ut) * Mat3::from_cols(s1, s2, us).transpose()));
            let at = |level: f32| {
                let from = s1 * s_mid.x + s2 * s_mid.y;
                rigid(rotation, t1 * t_mid.x + t2 * t_mid.y + ut * level - rotation * from)
            };
            let starts: Vec<Transform> = levels.iter().map(|&l| at(l)).collect();
            starts.into_iter().map(|t| (meets(&t), t)).max_by_key(|(n, _)| *n).filter(|(n, _)| *n > 0).map(|(_, t)| t)
        })
        .collect()
}

/// Pairs [`settle_band`] refines with, about.
const BAND_POINTS: usize = 6000;

/// Which of `points` lie on the edge of what the pass saw: their neighbours are all to one side.
pub(crate) fn on_the_edge(points: &[Oriented], index: &Index, radius_mm: f32) -> Vec<bool> {
    points
        .par_iter()
        .map(|&(p, _)| {
            let near = index.within(p, radius_mm);
            let mid = near.iter().map(|&k| points[k].0).sum::<Vec3>() / near.len().max(1) as f32;
            mid.distance(p) > 0.3 * radius_mm
        })
        .collect()
}

/// The points of `src` that `start` puts within `reach_mm` of the target.
pub(crate) fn near_target(src: &[Oriented], index: &Index, start: &Transform, reach_mm: f32) -> Vec<Oriented> {
    let m = start.to_mat4();
    src.par_iter().filter(|(p, _)| !index.within(m.transform_point3(*p), reach_mm).is_empty()).copied().collect()
}

/// Refines `start` (target <- source) for passes that meet in a narrow band only, which is all a
/// part turned over leaves. A band is mostly edge, and a point past the edge of the other pass is
/// matched to its last points, which drags the placement along; those pairs are left out. The
/// clouds are centred, as the ICP damps turns by the distance from the origin.
pub(crate) fn settle_band(src: &[Oriented], tgt: &[Oriented], index: &Index, edge: &[bool], start: Transform, grid_mm: f32) -> Transform {
    let mid = tgt.iter().map(|p| p.0).sum::<Vec3>() / tgt.len().max(1) as f32;
    let plane = PlaneTarget::new(tgt.iter().map(|p| p.0 - mid).collect(), tgt.iter().map(|p| p.1).collect());
    let mut pose = start;
    // The pairs are chosen again at each step's pose; the last steps no longer move it.
    for gate in [2.0, 2.0, 2.0, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2].map(|g| g * grid_mm) {
        let m = pose.to_mat4();
        let inside: Vec<Oriented> = src
            .par_iter()
            .filter(|(p, n)| {
                nearest_within(tgt, index, m.transform_point3(*p), gate).is_some_and(|i| !edge[i] && (pose.rotation * *n).dot(tgt[i].1) > 0.5)
            })
            .copied()
            .collect();
        // A band has a few thousand points; passes that share far more need no more than that.
        let inside: Vec<Oriented> = inside.iter().step_by((inside.len() / BAND_POINTS).max(1)).copied().collect();
        let r = align(&inside, &plane, rigid(pose.rotation, pose.translation - mid), &[gate], 6);
        if r.inliers == 0 {
            break;
        }
        pose = rigid(r.pose.rotation, r.pose.translation + mid);
    }
    pose
}

/// Largest tilt [`rest_on`] takes out, as a slope: a start is a few degrees off at most.
const MAX_REST_SLOPE: f32 = 0.15;

/// The small motion that sets `points` (in the table's frame) down on `table`: they touch it where
/// a part standing there would, with nothing below it and their middle over the contacts.
///
/// The heights over the table the points allow for a plane under them form a concave function of
/// its two slopes, so a nested search finds the highest one under the middle.
fn rest_on(points: impl Iterator<Item = Vec3>, table: &Plane) -> Option<Transform> {
    let up = table.normal;
    let e1 = up.any_orthonormal_vector();
    let e2 = up.cross(e1);
    let flat: Vec<Vec3> = points.map(|p| Vec3::new(p.dot(e1), p.dot(e2), p.dot(up) + table.d)).collect();
    if flat.len() < 100 {
        return None;
    }
    let mid = flat.iter().sum::<Vec3>() / flat.len() as f32;
    let low = flat.iter().map(|p| p.z).fold(f32::INFINITY, f32::min);
    let reach = flat.iter().map(|p| p.truncate().distance(mid.truncate())).fold(0.0, f32::max);
    // Only points the largest tilt can bring to the plane matter.
    let near: Vec<Vec3> = flat.iter().filter(|p| p.z <= low + 2.0 * MAX_REST_SLOPE * reach).map(|p| Vec3::new(p.x - mid.x, p.y - mid.y, p.z)).collect();
    let height = |a: f32, b: f32| near.iter().map(|p| p.z - a * p.x - b * p.y).fold(f32::INFINITY, f32::min);
    let highest = |f: &dyn Fn(f32) -> f32| {
        let (mut lo, mut hi) = (-MAX_REST_SLOPE, MAX_REST_SLOPE);
        for _ in 0..22 {
            let (x, y) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if f(x) < f(y) {
                lo = x;
            } else {
                hi = y;
            }
        }
        0.5 * (lo + hi)
    };
    let slope_b = |a: f32| highest(&|b| height(a, b));
    let a = highest(&|a| height(a, slope_b(a)));
    let b = slope_b(a);
    // The plane found becomes the table: its normal turns onto `up`, its middle comes to height 0.
    let turn = Quat::from_rotation_arc((up - e1 * a - e2 * b).normalize(), up);
    let pivot = e1 * mid.x + e2 * mid.y + up * (height(a, b) - table.d);
    Some(rigid(turn, pivot - up * height(a, b) - turn * pivot))
}

/// `pose` (target <- source) of a part turned over between the passes with the tilt and height its
/// table gives: the face one pass sees lay on the table of the other. The band the passes share
/// holds the part only loosely in those directions. `None` without a table.
pub(crate) fn rested(pose: &Transform, source: &PassCloud, target: &PassCloud, src: &[Oriented], tgt: &[Oriented]) -> Option<Transform> {
    if let Some(table) = &target.support {
        let m = pose.to_mat4();
        return Some(compose(&rest_on(src.iter().map(|p| m.transform_point3(p.0)), table)?, pose));
    }
    let table = source.support.as_ref()?;
    let back = pose.inverse();
    let m = back.to_mat4();
    Some(compose(&rest_on(tgt.iter().map(|p| m.transform_point3(p.0)), table)?, &back).inverse())
}

/// What turns `base` into `pose`, as the [`Symmetry`] nearest to it about the target's dominant
/// surface normal `n1`.
pub(crate) fn turn_between(base: &Transform, pose: &Transform, n1: Vec3) -> Symmetry {
    let turn = pose.rotation * base.rotation.inverse();
    let helper = if n1.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let e1 = n1.cross(helper).normalize();
    let e2 = n1.cross(e1);
    let moved = turn * e1;
    let angle = moved.dot(e2).atan2(moved.dot(e1)).to_degrees();
    if (turn * n1).dot(n1) >= 0.0 {
        Symmetry::Spin { degrees: angle.rem_euclid(360.0) }
    } else {
        // A half turn about the axis at `a` takes e1 to 2a.
        Symmetry::Flip { axis_degrees: (0.5 * angle).rem_euclid(180.0) }
    }
}

/// Lengths of the two outlines along the long axis this far apart: one pass misses an end, mm.
const MISSING_END_MM: f32 = 3.0;
/// Depth of the slab at an end of a pass in which its end wall is looked for, mm.
const END_SLAB_MM: f32 = 2.0;
/// An end with a smaller share of its slab facing out of it has no end wall: the pass stops there.
const OPEN_END_SHARE: f32 = 0.2;
/// Step of the shifts along the long axis, mm.
const END_STEP_MM: f32 = 1.0;
/// Shifts of one turn closer than this are one start, mm.
const SHIFT_APART_MM: f32 = 3.0;
/// Peaks of the inner walls' agreement taken per turn and axis, beside the two ways of bringing
/// the ends together.
const PEAKS_PER_TURN: usize = 2;
/// Walls this close to an end of their pass along the axis are its end walls; those further in
/// belong to holes, steps and marks, mm.
const END_WALL_MM: f32 = 4.0;
/// Shifted starts handed on at most of each kind (ends brought together, inner walls on each
/// other), over all turns. The turns about the middle of the pass are not counted.
const SHIFTED_KEPT: usize = 6;
/// Fewer points on inner walls than this say nothing.
const MIN_INNER_WALL: usize = 8;
/// Points of the moved pass looked at for the wall agreement, about.
const END_PROBES: usize = 1500;
/// Points lower than this over a pass's table are the table, not the part, mm.
const TABLE_MM: f32 = 1.0;
/// Shifts across the long axis tried beside bringing the two middles onto each other, mm.
const ACROSS_MM: [f32; 5] = [0.0, -2.0, 2.0, -4.0, 4.0];

/// The points of a pass that are not its table, at most about 20 000.
fn of_the_part(points: &[Oriented], table: Option<Plane>) -> Vec<Oriented> {
    let above: Vec<Oriented> = points.iter().filter(|(p, _)| table.is_none_or(|t| p.dot(t.normal) + t.d > TABLE_MM)).copied().collect();
    let step = (above.len() / 20_000).max(1);
    above.into_iter().step_by(step).collect()
}

/// The two directions across `up` that the side walls of a pass face, the axes of its outline:
/// the commonest wall direction, taken modulo a quarter turn, and the one across it. A part
/// with an end missing can be about square, so the spread of its points does not tell them.
fn wall_axes(points: &[Oriented], up: Vec3) -> [Vec3; 2] {
    let e1 = up.any_orthonormal_vector();
    let e2 = up.cross(e1);
    const BINS: usize = 90;
    let mut count = [0u32; BINS];
    for (_, n) in points {
        let flat = Vec2::new(n.dot(e1), n.dot(e2));
        if flat.length_squared() > 0.81 {
            let angle = flat.y.atan2(flat.x).rem_euclid(std::f32::consts::FRAC_PI_2);
            count[(angle / std::f32::consts::FRAC_PI_2 * BINS as f32) as usize % BINS] += 1;
        }
    }
    let smooth = |k: usize| (0..7).map(|j| count[(k + BINS + j - 3) % BINS]).sum::<u32>();
    let peak = (0..BINS).rev().max_by_key(|&k| smooth(k)).unwrap_or(0);
    // The mean angle of the walls round the peak.
    let (mut sum, mut weight) = (0.0f32, 0u32);
    for j in 0..7 {
        let c = count[(peak + BINS + j - 3) % BINS];
        sum += c as f32 * (peak as f32 + j as f32 - 2.5);
        weight += c;
    }
    let angle = sum / weight.max(1) as f32 / BINS as f32 * std::f32::consts::FRAC_PI_2;
    let first = e1 * angle.cos() + e2 * angle.sin();
    [first, up.cross(first)]
}

/// Where the points begin and end along `axis`, single strays aside.
fn extent_along(points: &[Oriented], axis: Vec3) -> (f32, f32) {
    let mut a: Vec<f32> = points.iter().map(|(p, _)| p.dot(axis)).collect();
    if a.is_empty() {
        return (0.0, 0.0);
    }
    let low = (a.len() - 1) / 200;
    let high = a.len() - 1 - low;
    let first = *a.select_nth_unstable_by(low, f32::total_cmp).1;
    let last = *a.select_nth_unstable_by(high, f32::total_cmp).1;
    (first, last)
}

/// Whether the low and the high end of the pass along `axis` have no wall: it may only be where
/// the scan stops.
fn open_ends(points: &[Oriented], axis: Vec3) -> [bool; 2] {
    let (low, high) = extent_along(points, axis);
    [(low, -1.0f32), (high, 1.0)].map(|(end, side)| {
        let (mut all, mut walls) = (0usize, 0usize);
        for (p, n) in points {
            if (end - p.dot(axis)) * side <= END_SLAB_MM {
                all += 1;
                walls += usize::from(n.dot(axis) * side > 0.7);
            }
        }
        (walls as f32) < OPEN_END_SHARE * all as f32
    })
}

/// Starts (target <- source) for turned placements of a part whose end may be missing in a pass:
/// the turn then has to be moved along the part, by up to the length that is missing.
///
/// A half turn about the overlap keeps what was scanned where it is, not the part: with an end
/// missing, the two middles lie apart. The turns looked at are the half turns about the surface
/// normal and about the two axes of the target's outline ([`wall_axes`]), all about the middle of
/// the moved pass, and the `over` starts of a part turned over. Each is moved along the axes so
/// that the low ends, or the high ends, of the two outlines meet, and to where most of the walls
/// facing along the axis (end walls, the walls of holes) lie on each other. Empty unless the
/// outlines say that an end may be missing: their lengths differ, or one stops without an end wall.
pub(crate) fn turned_and_moved(source: &PassCloud, target: &PassCloud, src: &[Oriented], tgt: &[Oriented], base: &Transform, over: &[Transform], up: Vec3) -> Vec<Transform> {
    let (part_s, part_t) = (of_the_part(src, source.support), of_the_part(tgt, target.support));
    if part_s.len() < 100 || part_t.len() < 100 {
        return Vec::new();
    }
    let placed = |turn: &Transform| -> Vec<Oriented> {
        let m = turn.to_mat4();
        part_s.iter().map(|(p, n)| (m.transform_point3(*p), turn.rotation * *n)).collect()
    };
    let axes = wall_axes(&part_t, up);
    let moved = placed(base);
    let missing = axes.iter().any(|&axis| {
        let ((t_low, t_high), (s_low, s_high)) = (extent_along(&part_t, axis), extent_along(&moved, axis));
        ((t_high - t_low) - (s_high - s_low)).abs() > MISSING_END_MM || open_ends(&part_t, axis).contains(&true) || open_ends(&moved, axis).contains(&true)
    });
    if !missing {
        return Vec::new();
    }
    // The turns go about the middle of the moved pass.
    let centre = moved.iter().map(|p| p.0).sum::<Vec3>() / moved.len() as f32;
    let about_middle: Vec<Transform> = [up, axes[0], axes[1]].into_iter().map(|axis| compose(&about(axis, std::f32::consts::PI, centre), base)).collect();
    let mut turns = about_middle.clone();
    turns.extend_from_slice(over);
    let shifted: Vec<[Vec<(f32, Transform)>; 2]> = axes
        .iter()
        .map(|&along| (along, up.cross(along)))
        .flat_map(|(along, across)| turns.iter().map(move |turn| (along, across, turn)))
        .collect::<Vec<_>>()
        .into_par_iter()
        .map(|(along, across, turn)| shifts_along(&part_t, &placed(turn), along, across, up).map(|kind| kind.into_iter().map(|(value, shift)| (value, rigid(turn.rotation, turn.translation + shift))).collect()))
        .collect();
    let mut out = about_middle;
    for kind in 0..2 {
        let mut best: Vec<(f32, Transform)> = shifted.iter().flat_map(|s| s[kind].iter().copied()).collect();
        best.sort_by(|a, b| b.0.total_cmp(&a.0));
        out.extend(best.into_iter().take(SHIFTED_KEPT).map(|(_, t)| t));
    }
    out
}

/// The shifts of a turned pass (`at`, in the target's frame) along `along` that are worth a start,
/// with the share of walls facing along the axis that then lie on the target's: first the ways of
/// bringing the ends of the two outlines together, judged on all those walls, then the best
/// agreements of the inner walls (holes, steps, marks), judged on these alone. The end walls
/// outweigh them by far, and where the ends of the part are missing in turn only they tell.
fn shifts_along(part_t: &[Oriented], at: &[Oriented], along: Vec3, across: Vec3, up: Vec3) -> [Vec<(f32, Vec3)>; 2] {
    // Cells along, across and up, a little wider than each wall, and which way the wall faces.
    let key = |p: Vec3, side: bool| {
        let (a, b, c) = (p.dot(along) / END_STEP_MM, p.dot(across) / 2.0, p.dot(up) / 2.0);
        (a.floor() as i32, b.floor() as i32, c.floor() as i32, side)
    };
    let (t_low, t_high) = extent_along(part_t, along);
    let (low, high) = extent_along(at, along);
    // Not at an end that has a wall. Where a pass just stops, what is there belongs to a hole or a
    // mark as much as anything further in does.
    let (t_open, open) = (open_ends(part_t, along), open_ends(at, along));
    let inner = |p: Vec3, low: f32, high: f32, open: [bool; 2]| (open[0] || p.dot(along) - low > END_WALL_MM) && (open[1] || high - p.dot(along) > END_WALL_MM);
    let mut walls = std::collections::HashSet::new();
    let mut inner_walls = std::collections::HashSet::new();
    for &(p, n) in part_t {
        let facing = n.dot(along);
        if facing.abs() > 0.7 {
            let k = key(p, facing > 0.0);
            let within = inner(p, t_low, t_high, t_open);
            for a in -1..=1 {
                for b in -1..=1 {
                    for c in -1..=1 {
                        let cell = (k.0 + a, k.1 + b, k.2 + c, k.3);
                        walls.insert(cell);
                        if within {
                            inner_walls.insert(cell);
                        }
                    }
                }
            }
        }
    }
    let reach = 0.9 * (t_high - t_low).max(high - low);
    let steps = (reach / END_STEP_MM).ceil().min(300.0) as i32;
    // Across the axis the outlines are about whole: middle on middle, or a little aside.
    let ((a_low, a_high), (b_low, b_high)) = (extent_along(at, across), extent_along(part_t, across));
    let middle = 0.5 * (b_low + b_high) - 0.5 * (a_low + a_high);
    let thin = |points: Vec<Oriented>| -> Vec<Oriented> { points.iter().step_by((points.len() / END_PROBES).max(1)).copied().collect() };
    let facing: Vec<Oriented> = at.iter().filter(|(_, n)| n.dot(along).abs() > 0.7).copied().collect();
    let inner_facing = thin(facing.iter().filter(|(p, _)| inner(*p, low, high, open)).copied().collect());
    let facing = thin(facing);
    // The share of the moved walls that lies on the target's at a shift, and the shift across
    // that gives it.
    let meet = |ends: &[Oriented], on: &std::collections::HashSet<(i32, i32, i32, bool)>, d: f32| {
        ACROSS_MM
            .iter()
            .map(|e| {
                let shift = along * d + across * (middle + e);
                let hits = ends.iter().filter(|(p, n)| on.contains(&key(*p + shift, n.dot(along) > 0.0))).count();
                (hits as f32 / ends.len().max(1) as f32, shift)
            })
            .fold((0.0, along * d + across * middle), |best: (f32, Vec3), next| if next.0 > best.0 { next } else { best })
    };
    let mut ends: Vec<(f32, Vec3)> = Vec::new();
    if ((t_high - t_low) - (high - low)).abs() > MISSING_END_MM {
        ends.extend([t_low - low, t_high - high].iter().filter(|d| d.abs() <= reach).map(|&d| meet(&facing, &walls, d)));
    }
    let mut peaks: Vec<(f32, i32)> = Vec::new();
    if inner_facing.len() >= MIN_INNER_WALL && !inner_walls.is_empty() {
        let agreement: Vec<f32> = (-steps..=steps).map(|k| meet(&inner_facing, &inner_walls, k as f32 * END_STEP_MM).0).collect();
        peaks = (0..agreement.len())
            .filter(|&k| agreement[k] > 0.0 && (k == 0 || agreement[k] >= agreement[k - 1]) && (k + 1 == agreement.len() || agreement[k] > agreement[k + 1]))
            .map(|k| (agreement[k], k as i32 - steps))
            .collect();
        peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
    }
    let mut taken: Vec<i32> = Vec::new();
    let mut inside: Vec<(f32, Vec3)> = Vec::new();
    for (_, k) in peaks {
        if inside.len() < PEAKS_PER_TURN && taken.iter().all(|&j| (j - k).abs() as f32 * END_STEP_MM >= SHIFT_APART_MM) {
            taken.push(k);
            inside.push(meet(&inner_facing, &inner_walls, k as f32 * END_STEP_MM));
        }
    }
    [ends, inside]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plate(w: f32, h: f32, n: usize) -> Vec<Oriented> {
        let mut rng = crate::cloud::Rng::new(5);
        (0..n).map(|_| (Vec3::new((rng.unit() - 0.5) * w, (rng.unit() - 0.5) * h, 0.0), Vec3::Z)).collect()
    }

    #[test]
    fn a_plate_gets_spins_and_flips_about_its_overlap() {
        let pts = plate(80.0, 60.0, 8000);
        let index = Index::new(pts.iter().map(|p| p.0).collect());
        let alts = alternates(&pts, &pts, &index, &Transform::default(), 1.5);
        assert_eq!(alts.iter().filter(|a| matches!(a.1, Symmetry::Spin { .. })).count(), 3);
        assert_eq!(alts.iter().filter(|a| matches!(a.1, Symmetry::Flip { .. })).count(), 12);
        // A half turn about the normal through the overlap's centre keeps the plate in its plane.
        let (spin, _) = alts.iter().find(|a| a.1 == Symmetry::Spin { degrees: 180.0 }).unwrap();
        let p = spin.transform_point3(Vec3::new(10.0, 5.0, 0.0));
        assert!(p.z.abs() < 1e-3 && (p.x + 10.0).abs() < 2.0 && (p.y + 5.0).abs() < 2.0, "{p}");
        // A flip turns the plate over: its normal now points down.
        let (flip, _) = alts.iter().find(|a| matches!(a.1, Symmetry::Flip { .. })).unwrap();
        assert!((flip.rotation * Vec3::Z).z < -0.99);
    }

    /// A flat sheet with 0.4 mm discs, `keep` choosing the part in x.
    fn sheet(keep: impl Fn(f32) -> bool, seed: u64) -> Vec<Oriented> {
        const DISCS: [(f32, f32); 5] = [(-30.0, 15.0), (-8.0, -20.0), (6.0, 12.0), (24.0, -10.0), (35.0, 25.0)];
        let mut rng = crate::cloud::Rng::new(seed);
        (0..40_000)
            .filter_map(|_| {
                let (x, y) = (-50.0 + rng.unit() * 100.0, -40.0 + rng.unit() * 80.0);
                let proud = DISCS.iter().any(|&(dx, dy)| (x - dx).hypot(y - dy) < 5.0);
                keep(x).then(|| (Vec3::new(x, y, if proud { 0.4 } else { 0.0 } + 0.02 * rng.normal()), Vec3::Z))
            })
            .collect()
    }

    #[test]
    fn the_slide_search_finds_where_the_stickers_agree() {
        // Two halves of a sheet that overlap over 40 mm; the second is placed 25 mm and 8 mm off.
        let left = sheet(|x| x <= 20.0, 1);
        let right = sheet(|x| x >= -20.0, 2);
        let start = rigid(Quat::IDENTITY, Vec3::new(-25.0, 8.0, 0.0));
        let found = slide_search(&right, &left, &start, Vec3::Z);
        assert!(!found.is_empty());
        let off = |t: &Transform| t.translation.truncate().length();
        eprintln!("{:?}", found.iter().map(off).collect::<Vec<_>>());
        // The best one puts the sheet back (translation about zero).
        assert!(off(&found[0]) < 1.5, "best slide leaves {} mm", off(&found[0]));
        assert!(found[0].translation.z.abs() < 0.1, "{}", found[0].translation.z);
        // The plain overlap alone (no stickers) would not fix it: a bare sheet gives no peak
        // better than the others, and the result of a search is never more than the budget.
        assert!(found.len() <= SLIDE_KEEP);
    }

    #[test]
    fn an_empty_target_gets_nothing() {
        let pts = plate(10.0, 10.0, 10);
        let index = Index::new(pts.iter().map(|p| p.0).collect());
        assert!(alternates(&pts, &pts, &index, &Transform::default(), 1.5).is_empty());
    }

    /// A 60 x 30 x 10 mm block with a lug on one side of one end, from above (`up` 1) or below
    /// (-1): the face and 7 mm of every side wall.
    fn block(up: f32) -> PassCloud {
        let mut rng = crate::cloud::Rng::new(9);
        let inside = |x: f32, y: f32| (x.abs() <= 30.0 && y.abs() <= 15.0) || (x > 18.0 && x <= 30.0 && y > 0.0 && y <= 25.0);
        let mut points: Vec<Oriented> = Vec::new();
        while points.len() < 9000 {
            let (x, y) = (rng.unit() * 60.0 - 30.0, rng.unit() * 40.0 - 15.0);
            if inside(x, y) {
                points.push((Vec3::new(x, y, 5.0 * up), Vec3::Z * up));
            }
        }
        let corners = [(-30.0, -15.0), (30.0, -15.0), (30.0, 25.0), (18.0, 25.0), (18.0, 15.0), (-30.0, 15.0)];
        for (k, &(x0, y0)) in corners.iter().enumerate() {
            let (a, b) = (Vec3::new(x0, y0, 0.0), corners[(k + 1) % corners.len()]);
            let along = Vec3::new(b.0, b.1, 0.0) - a;
            let out = along.cross(Vec3::Z).normalize();
            for _ in 0..(along.length() * 35.0) as usize {
                points.push((a + along * rng.unit() + Vec3::Z * up * (5.0 - 7.0 * rng.unit()), out));
            }
        }
        PassCloud { points, views: Vec::new(), support: Some(Plane::through(Vec3::Z * -5.0 * up, Vec3::Z * up)) }
    }

    fn moved(pass: &PassCloud, t: &Transform) -> PassCloud {
        let points = pass.points.iter().map(|&(p, n)| (t.transform_point3(p), t.rotation * n)).collect();
        let support = pass.support.map(|s| Plane::through(t.transform_point3(s.normal * -s.d), t.rotation * s.normal));
        PassCloud { points, views: Vec::new(), support }
    }

    #[test]
    fn a_part_turned_over_gets_a_start_near_its_place() {
        let top = block(1.0);
        let own = rigid(Quat::from_rotation_x(std::f32::consts::PI) * Quat::from_rotation_z(0.8), Vec3::new(30.0, -12.0, 4.0));
        let bottom = moved(&block(-1.0), &own);
        let index = Index::new(top.points.iter().map(|p| p.0).collect());
        let nearest = |source: &PassCloud, target: &PassCloud| {
            turned_over(source, target, &source.points, &target.points, &index, 1.5)
                .iter()
                .map(|t| crate::Agreement::between(t, &own.inverse(), &crate::probe(&source.points, 500)))
                .min_by(|a, b| a.offset_mm.total_cmp(&b.offset_mm))
                .expect("a start")
        };
        let with_table = nearest(&bottom, &top);
        assert!(with_table.within(4.0, 2.0), "{with_table:?}");
        // Without any table the height is found where most of the walls meet.
        let bare = |p: &PassCloud| PassCloud { support: None, ..p.clone() };
        let without = nearest(&bare(&bottom), &bare(&top));
        assert!(without.within(4.0, 3.0), "{without:?}");
    }

    #[test]
    fn a_thin_sheet_gets_no_turned_over_start() {
        let sheet = PassCloud { points: plate(80.0, 60.0, 8000), ..Default::default() };
        let index = Index::new(sheet.points.iter().map(|p| p.0).collect());
        assert!(turned_over(&sheet, &sheet, &sheet.points, &sheet.points, &index, 1.5).is_empty());
    }

    #[test]
    fn a_turned_over_part_is_set_down_on_the_table() {
        let (top, bottom) = (block(1.0), block(-1.0));
        // 1.5 degrees tilted and 0.6 mm up; the right pose is the identity.
        let off = rigid(Quat::from_axis_angle(Vec3::new(0.6, 0.8, 0.0), 1.5f32.to_radians()), Vec3::new(0.0, 0.0, 0.6));
        let bare = |p: &PassCloud| PassCloud { support: None, ..p.clone() };
        for (source, target) in [(bare(&bottom), top.clone()), (bottom.clone(), bare(&top))] {
            let t = rested(&off, &source, &target, &source.points, &target.points).expect("a table");
            let (turn, up) = (crate::rotation_angle(t.rotation, Quat::IDENTITY).to_degrees(), t.transform_point3(Vec3::ZERO).z);
            assert!(turn < 0.1 && up.abs() < 0.1, "{turn} deg, {up} mm");
        }
        assert!(rested(&off, &bare(&bottom), &bare(&top), &bottom.points, &top.points).is_none());
    }

    #[test]
    fn a_missing_end_moves_the_half_turn_along_the_part() {
        // Each pass misses one end of the block, so the two are about as long: only the step at
        // the lug (x = 18), which both see, tells where the moving pass belongs.
        let whole = block(1.0);
        let keep = |from: f32, to: f32| PassCloud { points: whole.points.iter().copied().filter(|(p, _)| p.x >= from && p.x <= to).collect(), ..whole.clone() };
        let (target, part) = (keep(-30.0, 22.0), keep(-18.0, 30.0));
        let own = rigid(Quat::from_rotation_z(0.8), Vec3::new(30.0, -12.0, 4.0));
        let source = moved(&part, &own);
        let right = own.inverse();
        // Half round, with the cut ends on each other.
        let wrong = compose(&about(Vec3::Z, std::f32::consts::PI, Vec3::new(2.0, 0.0, 0.0)), &right);
        let found = turned_and_moved(&source, &target, &source.points, &target.points, &wrong, &[], Vec3::Z);
        let best = found.iter().map(|t| crate::Agreement::between(t, &right, &crate::probe(&source.points, 500))).min_by(|a, b| a.offset_mm.total_cmp(&b.offset_mm));
        assert!(best.expect("starts").within(3.0, 2.0), "{best:?}");
    }

    #[test]
    fn whole_passes_get_no_moved_starts() {
        let whole = block(1.0);
        let found = turned_and_moved(&whole, &whole, &whole.points, &whole.points, &Transform::default(), &[], Vec3::Z);
        assert!(found.is_empty(), "{}", found.len());
    }

    #[test]
    fn only_the_rim_of_a_plate_is_on_the_edge() {
        let pts = plate(60.0, 40.0, 12_000);
        let index = Index::new(pts.iter().map(|p| p.0).collect());
        let edge = on_the_edge(&pts, &index, 2.5);
        let rim = |p: Vec3| (30.0 - p.x.abs()).min(20.0 - p.y.abs());
        let share = |near: std::ops::Range<f32>| {
            let of: Vec<bool> = pts.iter().zip(&edge).filter(|((p, _), _)| near.contains(&rim(*p))).map(|(_, e)| *e).collect();
            of.iter().filter(|e| **e).count() as f32 / of.len() as f32
        };
        assert!(share(0.0..0.3) > 0.95 && share(2.5..20.0) < 0.02, "{} {}", share(0.0..0.3), share(2.5..20.0));
    }
}
