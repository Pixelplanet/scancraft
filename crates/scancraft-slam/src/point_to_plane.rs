//! Robust point-to-plane ICP (Gauss-Newton on SE(3), small-angle linearisation), and the joint
//! colour+geometry fit of the colour-geometry plan (stages S3/S4,
//! `docs/reports/2026-12-22-colour-geometry-s2.md`): the same Gauss-Newton with additional
//! colour rows — the reprojection error of the frame's colour observations — weighted against
//! the geometric rows by `lambda_c = kappa * sigma_g^2 / sigma_c^2`.
//!
//! Bit identity: [`align`] delegates to the same internal function with no colour terms, which
//! adds no float operations, so its results are bit-for-bit the old ones.

use glam::{DMat3, DQuat, DVec2, DVec3, Quat, Vec2, Vec3};
use kiddo::{ImmutableKdTree, SquaredEuclidean};
use scancraft_core::{ColorCamera, Transform};

use crate::colour_constraints::ColourConstraints;

/// Oriented target surface with a nearest-neighbour index.
pub struct PlaneTarget {
    points: Vec<[f32; 3]>,
    normals: Vec<Vec3>,
    tree: ImmutableKdTree<f32, 3>,
}

impl PlaneTarget {
    pub fn new(points: Vec<Vec3>, normals: Vec<Vec3>) -> Self {
        let points: Vec<[f32; 3]> = points.iter().map(|p| p.to_array()).collect();
        // kiddo's immutable tree panics when many points share one coordinate on an axis (e.g. a
        // perfectly flat, axis-aligned surface). Break exact ties with a deterministic jitter of
        // about a micrometre, far below sensor precision; lookups still return the true points.
        let jittered: Vec<[f32; 3]> = points
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let h = (i as u32).wrapping_mul(2654435761);
                let j = |shift: u32| ((h >> shift) & 0xff) as f32 * 4e-6;
                [p[0] + j(0), p[1] + j(8), p[2] + j(16)]
            })
            .collect();
        let tree = ImmutableKdTree::new_from_slice(&jittered);
        Self { points, normals, tree }
    }

    /// Whether `w` lies on the target: near a point of it (4 mm) and within `mm` of its surface.
    pub(crate) fn explains(&self, w: Vec3, mm: f32) -> bool {
        let (d_sq, i) = self.nearest(w);
        d_sq <= 16.0 && self.normals[i].dot(w - Vec3::from_array(self.points[i])).abs() <= mm
    }

    pub fn len(&self) -> usize {
        self.points.len()
    }

    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    fn nearest(&self, p: Vec3) -> (f32, usize) {
        let nn = self.tree.nearest_one::<SquaredEuclidean>(&p.to_array());
        (nn.distance, nn.item as usize)
    }
}

impl std::fmt::Debug for PlaneTarget {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PlaneTarget({} points)", self.len())
    }
}

#[derive(Debug, Clone, Copy)]
pub struct AlignResult {
    pub pose: Transform,
    /// Source points with a correspondence within the final gate.
    pub inliers: usize,
    /// RMS point-to-plane distance of those inliers, mm.
    pub rmse_mm: f32,
    /// `inliers / source points`.
    pub inlier_ratio: f32,
}

/// The colour rows of one joint fit: the frame's observations plus the weights that balance
/// them against the geometric rows.
pub struct ColourTerms<'a> {
    pub c: &'a ColourConstraints,
    /// `lambda_c = kappa * sigma_g^2 / sigma_c^2` (mm^2/px^2): the weight of one colour row
    /// against one geometric row.
    pub lambda: f64,
    /// Colour Huber threshold, px (`huber_sigmas * sigma_c`).
    pub huber_px: f64,
    /// Colour gate per ICP gate index, px; the last value is reused beyond the list.
    pub gates_px: &'a [f64],
    /// Gate for the support / RMS diagnostics at the final pose, px.
    pub support_gate_px: f64,
    /// Surface information in a direction counts only above this share of the best-seen
    /// direction's (see [`drop_surface_noise`]).
    pub surface_floor: f64,
    /// Per source point: its depth pixel shows the same as at an earlier keyframe, although the
    /// image changed elsewhere. Such a point may be the static background: it holds a pose that
    /// explains it, but neither pulls at one that does not nor counts in its misfit.
    pub unmoved: Option<&'a [bool]>,
}

/// Diagnostics of a joint fit (logging and `colour_diag.csv` only; never a tracking decision
/// by itself).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointDiag {
    /// Observations within `support_gate_px` of the final pose.
    pub colour_support: u32,
    /// Their RMS reprojection error, px.
    pub colour_rms_px: f32,
    /// `lambda_min / lambda_max` of the re-centred geometric Hessian of the last iteration: how
    /// weak the weakest observed direction is (a spin about a revolved surface's axis reads
    /// near zero). NaN when no iteration ran.
    pub weak_ratio: f32,
    /// Of the total information (geometry + colour) along the weakest geometric eigenvector,
    /// the share that comes from the colour rows. NaN when no iteration ran.
    pub spin_dir_info_share: f32,
}

impl Default for JointDiag {
    fn default() -> Self {
        Self { colour_support: 0, colour_rms_px: f32::NAN, weak_ratio: f32::NAN, spin_dir_info_share: f32::NAN }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct JointResult {
    pub geometry: AlignResult,
    pub diag: JointDiag,
    /// Mean squared distance to the model along its normal over the points that have model
    /// surface near them ([`MISFIT_REACH_MM`]), each at most [`MISFIT_CAP_MM`] squared; mm^2.
    /// Points without model surface near them are left out: they show new surface, which every
    /// real motion brings in, and charging for them would favour "no motion".
    pub misfit_mm2: f64,
    /// Points counted in `misfit_mm2`.
    pub comparable: usize,
    /// Information (the Gauss-Newton Hessian of the last iteration, mm^-2 at 1 mm noise) of the
    /// surface and of the colour rows about the frame's centroid, rotation scaled by the frame's
    /// RMS radius, so all six directions read in mm of motion at the surface.
    pub surface_info: Mat6,
    pub colour_info: Mat6,
    /// The surface's pull at the pose, in the units of `surface_info`: `surface_info y = surface_pull`
    /// is the motion the surface alone asks for. With the centre (world) and radius of those units.
    pub surface_pull: [f64; 6],
    pub centre: Vec3,
    pub radius: f64,
}

impl JointResult {
    /// What the surface says about the pose without the share that is noise of its normals (see
    /// [`drop_surface_noise`]); `mm2` is the variance of one surface point.
    pub(crate) fn surface_hold(&self, floor: f64, mm2: f64) -> crate::landmark_depth::SurfaceHold {
        let (mut info, mut pull) = (self.surface_info, self.surface_pull);
        drop_surface_noise(&mut info, &mut pull, &self.surface_info, &self.surface_pull, floor);
        crate::landmark_depth::SurfaceHold { centre: self.centre, radius: self.radius, info: info.map(|r| r.map(|v| v / mm2)), pull: pull.map(|v| v / mm2) }
    }
}

/// Row-major 6x6 f64 matrix.
pub type Mat6 = [[f64; 6]; 6];

/// An unmoved point ([`ColourTerms::unmoved`]) takes part in a fit only while it is this close to
/// the model surface, mm.
const UNMOVED_REACH_MM: f64 = 1.0;

/// See [`JointResult::misfit_mm2`].
pub const MISFIT_REACH_MM: f32 = 8.0;
pub const MISFIT_CAP_MM: f64 = 2.0;

/// Aligns oriented `source` points (sensor frame) to `target` (world frame), starting at `guess`.
/// `gates_mm` is the coarse-to-fine schedule of correspondence distances; each stage runs
/// `iterations` Gauss-Newton steps or until the update is negligible.
pub fn align(source: &[(Vec3, Vec3)], target: &PlaneTarget, guess: Transform, gates_mm: &[f32], iterations: usize) -> AlignResult {
    align_impl(source, target, guess, gates_mm, iterations, None).geometry
}

/// [`align`] with colour rows: the pose is decided by geometry and colour together. With
/// `colour = None` the result is bit-identical to [`align`].
pub fn align_joint(
    source: &[(Vec3, Vec3)],
    target: &PlaneTarget,
    guess: Transform,
    gates_mm: &[f32],
    iterations: usize,
    colour: Option<&ColourTerms>,
) -> JointResult {
    align_impl(source, target, guess, gates_mm, iterations, colour)
}

// ---------------------------------------------------------------------------
// Colour row math (stage S3 of the plan)
// ---------------------------------------------------------------------------

/// Row-major 3x3 f64 matrix.
type Mat3 = [[f64; 3]; 3];

fn mat3_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for (i, row) in out.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

fn mat3_vec(m: &Mat3, v: DVec3) -> DVec3 {
    DVec3::new(
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    )
}

fn mat3_transpose(m: &Mat3) -> Mat3 {
    [[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]]
}

fn mat3_from_dmat(m: DMat3) -> Mat3 {
    let c = m.to_cols_array(); // column-major, flat
    [[c[0], c[3], c[6]], [c[1], c[4], c[7]], [c[2], c[5], c[8]]]
}

/// The cross-product matrix: `skew(v) * w == v.cross(w)`.
fn skew(v: DVec3) -> Mat3 {
    [[0.0, -v.z, v.y], [v.z, 0.0, -v.x], [-v.y, v.x, 0.0]]
}

/// The scanner-frame -> depth-optical-frame axis swap as a matrix
/// (`scancraft_core::scanner_to_optical`: (x, y, z) -> (x, -z, y)).
fn scanner_to_optical_mat() -> Mat3 {
    [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]]
}

/// `camera.rotation * Mo` as f64 rows: the constant part of the sensor->colour map
/// (`c = Lc * s + camera.translation`, affine in the sensor-frame point `s`).
fn colour_lc(camera: &ColorCamera) -> Mat3 {
    let r = camera.rotation;
    let cr: Mat3 = [
        [r.row(0).x as f64, r.row(0).y as f64, r.row(0).z as f64],
        [r.row(1).x as f64, r.row(1).y as f64, r.row(1).z as f64],
        [r.row(2).x as f64, r.row(2).y as f64, r.row(2).z as f64],
    ];
    mat3_mul(&cr, &scanner_to_optical_mat())
}

/// One colour row at the current pose: the reprojection residual (px) and its Jacobian (2x6)
/// under the update rule `R <- exp(w) R, t <- exp(w) t + v`.
///
/// `b` = `Lc * R^T` (per iteration), `cam_t` the camera translation, `skew_m` = `[m]_x` for the
/// observation's world point `m` (both constant per frame), `trans` the current translation.
/// Derived in the plan (S3b): with `s = R^T (m - t)`, `c = Lc s + cam_t`,
/// `r = fx (c.xy/c.z - norm)`, `ds/dw = R^T [m]_x`, `ds/dv = -R^T`, so
/// `J = dr/dc * [b [m]_x | -b]`. `None` when the point is behind the colour camera (c.z <= 1 mm).
#[allow(clippy::too_many_arguments)]
fn colour_row(b: &Mat3, cam_t: DVec3, trans: DVec3, fx: f64, m: DVec3, skew_m: &Mat3, norm: Vec2) -> Option<(DVec2, [[f64; 6]; 2])> {
    let d = m - trans;
    let c = mat3_vec(b, d) + cam_t;
    if c.z <= 1.0 {
        return None;
    }
    let r = DVec2::new(fx * (c.x / c.z - norm.x as f64), fx * (c.y / c.z - norm.y as f64));
    // dr/dc (2x3)
    let cz = c.z;
    let drdc = [[fx / cz, 0.0, -fx * c.x / (cz * cz)], [0.0, fx / cz, -fx * c.y / (cz * cz)]];
    // A = dr/dc * b (2x3)
    let mut a = [[0.0; 3]; 2];
    for i in 0..2 {
        for j in 0..3 {
            a[i][j] = drdc[i][0] * b[0][j] + drdc[i][1] * b[1][j] + drdc[i][2] * b[2][j];
        }
    }
    // J = [A * [m]_x | -A] (2x6)
    let mut j = [[0.0; 6]; 2];
    for i in 0..2 {
        for k in 0..3 {
            j[i][k] = a[i][0] * skew_m[0][k] + a[i][1] * skew_m[1][k] + a[i][2] * skew_m[2][k];
            j[i][k + 3] = -a[i][k];
        }
    }
    Some((r, j))
}

/// [`colour_row`] in the units of [`JointResult::surface_info`]: the small motion `y` turns the
/// frame about `centre` (times `radius`) and shifts it.
pub(crate) fn centred_colour_row(camera: &ColorCamera, pose: &Transform, world: Vec3, norm: Vec2, centre: Vec3, radius: f64) -> Option<(DVec2, [[f64; 6]; 2])> {
    let (m, rot, trans) = (world.as_dvec3(), pose.rotation.as_dquat(), pose.translation.as_dvec3());
    let b = mat3_mul(&colour_lc(camera), &mat3_transpose(&mat3_from_dmat(DMat3::from_quat(rot))));
    let (r, j) = colour_row(&b, camera.translation.as_dvec3(), trans, camera.intrinsics.fx as f64, m, &skew(m), norm)?;
    let to = recentre_matrix(centre.as_dvec3(), radius);
    Some((r, j.map(|row| std::array::from_fn(|c| (0..6).map(|a| row[a] * to[a][c]).sum()))))
}

/// Per-frame prepared constants of the colour rows.
struct ColourRows<'a> {
    terms: &'a ColourTerms<'a>,
    lc: Mat3,
    cam_t: DVec3,
    fx: f64,
    /// `[m]_x` per observation (constant per frame).
    skews: Vec<Mat3>,
}

impl<'a> ColourRows<'a> {
    fn new(terms: &'a ColourTerms<'a>) -> Self {
        Self {
            terms,
            lc: colour_lc(&terms.c.camera),
            cam_t: terms.c.camera.translation.as_dvec3(),
            fx: terms.c.camera.intrinsics.fx as f64,
            skews: terms.c.obs.iter().map(|o| skew(o.world.as_dvec3())).collect(),
        }
    }
}

/// The pose after the update `delta = (w, v)`: `R <- exp(w) R`, `t <- exp(w) t + v` (the
/// parametrisation [`align_impl`] uses; exposed for the Jacobian test).
fn update_pose(rot: DQuat, trans: DVec3, w: DVec3, v: DVec3) -> (DQuat, DVec3) {
    let d_rot = if w.length() > 1e-12 { DQuat::from_scaled_axis(w) } else { DQuat::IDENTITY };
    ((d_rot * rot).normalize(), d_rot * trans + v)
}

fn align_impl(
    source: &[(Vec3, Vec3)],
    target: &PlaneTarget,
    guess: Transform,
    gates_mm: &[f32],
    iterations: usize,
    colour: Option<&ColourTerms>,
) -> JointResult {
    let _al = scancraft_core::prof::span("x.align");
    let mut rot = guess.rotation.as_dquat();
    let mut trans = guess.translation.as_dvec3();
    let empty = |diag: JointDiag| JointResult {
        geometry: AlignResult { pose: guess, inliers: 0, rmse_mm: f32::INFINITY, inlier_ratio: 0.0 },
        diag,
        misfit_mm2: f64::INFINITY,
        comparable: 0,
        surface_info: [[0.0; 6]; 6],
        colour_info: [[0.0; 6]; 6],
        surface_pull: [0.0; 6],
        centre: Vec3::ZERO,
        radius: 1.0,
    };
    if source.is_empty() || target.is_empty() {
        return empty(JointDiag::default());
    }
    let unmoved = colour.and_then(|c| c.unmoved);
    let mut colour_rows = colour.map(ColourRows::new);
    // The re-centred solve parametrisation, only when colour rows take part (with None the
    // code below runs the exact original float operations, so `align` stays bit-identical).
    let recentre = colour.map(|_| {
        let (c, radius) = centre_and_radius(source, unmoved, rot, trans);
        recentre_matrix(c, radius)
    });
    // The geometric Hessian of the last iteration (pre-damping) and the weighted colour
    // Hessian, for the weak_ratio / spin_dir_info_share diagnostics.
    let mut last_geo_h: Option<[[f64; 6]; 6]> = None;
    let mut last_col_h: [[f64; 6]; 6] = [[0.0; 6]; 6];
    // The share of the unmoved points in it: they may hold the background, not the object.
    let mut unmoved_h: [[f64; 6]; 6] = [[0.0; 6]; 6];
    // The right-hand side of the moved points alone.
    let mut moved_b = [0.0f64; 6];

    for (gi, &gate) in gates_mm.iter().enumerate() {
        let gate_sq = gate * gate;
        // Huber threshold: a fraction of the gate, but never below the sensor noise level.
        let huber = (gate as f64 * 0.25).max(0.5);
        for _ in 0..iterations {
            let mut ata = [[0.0f64; 6]; 6];
            unmoved_h = [[0.0; 6]; 6];
            let mut unmoved_b = [0.0f64; 6];
            let mut atb = [0.0f64; 6];
            let mut used = 0usize;
            for (si, &(p, n_src)) in source.iter().enumerate() {
                let pw = rot * p.as_dvec3() + trans;
                let (d_sq, i) = target.nearest(pw.as_vec3());
                if d_sq > gate_sq {
                    continue;
                }
                let n = target.normals[i].as_dvec3();
                // Reject pairs whose surfaces face different ways (wrong side / wrong surface).
                if (rot * n_src.as_dvec3()).dot(n) < 0.5 {
                    continue;
                }
                let q = Vec3::from_array(target.points[i]).as_dvec3();
                let r = n.dot(pw - q);
                let still = unmoved.is_some_and(|u| u[si]);
                if still && r.abs() > UNMOVED_REACH_MM {
                    continue;
                }
                let w = if r.abs() <= huber { 1.0 } else { huber / r.abs() };
                let c = pw.cross(n);
                let j = [c.x, c.y, c.z, n.x, n.y, n.z];
                for a in 0..6 {
                    atb[a] -= w * j[a] * r;
                    for b in a..6 {
                        ata[a][b] += w * j[a] * j[b];
                    }
                }
                if still {
                    for a in 0..6 {
                        unmoved_b[a] -= w * j[a] * r;
                        for b in a..6 {
                            unmoved_h[a][b] += w * j[a] * j[b];
                        }
                    }
                }
                used += 1;
            }
            if used < 12 {
                return empty(JointDiag::default());
            }
            let geo_b = atb;
            if colour.is_some() {
                last_geo_h = Some(ata);
                moved_b = std::array::from_fn(|a| atb[a] - unmoved_b[a]);
                last_col_h = [[0.0; 6]; 6];
            }
            // Colour rows (stage S3): a separate block after the geometry loop, so with no
            // colour terms nothing is added and `align` keeps its exact float operations.
            if let Some(cr) = colour_rows.as_mut() {
                let col = cr.terms;
                let rt = mat3_transpose(&mat3_from_dmat(DMat3::from_quat(rot)));
                let b = mat3_mul(&cr.lc, &rt);
                let gate_px = col.gates_px[gi.min(col.gates_px.len().saturating_sub(1))];
                let gate_px_sq = gate_px * gate_px;
                for (oi, o) in col.c.obs.iter().enumerate() {
                    let Some((r, j)) = colour_row(&b, cr.cam_t, trans, cr.fx, o.world.as_dvec3(), &cr.skews[oi], o.norm) else {
                        continue;
                    };
                    let r2 = r.x * r.x + r.y * r.y;
                    if r2 > gate_px_sq {
                        continue;
                    }
                    // Along the direction in which an unsure depth of the landmark moves it, it
                    // counts for less: weighted with I - k g g^T.
                    let (mut r, mut rlen) = (r, r2.sqrt());
                    let mut jw = j;
                    if o.depth_sigma > 0.0 {
                        let ray = o.ray.as_dvec3();
                        let g = DVec2::new(-(j[0][3] * ray.x + j[0][4] * ray.y + j[0][5] * ray.z), -(j[1][3] * ray.x + j[1][4] * ray.y + j[1][5] * ray.z));
                        let k = crate::landmark_depth::depth_discount(g, o.depth_sigma);
                        let gr = g.dot(r);
                        rlen = (r2 - k * gr * gr).max(0.0).sqrt();
                        r -= g * (k * gr);
                        for a in 0..6 {
                            let gj = g.x * j[0][a] + g.y * j[1][a];
                            jw[0][a] -= g.x * (k * gj);
                            jw[1][a] -= g.y * (k * gj);
                        }
                    }
                    let w = if rlen <= col.huber_px { 1.0 } else { col.huber_px / rlen };
                    let lw = col.lambda * w;
                    for row in 0..2 {
                        let rr = if row == 0 { r.x } else { r.y };
                        for a in 0..6 {
                            atb[a] -= lw * j[row][a] * rr;
                            for b in a..6 {
                                let add = lw * j[row][a] * jw[row][b];
                                ata[a][b] += add;
                                last_col_h[a][b] += add;
                            }
                        }
                    }
                }
            }
            // Light Levenberg damping: directions the geometry does not constrain (e.g. sliding
            // along a flat wall) stay where the guess put them instead of making the system singular.
            // With colour rows the system is first re-centred (see `recentre_matrix`), so the
            // damping acts isotropically in pose space; with None nothing here changes.
            if let Some(m) = recentre.as_ref() {
                // `ata` holds only the upper triangle until the damping block mirrors it, so
                // complete it before the (full-matrix) re-centring transform.
                for a in 0..6 {
                    for b in 0..a {
                        ata[a][b] = ata[b][a];
                    }
                }
                let mt = mat6_transpose(m);
                ata = mat6_mul(&mt, &mat6_mul(&ata, m));
                atb = mat6_vec(&mt, &atb);
                if let (Some(cr), Some(h)) = (colour_rows.as_ref(), last_geo_h.as_ref()) {
                    drop_surface_noise(&mut ata, &mut atb, &mat6_mul(&mt, &mat6_mul(&mirrored(h), m)), &mat6_vec(&mt, &geo_b), cr.terms.surface_floor);
                }
                for a in 0..6 {
                    for b in 0..a {
                        ata[a][b] = ata[b][a];
                    }
                }
            }
            let trace: f64 = (0..6).map(|a| ata[a][a]).sum();
            for a in 0..6 {
                ata[a][a] += 1e-6 * trace + 1e-9;
                for b in 0..a {
                    ata[a][b] = ata[b][a];
                }
            }
            let Some(x) = solve6(ata, atb) else { return empty(JointDiag::default()) };
            let x = match recentre.as_ref() {
                Some(m) => mat6_vec(m, &x),
                None => x,
            };
            let omega = DVec3::new(x[0], x[1], x[2]);
            let dt = DVec3::new(x[3], x[4], x[5]);
            let (new_rot, new_trans) = update_pose(rot, trans, omega, dt);
            rot = new_rot;
            trans = new_trans;
            // (0.003 deg / 0.005 mm for the joint fit: colour rows whose gate or weight flips
            // keep it moving below that without end.)
            let done = if colour.is_some() { omega.length() < 5e-5 && dt.length() < 1e-2 } else { omega.length() < 1e-5 && dt.length() < 1e-3 };
            if done {
                break;
            }
        }
    }

    // Score with the finest gate.
    let gate = gates_mm.last().copied().unwrap_or(1.0);
    let (mut inliers, mut sq) = (0usize, 0.0f64);
    // Unmoved points the pose does not explain: not part of what it places.
    let mut background = 0usize;
    let (mut comparable, mut misfit) = (0usize, 0.0f64);
    for (si, &(p, n_src)) in source.iter().enumerate() {
        let pw = rot * p.as_dvec3() + trans;
        let (d_sq, i) = target.nearest(pw.as_vec3());
        if d_sq <= gate * gate && (rot * n_src.as_dvec3()).dot(target.normals[i].as_dvec3()) >= 0.5 {
            let r = target.normals[i].as_dvec3().dot(pw - Vec3::from_array(target.points[i]).as_dvec3());
            sq += r * r;
            inliers += 1;
        } else if unmoved.is_some_and(|u| u[si]) {
            background += 1;
        }
        if colour.is_some() && unmoved.is_none_or(|u| !u[si]) && d_sq <= MISFIT_REACH_MM * MISFIT_REACH_MM && (rot * n_src.as_dvec3()).dot(target.normals[i].as_dvec3()) >= 0.5 {
            let r = target.normals[i].as_dvec3().dot(pw - Vec3::from_array(target.points[i]).as_dvec3());
            misfit += (r * r).min(MISFIT_CAP_MM * MISFIT_CAP_MM);
            comparable += 1;
        }
    }
    let pose = Transform { rotation: Quat::from(rot.as_quat()), translation: trans.as_vec3(), scale: Vec3::ONE };
    let geometry = AlignResult {
        pose,
        inliers,
        rmse_mm: if inliers > 0 { (sq / inliers as f64).sqrt() as f32 } else { f32::INFINITY },
        inlier_ratio: inliers as f32 / (source.len() - background).max(1) as f32,
    };
    let mut diag = JointDiag::default();
    let (mut surface_info, mut colour_info) = ([[0.0; 6]; 6], [[0.0; 6]; 6]);
    let (mut surface_pull, mut centre, mut radius) = ([0.0; 6], Vec3::ZERO, 1.0);
    if let Some(cr) = colour_rows.as_ref() {
        let col = cr.terms;
        let (s, rms) = col.c.support(&pose, col.support_gate_px as f32);
        diag.colour_support = s as u32;
        diag.colour_rms_px = rms;
        // weak_ratio / spin_dir_info_share from the last iteration's Hessians.
        if let Some(h_geo) = last_geo_h {
            // The twist (w, v) acts on world-frame points, so the re-centring uses the
            // world-frame source centroid at the final pose (the same parametrisation the
            // joint solve uses).
            let (centroid, rms_radius) = centre_and_radius(source, unmoved, rot, trans);
            // M = [[I/L, 0], [skew(c)/L, I]]; H_y = M^T H M re-centres the twist on the source
            // centroid and scales rotation by the RMS radius L.
            let m = recentre_matrix(centroid, rms_radius);
            let h_geo = mirrored(&h_geo);
            let h_col = mirrored(&last_col_h);
            let hy = mat6_mul(&mat6_transpose(&m), &mat6_mul(&h_geo, &m));
            let hcy = mat6_mul(&mat6_transpose(&m), &mat6_mul(&h_col, &m));
            let mut moved_h = h_geo;
            for (row, still) in moved_h.iter_mut().zip(mirrored(&unmoved_h)) {
                for (v, s) in row.iter_mut().zip(still) {
                    *v -= s;
                }
            }
            (surface_pull, centre, radius) = (mat6_vec(&mat6_transpose(&m), &moved_b), centroid.as_vec3(), rms_radius);
            (surface_info, colour_info) = (mat6_mul(&mat6_transpose(&m), &mat6_mul(&moved_h, &m)), hcy);
            let (evals, evecs) = jacobi6(&hy);
            diag.weak_ratio = if evals[5] > 0.0 { (evals[0] / evals[5]) as f32 } else { 0.0 };
            // Information along the weakest eigenvector (column 0), geometry vs colour.
            let v = [evecs[0][0], evecs[1][0], evecs[2][0], evecs[3][0], evecs[4][0], evecs[5][0]];
            let quad = |h: &[[f64; 6]; 6]| -> f64 {
                let mut s = 0.0;
                for a in 0..6 {
                    for b in 0..6 {
                        s += v[a] * h[a][b] * v[b];
                    }
                }
                s
            };
            let (gi, ci) = (quad(&hy), quad(&hcy));
            diag.spin_dir_info_share = if gi + ci > 0.0 { (ci / (gi + ci)) as f32 } else { 0.0 };
        }
    }
    let misfit_mm2 = if comparable > 0 { misfit / comparable as f64 } else { f64::INFINITY };
    JointResult { geometry, diag, misfit_mm2, comparable, surface_info, colour_info, surface_pull, centre, radius }
}

/// Centre (world) and RMS radius (mm, clamped) of the frame placed at `rot`, `trans`; without the
/// `unmoved` points, whose spread is the background's and not the object's.
fn centre_and_radius(source: &[(Vec3, Vec3)], unmoved: Option<&[bool]>, rot: DQuat, trans: DVec3) -> (DVec3, f64) {
    let points = || source.iter().enumerate().filter(|(i, _)| unmoved.is_none_or(|u| !u[*i])).map(|(_, (p, _))| rot * p.as_dvec3() + trans);
    let n = points().count().max(1) as f64;
    let centre = points().sum::<DVec3>() / n;
    let radius = (points().map(|p| (p - centre).length_squared()).sum::<f64>() / n).sqrt().clamp(10.0, 1000.0);
    (centre, radius)
}

/// `pose` moved by `y`, a small motion of the source about its own centre in the units of
/// [`JointResult::surface_info`]: rotation (times the source's RMS radius) and translation, mm.
pub(crate) fn moved_about_centre(pose: &Transform, source: &[(Vec3, Vec3)], unmoved: Option<&[bool]>, y: &[f64; 6]) -> Transform {
    let (rot, trans) = (pose.rotation.as_dquat(), pose.translation.as_dvec3());
    let (centre, radius) = centre_and_radius(source, unmoved, rot, trans);
    let turn = DQuat::from_scaled_axis(DVec3::new(y[0], y[1], y[2]) / radius);
    let rotation = (turn * rot).normalize();
    let translation = centre + turn * (trans - centre) + DVec3::new(y[3], y[4], y[5]);
    Transform::from_rotation_translation(rotation.as_quat(), translation.as_vec3())
}

/// Takes the surface's noise out of the joint system: in a direction where the surface rows
/// (`h`, `g`) carry less than `floor` of their information in the best-seen one, up to that much
/// is noise of the normals (a round surface that seems to hold its spin a little). It would pull
/// the pose towards the model's old one, against the colour rows, on every frame.
fn drop_surface_noise(ata: &mut Mat6, atb: &mut [f64; 6], h: &Mat6, g: &[f64; 6], floor: f64) {
    let (values, vectors) = jacobi6(h);
    for (k, &value) in values.iter().enumerate() {
        if value <= 0.0 {
            continue;
        }
        let noise = value.min(floor * values[5]);
        let along: f64 = (0..6).map(|a| vectors[a][k] * g[a]).sum();
        for a in 0..6 {
            atb[a] -= noise / value * along * vectors[a][k];
            for b in 0..6 {
                ata[a][b] -= noise * vectors[a][k] * vectors[b][k];
            }
        }
    }
}

/// The full matrix of an upper triangle.
fn mirrored(h: &Mat6) -> Mat6 {
    let mut out = *h;
    for a in 0..6 {
        for b in 0..a {
            out[a][b] = out[b][a];
        }
    }
    out
}

fn mat6_mul(a: &[[f64; 6]; 6], b: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
    let mut out = [[0.0; 6]; 6];
    for (i, row) in out.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            let mut s = 0.0;
            for k in 0..6 {
                s += a[i][k] * b[k][j];
            }
            *v = s;
        }
    }
    out
}

fn mat6_transpose(m: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
    let mut out = [[0.0; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            out[i][j] = m[j][i];
        }
    }
    out
}

fn mat6_vec(m: &[[f64; 6]; 6], v: &[f64; 6]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for (i, o) in out.iter_mut().enumerate() {
        let mut s = 0.0;
        for k in 0..6 {
            s += m[i][k] * v[k];
        }
        *o = s;
    }
    out
}

/// The re-centring parametrisation of the joint solve, the same M the `weak_ratio` diagnostic
/// uses: `x = M y` with x the raw `(w, v)` update about the world origin and y the update
/// about the source centroid `c` with the rotation scaled by `1/L`. Solving in y keeps the
/// Levenberg damping isotropic in pose space: in the raw parametrisation a rotation about an
/// axis far from the world origin needs a large compensating `v` (lever `|c|`), and the
/// damping — sized to the geometry Hessian — would crush the colour rows' information along
/// exactly that direction (measured on the S3 cylinder scene: ~40x, spin convergence
/// 0.03 deg/iteration instead of ~3 deg).
fn recentre_matrix(c: DVec3, l: f64) -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for i in 0..3 {
        m[i][i] = 1.0 / l;
        m[i + 3][i + 3] = 1.0;
    }
    let sk = skew(c);
    for i in 0..3 {
        for j in 0..3 {
            m[i + 3][j] = sk[i][j] / l;
        }
    }
    m
}

/// Cyclic Jacobi eigen-decomposition of a symmetric 6x6 (own code, deterministic): at most 50
/// sweeps, stopping when the off-diagonal sum of squares falls below `1e-24` times the sum of
/// the squared diagonal. Returns the eigenvalues ascending and the eigenvectors as the columns
/// of the second result (`A = V diag V^T`).
pub(crate) fn jacobi6(a: &[[f64; 6]; 6]) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut a = *a;
    let mut v = [[0.0f64; 6]; 6];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for _ in 0..50 {
        let mut off = 0.0f64;
        let mut diag_sq = 0.0f64;
        for i in 0..6 {
            diag_sq += a[i][i] * a[i][i];
            for j in 0..6 {
                if i != j {
                    off += a[i][j] * a[i][j];
                }
            }
        }
        if off < 1e-24 * diag_sq.max(1e-300) {
            break;
        }
        for p in 0..6 {
            for q in (p + 1)..6 {
                if a[p][q] == 0.0 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..6 {
                    let (akp, akq) = (a[k][p], a[k][q]);
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for k in 0..6 {
                    let (apk, aqk) = (a[p][k], a[q][k]);
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for k in 0..6 {
                    let (vkp, vkq) = (v[k][p], v[k][q]);
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    let mut evals = [0.0f64; 6];
    for i in 0..6 {
        evals[i] = a[i][i];
    }
    // Selection sort ascending, carrying the eigenvector columns.
    for i in 0..6 {
        let mut min = i;
        for j in (i + 1)..6 {
            if evals[j] < evals[min] {
                min = j;
            }
        }
        if min != i {
            evals.swap(i, min);
            for k in 0..6 {
                v[k].swap(i, min);
            }
        }
    }
    (evals, v)
}

/// Solves the symmetric 6x6 system by Gaussian elimination with partial pivoting.
pub(crate) fn solve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let pivot = (col..6).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < 1e-9 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..6 {
            let f = a[row][col] / a[col][col];
            for k in col..6 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; 6];
    for row in (0..6).rev() {
        let s: f64 = (row + 1..6).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - s) / a[row][row];
    }
    Some(x)
}

#[test]
fn score_checks_rotated_normals_even_without_iterations() {
    let target = PlaneTarget::new(vec![Vec3::ZERO], vec![Vec3::Z]);
    let pose = Transform::from_rotation_translation(Quat::from_rotation_x(std::f32::consts::PI), Vec3::ZERO);
    let score = |n| align(&[(Vec3::ZERO, n)], &target, pose, &[2.0], 0);
    assert_eq!(score(Vec3::Z).inliers, 0);
    assert_eq!(score(-Vec3::Z).inliers, 1);
}

#[cfg(test)]
mod joint_tests {
    //! Tests (a)-(h) of stage S3 of the colour-geometry plan
    //! (`docs/reports/2026-12-22-colour-geometry-s2.md`): bit identity, the colour Jacobian,
    //! the null direction, plane slide, outliers, geometry winning where strong, the MAP
    //! cross-check, and the Jacobi eigensolver.

    use super::*;
    use crate::colour_constraints::ColourObservation;
    use glam::Mat3;
    use scancraft_core::PinholeIntrinsics;

    /// Deterministic xorshift64 RNG (no external crates, reproducible across runs).
    struct Rng(u64);

    impl Rng {
        fn next(&mut self) -> u64 {
            let mut x = self.0;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            self.0 = x;
            x
        }
        fn uniform(&mut self) -> f64 {
            (self.next() >> 11) as f64 / (1u64 << 53) as f64
        }
        fn range(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.uniform()
        }
        /// Standard normal via Box-Muller.
        fn gauss(&mut self) -> f64 {
            let u1 = self.uniform().max(1e-12);
            let u2 = self.uniform();
            (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
        }
    }

    /// The plan's test camera: 3 deg rotation, translation (-24, 0, 0), no distortion.
    fn camera(fx: f32) -> ColorCamera {
        ColorCamera {
            width: 640,
            height: 512,
            intrinsics: PinholeIntrinsics { fx, fy: fx, cx: 320.0, cy: 256.0 },
            distortion: [0.0; 5],
            rotation: Mat3::from_rotation_y(3.0f32.to_radians()),
            translation: Vec3::new(-24.0, 0.0, 0.0),
        }
    }

    /// The reprojection residual in f64, replicating `ColourConstraints::residual_px` (which
    /// computes in f32) for finite-difference checks.
    fn residual_f64(camera: &ColorCamera, rot: DQuat, trans: DVec3, m: DVec3, norm: Vec2) -> Option<DVec2> {
        let s = rot.inverse() * (m - trans);
        let mo_s = DVec3::new(s.x, -s.z, s.y);
        let r = camera.rotation;
        let row = |i: usize| -> DVec3 {
            let v = r.row(i);
            DVec3::new(v.x as f64, v.y as f64, v.z as f64)
        };
        let t = camera.translation.as_dvec3();
        let c = DVec3::new(row(0).dot(mo_s) + t.x, row(1).dot(mo_s) + t.y, row(2).dot(mo_s) + t.z);
        if c.z <= 1.0 {
            return None;
        }
        let fx = camera.intrinsics.fx as f64;
        Some(DVec2::new(fx * (c.x / c.z - norm.x as f64), fx * (c.y / c.z - norm.y as f64)))
    }

    fn constraints(camera: ColorCamera, obs: Vec<ColourObservation>, proposal: Option<Transform>, support: usize, rms_px: f32) -> ColourConstraints {
        ColourConstraints { obs, camera, proposal, moving: None, proposal_support: support, proposal_rms_px: rms_px }
    }

    fn terms<'a>(c: &'a ColourConstraints, lambda: f64, huber_px: f64) -> ColourTerms<'a> {
        ColourTerms { c, lambda, huber_px, gates_px: &[16.0, 16.0, 8.0, 4.0, 4.0], support_gate_px: 4.0, surface_floor: 0.01, unmoved: None }
    }

    const GATES: [f32; 5] = [30.0, 15.0, 8.0, 4.0, 2.0];

    /// The signed angle of `a * b^-1` about the world z axis, degrees.
    fn spin_about_z(a: Quat, b: Quat) -> f32 {
        let q = (a * b.inverse()).normalize();
        let q = if q.w < 0.0 { -q } else { q };
        2.0 * q.z.atan2(q.w).to_degrees()
    }

    fn centroid_of(source: &[(Vec3, Vec3)]) -> Vec3 {
        source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len() as f32
    }

    /// The plan's test (c) scene: a cylinder r 40 mm, axis world z through (30, 300, 0), height
    /// 80 mm, surfels at 2.5 mm; truth = 3 deg about the axis; source = the visible half in the
    /// sensor frame. Returns (source, target, truth, visible world points with sensor points).
    fn cylinder_scene() -> (Vec<(Vec3, Vec3)>, PlaneTarget, Transform, Vec<(Vec3, Vec3)>) {
        let axis_pt = Vec3::new(30.0, 300.0, 0.0);
        let (r, half_h) = (40.0f32, 40.0f32);
        let (n_theta, n_z) = (101usize, 33usize);
        let mut points = Vec::new();
        let mut normals = Vec::new();
        for iz in 0..n_z {
            let z = -half_h + 2.0 * half_h * iz as f32 / (n_z - 1) as f32;
            for it in 0..n_theta {
                let th = 2.0 * std::f32::consts::PI * it as f32 / n_theta as f32;
                let n = Vec3::new(th.cos(), th.sin(), 0.0);
                points.push(axis_pt + n * r + Vec3::Z * z);
                normals.push(n);
            }
        }
        let target = PlaneTarget::new(points.clone(), normals.clone());
        let rot = Quat::from_rotation_z(3.0f32.to_radians());
        let truth = Transform::from_rotation_translation(rot, axis_pt - rot * axis_pt);
        let mut source = Vec::new();
        let mut visible = Vec::new();
        for (w, n) in points.iter().zip(normals.iter()) {
            if n.dot(truth.translation - *w) <= 0.0 {
                continue;
            }
            let s = truth.rotation.inverse() * (*w - truth.translation);
            let ns = truth.rotation.inverse() * *n;
            source.push((s, ns));
            visible.push((*w, s));
        }
        (source, target, truth, visible)
    }

    /// Landmarks on the visible surface, observed at `truth` plus Gaussian pixel noise.
    fn landmarks(cam: &ColorCamera, truth: &Transform, visible: &[(Vec3, Vec3)], count: usize, noise_px: f64, rng: &mut Rng) -> Vec<ColourObservation> {
        let step = (visible.len() / count).max(1);
        let mut obs = Vec::new();
        for (w, s) in visible.iter().step_by(step).take(count) {
            let c = cam.sensor_to_color(*s);
            assert!(c.z > 1.0, "landmark behind the camera");
            let noise = Vec2::new(rng.gauss() as f32, rng.gauss() as f32) * (noise_px as f32 / cam.intrinsics.fx);
            obs.push(ColourObservation {
                ray: Vec3::ZERO,
                depth_sigma: 0.0,
                world: *w,
                norm: Vec2::new(c.x / c.z, c.y / c.z) + noise,
                keyframe: 0,
                moved_px: 10.0, sensor: None,
            });
        }
        let _ = truth;
        obs
    }

    /// (a) Bit identity: `align` vs `align_joint(None)` on three scenes with random guesses.
    #[test]
    fn align_joint_without_colour_is_bit_identical_to_align() {
        // Scene 1: a plane (world y = 400, normal -y), truth a small pose.
        let mut plane_pts = Vec::new();
        let mut plane_nrm = Vec::new();
        for ix in 0..21 {
            for iz in 0..21 {
                plane_pts.push(Vec3::new(-100.0 + 10.0 * ix as f32, 400.0, -100.0 + 10.0 * iz as f32));
                plane_nrm.push(Vec3::new(0.0, -1.0, 0.0));
            }
        }
        let plane_truth = Transform::from_rotation_translation(
            Quat::from_rotation_y(5.0f32.to_radians()),
            Vec3::new(20.0, 0.0, 10.0),
        );
        let plane_source: Vec<(Vec3, Vec3)> = plane_pts
            .iter()
            .zip(&plane_nrm)
            .map(|(w, n)| (plane_truth.rotation.inverse() * (*w - plane_truth.translation), plane_truth.rotation.inverse() * *n))
            .collect();
        let plane_target = PlaneTarget::new(plane_pts, plane_nrm);

        // Scene 2: the cylinder of test (c).
        let (cyl_source, cyl_target, cyl_truth, _) = cylinder_scene();

        // Scene 3: a box corner (three perpendicular planes through (100, 300, 50)).
        let mut box_pts = Vec::new();
        let mut box_nrm = Vec::new();
        for i in 0..25 {
            for j in 0..25 {
                let (a, b) = (40.0 + 5.0 * i as f32, -10.0 + 5.0 * j as f32);
                box_pts.push(Vec3::new(a, 300.0, b));
                box_nrm.push(Vec3::new(0.0, -1.0, 0.0));
                box_pts.push(Vec3::new(100.0, 240.0 + 5.0 * i as f32, b));
                box_nrm.push(Vec3::new(-1.0, 0.0, 0.0));
                box_pts.push(Vec3::new(a, 240.0 + 5.0 * j as f32, 50.0));
                box_nrm.push(Vec3::new(0.0, 0.0, -1.0));
            }
        }
        let box_truth = Transform::from_rotation_translation(
            Quat::from_axis_angle(Vec3::new(1.0, 2.0, 3.0).normalize(), 2.0f32.to_radians()),
            Vec3::new(5.0, 8.0, 3.0),
        );
        let box_source: Vec<(Vec3, Vec3)> = box_pts
            .iter()
            .zip(&box_nrm)
            .map(|(w, n)| (box_truth.rotation.inverse() * (*w - box_truth.translation), box_truth.rotation.inverse() * *n))
            .collect();
        let box_target = PlaneTarget::new(box_pts, box_nrm);

        let scenes = [
            (plane_source, plane_target, plane_truth),
            (cyl_source, cyl_target, cyl_truth),
            (box_source, box_target, box_truth),
        ];
        let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
        for (si, (source, target, truth)) in scenes.iter().enumerate() {
            for trial in 0..5 {
                let axis = Vec3::new(rng.range(-1.0, 1.0) as f32, rng.range(-1.0, 1.0) as f32, rng.range(-1.0, 1.0) as f32).normalize();
                let dq = Quat::from_axis_angle(axis, rng.range(-2.0f64, 2.0).to_radians() as f32);
                let guess = Transform::from_rotation_translation(
                    (dq * truth.rotation).normalize(),
                    truth.translation + Vec3::new(rng.range(-5.0, 5.0) as f32, rng.range(-5.0, 5.0) as f32, rng.range(-5.0, 5.0) as f32),
                );
                let a = align(source, target, guess, &GATES, 6);
                let j = align_joint(source, target, guess, &GATES, 6, None);
                let (ap, jp) = (a.pose, j.geometry.pose);
                assert_eq!(ap.rotation.to_array(), jp.rotation.to_array(), "scene {si} trial {trial}: rotation");
                assert_eq!(ap.translation.to_array(), jp.translation.to_array(), "scene {si} trial {trial}: translation");
                assert_eq!(a.inliers, j.geometry.inliers, "scene {si} trial {trial}: inliers");
                assert_eq!(a.rmse_mm.to_bits(), j.geometry.rmse_mm.to_bits(), "scene {si} trial {trial}: rmse");
                assert_eq!(a.inlier_ratio.to_bits(), j.geometry.inlier_ratio.to_bits(), "scene {si} trial {trial}: ratio");
            }
        }
    }

    /// Landmarks whose stored depth is 4 mm short pull the spin of a cylinder; said to be unsure they do
    /// so much less, and still hold the pose across the direction their depth moves them in.
    #[test]
    fn an_unsure_landmark_does_not_pull_along_its_depth() {
        let (source, target, truth, visible) = cylinder_scene();
        let cam = camera(780.0);
        let mut rng = Rng(0x55aa);
        let eye = cam.color_to_sensor(Vec3::ZERO);
        let mut obs = landmarks(&cam, &truth, &visible, 60, 0.3, &mut rng);
        for (i, o) in obs.iter_mut().enumerate() {
            // Seen first from the world's origin; every fourth one really lies 4 mm deeper.
            o.ray = (o.world - eye) / (o.world - eye).y;
            if i % 4 == 0 {
                let c = cam.sensor_to_color(truth.inverse().transform_point3(o.world + o.ray * 4.0));
                o.norm = Vec2::new(c.x / c.z, c.y / c.z);
            }
        }
        let error = |sigma: f32, only_unsure: bool| {
            let mut obs = obs.clone();
            obs.iter_mut().step_by(4).for_each(|o| o.depth_sigma = sigma);
            if only_unsure {
                obs = obs.into_iter().step_by(4).collect();
            }
            let c = constraints(cam.clone(), obs, None, 0, 2.0);
            let fit = align_joint(&source, &target, truth, &[4.0, 2.0], 20, Some(&terms(&c, 1.0, 1.5)));
            (spin_about_z(fit.geometry.pose.rotation, truth.rotation).abs(), fit.colour_info)
        };
        let (given, unsure) = (error(0.0, false).0, error(3.0, false).0);
        assert!(given > 0.05 && unsure < 0.5 * given, "spin off by {given:.3} deg, {unsure:.3} when unsure");
        // On their own they still hold the height, which their depth does not touch.
        let (sure, unsure) = (error(0.0, true).1, error(3.0, true).1);
        assert!(unsure[5][5] > 0.9 * sure[5][5] && unsure[3][3] < 0.6 * sure[3][3], "height {:.1} of {:.1}, sideways {:.1} of {:.1}", unsure[5][5], sure[5][5], unsure[3][3], sure[3][3]);
    }

    /// (b) The colour Jacobian against central differences of the residual under the update
    /// rule, and `Lc * s + translation == camera.sensor_to_color(s)`.
    #[test]
    fn colour_row_jacobian_matches_finite_differences() {
        let cam = camera(780.0);
        let mut rng = Rng(0x1234_5678_9abc_def0);
        // Part 1: the prepared sensor->colour map agrees with the camera's own.
        let lc = colour_lc(&cam);
        for _ in 0..20 {
            let s = DVec3::new(rng.range(-100.0, 100.0), rng.range(200.0, 400.0), rng.range(-100.0, 100.0));
            let via = mat3_vec(&lc, s) + cam.translation.as_dvec3();
            let direct = cam.sensor_to_color(s.as_vec3()).as_dvec3();
            assert!((via - direct).length() < 1e-2, "Lc*s + t {:?} vs sensor_to_color {:?}", via, direct);
        }
        // Part 2: J against central differences (eps 1e-6 rad, 1e-4 mm).
        let mut checked = 0;
        for _ in 0..40 {
            let axis = DVec3::new(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0)).normalize();
            let rot = DQuat::from_axis_angle(axis, rng.range(-0.5, 0.5));
            let trans = DVec3::new(rng.range(-50.0, 50.0), rng.range(250.0, 350.0), rng.range(-50.0, 50.0));
            // A world point that is a plausible sensor-frame point at this pose.
            let s = DVec3::new(rng.range(-80.0, 80.0), rng.range(220.0, 380.0), rng.range(-80.0, 80.0));
            let m = rot * s + trans;
            let c = cam.sensor_to_color(s.as_vec3());
            if c.z <= 1.0 {
                continue;
            }
            let norm = Vec2::new(c.x / c.z, c.y / c.z) + Vec2::new(rng.gauss() as f32, rng.gauss() as f32) * 0.001;
            let rt = mat3_transpose(&mat3_from_dmat(DMat3::from_quat(rot)));
            let b = mat3_mul(&colour_lc(&cam), &rt);
            let skew_m = skew(m);
            let fx = cam.intrinsics.fx as f64;
            let Some((r0, j)) = colour_row(&b, cam.translation.as_dvec3(), trans, fx, m, &skew_m, norm) else {
                continue;
            };
            // The row's residual agrees with the independent f64 path.
            let r_check = residual_f64(&cam, rot, trans, m, norm).expect("in front");
            assert!((r_check - r0).length() < 1e-6, "residual {:?} vs {:?}", r0, r_check);
            let eps = [1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4];
            for k in 0..6 {
                let mut d = [0.0; 6];
                d[k] = eps[k];
                let (rp, tp) = update_pose(rot, trans, DVec3::new(d[0], d[1], d[2]), DVec3::new(d[3], d[4], d[5]));
                d[k] = -eps[k];
                let (rm, tm) = update_pose(rot, trans, DVec3::new(d[0], d[1], d[2]), DVec3::new(d[3], d[4], d[5]));
                let r_plus = residual_f64(&cam, rp, tp, m, norm).expect("in front");
                let r_minus = residual_f64(&cam, rm, tm, m, norm).expect("in front");
                for row in 0..2 {
                    let num = (if row == 0 { r_plus.x - r_minus.x } else { r_plus.y - r_minus.y }) / (2.0 * eps[k]);
                    let ana = j[row][k];
                    let err = (num - ana).abs() / ana.abs().max(1e-2);
                    assert!(err < 1e-4, "row {row} col {k}: numeric {num:.9} vs analytic {ana:.9} (rel {err:.2e})");
                }
            }
            checked += 1;
        }
        assert!(checked >= 20, "only {checked} usable random configurations");
    }

    /// (c) Null direction: on a cylinder, geometry alone cannot see the spin about the axis;
    /// the joint fit recovers it from 60 colour landmarks.
    #[test]
    fn joint_fit_recovers_the_spin_geometry_cannot_see() {
        let (source, target, truth, visible) = cylinder_scene();
        let cam = camera(780.0);
        let mut rng = Rng(0xdead_beef_cafe_f00d);
        let obs = landmarks(&cam, &truth, &visible, 60, 1.0, &mut rng);
        assert_eq!(obs.len(), 60);
        let c = constraints(cam, obs, Some(truth), 60, 1.0);
        // lambda = kappa * sigma_g^2 / sigma_c^2 = 4 * 0.5^2 / 1.0^2
        let t = terms(&c, 4.0 * 0.25 / 1.0, 1.5 * 1.0);
        let guess = Transform::default();

        let geo = align(&source, &target, guess, &GATES, 6);
        let geo_spin = spin_about_z(geo.pose.rotation, truth.rotation);
        println!("geometry-only spin error {geo_spin:.3} deg (truth 3 deg), inliers {}", geo.inliers);
        assert!(geo_spin.abs() > 2.7 && geo_spin.abs() < 3.3, "geometry-only must keep the spin error: {geo_spin:.3}");

        let joint = align_joint(&source, &target, guess, &GATES, 6, Some(&t));
        let spin = spin_about_z(joint.geometry.pose.rotation, truth.rotation);
        let pivot = centroid_of(&source);
        let (deg, mm) = crate::pivot_diff(&joint.geometry.pose, &truth, pivot);
        println!(
            "joint spin error {spin:.4} deg, pivot {deg:.4} deg / {mm:.4} mm, colour support {} rms {:.3} px, weak_ratio {:.3e}, spin share {:.3}",
            joint.diag.colour_support, joint.diag.colour_rms_px, joint.diag.weak_ratio, joint.diag.spin_dir_info_share
        );
        assert!(spin.abs() < 0.15, "joint spin error {spin:.4} deg not < 0.15");
        assert!(mm < 0.3, "joint pivot error {mm:.4} mm not < 0.3");
        assert!(joint.diag.colour_support >= 55, "colour support {} < 55", joint.diag.colour_support);
        assert!(joint.diag.weak_ratio < 1e-3, "weak_ratio {:.3e} not < 1e-3", joint.diag.weak_ratio);
    }

    /// (d) Plane slide: an in-plane slide of (10, 6) mm that point-to-plane cannot see is
    /// recovered by the joint fit.
    #[test]
    fn joint_fit_recovers_an_in_plane_slide() {
        // World plane y = 500, normal -y; truth slides in-plane by (10, 0, 6).
        let mut pts = Vec::new();
        let mut nrm = Vec::new();
        for ix in 0..41 {
            for iz in 0..41 {
                pts.push(Vec3::new(-100.0 + 5.0 * ix as f32, 500.0, -100.0 + 5.0 * iz as f32));
                nrm.push(Vec3::new(0.0, -1.0, 0.0));
            }
        }
        let truth = Transform::from_translation(Vec3::new(10.0, 0.0, 6.0));
        let source: Vec<(Vec3, Vec3)> = pts.iter().zip(&nrm).map(|(w, n)| (*w - truth.translation, *n)).collect();
        let target = PlaneTarget::new(pts.clone(), nrm);
        // fx = 500 at 500 mm: the slide reads ~11.7 px at the guess, inside the 16 px gate.
        let cam = camera(500.0);
        let mut rng = Rng(0x0bad_f00d_1234_5678);
        let visible: Vec<(Vec3, Vec3)> = pts.iter().zip(&source).map(|(w, (s, _))| (*w, *s)).collect();
        let obs = landmarks(&cam, &truth, &visible, 60, 1.0, &mut rng);
        let c = constraints(cam, obs, Some(truth), 60, 1.0);
        let t = terms(&c, 4.0 * 0.25 / 1.0, 1.5);
        let guess = Transform::default();

        let geo = align(&source, &target, guess, &GATES, 6);
        let geo_err = (geo.pose.translation - truth.translation).length();
        println!("geometry-only slide error {geo_err:.3} mm");
        assert!(geo_err > 9.0, "geometry-only must keep the slide: {geo_err:.3} mm");

        let joint = align_joint(&source, &target, guess, &GATES, 6, Some(&t));
        let pivot = centroid_of(&source);
        let (deg, mm) = crate::pivot_diff(&joint.geometry.pose, &truth, pivot);
        println!("joint slide error {mm:.4} mm / {deg:.4} deg, colour support {}", joint.diag.colour_support);
        assert!(mm < 0.3, "joint slide error {mm:.4} mm not < 0.3");
        assert!(deg < 0.05, "joint rotation error {deg:.4} deg not < 0.05");
    }

    /// (e) Outliers: 30 % of the observations carry 20-80 px errors; the gates and the Huber
    /// weight keep the joint spin error small.
    #[test]
    fn joint_fit_rejects_colour_outliers() {
        let (source, target, truth, visible) = cylinder_scene();
        let cam = camera(780.0);
        let mut rng = Rng(0xfeed_face_0000_0001);
        let mut obs = landmarks(&cam, &truth, &visible, 60, 1.0, &mut rng);
        // 18 of 60 (30 %) get a 20-80 px error in a random direction.
        for (i, o) in obs.iter_mut().enumerate() {
            if i % 10 < 3 {
                let ang = rng.range(0.0, 2.0 * std::f64::consts::PI);
                let mag = rng.range(20.0, 80.0) as f32 / cam.intrinsics.fx;
                o.norm += Vec2::new(ang.cos() as f32, ang.sin() as f32) * mag;
            }
        }
        let c = constraints(cam, obs, Some(truth), 42, 1.0);
        let t = terms(&c, 4.0 * 0.25 / 1.0, 1.5);
        let joint = align_joint(&source, &target, Transform::default(), &GATES, 6, Some(&t));
        let spin = spin_about_z(joint.geometry.pose.rotation, truth.rotation);
        println!("joint spin error with 30 % outliers {spin:.4} deg, colour support {}", joint.diag.colour_support);
        assert!(spin.abs() < 0.2, "joint spin error {spin:.4} deg not < 0.2");
    }

    /// (f) Geometry wins where it is strong: a box corner with the colour biased 3 px in x
    /// still lands within 0.3 mm.
    #[test]
    fn geometry_wins_where_it_is_strong() {
        let mut pts = Vec::new();
        let mut nrm = Vec::new();
        for i in 0..25 {
            for j in 0..25 {
                let (a, b) = (40.0 + 5.0 * i as f32, -10.0 + 5.0 * j as f32);
                pts.push(Vec3::new(a, 300.0, b));
                nrm.push(Vec3::new(0.0, -1.0, 0.0));
                pts.push(Vec3::new(100.0, 240.0 + 5.0 * i as f32, b));
                nrm.push(Vec3::new(-1.0, 0.0, 0.0));
                pts.push(Vec3::new(a, 240.0 + 5.0 * j as f32, 50.0));
                nrm.push(Vec3::new(0.0, 0.0, -1.0));
            }
        }
        let truth = Transform::from_rotation_translation(
            Quat::from_axis_angle(Vec3::new(1.0, 2.0, 3.0).normalize(), 2.0f32.to_radians()),
            Vec3::new(5.0, 8.0, 3.0),
        );
        let source: Vec<(Vec3, Vec3)> = pts
            .iter()
            .zip(&nrm)
            .map(|(w, n)| (truth.rotation.inverse() * (*w - truth.translation), truth.rotation.inverse() * *n))
            .collect();
        let target = PlaneTarget::new(pts.clone(), nrm);
        let cam = camera(780.0);
        let mut rng = Rng(0x1234_abcd_5678_ef00);
        let visible: Vec<(Vec3, Vec3)> = pts.iter().zip(&source).map(|(w, (s, _))| (*w, *s)).collect();
        let mut obs = landmarks(&cam, &truth, &visible, 60, 0.5, &mut rng);
        // Bias every observation 3 px in x.
        for o in obs.iter_mut() {
            o.norm.x += 3.0 / cam.intrinsics.fx;
        }
        // The biased proposal measures rms ~3 px, so sigma_c = clamp(3, 1, 3) = 3 and
        // lambda = kappa * sigma_g^2 / sigma_c^2 = 4 * 0.25 / 9 (the plan's own rule).
        let c = constraints(cam, obs, Some(truth), 60, 3.0);
        let t = terms(&c, 4.0 * 0.25 / 9.0, 1.5 * 3.0);
        let joint = align_joint(&source, &target, Transform::default(), &GATES, 6, Some(&t));
        let err = (joint.geometry.pose.translation - truth.translation).length();
        let deg = joint.geometry.pose.rotation.angle_between(truth.rotation).to_degrees();
        println!("joint translation error with a 3 px colour bias {err:.4} mm / {deg:.4} deg");
        assert!(err < 0.3, "joint translation error {err:.4} mm not < 0.3");
    }

    /// (g) Cross-check against the linearised MAP form: at a small offset the joint result
    /// agrees with `d* = (H_g + lambda H_c)^-1 lambda H_c x_c` applied to the geometry-only
    /// result, with Hessians measured numerically at that result.
    #[test]
    fn joint_result_matches_the_linearised_map_form() {
        let (source, target, truth, visible) = cylinder_scene();
        let cam = camera(780.0);
        let mut rng = Rng(0x2222_3333_4444_5555);
        // Noise-free observations and a small offset: every colour row then sits inside the
        // gate and the Huber threshold in the solver as in the numeric Hessian below, so the
        // two systems are compared like for like (second-order effects only).
        let obs = landmarks(&cam, &truth, &visible, 60, 0.0, &mut rng);
        let c = constraints(cam, obs, Some(truth), 60, 1.0);
        let lambda = 4.0 * 0.25 / 1.0;
        let t = terms(&c, lambda, 1.5);
        // A small offset from the truth: +0.1 deg spin about z, +0.3 mm in x.
        let off_rot = Quat::from_rotation_z(0.1f32.to_radians());
        let guess = Transform::from_rotation_translation((off_rot * truth.rotation).normalize(), truth.translation + Vec3::X * 0.3);

        let geo = align(&source, &target, guess, &GATES, 6);
        let joint = align_joint(&source, &target, guess, &GATES, 6, Some(&t));
        let p_g = geo.pose;

        // Numeric Hessians at P_g with frozen correspondences (central differences).
        let rot_g = p_g.rotation.as_dquat();
        let trans_g = p_g.translation.as_dvec3();
        let gate = 2.0f32;
        // Geometry rows: correspondences at P_g.
        let mut geo_rows: Vec<(DVec3, DVec3, DVec3)> = Vec::new(); // (p, n_src, q_target)
        for &(p, n_src) in &source {
            let pw = rot_g * p.as_dvec3() + trans_g;
            let (d_sq, i) = target.nearest(pw.as_vec3());
            if d_sq <= gate * gate && (rot_g * n_src.as_dvec3()).dot(target.normals[i].as_dvec3()) >= 0.5 {
                geo_rows.push((p.as_dvec3(), n_src.as_dvec3(), Vec3::from_array(target.points[i]).as_dvec3()));
            }
        }
        let geo_residual = |rot: DQuat, trans: DVec3| -> Vec<f64> {
            geo_rows
                .iter()
                .map(|(p, n_src, q)| {
                    let pw = rot * *p + trans;
                    let n = {
                        // the target normal of the frozen correspondence
                        let pw0 = rot_g * *p + trans_g;
                        let (_, i) = target.nearest(pw0.as_vec3());
                        target.normals[i].as_dvec3()
                    };
                    let _ = n_src;
                    n.dot(pw - *q)
                })
                .collect()
        };
        let col_residual = |rot: DQuat, trans: DVec3| -> Vec<f64> {
            let mut out = Vec::new();
            for o in &c.obs {
                match residual_f64(&c.camera, rot, trans, o.world.as_dvec3(), o.norm) {
                    Some(r) => {
                        out.push(r.x);
                        out.push(r.y);
                    }
                    None => {
                        out.push(0.0);
                        out.push(0.0);
                    }
                }
            }
            out
        };
        let numeric_h = |residual: &dyn Fn(DQuat, DVec3) -> Vec<f64>| -> [[f64; 6]; 6] {
            let eps = [1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4];
            let r0 = residual(rot_g, trans_g);
            let n = r0.len();
            let mut j = vec![vec![0.0f64; 6]; n];
            for k in 0..6 {
                let mut d = [0.0; 6];
                d[k] = eps[k];
                let (rp, tp) = update_pose(rot_g, trans_g, DVec3::new(d[0], d[1], d[2]), DVec3::new(d[3], d[4], d[5]));
                d[k] = -eps[k];
                let (rm, tm) = update_pose(rot_g, trans_g, DVec3::new(d[0], d[1], d[2]), DVec3::new(d[3], d[4], d[5]));
                let r_plus = residual(rp, tp);
                let r_minus = residual(rm, tm);
                for i in 0..n {
                    j[i][k] = (r_plus[i] - r_minus[i]) / (2.0 * eps[k]);
                }
            }
            let mut h = [[0.0f64; 6]; 6];
            for row in &j {
                for a in 0..6 {
                    for b in 0..6 {
                        h[a][b] += row[a] * row[b];
                    }
                }
            }
            h
        };
        let h_g = numeric_h(&geo_residual);
        let h_c = numeric_h(&col_residual);
        // x_c: the twist taking P_g to the colour pose (the proposal), in the update
        // parametrisation R <- exp(w) R, t <- exp(w) t + v.
        let prop = c.proposal.expect("proposal");
        let dq = (prop.rotation.as_dquat() * rot_g.inverse()).normalize();
        let w = dq.to_scaled_axis();
        let v = prop.translation.as_dvec3() - dq * trans_g;
        let x_c = [w.x, w.y, w.z, v.x, v.y, v.z];
        // d* = (H_g + lambda H_c)^-1 (lambda H_c x_c)
        let mut lhs = [[0.0f64; 6]; 6];
        let mut rhs = [0.0f64; 6];
        for a in 0..6 {
            for b in 0..6 {
                lhs[a][b] = h_g[a][b] + lambda * h_c[a][b];
            }
            for b in 0..6 {
                rhs[a] += lambda * h_c[a][b] * x_c[b];
            }
        }
        let d_star = solve6(lhs, rhs).expect("the MAP system solves");
        let (pr, pt) = update_pose(rot_g, trans_g, DVec3::new(d_star[0], d_star[1], d_star[2]), DVec3::new(d_star[3], d_star[4], d_star[5]));
        let pred = Transform::from_rotation_translation(Quat::from(pr.as_quat()), pt.as_vec3());
        let pivot = centroid_of(&source);
        let (deg, mm) = crate::pivot_diff(&joint.geometry.pose, &pred, pivot);
        println!("joint vs linearised MAP: {deg:.5} deg / {mm:.5} mm");
        assert!(deg < 0.02, "rotation {deg:.5} deg not < 0.02");
        assert!(mm < 0.05, "translation {mm:.5} mm not < 0.05");
    }

    /// (h) jacobi6 reconstructs random SPD matrices, with orthonormal sorted eigenvectors.
    #[test]
    fn jacobi6_eigendecomposition_reconstructs_spd_matrices() {
        let mut rng = Rng(0x7777_8888_9999_0000);
        for trial in 0..20 {
            let mut m = [[0.0f64; 6]; 6];
            for row in m.iter_mut() {
                for v in row.iter_mut() {
                    *v = rng.range(-1.0, 1.0);
                }
            }
            let mut a = mat6_mul(&mat6_transpose(&m), &m);
            for i in 0..6 {
                a[i][i] += 0.1 + rng.uniform();
            }
            let (evals, evecs) = jacobi6(&a);
            for i in 1..6 {
                assert!(evals[i] >= evals[i - 1], "trial {trial}: eigenvalues not sorted");
            }
            assert!(evals[0] > 0.0, "trial {trial}: SPD matrix gave a non-positive eigenvalue");
            let vtv = mat6_mul(&mat6_transpose(&evecs), &evecs);
            for i in 0..6 {
                for j in 0..6 {
                    let want = if i == j { 1.0 } else { 0.0 };
                    assert!((vtv[i][j] - want).abs() < 1e-10, "trial {trial}: V not orthonormal at {i},{j}");
                }
            }
            let mut d = [[0.0f64; 6]; 6];
            for i in 0..6 {
                d[i][i] = evals[i];
            }
            let rec = mat6_mul(&evecs, &mat6_mul(&d, &mat6_transpose(&evecs)));
            let tr: f64 = (0..6).map(|i| a[i][i]).sum();
            for i in 0..6 {
                for j in 0..6 {
                    assert!((rec[i][j] - a[i][j]).abs() < 1e-10 * tr, "trial {trial}: reconstruction off at {i},{j}");
                }
            }
        }
        // A diagonal matrix with repeated eigenvalues.
        let mut a = [[0.0f64; 6]; 6];
        for (i, v) in [3.0, 1.0, 1.0, 2.0, 2.0, 5.0].iter().enumerate() {
            a[i][i] = *v;
        }
        let (evals, evecs) = jacobi6(&a);
        assert_eq!(evals, [1.0, 1.0, 2.0, 2.0, 3.0, 5.0]);
        let vtv = mat6_mul(&mat6_transpose(&evecs), &evecs);
        for i in 0..6 {
            assert!((vtv[i][i] - 1.0).abs() < 1e-12);
        }
    }
}
