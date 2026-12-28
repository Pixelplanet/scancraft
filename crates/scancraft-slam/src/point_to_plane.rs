//! Robust point-to-plane ICP (Gauss-Newton on SE(3), small-angle linearisation).

use glam::{DQuat, DVec3, Quat, Vec3};
use kiddo::{ImmutableKdTree, SquaredEuclidean};
use scancraft_core::Transform;
use std::sync::Arc;

/// One immutable target per version of the registration model. A failed
/// attempt, locating frame or non-keyframe normally leaves the model alone.
/// Even merging into an occupied voxel can move a point, and carving can
/// renumber all later points (including their jitter). Make every write go
/// through edit so neither change can leave an old tree in use.
pub(crate) struct RegistrationModel {
    map: crate::VoxelMap,
    cached: Option<Arc<PlaneTarget>>,
}

impl std::ops::Deref for RegistrationModel {
    type Target = crate::VoxelMap;

    fn deref(&self) -> &Self::Target {
        &self.map
    }
}

impl RegistrationModel {
    pub fn new(voxel_mm: f32) -> Self {
        Self { map: crate::VoxelMap::new(voxel_mm), cached: None }
    }

    pub fn edit(&mut self) -> &mut crate::VoxelMap {
        self.cached = None;
        &mut self.map
    }

    pub fn target(&mut self) -> Arc<PlaneTarget> {
        let _span = scancraft_core::prof::span("x.plane_target_new");
        let points = self.map.surfels();
        self.cached.get_or_insert_with(|| {
            Arc::new(PlaneTarget::build(
                points.iter().map(|s| s.position.to_array()).collect(),
                points.iter().map(|s| s.normal).collect(),
            ))
        }).clone()
    }

    #[cfg(test)]
    pub fn check_target(&mut self) {
        let kept = self.target();
        assert!(Arc::ptr_eq(&kept, &self.target()));
        let fresh = PlaneTarget::new(
            self.surfels().iter().map(|s| s.position).collect(),
            self.surfels().iter().map(|s| s.normal).collect(),
        );
        assert_eq!(kept.points, fresh.points);
        assert_eq!(kept.normals, fresh.normals);
        for s in self.surfels() {
            let query = s.position + Vec3::new(0.7, -0.5, 1.2);
            assert_eq!(kept.nearest(query), fresh.nearest(query));
        }
    }
}

/// Oriented target surface with a nearest-neighbour index.
pub struct PlaneTarget {
    points: Vec<[f32; 3]>,
    normals: Vec<Vec3>,
    tree: ImmutableKdTree<f32, 3>,
}

impl std::fmt::Debug for PlaneTarget {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PlaneTarget({} points)", self.len())
    }
}

impl PlaneTarget {
    /// Whether `w` lies on the target: near a point of it (4 mm) and within `mm` of its surface.
    pub(crate) fn explains(&self, w: Vec3, mm: f32) -> bool {
        let (d_sq, i) = self.nearest(w);
        d_sq <= 16.0 && self.normals[i].dot(w - Vec3::from_array(self.points[i])).abs() <= mm
    }


    pub fn new(points: Vec<Vec3>, normals: Vec<Vec3>) -> Self {
        Self::build(points.iter().map(|p| p.to_array()).collect(), normals)
    }

    fn build(points: Vec<[f32; 3]>, normals: Vec<Vec3>) -> Self {
        // kiddo's immutable tree panics when many points share one coordinate on an axis (e.g. a
        // perfectly flat, axis-aligned surface). Break exact ties with a deterministic jitter of
        // about a micrometre, far below sensor precision; lookups still return the true points.
        //
        // Far from the origin that is below what an f32 can tell apart. A few points stay tied by chance,
        // and with a large model that still ends in the panic now and then: about one of 140 000 points
        // in a thousand (2026-12-27, a continued Cross Lines pass). It is then built with another jitter.
        let tree = |jitter: u32| {
            let jittered: Vec<[f32; 3]> = points
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    let h = (i as u32).wrapping_mul(2654435761).rotate_left(jitter);
                    let j = |shift: u32| ((h >> shift) & 0xff) as f32 * 4e-6;
                    [p[0] + j(0), p[1] + j(8), p[2] + j(16)]
                })
                .collect();
            ImmutableKdTree::new_from_slice(&jittered)
        };
        let tree = (0..8).find_map(|jitter| std::panic::catch_unwind(|| tree(jitter)).ok()).unwrap_or_else(|| tree(8));
        Self { points, normals, tree }
    }

    pub fn len(&self) -> usize {
        self.points.len()
    }

    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    fn nearest(&self, p: Vec3) -> (f32, usize) {
        // The tree panics on a point that is none. It is near nothing.
        if !p.is_finite() {
            return (f32::INFINITY, 0);
        }
        let nn = self.tree.nearest_one::<SquaredEuclidean>(&p.to_array());
        (nn.distance, nn.item as usize)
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

/// Aligns oriented `source` points (sensor frame) to `target` (world frame), starting at `guess`.
/// `gates_mm` is the coarse-to-fine schedule of correspondence distances; each stage runs
/// `iterations` Gauss-Newton steps or until the update is negligible.
pub fn align(source: &[(Vec3, Vec3)], target: &PlaneTarget, guess: Transform, gates_mm: &[f32], iterations: usize) -> AlignResult {
    align_impl(source, target, guess, gates_mm, iterations, false)
}

/// The coarse gates of [`settled`] look at every second point, but at no fewer than the first and
/// no more than the second of these. They only bring the frame near enough for the finest gate,
/// which decides the pose with all of its points.
const COARSE_POINTS: (usize, usize) = (400, 2000);

/// Geometry-only registration. Budget extra iterations only at the finest
/// gate, where a premature stop biases the next velocity estimate.
pub(crate) fn settled(source: &[(Vec3, Vec3)], target: &PlaneTarget, guess: Transform, gates_mm: &[f32], iterations: usize) -> AlignResult {
    align_impl(source, target, guess, gates_mm, iterations, true)
}

/// Also use the final robust scale when comparing two settled fits.
pub(crate) fn huber_scale(gate: f32) -> f64 {
    (gate as f64 * 0.25).max(0.5)
}

/// Below this many visited points an accumulation stays sequential: the plain loop is fast enough
/// and bit-identical to the plain loop. Larger ones run in ordered chunks (below).
const PAR_MIN_POINTS: usize = 1000;
/// Visited points per parallel chunk of [`accumulate`].
const PAR_CHUNK_POINTS: usize = 1024;

/// One Gauss-Newton accumulation over the source, visited every `step`-th point. Chunks are
/// multiples of `step`, so each chunk visits exactly the points the plain loop would visit in its
/// place, and the partial sums fold in chunk order: the result is deterministic, and a replay
/// matches the live run bit for bit.
#[allow(clippy::too_many_arguments)]
fn accumulate(
    source: &[(Vec3, Vec3)],
    step: usize,
    rot: DQuat,
    trans: DVec3,
    target: &PlaneTarget,
    gate_sq: f32,
    huber: f64,
) -> ([[f64; 6]; 6], [f64; 6], usize) {
    let visited = source.len().div_ceil(step);
    if visited < PAR_MIN_POINTS {
        return accumulate_slice(source, step, rot, trans, target, gate_sq, huber);
    }
    use rayon::prelude::*;
    let partials: Vec<_> = source
        .par_chunks(PAR_CHUNK_POINTS * step)
        .map(|chunk| accumulate_slice(chunk, step, rot, trans, target, gate_sq, huber))
        .collect();
    let mut ata = [[0.0f64; 6]; 6];
    let mut atb = [0.0f64; 6];
    let mut used = 0usize;
    for (pa, pb, pu) in partials {
        for a in 0..6 {
            atb[a] += pb[a];
            for b in a..6 {
                ata[a][b] += pa[a][b];
            }
        }
        used += pu;
    }
    (ata, atb, used)
}

/// The plain accumulation loop over `slice`, visiting every `step`-th point.
#[allow(clippy::too_many_arguments)]
fn accumulate_slice(
    slice: &[(Vec3, Vec3)],
    step: usize,
    rot: DQuat,
    trans: DVec3,
    target: &PlaneTarget,
    gate_sq: f32,
    huber: f64,
) -> ([[f64; 6]; 6], [f64; 6], usize) {
    let mut ata = [[0.0f64; 6]; 6];
    let mut atb = [0.0f64; 6];
    let mut used = 0usize;
    for &(p, n_src) in slice.iter().step_by(step) {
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
        let w = if r.abs() <= huber { 1.0 } else { huber / r.abs() };
        let c = pw.cross(n);
        let j = [c.x, c.y, c.z, n.x, n.y, n.z];
        for a in 0..6 {
            atb[a] -= w * j[a] * r;
            for b in a..6 {
                ata[a][b] += w * j[a] * j[b];
            }
        }
        used += 1;
    }
    (ata, atb, used)
}

fn align_impl(source: &[(Vec3, Vec3)], target: &PlaneTarget, guess: Transform, gates_mm: &[f32], iterations: usize, settle: bool) -> AlignResult {
    let _al = scancraft_core::prof::span("x.align");
    let mut rot = guess.rotation.as_dquat();
    let mut trans = guess.translation.as_dvec3();
    let empty = AlignResult { pose: guess, inliers: 0, rmse_mm: f32::INFINITY, inlier_ratio: 0.0 };
    if source.is_empty() || target.is_empty() {
        return empty;
    }

    let (few, many) = COARSE_POINTS;
    let coarse_step = if settle && source.len() >= 2 * few { source.len().div_ceil(many).max(2) } else { 1 };
    for (stage, &gate) in gates_mm.iter().enumerate() {
        let last = stage + 1 == gates_mm.len();
        let step = if last { 1 } else { coarse_step };
        let fine = settle && last;
        let limit = if fine { iterations.saturating_add(20) } else { iterations };
        let gate_sq = gate * gate;
        // Huber threshold: a fraction of the gate, but never below the sensor noise level.
        let huber = huber_scale(gate);
        for _ in 0..limit {
            let (mut ata, atb, used) = accumulate(source, step, rot, trans, target, gate_sq, huber);
            if used < 12 {
                return empty;
            }
            // Light Levenberg damping: directions the geometry does not constrain (e.g. sliding
            // along a flat wall) stay where the guess put them instead of making the system singular.
            let trace: f64 = (0..6).map(|a| ata[a][a]).sum();
            for a in 0..6 {
                ata[a][a] += 1e-6 * trace + 1e-9;
                for b in 0..a {
                    ata[a][b] = ata[b][a];
                }
            }
            let Some(x) = solve6(ata, atb) else { return empty };
            let omega = DVec3::new(x[0], x[1], x[2]);
            let dt = DVec3::new(x[3], x[4], x[5]);
            let d_rot = if omega.length() > 1e-12 { DQuat::from_scaled_axis(omega) } else { DQuat::IDENTITY };
            rot = (d_rot * rot).normalize();
            trans = d_rot * trans + dt;
            // A small normal residual can hide a large tangential slide.
            // Test the actual pose update. At 0.4 m this stops below
            // 0.005 mm, one percent of the Huber noise floor.
            if omega.length() < 1e-5 && dt.length() < 1e-3 {
                break;
            }
        }
    }

    // Score with the finest gate.
    let gate = gates_mm.last().copied().unwrap_or(1.0);
    let score = |&(p, n_src): &(Vec3, Vec3)| {
        let pw = rot * p.as_dvec3() + trans;
        let (d_sq, i) = target.nearest(pw.as_vec3());
        if d_sq <= gate * gate && (rot * n_src.as_dvec3()).dot(target.normals[i].as_dvec3()) >= 0.5 {
            let r = target.normals[i].as_dvec3().dot(pw - Vec3::from_array(target.points[i]).as_dvec3());
            Some(r * r)
        } else {
            None
        }
    };
    // Queries are independent. Add the squared errors one by one in
    // source order even when Rayon computed them on different threads.
    let sum = |(n, sq), r| (n + 1usize, sq + r);
    let (inliers, sq) = if source.len() >= 2 * PAR_CHUNK_POINTS && rayon::current_num_threads() > 1 {
        use rayon::prelude::*;
        let scores: Vec<_> = source.par_iter().with_min_len(512).map(score).collect();
        scores.into_iter().flatten().fold((0, 0.0f64), sum)
    } else {
        source.iter().filter_map(score).fold((0, 0.0f64), sum)
    };
    AlignResult {
        pose: Transform { rotation: Quat::from(rot.as_quat()), translation: trans.as_vec3(), scale: Vec3::ONE },
        inliers,
        rmse_mm: if inliers > 0 { (sq / inliers as f64).sqrt() as f32 } else { f32::INFINITY },
        inlier_ratio: inliers as f32 / source.len() as f32,
    }
}

/// How far a source point placed by `pose` is off the target surface, along its normal, if one lies
/// within `gate` and faces the same way.
pub(crate) fn offset(&(p, n): &(Vec3, Vec3), target: &PlaneTarget, pose: &Transform, gate: f32) -> Option<f32> {
    let pw = pose.transform_point3(p);
    let (d_sq, i) = target.nearest(pw);
    let m = target.normals[i];
    (d_sq <= gate * gate && (pose.rotation * n).dot(m) >= 0.5).then(|| m.dot(pw - Vec3::from_array(target.points[i])).abs())
}

/// Of the source points with known surface straight in front of or behind them, the share that
/// lies on it (within `gate`). Unlike [`AlignResult::inlier_ratio`] it does not count points over
/// ground the target does not cover, so a place seen only in part is not judged worse for that.
pub(crate) fn agreement(source: &[(Vec3, Vec3)], target: &PlaneTarget, pose: &Transform, gate: f32) -> f32 {
    let (mut known, mut on) = (0usize, 0usize);
    for &(p, n_src) in source {
        let pw = pose.transform_point3(p);
        let (d_sq, i) = target.nearest(pw);
        let along = target.normals[i].dot(pw - Vec3::from_array(target.points[i]));
        if d_sq > (4.0 * gate).powi(2) || d_sq - along * along > gate * gate {
            continue;
        }
        known += 1;
        on += (d_sq <= gate * gate && (pose.rotation * n_src).dot(target.normals[i]) >= 0.5) as usize;
    }
    on as f32 / known.max(1) as f32
}

/// How `source` lies on the target at `pose`: the share of its points with known surface straight in
/// front of or behind them (as in [`agreement`]), and the RMS distance of those that lie on it.
pub(crate) fn residual(source: &[(Vec3, Vec3)], target: &PlaneTarget, pose: &Transform, gate: f32) -> (f32, f32) {
    let (mut known, mut on, mut sq) = (0usize, 0usize, 0f32);
    for &(p, n_src) in source {
        let pw = pose.transform_point3(p);
        let (d_sq, i) = target.nearest(pw);
        let along = target.normals[i].dot(pw - Vec3::from_array(target.points[i]));
        if d_sq > (4.0 * gate).powi(2) || d_sq - along * along > gate * gate {
            continue;
        }
        known += 1;
        if d_sq <= gate * gate && (pose.rotation * n_src).dot(target.normals[i]) >= 0.5 {
            on += 1;
            sq += along * along;
        }
    }
    let rms = if on == 0 { f32::INFINITY } else { (sq / on as f32).sqrt() };
    (known as f32 / source.len().max(1) as f32, rms)
}

/// A small motion of a frame: a turn about `pivot` and a shift, for each millimetre that its points
/// move on average.
pub(crate) struct Motion {
    pivot: Vec3,
    turn: Vec3,
    shift: Vec3,
}

impl Motion {
    pub(crate) fn moved(&self, pose: &Transform, mm: f32) -> Transform {
        let turn = Quat::from_scaled_axis(self.turn * mm);
        let translation = turn * (pose.translation - self.pivot) + self.pivot + self.shift * mm;
        Transform { rotation: (turn * pose.rotation).normalize(), translation, scale: Vec3::ONE }
    }
}

/// The motion that the matched surface resists least at `pose`: a round part turns about its axis,
/// a flat one slides along itself.
pub(crate) fn weakest(source: &[(Vec3, Vec3)], target: &PlaneTarget, pose: &Transform, gate: f32) -> Option<Motion> {
    let matched: Vec<(DVec3, DVec3)> = source
        .iter()
        .filter_map(|&(p, n)| {
            let pw = pose.transform_point3(p);
            let (d_sq, i) = target.nearest(pw);
            let m = target.normals[i];
            (d_sq <= gate * gate && (pose.rotation * n).dot(m) >= 0.5).then_some((pw.as_dvec3(), m.as_dvec3()))
        })
        .collect();
    softest(&matched).map(|s| s.0)
}

/// How firmly a surface holds its own place: the millimetres along its normals that its points move
/// on average (RMS) for each millimetre of the motion it resists least. 0 for a plane or a surface of
/// revolution, whose shape does not say how far it slid or turned.
pub(crate) fn hold(source: &[(Vec3, Vec3)]) -> f32 {
    let points: Vec<_> = source.iter().map(|(p, n)| (p.as_dvec3(), n.as_dvec3())).collect();
    softest(&points).map_or(0.0, |s| s.1 as f32)
}

/// The motion that points with normals resist least, and how much they resist it ([`hold`]).
fn softest(matched: &[(DVec3, DVec3)]) -> Option<(Motion, f64)> {
    if matched.len() < 12 {
        return None;
    }
    let count = matched.len() as f64;
    let pivot = matched.iter().map(|m| m.0).sum::<DVec3>() / count;
    // Turns are measured by what they move at the usual distance from the pivot.
    let radius = (matched.iter().map(|m| (m.0 - pivot).length_squared()).sum::<f64>() / count).sqrt().max(1.0);
    let mut ata = [[0f64; 6]; 6];
    for &(p, n) in matched {
        let c = (p - pivot).cross(n) / radius;
        let j = [c.x, c.y, c.z, n.x, n.y, n.z];
        for a in 0..6 {
            for b in 0..6 {
                ata[a][b] += j[a] * j[b] / count;
            }
        }
    }
    for (a, row) in ata.iter_mut().enumerate() {
        row[a] += 1e-6;
    }
    // Inverse iteration ends in the eigenvector of the smallest eigenvalue. No motion of interest is
    // at right angles to this uneven start.
    let mut v = [0.3, 0.5, 0.4, 0.45, 0.35, 0.4];
    for _ in 0..50 {
        v = solve6(ata, v)?;
        let length = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        v = v.map(|x| x / length);
    }
    let turn = DVec3::new(v[0], v[1], v[2]) / radius;
    let shift = DVec3::new(v[3], v[4], v[5]);
    let moved = (matched.iter().map(|m| (turn.cross(m.0 - pivot) + shift).length_squared()).sum::<f64>() / count).sqrt();
    // Points in one row do not move when they turn about it.
    if !moved.is_finite() || moved < 1e-3 {
        return None;
    }
    let along = (matched.iter().map(|m| (turn.cross(m.0 - pivot) + shift).dot(m.1).powi(2)).sum::<f64>() / count).sqrt();
    Some((Motion { pivot: pivot.as_vec3(), turn: (turn / moved).as_vec3(), shift: (shift / moved).as_vec3() }, along / moved))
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
fn a_round_or_flat_surface_does_not_hold_its_place_and_a_box_corner_does() {
    let grid = |f: &dyn Fn(f32, f32) -> (Vec3, Vec3)| -> Vec<_> { (0..20).flat_map(|i| (0..20).map(move |j| (i as f32, j as f32))).map(|(i, j)| f(i, j)).collect() };
    let plane = grid(&|i, j| (Vec3::new(i, j, 0.0), Vec3::Z));
    let round = grid(&|i, j| {
        let n = Vec3::new((i * 0.1).cos(), (i * 0.1).sin(), 0.0);
        (n * 30.0 + Vec3::Z * j * 3.0, n)
    });
    let corner: Vec<_> = [(Vec3::X, Vec3::Y, Vec3::Z), (Vec3::Y, Vec3::Z, Vec3::X), (Vec3::Z, Vec3::X, Vec3::Y)]
        .into_iter()
        .flat_map(|(a, b, n)| grid(&move |i, j| (a * i + b * j, n)))
        .collect();
    assert!(hold(&plane) < 0.01 && hold(&round) < 0.01, "{} {}", hold(&plane), hold(&round));
    assert!(hold(&corner) > 0.2, "{}", hold(&corner));
}

#[test]
fn a_model_with_points_tied_by_chance_still_gets_its_index() {
    // 4 m out, where an f32 has steps of a quarter micrometre: ties are common. kiddo's builder ends in
    // a panic on these three.
    for seed in [104_u64, 118, 159] {
        let mut s = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ 1;
        let mut random = || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            4000.0 + (s >> 40) as f32 / (1_u64 << 24) as f32 * 20.0
        };
        let points: Vec<Vec3> = (0..140_789).map(|_| Vec3::new(random(), random(), random())).collect();
        let target = PlaneTarget::new(points.clone(), vec![Vec3::Z; points.len()]);
        let (d, i) = target.nearest(points[17]);
        assert!(d < 1e-4 && points[i].distance(points[17]) < 0.01);
    }
}

#[test]
fn score_checks_rotated_normals_even_without_iterations() {
    let target = PlaneTarget::new(vec![Vec3::ZERO], vec![Vec3::Z]);
    let pose = Transform::from_rotation_translation(Quat::from_rotation_x(std::f32::consts::PI), Vec3::ZERO);
    let score = |n| align(&[(Vec3::ZERO, n)], &target, pose, &[2.0], 0);
    assert_eq!(score(Vec3::Z).inliers, 0);
    assert_eq!(score(-Vec3::Z).inliers, 1);
}

#[test]
fn parallel_scores_keep_the_scalar_sum() {
    let source: Vec<_> = (0..4097).map(|i| {
        let v = (0.13 * i as f32).sin();
        (Vec3::new(0.0, 0.0, v), if i % 7 == 0 { -Vec3::Z } else { Vec3::Z })
    }).collect();
    let target = PlaneTarget::new(vec![Vec3::ZERO], vec![Vec3::Z]);
    let score = |threads| {
        rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap().install(|| {
            align(&source, &target, Transform::default(), &[0.8], 0)
        })
    };
    let (a, b) = (score(1), score(4));
    assert!(a.inliers > 0 && a.inliers < source.len());
    assert_eq!(a.inliers, b.inliers);
    assert_eq!(a.rmse_mm.to_bits(), b.rmse_mm.to_bits());
}

// Keep the default registration and its reduction order independent of the optional joint rows.
mod joint_fit;
pub use joint_fit::*;
