//! Refinement of alignments:
//!
//! - [`refine_global`], after every pass is aligned: point-to-plane ICP between each pair of
//!   overlapping passes gives relative-pose measurements, and a pose graph over all passes (the
//!   reference fixed) spreads the residual errors instead of accumulating them;
//! - [`refine_shell`], for one pair: point-to-plane ICP that also uses the two faces of a wall
//!   (an inside scan against an outside scan), pulling them to the wall thickness, which it
//!   estimates as a seventh unknown.

use glam::{DQuat, DVec3, Vec3};
use rayon::prelude::*;
use scancraft_core::Transform;
use scancraft_slam::point_to_plane::{align, PlaneTarget};

use crate::cloud::{downsample, downsample_to, transform_oriented, Index};
use crate::quality::{evaluate, evaluate_sampled, Quality, QualityConfig, Verdict};
use crate::{compose, Alignment, Oriented, PassCloud, View};

pub struct RefineInput<'a> {
    pub cloud: &'a PassCloud,
    /// Current alignment: project <- pass.
    pub pose: Transform,
    /// Held in place (the reference pass).
    pub fixed: bool,
}

#[derive(Debug, Clone)]
pub struct RefineConfig {
    pub sample_mm: f32,
    /// Pairs whose overlap (fraction of the smaller pass) is below this are not linked.
    pub min_overlap: f32,
    pub iterations: usize,
    /// Robust pose graph: a link whose residual displacement exceeds this (mm) is down-weighted
    /// (Huber), so one bad pairwise fit cannot pull the others. `None`: plain least squares.
    pub huber_mm: Option<f32>,
    /// Pairwise ICP also pairs the two faces of a wall ([`refine_shell`]'s model), for passes
    /// that see a part from inside and outside.
    pub shell: bool,
    /// With [`RefineConfig::shell`]: keep the wall between two passes as thick as it is at the given
    /// poses, instead of fitting the thickness with the pose. For passes placed through a wall
    /// ([`crate::ThroughWall`]): their thickness was settled on more evidence than one fit has, and on
    /// a gently bent sheet the fit would let it go.
    pub hold_walls: bool,
}

impl Default for RefineConfig {
    fn default() -> Self {
        RefineConfig { sample_mm: 1.5, min_overlap: 0.05, iterations: 15, huber_mm: None, shell: false, hold_walls: false }
    }
}

/// One pairwise link of the graph.
#[derive(Debug, Clone, Copy)]
pub struct RefineEdge {
    pub a: usize,
    pub b: usize,
    pub overlap: f32,
    pub rmse_mm: f32,
    /// How far the pair's overlap moved apart from the ICP fit, before and after refinement, mm.
    pub residual_before_mm: f32,
    pub residual_after_mm: f32,
    /// Wall thickness between the pair (with [`RefineConfig::shell`] and enough wall pairs), mm.
    pub thickness_mm: Option<f32>,
}

#[derive(Debug, Clone)]
pub struct RefineResult {
    /// New project <- pass transforms, in input order.
    pub poses: Vec<Transform>,
    pub edges: Vec<RefineEdge>,
}

impl RefineResult {
    pub fn rms_before(&self) -> f32 {
        rms(self.edges.iter().map(|e| e.residual_before_mm))
    }
    pub fn rms_after(&self) -> f32 {
        rms(self.edges.iter().map(|e| e.residual_after_mm))
    }
}

fn rms(v: impl Iterator<Item = f32>) -> f32 {
    let (s, n) = v.fold((0.0f32, 0usize), |(s, n), x| (s + x * x, n + 1));
    if n == 0 { 0.0 } else { (s / n as f32).sqrt() }
}

#[derive(Clone, Copy, Debug)]
struct Pose {
    r: DQuat,
    t: DVec3,
}

impl Pose {
    fn of(t: &Transform) -> Self {
        Pose { r: t.rotation.as_dquat().normalize(), t: t.translation.as_dvec3() }
    }
    fn to_transform(self) -> Transform {
        crate::rigid(self.r.as_quat(), self.t.as_vec3())
    }
    fn mul(self, o: Pose) -> Pose {
        Pose { r: (self.r * o.r).normalize(), t: self.r * o.t + self.t }
    }
    fn inv(self) -> Pose {
        let r = self.r.inverse();
        Pose { r, t: -(r * self.t) }
    }
    fn apply(self, p: DVec3) -> DVec3 {
        self.r * p + self.t
    }
    /// exp(delta) ∘ self, delta = (rotation vector, translation).
    fn perturbed(self, d: &[f64]) -> Pose {
        let w = DVec3::new(d[0], d[1], d[2]);
        let dr = if w.length() > 1e-15 { DQuat::from_scaled_axis(w) } else { DQuat::IDENTITY };
        Pose { r: (dr * self.r).normalize(), t: dr * self.t + DVec3::new(d[3], d[4], d[5]) }
    }
}

/// A relative-pose measurement: pass `a` in the frame of pass `b` (`b <- a`).
struct Measurement {
    a: usize,
    b: usize,
    z: Pose,
    weight: f64,
    /// Overlap centroid in `a`'s frame and its radius: residuals are measured there.
    centre: DVec3,
    radius: f64,
    overlap: f32,
    rmse: f32,
    thickness: Option<f32>,
}

/// Refines the poses of all passes jointly.
pub fn refine_global(inputs: &[RefineInput], config: &RefineConfig) -> RefineResult {
    let n = inputs.len();
    let poses: Vec<Pose> = inputs.iter().map(|i| Pose::of(&i.pose)).collect();
    if n < 2 {
        return RefineResult { poses: inputs.iter().map(|i| i.pose).collect(), edges: Vec::new() };
    }
    // Samples in the project frame at the current poses.
    let samples: Vec<Vec<Oriented>> = inputs.par_iter().map(|i| transform_oriented(&downsample_to(&i.cloud.points, config.sample_mm, 40_000).0, &i.pose)).collect();
    let planes: Vec<PlaneTarget> = samples.par_iter().map(|s| PlaneTarget::new(s.iter().map(|p| p.0).collect(), s.iter().map(|p| p.1).collect())).collect();
    let indices: Vec<Index> = samples.par_iter().map(|s| Index::new(s.iter().map(|p| p.0).collect())).collect();

    // Pairwise measurements.
    let pairs: Vec<(usize, usize)> = (0..n).flat_map(|a| (a + 1..n).map(move |b| (a, b))).collect();
    let gate = 3.0 * config.sample_mm;
    let measurements: Vec<Measurement> = pairs
        .par_iter()
        .filter_map(|&(a, b)| {
            // Overlap at the current poses: the smaller pass moves onto the larger.
            let (src, dst) = if samples[a].len() <= samples[b].len() { (a, b) } else { (b, a) };
            let close: Vec<Vec3> = samples[src].iter().filter(|(p, _)| indices[dst].nearest(*p).is_some_and(|(d, _)| d <= gate * gate)).map(|(p, _)| *p).collect();
            let overlap = close.len() as f32 / samples[src].len().max(1) as f32;
            if overlap < config.min_overlap || close.len() < 200 {
                return None;
            }
            let gates = [gate, 2.0 * config.sample_mm, 1.2 * config.sample_mm];
            let (fit, inliers, rmse, thickness) = if config.shell {
                let icp = shell_icp(&samples[src], &samples[dst], &indices[dst], Transform::default(), &gates, &ShellConfig { fixed_thickness: config.hold_walls, ..ShellConfig::default() });
                (icp.pose, icp.same + icp.wall, icp.rmse(), (icp.wall >= 100).then_some(icp.thickness))
            } else {
                let r = align(&samples[src], &planes[dst], Transform::default(), &gates, 10);
                (r.pose, r.inliers, r.rmse_mm, None)
            };
            if inliers < 200 || rmse > 2.0 {
                return None;
            }
            // The fit corrects src in the project frame: project <- src' = delta * T_src.
            // Measurement of src in dst's frame: T_dst^-1 * delta * T_src.
            let delta = Pose::of(&fit);
            let z = poses[dst].inv().mul(delta).mul(poses[src]);
            let c = close.iter().copied().sum::<Vec3>() / close.len() as f32;
            let radius = (close.iter().map(|p| (*p - c).length_squared()).sum::<f32>() / close.len() as f32).sqrt().max(10.0);
            let centre = poses[src].inv().apply(c.as_dvec3());
            Some(Measurement { a: src, b: dst, z, weight: inliers as f64, centre, radius: radius as f64, overlap, rmse, thickness })
        })
        .collect();

    let residual = |m: &Measurement, p: &[Pose]| -> [f64; 6] {
        // Where a's overlap lands via the graph vs. via the measurement, both in b's frame.
        let predicted = p[m.b].inv().mul(p[m.a]);
        let e = m.z.inv().mul(predicted);
        let w = e.r.to_scaled_axis() * m.radius;
        let d = e.apply(m.centre) - m.centre;
        let s = m.weight.sqrt();
        [w.x * s, w.y * s, w.z * s, d.x * s, d.y * s, d.z * s]
    };
    let displacement = |m: &Measurement, p: &[Pose]| -> f32 {
        let predicted = p[m.b].inv().mul(p[m.a]);
        let e = m.z.inv().mul(predicted);
        // Largest displacement over the overlap: centre shift plus rotation over the radius.
        ((e.apply(m.centre) - m.centre).length() + e.r.to_scaled_axis().length() * m.radius) as f32
    };

    let free: Vec<usize> = (0..n).filter(|&i| !inputs[i].fixed).collect();
    let mut current = poses.clone();
    if !free.is_empty() && !measurements.is_empty() {
        let dim = 6 * free.len();
        let slot = |i: usize| free.iter().position(|&f| f == i);
        let mut lambda = 1e-6;
        for _ in 0..config.iterations {
            // Huber weights from the current residuals (fixed within the step).
            let scale: Vec<f64> = measurements
                .iter()
                .map(|m| match config.huber_mm {
                    Some(k) => {
                        let d = displacement(m, &current) as f64;
                        if d <= k as f64 { 1.0 } else { (k as f64 / d).sqrt() }
                    }
                    None => 1.0,
                })
                .collect();
            let weighted = |k: usize, p: &[Pose]| residual(&measurements[k], p).map(|x| x * scale[k]);
            let mut h = vec![0.0f64; dim * dim];
            let mut g = vec![0.0f64; dim];
            let mut cost = 0.0;
            for (k, m) in measurements.iter().enumerate() {
                let r0 = weighted(k, &current);
                cost += r0.iter().map(|x| x * x).sum::<f64>();
                // Numeric Jacobian with respect to the two endpoints.
                let mut cols: Vec<(usize, [f64; 6])> = Vec::new();
                for node in [m.a, m.b] {
                    let Some(s) = slot(node) else { continue };
                    for j in 0..6 {
                        let mut d = [0.0; 6];
                        let eps = if j < 3 { 1e-6 } else { 1e-4 };
                        d[j] = eps;
                        let mut p = current.clone();
                        p[node] = current[node].perturbed(&d);
                        let r1 = weighted(k, &p);
                        let mut col = [0.0; 6];
                        for q in 0..6 {
                            col[q] = (r1[q] - r0[q]) / eps;
                        }
                        cols.push((6 * s + j, col));
                    }
                }
                for &(ia, ca) in &cols {
                    g[ia] += (0..6).map(|q| ca[q] * r0[q]).sum::<f64>();
                    for &(ib, cb) in &cols {
                        h[ia * dim + ib] += (0..6).map(|q| ca[q] * cb[q]).sum::<f64>();
                    }
                }
            }
            let trace: f64 = (0..dim).map(|i| h[i * dim + i]).sum::<f64>() / dim as f64;
            for i in 0..dim {
                h[i * dim + i] += lambda * trace + 1e-9;
            }
            let Some(step) = solve(h, g.iter().map(|x| -x).collect(), dim) else { break };
            let mut next = current.clone();
            for (s, &i) in free.iter().enumerate() {
                next[i] = current[i].perturbed(&step[6 * s..6 * s + 6]);
            }
            let next_cost: f64 = (0..measurements.len()).map(|k| weighted(k, &next).iter().map(|x| x * x).sum::<f64>()).sum();
            if next_cost < cost {
                current = next;
                lambda = (lambda * 0.3).max(1e-9);
                if cost - next_cost < 1e-9 * cost.max(1.0) {
                    break;
                }
            } else {
                lambda *= 10.0;
                if lambda > 1e3 {
                    break;
                }
            }
        }
    }
    let edges = measurements
        .iter()
        .map(|m| RefineEdge {
            a: m.a,
            b: m.b,
            overlap: m.overlap,
            rmse_mm: m.rmse,
            residual_before_mm: displacement(m, &poses),
            residual_after_mm: displacement(m, &current),
            thickness_mm: m.thickness,
        })
        .collect();
    RefineResult { poses: current.into_iter().map(Pose::to_transform).collect(), edges }
}

/// A re-fit displacement beyond this counts as a slide: the accuracy the app promises a placed
/// pass (the marker limit of `tests/real_data.rs`, 1.2 mm). Deliberately a fixed distance and not
/// a fraction of the pass's extent: it is an RMS displacement of the pass's own points in mm, the
/// same error for the user on a 40 mm and a 400 mm part; scaling it by size would let a big part
/// slide further unflagged (`docs/reports/2026-12-03-align-rim-slide.md`, verification fixes).
pub const SLID_LIMIT_MM: f32 = 1.2;

/// One free pass re-fitted alone against the union of all the other placed passes, those held.
#[derive(Debug, Clone)]
pub struct Refit {
    /// Index into the inputs [`refit_free_passes`] was given.
    pub index: usize,
    /// project <- pass after the re-fit (the given pose when the re-fit was not usable).
    pub pose: Transform,
    /// RMS displacement of the pass's points from the given pose to the re-fit's, mm.
    pub slid_mm: f32,
    /// The pass against the union of the others before and after, on the config's sample grid;
    /// `None` when the union is empty.
    pub before: Option<Quality>,
    pub after: Option<Quality>,
}

impl Refit {
    /// The re-fit moved the pass further than [`SLID_LIMIT_MM`]: the surfaces of the other passes
    /// do not hold it where it is, and another pose fits them at least as well.
    pub fn slid(&self) -> bool {
        self.slid_mm > SLID_LIMIT_MM
    }

    /// The re-fit's pose fits the union at least as well as the given one (the verdict is no
    /// worse, it does not contradict the data, and the same-side RMS does not rise).
    pub fn fits_at_least_as_well(&self) -> bool {
        let rank = |q: &Quality| match q.verdict() {
            Verdict::Good => 0,
            Verdict::Fair => 1,
            Verdict::Poor => 2,
        };
        match (&self.before, &self.after) {
            (Some(b), Some(a)) => {
                rank(a) <= rank(b)
                    && !a.contradicted()
                    && (!a.rmse_mm.is_finite() || a.rmse_mm <= b.rmse_mm * 1.1 + 0.02)
            }
            _ => false,
        }
    }
}

/// Re-fits every free input alone against the union of all the other inputs (held at their given
/// poses), with `config`: the pose the pass's own overlap with the others best supports.
///
/// A pose held by a narrow overlap (a rim band, one face of a wall) sits in a flat valley: the
/// surfaces let it slide along the contact while fitting as well. The joint refinement spreads
/// such a slide over every free pass and can be refused when one pair gets worse; this re-fit
/// holds the other passes and asks only where this one belongs. The displacement is the measure:
/// a well-pinned pose does not move, a weakly held one moves by millimetres.
pub fn refit_free_passes(inputs: &[RefineInput], config: &RefineConfig) -> Vec<Refit> {
    refit_free_passes_excluding(inputs, &[], config)
}

/// [`refit_free_passes`], with `excluded[j] == true` leaving input `j` out of every other pass's
/// union: a placement that is Poor or a guess between rivals is not evidence of where the other
/// passes belong, and must not pull them. Input `j` itself is still re-fitted when it is free.
pub fn refit_free_passes_excluding(inputs: &[RefineInput], excluded: &[bool], config: &RefineConfig) -> Vec<Refit> {
    let quality_config = QualityConfig::for_sample(config.sample_mm.max(1.0));
    let free: Vec<usize> = (0..inputs.len()).filter(|&i| !inputs[i].fixed).collect();
    let refit_one = |&i: &usize| {
        let mut others = PassCloud::default();
        for (j, input) in inputs.iter().enumerate() {
            if j != i && !excluded.get(j).copied().unwrap_or(false) {
                others.points.extend_from_slice(&transform_oriented(&input.cloud.points, &input.pose));
                others.views.extend(input.cloud.views.iter().map(|v| View { pose: compose(&input.pose, &v.pose), points: v.points.clone() }));
            }
        }
        let given = inputs[i].pose;
        let before = (!others.points.is_empty()).then(|| evaluate(inputs[i].cloud, &others, &given, quality_config));
        if others.points.is_empty() {
            return Refit { index: i, pose: given, slid_mm: 0.0, before, after: None };
        }
        let pair = [RefineInput { cloud: &others, pose: Transform::default(), fixed: true }, RefineInput { cloud: inputs[i].cloud, pose: given, fixed: false }];
        let fitted = refine_global(&pair, config).poses[1];
        let slid_mm = crate::rms_displacement_on(&given, &fitted, &crate::probe(&inputs[i].cloud.points, 3000));
        let after = evaluate(inputs[i].cloud, &others, &fitted, quality_config);
        Refit { index: i, pose: fitted, slid_mm, before, after: Some(after) }
    };
    // Every pass being re-fitted holds a copy of the other passes' points, so n passes in
    // parallel need n unions at once (O(n^2) points). Up to four free passes run in parallel (at
    // most four unions). With more, the passes are re-fitted one after the other: each re-fit is
    // parallel inside (`refine_global`, `evaluate`), so one union exists at a time. A bounded
    // thread pool would not bound this: a worker waiting on a nested join steals further outer
    // items, and so holds several unions.
    if free.len() <= MAX_PARALLEL_REFITS {
        free.par_iter().map(refit_one).collect()
    } else {
        free.iter().map(refit_one).collect()
    }
}

/// Free passes re-fitted at the same time by [`refit_free_passes_excluding`]; above this they run
/// one after the other.
const MAX_PARALLEL_REFITS: usize = 4;

/// What [`refit_weak_placements`] needs to know about one pass.
#[derive(Debug, Clone, Copy)]
pub struct WeakInput<'a> {
    pub cloud: &'a PassCloud,
    /// The reference defines the frame: it is never re-fitted and never left out of a union.
    pub reference: bool,
    /// The pass's place is a guess between rivals.
    pub ambiguous: bool,
}

/// Rounds of the weak re-fit of Align All.
pub const WEAK_REFIT_ROUNDS: usize = 2;

/// Align All's last step, in one place for the app and the real-data harness
/// (`examples/merge_ply.rs`): re-fits every free placed pass alone against the union of the other
/// placed ones ([`refit_free_passes_excluding`]), and returns per input how far a re-fit moved a
/// weakly held pass (mm), `None` when it was held. `poses[k]` (project <- pass, `None` when
/// unplaced) is replaced by the re-fit's pose where the pass slid ([`Refit::slid`]) and the re-fit
/// fits the union at least as well ([`Refit::fits_at_least_as_well`]); a re-fit that fits worse is
/// no evidence of a weak hold and changes nothing.
///
/// A pass that is a guess between rivals, or Poor against the others (scored on a `sample_mm`
/// grid before any re-fit, with views and support, like the app's read-out), is no evidence of
/// where the other passes belong and is left out of their unions; it is still re-fitted itself.
/// Only those are left out: a wrong member that still scores Fair stays in the union. That
/// includes a pass that itself slid (it is Fair or Good by construction), so in the first round a
/// correct pass that overlaps mostly with a slid neighbour can be pulled towards it, flagged and
/// moved. The second round measures against the updated poses and moves such a pass back; it
/// stays flagged ("check it"), which is the honest outcome of a placement that was shaky at some
/// point. The rounds are not a fixed point.
pub fn refit_weak_placements(inputs: &[WeakInput], poses: &mut [Option<Transform>], sample_mm: f32, config: &RefineConfig) -> Vec<Option<f32>> {
    let mut weak = vec![None; inputs.len()];
    let placed: Vec<usize> = (0..inputs.len()).filter(|&k| poses[k].is_some()).collect();
    if placed.len() < 2 {
        return weak;
    }
    let scored: Vec<(u32, &PassCloud, Option<Transform>)> = inputs.iter().zip(&*poses).enumerate().map(|(k, (p, t))| (k as u32, p.cloud, *t)).collect();
    let before = crate::quality::pass_qualities(&scored, sample_mm);
    let excluded: Vec<bool> = placed
        .iter()
        .map(|&k| {
            !inputs[k].reference
                && (inputs[k].ambiguous || before.iter().find(|(q, _)| *q == k as u32).is_some_and(|(_, q)| q.verdict() == Verdict::Poor))
        })
        .collect();
    for _ in 0..WEAK_REFIT_ROUNDS {
        let refit_inputs: Vec<RefineInput> = placed.iter().map(|&k| RefineInput { cloud: inputs[k].cloud, pose: poses[k].unwrap_or_default(), fixed: inputs[k].reference }).collect();
        let mut any = false;
        for r in refit_free_passes_excluding(&refit_inputs, &excluded, config) {
            if !r.slid() || !r.fits_at_least_as_well() {
                continue;
            }
            let k = placed[r.index];
            weak[k] = Some(r.slid_mm);
            poses[k] = Some(r.pose);
            any = true;
        }
        if !any {
            break;
        }
    }
    weak
}

/// Settings for [`refine_shell`].
#[derive(Debug, Clone, Copy)]
pub struct ShellConfig {
    /// Grid both passes are sampled on, mm.
    pub sample_mm: f32,
    /// Upper bound on the moving pass's samples (the grid is coarsened to stay below it).
    pub max_points: usize,
    /// Largest distance along the target normal between the two faces of a wall pair, mm.
    pub shell_range_mm: f32,
    /// Residuals up to this get full weight; larger ones are down-weighted (Huber), mm.
    pub huber_mm: f32,
    /// Gauss-Newton steps per correspondence gate.
    pub iterations: usize,
    /// Starting wall thickness, mm. `None`: the median gap of the wall pairs at the guess.
    pub thickness_mm: Option<f32>,
    /// Hold the thickness at `thickness_mm` (`None`: at the gap of the guess) instead of estimating it.
    pub fixed_thickness: bool,
}

impl Default for ShellConfig {
    fn default() -> Self {
        ShellConfig { sample_mm: 1.0, max_points: 60_000, shell_range_mm: 10.0, huber_mm: 0.5, iterations: 10, thickness_mm: None, fixed_thickness: false }
    }
}

/// The result of [`refine_shell`].
#[derive(Debug, Clone, Copy)]
pub struct ShellFit {
    /// target <- source, with its quality.
    pub alignment: Alignment,
    /// Estimated wall thickness, mm (the start value when too few wall pairs were found).
    pub thickness_mm: f32,
    /// Pairs of surfaces facing the same way, and pairs of the two faces of a wall, in the last
    /// step.
    pub same_pairs: usize,
    pub wall_pairs: usize,
    /// RMS residual of the same-facing pairs and of the wall pairs about the thickness, mm.
    pub same_rmse_mm: f32,
    pub wall_rmse_mm: f32,
}

/// Fine alignment from `guess` (target <- source) of passes that may see opposite faces of one
/// wall. Surfaces facing the same way are pulled together (point-to-plane); a source surface
/// facing against a target surface within [`ShellConfig::shell_range_mm`] is pulled to lie the
/// wall thickness `t` behind it, with `t` estimated with the pose (7 unknowns). Huber weights.
pub fn refine_shell(source: &PassCloud, target: &PassCloud, guess: Transform, config: &ShellConfig) -> ShellFit {
    let (src, fine) = downsample_to(&source.points, config.sample_mm, config.max_points);
    let tgt = downsample(&target.points, fine);
    let index = Index::new(tgt.iter().map(|p| p.0).collect());
    let icp = shell_icp(&src, &tgt, &index, guess, &[4.0 * fine, 2.5 * fine, 1.5 * fine], config);
    let quality = evaluate_sampled(&src, &tgt, &index, source, target, &icp.pose, QualityConfig::for_sample(fine.max(1.0)));
    ShellFit {
        alignment: Alignment { transform: icp.pose, quality },
        thickness_mm: icp.thickness,
        same_pairs: icp.same,
        wall_pairs: icp.wall,
        same_rmse_mm: icp.same_rmse,
        wall_rmse_mm: icp.wall_rmse,
    }
}

/// Result of [`shell_icp`].
struct ShellIcp {
    pose: Transform,
    thickness: f32,
    same: usize,
    wall: usize,
    same_rmse: f32,
    wall_rmse: f32,
}

impl ShellIcp {
    /// RMS residual over both kinds of pairs.
    fn rmse(&self) -> f32 {
        let sq = |n: usize, rmse: f32| if n > 0 { n as f32 * rmse * rmse } else { 0.0 };
        let n = self.same + self.wall;
        if n == 0 { f32::INFINITY } else { ((sq(self.same, self.same_rmse) + sq(self.wall, self.wall_rmse)) / n as f32).sqrt() }
    }
}

/// One correspondence of [`shell_icp`]: moved source point, target point and normal, and
/// whether it pairs the two faces of a wall.
type ShellPair = (DVec3, DVec3, DVec3, bool);

/// Correspondences of the moved `src` (rotation, translation) with `tgt`: the nearest target
/// point when it faces the same way within `gate`, otherwise the opposite-facing target point
/// within `gate` sideways and `range` along its normal.
fn shell_pairs(src: &[Oriented], tgt: &[Oriented], index: &Index, rot: DQuat, trans: DVec3, gate: f32, range: f32) -> Vec<ShellPair> {
    let gate_sq = gate * gate;
    src.par_iter()
        .filter_map(|&(p, n)| {
            let pw = rot * p.as_dvec3() + trans;
            let (pf, nw) = (pw.as_vec3(), (rot * n.as_dvec3()).as_vec3());
            let (d, i) = index.nearest_within(pf, gate_sq + range * range)?;
            let (q, nt) = tgt[i];
            if d <= gate_sq && nw.dot(nt) > 0.5 {
                return Some((pw, q.as_dvec3(), nt.as_dvec3(), false));
            }
            index
                .nearest_n(pf, 8)
                .into_iter()
                .filter_map(|(_, j)| {
                    let (q, nt) = tgt[j];
                    if nw.dot(nt) >= -0.5 {
                        return None;
                    }
                    let v = pf - q;
                    let offset = nt.dot(v);
                    let side = (v - nt * offset).length();
                    (offset.abs() <= range && side <= gate).then_some((side, q, nt))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, q, nt)| (pw, q.as_dvec3(), nt.as_dvec3(), true))
        })
        .collect()
}

/// Gauss-Newton over (rotation, translation, wall thickness) on sampled surfaces (`index` over
/// `tgt`), one stage per correspondence gate.
fn shell_icp(src: &[Oriented], tgt: &[Oriented], index: &Index, guess: Transform, gates: &[f32], config: &ShellConfig) -> ShellIcp {
    let range = config.shell_range_mm;
    let mut rot = guess.rotation.as_dquat().normalize();
    let mut trans = guess.translation.as_dvec3();
    let mut t = match config.thickness_mm {
        Some(t) => t as f64,
        None => {
            // Median gap of the wall pairs at the guess.
            let mut gaps: Vec<f64> = shell_pairs(src, tgt, index, rot, trans, gates.first().copied().unwrap_or(3.0), range).iter().filter(|p| p.3).map(|&(pw, q, n, _)| -n.dot(pw - q)).collect();
            gaps.sort_by(f64::total_cmp);
            gaps.get(gaps.len() / 2).copied().unwrap_or(0.0).clamp(0.0, range as f64)
        }
    };
    for &gate in gates {
        let huber = (gate as f64 * 0.25).max(config.huber_mm as f64);
        for _ in 0..config.iterations {
            let pairs = shell_pairs(src, tgt, index, rot, trans, gate, range);
            if pairs.len() < 12 {
                break;
            }
            let estimate = !config.fixed_thickness && pairs.iter().filter(|p| p.3).count() >= 30;
            let system = ShellSystem::build(&pairs, t, huber, estimate);
            let c = system.centre;
            let Some(x) = solve(system.h, system.g, 7) else { break };
            let omega = DVec3::new(x[0], x[1], x[2]);
            let dt = DVec3::new(x[3], x[4], x[5]);
            let d_rot = if omega.length() > 1e-12 { DQuat::from_scaled_axis(omega) } else { DQuat::IDENTITY };
            // The step rotates about the pairs' centroid: p' = dR (p - c) + c + dt.
            rot = (d_rot * rot).normalize();
            trans = d_rot * (trans - c) + c + dt;
            t = (t + x[6]).clamp(0.0, range as f64);
            if omega.length() < 1e-6 && dt.length() < 1e-4 && x[6].abs() < 1e-4 {
                break;
            }
        }
    }
    // Statistics at the finest gate.
    let pairs = shell_pairs(src, tgt, index, rot, trans, gates.last().copied().unwrap_or(1.0), range);
    let (mut same, mut wall, mut same_sq, mut wall_sq) = (0usize, 0usize, 0.0f64, 0.0f64);
    for &(pw, q, n, is_wall) in &pairs {
        let r = n.dot(pw - q);
        if is_wall {
            wall += 1;
            wall_sq += (r + t).powi(2);
        } else {
            same += 1;
            same_sq += r * r;
        }
    }
    let rms = |sq: f64, n: usize| if n > 0 { (sq / n as f64).sqrt() as f32 } else { f32::INFINITY };
    ShellIcp {
        pose: crate::rigid(rot.as_quat(), trans.as_vec3()),
        thickness: t as f32,
        same,
        wall,
        same_rmse: rms(same_sq, same),
        wall_rmse: rms(wall_sq, wall),
    }
}

/// The damped Gauss-Newton system of one [`shell_icp`] step over (rotation, translation, wall
/// thickness).
struct ShellSystem {
    /// 7 x 7, row major.
    h: Vec<f64>,
    g: Vec<f64>,
    /// The rotation is linearised about this point (the centroid of the moved source points), so
    /// the step does not depend on where the frame's origin is.
    centre: DVec3,
}

impl ShellSystem {
    /// Point-to-plane rows for `pairs` (Huber weights at `huber`); wall pairs are offset by the
    /// thickness `t`, which is a free unknown only with `estimate`.
    fn build(pairs: &[ShellPair], t: f64, huber: f64, estimate: bool) -> Self {
        let centre = pairs.iter().map(|p| p.0).sum::<DVec3>() / pairs.len().max(1) as f64;
        let mut h = vec![0.0f64; 49];
        let mut g = vec![0.0f64; 7];
        for &(pw, q, n, wall) in pairs {
            let r = n.dot(pw - q) + if wall { t } else { 0.0 };
            let w = if r.abs() <= huber { 1.0 } else { huber / r.abs() };
            let c = (pw - centre).cross(n);
            let j = [c.x, c.y, c.z, n.x, n.y, n.z, if wall && estimate { 1.0 } else { 0.0 }];
            for a in 0..7 {
                g[a] -= w * j[a] * r;
                for b in 0..7 {
                    h[a * 7 + b] += w * j[a] * j[b];
                }
            }
        }
        // Light damping, per block so that the rotation terms (which grow with the size of the
        // overlap) do not hold back the translation; an unused thickness stays put.
        let block = |range: std::ops::Range<usize>, h: &[f64]| range.map(|a| h[a * 7 + a]).sum::<f64>() / 3.0;
        let (rot_damp, trans_damp) = (1e-6 * block(0..3, &h), 1e-6 * block(3..6, &h));
        for a in 0..6 {
            h[a * 7 + a] += (if a < 3 { rot_damp } else { trans_damp }) + 1e-9;
        }
        h[48] += 1e-6 * h[48] + 1e-9 + if estimate { 0.0 } else { 1.0 };
        ShellSystem { h, g, centre }
    }
}

/// Gaussian elimination with partial pivoting on a dense `dim` x `dim` system.
pub(crate) fn solve(mut a: Vec<f64>, mut b: Vec<f64>, dim: usize) -> Option<Vec<f64>> {
    for col in 0..dim {
        let pivot = (col..dim).max_by(|&i, &j| a[i * dim + col].abs().total_cmp(&a[j * dim + col].abs()))?;
        if a[pivot * dim + col].abs() < 1e-14 {
            return None;
        }
        if pivot != col {
            for k in 0..dim {
                a.swap(col * dim + k, pivot * dim + k);
            }
            b.swap(col, pivot);
        }
        for row in col + 1..dim {
            let f = a[row * dim + col] / a[col * dim + col];
            if f == 0.0 {
                continue;
            }
            for k in col..dim {
                a[row * dim + k] -= f * a[col * dim + k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = vec![0.0; dim];
    for row in (0..dim).rev() {
        let s: f64 = (row + 1..dim).map(|k| a[row * dim + k] * x[k]).sum();
        x[row] = (b[row] - s) / a[row * dim + row];
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cloud::Rng;
    use crate::compose;
    use crate::synthetic;
    use glam::Quat;

    #[test]
    fn spreads_errors_over_a_ring_of_passes() {
        let obj = synthetic::object(1.0);
        // Four passes, each a quarter-plus of the way round, overlapping their neighbours.
        let mut clouds = Vec::new();
        let mut truths = Vec::new();
        for k in 0..4 {
            let pose = crate::rigid(Quat::from_rotation_z(0.9 * k as f32) * Quat::from_rotation_x(0.2 * k as f32), Vec3::new(30.0 * k as f32, -20.0 * k as f32, 5.0 * k as f32));
            let centre = pose.transform_point3(Vec3::ZERO);
            let a0 = 1.6 * k as f32;
            clouds.push(synthetic::pass(&obj, &pose, &synthetic::ring(centre, 0.55, a0, a0 + 2.4, 6, 260.0), 0.1, 0.8, 20 + k as u64));
            truths.push(pose.inverse()); // project (= object) <- pass
        }
        // Start from the truth disturbed by ~1 degree and ~2 mm, as chained pairwise
        // alignments would leave it.
        let mut rng = Rng::new(42);
        let start: Vec<Transform> = truths
            .iter()
            .enumerate()
            .map(|(k, t)| {
                if k == 0 {
                    return *t;
                }
                let w = Vec3::new(rng.normal(), rng.normal(), rng.normal()).normalize() * 0.018;
                let d = crate::rigid(Quat::from_scaled_axis(w), Vec3::new(rng.normal(), rng.normal(), rng.normal()) * 1.2);
                compose(&d, t)
            })
            .collect();
        let probe: Vec<Vec3> = obj.iter().step_by(40).map(|p| p.0).collect();
        let err = |poses: &[Transform]| -> f32 {
            (1..4).map(|k| crate::displacement_on(&compose(&poses[k], &truths[k].inverse()), &Transform::default(), &probe)).fold(0.0, f32::max)
        };
        let before = err(&start);
        let inputs: Vec<RefineInput> = clouds.iter().zip(&start).enumerate().map(|(k, (c, p))| RefineInput { cloud: c, pose: *p, fixed: k == 0 }).collect();
        for (name, config) in [("plain", RefineConfig::default()), ("huber", RefineConfig { huber_mm: Some(1.0), ..Default::default() })] {
            let t0 = std::time::Instant::now();
            let result = refine_global(&inputs, &config);
            let after = err(&result.poses);
            eprintln!("refine {name}: {} edges, max object displacement {before:.2} -> {after:.3} mm, edge rms {:.2} -> {:.3} mm, {:?}", result.edges.len(), result.rms_before(), result.rms_after(), t0.elapsed());
            assert!(result.edges.len() >= 4, "{name}: neighbours are linked: {:?}", result.edges);
            assert!(after < 0.5, "{name}: after refinement {after:.3} mm (before {before:.2})");
            assert_eq!(result.poses[0], start[0], "the reference stays");
        }
    }

    /// The truth for the cover's first inside pass (outside <- inside) tilted by `degrees` about
    /// an axis through the middle of the part.
    fn tilted(truth: &Transform, degrees: f32) -> Transform {
        let centre = Vec3::new(0.0, 0.0, 30.0);
        let r = Quat::from_axis_angle(Vec3::new(1.0, 0.6, 0.0).normalize(), degrees.to_radians());
        compose(&crate::rigid(r, centre - r * centre), truth)
    }

    #[test]
    fn a_pass_on_a_rim_only_overlap_is_moved_back_by_its_own_refit() {
        // The cover's outside scan touches the others only along the rim band; a 2 mm shift along
        // it fits as well as the right pose (the rim slides), and no pair can tell.
        const WALL: f32 = 3.0;
        let (passes, poses) = synthetic::cover_passes(WALL);
        let truth: Vec<Transform> = poses.iter().map(|p| p.inverse()).collect();
        let drifted = compose(&crate::rigid(Quat::IDENTITY, Vec3::new(2.0, 0.0, 0.0)), &truth[0]);
        let inputs = [
            RefineInput { cloud: &passes[0], pose: drifted, fixed: false },
            RefineInput { cloud: &passes[1], pose: truth[1], fixed: true },
            RefineInput { cloud: &passes[2], pose: truth[2], fixed: true },
        ];
        let config = RefineConfig { sample_mm: 1.0, shell: true, ..RefineConfig::default() };
        let refits = refit_free_passes(&inputs, &config);
        assert_eq!(refits.len(), 1);
        let r = &refits[0];
        let probe: Vec<Vec3> = passes[0].points.iter().step_by(20).map(|p| p.0).collect();
        let before = crate::displacement_on(&drifted, &truth[0], &probe);
        let after = crate::displacement_on(&r.pose, &truth[0], &probe);
        eprintln!(
            "rim re-fit: slid {:.2} mm, displacement from the truth {before:.2} -> {after:.2} mm, fits as well {} (before {:?}, after {:?})",
            r.slid_mm,
            r.fits_at_least_as_well(),
            r.before.map(|q| q.verdict()),
            r.after.map(|q| q.verdict())
        );
        assert!(r.slid(), "the re-fit moved the pass (slid {:.2} mm)", r.slid_mm);
        assert!(r.fits_at_least_as_well(), "the re-fit's pose fits the union as well: {:?} / {:?}", r.before, r.after);
        assert!(after < before - 1.0, "the re-fit takes the pass back towards the truth: {before:.2} -> {after:.2} mm");
    }

    #[test]
    fn a_badly_placed_member_does_not_mask_a_slid_pass() {
        // A pass placed 2 mm from the truth is a plausible wrong neighbour: its surface lies
        // exactly where the slid outside pass sits, so a union that includes it says the slide is
        // right. Left out (the app excludes a Poor or ambiguous placement), the re-fit finds the
        // truth again. Review finding 3 of docs/reports/2026-12-03-align-rim-slide.md.
        const WALL: f32 = 3.0;
        let (passes, poses) = synthetic::cover_passes(WALL);
        let truth: Vec<Transform> = poses.iter().map(|p| p.inverse()).collect();
        let drifted = compose(&crate::rigid(Quat::IDENTITY, Vec3::new(2.0, 0.0, 0.0)), &truth[0]);
        let wrong = compose(&crate::rigid(Quat::IDENTITY, Vec3::new(2.0, 0.0, 0.0)), &truth[1]);
        let inputs = [
            RefineInput { cloud: &passes[0], pose: drifted, fixed: false },
            RefineInput { cloud: &passes[1], pose: truth[1], fixed: true },
            // The same inside surface again, shifted 2 mm: a placement the caller judges Poor.
            RefineInput { cloud: &passes[1], pose: wrong, fixed: true },
        ];
        let config = RefineConfig { sample_mm: 1.0, shell: true, ..RefineConfig::default() };
        let probe: Vec<Vec3> = passes[0].points.iter().step_by(20).map(|p| p.0).collect();
        let error = |t: &Transform| crate::displacement_on(t, &truth[0], &probe);
        let masked = &refit_free_passes(&inputs, &config)[0];
        let guarded = &refit_free_passes_excluding(&inputs, &[false, false, true], &config)[0];
        eprintln!(
            "bad member: masked slid {:.2} mm (error {:.2} mm), guarded slid {:.2} mm (error {:.2} -> {:.2} mm, fits as well {})",
            masked.slid_mm,
            error(&masked.pose),
            guarded.slid_mm,
            error(&drifted),
            error(&guarded.pose),
            guarded.fits_at_least_as_well()
        );
        assert!(guarded.slid(), "the good neighbour says the pass slid ({:.2} mm)", guarded.slid_mm);
        assert!(error(&guarded.pose) < error(&drifted) - 1.0, "the guarded re-fit returns to the truth: {:.2} -> {:.2} mm", error(&drifted), error(&guarded.pose));
        assert!(masked.slid_mm < guarded.slid_mm, "the wrong member hid the slide (masked {:.2} mm, guarded {:.2} mm)", masked.slid_mm, guarded.slid_mm);
    }

    /// The shared Align All rule on a slid outside pass with a wrong placement among the inside
    /// scans (the second inside scan 8 mm off its place, which scores Poor): the wrong member is
    /// left out of the unions because the caller marks it a guess, or because it scores Poor on
    /// its own (`refit_weak_placements` decides that itself), and the slid pass finds the truth
    /// again. A member that is wrong by 2-4 mm scores Fair or Good and stays in (see the doc of
    /// `refit_weak_placements`); that is a stated limit, not tested here.
    #[test]
    fn the_weak_refit_leaves_a_wrong_member_out_of_the_unions() {
        let (passes, poses) = synthetic::cover_passes(3.0);
        let truth: Vec<Transform> = poses.iter().map(|p| p.inverse()).collect();
        let drifted = compose(&crate::rigid(Quat::IDENTITY, Vec3::new(2.0, 0.0, 0.0)), &truth[0]);
        let wrong = compose(&crate::rigid(Quat::IDENTITY, Vec3::new(8.0, 0.0, 0.0)), &truth[2]);
        let probe: Vec<Vec3> = passes[0].points.iter().step_by(20).map(|p| p.0).collect();
        let error = |t: &Transform| crate::displacement_on(t, &truth[0], &probe);
        let config = RefineConfig { sample_mm: 1.0, shell: true, ..RefineConfig::default() };
        let cases: [(&str, bool); 2] = [("marked a guess", true), ("scored Poor", false)];
        let mut errors = Vec::new();
        for (what, ambiguous) in cases {
            let clouds = [&passes[0], &passes[1], &passes[2]];
            let inputs: Vec<WeakInput> = clouds.iter().enumerate().map(|(k, c)| WeakInput { cloud: c, reference: k == 1, ambiguous: ambiguous && k == 2 }).collect();
            let mut poses_in = vec![Some(drifted), Some(truth[1]), Some(wrong)];
            let weak = refit_weak_placements(&inputs, &mut poses_in, 1.5, &config);
            let e = error(&poses_in[0].unwrap());
            eprintln!("wrong member {what}: weak {weak:?}, pass 0 error {:.2} -> {e:.2} mm", error(&drifted));
            // Left in, the wrong member leaves 0.41 mm; left out, the pass is at the truth.
            assert!(weak[0].is_some(), "{what}: the slid pass is flagged ({weak:?})");
            assert!(e < 0.2, "{what}: the pass is back at the truth, not dragged by the wrong member: {e:.2} mm");
            assert!(weak[1].is_none(), "{what}: the reference is not flagged ({weak:?})");
            assert_eq!(poses_in[1], Some(truth[1]), "{what}: the reference never moves");
            errors.push(e);
        }
        assert!((errors[0] - errors[1]).abs() < 0.1, "the same result either way: {errors:?}");
    }

    #[test]
    fn many_free_passes_are_re_fitted_serially_with_the_same_answer() {
        let (passes, poses) = synthetic::cover_passes(3.0);
        let truth: Vec<Transform> = poses.iter().map(|p| p.inverse()).collect();
        let order = [0usize, 1, 2, 0, 2, 1];
        let inputs: Vec<RefineInput> = order.iter().enumerate().map(|(k, &o)| RefineInput { cloud: &passes[o], pose: truth[o], fixed: k == 1 }).collect();
        let free = inputs.iter().filter(|i| !i.fixed).count();
        assert!(free > MAX_PARALLEL_REFITS);
        let config = RefineConfig { sample_mm: 1.0, shell: true, ..RefineConfig::default() };
        let refits = refit_free_passes(&inputs, &config);
        assert_eq!(refits.len(), free);
        let indexes: Vec<usize> = refits.iter().map(|r| r.index).collect();
        assert_eq!(indexes, vec![0, 2, 3, 4, 5], "results in input order");
        assert!(refits.iter().all(|r| !r.slid()), "{:?}", refits.iter().map(|r| r.slid_mm).collect::<Vec<_>>());
    }

    #[test]
    fn a_held_pass_is_not_moved_by_its_refit() {
        let (passes, poses) = synthetic::cover_passes(3.0);
        let truth: Vec<Transform> = poses.iter().map(|p| p.inverse()).collect();
        let inputs = [
            RefineInput { cloud: &passes[0], pose: truth[0], fixed: false },
            RefineInput { cloud: &passes[1], pose: truth[1], fixed: true },
            RefineInput { cloud: &passes[2], pose: truth[2], fixed: true },
        ];
        let config = RefineConfig { sample_mm: 1.0, shell: true, ..RefineConfig::default() };
        let refits = refit_free_passes(&inputs, &config);
        let r = &refits[0];
        eprintln!("held pass: slid {:.3} mm", r.slid_mm);
        assert!(!r.slid(), "a pass already at the truth is not slid ({:.3} mm)", r.slid_mm);
    }

    #[test]
    fn shell_refinement_finds_the_wall_and_removes_a_tilt() {
        const WALL: f32 = 3.0;
        let (passes, poses) = synthetic::cover_passes(WALL);
        let truth = poses[1].inverse();
        let points: Vec<Vec3> = passes[1].points.iter().map(|p| p.0).collect();
        let error = |t: &Transform| (crate::rotation_angle(t.rotation, truth.rotation).to_degrees(), crate::displacement_on(t, &truth, &points));
        let guess = tilted(&truth, 1.0);
        let t0 = std::time::Instant::now();
        let fit = refine_shell(&passes[1], &passes[0], guess, &ShellConfig::default());
        let (rot, disp) = error(&fit.alignment.transform);
        eprintln!(
            "shell refine: start {:?}, end {rot:.3} deg / {disp:.3} mm, wall {:.3} mm, {} same / {} wall pairs, rms {:.3} / {:.3} mm, {:?}, {:?}",
            error(&guess),
            fit.thickness_mm,
            fit.same_pairs,
            fit.wall_pairs,
            fit.same_rmse_mm,
            fit.wall_rmse_mm,
            t0.elapsed(),
            fit.alignment.quality
        );
        // Plain point-to-plane ICP has only the rim to hold on to.
        let plain = crate::global::refine_fine(&passes[1], &passes[0], guess, 1.0);
        eprintln!("plain refine: {:?}", error(&plain.transform));
        assert!((fit.thickness_mm - WALL).abs() < 0.2, "wall {:.3} mm", fit.thickness_mm);
        assert!(rot < 0.15 && disp < 0.5, "{rot:.3} deg, {disp:.3} mm");
        assert!(fit.wall_pairs > 1000 && fit.wall_rmse_mm < 0.3, "{fit:?}");
        assert_eq!(fit.alignment.quality.verdict(), crate::Verdict::Good, "{:?}", fit.alignment.quality);
        // A known wall can be held fixed: a wrong one leaves a visible offset in the residuals.
        let held = refine_shell(&passes[1], &passes[0], guess, &ShellConfig { thickness_mm: Some(4.0), fixed_thickness: true, ..Default::default() });
        assert_eq!(held.thickness_mm, 4.0);
        assert!(held.wall_rmse_mm > fit.wall_rmse_mm, "{held:?}");
    }

    /// Real scans sit far from their frame's origin (the scanner's): the fit must not depend on
    /// where the origin is.
    #[test]
    fn shell_refinement_does_not_depend_on_the_frame_origin() {
        const WALL: f32 = 3.0;
        let (passes, poses) = synthetic::cover_passes(WALL);
        let truth = poses[1].inverse();
        let guess = tilted(&truth, 1.0);
        let points: Vec<Vec3> = passes[1].points.iter().map(|p| p.0).collect();
        let near = refine_shell(&passes[1], &passes[0], guess, &ShellConfig::default());
        // The same scene 900 mm away from the origin.
        let shift = crate::rigid(Quat::IDENTITY, Vec3::new(250.0, -400.0, 900.0));
        let far_passes = [crate::quality::moved(&passes[0], &shift), crate::quality::moved(&passes[1], &shift)];
        let conj = |t: &Transform| compose(&compose(&shift, t), &shift.inverse());
        let far = refine_shell(&far_passes[1], &far_passes[0], conj(&guess), &ShellConfig::default());
        let far_back = compose(&compose(&shift.inverse(), &far.alignment.transform), &shift);
        let error = |t: &Transform| crate::displacement_on(t, &truth, &points);
        eprintln!("origin: near {:.3} mm, far {:.3} mm, wall {:.3} / {:.3} mm", error(&near.alignment.transform), error(&far_back), near.thickness_mm, far.thickness_mm);
        assert!(error(&far_back) < 0.5, "far from the origin: {:.3} mm", error(&far_back));
        assert!(crate::displacement_on(&far_back, &near.alignment.transform, &points) < 0.05, "the fit moved with the origin");
        assert!((far.thickness_mm - near.thickness_mm).abs() < 0.02);
    }

    #[test]
    fn global_refinement_links_inside_and_outside_with_shell_pairs() {
        const WALL: f32 = 3.0;
        let (passes, poses) = synthetic::cover_passes(WALL);
        let truth = poses[1].inverse();
        let inputs = [RefineInput { cloud: &passes[0], pose: Transform::default(), fixed: true }, RefineInput { cloud: &passes[1], pose: tilted(&truth, 0.7), fixed: false }];
        let points: Vec<Vec3> = passes[1].points.iter().map(|p| p.0).collect();
        let result = refine_global(&inputs, &RefineConfig { sample_mm: 1.0, shell: true, ..Default::default() });
        eprintln!("shell edges {:?}", result.edges);
        let disp = crate::displacement_on(&result.poses[1], &truth, &points);
        assert_eq!(result.edges.len(), 1);
        assert!(result.edges[0].thickness_mm.is_some_and(|t| (t - WALL).abs() < 0.3), "{:?}", result.edges);
        assert!(disp < 0.6, "{disp:.3} mm");
    }
}
