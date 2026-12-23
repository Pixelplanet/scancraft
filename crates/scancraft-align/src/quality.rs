//! How plausible an alignment between two passes is:
//!
//! - overlap: how much of the moving pass lands on the other one facing the same way, and how
//!   closely (RMS point-to-plane);
//! - shell: where one pass shows the other face of a wall (an inside and an outside scan of a
//!   shell part), the offset between the faces (the wall thickness), how even it is, and how much
//!   of the moving pass pokes through the other surface;
//! - visibility: whether it contradicts what either pass's scanner actually saw (surface placed
//!   in front of a measured surface, where the scanner would have seen it); for passes without
//!   views (imported scans) [`crate::align_robust`] estimates it from what either pass shows of the
//!   side its scanner worked from ([`estimated_conflict`]);
//! - support: whether it puts one pass below the table the other one stood on;
//! - slide: whether the matched surfaces pin the pose down in every direction or let it slide
//!   (a plane, a sphere, a smooth shell).

use glam::{Mat4, Vec3};
use rayon::prelude::*;
use scancraft_core::Transform;

use crate::cloud::{downsample, Index};
use crate::{compose, Oriented, PassCloud, Plane, View};

/// [`Quality::slide_mm`] above this counts as sliding.
pub const SLIDE_LIMIT_MM: f32 = 10.0;

/// Thinnest and thickest wall [`Shell::is_wall`] accepts, mm.
pub const WALL_MIN_MM: f32 = 0.8;
pub const WALL_MAX_MM: f32 = 8.0;

/// The residual rise that defines [`Quality::slide_mm`], mm RMS.
const SLIDE_RISE_MM: f64 = 0.5;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quality {
    /// Fraction of the moving pass's surface within `gate` of the other pass, facing the same way.
    pub overlap: f32,
    /// RMS point-to-plane distance over the overlapping part, mm.
    pub rmse_mm: f32,
    /// Of the moved surface points that the other pass's views (and vice versa) can judge, the
    /// fraction lying clearly in front of what was measured. A right alignment has only a few
    /// percent (silhouettes); a wrong one hides measured surface behind invented surface. 0 without
    /// views, except in the results of [`crate::align_robust`], which estimates it then
    /// ([`estimated_conflict`]).
    pub visibility_conflict: f32,
    /// Overlapping sample points.
    pub inliers: usize,
    /// Pairs of facing-apart surfaces (the two faces of a wall); `None` when too few were found.
    pub shell: Option<Shell>,
    /// Fraction of either pass's object points (those above its own support plane) that the
    /// transform puts below the other pass's support plane. 0 when neither pass has one.
    pub below_support: f32,
    /// How far the pose can move in its least constrained direction (RMS displacement of the
    /// matched points, mm) before the RMS point-to-plane residual of all matched pairs rises by
    /// 0.5 mm. From the smallest eigenvalue of the 6x6 point-to-plane normal matrix. Large when
    /// the surfaces let the fit slide (a plane, a sphere); infinite with too few pairs; 0 when not
    /// measured ([`Quality::NONE`], stored results).
    pub slide_mm: f32,
    /// Set by the aligner (never by [`evaluate`]): the placement is weakly held. A re-fit of the
    /// pass alone against the union of the other placed passes, with those held, moved it further
    /// than `crate::refine::SLID_LIMIT_MM` while fitting at least as well: the surfaces do not say
    /// where the pass belongs, so the placement is a point in a flat valley, not a measured one
    /// (`docs/reports/2026-12-03-align-rim-slide.md`). Such a fit is never Good.
    pub weak: bool,
    /// Set by the hand fits (never by [`evaluate`]): where the two scans overlap they do not show that
    /// they measured the same surface. Such a fit is never Good.
    pub faces: Option<FaceDoubt>,
}

/// Why the overlap of two scans does not show that they measured the same surface
/// ([`Quality::faces`]). Unlike [`Quality::weak`] it is measured at one pose, and can be measured again
/// at another ([`crate::manual::faces_at`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FaceDoubt {
    /// They scatter by this much about each other, mm: more than one surface scanned twice does. That
    /// is how it looks when the front of a flat part is laid on its back: the outlines meet and nearly
    /// everything is within the gate.
    Differ(f32),
    /// The pass was turned over and hardly any of it faces the same way as the other scan, or most of what
    /// holds it is the other side of a wall: nothing tells one face from the other.
    TooLittle,
}

/// Opposite-facing pairs: moved source points with a target surface facing the other way within
/// [`QualityConfig::shell_range_mm`] along its normal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shell {
    pub pairs: usize,
    /// `pairs` over the moving pass's sample points.
    pub fraction: f32,
    /// Median signed offset along the target normal, mm. Negative: the moving surface lies behind
    /// the target surface, as the other face of a wall does (-3 = a 3 mm wall).
    pub offset_mm: f32,
    /// Interquartile range of the offsets, mm.
    pub iqr_mm: f32,
    /// Fraction of the moving pass's sample points (not of the pairs) in a pair lying more than
    /// [`QualityConfig::pierce_mm`] in front of the target surface: one face poking through the
    /// other.
    pub piercing: f32,
}

impl Shell {
    /// Enough pairs to judge the fit by.
    pub fn significant(&self) -> bool {
        self.pairs >= 100 && self.fraction >= 0.05
    }

    /// Wall thickness implied by the offset, mm.
    pub fn thickness_mm(&self) -> f32 {
        -self.offset_mm
    }

    /// The pairs describe one wall: a narrow peak of [`WALL_MIN_MM`]..[`WALL_MAX_MM`] behind the target, with (almost)
    /// nothing poking through.
    pub fn is_wall(&self) -> bool {
        let t = self.thickness_mm();
        self.significant() && (WALL_MIN_MM..=WALL_MAX_MM).contains(&t) && self.iqr_mm <= (0.3 * t).max(0.6) && self.piercing < 0.01
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    Good,
    Fair,
    Poor,
}

impl Verdict {
    pub fn label(self) -> &'static str {
        match self {
            Verdict::Good => "Good",
            Verdict::Fair => "Uncertain",
            Verdict::Poor => "Poor",
        }
    }
}

/// Highest [`Quality::visibility_conflict`] of a [`Verdict::Good`] placement.
const CLEAN_CONFLICT: f32 = 0.06;

impl Quality {
    pub const NONE: Quality = Quality { overlap: 0.0, rmse_mm: f32::INFINITY, visibility_conflict: 1.0, inliers: 0, shell: None, below_support: 0.0, slide_mm: 0.0, weak: false, faces: None };

    /// The shell pairs, when they describe a wall (see [`Shell::is_wall`]).
    pub fn wall(&self) -> Option<Shell> {
        self.shell.filter(Shell::is_wall)
    }

    /// More than 3 % of the moving pass pokes through the other surface.
    pub fn pierces(&self) -> bool {
        self.shell.is_some_and(|s| s.piercing > 0.03)
    }

    /// The fit is weakly constrained in some direction ([`Quality::slide_mm`] above
    /// [`SLIDE_LIMIT_MM`]).
    pub fn sliding(&self) -> bool {
        self.slide_mm > SLIDE_LIMIT_MM
    }

    /// The aligner found the placement weakly held (see [`Quality::weak`]): a re-fit against the
    /// union of the other placed passes moves it while fitting at least as well. Never Good,
    /// whatever the fit itself looks like.
    pub fn weakly_held(&self) -> bool {
        self.weak
    }

    /// Fraction of the moving pass that supports the fit: same-side overlap plus the other face
    /// of a wall.
    pub fn contact(&self) -> f32 {
        self.overlap + self.wall().map_or(0.0, |s| s.fraction)
    }

    /// One number to rank candidates: contact, penalised by conflict, piercing, support
    /// violations and residual.
    pub fn score(&self) -> f32 {
        let wall = self.wall();
        let residual = if self.inliers >= 100 && self.rmse_mm.is_finite() {
            self.rmse_mm
        } else if let Some(w) = wall {
            w.iqr_mm / 1.349
        } else if self.rmse_mm.is_finite() {
            self.rmse_mm
        } else {
            return 0.0;
        };
        let conflict = (1.0 - self.visibility_conflict / 0.2).clamp(0.0, 1.0);
        let pierce = self.shell.map_or(1.0, |s| (1.0 - s.piercing / 0.05).clamp(0.0, 1.0));
        let support = (1.0 - self.below_support / 0.05).clamp(0.0, 1.0);
        self.contact() * conflict * conflict * pierce * pierce * support / (1.0 + residual)
    }

    /// The fit contradicts the data: it puts surface below the other pass's table, through the
    /// other surface, or in front of what the other scanner measured. Any of these makes it Poor,
    /// however much it overlaps.
    pub fn contradicted(&self) -> bool {
        self.below_support > 0.02 || self.pierces() || self.visibility_conflict > 0.15
    }

    pub fn verdict(&self) -> Verdict {
        let contact = self.contact();
        let pairs = self.inliers + self.wall().map_or(0, |s| s.pairs);
        let loose = self.inliers >= 100 && self.rmse_mm > 1.5;
        if self.contradicted() || contact < 0.05 || loose || pairs < 100 {
            return Verdict::Poor;
        }
        let tight = self.rmse_mm <= 0.8 || self.inliers < 100;
        let clean = self.shell.is_none_or(|s| s.piercing <= 0.01);
        if contact >= 0.12 && self.visibility_conflict <= CLEAN_CONFLICT && tight && clean && !self.sliding() && !self.weak && self.faces.is_none() {
            Verdict::Good
        } else {
            Verdict::Fair
        }
    }
}

/// Settings for [`evaluate`].
#[derive(Debug, Clone, Copy)]
pub struct QualityConfig {
    /// Grid the surfaces are sampled on.
    pub sample_mm: f32,
    /// Distance within which a point counts as overlapping; also the largest sideways distance
    /// of a shell pair.
    pub gate_mm: f32,
    /// Depth agreement tolerance for the visibility check.
    pub depth_tolerance_mm: f32,
    /// How far behind or in front of the target surface an opposite-facing surface still counts
    /// as a shell pair.
    pub shell_range_mm: f32,
    /// A shell pair further than this in front of the target surface pierces it.
    pub pierce_mm: f32,
    /// How far below a support plane a point may lie (noise, alignment error) before it counts.
    pub support_tolerance_mm: f32,
}

impl QualityConfig {
    pub fn for_sample(sample_mm: f32) -> Self {
        QualityConfig {
            sample_mm,
            gate_mm: (1.5 * sample_mm).max(1.5),
            depth_tolerance_mm: (1.5 * sample_mm).max(3.0),
            shell_range_mm: 10.0,
            pierce_mm: (0.15 * sample_mm).max(0.7),
            support_tolerance_mm: (2.0 * sample_mm).max(4.0),
        }
    }
}

/// Scores `transform` (target <- source).
pub fn evaluate(source: &PassCloud, target: &PassCloud, transform: &Transform, config: QualityConfig) -> Quality {
    let src = downsample(&source.points, config.sample_mm);
    let tgt = downsample(&target.points, config.sample_mm);
    if src.is_empty() || tgt.is_empty() {
        return Quality::NONE;
    }
    let index = Index::new(tgt.iter().map(|p| p.0).collect());
    evaluate_sampled(&src, &tgt, &index, source, target, transform, config)
}

/// How one moved source sample relates to the target.
enum Match {
    /// Same-facing surface within the gate; point-to-plane residual.
    Same(f32),
    /// Opposite-facing surface; signed offset along the target normal.
    Opposite(f32),
}

/// The moved source samples that meet the target: (moved point, target normal, match).
fn match_surfaces(src: &[Oriented], tgt: &[Oriented], index: &Index, transform: &Transform, config: &QualityConfig) -> Vec<(Vec3, Vec3, Match)> {
    let m = transform.to_mat4();
    let gate_sq = config.gate_mm * config.gate_mm;
    let reach_sq = gate_sq + config.shell_range_mm * config.shell_range_mm;
    src
        .par_iter()
        .filter_map(|&(p, n)| {
            let pw = m.transform_point3(p);
            let nw = transform.rotation * n;
            let (d, i) = index.nearest_within(pw, reach_sq)?;
            let (q, nt) = tgt[i];
            if d <= gate_sq && nw.dot(nt) > 0.5 {
                return Some((pw, nt, Match::Same(nt.dot(pw - q))));
            }
            // The other face of a wall: the opposite-facing target point most nearly along the
            // target normal.
            index
                .nearest_n(pw, 8)
                .into_iter()
                .filter_map(|(_, j)| {
                    let (q, nt) = tgt[j];
                    if nw.dot(nt) >= -0.5 {
                        return None;
                    }
                    let v = pw - q;
                    let offset = nt.dot(v);
                    let side = (v - nt * offset).length();
                    (offset.abs() <= config.shell_range_mm && side <= config.gate_mm).then_some((side, nt, offset))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, nt, offset)| (pw, nt, Match::Opposite(offset)))
        })
        .collect()
}

/// [`evaluate`] on already subsampled surfaces (`index` over `tgt`); `source` and `target` give
/// the views and support planes.
pub fn evaluate_sampled(src: &[Oriented], tgt: &[Oriented], index: &Index, source: &PassCloud, target: &PassCloud, transform: &Transform, config: QualityConfig) -> Quality {
    let m = transform.to_mat4();
    let matches = match_surfaces(src, tgt, index, transform, &config);
    let (mut inliers, mut sq) = (0usize, 0.0f64);
    let mut offsets = Vec::new();
    for (_, _, k) in &matches {
        match *k {
            Match::Same(r) => {
                inliers += 1;
                sq += (r * r) as f64;
            }
            Match::Opposite(o) => offsets.push(o),
        }
    }
    let shell = shell_stats(&mut offsets, src.len(), config.pierce_mm);
    let slide_mm = slide(&matches);
    // Visibility both ways: the moved source against the target's views, and the target against
    // the source's views (in the source frame).
    let moved: Vec<Vec3> = src.iter().map(|(p, _)| m.transform_point3(*p)).collect();
    let (a1, c1) = visibility(&moved, &target.views, config.depth_tolerance_mm);
    let inv = transform.inverse().to_mat4();
    let back: Vec<Vec3> = tgt.iter().map(|(p, _)| inv.transform_point3(*p)).collect();
    let (a2, c2) = visibility(&back, &source.views, config.depth_tolerance_mm);
    let judged = a1 + c1 + a2 + c2;
    let below_support = below_support(src, source.support, target.support, m, config.support_tolerance_mm).max(below_support(tgt, target.support, source.support, inv, config.support_tolerance_mm));
    Quality {
        overlap: inliers as f32 / src.len() as f32,
        rmse_mm: if inliers > 0 { (sq / inliers as f64).sqrt() as f32 } else { f32::INFINITY },
        visibility_conflict: if judged >= 100 { (c1 + c2) as f32 / judged as f32 } else { 0.0 },
        inliers,
        shell,
        below_support,
        slide_mm,
        weak: false,
        faces: None,
    }
}

/// The motion that changes the fit least ([`Quality::slide_mm`]), and the share of the moved
/// source that has a partner across the wall.
pub(crate) struct WeakMotion {
    /// Centre the rotations turn about, and the RMS radius that turns a rotation into millimetres.
    pub centre: glam::DVec3,
    pub radius: f64,
    /// Unit vector (rotation x radius, translation), mm.
    pub twist: [f64; 6],
}

/// The weakest motion of the fit of `transform`, `None` with too few matched pairs.
pub(crate) fn weakest_motion(src: &[Oriented], tgt: &[Oriented], index: &Index, transform: &Transform, config: &QualityConfig) -> Option<WeakMotion> {
    let matches = match_surfaces(src, tgt, index, transform, config);
    if matches.len() < 12 {
        return None;
    }
    let n = matches.len() as f64;
    let c = matches.iter().map(|m| m.0.as_dvec3()).sum::<glam::DVec3>() / n;
    let radius = (matches.iter().map(|m| (m.0.as_dvec3() - c).length_squared()).sum::<f64>() / n).sqrt().max(1e-6);
    let mut h = [[0.0f64; 6]; 6];
    for (p, nt, _) in &matches {
        let nt = nt.as_dvec3();
        let r = (p.as_dvec3() - c).cross(nt) / radius;
        let j = [r.x, r.y, r.z, nt.x, nt.y, nt.z];
        for a in 0..6 {
            for b in 0..6 {
                h[a][b] += j[a] * j[b] / n;
            }
        }
    }
    let (_, vectors) = crate::eigen::jacobi(h);
    Some(WeakMotion { centre: c, radius, twist: std::array::from_fn(|k| vectors[k][0]) })
}

/// Share of the moved source samples that have a partner (same side or across the wall).
pub(crate) fn contact_fraction(src: &[Oriented], tgt: &[Oriented], index: &Index, transform: &Transform, config: &QualityConfig) -> f32 {
    match_surfaces(src, tgt, index, transform, config).len() as f32 / src.len().max(1) as f32
}

/// How finely the moved source agrees with the target where both are measured.
///
/// [`Quality::rmse_mm`] and the overlap hide the difference between two placements that overlap
/// equally (a flat part turned half way round, a part turned over onto itself): the 0.4 mm
/// stickers, ribs or slots of one pass land on bare surface of the other and are inliers of a
/// 1.5 mm gate all the same. Here every overlapping pair whose point-to-plane residual exceeds a
/// tolerance of a few noise levels is a *conflict*: both passes measured the surface at the same
/// place, facing the same way, and disagree.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FineMatch {
    /// Overlapping sample pairs (same-facing neighbour within the gate).
    pub pairs: usize,
    /// 1.4826 times the median absolute residual of those pairs: the noise the placement leaves, mm.
    pub noise_mm: f32,
    /// Residuals beyond this are conflicts, mm: [`FINE_FLOOR_MM`] or [`FINE_NOISE_FACTOR`] noise
    /// levels of the placement itself until [`FineMatch::at`] sets a tolerance shared by several.
    pub tolerance_mm: f32,
    /// Fraction of the pairs in conflict.
    pub conflict: f32,
    /// Fraction of the pairs beyond each of [`FINE_LADDER_MM`].
    pub ladder: [f32; FINE_LADDER_MM.len()],
}

/// The smallest tolerance of [`FineMatch`], mm (twice the scanner's correlated noise at its worst).
pub const FINE_FLOOR_MM: f32 = 0.1;
/// Tolerance in noise levels of the placement itself.
pub const FINE_NOISE_FACTOR: f32 = 3.0;
/// Two scans of one surface scatter up to this much about each other whatever their own noise is, mm
/// ([`same_surface_limit`]).
pub const SAME_SURFACE_NOISE_MM: f32 = FINE_NOISE_FACTOR * FINE_FLOOR_MM;
/// However noisy the scans, a larger scatter than this is not put down to their noise, mm. The noisiest
/// two passes measured (dense Full-field on laser, 0.4 to 0.55 mm of own noise) scatter 0.41 mm about each
/// other at the right place; folded, from 0.55 mm.
pub const SAME_SURFACE_NOISE_MAX_MM: f32 = 0.42;
/// Fewer overlapping pairs than this say nothing.
pub const FINE_MIN_PAIRS: usize = 100;
/// The tolerances [`FineMatch::ladder`] is measured at, mm.
pub const FINE_LADDER_MM: [f32; 10] = [0.08, 0.1, 0.12, 0.15, 0.2, 0.25, 0.3, 0.4, 0.55, 0.8];

impl FineMatch {
    pub const NONE: FineMatch = FineMatch { pairs: 0, noise_mm: 0.0, tolerance_mm: FINE_FLOOR_MM, conflict: 0.0, ladder: [0.0; FINE_LADDER_MM.len()] };

    /// A factor in 0..=1 for [`Quality::score`]-like rankings: 1 without conflicts, one half at
    /// 5 % conflicts. Too few pairs to judge: 1.
    pub fn factor(&self) -> f32 {
        if self.pairs < FINE_MIN_PAIRS {
            return 1.0;
        }
        1.0 / (1.0 + (self.conflict / 0.05).powi(2))
    }

    /// The tolerance several placements of the same pair share: the larger of
    /// [`FINE_FLOOR_MM`] and [`FINE_NOISE_FACTOR`] times the smallest noise any of them leaves
    /// (among those with at least 500 pairs; any of them, else). Placements that fit worse than
    /// the best one then show it as conflicts instead of widening their own tolerance.
    pub fn shared_tolerance<'a>(matches: impl Iterator<Item = &'a FineMatch> + Clone) -> f32 {
        let least = |min_pairs: usize| matches.clone().filter(|m| m.pairs >= min_pairs).map(|m| m.noise_mm).fold(f32::INFINITY, f32::min);
        let noise = if least(500).is_finite() { least(500) } else { least(1) };
        if noise.is_finite() { FINE_FLOOR_MM.max(FINE_NOISE_FACTOR * noise) } else { FINE_FLOOR_MM }
    }

    /// The same measurement at the tolerance `tolerance_mm` (rounded up to a step of the ladder).
    pub fn at(&self, tolerance_mm: f32) -> FineMatch {
        let step = FINE_LADDER_MM.iter().position(|&t| t >= tolerance_mm - 1e-6).unwrap_or(FINE_LADDER_MM.len() - 1);
        FineMatch { tolerance_mm: FINE_LADDER_MM[step], conflict: self.ladder[step], ..*self }
    }
}

/// Neighbours a point's own noise is measured against lie within this many grid steps, at least
/// [`OWN_NOISE_RADIUS_MM`].
const OWN_NOISE_STEPS: f32 = 2.7;
const OWN_NOISE_RADIUS_MM: f32 = 4.0;
/// Points it is measured at.
const OWN_NOISE_SAMPLES: usize = 1500;

/// How much one scan scatters about its own surface, mm (1.4826 times the median): the distance of a
/// point from the curved sheet (a quadric) through its neighbours that face the same way. `points` are
/// sampled on a `grid_mm` grid. Two laser scans give 0.03 to 0.08 mm, a dense Full-field scan 0.15 to
/// 0.5 mm. 0 when too few points have enough neighbours.
pub fn own_noise(points: &[Oriented], index: &Index, grid_mm: f32) -> f32 {
    const TERMS: usize = 6;
    let radius = OWN_NOISE_RADIUS_MM.max(OWN_NOISE_STEPS * grid_mm);
    let mut residuals: Vec<f32> = points
        .par_iter()
        .step_by(points.len().div_ceil(OWN_NOISE_SAMPLES).max(1))
        .filter_map(|&(p, n)| {
            let near: Vec<Oriented> = index.within(p, radius).into_iter().map(|i| points[i]).filter(|&(q, m)| q != p && m.dot(n) > 0.5).collect();
            if near.len() < 2 * TERMS {
                return None;
            }
            let up = near.iter().map(|q| q.1).sum::<Vec3>().try_normalize()?;
            let (a, b) = up.any_orthonormal_pair();
            let mut h = [[0.0f64; TERMS]; TERMS];
            let mut g = [0.0f64; TERMS];
            for (q, _) in &near {
                let d = (*q - p) / radius;
                let (u, v, w) = (d.dot(a) as f64, d.dot(b) as f64, d.dot(up) as f64);
                let row = [1.0, u, v, u * u, u * v, v * v];
                for i in 0..TERMS {
                    g[i] += row[i] * w;
                    for j in 0..TERMS {
                        h[i][j] += row[i] * row[j];
                    }
                }
            }
            // The height of the sheet at the point, and how uncertain the neighbours leave it (in their
            // own noise): with that taken off, what is left is the noise of one point.
            let height = solve_spd(h, g)?[0];
            let share = solve_spd(h, std::array::from_fn(|i| if i == 0 { 1.0 } else { 0.0 }))?[0];
            Some((height.abs() * radius as f64 / (1.0 + share.max(0.0)).sqrt()) as f32)
        })
        .collect();
    if residuals.len() < FINE_MIN_PAIRS {
        return 0.0;
    }
    residuals.sort_by(f32::total_cmp);
    1.4826 * residuals[residuals.len() / 2]
}

/// `h x = g` for a symmetric positive definite `h` (Cholesky); `None` when it is not (neighbours in a
/// line).
fn solve_spd<const N: usize>(mut h: [[f64; N]; N], mut g: [f64; N]) -> Option<[f64; N]> {
    for i in 0..N {
        for j in 0..=i {
            let s = h[i][j] - (0..j).map(|k| h[i][k] * h[j][k]).sum::<f64>();
            if i == j {
                if s <= 1e-9 {
                    return None;
                }
                h[i][i] = s.sqrt();
            } else {
                h[i][j] = s / h[j][j];
            }
        }
    }
    for i in 0..N {
        g[i] = (g[i] - (0..i).map(|k| h[i][k] * g[k]).sum::<f64>()) / h[i][i];
    }
    for i in (0..N).rev() {
        g[i] = (g[i] - (i + 1..N).map(|k| h[k][i] * g[k]).sum::<f64>()) / h[i][i];
    }
    Some(g)
}

/// The most two scans with the own noise `a_mm` and `b_mm` scatter about each other where they measured
/// the same surface, mm: their noise together, between [`SAME_SURFACE_NOISE_MM`] (three times the
/// smallest tolerance, for scans that say they are nearly perfect) and [`SAME_SURFACE_NOISE_MAX_MM`].
/// The tolerance of a [`FineMatch`] cannot tell, because it grows with the scatter itself.
pub fn same_surface_limit(a_mm: f32, b_mm: f32) -> f32 {
    a_mm.hypot(b_mm).clamp(SAME_SURFACE_NOISE_MM, SAME_SURFACE_NOISE_MAX_MM)
}

/// [`FineMatch`] of `transform` (target <- source) on already subsampled surfaces: same-facing
/// neighbours within `gate_mm`, compared point to plane. (The two faces of a wall are not
/// compared: the wall's thickness varies with the part, which is no disagreement.)
pub fn fine_match(src: &[Oriented], tgt: &[Oriented], index: &Index, transform: &Transform, gate_mm: f32) -> FineMatch {
    fine_match_grazing(src, tgt, index, transform, gate_mm, None)
}

/// The tolerance of a pair on a surface seen at a grazing angle grows up to this factor.
pub const GRAZING_FACTOR_MAX: f32 = 2.0;

/// The direction most surfaces of `points` face (the largest cone of normals, 25 degrees), `None`
/// without a clear one. A scanner works from roughly that side, so it is also the direction the
/// scan is least noisy along.
pub fn dominant_direction(points: &[Oriented]) -> Option<Vec3> {
    let normals: Vec<Vec3> = points.iter().step_by((points.len() / 4000).max(1)).map(|p| p.1).collect();
    let group = crate::overlap::facing_groups(&normals, 25.0, (normals.len() / 20).max(50)).into_iter().next()?;
    let axis: Vec3 = group.iter().map(|&i| normals[i]).sum();
    let axis = axis.normalize_or_zero();
    (axis != Vec3::ZERO).then_some(axis)
}

/// [`fine_match`] that is more tolerant of pairs on walls seen at a grazing angle. The accuracy of
/// a structured-light or stereo scanner falls with the angle between the surface and the viewing
/// direction: side walls, slot walls and plate edges scatter more between two scans than faces
/// do, however well the placement is right, and a plate turned over onto its other face has
/// nothing *but* such pairs in common. The tolerance of a pair is the shared one times
/// `1 / max(|n . view|, 1 / GRAZING_FACTOR_MAX)`, `n` the target normal and `view` the direction
/// the target mostly faces ([`dominant_direction`]); `None`: one tolerance for all pairs.
pub fn fine_match_grazing(src: &[Oriented], tgt: &[Oriented], index: &Index, transform: &Transform, gate_mm: f32, view: Option<Vec3>) -> FineMatch {
    fine_match_both(src, tgt, index, transform, gate_mm, view).1
}

/// [`fine_match`] and [`fine_match_grazing`] from one pass over the pairs: (plain, grazing-aware).
pub fn fine_match_both(src: &[Oriented], tgt: &[Oriented], index: &Index, transform: &Transform, gate_mm: f32, view: Option<Vec3>) -> (FineMatch, FineMatch) {
    let m = transform.to_mat4();
    let gate_sq = gate_mm * gate_mm;
    // (residual, tolerance factor of the pair)
    let pairs: Vec<(f32, f32)> = src
        .par_iter()
        .filter_map(|&(p, n)| {
            let pw = m.transform_point3(p);
            let nw = transform.rotation * n;
            let (_, i) = index.nearest_within(pw, gate_sq)?;
            let (q, nt) = tgt[i];
            (nw.dot(nt) > 0.5).then(|| {
                let factor = view.map_or(1.0, |v| 1.0 / nt.dot(v).abs().max(1.0 / GRAZING_FACTOR_MAX));
                (nt.dot(pw - q).abs(), factor)
            })
        })
        .collect();
    if pairs.is_empty() {
        return (FineMatch::NONE, FineMatch::NONE);
    }
    let mut residuals: Vec<f32> = pairs.iter().map(|p| p.0).collect();
    residuals.sort_by(f32::total_cmp);
    let noise = 1.4826 * residuals[residuals.len() / 2];
    let n = pairs.len() as f32;
    let plain = FINE_LADDER_MM.map(|t| (residuals.len() - residuals.partition_point(|&r| r <= t)) as f32 / n);
    let grazing = FINE_LADDER_MM.map(|t| pairs.iter().filter(|&&(r, factor)| r > t * factor).count() as f32 / n);
    let tolerance = FINE_FLOOR_MM.max(FINE_NOISE_FACTOR * noise);
    let make = |ladder| FineMatch { pairs: pairs.len(), noise_mm: noise, ladder, ..FineMatch::NONE }.at(tolerance);
    (make(plain), make(grazing))
}

/// Median, interquartile range and piercing fraction of the shell offsets (sorted in place);
/// `None` below 20 pairs.
fn shell_stats(offsets: &mut [f32], samples: usize, pierce_mm: f32) -> Option<Shell> {
    if offsets.len() < 20 {
        return None;
    }
    offsets.sort_by(f32::total_cmp);
    let at = |q: f32| offsets[((offsets.len() - 1) as f32 * q).round() as usize];
    let samples = samples.max(1) as f32;
    let piercing = offsets.iter().filter(|&&o| o > pierce_mm).count() as f32 / samples;
    Some(Shell { pairs: offsets.len(), fraction: offsets.len() as f32 / samples, offset_mm: at(0.5), iqr_mm: at(0.75) - at(0.25), piercing })
}

/// Fraction of `points` above their own `own` support plane that `m` moves below `other`'s.
fn below_support(points: &[Oriented], own: Option<Plane>, other: Option<Plane>, m: Mat4, tolerance_mm: f32) -> f32 {
    let Some(other) = other else { return 0.0 };
    let (object, below) = points
        .par_iter()
        .filter(|(p, _)| own.is_none_or(|pl| pl.distance(*p) > tolerance_mm))
        .map(|(p, _)| (1usize, usize::from(other.distance(m.transform_point3(*p)) < -tolerance_mm)))
        .reduce(|| (0, 0), |a, b| (a.0 + b.0, a.1 + b.1));
    if object == 0 { 0.0 } else { below as f32 / object as f32 }
}

/// [`Quality::slide_mm`] of the matched pairs. The 6x6 point-to-plane normal matrix is averaged
/// over the pairs, rotations taken about their centroid and scaled by their RMS radius, so a unit
/// step in any direction moves the points by about 1 mm RMS; its smallest eigenvalue is then the
/// mean squared residual added per mm² of motion in the weakest direction. Below 12 pairs:
/// infinite.
fn slide(matches: &[(Vec3, Vec3, Match)]) -> f32 {
    if matches.len() < 12 {
        return f32::INFINITY;
    }
    let n = matches.len() as f64;
    let c = matches.iter().map(|m| m.0.as_dvec3()).sum::<glam::DVec3>() / n;
    let radius = (matches.iter().map(|m| (m.0.as_dvec3() - c).length_squared()).sum::<f64>() / n).sqrt().max(1e-6);
    let mut h = [[0.0f64; 6]; 6];
    for (p, nt, _) in matches {
        let nt = nt.as_dvec3();
        let r = (p.as_dvec3() - c).cross(nt) / radius;
        let j = [r.x, r.y, r.z, nt.x, nt.y, nt.z];
        for a in 0..6 {
            for b in 0..6 {
                h[a][b] += j[a] * j[b] / n;
            }
        }
    }
    let weakest = sym_eigenvalues(h).into_iter().fold(f64::MAX, f64::min).max(0.0);
    (SLIDE_RISE_MM / weakest.sqrt()) as f32
}

/// Eigenvalues of a symmetric matrix (cyclic Jacobi), unsorted.
fn sym_eigenvalues<const N: usize>(mut a: [[f64; N]; N]) -> [f64; N] {
    let scale: f64 = (0..N).flat_map(|i| (0..N).map(move |j| (i, j))).map(|(i, j)| a[i][j] * a[i][j]).sum::<f64>().max(1e-300);
    for _ in 0..60 {
        let off: f64 = (0..N).flat_map(|i| (i + 1..N).map(move |j| (i, j))).map(|(i, j)| a[i][j] * a[i][j]).sum();
        if off <= 1e-24 * scale {
            break;
        }
        for p in 0..N {
            for q in p + 1..N {
                if a[p][q] == 0.0 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for row in a.iter_mut() {
                    let (kp, kq) = (row[p], row[q]);
                    row[p] = c * kp - s * kq;
                    row[q] = s * kp + c * kq;
                }
                let (top, bottom) = a.split_at_mut(q);
                for (pk, qk) in top[p].iter_mut().zip(bottom[0].iter_mut()) {
                    (*pk, *qk) = (c * *pk - s * *qk, s * *pk + c * *qk);
                }
            }
        }
    }
    std::array::from_fn(|i| a[i][i])
}

/// Angular depth image of one view: the nearest measured range per direction bin.
struct RangeImage {
    to_sensor: glam::Mat4,
    ranges: Vec<f32>,
}

const BIN_RAD: f32 = 0.008;
const HALF_BINS: i32 = 100; // +-0.8 rad
const WIDTH: usize = (2 * HALF_BINS) as usize;

fn bin_of(q: Vec3) -> Option<(i32, i32)> {
    if q.y <= 1.0 {
        return None;
    }
    let u = (q.x.atan2(q.y) / BIN_RAD).floor() as i32 + HALF_BINS;
    let v = (q.z.atan2(q.y) / BIN_RAD).floor() as i32 + HALF_BINS;
    (u >= 0 && v >= 0 && u < 2 * HALF_BINS && v < 2 * HALF_BINS).then_some((u, v))
}

impl RangeImage {
    fn new(view: &View) -> Self {
        let mut ranges = vec![f32::INFINITY; WIDTH * WIDTH];
        let stride = (view.points.len() / 60_000).max(1);
        for q in view.points.iter().step_by(stride) {
            if let Some((u, v)) = bin_of(*q) {
                let i = v as usize * WIDTH + u as usize;
                ranges[i] = ranges[i].min(q.length());
            }
        }
        RangeImage { to_sensor: view.pose.inverse().to_mat4(), ranges }
    }

    /// The measured range in the direction of `p` (view's frame), unless that direction is
    /// unmeasured or at a depth discontinuity (silhouettes are not evidence).
    fn measured(&self, q: Vec3) -> Option<f32> {
        let (u, v) = bin_of(q)?;
        if u == 0 || v == 0 || u + 1 >= 2 * HALF_BINS || v + 1 >= 2 * HALF_BINS {
            return None;
        }
        let at = |du: i32, dv: i32| self.ranges[(v + dv) as usize * WIDTH + (u + du) as usize];
        let r = at(0, 0);
        if !r.is_finite() {
            return None;
        }
        for (du, dv) in [(-1, 0), (1, 0), (0, -1), (0, 1)] {
            let n = at(du, dv);
            if !n.is_finite() || (n - r).abs() > 6.0 {
                return None;
            }
        }
        Some(r)
    }
}

/// (agreeing, conflicting) counts of `points` (in the views' frame) over a spread of `views`.
pub fn visibility(points: &[Vec3], views: &[View], tolerance_mm: f32) -> (usize, usize) {
    if views.is_empty() || points.is_empty() {
        return (0, 0);
    }
    let stride = (views.len() / 24).max(1);
    let images: Vec<RangeImage> = views.iter().step_by(stride).filter(|v| !v.points.is_empty()).map(RangeImage::new).collect();
    let pstride = (points.len() / 20_000).max(1);
    images
        .par_iter()
        .map(|img| {
            let (mut agree, mut conflict) = (0usize, 0usize);
            for p in points.iter().step_by(pstride) {
                let q = img.to_sensor.transform_point3(*p);
                let Some(r) = img.measured(q) else { continue };
                let diff = q.length() - r;
                if diff.abs() <= tolerance_mm {
                    agree += 1;
                } else if diff < -2.0 * tolerance_mm {
                    conflict += 1;
                }
            }
            (agree, conflict)
        })
        .reduce(|| (0, 0), |a, b| (a.0 + b.0, a.1 + b.1))
}

/// Cell of the height map of [`stands_over`], mm, or the depth tolerance's half if that is more.
const COLUMN_MM: f32 = 1.5;

/// How much of `points` (moved by `t`) stands over what `other` shows from `side`, the direction it
/// was mostly scanned from: (judged, over). A surface that faces the scanner and lies over the
/// highest one it measured there would have been measured instead. Such a pose lays one scan's part
/// over the other's bare turntable, or a part that was turned over on its wrong face. Only points
/// well inside what `other` covers are judged; steps and edges do not count.
fn stands_over(points: &[Oriented], other: &[Oriented], t: &Transform, side: Vec3, tolerance_mm: f32) -> (usize, usize) {
    let e1 = side.any_orthonormal_vector();
    let e2 = side.cross(e1);
    let cell = COLUMN_MM.max(0.5 * tolerance_mm);
    let flat = |p: Vec3| (p.dot(e1) / cell, p.dot(e2) / cell);
    let (mut lo, mut hi) = ((f32::MAX, f32::MAX), (f32::MIN, f32::MIN));
    for &(p, _) in other {
        let (u, v) = flat(p);
        lo = (lo.0.min(u), lo.1.min(v));
        hi = (hi.0.max(u), hi.1.max(v));
    }
    // One cell of border, so that the neighbours of every covered cell are on the map.
    let (w, h) = ((hi.0 - lo.0).max(0.0) as usize + 3, (hi.1 - lo.1).max(0.0) as usize + 3);
    if other.is_empty() || w * h > 4_000_000 {
        return (0, 0);
    }
    let column = |p: Vec3| {
        let (u, v) = flat(p);
        let (i, j) = ((u - lo.0).floor() + 1.0, (v - lo.1).floor() + 1.0);
        (i >= 1.0 && j >= 1.0 && i < (w - 1) as f32 && j < (h - 1) as f32).then_some((i as usize, j as usize))
    };
    let mut top = vec![f32::NEG_INFINITY; w * h];
    for &(p, _) in other {
        if let Some((i, j)) = column(p) {
            let cell = &mut top[j * w + i];
            *cell = cell.max(p.dot(side));
        }
    }
    let m = t.to_mat4();
    points
        .par_iter()
        .filter(|(_, n)| (t.rotation * *n).dot(side) > 0.5)
        .filter_map(|&(p, _)| {
            let q = m.transform_point3(p);
            let (i, j) = column(q)?;
            let around = (j - 1..=j + 1).flat_map(|j| (i - 1..=i + 1).map(move |i| (i, j))).map(|(i, j)| top[j * w + i]);
            let (covered, highest) = around.fold((0, f32::NEG_INFINITY), |(n, high), h| (n + (h > f32::NEG_INFINITY) as usize, high.max(h)));
            (covered >= 7).then_some(q.dot(side) > highest + tolerance_mm)
        })
        .fold(|| (0, 0), |(n, over), o| (n + 1, over + o as usize))
        .reduce(|| (0, 0), |a, b| (a.0 + b.0, a.1 + b.1))
}

/// Fewest points either pass needs for [`estimated_conflict`] to say anything.
const MIN_JUDGED: usize = 200;

/// Both passes stand over each other when each puts at least this share over the other one
/// ([`estimated_conflict`]).
const MIN_BOTH_OVER: f32 = 0.02;
/// [`estimated_conflict`] of a placement where only one pass stands over the other is at most this:
/// not [`Verdict::Good`], but no worse than [`Verdict::Fair`].
const MAX_ONE_SIDED: f32 = 0.1;

/// [`estimated_conflict`] is at most this: enough for [`Verdict::Poor`], but the score does not drop to
/// nothing, because the app shows the other placements' scores relative to it.
const MAX_ESTIMATED: f32 = 0.16;

/// The visibility conflict of `transform` for passes without views, from the surfaces alone: the
/// larger of the shares either pass puts over what the other one shows of the side it was scanned
/// from ([`stands_over`]). `sides` are the directions the source and the target were mostly scanned
/// from; it is 0 unless those are about the same. A part that was turned over between the scans has
/// the table of one in front of what the other one saw, and rightly so.
///
/// Where both passes stand over the other one the placement can be Poor. That is what a part that
/// moved against the turntable it was scanned with does: each scan has the part where the other has
/// the bare turntable. One pass alone standing over the other is a doubt, no more: a shelf whose top
/// only one of them saw also stands over the surface below it. The larger share, not the mean:
/// a part over a bare turntable is a small share of the scan with the turntable in it. Up to what a
/// Good placement may have it is 0: this measure is coarse, right placements of real scans reach 0.05.
pub(crate) fn estimated_conflict(src: &[Oriented], tgt: &[Oriented], transform: &Transform, sides: (Option<Vec3>, Option<Vec3>), tolerance_mm: f32) -> f32 {
    let (Some(from), Some(to)) = sides else { return 0.0 };
    if (transform.rotation * from).dot(to) < 0.5 {
        return 0.0;
    }
    let share = |(judged, over): (usize, usize)| if judged < MIN_JUDGED { 0.0 } else { over as f32 / judged as f32 };
    let back = transform.inverse();
    let (forward, back) = rayon::join(|| share(stands_over(src, tgt, transform, to, tolerance_mm)), || share(stands_over(tgt, src, &back, from, tolerance_mm)));
    log::debug!("estimated conflict: {forward:.3} of the source, {back:.3} of the target");
    let conflict = forward.max(back);
    if conflict <= CLEAN_CONFLICT { 0.0 } else { conflict.min(if forward.min(back) < MIN_BOTH_OVER { MAX_ONE_SIDED } else { MAX_ESTIMATED }) }
}

/// Each placed pass (pose `Some`) against the union of the other placed ones, in the project
/// frame, measured on a `sample_mm` grid. The union carries a table plane only when it is a
/// single pass. Results are keyed by the caller's id; fewer than two placed passes give none.
///
/// Every pass is moved into the project frame once, already on the measuring grid, and the
/// passes are scored one after the other (each evaluation is parallel inside), so only one union
/// exists at a time instead of a full copy of every other pass per pass.
pub fn pass_qualities(passes: &[(u32, &PassCloud, Option<Transform>)], sample_mm: f32) -> Vec<(u32, Quality)> {
    let placed: Vec<(u32, &PassCloud, Transform)> = passes.iter().filter_map(|(id, c, t)| t.map(|t| (*id, *c, t))).collect();
    if placed.len() < 2 {
        return Vec::new();
    }
    let config = QualityConfig::for_sample(sample_mm);
    let sampled: Vec<PassCloud> = placed
        .par_iter()
        .map(|(_, c, t)| {
            let points = downsample(&c.points, config.sample_mm);
            moved(&PassCloud { points, views: c.views.clone(), support: c.support }, t)
        })
        .collect();
    placed
        .iter()
        .enumerate()
        .map(|(i, (id, cloud, pose))| {
            let others: Vec<&PassCloud> = sampled.iter().enumerate().filter(|(j, _)| *j != i).map(|(_, c)| c).collect();
            let mut model = PassCloud { support: if others.len() == 1 { others[0].support } else { None }, ..PassCloud::default() };
            for o in &others {
                model.points.extend_from_slice(&o.points);
                model.views.extend(o.views.iter().cloned());
            }
            (*id, evaluate(cloud, &model, pose, config))
        })
        .collect()
}

/// A pass expressed in another frame (`t`: new <- old), views and support plane included.
pub fn moved(pass: &PassCloud, t: &Transform) -> PassCloud {
    PassCloud {
        points: crate::cloud::transform_oriented(&pass.points, t),
        views: pass.views.iter().map(|v| View { pose: compose(t, &v.pose), points: v.points.clone() }).collect(),
        support: pass.support.map(|s| s.transformed(t)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::{self, SHELL_AXES};
    use crate::{rigid, Plane};
    use glam::Quat;

    /// A 40 x 40 mm face (normal +z, exact) and a 40 x 4 mm wall (normal +x) on a 1 mm grid, and the
    /// same moved by `wall_shift` mm along x on the wall only.
    fn face_and_wall(wall_shift: f32) -> (Vec<Oriented>, Vec<Oriented>) {
        let mut target: Vec<Oriented> = Vec::new();
        let mut source: Vec<Oriented> = Vec::new();
        for i in 0..40 {
            for j in 0..40 {
                let p = Vec3::new(i as f32, j as f32, 0.0);
                target.push((p, Vec3::Z));
                source.push((p, Vec3::Z));
            }
            for z in 0..4 {
                target.push((Vec3::new(40.0, i as f32, -(z as f32)), Vec3::X));
                source.push((Vec3::new(40.0 + wall_shift, i as f32, -(z as f32)), Vec3::X));
            }
        }
        (source, target)
    }

    #[test]
    fn a_wall_seen_at_a_grazing_angle_is_judged_at_a_looser_tolerance_than_a_face() {
        let (source, target) = face_and_wall(0.15);
        let index = Index::new(target.iter().map(|p| p.0).collect());
        let plain = fine_match(&source, &target, &index, &Transform::default(), 1.5);
        let view = dominant_direction(&target);
        assert!(view.is_some_and(|v| v.dot(Vec3::Z).abs() > 0.99), "{view:?}");
        let grazing = fine_match_grazing(&source, &target, &index, &Transform::default(), 1.5, view);
        // The faces agree exactly, the wall is 0.15 mm off: 160 of 1760 pairs. Beyond the 0.1 mm
        // tolerance of the plain match, within the doubled one for a wall along the view.
        assert!(plain.conflict > 0.08 && plain.conflict < 0.1, "{plain:?}");
        assert!(grazing.conflict < 0.001, "{grazing:?}");
        // The same wall 0.3 mm off is a conflict either way, and so are faces that disagree.
        let (source, target) = face_and_wall(0.3);
        let index = Index::new(target.iter().map(|p| p.0).collect());
        let grazing = fine_match_grazing(&source, &target, &index, &Transform::default(), 1.5, view);
        assert!(grazing.conflict > 0.08, "{grazing:?}");
        // Faces 0.15 mm off over a tenth of the area keep the strict tolerance.
        let lifted: Vec<Oriented> = source.iter().map(|&(p, n)| (if n == Vec3::Z && p.x < 4.0 { p + Vec3::Z * 0.15 } else { p }, n)).collect();
        let (_, target) = face_and_wall(0.0);
        let index = Index::new(target.iter().map(|p| p.0).collect());
        let grazing = fine_match_grazing(&lifted, &target, &index, &Transform::default(), 1.5, view);
        assert!(grazing.conflict > 0.08, "faces keep the strict tolerance: {grazing:?}");
    }

    /// A 60 x 60 mm turntable top with a block 12 mm high on it over `x`, seen from above.
    fn block_on_a_table(x: std::ops::Range<i32>) -> PassCloud {
        let high = |i: i32, j: i32| x.contains(&i) && (20..40).contains(&j);
        let points = (0..60).flat_map(|i| (0..60).map(move |j| (i, j))).map(|(i, j)| (Vec3::new(i as f32, j as f32, if high(i, j) { 12.0 } else { 0.0 }), Vec3::Z)).collect();
        PassCloud { points, views: Vec::new(), support: None }
    }

    #[test]
    fn a_part_over_the_other_scans_bare_table_conflicts_without_views() {
        let conflict = |a: &PassCloud, b: &PassCloud| estimated_conflict(&a.points, &b.points, &Transform::default(), (Some(Vec3::Z), Some(Vec3::Z)), 3.0);
        let block = block_on_a_table(5..25);
        assert!(conflict(&block, &block) < 0.01);
        // The table agrees and the block moved: each scan's block stands over the other's table.
        let moved = block_on_a_table(32..52);
        assert!(evaluate(&block, &moved, &Transform::default(), QualityConfig::for_sample(1.0)).overlap > 0.7);
        assert!(conflict(&block, &moved) > 0.1, "{}", conflict(&block, &moved));
        // Scans from different sides cannot judge each other.
        assert_eq!(estimated_conflict(&block.points, &moved.points, &Transform::default(), (Some(Vec3::Z), Some(Vec3::X)), 3.0), 0.0);
        // What the other scan does not cover says nothing.
        let mut half = block.clone();
        half.points.retain(|(p, _)| p.x > 28.0);
        assert!(conflict(&half, &block) < 0.01 && conflict(&block, &half) < 0.01);
        // The block in one scan only: the other may have missed it, so this is never more than a doubt.
        let (tall, bare) = (block_on_a_table(5..55), block_on_a_table(0..0));
        assert_eq!((conflict(&tall, &bare), conflict(&bare, &tall)), (MAX_ONE_SIDED, MAX_ONE_SIDED));
        // Such a placement is not Good. In both scans it can be Poor, but not worthless.
        let doubted = |visibility_conflict: f32| Quality { overlap: 0.7, rmse_mm: 0.1, visibility_conflict, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        assert_eq!((doubted(0.0).verdict(), doubted(conflict(&block, &moved)).verdict()), (Verdict::Good, Verdict::Fair));
        assert_eq!(doubted(MAX_ONE_SIDED).verdict(), Verdict::Fair);
        assert!(doubted(MAX_ESTIMATED).verdict() == Verdict::Poor && doubted(MAX_ESTIMATED).score() > 0.02);
    }

    const WALL: f32 = 3.0;

    /// The shell part scanned twice: outside (standing on its flange, pass frame = part frame)
    /// and inside (upside down, turned and moved). Returns (outside, inside, outside <- inside).
    fn shell_passes() -> (PassCloud, PassCloud, Transform) {
        let (outer, inner) = synthetic::shell_part(1.0, WALL);
        let mut outside = synthetic::pass(&outer, &Transform::default(), &synthetic::ring(Vec3::ZERO, 0.7, 0.0, 6.0, 8, 320.0), 0.08, 1.0, 40);
        outside.support = Some(Plane::through(Vec3::new(0.0, 0.0, -WALL), Vec3::Z));
        let pose = rigid(Quat::from_rotation_x(std::f32::consts::PI) * Quat::from_rotation_z(0.7), Vec3::new(40.0, -25.0, 60.0));
        let centre = pose.transform_point3(Vec3::ZERO);
        let mut inside = synthetic::pass(&inner, &pose, &synthetic::ring(centre, 1.0, 0.0, 6.0, 8, 320.0), 0.08, 1.0, 41);
        // Upside down it rests on the dome's apex.
        inside.support = Some(Plane::through(pose.transform_point3(Vec3::new(0.0, 0.0, SHELL_AXES.z)), Vec3::Z));
        (outside, inside, pose.inverse())
    }

    fn shift(by: Vec3, t: &Transform) -> Transform {
        compose(&rigid(Quat::IDENTITY, by), t)
    }

    #[test]
    fn inside_nested_in_outside_is_good_with_the_wall_thickness() {
        let (outside, inside, truth) = shell_passes();
        let config = QualityConfig::for_sample(1.0);
        for (name, q) in [("inside -> outside", evaluate(&inside, &outside, &truth, config)), ("outside -> inside", evaluate(&outside, &inside, &truth.inverse(), config))] {
            eprintln!("{name}: {q:?}, score {:.3}", q.score());
            let s = q.shell.expect("shell pairs");
            assert!((s.thickness_mm() - WALL).abs() < 0.3, "{name}: wall {:.2} mm", s.thickness_mm());
            assert!(s.iqr_mm < 0.5 && s.piercing < 0.01 && s.is_wall(), "{name}: {s:?}");
            assert!(q.below_support < 0.01 && !q.sliding(), "{name}: {q:?}");
            assert_eq!(q.verdict(), Verdict::Good, "{name}: {q:?}");
        }
    }

    #[test]
    fn surfaces_crossing_the_wall_are_not_good() {
        let (outside, inside, truth) = shell_passes();
        let config = QualityConfig::for_sample(1.0);
        let right = evaluate(&inside, &outside, &truth, config);
        // Moved sideways by more than the wall: one side pokes through the outside.
        let sideways = evaluate(&inside, &outside, &shift(Vec3::new(5.0, 0.0, 0.0), &truth), config);
        // Tilted by 3 degrees about the part's centre: the ends cross the wall.
        let tilt = compose(&compose(&rigid(Quat::IDENTITY, Vec3::new(0.0, 0.0, 20.0)), &rigid(Quat::from_rotation_y(3f32.to_radians()), Vec3::new(0.0, 0.0, -20.0))), &truth);
        let tilted = evaluate(&inside, &outside, &tilt, config);
        // The inner face moved out through the skin, 2 mm beyond the outer face.
        let mut through = inside.clone();
        through.points.iter_mut().for_each(|(p, n)| *p -= *n * (WALL + 2.0));
        let pierced = evaluate(&through, &outside, &truth, config);
        for (name, q) in [("sideways", sideways), ("tilted", tilted), ("pierced", pierced)] {
            eprintln!("{name}: {q:?}, score {:.3}", q.score());
            assert_ne!(q.verdict(), Verdict::Good, "{name}: {q:?}");
            assert!(q.score() < 0.5 * right.score(), "{name}: score {} vs {}", q.score(), right.score());
        }
        assert!(pierced.pierces() && pierced.verdict() == Verdict::Poor, "{pierced:?}");
        assert!(tilted.pierces() && tilted.verdict() == Verdict::Poor, "{tilted:?}");
        assert!(sideways.shell.is_some_and(|s| s.piercing > 0.01) && sideways.verdict() == Verdict::Poor, "{sideways:?}");
    }

    #[test]
    fn poses_through_the_table_are_poor() {
        let (outside, inside, truth) = shell_passes();
        let config = QualityConfig::for_sample(1.0);
        let under = evaluate(&inside, &outside, &shift(Vec3::new(0.0, 0.0, -30.0), &truth), config);
        eprintln!("under the table: {under:?}");
        assert!(under.below_support > 0.02 && under.verdict() == Verdict::Poor, "{under:?}");
        // The right pose, but a support plane that cuts through the other pass: vetoed in both
        // directions.
        let mut raised = outside.clone();
        raised.support = Some(Plane::through(Vec3::new(0.0, 0.0, 20.0), Vec3::Z));
        let a = evaluate(&inside, &raised, &truth, config);
        let b = evaluate(&raised, &inside, &truth.inverse(), config);
        eprintln!("raised table: {a:?}\n{b:?}");
        assert!(a.below_support > 0.02 && a.verdict() == Verdict::Poor, "{a:?}");
        assert!(b.below_support > 0.02 && b.verdict() == Verdict::Poor, "{b:?}");
    }

    #[test]
    fn flat_and_round_surfaces_slide() {
        let config = QualityConfig::for_sample(1.0);
        let pass_of = |points: Vec<Oriented>| PassCloud { points, views: Vec::new(), support: None };
        let flat = pass_of((0..60).flat_map(|i| (0..60).map(move |j| (Vec3::new(i as f32, j as f32, 0.0), Vec3::Z))).collect());
        let sphere = pass_of((0..4000).map(|i| {
            let z = 1.0 - 2.0 * (i as f32 + 0.5) / 4000.0;
            let a = 2.399_963 * i as f32;
            let n = Vec3::new((1.0 - z * z).sqrt() * a.cos(), (1.0 - z * z).sqrt() * a.sin(), z);
            (n * 40.0, n)
        }).collect());
        let object = pass_of(synthetic::object(1.0));
        let (outside, inside, truth) = shell_passes();
        for (name, cloud, slides) in [("plane", &flat, true), ("sphere", &sphere, true), ("object", &object, false)] {
            let q = evaluate(cloud, cloud, &Transform::default(), config);
            eprintln!("{name}: slide {:.2} mm, {:?}", q.slide_mm, q.verdict());
            assert_eq!(q.sliding(), slides, "{name}: {q:?}");
            if slides {
                assert_ne!(q.verdict(), Verdict::Good, "{name}");
            }
        }
        let nested = evaluate(&inside, &outside, &truth, config);
        eprintln!("shell nesting: slide {:.2} mm", nested.slide_mm);
        assert!(!nested.sliding(), "{nested:?}");
    }

    #[test]
    fn a_weakly_held_fit_is_never_good() {
        let good = Quality { overlap: 0.4, rmse_mm: 0.2, visibility_conflict: 0.0, inliers: 5000, ..Quality::NONE };
        assert_eq!(good.verdict(), Verdict::Good);
        let weak = Quality { weak: true, ..good };
        assert!(weak.weakly_held());
        assert_eq!(weak.verdict(), Verdict::Fair, "{weak:?}");
    }

    #[test]
    fn jacobi_finds_the_eigenvalues() {
        // R diag(1..6) R^T for a fixed orthonormal R (products of plane rotations).
        let mut m = [[0.0f64; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = (i + 1) as f64;
        }
        for (p, q, angle) in [(0, 1, 0.3), (2, 4, -1.1), (1, 5, 0.7), (3, 4, 2.0), (0, 5, -0.4)] {
            let (c, s) = (f64::cos(angle), f64::sin(angle));
            let mut r = [[0.0f64; 6]; 6];
            for (i, row) in r.iter_mut().enumerate() {
                row[i] = 1.0;
            }
            r[p][p] = c;
            r[q][q] = c;
            r[p][q] = -s;
            r[q][p] = s;
            let mul = |a: &[[f64; 6]; 6], b: &[[f64; 6]; 6]| -> [[f64; 6]; 6] { std::array::from_fn(|i| std::array::from_fn(|j| (0..6).map(|k| a[i][k] * b[k][j]).sum())) };
            let rt: [[f64; 6]; 6] = std::array::from_fn(|i| std::array::from_fn(|j| r[j][i]));
            m = mul(&mul(&r, &m), &rt);
        }
        let mut ev = sym_eigenvalues(m);
        ev.sort_by(f64::total_cmp);
        for (i, v) in ev.iter().enumerate() {
            assert!((v - (i + 1) as f64).abs() < 1e-9, "{ev:?}");
        }
    }

    /// A flat sheet 60 x 60 mm at about 4 points per mm2 with 0.4 mm discs at `bumps`.
    fn sheet(bumps: &[(f32, f32)], seed: u64) -> Vec<Oriented> {
        let mut rng = crate::cloud::Rng::new(seed);
        (0..14_400)
            .map(|_| {
                let (x, y) = (rng.unit() * 60.0, rng.unit() * 60.0);
                let proud = bumps.iter().any(|&(bx, by)| (x - bx).hypot(y - by) < 5.0);
                (Vec3::new(x, y, if proud { 0.4 } else { 0.0 } + 0.02 * rng.normal()), Vec3::Z)
            })
            .collect()
    }

    #[test]
    fn fine_match_counts_stickers_on_bare_surface_as_conflicts() {
        let bumps = [(15.0, 15.0), (40.0, 20.0), (25.0, 45.0)];
        let target = sheet(&bumps, 1);
        let index = Index::new(target.iter().map(|p| p.0).collect());
        let same = fine_match(&sheet(&bumps, 2), &target, &index, &Transform::default(), 1.5);
        // The same sheet with its stickers elsewhere: they land on bare surface and vice versa.
        let moved = fine_match(&sheet(&[(30.0, 10.0), (10.0, 40.0), (45.0, 45.0)], 3), &target, &index, &Transform::default(), 1.5);
        eprintln!("same {same:?}\nmoved stickers {moved:?}");
        assert!(same.conflict < 0.01 && same.factor() > 0.95, "{same:?}");
        // Six discs of 78 mm2 each are 13 % of the sheet; every pair of a sticker over bare surface
        // (or the reverse) disagrees by 0.4 mm.
        assert!(moved.conflict > 0.08 && moved.factor() < 0.4, "{moved:?}");
        // Their plain RMS stays small: the overlap and rmse alone would not tell them apart.
        let plain = |m: &FineMatch| m.noise_mm;
        assert!(plain(&moved) < 0.06, "{moved:?}");
    }

    #[test]
    fn a_shared_tolerance_makes_a_looser_fit_show_its_conflicts() {
        let target = sheet(&[], 4);
        let index = Index::new(target.iter().map(|p| p.0).collect());
        let tight = fine_match(&sheet(&[], 5), &target, &index, &Transform::default(), 1.5);
        // 0.3 mm of noise on every point: its own tolerance (three noise levels) widens with it.
        let mut rng = crate::cloud::Rng::new(6);
        let rough: Vec<Oriented> = sheet(&[], 7).into_iter().map(|(p, n)| (p + Vec3::Z * 0.25 * rng.normal(), n)).collect();
        let loose = fine_match(&rough, &target, &index, &Transform::default(), 1.5);
        eprintln!("tight {tight:?}\nloose {loose:?}");
        assert!(loose.conflict < 0.05, "judged by its own noise it conflicts with little: {loose:?}");
        let shared = FineMatch::shared_tolerance([&tight, &loose].into_iter());
        assert!(shared < loose.tolerance_mm, "shared {shared}, own {}", loose.tolerance_mm);
        let (t, l) = (tight.at(shared), loose.at(shared));
        assert!(t.conflict < 0.01 && l.conflict > 0.3, "{t:?} {l:?}");
        assert!(l.factor() < 0.1 && t.factor() > 0.95);
        // Too few pairs: no verdict either way.
        assert_eq!(FineMatch { pairs: 20, conflict: 0.9, ..FineMatch::NONE }.factor(), 1.0);
    }

    #[test]
    fn plane_moves_with_its_frame() {
        let plane = Plane::through(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 0.0, 2.0));
        let t = rigid(Quat::from_rotation_x(0.8), Vec3::new(5.0, -4.0, 9.0));
        let moved = plane.transformed(&t);
        for p in [Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, -3.0, 7.0)] {
            assert!((moved.distance(t.transform_point3(p)) - plane.distance(p)).abs() < 1e-4);
        }
    }
}
