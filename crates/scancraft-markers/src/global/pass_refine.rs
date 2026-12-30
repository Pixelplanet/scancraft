//! Refinement of one finished marker or laser pass: every sticker sighting and every frame pose
//! are solved together (sparse least squares, frames eliminated), stickers that entered the map
//! twice are joined, and the difference to the poses the pass was captured with is handed out as
//! a correction over time for its stored frames.
//!
//! Poses come from the stickers only: no turntable axis, no speed, no motion model. The result is
//! refused ([`PassRefineOutcome::Unchanged`]) unless stickers and weights together predict sightings
//! the solution has not seen better than the pass's own map does ([`Holdout`]), also a quarter of
//! the pass away. Part of that gain comes from the weights; the stickers alone are only checked
//! not to be clearly worse. An error of the measured centres that is the same in every view, or
//! hardly changes over a short pass, cannot be noticed.
//!
//! The caller must pass the map and sightings of **one capture session** with a growing map. A
//! pass that was continued, seeded from another pass or tracked against a stored marker map mixes
//! sessions (or shares its frame with other passes) and must not be refined with this.
//!
//! [`refine_map`](super::refine_map) stays what marker map captures use: it alternates pose and
//! position fits, which hardly moves along the drift of a long circle.

use crate::map::MarkerMap;
use crate::tracker::FrameObservation;
use glam::{DMat3, DQuat, DVec3, Vec3};
use scancraft_core::Transform;
use scancraft_slam::kabsch::kabsch_align;
use scancraft_slam::Keyframe;
use std::collections::{HashMap, HashSet};
use std::fmt;

#[derive(Debug, Clone, PartialEq)]
pub struct PassRefineConfig {
    /// Fewest stickers a pass is refined with.
    pub min_stickers: usize,
    /// Stickers seen less often are left out of the solution (and moved along with it).
    pub min_sightings: u32,
    /// Two map entries this close may be the same sticker.
    pub join_radius_mm: f64,
    /// `Some`: sightings count less along the viewing ray, where a stereo pair with this baseline
    /// measures worse by (distance / baseline). `None`: the same in every direction. The default
    /// is the POP 4's 118 mm: on the simulated passes it left clearly smaller pose errors than
    /// equal weights, and 50 mm was about as good, so the exact value matters little.
    pub baseline_mm: Option<f64>,
    pub max_iterations: usize,
    /// Refused when a larger share of the sightings does not fit the solution.
    pub max_outlier_share: f64,
    /// Refused when a sticker moved farther than this.
    pub max_sticker_shift_mm: f64,
    /// Share by which the median distance of [`Holdout`] must fall. `f64::NEG_INFINITY` skips
    /// this check: only for measuring what it refuses.
    pub min_holdout_gain: f64,
}

impl Default for PassRefineConfig {
    fn default() -> Self {
        Self {
            min_stickers: 4,
            min_sightings: 3,
            join_radius_mm: 7.0,
            baseline_mm: Some(118.0),
            max_iterations: 30,
            max_outlier_share: 0.25,
            max_sticker_shift_mm: 15.0,
            min_holdout_gain: 0.05,
        }
    }
}

/// Fewest frames with a pose of their own a pass is refined with.
pub const MIN_FRAMES: usize = 10;
/// Blocks of this many frames are left out by turns.
const HOLDOUT_BLOCK: usize = 5;
/// A second check leaves out this many long blocks of the whole pass by turns. The error of a
/// measured sticker centre that depends on the view is the same in neighbouring frames: a
/// solution that has bent to it still predicts the next five frames well, but not a quarter of
/// the pass seen from elsewhere.
const HOLDOUT_LONG_BLOCKS: usize = 4;
/// The stickers of a left-out frame are hidden in this many turns, a part each time.
const HOLDOUT_PARTS: usize = 5;
/// Of a long pass this many frames of each half are judged, spread evenly: enough for a median.
const HOLDOUT_FRAMES: usize = 500;
/// The 95th percentile falling by this much counts as better too; neither value may rise by more
/// than [`HOLDOUT_WORSE`].
const HOLDOUT_P95_GAIN: f64 = 0.10;
const HOLDOUT_WORSE: f64 = 0.02;
/// With the same weights the solution's stickers may do worse than the pass's map by this much (the
/// 95th percentile by [`HOLDOUT_P95_GAIN`]): the map was made from all frames, the judged ones too,
/// the solution from half of them, so equally good stickers come out a few per cent behind.
const HOLDOUT_STICKER_LOSS: f64 = 0.05;
/// A change of the residual smaller than this is rounding, mm.
const HOLDOUT_LEAST_MM: f64 = 0.001;
/// Points whose RMS distance from their best line is smaller do not fix the turn about it, mm.
const MIN_OFF_LINE_MM: f64 = 5.0;
/// When no frame's surface would move farther than this, there is nothing to offer, mm.
const LEAST_CHANGE_MM: f64 = 0.02;
/// Sightings of two entries in one frame farther apart than this are two stickers, mm.
const TWO_STICKERS_MM: f32 = 3.0;
/// Neighbouring corrections that differ by more are not blended.
const JUMP_DEG: f64 = 1.0;
const JUMP_MM: f64 = 3.0;
/// A frame with three stickers keeps its own correction only this close to its neighbours'.
const WEAK_DEG: f64 = 0.3;
const WEAK_MM: f64 = 1.0;
/// A stored frame without a solution of its own gets the middle one of this many corrections around
/// it (odd, so that at a jump one side has the majority).
const BORROWED_FROM: usize = 21;
/// Frames between neighbours farther apart than this are counted, ms.
const LONG_GAP_MS: f64 = 400.0;
/// Frames without a solution of their own are counted when no solved frame is nearer than this, ms.
/// They are moved all the same: a limit on the time the corrections may come from was tried and made
/// the frames of recorded passes worse, because fewer corrections say less about the drift.
const FAR_MS: f64 = 1000.0;

// --------------------------------------------------------------------------------------- results

/// Why a pass was left as it is.
#[derive(Debug, Clone, PartialEq)]
pub enum UnchangedReason {
    TooFewStickers { found: usize, needed: usize },
    TooFewFrames { found: usize, needed: usize },
    StickersOnALine,
    SeparateGroups { groups: usize },
    NoSolution,
    TooManyOutliers { share: f64 },
    StickerMovedTooFar { mm: f64 },
    NothingToImprove,
}

impl fmt::Display for UnchangedReason {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooFewStickers { found, needed } => write!(f, "Only {found} stickers were seen often enough; at least {needed} are needed."),
            Self::TooFewFrames { found, needed } => write!(f, "Only {found} frames saw enough stickers; at least {needed} are needed."),
            Self::StickersOnALine => write!(f, "The stickers lie nearly on one line, which does not hold the scan in every direction."),
            Self::SeparateGroups { groups } => write!(f, "The scan falls into {groups} parts that share fewer than 3 stickers, so they cannot be solved together."),
            Self::NoSolution => write!(f, "The sticker positions could not be solved."),
            Self::TooManyOutliers { share } => write!(f, "{:.0} % of the sticker sightings do not fit together.", share * 100.0),
            Self::StickerMovedTooFar { mm } => write!(f, "A sticker would move by {mm:.1} mm, more than a correction should."),
            Self::NothingToImprove => write!(f, "No clear improvement was found: the new sticker positions do not predict the sightings better than the scan's own."),
        }
    }
}

/// How well sightings the solution has not seen are predicted, mm. Every frame is left out of one
/// of two solutions. In a left-out frame a part of the stickers is hidden, the frame is placed by
/// the others, and the hidden ones are compared with where they were seen: "before" placed on the
/// pass's own map with equal weights, as the tracker places a frame, "after" on the solution's
/// stickers with its weights.
///
/// The distance is the one **across the viewing ray**. Along the ray a stereo pair measures
/// several times worse, and that noise of the hidden sighting itself would cover the difference
/// between a good and a bad map (measured on the simulated passes: the full distance changed by
/// 0-3 % where the true pose error halved).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Holdout {
    pub sightings: usize,
    pub median_before: f64,
    pub median_after: f64,
    pub p95_before: f64,
    pub p95_after: f64,
    /// As "before", but placed with the solution's weights: what the weights alone gain. The rest
    /// up to "after" is what the solved stickers gain.
    pub median_reweighted: f64,
    pub p95_reweighted: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct PassRefineReport {
    /// Map entries before, and those in the solution.
    pub stickers: usize,
    pub stickers_used: usize,
    /// Entries never seen in a frame with a correction: left where they were.
    pub stickers_left: usize,
    /// Recorded frames, and those in the solution.
    pub frames: usize,
    pub frames_used: usize,
    /// Sightings in the solution, and how many of them were left out: outliers, and those of
    /// stickers and frames that the outliers left with too little to hold them.
    pub sightings: usize,
    pub outliers: usize,
    /// Median distance of a sighting from its sticker in the solution, mm.
    pub residual_mm: f64,
    pub iterations: usize,
    pub joined: usize,
    pub holdout: Holdout,
    /// The same with a quarter of the pass left out at a time.
    pub holdout_long: Holdout,
    /// Both once more, with the stickers judged too that the solution left out. The result must
    /// pass with and without them.
    pub with_left_out: [Holdout; 2],
    /// Farthest a sticker moved, and the RMS over the stickers weighted by sightings, mm.
    pub max_sticker_shift_mm: f64,
    pub rms_sticker_shift_mm: f64,
}

/// What to put before a recorded frame's pose: `new pose = correction * old pose`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameCorrection {
    pub frame_index: u64,
    pub correction: Transform,
    /// Sightings the new pose rests on; with 3 it is checked against its neighbours.
    pub stickers: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PassRefinement {
    /// The pass's map with the refined positions, in the pass's own frame.
    pub map: MarkerMap,
    /// One per solved frame, in the order recorded.
    pub corrections: Vec<FrameCorrection>,
    /// (kept id, dropped id), in the order joined.
    pub joined: Vec<(u32, u32)>,
    /// Middle of the stickers (pass frame), where corrections are compared.
    pub centre: Vec3,
    pub report: PassRefineReport,
}

#[derive(Debug, Clone, PartialEq)]
pub enum PassRefineOutcome {
    Refined(Box<PassRefinement>),
    Unchanged { reason: UnchangedReason, report: PassRefineReport },
}

impl PassRefineOutcome {
    pub fn report(&self) -> &PassRefineReport {
        match self {
            Self::Refined(r) => &r.report,
            Self::Unchanged { report, .. } => report,
        }
    }
}

// ----------------------------------------------------------------------------------------- maths

/// A rigid transform in f64.
#[derive(Debug, Clone, Copy)]
struct Rigid {
    q: DQuat,
    t: DVec3,
}

impl Rigid {
    const IDENTITY: Self = Self { q: DQuat::IDENTITY, t: DVec3::ZERO };

    fn of(t: &Transform) -> Self {
        Self { q: t.rotation.as_dquat().normalize(), t: t.translation.as_dvec3() }
    }

    fn transform(&self) -> Transform {
        Transform::from_rotation_translation(self.q.as_quat().normalize(), self.t.as_vec3())
    }

    fn apply(&self, p: DVec3) -> DVec3 {
        self.q * p + self.t
    }

    /// `self` after `first`.
    fn after(&self, first: &Rigid) -> Rigid {
        Rigid { q: (self.q * first.q).normalize(), t: self.q * first.t + self.t }
    }

    fn inverse(&self) -> Rigid {
        let q = self.q.conjugate();
        Rigid { q, t: -(q * self.t) }
    }

    /// As a turn (axis times angle) and the way of `point`.
    fn steps(&self, point: DVec3) -> [f64; 6] {
        let q = if self.q.w < 0.0 { -self.q } else { self.q };
        let (w, d) = (q.to_scaled_axis(), self.apply(point) - point);
        [w.x, w.y, w.z, d.x, d.y, d.z]
    }

    fn of_steps(v: [f64; 6], point: DVec3) -> Rigid {
        let q = DQuat::from_scaled_axis(DVec3::new(v[0], v[1], v[2]));
        Rigid { q, t: point + DVec3::new(v[3], v[4], v[5]) - q * point }
    }

    fn is_finite(&self) -> bool {
        self.q.is_finite() && self.t.is_finite()
    }

    /// Turn between two (degrees) and how far apart they put `point` (mm).
    fn apart(&self, other: &Rigid, point: DVec3) -> (f64, f64) {
        let d = self.q.conjugate() * other.q;
        let turn = 2.0 * d.xyz().length().atan2(d.w.abs());
        (turn.to_degrees(), self.apply(point).distance(other.apply(point)))
    }

    fn blend(&self, other: &Rigid, k: f64) -> Rigid {
        Rigid { q: self.q.slerp(other.q, k).normalize(), t: self.t.lerp(other.t, k) }
    }
}

/// Least-squares rigid fit of weighted pairs (from, to): Kabsch, polished in f64.
fn rigid_fit(pairs: &[(DVec3, DVec3, f64)]) -> Option<Rigid> {
    let total: f64 = pairs.iter().map(|p| p.2).sum();
    if pairs.len() < 3 || total <= 0.0 {
        return None;
    }
    let ma = pairs.iter().map(|p| p.0 * p.2).sum::<DVec3>() / total;
    let mb = pairs.iter().map(|p| p.1 * p.2).sum::<DVec3>() / total;
    let (a, b): (Vec<Vec3>, Vec<Vec3>) = pairs.iter().map(|p| ((p.0 - ma).as_vec3(), (p.1 - mb).as_vec3())).unzip();
    let mut q = kabsch_align(&a, &b)?.0.as_dquat().normalize();
    for _ in 0..8 {
        let (mut m, mut g) = (DMat3::ZERO, DVec3::ZERO);
        for (p, to, w) in pairs {
            let x = q * (*p - ma);
            m += (DMat3::from_diagonal(DVec3::splat(x.length_squared())) - outer(x, x)) * *w;
            g += x.cross(*to - mb) * *w;
        }
        if m.determinant().abs() < 1e-9 {
            break;
        }
        let step = m.inverse() * g;
        q = (DQuat::from_scaled_axis(step) * q).normalize();
        if step.length() < 1e-12 {
            break;
        }
    }
    let fit = Rigid { q, t: mb - q * ma };
    fit.is_finite().then_some(fit)
}

/// [`rigid_fit`] that a few wrong pairs cannot pull off: refitted with Huber weights.
fn robust_fit(pairs: &[(DVec3, DVec3)]) -> Option<Rigid> {
    let mut weighted: Vec<(DVec3, DVec3, f64)> = pairs.iter().map(|&(a, b)| (a, b, 1.0)).collect();
    let mut fit = rigid_fit(&weighted)?;
    for _ in 0..5 {
        let d: Vec<f64> = pairs.iter().map(|(a, b)| fit.apply(*a).distance(*b)).collect();
        let k = (1.5 * median(d.clone())).max(1e-6);
        for (w, d) in weighted.iter_mut().zip(&d) {
            w.2 = if *d <= k { 1.0 } else { k / d };
        }
        fit = rigid_fit(&weighted)?;
    }
    Some(fit)
}

/// Places one frame on fixed sticker positions with the weights of the solution: from
/// [`robust_fit`] a few Gauss-Newton rounds with weight `along` on the viewing ray.
fn weighted_fit(pairs: &[(&Sight, DVec3)]) -> Option<Rigid> {
    let plain: Vec<(DVec3, DVec3)> = pairs.iter().map(|(s, x)| (s.p, *x)).collect();
    let mut fit = robust_fit(&plain)?;
    if pairs.iter().all(|(s, _)| s.along == 1.0) {
        return Some(fit);
    }
    for _ in 0..5 {
        // In the sensor frame: r = p - R^T (X - t).
        let r: Vec<(DVec3, DVec3)> = pairs.iter().map(|(s, x)| (fit.q.inverse() * (*x - fit.t), s)).map(|(at, s)| (s.p - at, at)).collect();
        let e: Vec<f64> = pairs.iter().zip(&r).map(|((s, _), (r, _))| (r.length_squared() + (s.along - 1.0) * r.dot(s.ray).powi(2)).max(0.0).sqrt()).collect();
        let huber = (1.5 * median(e.clone())).max(1e-6);
        let (mut a, mut g) = ([0.0; 36], [0.0; 6]);
        for (((s, _), (r, at)), e) in pairs.iter().zip(&r).zip(&e) {
            let wm = (DMat3::IDENTITY + outer(s.ray, s.ray) * (s.along - 1.0)) * if *e <= huber { 1.0 } else { huber / e };
            // A small turn w and shift d of the frame on its sensor side: r' = r - at x w + d.
            let x = skew(*at);
            let (top, wr) = (x * wm, wm * *r);
            let aa = top * x.transpose();
            let gt = x * wr;
            for col in 0..3 {
                for row in 0..3 {
                    a[row * 6 + col] += aa.col(col)[row];
                    a[row * 6 + col + 3] += top.col(col)[row];
                    a[(col + 3) * 6 + row] += top.col(col)[row];
                    a[(row + 3) * 6 + col + 3] += wm.col(col)[row];
                }
            }
            for k in 0..3 {
                g[k] += gt[k];
                g[k + 3] += wr[k];
            }
        }
        if !cholesky(&mut a, 6) {
            return Some(fit);
        }
        cholesky_solve(&a, 6, &mut g);
        // R^T(X - t) moves by the step; the pose moves the other way round.
        let step = Rigid { q: DQuat::from_scaled_axis(-DVec3::new(g[0], g[1], g[2])), t: -DVec3::new(g[3], g[4], g[5]) };
        fit = fit.after(&step);
        if g.iter().all(|v| v.abs() < 1e-7) {
            break;
        }
    }
    fit.is_finite().then_some(fit)
}

fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// `v` as a cross-product matrix.
fn skew(v: DVec3) -> DMat3 {
    DMat3::from_cols(DVec3::new(0.0, v.z, -v.y), DVec3::new(-v.z, 0.0, v.x), DVec3::new(v.y, -v.x, 0.0))
}

fn median(v: Vec<f64>) -> f64 {
    percentile(v, 50)
}

fn percentile(mut v: Vec<f64>, q: usize) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let k = (v.len() - 1) * q / 100;
    *v.select_nth_unstable_by(k, f64::total_cmp).1
}

/// RMS distance of points from the line that fits them best.
fn off_line_mm(points: impl Iterator<Item = DVec3> + Clone) -> f64 {
    let n = points.clone().count();
    if n < 3 {
        return 0.0;
    }
    let mean = points.clone().sum::<DVec3>() / n as f64;
    let c = points.map(|p| outer(p - mean, p - mean)).fold(DMat3::ZERO, |a, b| a + b);
    let trace = c.x_axis.x + c.y_axis.y + c.z_axis.z;
    // Largest eigenvalue by power iteration, from the longest column.
    let mut v = [c.x_axis, c.y_axis, c.z_axis].into_iter().max_by(|a, b| a.length_squared().total_cmp(&b.length_squared())).unwrap_or(DVec3::X);
    for _ in 0..50 {
        v = (c * v).normalize_or_zero();
    }
    ((trace - v.dot(c * v)).max(0.0) / n as f64).sqrt()
}

/// Cholesky factor of the symmetric positive `n` x `n` matrix `a` (row-major, lower part used),
/// in place. False if it is not positive definite.
fn cholesky(a: &mut [f64], n: usize) -> bool {
    for i in 0..n {
        let (above, row) = a.split_at_mut(i * n);
        let row = &mut row[..n];
        for j in 0..i {
            let other = &above[j * n..j * n + j + 1];
            let dot: f64 = row[..j].iter().zip(other).map(|(x, y)| x * y).sum();
            row[j] = (row[j] - dot) / other[j];
        }
        let left = row[i] - row[..i].iter().map(|x| x * x).sum::<f64>();
        if left <= 0.0 || !left.is_finite() {
            return false;
        }
        row[i] = left.sqrt();
    }
    true
}

/// Solves `L L^T x = b` in place.
fn cholesky_solve(l: &[f64], n: usize, b: &mut [f64]) {
    for i in 0..n {
        let dot: f64 = l[i * n..i * n + i].iter().zip(b.iter()).map(|(x, y)| x * y).sum();
        b[i] = (b[i] - dot) / l[i * n + i];
    }
    for i in (0..n).rev() {
        b[i] /= l[i * n + i];
        let x = b[i];
        for j in 0..i {
            b[j] -= l[i * n + j] * x;
        }
    }
}

// ---------------------------------------------------------------------------------------- solver

/// One sticker in one frame.
#[derive(Debug, Clone, Copy)]
struct Sight {
    /// Index of the sticker in the solution.
    sticker: usize,
    /// Index of the map entry it was recorded under (differs after a join).
    entry: usize,
    /// Sensor frame, mm.
    p: DVec3,
    /// Viewing ray and weight along it (1 without a baseline).
    ray: DVec3,
    along: f64,
}

#[derive(Debug, Clone)]
struct Frame {
    /// Position in the recorded list.
    source: usize,
    sights: Vec<Sight>,
}

#[derive(Debug, Clone)]
struct Solution {
    stickers: Vec<DVec3>,
    poses: Vec<Rigid>,
    /// Per frame and sighting: solved with. Neither an outlier nor left out by [`leave_out_loose`].
    kept: Vec<Vec<bool>>,
    limit_mm: f64,
    median_mm: f64,
    iterations: usize,
    converged: bool,
}

impl Solution {
    fn residual(&self, f: usize, s: &Sight) -> f64 {
        self.poses[f].apply(s.p).distance(self.stickers[s.sticker])
    }

    fn is_finite(&self) -> bool {
        self.stickers.iter().all(|p| p.is_finite()) && self.poses.iter().all(Rigid::is_finite)
    }

    /// Kept sightings per sticker.
    fn counts(&self, frames: &[Frame]) -> Vec<u32> {
        let mut n = vec![0; self.stickers.len()];
        for (f, k) in frames.iter().zip(&self.kept) {
            for (s, _) in f.sights.iter().zip(k).filter(|(_, k)| **k) {
                n[s.sticker] += 1;
            }
        }
        n
    }

    /// Where the frames saw sticker `s`.
    fn seen_at(&self, frames: &[Frame], s: usize) -> Vec<DVec3> {
        frames.iter().zip(&self.poses).filter_map(|(f, pose)| f.sights.iter().find(|x| x.sticker == s).map(|x| pose.apply(x.p))).collect()
    }
}

/// The normal equations' parts for one frame, with its sightings' weights fixed.
struct Block {
    a: [f64; 36],
    g: [f64; 6],
    /// (sticker, -J^T W as three columns of 6).
    b: Vec<(usize, [[f64; 6]; 3])>,
}

fn dot6(a: &[f64; 6], b: &[f64; 6]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Rounds in which the outlier limit comes down to its final value, so that sightings a drifted
/// start puts far off still pull a circle closed before they are judged.
const LIMIT_ROUNDS: [f64; 4] = [f64::INFINITY, 4.0, 2.0, 1.0];
/// From this round on the outliers and the weight scale stay, so that the end cannot flicker.
const FREEZE_ROUND: usize = 15;
/// From this round on frames and stickers that were left out as loose do not come back: some at the
/// edge of the limits would come and go until [`FREEZE_ROUND`].
const LOOSE_STAY_ROUND: usize = 8;

/// Leaves out what the outlier rule has left with too little to hold it: frames with fewer than
/// three stickers, or with stickers nearly on a line, and stickers with fewer than `min_sightings`.
/// The result has no use for them, and in the solution they are (almost) free: a sticker held by
/// two sightings that contradict each other slides between them for ever, so nothing ever counts
/// as settled, and a frame that spins about its line of stickers spoils the step of all the others.
///
/// Clears their flags in `kept` and in `active` (per frame) and `held` (per sticker): solved for.
fn leave_out_loose(frames: &[Frame], kept: &mut [Vec<bool>], active: &mut [bool], held: &mut [bool], min_sightings: u32) {
    // A frame less may leave a sticker loose, and the other way round.
    loop {
        let mut seen = vec![0; held.len()];
        for ((f, k), active) in frames.iter().zip(kept.iter_mut()).zip(active.iter_mut()) {
            f.sights.iter().zip(k.iter_mut()).for_each(|(s, k)| *k &= held[s.sticker]);
            let used = || f.sights.iter().zip(k.iter()).filter(|(_, k)| **k).map(|(s, _)| s);
            *active &= used().count() >= 3 && off_line_mm(used().map(|s| s.p)) >= MIN_OFF_LINE_MM;
            if *active {
                used().for_each(|s| seen[s.sticker] += 1);
            } else {
                k.fill(false);
            }
        }
        let loose: Vec<usize> = (0..held.len()).filter(|&s| held[s] && seen[s] < min_sightings).collect();
        if loose.is_empty() {
            return;
        }
        loose.into_iter().for_each(|s| held[s] = false);
    }
}

/// The middle of the largest group of points within `reach` of one of them, and how many they are.
fn where_most_agree(points: &[DVec3], reach: f64) -> Option<(DVec3, u32)> {
    let near = |p: DVec3| points.iter().filter(move |q| q.distance(p) <= reach);
    let middle = *points.iter().max_by_key(|p| near(**p).count())?;
    let n = near(middle).count();
    Some((near(middle).sum::<DVec3>() / n as f64, n as u32))
}

/// Solves stickers and frame poses together by damped Gauss-Newton with Huber weights, from
/// `start` (frame poses start at their own fit to it). Sightings of the stickers in `trusted`
/// (just joined, so their start is half the drift off) are neither weighted down nor judged in
/// the first rounds. Frames and stickers left with too few sightings are not solved for
/// ([`leave_out_loose`]); they follow the others.
fn solve(frames: &[Frame], start: &[DVec3], trusted: &HashSet<usize>, cfg: &PassRefineConfig) -> Option<Solution> {
    let mut poses = Vec::with_capacity(frames.len());
    for f in frames {
        let pairs: Vec<(DVec3, DVec3)> = f.sights.iter().map(|s| (s.p, start[s.sticker])).collect();
        poses.push(robust_fit(&pairs)?);
    }
    let mut sol = Solution {
        stickers: start.to_vec(),
        poses,
        kept: frames.iter().map(|f| vec![true; f.sights.len()]).collect(),
        limit_mm: f64::INFINITY,
        median_mm: 0.0,
        iterations: 0,
        converged: false,
    };
    let m = start.len();
    let n = 3 * m;
    let mut lambda = 1e-6;
    let mut huber = 0.0;
    let (mut active, mut held) = (vec![true; frames.len()], vec![true; m]);
    for round in 0..cfg.max_iterations {
        sol.iterations = round + 1;
        // Scale, outliers and weights from the current residuals.
        let settling = round < LIMIT_ROUNDS.len();
        let whitened = |sol: &Solution, f: usize, s: &Sight| {
            let r = sol.poses[f].apply(s.p) - sol.stickers[s.sticker];
            let along = r.dot(sol.poses[f].q * s.ray);
            (r.length_squared() + (s.along - 1.0) * along * along).max(0.0).sqrt()
        };
        if round < FREEZE_ROUND {
            let (mut plain, mut white) = (Vec::new(), Vec::new());
            for (i, f) in frames.iter().enumerate() {
                for s in &f.sights {
                    plain.push(sol.residual(i, s));
                    white.push(whitened(&sol, i, s));
                }
            }
            sol.median_mm = median(plain);
            huber = (1.5 * median(white)).max(1e-6);
            sol.limit_mm = (super::OUTLIER_MIN_MM as f64).max(super::OUTLIER_MEDIANS as f64 * sol.median_mm);
            let limit = sol.limit_mm * LIMIT_ROUNDS.get(round).copied().unwrap_or(1.0);
            for (i, f) in frames.iter().enumerate() {
                for (j, s) in f.sights.iter().enumerate() {
                    sol.kept[i][j] = (settling && trusted.contains(&s.sticker)) || sol.residual(i, s) <= limit;
                }
            }
            if round < LOOSE_STAY_ROUND {
                active.fill(true);
                held.fill(true);
            }
            leave_out_loose(frames, &mut sol.kept, &mut active, &mut held, cfg.min_sightings);
        }

        // Normal equations. The noise shape turns with its frame, so the residual that counts is
        // R^T r, and its derivative by a turn is -[X - t]x where a fixed W would give -[q]x: with
        // that the free overall turn gets a pull of its own and the solution never settles.
        let equations = |straight: bool| {
            let mut blocks: Vec<Block> = Vec::with_capacity(frames.len());
            let mut c = vec![DMat3::ZERO; m];
            let mut gi = vec![DVec3::ZERO; m];
            for (i, f) in frames.iter().enumerate() {
                let mut block = Block { a: [0.0; 36], g: [0.0; 6], b: Vec::with_capacity(f.sights.len()) };
                for (s, _) in f.sights.iter().zip(&sol.kept[i]).filter(|(_, k)| active[i] && **k) {
                    let e = whitened(&sol, i, s);
                    let inside = e <= huber || (settling && trusted.contains(&s.sticker));
                    let w = if inside { 1.0 } else { huber / e };
                    let ray = sol.poses[i].q * s.ray;
                    let arm = sol.stickers[s.sticker] - sol.poses[i].t;
                    let r = sol.poses[i].q * s.p - arm;
                    let mut wm = (DMat3::IDENTITY + outer(ray, ray) * (s.along - 1.0)) * w;
                    let wr = wm * r;
                    if !inside && straight {
                        // Beyond the Huber limit the cost is straight along the residual: (almost)
                        // no curvature that way. Leaving it in converges several times slower at the
                        // end; from a drifted start, taking it out makes the first steps go astray.
                        wm -= outer(wr, wr) * (0.95 / (w * e * e));
                    }
                    let x = skew(arm);
                    // J = [-[X - t]x | I], so J^T W = [[X - t]x W ; W].
                    let top = x * wm;
                    let gt = x * wr;
                    let aa = top * x.transpose();
                    for col in 0..3 {
                        for row in 0..3 {
                            block.a[row * 6 + col] += aa.col(col)[row];
                            block.a[row * 6 + col + 3] += top.col(col)[row];
                            block.a[(col + 3) * 6 + row] += top.col(col)[row];
                            block.a[(row + 3) * 6 + col + 3] += wm.col(col)[row];
                        }
                    }
                    for k in 0..3 {
                        block.g[k] += gt[k];
                        block.g[k + 3] += wr[k];
                    }
                    let b = std::array::from_fn(|col| {
                        let (t, w) = (top.col(col), wm.col(col));
                        [-t.x, -t.y, -t.z, -w.x, -w.y, -w.z]
                    });
                    block.b.push((s.sticker, b));
                    c[s.sticker] += wm;
                    gi[s.sticker] -= wr;
                }
                blocks.push(block);
            }
            (blocks, c, gi)
        };
        let (mut blocks, mut c, mut gi) = equations(!settling);
        let cost = |stickers: &[DVec3], poses: &[Rigid]| -> f64 {
            let mut sum = 0.0;
            for (i, f) in frames.iter().enumerate().filter(|(i, _)| active[*i]) {
                for (s, _) in f.sights.iter().zip(&sol.kept[i]).filter(|(_, k)| **k) {
                    let r = poses[i].apply(s.p) - stickers[s.sticker];
                    let along = r.dot(poses[i].q * s.ray);
                    let e = (r.length_squared() + (s.along - 1.0) * along * along).max(0.0).sqrt();
                    let free = settling && trusted.contains(&s.sticker);
                    sum += if e <= huber || free { e * e } else { huber * (2.0 * e - huber) };
                }
            }
            sum
        };
        let before = cost(&sol.stickers, &sol.poses);

        let mut step = None;
        for attempt in 0..10 {
            match attempt {
                0 => {}
                // Where a few sightings lie beyond the Huber limit that are needed to hold a frame or
                // a sticker, the step overshoots. With their curvature left in it leads downhill, and
                // the others need not wait for them as they would with more damping.
                1 if !settling => (blocks, c, gi) = equations(false),
                _ => lambda *= 10.0,
            }
            let mut s = vec![0.0; n * n];
            let mut rhs = vec![0.0; n];
            for i in 0..m {
                for col in 0..3 {
                    for row in 0..3 {
                        s[(3 * i + row) * n + 3 * i + col] = c[i].col(col)[row];
                    }
                    // A sticker without a kept sighting stays where it is.
                    let d = 3 * i + col;
                    s[d * n + d] = s[d * n + d] * (1.0 + lambda) + if c[i] == DMat3::ZERO { 1.0 } else { 0.0 };
                    rhs[d] = -gi[i][col];
                }
            }
            let mut factors: Vec<Option<[f64; 36]>> = Vec::with_capacity(blocks.len());
            for (block, on) in blocks.iter().zip(&active) {
                let mut a = block.a;
                for k in 0..6 {
                    a[k * 7] *= 1.0 + lambda;
                }
                if !*on || !cholesky(&mut a, 6) {
                    factors.push(None);
                    continue;
                }
                let mut ag = block.g;
                cholesky_solve(&a, 6, &mut ag);
                let solved: Vec<[[f64; 6]; 3]> = block
                    .b
                    .iter()
                    .map(|(_, b)| {
                        let mut y = *b;
                        y.iter_mut().for_each(|col| cholesky_solve(&a, 6, col));
                        y
                    })
                    .collect();
                for (x, (i, bi)) in block.b.iter().enumerate() {
                    for col in 0..3 {
                        rhs[3 * i + col] += dot6(&bi[col], &ag);
                    }
                    for (y, (j, _)) in solved.iter().zip(&block.b).take(x + 1) {
                        // Lower part only.
                        let (hi, lo, swap) = if i >= j { (*i, *j, false) } else { (*j, *i, true) };
                        for r in 0..3 {
                            for q in 0..3 {
                                let v = dot6(&bi[r], &y[q]);
                                let (row, col) = if swap { (q, r) } else { (r, q) };
                                s[(3 * hi + row) * n + 3 * lo + col] -= v;
                            }
                        }
                    }
                }
                factors.push(Some(a));
            }
            if !cholesky(&mut s, n) {
                continue;
            }
            cholesky_solve(&s, n, &mut rhs);
            let dx: Vec<DVec3> = rhs.chunks(3).map(|v| DVec3::new(v[0], v[1], v[2])).collect();
            let stickers: Vec<DVec3> = sol.stickers.iter().zip(&dx).map(|(p, d)| *p + *d).collect();
            let mut turn: f64 = 0.0;
            let mut poses = sol.poses.clone();
            for ((pose, block), a) in poses.iter_mut().zip(&blocks).zip(&factors) {
                let Some(a) = a else { continue };
                let mut d = block.g;
                for (i, b) in &block.b {
                    for col in 0..3 {
                        for k in 0..6 {
                            d[k] += b[col][k] * dx[*i][col];
                        }
                    }
                }
                cholesky_solve(a, 6, &mut d);
                let w = -DVec3::new(d[0], d[1], d[2]);
                turn = turn.max(w.length());
                *pose = Rigid { q: (DQuat::from_scaled_axis(w) * pose.q).normalize(), t: pose.t - DVec3::new(d[3], d[4], d[5]) };
            }
            let after = cost(&stickers, &poses);
            let moved = dx.iter().map(|d| d.length()).fold(0.0, f64::max);
            let tiny = moved < 1e-4 && turn < 1e-7;
            // At the minimum the cost no longer falls beyond rounding.
            if after <= before || (tiny && after <= before * (1.0 + 1e-9) + 1e-12) {
                lambda = (lambda * 0.1).max(1e-9);
                step = Some((stickers, poses, tiny));
                break;
            }
        }
        let Some((stickers, poses, tiny)) = step else { break };
        sol.stickers = stickers;
        sol.poses = poses;
        if !sol.is_finite() {
            return None;
        }
        // Frames and stickers that are not solved for follow the others.
        for (i, f) in frames.iter().enumerate().filter(|(i, _)| !active[*i]) {
            let pairs: Vec<(DVec3, DVec3)> = f.sights.iter().map(|s| (s.p, sol.stickers[s.sticker])).collect();
            sol.poses[i] = robust_fit(&pairs)?;
        }
        for i in (0..m).filter(|i| !held[*i]) {
            let at = sol.seen_at(frames, i);
            if !at.is_empty() {
                sol.stickers[i] = DVec3::from_array(std::array::from_fn(|k| median(at.iter().map(|p| p[k]).collect())));
            }
        }
        if tiny && !settling {
            sol.converged = true;
            break;
        }
    }
    let all: Vec<f64> = frames.iter().enumerate().flat_map(|(i, f)| f.sights.iter().map(move |s| (i, s))).map(|(i, s)| sol.residual(i, s)).collect();
    sol.median_mm = median(all);
    Some(sol)
}

/// How many groups of frames there are that share fewer than 3 stickers with each other.
fn separate_groups(sets: impl Iterator<Item = Vec<usize>>, stickers: usize) -> usize {
    let words = stickers.div_ceil(64);
    let mut left: Vec<Vec<u64>> = sets
        .map(|set| {
            let mut bits = vec![0u64; words];
            set.iter().for_each(|s| bits[s / 64] |= 1 << (s % 64));
            bits
        })
        .collect::<HashSet<_>>()
        .into_iter()
        .collect();
    left.sort_unstable();
    let shared = |a: &[u64], b: &[u64]| a.iter().zip(b).map(|(x, y)| (x & y).count_ones()).sum::<u32>();
    let mut groups = 0;
    // Grow a group until nothing joins it; what is left starts the next one. Merging into the
    // growing set first and starting over keeps the count independent of the order.
    while let Some(mut group) = left.pop() {
        loop {
            let before = left.len();
            left.retain(|s| {
                let joins = shared(&group, s) >= 3;
                if joins {
                    group.iter_mut().zip(s).for_each(|(g, s)| *g |= s);
                }
                !joins
            });
            if left.len() == before {
                break;
            }
        }
        groups += 1;
    }
    groups
}

// ----------------------------------------------------------------------------------- the pass

/// The frames as the solver takes them, each map entry counted as sticker `merged[entry]`. When
/// one frame saw both entries of a joined sticker, `better` picks the sighting that stays.
fn joined_frames(frames: &[Frame], merged: &[usize], better: impl Fn(usize, &Sight, &Sight) -> bool) -> Vec<Frame> {
    frames
        .iter()
        .enumerate()
        .map(|(i, f)| {
            let mut sights: Vec<Sight> = Vec::with_capacity(f.sights.len());
            for s in &f.sights {
                let s = Sight { sticker: merged[s.entry], ..*s };
                match sights.iter_mut().find(|o| o.sticker == s.sticker) {
                    Some(o) => {
                        if better(i, &s, o) {
                            *o = s;
                        }
                    }
                    None => sights.push(s),
                }
            }
            Frame { source: f.source, sights }
        })
        .collect()
}

/// Refines a finished pass: its final marker map and the sightings recorded while it was captured
/// (`MarkerTrackerConfig::record_observations`). Neither is changed. See the module docs for which
/// passes may be given.
pub fn refine_pass(map: &MarkerMap, recorded: &[FrameObservation], cfg: &PassRefineConfig) -> PassRefineOutcome {
    let mut report = PassRefineReport { stickers: map.len(), frames: recorded.len(), ..Default::default() };
    match refine(map, recorded, cfg, &mut report) {
        Ok(r) => PassRefineOutcome::Refined(Box::new(PassRefinement { report, ..r })),
        Err(reason) => PassRefineOutcome::Unchanged { reason, report },
    }
}

fn refine(map: &MarkerMap, recorded: &[FrameObservation], cfg: &PassRefineConfig, report: &mut PassRefineReport) -> Result<PassRefinement, UnchangedReason> {
    // --- What takes part: sightings of entries still in the map, seen often enough.
    let in_map: HashSet<u32> = map.markers.iter().filter(|m| m.pos().is_finite()).map(|m| m.id).collect();
    let usable = |id: &u32, p: &Vec3| in_map.contains(id) && p.is_finite();
    let mut seen: HashMap<u32, u32> = HashMap::new();
    for (id, _) in recorded.iter().flat_map(|f| &f.markers).filter(|(id, p)| usable(id, p)) {
        *seen.entry(*id).or_default() += 1;
    }
    let entries: Vec<(u32, DVec3)> =
        map.markers.iter().filter(|m| seen.get(&m.id).is_some_and(|n| *n >= cfg.min_sightings)).map(|m| (m.id, m.pos().as_dvec3())).collect();
    let entry_of: HashMap<u32, usize> = entries.iter().enumerate().map(|(i, (id, _))| (*id, i)).collect();
    let old: Vec<DVec3> = entries.iter().map(|e| e.1).collect();
    report.stickers_used = entries.len();
    if entries.len() < cfg.min_stickers {
        return Err(UnchangedReason::TooFewStickers { found: entries.len(), needed: cfg.min_stickers });
    }
    let mut frames: Vec<Frame> = Vec::with_capacity(recorded.len());
    for (source, f) in recorded.iter().enumerate() {
        let mut sights: Vec<Sight> = Vec::with_capacity(f.markers.len());
        for (id, p) in f.markers.iter().filter(|(id, p)| usable(id, p)) {
            let Some(&entry) = entry_of.get(id) else { continue };
            if sights.iter().any(|s| s.entry == entry) {
                continue;
            }
            let p = p.as_dvec3();
            // S^-1 = I + (along - 1) n n^T.
            let along = cfg.baseline_mm.map_or(1.0, |b| (b / p.y.abs().max(1.0)).powi(2).min(1.0));
            sights.push(Sight { sticker: entry, entry, p, ray: p.normalize_or_zero(), along });
        }
        if sights.len() >= 3 && off_line_mm(sights.iter().map(|s| s.p)) >= MIN_OFF_LINE_MM {
            frames.push(Frame { source, sights });
        }
    }
    report.frames_used = frames.len();
    report.sightings = frames.iter().map(|f| f.sights.len()).sum();
    if off_line_mm(old.iter().copied()) < MIN_OFF_LINE_MM {
        return Err(UnchangedReason::StickersOnALine);
    }
    if frames.len() < MIN_FRAMES {
        return Err(UnchangedReason::TooFewFrames { found: frames.len(), needed: MIN_FRAMES });
    }
    let groups = separate_groups(frames.iter().map(|f| f.sights.iter().map(|s| s.sticker).collect()), entries.len());
    if groups > 1 {
        return Err(UnchangedReason::SeparateGroups { groups });
    }

    // --- Solve, and join entries that are the same sticker.
    let none = HashSet::new();
    let mut merged: Vec<usize> = (0..entries.len()).collect();
    let mut current = frames.clone();
    let mut sol = solve(&current, &old, &none, cfg).ok_or(UnchangedReason::NoSolution)?;
    let mut joined: Vec<(u32, u32)> = Vec::new();
    let mut tried: HashSet<(usize, usize)> = HashSet::new();
    while let Some((a, b)) = next_pair(&current, &sol, &merged, &tried, cfg) {
        // The entry seen more often stays (the older one of two alike).
        let count = |e: usize| current.iter().flat_map(|f| &f.sights).filter(|s| s.sticker == e).count();
        let (na, nb) = (count(a), count(b));
        let (keep, drop) = if nb > na { (b, a) } else { (a, b) };
        let trial: Vec<usize> = merged.iter().map(|&s| if s == drop { keep } else { s }).collect();
        let mut start = sol.stickers.clone();
        start[keep] = (sol.stickers[a] * na as f64 + sol.stickers[b] * nb as f64) / (na + nb).max(1) as f64;
        let next = joined_frames(&frames, &trial, |i, s, o| {
            let off = |x: &Sight| sol.poses[i].apply(x.p).distance(start[keep]);
            off(s) < off(o)
        });
        let trusted = joined_stickers(&trial);
        let ok = solve(&next, &start, &trusted, cfg).filter(|t| t.converged && t.is_finite() && join_holds(&next, &merged, (a, b), t, &sol));
        match ok {
            Some(t) => {
                log::debug!("pass refinement: entries {} and {} are one sticker", entries[keep].0, entries[drop].0);
                joined.push((entries[keep].0, entries[drop].0));
                (merged, current, sol) = (trial, next, t);
                // Positions moved: pairs refused before may fit now.
                tried.clear();
            }
            None => {
                tried.insert((a, b));
            }
        }
    }
    report.joined = joined.len();
    report.iterations = sol.iterations;
    report.residual_mm = sol.median_mm;
    report.sightings = current.iter().map(|f| f.sights.len()).sum();
    report.outliers = sol.kept.iter().flatten().filter(|k| !**k).count();

    // --- Refuse what does not hold together.
    if !sol.is_finite() {
        return Err(UnchangedReason::NoSolution);
    }
    let share = report.outliers as f64 / report.sightings.max(1) as f64;
    if share > cfg.max_outlier_share {
        return Err(UnchangedReason::TooManyOutliers { share });
    }
    if !sol.converged {
        return Err(UnchangedReason::NoSolution);
    }
    let kept_sets = current.iter().zip(&sol.kept).map(|(f, k)| f.sights.iter().zip(k).filter(|(_, k)| **k).map(|(s, _)| s.sticker).collect::<Vec<_>>());
    let groups = separate_groups(kept_sets.filter(|s| s.len() >= 3), entries.len());
    if groups > 1 {
        return Err(UnchangedReason::SeparateGroups { groups });
    }

    // --- Back into the pass's frame: new stickers onto the old ones, weighted by sightings.
    let counts = sol.counts(&current);
    let mut weight = vec![0.0f64; entries.len()];
    for (f, k) in current.iter().zip(&sol.kept) {
        for (s, _) in f.sights.iter().zip(k).filter(|(_, k)| **k) {
            weight[s.entry] += 1.0;
        }
    }
    let held = |e: usize| counts[merged[e]] >= cfg.min_sightings;
    let pairs: Vec<(DVec3, DVec3, f64)> = (0..entries.len()).filter(|&e| held(e) && weight[e] > 0.0).map(|e| (sol.stickers[merged[e]], old[e], weight[e])).collect();
    let anchor = rigid_fit(&pairs).ok_or(UnchangedReason::NoSolution)?;
    let stickers: Vec<DVec3> = sol.stickers.iter().map(|p| anchor.apply(*p)).collect();
    let (mut sq, mut total) = (0.0, 0.0);
    for (from, to, w) in &pairs {
        let d = anchor.apply(*from).distance(*to);
        report.max_sticker_shift_mm = report.max_sticker_shift_mm.max(d);
        sq += w * d * d;
        total += w;
    }
    report.rms_sticker_shift_mm = (sq / f64::max(total, 1.0)).sqrt();
    if report.max_sticker_shift_mm > cfg.max_sticker_shift_mm {
        return Err(UnchangedReason::StickerMovedTooFar { mm: report.max_sticker_shift_mm });
    }

    // --- Is it better? Judged on frames the solution did not see.
    let long = current.len().div_ceil(HOLDOUT_LONG_BLOCKS).max(HOLDOUT_BLOCK);
    let (near, far) = std::thread::scope(|s| {
        let far = s.spawn(|| holdout(&current, &old, &merged, long, cfg));
        (holdout(&current, &old, &merged, HOLDOUT_BLOCK, cfg), far.join().ok().flatten())
    });
    let ([near, near_all], [far, far_all]) = near.zip(far).ok_or(UnchangedReason::NoSolution)?;
    (report.holdout, report.holdout_long, report.with_left_out) = (near, far, [near_all, far_all]);
    // Two checks, and the second can only refuse: what the first refuses stays refused, however the
    // stickers that were left out change its limits.
    if !(is_better(&near, &far, !joined.is_empty(), cfg) && is_better(&near_all, &far_all, !joined.is_empty(), cfg)) {
        return Err(UnchangedReason::NothingToImprove);
    }

    // --- Corrections and the refined map.
    let mut corrections = Vec::with_capacity(current.len());
    let mut by_source: HashMap<usize, Rigid> = HashMap::new();
    for ((f, pose), kept) in current.iter().zip(&sol.poses).zip(&sol.kept) {
        let used: Vec<DVec3> = f.sights.iter().zip(kept).filter(|(_, k)| **k).map(|(s, _)| s.p).collect();
        if used.len() < 3 || off_line_mm(used.iter().copied()) < MIN_OFF_LINE_MM {
            continue;
        }
        let was = &recorded[f.source];
        let c = anchor.after(pose).after(&Rigid::of(&was.pose).inverse());
        by_source.insert(f.source, c);
        corrections.push(FrameCorrection { frame_index: was.frame_index, correction: c.transform(), stickers: used.len() });
    }
    // A pass that was refined before.
    let centre = old.iter().sum::<DVec3>() / old.len() as f64;
    let reach = old.iter().map(|p| p.distance(centre)).fold(0.0, f64::max);
    let moves = |c: &Rigid| {
        let (deg, mm) = c.apart(&Rigid::IDENTITY, centre);
        mm + deg.to_radians() * reach
    };
    if joined.is_empty() && cfg.min_holdout_gain != f64::NEG_INFINITY && by_source.values().all(|c| moves(c) < LEAST_CHANGE_MM) {
        return Err(UnchangedReason::NothingToImprove);
    }
    let mut refined = map.clone();
    for &(keep, drop) in &joined {
        refined.join(keep, drop);
    }
    for m in &mut refined.markers {
        if let Some(&e) = entry_of.get(&m.id).filter(|e| held(**e)) {
            m.position = stickers[merged[e]].as_vec3().to_array();
            continue;
        }
        // Not solved for: moved along with the frames that saw it.
        let p = m.pos().as_dvec3();
        let moved: Vec<DVec3> = recorded
            .iter()
            .enumerate()
            .filter(|(_, f)| f.markers.iter().any(|(id, _)| *id == m.id))
            .filter_map(|(i, _)| by_source.get(&i).map(|c| c.apply(p)))
            .collect();
        if moved.is_empty() {
            report.stickers_left += 1;
        } else {
            m.position = (moved.iter().sum::<DVec3>() / moved.len() as f64).as_vec3().to_array();
        }
    }
    let used: Vec<DVec3> = (0..entries.len()).filter(|&e| merged[e] == e && held(e)).map(|e| stickers[e]).collect();
    let centre = (used.iter().sum::<DVec3>() / used.len().max(1) as f64).as_vec3();
    Ok(PassRefinement { map: refined, corrections, joined, centre, report: PassRefineReport::default() })
}

/// Stickers that stand for more than one map entry.
fn joined_stickers(merged: &[usize]) -> HashSet<usize> {
    merged.iter().enumerate().filter(|(e, s)| e != *s).map(|(_, s)| *s).collect()
}

/// The closest two stickers that may be one: within the radius, not tried yet, and never seen
/// side by side in one frame.
fn next_pair(frames: &[Frame], sol: &Solution, merged: &[usize], tried: &HashSet<(usize, usize)>, cfg: &PassRefineConfig) -> Option<(usize, usize)> {
    let live: Vec<usize> = (0..merged.len()).filter(|&e| merged[e] == e).collect();
    let mut near: Vec<(f64, usize, usize)> = Vec::new();
    for (i, &a) in live.iter().enumerate() {
        for &b in &live[i + 1..] {
            let d = sol.stickers[a].distance(sol.stickers[b]);
            if d <= cfg.join_radius_mm && !tried.contains(&(a, b)) {
                near.push((d, a, b));
            }
        }
    }
    near.sort_by(|x, y| x.0.total_cmp(&y.0));
    near.into_iter().map(|(_, a, b)| (a, b)).find(|&(a, b)| !seen_side_by_side(frames, a, b))
}

fn seen_side_by_side(frames: &[Frame], a: usize, b: usize) -> bool {
    frames.iter().any(|f| {
        let at = |x: usize| f.sights.iter().find(|s| s.sticker == x).map(|s| s.p);
        at(a).zip(at(b)).is_some_and(|(p, q)| p.distance(q) > TWO_STICKERS_MM as f64)
    })
}

/// Whether joining `pair` explains what was seen: at least 90 % of the sightings of both within
/// the outlier limit, and the fit as a whole no worse.
fn join_holds(frames: &[Frame], merged_before: &[usize], pair: (usize, usize), after: &Solution, before: &Solution) -> bool {
    let both = [pair.0, pair.1].iter().all(|&old| {
        let (mut n, mut fits) = (0usize, 0usize);
        for (i, f) in frames.iter().enumerate() {
            for s in f.sights.iter().filter(|s| merged_before[s.entry] == old) {
                n += 1;
                fits += usize::from(after.residual(i, s) <= after.limit_mm);
            }
        }
        fits * 10 >= n * 9
    });
    both && after.median_mm <= before.median_mm * 1.05 + 1e-6
}

/// Distances of hidden sightings, the columns of [`Holdout`].
#[derive(Clone, Default)]
struct Hidden {
    before: Vec<f64>,
    reweighted: Vec<f64>,
    after: Vec<f64>,
}

impl Hidden {
    /// Hides the stickers of frame `f` in turns and predicts them with the positions `old` (per map
    /// entry) and `new` (per sticker), from those the solution saw often enough (`counts`).
    fn judge(&mut self, f: &Frame, old: &[DVec3], new: &[DVec3], counts: &[u32], min_sightings: u32) {
        let sights: Vec<&Sight> = f.sights.iter().filter(|s| counts[s.sticker] >= min_sightings).collect();
        // Three must be left to place the frame by.
        if sights.len() < 4 {
            return;
        }
        let parts = sights.len().min(HOLDOUT_PARTS);
        for part in 0..parts {
            let (hidden, seen): (Vec<_>, Vec<_>) = sights.iter().enumerate().partition(|(i, _)| i % parts == part);
            let (hidden, seen): (Vec<&Sight>, Vec<&Sight>) = (hidden.into_iter().map(|(_, s)| *s).collect(), seen.into_iter().map(|(_, s)| *s).collect());
            if off_line_mm(seen.iter().map(|s| s.p)) < MIN_OFF_LINE_MM {
                continue;
            }
            let on_old: Vec<(DVec3, DVec3)> = seen.iter().map(|s| (s.p, old[s.entry])).collect();
            let on_old_weighted: Vec<(&Sight, DVec3)> = seen.iter().map(|s| (*s, old[s.entry])).collect();
            let on_new: Vec<(&Sight, DVec3)> = seen.iter().map(|s| (*s, new[s.sticker])).collect();
            let (Some(was), Some(same), Some(now)) = (robust_fit(&on_old), weighted_fit(&on_old_weighted), weighted_fit(&on_new)) else { continue };
            let across = |pose: &Rigid, s: &Sight, x: DVec3| (s.p - pose.q.inverse() * (x - pose.t)).reject_from_normalized(s.ray).length();
            self.before.extend(hidden.iter().map(|s| across(&was, s, old[s.entry])));
            self.reweighted.extend(hidden.iter().map(|s| across(&same, s, old[s.entry])));
            self.after.extend(hidden.iter().map(|s| across(&now, s, new[s.sticker])));
        }
    }

    fn and(mut self, other: Self) -> Self {
        self.before.extend(other.before);
        self.reweighted.extend(other.reweighted);
        self.after.extend(other.after);
        self
    }

    fn summary(self) -> Holdout {
        Holdout {
            sightings: self.before.len(),
            median_before: median(self.before.clone()),
            median_after: median(self.after.clone()),
            p95_before: percentile(self.before, 95),
            p95_after: percentile(self.after, 95),
            median_reweighted: median(self.reweighted.clone()),
            p95_reweighted: percentile(self.reweighted, 95),
        }
    }
}

/// Solves on half of the frames (every other `block` of them) and predicts hidden stickers in the
/// frames of the other half with the old and with the new positions; then the other way round
/// (see [`Holdout`]). `None` if a half has no solution.
///
/// First with the stickers of the solution. Then once more with those it left out judged as well,
/// at the place where most of their sightings agree: otherwise leaving out what fits badly would
/// look like a gain.
fn holdout(frames: &[Frame], old: &[DVec3], merged: &[usize], block: usize, cfg: &PassRefineConfig) -> Option<[Holdout; 2]> {
    let trusted = joined_stickers(merged);
    let mut start = old.to_vec();
    for &s in &trusted {
        let same: Vec<DVec3> = merged.iter().enumerate().filter(|(_, m)| **m == s).map(|(e, _)| old[e]).collect();
        start[s] = same.iter().sum::<DVec3>() / same.len() as f64;
    }
    // `None`: no solution; empty: this half cannot judge.
    let judge = |half: usize| -> Option<[Hidden; 2]> {
        let [mut own, mut all] = [Hidden::default(), Hidden::default()];
        let (train, test): (Vec<(usize, &Frame)>, Vec<(usize, &Frame)>) = frames.iter().enumerate().partition(|(i, _)| i / block % 2 == half);
        let train: Vec<Frame> = train.into_iter().map(|(_, f)| f.clone()).collect();
        // Parts that hang together only through the left-out frames have no common solution.
        if train.is_empty() || separate_groups(train.iter().map(|f| f.sights.iter().map(|s| s.sticker).collect()), old.len()) > 1 {
            return Some([own, all]);
        }
        let sol = solve(&train, &start, &trusted, cfg)?;
        if !sol.is_finite() {
            return None;
        }
        let counts = sol.counts(&train);
        let (mut stickers_all, mut counts_all) = (sol.stickers.clone(), counts.clone());
        for i in (0..counts.len()).filter(|i| counts[*i] == 0) {
            if let Some(best) = where_most_agree(&sol.seen_at(&train, i), sol.limit_mm) {
                (stickers_all[i], counts_all[i]) = best;
            }
        }
        let stride = test.len().div_ceil(HOLDOUT_FRAMES).max(1);
        for (_, f) in test.into_iter().step_by(stride) {
            own.judge(f, old, &sol.stickers, &counts, cfg.min_sightings);
            if counts_all != counts {
                all.judge(f, old, &stickers_all, &counts_all, cfg.min_sightings);
            }
        }
        if counts_all == counts {
            all = own.clone();
        }
        Some([own, all])
    };
    let (first, second) = std::thread::scope(|s| {
        let other = s.spawn(|| judge(1));
        (judge(0), other.join().ok().flatten())
    });
    let ([own, all], [more_own, more_all]) = (first?, second?);
    Some([own.and(more_own).summary(), all.and(more_all).summary()])
}

/// Whether the solution is shown to be better: it predicts hidden stickers clearly better than the
/// pass's own map does as the tracker uses it, both a few frames and a quarter of the pass away from
/// the frames it was solved on, and its stickers are not clearly worse than the map's when both are
/// used with the same weights (else the weights alone could make up for worse stickers).
fn is_better(near: &Holdout, long: &Holdout, joined: bool, cfg: &PassRefineConfig) -> bool {
    if cfg.min_holdout_gain == f64::NEG_INFINITY {
        return true;
    }
    let kept = |was: f64, now: f64| now <= was * (1.0 + HOLDOUT_WORSE) + HOLDOUT_LEAST_MM;
    let falls = |was: f64, now: f64, share: f64| was - now >= (was * share).max(HOLDOUT_LEAST_MM);
    let gains = |h: &Holdout| {
        h.sightings > 0
            && kept(h.median_before, h.median_after)
            && kept(h.p95_before, h.p95_after)
            && (joined || falls(h.median_before, h.median_after, cfg.min_holdout_gain) || falls(h.p95_before, h.p95_after, HOLDOUT_P95_GAIN))
    };
    let no_clear_loss = |was: f64, now: f64, share: f64| now <= was * (1.0 + share) + HOLDOUT_LEAST_MM;
    gains(near)
        && gains(long)
        && no_clear_loss(near.median_reweighted, near.median_after, HOLDOUT_STICKER_LOSS)
        && no_clear_loss(near.p95_reweighted, near.p95_after, HOLDOUT_P95_GAIN)
}

// ------------------------------------------------------------------------------ over the pass

/// The corrections of a refined pass over time.
#[derive(Debug, Clone)]
pub struct PoseCorrections {
    /// Rising in time.
    solved: Vec<(f64, Rigid)>,
    /// The frames of `solved`.
    own: HashSet<u64>,
    centre: DVec3,
    /// Solved frames without a time stamp, and frames with three stickers that disagreed with
    /// their neighbours: both are treated like frames without a record.
    pub untimed: usize,
    pub disagreeing: usize,
}

/// How an instant's correction was found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Found {
    Between { long_gap: bool },
    /// The neighbours disagree: the nearer one's.
    Jump { long_gap: bool },
    /// Before the first or after the last solved frame: the nearest one's.
    End,
}

/// What [`PoseCorrections::apply`] did to the stored frames.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AppliedReport {
    pub frames: usize,
    /// Frames without a solution of their own, moved like the frames around them. The other counts
    /// but `far` and `long_gaps` are about the rest.
    pub borrowed: usize,
    /// Of `borrowed`: no solved frame within a second. The least certain ones.
    pub far: usize,
    /// Between two solved frames that agree.
    pub between: usize,
    /// Between two that disagree (not blended).
    pub jumps: usize,
    /// Before the first or after the last solved frame.
    pub ends: usize,
    /// Of all: the solved frames before and after are more than 400 ms apart.
    pub long_gaps: usize,
    /// How far the frames' surface moved (at each frame's centroid), mm.
    pub median_shift_mm: f64,
    pub max_shift_mm: f64,
}

impl PoseCorrections {
    /// `time_of` gives the time stamp of a recorded frame, ms.
    pub fn new(refinement: &PassRefinement, time_of: impl Fn(u64) -> Option<f64>) -> Self {
        let centre = refinement.centre.as_dvec3();
        let mut all: Vec<(f64, Rigid, usize, u64)> = refinement
            .corrections
            .iter()
            .filter_map(|c| time_of(c.frame_index).filter(|t| t.is_finite()).map(|t| (t, Rigid::of(&c.correction), c.stickers, c.frame_index)))
            .collect();
        let untimed = refinement.corrections.len() - all.len();
        all.sort_by(|a, b| a.0.total_cmp(&b.0));
        let of = |frames: &[(f64, Rigid, usize, u64)], disagreeing| Self { solved: frames.iter().map(|c| (c.0, c.1)).collect(), own: frames.iter().map(|c| c.3).collect(), centre, untimed, disagreeing };
        let firm: Vec<_> = all.iter().filter(|c| c.2 >= 4).copied().collect();
        if firm.is_empty() {
            return of(&all, 0);
        }
        let firm = of(&firm, 0);
        let agrees = |(t, c, n, _): &(f64, Rigid, usize, u64)| {
            let (deg, mm) = c.apart(&firm.find(*t).0, centre);
            *n >= 4 || (deg <= WEAK_DEG && mm <= WEAK_MM)
        };
        let kept: Vec<_> = all.iter().filter(|c| agrees(c)).copied().collect();
        of(&kept, all.len() - kept.len())
    }

    /// World-side correction for something measured at `time_ms`: `new pose = correction * pose`.
    /// Between two solved frames it is interpolated (not across a jump); outside them it is the
    /// nearest one's.
    pub fn correction_at(&self, time_ms: f64) -> Transform {
        self.find(time_ms).0.transform()
    }

    fn find(&self, time_ms: f64) -> (Rigid, Found) {
        let after = self.solved.partition_point(|(t, _)| *t <= time_ms);
        let (Some(a), Some(b)) = (after.checked_sub(1).map(|i| &self.solved[i]), self.solved.get(after)) else {
            let nearest = if after == 0 { self.solved.first() } else { self.solved.last() };
            let exact = nearest.is_some_and(|(t, _)| *t == time_ms);
            let found = if exact { Found::Between { long_gap: false } } else { Found::End };
            return (nearest.map_or(Rigid::IDENTITY, |(_, c)| *c), found);
        };
        let gap = b.0 - a.0;
        let k = (time_ms - a.0) / gap;
        let long_gap = gap > LONG_GAP_MS && time_ms > a.0;
        if time_ms == a.0 {
            return (a.1, Found::Between { long_gap });
        }
        let (deg, mm) = a.1.apart(&b.1, self.centre);
        if deg > JUMP_DEG || mm > JUMP_MM {
            return (if k <= 0.5 { a.1 } else { b.1 }, Found::Jump { long_gap });
        }
        (a.1.blend(&b.1, k), Found::Between { long_gap })
    }

    /// For a frame without a solution of its own: the middle value of the corrections around it. A
    /// solved frame's correction holds the drift of the map, which this frame shares, and takes back
    /// that frame's own small error, which it does not. The middle of many keeps the drift only.
    ///
    /// Also returns how far away in time the nearest solved frame is, and whether the solved frames
    /// before and after are far apart.
    fn around(&self, time_ms: f64) -> (Rigid, f64, bool) {
        let next = self.solved.partition_point(|(t, _)| *t <= time_ms);
        let nearest = self.solved[next.saturating_sub(1)..].iter().take(2).map(|(t, _)| (t - time_ms).abs()).fold(f64::INFINITY, f64::min);
        let (mut a, mut b) = (next, next);
        while b - a < BORROWED_FROM && b - a < self.solved.len() {
            let before = a.checked_sub(1).map_or(f64::INFINITY, |i| time_ms - self.solved[i].0);
            let after = self.solved.get(b).map_or(f64::INFINITY, |s| s.0 - time_ms);
            if before <= after {
                a -= 1;
            } else {
                b += 1;
            }
        }
        if (b - a) % 2 == 0 && b > a {
            // The farther end goes.
            if time_ms - self.solved[a].0 > self.solved[b - 1].0 - time_ms {
                a += 1;
            } else {
                b -= 1;
            }
        }
        let long_gap = next > 0 && self.solved.get(next).is_some_and(|s| s.0 - self.solved[next - 1].0 > LONG_GAP_MS);
        if a == b {
            return (Rigid::IDENTITY, nearest, long_gap);
        }
        let steps: Vec<[f64; 6]> = self.solved[a..b].iter().map(|(_, c)| c.steps(self.centre)).collect();
        (Rigid::of_steps(std::array::from_fn(|i| median(steps.iter().map(|s| s[i]).collect())), self.centre), nearest, long_gap)
    }

    /// The pass's stored frames with corrected poses, everything else as it was. `stored` holds
    /// their frame numbers and `times_ms` the instant each one's surface was measured (for depth
    /// over USB later than its infrared pair), both one per frame in the same order; otherwise
    /// nothing is returned. Rebuild with `Tracker::from_keyframes(tracker.config.clone(), keyframes)`.
    pub fn apply(&self, keyframes: &[Keyframe], stored: &[u64], times_ms: &[f64]) -> Option<(Vec<Keyframe>, AppliedReport)> {
        if keyframes.len() != times_ms.len() || keyframes.len() != stored.len() || times_ms.iter().any(|t| !t.is_finite()) {
            return None;
        }
        let mut report = AppliedReport { frames: keyframes.len(), ..Default::default() };
        let mut shifts = Vec::with_capacity(keyframes.len());
        let out = keyframes
            .iter()
            .zip(stored.iter().zip(times_ms))
            .map(|(k, (id, &t))| {
                let c = if self.own.contains(id) {
                    let (c, found) = self.find(t);
                    match found {
                        Found::Between { long_gap } => (report.between, report.long_gaps) = (report.between + 1, report.long_gaps + usize::from(long_gap)),
                        Found::Jump { long_gap } => (report.jumps, report.long_gaps) = (report.jumps + 1, report.long_gaps + usize::from(long_gap)),
                        Found::End => report.ends += 1,
                    }
                    c
                } else {
                    let (c, nearest, long_gap) = self.around(t);
                    report.borrowed += 1;
                    report.far += usize::from(nearest > FAR_MS);
                    report.long_gaps += usize::from(long_gap);
                    c
                };
                let was = Rigid::of(&k.pose);
                let surface = was.apply(k.centroid().as_dvec3());
                shifts.push(surface.distance(c.apply(surface)));
                let mut k = k.clone();
                k.pose = c.after(&was).transform();
                k
            })
            .collect();
        report.max_shift_mm = shifts.iter().copied().fold(0.0, f64::max);
        report.median_shift_mm = median(shifts);
        Some((out, report))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detect::tests::Lcg;
    use crate::map::MarkerTag;
    use glam::{Mat3, Quat};

    /// A made-up pass: true stickers and poses, the map and the sightings a tracker would leave.
    struct Pass {
        stickers: Vec<Vec3>,
        map: MarkerMap,
        frames: Vec<FrameObservation>,
        rng: Lcg,
    }

    fn noise(rng: &mut Lcg, mm: f32) -> Vec3 {
        // Sum of three uniform values: near enough to normal, standard deviation `mm`.
        let mut one = || (0..3).map(|_| rng.next_f32() - 0.5).sum::<f32>() * 2.0 * mm;
        Vec3::new(one(), one(), one())
    }

    /// Stickers around a part, about 100 mm from its middle.
    fn ring(n: usize) -> Vec<Vec3> {
        let mut rng = Lcg(11);
        (0..n)
            .map(|i| {
                let a = (i as f32 + 0.5 * rng.next_f32()) / n as f32 * std::f32::consts::TAU;
                let r = 85.0 + 25.0 * rng.next_f32();
                Vec3::new(r * a.cos(), r * a.sin(), 20.0 * rng.next_f32())
            })
            .collect()
    }

    /// World <- sensor of a scanner 330 mm from the middle at `angle`, 40 degrees up.
    fn view(angle: f32) -> Transform {
        let (s, c) = angle.sin_cos();
        let eye = Vec3::new(c * 253.0, s * 253.0, 212.0);
        let forward = -eye.normalize();
        let right = forward.cross(Vec3::Z).normalize();
        Transform::from_rotation_translation(Quat::from_mat3(&Mat3::from_cols(right, forward, right.cross(forward))), eye)
    }

    /// Stickers on the scanner's side of the ring.
    fn visible(p: Vec3, angle: f32) -> bool {
        (Quat::from_rotation_z(-angle) * p).normalize().x > 0.35
    }

    /// `turns` around the ring in `frames` frames, 0.05 mm noise. The map drifts: a sticker
    /// at angle a (from the start) is `drift(a)` off, and each frame's pose was fitted to it.
    fn circle(stickers: Vec<Vec3>, frames: usize, turns: f32, drift: impl Fn(Vec3, f32) -> Vec3) -> Pass {
        let mut rng = Lcg(5);
        let mut map = MarkerMap::new();
        for p in &stickers {
            map.add(drift(*p, p.y.atan2(p.x).rem_euclid(std::f32::consts::TAU)), 6.0);
        }
        let mut out = Vec::new();
        for f in 0..frames {
            let angle = turns * std::f32::consts::TAU * f as f32 / frames as f32;
            let truth = view(angle);
            let to_sensor = truth.inverse();
            let markers: Vec<(u32, Vec3)> = stickers
                .iter()
                .enumerate()
                .filter(|(_, p)| visible(**p, angle))
                .map(|(i, p)| (i as u32, to_sensor.transform_point3(*p) + noise(&mut rng, 0.05)))
                .collect();
            out.push(FrameObservation { frame_index: f as u64 + 1, pose: truth, markers });
        }
        let mut pass = Pass { stickers, map, frames: out, rng };
        pass.track();
        pass
    }

    impl Pass {
        /// Poses as the tracker had them: each frame fitted to the drifted map.
        fn track(&mut self) {
            for f in &mut self.frames {
                let pairs: Vec<(DVec3, DVec3)> =
                    f.markers.iter().filter_map(|(id, p)| self.map.get(*id).map(|m| (p.as_dvec3(), m.pos().as_dvec3()))).collect();
                if let Some(fit) = robust_fit(&pairs) {
                    f.pose = fit.transform();
                }
            }
            for i in 0..self.map.markers.len() {
                let id = self.map.markers[i].id;
                self.map.markers[i].observations = self.frames.iter().filter(|f| f.markers.iter().any(|m| m.0 == id)).count() as u32;
            }
        }

        /// RMS and worst distance of the first map entries (ids = sticker numbers) to the truth.
        fn error(&self, map: &MarkerMap) -> (f64, f64) {
            let pairs: Vec<(DVec3, DVec3, f64)> =
                map.markers.iter().filter_map(|m| self.stickers.get(m.id as usize).map(|t| (m.pos().as_dvec3(), t.as_dvec3(), 1.0))).collect();
            let fit = rigid_fit(&pairs).unwrap();
            let d: Vec<f64> = pairs.iter().map(|(a, b, _)| fit.apply(*a).distance(*b)).collect();
            ((d.iter().map(|x| x * x).sum::<f64>() / d.len() as f64).sqrt(), d.iter().copied().fold(0.0, f64::max))
        }

        fn refine(&self) -> PassRefineOutcome {
            refine_pass(&self.map, &self.frames, &PassRefineConfig::default())
        }
    }

    /// The map leans and slides away as the scanner goes round: about 3 mm after a full circle.
    fn drifting(p: Vec3, a: f32) -> Vec3 {
        let k = a / std::f32::consts::TAU;
        Quat::from_rotation_x(0.012 * k) * Quat::from_rotation_z(0.018 * k) * p + Vec3::new(1.0, -0.8, 1.5) * k
    }

    fn refined(o: PassRefineOutcome) -> PassRefinement {
        match o {
            PassRefineOutcome::Refined(r) => *r,
            PassRefineOutcome::Unchanged { reason, report } => panic!("unchanged: {reason} {report:?}"),
        }
    }

    fn reason(o: PassRefineOutcome) -> UnchangedReason {
        match o {
            PassRefineOutcome::Refined(r) => panic!("refined: {:?}", r.report),
            PassRefineOutcome::Unchanged { reason, .. } => reason,
        }
    }

    #[test]
    fn a_drifted_circle_is_straightened() {
        let pass = circle(ring(20), 400, 1.1, drifting);
        let before = pass.error(&pass.map);
        let untouched = (pass.map.clone(), pass.frames.clone());
        let r = refined(pass.refine());
        assert_eq!((&pass.map, &pass.frames), (&untouched.0, &untouched.1));
        let after = pass.error(&r.map);
        // The older refinement on the same input.
        let (mut map, mut frames) = (pass.map.clone(), pass.frames.clone());
        let old = super::super::refine_map(&mut map, &mut frames, 2, 50);
        let old_error = pass.error(&map);
        println!("sticker error RMS / worst: drifted {before:.3?}, refine_map {old_error:.3?} ({} rounds), refine_pass {after:.3?} mm", old.iterations);
        println!("{:?}", r.report);
        assert!(before.0 > 0.4, "the input is drifted: {before:?}");
        assert!(after.0 < 0.15 && after.1 < 0.3, "{after:?}");
        assert!(old_error.0 > 2.0 * after.0, "refine_map stops early: {old_error:?} against {after:?}");
        assert!(r.report.max_sticker_shift_mm > 0.5);
    }

    /// 0.13 mm is what a 118 mm stereo pair adds at this distance.
    fn noise_along_the_ray(pass: &mut Pass, mm: f32) {
        let mut rng = Lcg(31);
        for m in pass.frames.iter_mut().flat_map(|f| &mut f.markers) {
            m.1 += m.1.normalize() * noise(&mut rng, mm).x;
        }
    }

    #[test]
    fn noise_along_the_viewing_ray_costs_less_with_its_weights() {
        let mut pass = circle(ring(20), 200, 1.1, drifting);
        noise_along_the_ray(&mut pass, 0.13);
        pass.track();
        let turn_error = |baseline_mm: Option<f64>| {
            let r = refined(refine_pass(&pass.map, &pass.frames, &PassRefineConfig { baseline_mm, min_holdout_gain: f64::NEG_INFINITY, ..Default::default() }));
            assert!(pass.error(&r.map).0 < 0.1, "{baseline_mm:?}: {:?}", pass.error(&r.map));
            let frames = || r.corrections.iter().map(|c| (c, &pass.frames[c.frame_index as usize - 1]));
            // Pass <- scene from the stickers, then what each frame's turn is off by.
            let pairs: Vec<(DVec3, DVec3, f64)> = r.map.markers.iter().map(|m| (pass.stickers[m.id as usize].as_dvec3(), m.pos().as_dvec3(), 1.0)).collect();
            let fit = rigid_fit(&pairs).unwrap();
            median(
                frames()
                    .map(|(c, f)| {
                        let truth = Rigid::of(&view(1.1 * std::f32::consts::TAU * (f.frame_index - 1) as f32 / 200.0));
                        Rigid::of(&c.correction).after(&Rigid::of(&f.pose)).apart(&fit.after(&truth), DVec3::ZERO).0
                    })
                    .collect(),
            )
        };
        let (equal, weighted) = (turn_error(None), turn_error(Some(118.0)));
        println!("median turn error: equal weights {equal:.4}, viewing-ray weights {weighted:.4} deg");
        assert!(weighted < 0.8 * equal, "{equal} -> {weighted}");
        // The check tells what the weights alone gain, on the pass's own stickers.
        let h = refine_pass(&pass.map, &pass.frames, &PassRefineConfig::default()).report().holdout;
        assert!(h.p95_reweighted < 0.95 * h.p95_before && h.p95_after < 0.95 * h.p95_reweighted, "{h:?}");
    }

    #[test]
    fn a_solution_is_taken_only_for_a_clear_gain_on_hidden_stickers() {
        let cfg = PassRefineConfig::default();
        let h = |median_after: f64, p95_after: f64| Holdout { sightings: 100, median_before: 0.1, median_after, p95_before: 0.3, p95_after, median_reweighted: 0.1, p95_reweighted: 0.32 };
        for (median, p95, alone, joined) in [
            (0.094, 0.3, true, true),
            (0.096, 0.3, false, true),
            (0.1, 0.26, true, true),
            (0.1, 0.28, false, true),
            // Better in one, worse in the other.
            (0.09, 0.32, false, false),
            (0.104, 0.2, false, false),
        ] {
            let (h, good) = (h(median, p95), h(0.09, 0.25));
            for (near, long) in [(&h, &good), (&good, &h)] {
                assert_eq!((is_better(near, long, false, &cfg), is_better(near, long, true, &cfg)), (alone, joined), "{median} {p95}");
            }
        }
        // Better than before by the weights alone, with stickers worse than the pass's own.
        let good = h(0.08, 0.2);
        for worse in [Holdout { median_reweighted: 0.074, ..good }, Holdout { p95_reweighted: 0.175, ..good }] {
            assert!(is_better(&good, &good, false, &cfg) && !is_better(&worse, &good, false, &cfg) && !is_better(&worse, &good, true, &cfg));
        }
        let none = Holdout::default();
        assert!(!is_better(&none, &good, true, &cfg) && !is_better(&good, &none, true, &cfg), "nothing to judge by");
    }

    #[test]
    fn a_frame_is_placed_better_with_viewing_ray_weights() {
        let mut rng = Lcg(11);
        let stickers = ring(20);
        let (mut equal, mut weighted, mut frames) = (Vec::new(), Vec::new(), 0);
        for i in 0..200 {
            let a = i as f32 * 0.03;
            let truth = Rigid::of(&view(a));
            let sights: Vec<(Sight, DVec3)> = stickers
                .iter()
                .enumerate()
                .filter(|(_, p)| visible(**p, a))
                .map(|(k, x)| {
                    let at = truth.inverse().apply(x.as_dvec3());
                    let ray = at.normalize();
                    let across = noise(&mut rng, 0.05).as_dvec3().reject_from_normalized(ray);
                    let along = noise(&mut rng, 0.05 * at.y as f32 / 118.0).as_dvec3().dot(ray);
                    (Sight { sticker: k, entry: k, p: at + across + ray * along, ray, along: (118.0 / at.y).powi(2) }, x.as_dvec3())
                })
                .collect();
            let plain = robust_fit(&sights.iter().map(|(s, x)| (s.p, *x)).collect::<Vec<_>>()).unwrap();
            let fit = weighted_fit(&sights.iter().map(|(s, x)| (s, *x)).collect::<Vec<_>>()).unwrap();
            equal.push(plain.apart(&truth, DVec3::ZERO).0);
            weighted.push(fit.apart(&truth, DVec3::ZERO).0);
            frames += 1;
        }
        let (equal, weighted) = (median(equal), median(weighted));
        println!("median turn error of {frames} frames: equal {equal:.4}, viewing-ray weights {weighted:.4} deg");
        assert!(weighted < 0.9 * equal, "{equal} -> {weighted}");
    }

    /// The last quarter of a full circle sees sticker 0 again and enters it a second time.
    fn double_entry() -> (Pass, u32) {
        let mut pass = circle(ring(20), 400, 1.15, drifting);
        // Where the drifted map puts the start again after a full circle.
        let second = pass.map.add(drifting(pass.stickers[0], std::f32::consts::TAU * 1.02), 6.0);
        for f in pass.frames.iter_mut().filter(|f| f.frame_index > 250) {
            for m in f.markers.iter_mut().filter(|m| m.0 == 0) {
                m.0 = second;
            }
        }
        pass.track();
        (pass, second)
    }

    #[test]
    fn a_sticker_entered_twice_is_joined() {
        let (pass, second) = double_entry();
        let gap = pass.map.get(0).unwrap().pos().distance(pass.map.get(second).unwrap().pos());
        assert!((1.0..7.0).contains(&gap), "{gap} mm");
        let r = refined(pass.refine());
        assert_eq!(r.joined.len(), 1, "{:?}", r.report);
        assert!([(0, second), (second, 0)].contains(&r.joined[0]));
        assert_eq!(r.map.len(), 20);
        let sightings = |id: u32| pass.map.get(id).unwrap().observations;
        assert_eq!(r.map.get(r.joined[0].0).unwrap().observations, sightings(0) + sightings(second));
        // The kept entry is where the sticker is, whichever id stayed.
        let mut map = r.map.clone();
        map.markers.iter_mut().filter(|m| m.id == second).for_each(|m| m.id = 0);
        let after = pass.error(&map);
        assert!(after.0 < 0.15 && after.1 < 0.3, "{after:?}");
    }

    #[test]
    fn stickers_seen_side_by_side_are_no_candidates_to_join() {
        let sight = |sticker: usize, x: f64| Sight { sticker, entry: sticker, p: DVec3::new(x, 300.0, 0.0), ray: DVec3::Y, along: 1.0 };
        let sol = Solution {
            stickers: vec![DVec3::ZERO, DVec3::X * 6.0, DVec3::X * 50.0],
            poses: Vec::new(),
            kept: Vec::new(),
            limit_mm: 0.3,
            median_mm: 0.1,
            iterations: 1,
            converged: true,
        };
        let pair = |frames: &[Frame]| next_pair(frames, &sol, &[0, 1, 2], &HashSet::new(), &PassRefineConfig::default());
        let apart = [Frame { source: 0, sights: vec![sight(0, 0.0), sight(2, 50.0)] }, Frame { source: 1, sights: vec![sight(1, 6.0), sight(2, 50.0)] }];
        assert_eq!(pair(&apart), Some((0, 1)), "never in one frame");
        // One dot reported under both ids is no proof of two; two dots 6 mm apart are.
        let both = |d: f64| [apart[0].clone(), apart[1].clone(), Frame { source: 2, sights: vec![sight(0, 0.0), sight(1, d)] }];
        assert_eq!((pair(&both(1.0)), pair(&both(6.0))), (Some((0, 1)), None));
    }

    #[test]
    fn two_real_stickers_close_together_stay_two() {
        // 6 mm apart: seen together, and seen by different halves of the pass.
        for together in [true, false] {
            let mut stickers = ring(20);
            stickers.push(stickers[4] + Vec3::new(3.0, 5.0, 1.0));
            let mut pass = circle(stickers, 400, 1.1, drifting);
            if !together {
                for f in &mut pass.frames {
                    let gone = if f.frame_index % 2 == 0 { 4 } else { 20 };
                    f.markers.retain(|m| m.0 != gone);
                }
                pass.track();
            }
            let r = refined(pass.refine());
            assert!(r.joined.is_empty() && r.map.len() == 21, "together {together}: {:?}", r.joined);
            assert!(pass.error(&r.map).0 < 0.15);
        }
    }

    #[test]
    fn refuses_what_it_cannot_solve_and_says_why() {
        // Three stickers.
        let mut pass = circle(ring(20), 60, 0.1, drifting);
        for f in &mut pass.frames {
            f.markers.truncate(3);
        }
        assert_eq!(reason(pass.refine()), UnchangedReason::TooFewStickers { found: 3, needed: 4 });

        // Two groups of frames that share two stickers.
        let mut pass = circle(ring(20), 100, 0.05, drifting);
        let ids: Vec<u32> = pass.frames[0].markers.iter().map(|m| m.0).filter(|id| pass.frames.iter().all(|f| f.markers.iter().any(|m| m.0 == *id))).collect();
        assert!(ids.len() >= 6, "{ids:?}");
        for f in &mut pass.frames {
            let mine = if f.frame_index <= 50 { &ids[0..4] } else { &ids[2..6] };
            f.markers.retain(|m| mine.contains(&m.0));
        }
        assert_eq!(reason(pass.refine()), UnchangedReason::SeparateGroups { groups: 2 });

        // Stickers on a line.
        let line: Vec<Vec3> = (0..8).map(|i| Vec3::new(40.0 + 8.0 * i as f32, 0.2 * (i % 2) as f32, 0.0)).collect();
        assert_eq!(reason(circle(line, 60, 0.05, drifting).refine()), UnchangedReason::StickersOnALine);

        // Too few frames.
        let mut pass = circle(ring(20), 60, 0.1, drifting);
        pass.frames.truncate(9);
        assert_eq!(reason(pass.refine()), UnchangedReason::TooFewFrames { found: 9, needed: 10 });

        // 40 % of the sightings wrong.
        let mut pass = circle(ring(20), 200, 1.1, drifting);
        let mut rng = Lcg(77);
        for m in pass.frames.iter_mut().flat_map(|f| &mut f.markers) {
            if rng.next_f32() < 0.4 {
                m.1 += noise(&mut rng, 10.0);
            }
        }
        let r = reason(pass.refine());
        assert!(matches!(r, UnchangedReason::TooManyOutliers { share } if share > 0.25), "{r:?}");

        // A map far from what was seen.
        let mut pass = circle(ring(20), 200, 1.1, drifting);
        pass.map.markers[3].position[2] += 40.0;
        let r = reason(pass.refine());
        assert!(matches!(r, UnchangedReason::StickerMovedTooFar { mm } if mm > 15.0), "{r:?}");

        // Nothing wrong with it: exact sightings of an exact map.
        let mut pass = circle(ring(20), 200, 1.1, |p, _| p);
        for (f, k) in pass.frames.iter_mut().zip(0..) {
            f.pose = view(1.1 * std::f32::consts::TAU * k as f32 / 200.0);
            let to_sensor = f.pose.inverse();
            f.markers.iter_mut().for_each(|m| m.1 = to_sensor.transform_point3(pass.stickers[m.0 as usize]));
        }
        assert_eq!(reason(pass.refine()), UnchangedReason::NothingToImprove);

        for r in [UnchangedReason::NoSolution, UnchangedReason::NothingToImprove, UnchangedReason::TooManyOutliers { share: 0.4 }] {
            let text = r.to_string();
            assert!(text.ends_with('.') && text.len() < 120, "{text}");
        }
    }

    #[test]
    fn a_refined_pass_is_not_refined_again() {
        let mut pass = circle(ring(20), 200, 1.1, drifting);
        noise_along_the_ray(&mut pass, 0.4);
        pass.track();
        let first = refined(pass.refine());
        for (o, c) in pass.frames.iter_mut().zip(&first.corrections) {
            assert_eq!(o.frame_index, c.frame_index);
            o.pose = Rigid::of(&c.correction).after(&Rigid::of(&o.pose)).transform();
        }
        pass.map = first.map;
        let again = pass.refine();
        // Weights alone still win on hidden stickers here: that is no reason to refine again.
        assert!(is_better(&again.report().holdout, &again.report().holdout_long, false, &PassRefineConfig::default()), "{:?}", again.report());
        assert_eq!(reason(again), UnchangedReason::NothingToImprove);
    }

    #[test]
    fn sightings_of_stickers_not_in_the_map_change_nothing() {
        let mut pass = circle(ring(20), 300, 1.1, drifting);
        let clean = refined(pass.refine());
        // The table's stickers, relabelled and gone from the map: they stand still while the
        // object turns, so their sightings contradict the object's.
        let table = view(0.0).inverse();
        for f in &mut pass.frames {
            for k in 0..9u32 {
                let p = Vec3::new(130.0 + 9.0 * k as f32, 40.0 * k as f32 - 160.0, -8.0);
                f.markers.push((100 + k, table.transform_point3(p)));
            }
            f.markers.push((1, Vec3::NAN));
        }
        let with = refined(pass.refine());
        assert_eq!((&with.map, &with.corrections), (&clean.map, &clean.corrections));
        assert_eq!(with.report.sightings, clean.report.sightings);
    }

    #[test]
    fn a_rarely_seen_sticker_moves_with_the_frames_that_saw_it() {
        let mut pass = circle(ring(20), 400, 1.1, drifting);
        let rare = pass.map.add(drifting(Vec3::new(-60.0, 10.0, 30.0), std::f32::consts::PI), 6.0);
        let never = pass.map.add(Vec3::new(5.0, 5.0, 90.0), 6.0);
        for i in [180usize, 182] {
            let p = pass.frames[i].pose.inverse().transform_point3(pass.map.get(rare).unwrap().pos());
            pass.frames[i].markers.push((rare, p));
        }
        let r = refined(pass.refine());
        let c = r.corrections.iter().find(|c| c.frame_index == 181).unwrap().correction;
        let want = c.transform_point3(pass.map.get(rare).unwrap().pos());
        assert!(r.map.get(rare).unwrap().pos().distance(want) < 0.15);
        assert!(r.map.get(rare).unwrap().pos().distance(pass.map.get(rare).unwrap().pos()) > 0.15, "it moved");
        assert_eq!((r.map.get(never), r.report.stickers_left), (pass.map.get(never), 1));
        assert_eq!((r.report.stickers, r.report.stickers_used), (22, 20));
    }

    #[test]
    fn the_result_stays_in_the_frame_of_the_pass() {
        let mut pass = circle(ring(20), 300, 1.1, drifting);
        pass.map.set_all_tags(MarkerTag::OnObject);
        let r = refined(pass.refine());
        let weight = |id: u32| pass.frames.iter().filter(|f| f.markers.iter().any(|m| m.0 == id)).count() as f64;
        let pairs: Vec<(DVec3, DVec3, f64)> =
            r.map.markers.iter().map(|m| (m.pos().as_dvec3(), pass.map.get(m.id).unwrap().pos().as_dvec3(), weight(m.id))).collect();
        let fit = rigid_fit(&pairs).unwrap();
        let (deg, mm) = fit.apart(&Rigid::IDENTITY, DVec3::ZERO);
        assert!(r.report.outliers == 0 && deg < 0.001 && mm < 0.001, "{deg} deg {mm} mm, {} outliers", r.report.outliers);
        assert!(r.map.markers.iter().all(|m| m.tag == MarkerTag::OnObject));
        // Corrected poses place the sightings on the refined stickers.
        for c in &r.corrections {
            let f = &pass.frames[c.frame_index as usize - 1];
            for (id, p) in &f.markers {
                let w = c.correction.transform_point3(f.pose.transform_point3(*p));
                assert!(w.distance(r.map.get(*id).unwrap().pos()) < 0.4);
            }
        }
    }

    #[test]
    fn sightings_millimetres_off_do_not_pull_the_stickers() {
        let mut pass = circle(ring(20), 400, 1.1, drifting);
        let clean = refined(pass.refine());
        let mut wrong = 0;
        let mut rng = Lcg(21);
        for m in pass.frames.iter_mut().flat_map(|f| &mut f.markers) {
            if rng.next_f32() < 0.03 {
                m.1 += noise(&mut rng, 1.0).normalize_or_zero() * 2.0;
                wrong += 1;
            }
        }
        let r = refined(pass.refine());
        let worst = r.map.markers.iter().map(|m| m.pos().distance(clean.map.get(m.id).unwrap().pos())).fold(0.0, f32::max);
        println!("{wrong} sightings 2 mm off, {} left out: stickers moved by at most {worst:.3} mm", r.report.outliers);
        assert!(r.report.outliers * 10 >= wrong * 9);
        assert!(worst < 0.05, "{worst} mm");
    }

    /// `n` sightings of one more sticker in frames from number `from` on, off by `off(k)`.
    fn see_one_more(pass: &mut Pass, at: Vec3, from: usize, n: usize, off: impl Fn(usize) -> Vec3) -> u32 {
        let id = pass.map.add(at, 6.0);
        for k in 0..n {
            let f = &mut pass.frames[from + k];
            f.markers.push((id, f.pose.inverse().transform_point3(at + off(k))));
        }
        id
    }

    #[test]
    fn a_sticker_left_with_two_contradicting_sightings_does_not_hold_up_the_rest() {
        let mut pass = circle(ring(20), 400, 1.1, drifting);
        let clean = refined(pass.refine());
        // Two sightings within the outlier limit but on opposite sides, four far off.
        let loose = see_one_more(&mut pass, Vec3::new(-60.0, 10.0, 30.0), 180, 6, |k| match k {
            0 => Vec3::new(0.21, 0.0, 0.0),
            1 => Vec3::new(-0.21, 0.0, 0.0),
            _ => (Quat::from_rotation_z(1.5 * k as f32) * Vec3::X + Vec3::Z * (k as f32 - 3.5)) * 3.0,
        });
        let r = refined(pass.refine());
        println!("{:?}", r.report);
        assert!(r.report.iterations <= clean.report.iterations + 5, "{} rounds, {} without the loose sticker", r.report.iterations, clean.report.iterations);
        let worst = clean.map.markers.iter().map(|m| m.pos().distance(r.map.get(m.id).unwrap().pos())).fold(0.0, f32::max);
        assert!(worst < 0.01, "the others stay: {worst} mm");
        // Not solved for: it moved along with the frames that saw it.
        let moved = r.map.get(loose).unwrap().pos().distance(pass.map.get(loose).unwrap().pos());
        assert!((0.05..2.0).contains(&moved), "{moved} mm");
    }

    #[test]
    fn frames_left_with_stickers_on_a_line_do_not_hold_up_the_rest() {
        // Three more stickers on a line. Every tenth frame sees them well and its others 1-3 mm wrong.
        let line: Vec<Vec3> = (0..3).map(|i| Vec3::new(0.0, 30.0 * i as f32 - 30.0, 40.0)).collect();
        let mut pass = circle([ring(20), line].concat(), 400, 1.1, drifting);
        for (i, f) in pass.frames.iter_mut().enumerate() {
            let to_sensor = view(1.1 * std::f32::consts::TAU * i as f32 / 400.0).inverse();
            f.markers.retain(|m| m.0 < 20);
            for id in 20..23 {
                f.markers.push((id, to_sensor.transform_point3(pass.stickers[id as usize]) + noise(&mut pass.rng, 0.05)));
            }
            if i % 10 == 0 {
                for m in f.markers.iter_mut().filter(|m| m.0 < 20) {
                    m.1 += noise(&mut pass.rng, 1.0).normalize() * (1.0 + 2.0 * pass.rng.next_f32());
                }
            }
        }
        pass.track();
        let o = pass.refine();
        println!("{:?}", o.report());
        let r = refined(o);
        assert!(r.report.iterations <= 20, "{} rounds", r.report.iterations);
        let after = pass.error(&r.map);
        assert!(after.0 < 0.15 && after.1 < 0.3, "{after:?}");
    }

    #[test]
    fn the_hold_out_check_also_judges_stickers_the_solution_left_out() {
        // One more sticker, in the middle between two others. The frames that see it (one of five)
        // see only these three and a fourth 3 mm too far out: left with a line, they are not solved
        // for, and with them the sticker.
        let mut pass = circle(ring(20), 200, 0.0, |p, _| p);
        let ids: Vec<u32> = pass.frames[0].markers.iter().map(|m| m.0).collect();
        let at = |id: u32| pass.stickers[id as usize];
        let (a, b, c) = (at(ids[0]), at(ids[2]), at(ids[1]));
        let middle = (a + b) * 0.5;
        let out = (c - middle).reject_from(b - a).normalize() * 3.0;
        let extra = pass.map.add(middle, 6.0);
        let to_sensor = view(0.0).inverse();
        for f in pass.frames.iter_mut().step_by(HOLDOUT_BLOCK) {
            f.markers = [(ids[0], a), (ids[2], b), (extra, middle), (ids[1], c + out)].map(|(id, p)| (id, to_sensor.transform_point3(p))).to_vec();
        }
        let (frames, old) = prepared(&pass, 118.0);
        let cfg = PassRefineConfig::default();
        let sol = solve(&frames, &old, &HashSet::new(), &cfg).unwrap();
        assert!(sol.converged && sol.counts(&frames)[extra as usize] == 0, "it is left out");
        let [own, all] = holdout(&frames, &old, &(0..old.len()).collect::<Vec<_>>(), HOLDOUT_BLOCK, &cfg).unwrap();
        // The check itself judges the stickers of the solution only. With the one that was left out
        // three can be judged in the 40 frames with it: without the wrong one only a line is left.
        assert_eq!((own.sightings, all.sightings), (160 * ids.len(), 160 * ids.len() + 40 * 3));
    }

    /// Adds `share` wrong sightings and two smeared stickers that are seen a few times each.
    fn with_wrong_sightings(mut pass: Pass, seed: u64, share: f32) -> Pass {
        let mut rng = Lcg(seed);
        for m in pass.frames.iter_mut().flat_map(|f| &mut f.markers) {
            if rng.next_f32() < share {
                m.1 += noise(&mut rng, 1.0).normalize_or_zero() * (0.2 + 3.0 * rng.next_f32().powi(2));
            }
        }
        for (at, from) in [(Vec3::new(-60.0, 10.0, 30.0), 60), (Vec3::new(50.0, -30.0, 25.0), 120)] {
            let along = noise(&mut rng, 1.0).normalize();
            let offs: Vec<f32> = (0..12).map(|_| (rng.next_f32() - 0.5) * 4.0).collect();
            see_one_more(&mut pass, at, from, 12, |k| along * offs[k]);
        }
        pass
    }

    #[test]
    fn a_result_must_pass_the_check_with_and_without_the_stickers_left_out() {
        // Two made-up passes the two disagree on. The first fails the check itself; with the left-out
        // stickers judged as well its limit would rise far enough. The second passes the check itself
        // although its poses would be twice as far off as before; the left-out stickers show it.
        for (seed, frames, turns, bias, passes) in [(3, 400, 1.1, 0.0, [false, true]), (14, 200, 0.2, 0.14, [true, false])] {
            let pass = with_wrong_sightings(grown(seed * 7919, frames, turns, bias).0, seed * 31 + 7, 0.08);
            let outcome = pass.refine();
            let (r, cfg) = (outcome.report(), PassRefineConfig::default());
            assert_eq!([is_better(&r.holdout, &r.holdout_long, false, &cfg), is_better(&r.with_left_out[0], &r.with_left_out[1], false, &cfg)], passes, "seed {seed}: {r:?}");
            assert!(matches!(outcome, PassRefineOutcome::Unchanged { reason: UnchangedReason::NothingToImprove, .. }), "seed {seed}");
        }
    }

    /// A pass as a growing map leaves it, noise shaped like the POP 4's: each frame is placed on
    /// the entries so far and then moves them. The centre measured of a sticker is off by up to
    /// `bias_mm`, by an amount that changes slowly with the view. Also returns the true poses.
    fn grown(seed: u64, frames: usize, turns: f32, bias_mm: f32) -> (Pass, Vec<Rigid>) {
        let mut rng = Lcg(seed);
        let stickers = ring(16);
        let bias: Vec<(Vec3, f32, f32)> = stickers.iter().map(|_| (noise(&mut rng, 1.0).normalize(), rng.next_f32() * std::f32::consts::TAU, 1.0 + 3.0 * rng.next_f32())).collect();
        let mut map = MarkerMap::new();
        let mut ids: HashMap<usize, u32> = HashMap::new();
        let (mut out, mut truths) = (Vec::new(), Vec::new());
        for f in 0..frames {
            let angle = turns * std::f32::consts::TAU * f as f32 / frames as f32;
            let truth = view(angle);
            let sights: Vec<(usize, Vec3)> = (0..stickers.len())
                .filter(|&i| visible(stickers[i], angle))
                .map(|i| {
                    let at = truth.inverse().transform_point3(stickers[i]);
                    let ray = at.normalize();
                    let (d, phase, k) = bias[i];
                    let along = noise(&mut rng, 0.05 * at.y / 118.0).x;
                    (i, at + noise(&mut rng, 0.05).reject_from_normalized(ray) + ray * along + d * bias_mm * (k * angle + phase).sin())
                })
                .collect();
            let known: Vec<(DVec3, DVec3)> = sights.iter().filter_map(|(i, p)| ids.get(i).map(|id| (p.as_dvec3(), map.get(*id).unwrap().pos().as_dvec3()))).collect();
            let pose = if f == 0 { truth } else { robust_fit(&known).expect("three known stickers").transform() };
            let mut markers = Vec::new();
            for (i, p) in sights {
                let w = pose.transform_point3(p);
                let id = *ids.entry(i).or_insert_with(|| map.add(w, 6.0));
                let m = map.markers.iter_mut().find(|m| m.id == id).unwrap();
                m.observations += 1;
                m.position = (m.pos() + (w - m.pos()) / m.observations.min(50) as f32).to_array();
                markers.push((id, p));
            }
            out.push(FrameObservation { frame_index: f as u64 + 1, pose, markers });
            truths.push(Rigid::of(&truth));
        }
        (Pass { stickers, map, frames: out, rng }, truths)
    }

    /// RMS error of the poses at points 50 mm around the middle, after one best fit.
    fn pose_rms(poses: &[Rigid], truth: &[Rigid]) -> f64 {
        let at = [DVec3::X, DVec3::Y, DVec3::Z, DVec3::NEG_X, DVec3::NEG_Y, DVec3::NEG_Z].map(|a| a * 50.0);
        let pairs: Vec<(DVec3, DVec3, f64)> = poses.iter().zip(truth).flat_map(|(p, t)| at.map(|x| (p.apply(t.inverse().apply(x)), x, 1.0))).collect();
        let fit = rigid_fit(&pairs).unwrap();
        (pairs.iter().map(|(a, b, _)| fit.apply(*a).distance_squared(*b)).sum::<f64>() / pairs.len() as f64).sqrt()
    }

    /// How many of 12 passes are taken, and how many of those have worse poses than before.
    fn taken_and_worse(frames: usize, turns: f32, bias_mm: f32) -> (usize, usize) {
        let (mut taken, mut worse) = (0, 0);
        for seed in 1..=12 {
            let (pass, truth) = grown(seed * 7919, frames, turns, bias_mm);
            let PassRefineOutcome::Refined(r) = pass.refine() else { continue };
            assert_eq!(r.corrections.len(), pass.frames.len());
            let was: Vec<Rigid> = pass.frames.iter().map(|f| Rigid::of(&f.pose)).collect();
            let now: Vec<Rigid> = r.corrections.iter().zip(&was).map(|(c, p)| Rigid::of(&c.correction).after(p)).collect();
            taken += 1;
            worse += usize::from(pose_rms(&now, &truth) > pose_rms(&was, &truth));
        }
        println!("{turns} turns, centres up to {bias_mm} mm off by the view: {taken} of 12 taken, {worse} of them worse");
        (taken, worse)
    }

    #[test]
    fn centres_that_depend_on_the_view_do_not_pass_as_a_better_map() {
        // The solution bends to them and predicts the next few frames better, its poses are not.
        assert_eq!(taken_and_worse(200, 0.4, 0.2), (0, 0));
        // The same scan without that error is still taken when there is something to gain.
        let (taken, worse) = taken_and_worse(400, 1.1, 0.0);
        assert!(taken >= 8 && worse == 0, "{taken} taken, {worse} worse");
    }

    /// Frames and entries as `refine` hands them to the hold-out check.
    fn prepared(pass: &Pass, baseline: f64) -> (Vec<Frame>, Vec<DVec3>) {
        let frames = pass.frames.iter().enumerate().map(|(source, f)| Frame {
            source,
            sights: f.markers.iter().map(|(id, p)| {
                let p = p.as_dvec3();
                Sight { sticker: *id as usize, entry: *id as usize, p, ray: p.normalize(), along: (baseline / p.y).powi(2).min(1.0) }
            }).collect(),
        });
        (frames.collect(), pass.map.markers.iter().map(|m| m.pos().as_dvec3()).collect())
    }

    #[test]
    fn the_hold_out_check_does_not_judge_frames_it_was_solved_on() {
        // Three stickers sit 0.2 mm higher in every other block of five frames: a solution predicts
        // its own frames well and the others 0.4 mm wrong.
        let mut pass = circle(ring(20), 200, 0.0, |p, _| p);
        let moved: Vec<u32> = pass.frames[0].markers.iter().step_by(3).map(|m| m.0).collect();
        for f in &mut pass.frames {
            let up = if (f.frame_index as usize - 1) / HOLDOUT_BLOCK % 2 == 0 { 0.2 } else { -0.2 };
            let to_sensor = view(0.0).inverse();
            for (id, p) in &mut f.markers {
                *p = to_sensor.transform_point3(pass.stickers[*id as usize] + if moved.contains(id) { Vec3::Z * up } else { Vec3::ZERO });
            }
        }
        // Only stickers in view take part.
        let seen: Vec<u32> = pass.frames[0].markers.iter().map(|m| m.0).collect();
        pass.map.markers.retain(|m| seen.contains(&m.id));
        for m in pass.frames.iter_mut().flat_map(|f| &mut f.markers) {
            m.0 = seen.iter().position(|id| *id == m.0).unwrap() as u32;
        }
        let (frames, old) = prepared(&pass, 1e9);
        let merged: Vec<usize> = (0..old.len()).collect();
        let [h, _] = holdout(&frames, &old, &merged, HOLDOUT_BLOCK, &PassRefineConfig { baseline_mm: None, ..Default::default() }).unwrap();
        println!("{h:?}");
        assert!(h.p95_after > 1.5 * h.p95_before, "{h:?}");
        // With equal weights the weights gain nothing.
        assert_eq!((h.median_reweighted, h.p95_reweighted), (h.median_before, h.p95_before));
    }

    #[test]
    fn a_solution_that_has_not_settled_is_refused() {
        let pass = circle(ring(20), 200, 1.1, drifting);
        // The first rounds only bring the outlier limit down; none of them may be the end.
        let cfg = PassRefineConfig { max_iterations: LIMIT_ROUNDS.len(), min_holdout_gain: f64::NEG_INFINITY, ..Default::default() };
        assert_eq!(reason(refine_pass(&pass.map, &pass.frames, &cfg)), UnchangedReason::NoSolution);
        refined(refine_pass(&pass.map, &pass.frames, &PassRefineConfig { max_iterations: 30, ..cfg }));
    }

    #[test]
    fn parts_that_hang_together_only_by_outliers_are_refused() {
        // Two halves share three stickers, but one of the three moved by 3 mm between them.
        let mut pass = circle(ring(20), 100, 0.0, |p, _| p);
        let ids: Vec<u32> = pass.frames[0].markers.iter().map(|m| m.0).collect();
        assert!(ids.len() >= 7, "{ids:?}");
        let n = ids.len();
        for f in &mut pass.frames {
            let late = f.frame_index > 50;
            f.markers.retain(|m| if late { ids[n / 2 - 1..].contains(&m.0) } else { ids[..n / 2 + 2].contains(&m.0) });
            for m in f.markers.iter_mut().filter(|m| late && m.0 == ids[n / 2]) {
                m.1 += Vec3::new(2.0, 1.0, 2.0);
            }
        }
        let o = pass.refine();
        assert!(o.report().outliers >= 50, "{:?}", o.report());
        assert_eq!(reason(o), UnchangedReason::SeparateGroups { groups: 2 });
    }

    #[test]
    fn of_two_sightings_of_a_joined_sticker_the_better_one_counts() {
        let (mut pass, second) = double_entry();
        let clean = refined(pass.refine());
        // One dot reported under both ids, first 1.5 mm off, then where it is.
        let mut twice = 0;
        for f in pass.frames.iter_mut().filter(|f| f.frame_index > 390) {
            if let Some((_, p)) = f.markers.iter().find(|m| m.0 == second).copied() {
                f.markers.insert(0, (0, p + Vec3::new(1.5, 0.0, 0.0)));
                twice += 1;
            }
        }
        assert!(twice >= 5);
        let r = refined(pass.refine());
        assert_eq!((r.joined.len(), r.report.sightings, r.report.outliers), (1, clean.report.sightings, clean.report.outliers));
    }

    #[test]
    fn a_join_must_fit_both_entries_and_not_loosen_the_rest() {
        // Ten frames see entry 0, ten see entry 1; the joined sticker sits at the origin.
        let frames = |off: f64| -> Vec<Frame> {
            (0..20)
                .map(|i| {
                    let p = DVec3::X * if i >= 10 { off } else { 0.0 };
                    Frame { source: i, sights: vec![Sight { sticker: 0, entry: i / 10, p, ray: DVec3::Y, along: 1.0 }] }
                })
                .collect()
        };
        let sol = |median_mm: f64| Solution {
            stickers: vec![DVec3::ZERO, DVec3::ZERO],
            poses: vec![Rigid::IDENTITY; 20],
            kept: vec![vec![true]; 20],
            limit_mm: 0.3,
            median_mm,
            iterations: 1,
            converged: true,
        };
        let holds = |off: f64, after: f64| join_holds(&frames(off), &[0, 1], (0, 1), &sol(after), &sol(0.05));
        assert!(holds(0.1, 0.051));
        assert!(!holds(0.4, 0.051), "entry 1 does not fit");
        assert!(!holds(0.1, 0.06), "everything else fits worse");
    }

    fn corrections(list: &[(u64, Transform, usize)]) -> PassRefinement {
        PassRefinement {
            map: MarkerMap::new(),
            corrections: list.iter().map(|&(frame_index, correction, stickers)| FrameCorrection { frame_index, correction, stickers }).collect(),
            joined: Vec::new(),
            centre: Vec3::new(0.0, 300.0, 0.0),
            report: PassRefineReport::default(),
        }
    }

    fn turn(deg: f32, x: f32) -> Transform {
        Transform::from_rotation_translation(Quat::from_rotation_y(deg.to_radians()), Vec3::new(x, 0.0, 0.0))
    }

    fn close(a: &Transform, b: &Transform) -> bool {
        a.translation.distance(b.translation) < 1e-4 && a.rotation.angle_between(b.rotation) < 1e-3
    }

    #[test]
    fn corrections_are_interpolated_held_at_the_ends_and_never_blended_over_a_jump() {
        // Frames 10, 11, 12 at 1000, 1100, 1200 ms; 13 lands on the table's pose, 14 follows it.
        let far = turn(8.0, 20.0);
        let r = corrections(&[(10, turn(0.0, 0.0), 6), (11, turn(0.5, 1.0), 6), (12, turn(0.5, 1.0), 6), (13, far, 6), (14, far, 6), (99, far, 6)]);
        let c = PoseCorrections::new(&r, |i| (i < 90).then(|| i as f64 * 100.0));
        assert_eq!((c.untimed, c.disagreeing), (1, 0));
        assert!(close(&c.correction_at(1100.0), &turn(0.5, 1.0)));
        assert!(close(&c.correction_at(1050.0), &turn(0.25, 0.5)), "half way");
        assert!(close(&c.correction_at(1016.0), &turn(0.08, 0.16)), "depth 16 ms after its infrared pair");
        assert!(close(&c.correction_at(0.0), &turn(0.0, 0.0)) && close(&c.correction_at(9e9), &far), "held at the ends");
        assert!(close(&c.correction_at(1240.0), &turn(0.5, 1.0)) && close(&c.correction_at(1260.0), &far), "the nearer one's at a jump");
        // Before the first solved frame: the first correction, not the identity.
        let late = PoseCorrections::new(&corrections(&[(10, turn(0.5, 1.0), 6), (11, turn(0.5, 1.0), 6)]), |i| Some(i as f64 * 100.0));
        assert!(close(&late.correction_at(10.0), &turn(0.5, 1.0)));
    }

    #[test]
    fn a_frame_with_three_stickers_needs_its_neighbours_consent() {
        let list = |x: f32, deg: f32| corrections(&[(1, turn(0.0, 1.0), 5), (2, turn(deg, x), 3), (3, turn(0.0, 2.0), 5)]);
        let at = |r: &PassRefinement| {
            let c = PoseCorrections::new(r, |i| Some(i as f64 * 100.0));
            (c.correction_at(200.0), c.disagreeing)
        };
        assert!(matches!(at(&list(2.2, 0.0)), (c, 0) if close(&c, &turn(0.0, 2.2))));
        assert!(matches!(at(&list(2.8, 0.0)), (c, 1) if close(&c, &turn(0.0, 1.5))), "1.3 mm off");
        assert!(matches!(at(&list(1.5, 0.5)), (c, 1) if close(&c, &turn(0.0, 1.5))), "0.5 deg off");
    }

    #[test]
    fn stored_frames_get_the_correction_of_their_own_time_and_keep_the_rest() {
        use scancraft_slam::KeyframeData;
        let kf = |id: u64, x: f32| {
            Keyframe::from_data(KeyframeData {
                id,
                // Turned, so that a correction on the wrong side shows.
                pose: Transform::from_rotation_translation(Quat::from_rotation_z(1.0), Vec3::new(x, 0.0, 0.0)),
                rmse_mm: 0.1,
                visibility_conflict: 0.02,
                new_points: 7,
                discarded: id == 1,
                keyframe: id == 0,
                imu: None,
                centroid: Vec3::new(0.0, 300.0, 0.0),
                points: vec![([1.0, 300.0, 2.0], [0, -127, 0])],
                view: None,
                registration: vec![([1.0, 300.0, 2.0], [0, -127, 0])],
                coarse_voxels: Some(2),
                leave_out_still: false,
            })
        };
        let kfs = [kf(0, 0.0), kf(1, 10.0), kf(2, 20.0), kf(3, 30.0)];
        let r = corrections(&[(1, turn(0.0, 1.0), 5), (2, turn(0.0, 2.0), 5), (8, turn(0.0, 3.0), 5)]);
        let c = PoseCorrections::new(&r, |i| Some(i as f64 * 100.0));
        let stored = [1, 2, 5, 8];
        assert!(c.apply(&kfs, &stored, &[1.0, 2.0]).is_none() && c.apply(&kfs, &[1, 2], &[116.0, 216.0, 516.0, 816.0]).is_none(), "one number and time per stored frame");
        // Each frame's depth 16 ms after its infrared pair. Frame 5 has no solution of its own.
        let (out, report) = c.apply(&kfs, &stored, &[116.0, 216.0, 516.0, 816.0]).unwrap();
        let x: Vec<f32> = out.iter().map(|k| k.pose.translation.x).collect();
        for (x, want) in x.iter().zip([1.16, 12.0 + 16.0 / 600.0, 22.0, 33.0]) {
            assert!((x - want).abs() < 1e-4, "{x} {want}");
        }
        assert_eq!((report.frames, report.borrowed, report.between, report.ends, report.jumps, report.long_gaps), (4, 1, 2, 1, 0, 2));
        assert!((report.max_shift_mm - 3.0).abs() < 1e-4);
        for (a, b) in kfs.iter().zip(&out) {
            assert_eq!(KeyframeData { pose: b.pose, ..a.to_data() }, b.to_data(), "only the pose changes");
        }
    }

    #[test]
    fn a_frame_without_a_solution_does_not_take_on_its_neighbours_errors() {
        // The map drifted by 1 mm and 0.3 deg. The solved frames beside frame 20 were 0.4 mm off by
        // themselves, which is in their corrections too; from frame 40 on the pass jumped.
        let own_error = |i: u64| if (19..=21).contains(&i) { 0.4 } else { 0.1 * ((i * 7 % 5) as f32 - 2.0) };
        let list: Vec<_> = (0..60).filter(|i| ![20, 39].contains(i)).map(|i| (i, if i < 40 { turn(0.3, 1.0 + own_error(i)) } else { turn(8.0, 20.0) }, 6)).collect();
        let c = PoseCorrections::new(&corrections(&list), |i| Some(i as f64 * 100.0));
        let place = |i: u64| {
            let kf = Keyframe::from_data(scancraft_slam::KeyframeData {
                id: 0,
                pose: Transform::default(),
                rmse_mm: 0.1,
                visibility_conflict: 0.0,
                new_points: 0,
                discarded: false,
                keyframe: true,
                imu: None,
                centroid: Vec3::new(0.0, 300.0, 0.0),
                points: Vec::new(),
                view: None,
                registration: Vec::new(),
                coarse_voxels: None,
                leave_out_still: false,
            });
            let (out, report) = c.apply(&[kf], &[i], &[i as f64 * 100.0]).unwrap();
            (out[0].pose, report.borrowed, report.far)
        };
        // Beside the jump the nearest 21 are 11 of this side and 10 of the other: this side's, not a mix.
        for (i, limit) in [(20, 0.11), (39, 0.21)] {
            let (pose, borrowed, far) = place(i);
            assert_eq!((borrowed, far), (1, 0));
            let off = pose.translation.distance(turn(0.3, 1.0).translation);
            assert!(off < limit && pose.rotation.angle_between(turn(0.3, 1.0).rotation) < 1e-3, "frame {i}: {off} mm from the drift all share");
        }
        let (pose, borrowed, _) = place(21);
        assert!(borrowed == 0 && close(&pose, &turn(0.3, 1.4)), "a solved frame keeps its own correction");
        // The last solved frame is number 59: 0.9 s and 1.1 s before these.
        assert_eq!([68, 70].map(|i| (place(i).1, place(i).2)), [(1, 0), (1, 1)], "far from every solved frame");
    }

    /// Seconds for refining `frames` frames that all see 20 stickers: the most work.
    fn time_for(frames: usize) -> f32 {
        let mut pass = circle(ring(20), frames, 1.1, drifting);
        for f in &mut pass.frames {
            let truth = view(1.1 * std::f32::consts::TAU * (f.frame_index - 1) as f32 / frames as f32).inverse();
            f.markers = pass.stickers.iter().enumerate().map(|(i, p)| (i as u32, truth.transform_point3(*p) + noise(&mut pass.rng, 0.05))).collect();
        }
        let t = std::time::Instant::now();
        let r = refined(pass.refine());
        let took = t.elapsed().as_secs_f32();
        println!("{frames} frames, 20 stickers: {took:.2} s, {} rounds", r.report.iterations);
        took
    }

    #[test]
    #[cfg_attr(debug_assertions, ignore = "timing")]
    fn five_times_the_frames_take_about_five_times_as_long() {
        // Both sizes in turns, so that a busy PC slows both down; the fastest of each counts.
        let (mut few, mut many) = (f32::INFINITY, f32::INFINITY);
        for _ in 0..3 {
            few = few.min(time_for(600));
            many = many.min(time_for(3000));
        }
        assert!(many < 12.0 * few, "600 frames {few} s, 3000 frames {many} s");
    }

    #[test]
    #[ignore = "timing: run it alone on a quiet PC, in release"]
    fn three_thousand_frames_take_under_two_seconds() {
        let took = time_for(3000);
        assert!(took < 2.0, "{took} s");
    }
}
