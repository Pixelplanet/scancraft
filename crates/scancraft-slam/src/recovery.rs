//! Finding the place again after missing or lost frames, from the surface alone (Feature passes;
//! [`Tracker::geometry_motion`]). Times and recent poses only propose where to start the search;
//! which place is taken is decided by the surface.
use super::*;
use point_to_plane::AlignResult;
use std::collections::VecDeque;

/// Residual a return after more than [`STALE_POSE_MS`] may have over the pass's own fence
/// ([`Returns::limit`]). Consecutive frames share their viewing direction and with it most of
/// their depth error; after a loss the frame and the model saw the surface from different
/// directions. Two independent errors double the variance. The wider fence is safe only together
/// with a second check: handheld [`OFF_PLANE_SHARE`] (without it a recording came back 92 degrees
/// off), on a turntable [`RETURN_TURN`] (without it 180 degrees off).
const RETURN_RESIDUAL: f32 = std::f32::consts::SQRT_2;
/// Turntable: how far such a return may be from where the platter would be at the rate before the
/// loss: this share of the turn (plus [`TURN_SLACK_DEG`]), and never more than
/// [`RETURN_TURN_MAX_DEG`]. A veto only: it never places a frame, but shape alone cannot tell the
/// sides of a box or a jar apart once the true side is one the pass has not seen.
const RETURN_TURN: f32 = 0.5;
/// The sides of a box are 90 degrees apart; less than that by [`TURN_SLACK_DEG`]. Without it a
/// loss of 39 seconds came back 91 degrees off.
const RETURN_TURN_MAX_DEG: f32 = 75.;
/// Stored views no further apart than this about the platter's axis, all the way round: the pass has
/// seen every side of the part.
const SIDE_STEP_DEG: f32 = 2. * TURN_SLACK_DEG;
/// Stored views one frame is started from while its place is open ([`Tracker::screen`]); a longer
/// pass takes them in turns.
const SCREENED_VIEWS: usize = 64;
/// Handheld: share of the points off the frame's largest flat piece that such a return must
/// explain, the same half that [`TrackerConfig::relocalize_min_inlier_ratio`] asks of the whole
/// frame.
pub(super) const OFF_PLANE_SHARE: f32 = 0.5;
/// Accepted poses kept for the timed starts.
const POSE_HISTORY: usize = 64;
/// Distinct places refined with the whole frame after more than [`STALE_POSE_MS`]: handheld,
/// turntable. A round part has several nearly equal turns next to the true one.
const RETURN_PLACES: (usize, usize) = (3, 5);
/// How far to look beside a fit ([`Tracker::beside`]): further than the finest gate holds it.
const BESIDE_MM: [f32; 6] = [-9., -6., -3., 3., 6., 9.];
const BESIDE_ROUNDS: usize = 3;
/// Frames in a row in which a place must be clearly weaker than the best one, or not found while
/// another is, before it no longer stands in the way. One poor frame decides nothing.
const WEAK_FRAMES: usize = 3;

/// The last accepted poses with their device times.
#[derive(Default)]
pub(super) struct History(VecDeque<(u64, Transform)>);

impl History {
    pub fn push(&mut self, previous: Option<(u64, Transform)>, time: u64, pose: Transform) {
        if previous.is_none() || self.0.back().is_some_and(|(t, _)| time <= *t) {
            self.0.clear();
        }
        if self.0.len() == POSE_HISTORY {
            self.0.pop_front();
        }
        self.0.push_back((time, pose));
    }

    fn interval(&self) -> Option<u64> {
        // Three intervals give a median that tolerates one dropped input.
        if self.0.len() < 4 {
            return None;
        }
        let mut dt = [0; MIN_SUPPORT_HISTORY];
        let n = self.0.len().min(MIN_SUPPORT_HISTORY) - 1;
        let from = self.0.len() - n;
        for i in 0..n {
            dt[i] = self.0[from + i].0 - self.0[from + i - 1].0;
        }
        Some(*dt[..n].select_nth_unstable(n / 2).1)
    }

    /// Whether a frame at `now` comes about as long after the last one as frames usually do.
    pub(super) fn on_time(&self, now: Option<u64>) -> bool {
        let (Some(now), Some(dt), Some(&(ms, _))) = (now, self.interval(), self.0.back()) else {
            return false;
        };
        now.saturating_sub(ms).abs_diff(dt) <= dt / 2
    }

    pub(super) fn predict(&self, now: u64, span_len: usize) -> Option<Transform> {
        let &(ms, last) = self.0.back()?;
        let &(first_ms, first) = self.0.get(self.0.len().saturating_sub(span_len))?;
        let span = ms.checked_sub(first_ms)?;
        let elapsed = now.checked_sub(ms)?;
        if span == 0 {
            return None;
        }
        // Exponentiate a rigid step instead of scaling a translation in the
        // world frame. This preserves an orbit around an arbitrary pivot.
        let delta = compose(&last, &first.inverse());
        let mut pose = last;
        let steps = elapsed / span;
        // The fit has no vote from motion, so keep an inexpensive start
        // through a short interruption. Bound work by the same support
        // history budget in seconds, independent of the delivery cadence.
        if elapsed > MIN_SUPPORT_HISTORY as u64 * STALE_POSE_MS {
            return None;
        }
        let mut power = delta;
        let mut n = steps;
        while n > 0 {
            if n & 1 != 0 {
                pose = compose(&power, &pose);
            }
            n >>= 1;
            if n != 0 {
                power = compose(&power, &power);
            }
        }
        let fraction = (elapsed % span) as f32 / span as f32;
        Some(compose(&fractional_step(delta, fraction), &pose))
    }

    pub fn next_step(&self, step: Transform, elapsed: u64) -> Transform {
        fractional_step(
            step,
            self.interval().unwrap_or(elapsed) as f32 / elapsed.max(1) as f32,
        )
    }
}

// The perpendicular translation is a chord of the rotation circle.
// Scale its length by the ratio of half-angle sines and rotate it to
// the midpoint of the shorter arc. Along the axis translation is linear.
fn fractional_step(delta: Transform, fraction: f32) -> Transform {
    let q = if delta.rotation.w < 0. {
        -delta.rotation
    } else {
        delta.rotation
    };
    let (axis, angle) = q.to_axis_angle();
    let translation = if angle < f32::EPSILON {
        delta.translation * fraction
    } else {
        let axial = axis * delta.translation.dot(axis);
        let half = angle * 0.5;
        let chord = (half * fraction).sin() / half.sin();
        axial * fraction
            + Quat::from_axis_angle(axis, (fraction - 1.) * half)
                * (delta.translation - axial)
                * chord
    };
    Transform {
        rotation: Quat::IDENTITY.slerp(q, fraction),
        translation,
        scale: Vec3::ONE,
    }
}

pub(super) fn evidence(r: &AlignResult, conflict: f32, noise: f32) -> f32 {
    // Reward observed support, discount residuals on the accepted noise
    // scale, and count visibility contradictions against the hypothesis.
    r.inlier_ratio / (1. + (r.rmse_mm / noise).powi(2)) - conflict
}

/// How the platter turned when that was last measured. The rate outlives a loss: right after one the
/// new frames cannot tell it yet.
#[derive(Clone, Copy)]
pub(super) struct Platter {
    axis: Vec3,
    deg_per_ms: f32,
}

impl Platter {
    /// From the rotations of the last accepted frames, if they span a second and turned by the
    /// angle `least` that the tracker needs to call two views different.
    pub fn measured(history: &VecDeque<(u64, Quat)>, least: f32) -> Option<Self> {
        let (&(t0, q0), &(t1, q1)) = (history.front()?, history.back()?);
        let turn = q1 * q0.inverse();
        let (axis, turned) = if turn.w < 0. { -turn } else { turn }.to_axis_angle();
        (t1 >= t0 + 1000 && turned >= least).then(|| Self {
            axis,
            deg_per_ms: turned.to_degrees() / (t1 - t0) as f32,
        })
    }

    /// The turn from `last` to `pose` in the direction of the platter, 0 to 360 degrees.
    fn angle(&self, pose: &Transform, last: &Transform) -> f32 {
        let step = pose.rotation * last.rotation.inverse();
        let angle = 2. * step.xyz().dot(self.axis).atan2(step.w);
        angle.to_degrees().rem_euclid(360.)
    }
}

/// Points of a frame that say something of their own: neighbours share their errors. The search
/// tries its starts on so many.
const SAMPLE: usize = 400;

fn sampled(source: &[(Vec3, Vec3)]) -> Vec<(Vec3, Vec3)> {
    let step = source.len().div_ceil(SAMPLE).max(1);
    source.iter().step_by(step).copied().collect()
}

/// By how much the score of a place judged on `points` points must be lower to call it clearly
/// weaker: two standard errors of a share, at one half.
pub(super) fn clear_margin(points: usize) -> f32 {
    1. / (points.clamp(1, SAMPLE) as f32).sqrt()
}

/// The points of a frame off its largest flat piece (a table top, a wall, the lid of a box). A plane
/// fits a plane anywhere along it and turned any way about its normal, so however many of its points
/// match, they say nothing about the place: only the points kept here can.
#[derive(Default)]
pub(super) struct OffPlane {
    points: Vec<(Vec3, Vec3)>,
    /// How far each is off the plane.
    heights: Vec<f32>,
    /// They are a low relief ([`off_plane`]).
    fine: bool,
}

impl OffPlane {
    /// The share of the points that `pose` explains: near the surface there, by the finest `gate`
    /// and by half their height. A low relief laid over a bare table lies within the gate too.
    pub(super) fn share(&self, target: &PlaneTarget, pose: &Transform, gate: f32) -> f32 {
        let on = self.points.iter().zip(&self.heights).filter(|(p, h)| {
            point_to_plane::offset(p, target, pose, gate).is_some_and(|along| along <= 0.5 * **h)
        });
        on.count() as f32 / self.points.len().max(1) as f32
    }

    /// Enough points to place a frame with.
    pub(super) fn enough(&self) -> bool {
        self.points.len() >= MIN_ALIGN_SURFELS
    }

    /// Whether `pose` explains enough of them. Low ones are close to noise and to the table: there
    /// the share must be clearly above the limit.
    pub(super) fn explained(&self, target: &PlaneTarget, pose: &Transform, gate: f32) -> bool {
        let margin = if self.fine {
            clear_margin(self.points.len())
        } else {
            0.
        };
        self.enough() && self.share(target, pose, gate) - margin >= OFF_PLANE_SHARE
    }
}

/// The largest flat piece of a frame: a point on it and its normal. `band` is the distance from the
/// plane that still counts as part of it.
fn largest_plane(source: &[(Vec3, Vec3)], band: f32) -> Option<(Vec3, Vec3)> {
    // Every candidate plane is a measured point with its normal. 200 of them spread over the
    // frame, judged on 800 points, find any plane worth the name.
    let step = source.len().div_ceil(200).max(1);
    let judged = source.len().div_ceil(800).max(1);
    let near =
        |(p, n): (Vec3, Vec3), (q, m): (Vec3, Vec3)| n.dot(q - p).abs() < band && m.dot(n) > 0.9;
    source.iter().step_by(step).copied().max_by_key(|&c| {
        source
            .iter()
            .step_by(judged)
            .filter(|&&q| near(c, q))
            .count()
    })
}

/// The points further than `band` from the frame's largest flat piece or, if they are too few to
/// say anything (a plate with raised letters), further than `fine`, the distance that noise alone
/// does not reach.
pub(super) fn off_plane(source: &[(Vec3, Vec3)], band: f32, fine: f32) -> OffPlane {
    let Some((mut p, mut n)) = largest_plane(source, band) else {
        return OffPlane::default();
    };
    let beyond = |p: Vec3, n: Vec3, band: f32| {
        let mut off = OffPlane::default();
        for &(q, m) in source {
            let height = n.dot(q - p).abs();
            if height > band {
                off.points.push((q, m));
                off.heights.push(height);
            }
        }
        off
    };
    let coarse = beyond(p, n, band);
    if coarse.enough() || fine >= band {
        return coarse;
    }
    // One measured normal is some degrees off, and a relief pulls a least squares plane towards it:
    // the level where most points lie together, then the plane through those, a few times.
    for _ in 0..4 {
        let mut heights: Vec<f32> = source
            .iter()
            .filter(|(q, m)| m.dot(n) > 0.9 && n.dot(*q - p).abs() < 2. * band)
            .map(|(q, _)| n.dot(*q - p))
            .collect();
        heights.sort_by(f32::total_cmp);
        let mut first = 0;
        let mut most = (0, 0.);
        for (i, h) in heights.iter().enumerate() {
            while h - heights[first] > 2. * fine {
                first += 1;
            }
            if i - first >= most.0 {
                most = (i - first, 0.5 * (h + heights[first]));
            }
        }
        p += n * most.1;
        let Some(plane) = fitted_plane(source, p, n, fine) else {
            break;
        };
        (p, n) = plane;
    }
    let mut relief = beyond(p, n, fine);
    relief.fine = true;
    relief
}

/// The least squares plane through the points within `band` of the plane (`p`, `n`).
fn fitted_plane(source: &[(Vec3, Vec3)], p: Vec3, n: Vec3, band: f32) -> Option<(Vec3, Vec3)> {
    let near = || {
        source
            .iter()
            .filter(|(q, m)| n.dot(*q - p).abs() < band && m.dot(n) > 0.9)
            .map(|(q, _)| *q)
    };
    let count = near().count();
    if count < 12 {
        return None;
    }
    let mean = near().sum::<Vec3>() / count as f32;
    let (u, v) = n.any_orthonormal_pair();
    let (mut uu, mut uv, mut vv, mut uh, mut vh) = (0f32, 0f32, 0f32, 0f32, 0f32);
    for q in near() {
        let d = q - mean;
        let (a, b, h) = (u.dot(d), v.dot(d), n.dot(d));
        uu += a * a;
        uv += a * b;
        vv += b * b;
        uh += a * h;
        vh += b * h;
    }
    let det = uu * vv - uv * uv;
    if det <= f32::EPSILON * uu * vv {
        return None;
    }
    let (a, b) = ((uh * vv - vh * uv) / det, (vh * uu - uh * uv) / det);
    Some((mean, (n - u * a - v * b).normalize()))
}

/// A full fit that passed every check.
#[derive(Clone, Copy)]
pub(super) struct Fit {
    pub result: AlignResult,
    pub conflict: f32,
    /// [`evidence`] with [`point_to_plane::agreement`] for the support: how much of the surface
    /// that the pass knows there agrees with the frame.
    pub score: f32,
}

/// What the search of one frame found: the places the frame fits, best first, and for the log the
/// best fit that was refused and why.
pub(super) struct Search {
    pub places: Vec<Fit>,
    /// A place is clearly weaker than another when its score is lower by more than this.
    margin: f32,
    /// For each place of the frames before ([`Returns::places`]): this frame contradicts it.
    refuted: Vec<bool>,
    /// Handheld: every full fit with enough support, accepted or not.
    near: Vec<Transform>,
    /// Turntable: the places were searched wherever the platter may have turned to.
    any_turn: bool,
    /// Frames that must agree on a place.
    frames: usize,
    pub reason: &'static str,
    pub inliers: usize,
    pub rmse: f32,
    pub conflict: f32,
}

impl Default for Search {
    fn default() -> Self {
        Self {
            places: Vec::new(),
            margin: 0.,
            refuted: Vec::new(),
            near: Vec::new(),
            any_turn: false,
            frames: 2,
            reason: "no_fit",
            inliers: 0,
            rmse: f32::INFINITY,
            conflict: 0.,
        }
    }
}

impl Search {
    fn refuse(&mut self, fit: &AlignResult, conflict: f32, reason: &'static str) {
        self.reason = reason;
        self.inliers = fit.inliers;
        self.rmse = fit.rmse_mm;
        self.conflict = conflict;
    }
}

impl Tracker {
    /// How much of the view at `pose` may contradict the pass. Far from the `last` pose hardly
    /// anything: there a contradiction is what tells a wrong place from the right one. Near it as
    /// much as for any re-lock, because the likelier cause is a thing put down or taken away.
    fn return_conflict_limit(
        &self,
        elapsed: u64,
        n: usize,
        last: &Transform,
        pose: &Transform,
    ) -> f32 {
        let normal = self
            .config
            .relocalize_max_visibility_conflict
            .min(self.config.max_visibility_conflict);
        if !large_pose_step(last, pose) {
            return normal;
        }
        // The maximum standard error of a sampled proportion is at p=1/2.
        // Use this fixed uncertainty for every fit. Ramp down over one
        // stale interval so a one millisecond change cannot flip the limit.
        let strict = (0.5 / (n.max(1) as f32).sqrt()).min(normal);
        let weight = (elapsed as f32 / STALE_POSE_MS as f32 - 1.).clamp(0., 1.);
        normal + weight * (strict - normal)
    }

    pub(super) fn older_views(&self) -> Vec<(Transform, &FreeSpaceView)> {
        let views: Vec<_> = self
            .keyframes
            .iter()
            .filter(|k| !k.discarded && k.keyframe)
            .filter_map(|k| Some((k.pose, k.view.as_ref()?)))
            .collect();
        let count = views.len().min(MIN_SUPPORT_HISTORY);
        (0..count)
            .map(|i| {
                let (pose, view) = views[i * (views.len() - 1) / (count - 1).max(1)];
                (pose.inverse(), view)
            })
            .collect()
    }

    pub(super) fn geometry_motion(&self) -> bool {
        !self.external_tracking
            && (!self.colour_pose || self.test_colour_recovery)
            && !self.pose_led
            && self.config.dense_marker.is_none()
            && self
                .hint
                .is_none_or(|h| self.colour_pose && h.kind != HintKind::Fixed)
    }

    pub(super) fn missed_input(&self) -> bool {
        if !self.geometry_motion()
            || (self.unconfirmed.is_some() && self.unconfirmed_by_colour)
            || self.hint.is_some_and(|h| h.kind == HintKind::Fixed)
        {
            return false;
        }
        let Some(((ms, last), now)) = self.last_accepted.zip(self.frame_time_ms) else {
            return false;
        };
        let Some(dt) = self.recent.interval() else {
            return false;
        };
        let elapsed = now.saturating_sub(ms);
        if elapsed <= dt + dt / 2 {
            return false;
        }
        // A busy capture worker can regularly deliver every second frame.
        // Keep ordinary ICP for short delays if the extra motion beyond its
        // one-step start fits inside one keyframe angle and the coarse gate.
        // This chooses how widely to search, never which pose to accept.
        if self.lost_frames == 0 && self.unconfirmed.is_none() && elapsed <= MAX_QUICK_STEP_MS {
            if let Some(prediction) = self.recent.predict(now - dt, MIN_SUPPORT_HISTORY) {
                if prediction.rotation.angle_between(last.rotation)
                    < self.config.keyframe_rotation_rad
                    && prediction.translation.distance(last.translation)
                        < self.config.gates_mm.first().copied().unwrap_or_default()
                {
                    return false;
                }
            }
        }
        true
    }

    /// Whether the scanner can be at `pose` now: not faster than a hand moves, and not against the
    /// IMU or the colour.
    fn reachable(&self, pose: &Transform) -> bool {
        !self.quick_jump(pose) && self.imu_consistent(pose) && self.colour_consistent(pose)
    }

    /// Where the search starts: the last pose, the places of the last lost frame, the motion
    /// before the loss carried on to `now`, and stored views (another group on every lost frame).
    fn gap_starts(
        &self,
        source: &[(Vec3, Vec3)],
        last: Transform,
        now: u64,
        stale: bool,
    ) -> Vec<Transform> {
        let mut starts = vec![last];
        if stale {
            starts.extend(self.returns.places.iter().map(|p| p.last));
            starts.extend(self.returns.near.iter().copied());
        }
        starts.extend(self.recent.predict(now, 2));
        starts.extend(self.recent.predict(now, MIN_SUPPORT_HISTORY));
        if stale && self.turn_history.is_some() {
            // Eight frames are a third of a second: over a gap of five their noise grows to
            // several degrees, and a round part then settles beside the true turn.
            starts.extend(self.recent.predict(now, POSE_HISTORY));
            if self.paused_ms > 0 {
                let turned = now.saturating_sub(self.paused_ms);
                starts.extend(self.recent.predict(turned, POSE_HISTORY));
            }
            starts.extend(self.expected_view(now));
        }
        starts.extend(self.hint.map(|h| h.pose));
        if self.unconfirmed.is_some() {
            starts.push(self.current_pose);
        }
        if self.lost_frames != 0 && self.latest_imu.is_none() {
            starts.extend(self.keyframe_guesses(source, self.lost_frames));
        } else if stale || self.lost_frames != 0 {
            starts.extend(self.relocalization_guesses(source).into_iter().map(|g| g.0));
        }
        starts
    }

    /// The best `most` places among `fits`, best first.
    pub(super) fn distinct(&self, mut fits: Vec<Fit>, most: usize) -> Vec<Fit> {
        fits.sort_by(|a, b| b.score.total_cmp(&a.score));
        let mut distinct: Vec<Fit> = Vec::new();
        for fit in fits {
            let known = |p: &Fit| self.same_fit(&p.result.pose, &fit.result.pose);
            if distinct.len() < most && !distinct.iter().any(known) {
                distinct.push(fit);
            }
        }
        distinct
    }

    /// Whether a fit has the support of a place found again.
    fn enough_support(&self, fit: &AlignResult) -> bool {
        let least = self.config.relocalize_min_inlier_ratio;
        fit.inlier_ratio >= least.max(self.config.min_inlier_ratio)
    }

    /// The best fit next to `fit`. A round part resists a turn about its axis so little, and a flat
    /// one a slide, that a fit stops several millimetres beside a better place. So start again a few
    /// millimetres on in the direction that the surface resists least, and go on from the best.
    pub(super) fn beside(
        &self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        fit: AlignResult,
        scale: f32,
    ) -> AlignResult {
        use rayon::prelude::*;
        let _span = scancraft_core::prof::span("slam.beside");
        let gates = &self.config.gates_mm;
        let fine = &gates[gates.len().saturating_sub(2)..];
        let Some(&gate) = fine.last() else {
            return fit;
        };
        let value = |fit: &AlignResult| {
            let inlier_ratio = point_to_plane::agreement(source, target, &fit.pose, gate);
            evidence(
                &AlignResult {
                    inlier_ratio,
                    ..*fit
                },
                0.,
                scale,
            )
        };
        let mut best = (value(&fit), fit);
        for _ in 0..BESIDE_ROUNDS {
            let Some(weakest) = point_to_plane::weakest(source, target, &best.1.pose, gate) else {
                break;
            };
            let fits: Vec<_> = BESIDE_MM
                .par_iter()
                .map(|&mm| {
                    let start = weakest.moved(&best.1.pose, mm);
                    let iterations = self.config.iterations_per_gate;
                    let fit = point_to_plane::settled(source, target, start, fine, iterations);
                    (value(&fit), fit)
                })
                .collect();
            let better = fits
                .into_iter()
                .filter(|(_, f)| self.enough_support(f) && self.reachable(&f.pose))
                .max_by(|a, b| a.0.total_cmp(&b.0))
                .filter(|(v, _)| *v > best.0);
            let Some(better) = better else {
                break;
            };
            best = better;
        }
        best.1
    }

    /// The best distinct places where a frame fits that may be anywhere in the pass, each found
    /// from a stored view: a sample of the frame is started from every one of `starts` (in groups
    /// of [`SCREENED_VIEWS`], another one on every `attempt`). A place that is only tried from a few
    /// of them is confirmed before the side that looks like it has been seen at all.
    pub(super) fn screen(
        &self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        depth: Option<(&DepthMap, PinholeIntrinsics)>,
        starts: &[Transform],
        attempt: usize,
    ) -> Vec<Transform> {
        use rayon::prelude::*;
        let _span = scancraft_core::prof::span("slam.screen");
        let sample = sampled(source);
        let group = starts.len().min(SCREENED_VIEWS);
        let first = attempt * group;
        let noise = self.config.max_rmse_mm.max(f32::EPSILON);
        let mut fits: Vec<(f32, Transform)> = (0..group)
            .into_par_iter()
            .filter_map(|i| {
                let start = starts[(first + i) % starts.len()];
                let iterations = self.config.iterations_per_gate;
                let gates = &self.config.gates_mm;
                let fit = point_to_plane::settled(&sample, target, start, gates, iterations);
                if fit.inlier_ratio < self.config.min_inlier_ratio || fit.rmse_mm > noise {
                    return None;
                }
                let conflict = depth.map_or(0., |(d, k)| self.visibility_conflict(&fit.pose, d, k));
                Some((evidence(&fit, conflict, noise), fit.pose))
            })
            .collect();
        fits.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut places: Vec<Transform> = Vec::new();
        for (_, pose) in fits {
            if places.len() < RETURN_PLACES.1 && !places.iter().any(|p| self.same_fit(p, &pose)) {
                places.push(pose);
            }
        }
        places
    }

    /// Frames after which every stored view has been tried ([`Self::screen`]).
    pub(super) fn screening_frames(starts: usize) -> usize {
        starts.div_ceil(SCREENED_VIEWS)
    }

    /// Discards the keyframes since `first`, which were stored in a wrong place. What the pass knew
    /// before them stays valid.
    pub(super) fn take_back(&mut self, first: u64) {
        let doubt = self.doubt.take();
        let support = (
            std::mem::take(&mut self.support_history),
            self.support_reference,
        );
        self.discard_from(first);
        (self.support_history, self.support_reference) = support;
        self.returns.fits = doubt.map(|d| d.fits).unwrap_or_default();
    }

    /// Starts a [`Doubt`], or lets the one there is last longer. `before` is the pass's surface
    /// without this frame.
    pub(super) fn doubt(&mut self, before: PlaneTarget) {
        let frames = SUPPORT_HISTORY;
        if let Some(doubt) = &mut self.doubt {
            doubt.frames = frames;
            return;
        }
        self.doubt = Some(Doubt {
            before,
            fits: self.returns.fits.clone(),
            pose: self
                .last_accepted
                .map_or(self.current_pose, |(_, pose)| pose),
            from: self.next_keyframe_id,
            frames,
        });
    }

    /// While a [`Doubt`] lasts, for a frame that does not fit as well as those before it did: its
    /// place on the surface from before the doubt, if that explains it as well as it did them, in
    /// another place than `found`, and clearly better than the whole `target` does there. Also the
    /// first keyframe that this refutes.
    pub(super) fn refuted(
        &mut self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        found: &AlignResult,
    ) -> Option<(AlignResult, u64)> {
        let doubt = self.doubt.as_mut()?;
        if doubt.frames == 0 {
            self.doubt = None;
            return None;
        }
        doubt.frames -= 1;
        let doubt = self.doubt.as_ref()?;
        let limit = doubt.fits.limit();
        if !doubt.fits.known() || found.rmse_mm <= limit {
            return None;
        }
        let gates = &self.config.gates_mm;
        let gate = *gates.last()?;
        let scale = point_to_plane::huber_scale(gate) as f32;
        let value = |fit: &AlignResult, target: &PlaneTarget| {
            let inlier_ratio = point_to_plane::agreement(source, target, &fit.pose, gate);
            let judged = AlignResult {
                inlier_ratio,
                ..*fit
            };
            (inlier_ratio, evidence(&judged, 0., scale))
        };
        let iterations = self.config.iterations_per_gate;
        let fit = [found.pose, doubt.pose]
            .map(|start| point_to_plane::settled(source, &doubt.before, start, gates, iterations))
            .into_iter()
            .max_by(|a, b| evidence(a, 0., scale).total_cmp(&evidence(b, 0., scale)))?;
        let fit = self.beside(source, &doubt.before, fit, scale);
        let (agreement, before) = value(&fit, &doubt.before);
        let better = before - value(found, target).1 > clear_margin(source.len());
        let usual = fit.inliers >= self.registration_limit
            && self.enough_support(&fit)
            && self.reachable(&fit.pose)
            && fit.rmse_mm <= limit
            && agreement >= doubt.fits.least_agreement();
        (usual && better && apart(source, &fit.pose, &found.pose) > gate)
            .then_some((fit, doubt.from))
    }

    /// What [`Returns`] compares of a fit of `source`.
    pub(super) fn quality(
        &self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        fit: &AlignResult,
    ) -> Quality {
        let gate = self.config.gates_mm.last().copied().unwrap_or(1.);
        let expected = self
            .frame_time_ms
            .and_then(|now| self.recent.predict(now, 2))
            .unwrap_or(self.predicted_pose());
        Quality {
            rmse: fit.rmse_mm,
            inliers: fit.inliers,
            agreement: point_to_plane::agreement(source, target, &fit.pose, gate),
            stray: apart(source, &fit.pose, &expected),
        }
    }

    /// Searches the place of a frame that comes after missing or lost ones: many starts on a
    /// sample of the frame, then the best distinct places with the whole frame.
    pub(super) fn recover_gap(
        &self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        depth: (&DepthMap, PinholeIntrinsics),
    ) -> Search {
        let _span = scancraft_core::prof::span("slam.gap");
        let mut search = Search::default();
        let (Some((then, last)), Some(now), Some(&gate)) = (
            self.last_accepted,
            self.frame_time_ms,
            self.config.gates_mm.last(),
        ) else {
            return search;
        };
        let elapsed = now.saturating_sub(then);
        let stale = elapsed > STALE_POSE_MS;
        let turntable = self.turn_history.is_some();
        let settled = |points: &[(Vec3, Vec3)], start| {
            let iterations = self.config.iterations_per_gate;
            point_to_plane::settled(points, target, start, &self.config.gates_mm, iterations)
        };
        let conflict_at = |pose: &Transform| self.visibility_conflict(pose, depth.0, depth.1);

        let sample = sampled(source);
        let noise = self.config.max_rmse_mm.max(f32::EPSILON);
        // On very clean surfaces the recent scatter can be smaller than the rounding of a depth
        // sample (one step, uniform: sigma = step / sqrt(12)). Do not claim more than that.
        let rounding = 3. * depth.0.scale_mm / 12_f32.sqrt();
        let fence = self.returns.fits.limit().max(rounding) * RETURN_RESIDUAL;
        let max_rmse = if stale { fence.min(noise) } else { noise };
        // Turntable places are ranked on the pass's own residual: on the 1 mm ceiling a fit at
        // twice the usual residual loses almost nothing. Handheld a slide along a flat table fits
        // smoother than the true place, so the residual must not rank there.
        let scale = if turntable { max_rmse } else { noise };
        // A handheld scanner that comes back after more than a second may be anywhere: the table
        // alone then fits hundreds of millimetres away as well as in the right place. The same
        // after a shorter loss when the step is large (a recording came back 18 degrees off after
        // 0.66 s). Next to the last pose a close-up may be flat. Turntable passes see a cropped
        // part from a fixed camera: there the rule cannot see a part turned by half and refused
        // right places.
        let anywhere = stale && !turntable;
        let needs_shape = |pose: &Transform| {
            anywhere || (!turntable && self.lost_frames > 0 && large_pose_step(&last, pose))
        };
        // Three times what a returning frame may be off: noise does not reach it.
        let fine = 3. * fence;
        let shape = if !turntable && (stale || self.lost_frames > 0) {
            off_plane(source, 2. * gate, fine)
        } else {
            OffPlane::default()
        };
        if anywhere && !shape.enough() {
            // No place could be accepted: the frame is flat.
            search.reason = "flat";
            search.refuted = vec![false; self.returns.places.len()];
            return search;
        }
        let sample_shape = if anywhere {
            off_plane(&sample, 2. * gate, fine)
        } else {
            OffPlane::default()
        };
        let views = if stale {
            self.older_views()
        } else {
            Vec::new()
        };
        // Share of the sample at places an older view looked through.
        let seen_through = |pose: &Transform| {
            let through = sample.iter().filter(|(p, _)| {
                let world = pose.transform_point3(*p);
                views
                    .iter()
                    .any(|(inv, view)| view.sees_through(inv.transform_point3(world), 4. * gate))
            });
            through.count() as f32 / sample.len() as f32
        };

        // Places are compared by what tells them apart: handheld by the points off the largest
        // flat piece, so that a slide along the table neither takes one of the few full fits nor
        // hides or outvotes a better place.
        let score = |fit: &AlignResult, shape: &OffPlane, contradicted| {
            let mut ranked = *fit;
            if !shape.points.is_empty() {
                ranked.inlier_ratio = ranked
                    .inlier_ratio
                    .min(shape.share(target, &fit.pose, gate));
            }
            evidence(&ranked, contradicted, scale)
        };
        let conflict_limit =
            |pose: &Transform| self.return_conflict_limit(elapsed, sample.len(), &last, pose);
        let only_flat =
            |pose: &Transform| needs_shape(pose) && !shape.explained(target, pose, gate);

        // If no start explains the sample, start again from other stored views, also from the
        // camera positions themselves.
        let mut fits = Vec::new();
        let mut tried: Vec<Transform> = Vec::new();
        for retry in [false, true] {
            let starts = if !retry {
                self.gap_starts(source, last, now, stale)
            } else if fits.is_empty() {
                let views = self
                    .keyframes
                    .iter()
                    .rev()
                    .filter(|k| k.keyframe && !k.discarded);
                let mut starts = self.keyframe_guesses(source, self.lost_frames + 1);
                starts.extend(
                    views
                        .take(self.config.relocalize_candidates)
                        .map(|k| k.pose),
                );
                starts
            } else {
                break;
            };
            for start in starts {
                if tried.iter().any(|p| {
                    p.translation.distance(start.translation) < 0.1 * gate
                        && p.rotation.angle_between(start.rotation) < 1e-4
                }) {
                    continue;
                }
                tried.push(start);
                let fit = settled(&sample, start);
                let explains = fit.inlier_ratio >= self.config.min_inlier_ratio
                    && fit.rmse_mm <= noise
                    && self.reachable(&fit.pose);
                let unlike = stale && self.turned_unlike_platter(&fit.pose, now);
                let fits_here = explains && !unlike;
                let best_refused = fit.inliers > search.inliers;
                if !fits_here && !best_refused {
                    continue;
                }
                let conflict = conflict_at(&fit.pose);
                if best_refused {
                    let reason = if explains && unlike { "turn" } else { "no_fit" };
                    search.refuse(&fit, conflict, reason);
                }
                if fits_here {
                    let contradicted = conflict.max(seen_through(&fit.pose));
                    fits.push((score(&fit, &sample_shape, contradicted), fit));
                }
            }
        }
        fits.sort_by(|a, b| b.0.total_cmp(&a.0));
        let judged = if sample_shape.points.is_empty() {
            sample.len()
        } else {
            shape.points.len().min(sample.len())
        };
        search.margin = clear_margin(judged);
        search.refuted = self
            .returns
            .places
            .iter()
            .map(|place| {
                let fit = settled(&sample, place.last);
                self.same_place(place, &fit.pose, now)
                    && (conflict_at(&fit.pose).max(seen_through(&fit.pose))
                        > conflict_limit(&fit.pose)
                        || !self.reachable(&fit.pose)
                        || (shape.enough() && only_flat(&fit.pose)))
            })
            .collect();
        // Several starts that end in one place count once.
        if let (false, Some(&(best_score, best))) = (stale, fits.first()) {
            if fits.iter().any(|(s, fit)| {
                best_score - s <= search.margin && !self.same_fit(&best.pose, &fit.pose)
            }) {
                search.refuse(&best, conflict_at(&best.pose), "ambiguous");
                return search;
            }
        }

        let places = match (stale, turntable) {
            (false, _) => 1,
            (true, false) => RETURN_PLACES.0,
            (true, true) => RETURN_PLACES.1,
        };
        // One place with the whole frame: whether it passes every check, else why not.
        let judge = |start: &Transform, any_turn: bool| {
            let mut fit = settled(source, *start);
            // Handheld the full fit passes every check by itself, wherever the sparse one stopped.
            let stable = anywhere || self.same_fit(start, &fit.pose);
            if self.enough_support(&fit) && fit.rmse_mm <= noise {
                fit = self.beside(source, target, fit, scale);
            }
            let conflict = conflict_at(&fit.pose);
            let contradicted = conflict.max(seen_through(&fit.pose));
            let floor = if large_pose_step(&last, &fit.pose) {
                self.registration_limit.max(self.reference_limit())
            } else {
                self.registration_limit
            };
            let reason = if only_flat(&fit.pose) {
                "flat"
            } else if fit.rmse_mm > max_rmse {
                "residual"
            } else if contradicted > conflict_limit(&fit.pose) {
                "conflict"
            } else if fit.inliers < floor || !self.enough_support(&fit) {
                "support"
            } else if stale && !any_turn && self.turned_unlike_platter(&fit.pose, now) {
                "turn"
            } else if !stable
                || !self.reachable(&fit.pose)
                || (!stale && self.unconfirmed.is_some() && !self.follows_tentative(&fit.pose))
            {
                "inconsistent"
            } else {
                ""
            };
            // The places left all explain the frame: now one that the pass knows only in part
            // must not lose for that.
            let judged: &[(Vec3, Vec3)] = if anywhere { &shape.points } else { source };
            let mut agreeing = fit;
            agreeing.inlier_ratio = point_to_plane::agreement(judged, target, &fit.pose, gate);
            let place = Fit {
                result: fit,
                conflict,
                score: evidence(&agreeing, contradicted, scale),
            };
            (place, contradicted, reason)
        };
        let mut refined: Vec<Transform> = Vec::new();
        for (_, sparse) in fits {
            if refined.len() == places {
                break;
            }
            if refined.iter().any(|p| self.same_fit(p, &sparse.pose)) {
                continue;
            }
            refined.push(sparse.pose);
            let (place, contradicted, reason) = judge(&sparse.pose, false);
            let fit = place.result;
            if anywhere && self.enough_support(&fit) && fit.rmse_mm <= noise {
                search.near.push(fit.pose);
            }
            if reason.is_empty() {
                search.places.push(place);
            } else if refined.len() == 1
                || (search.places.is_empty() && fit.inliers >= search.inliers)
            {
                search.refuse(&fit, contradicted, reason);
            }
        }
        // During a pause the user can turn the platter by hand. Its rate then no longer decides
        // between places that fit alike.
        let best = search.places.iter().map(|p| p.score).reduce(f32::max);
        if let (true, true, Some(best)) = (turntable, self.paused_ms > 0, best) {
            let views = self.view_starts(source);
            search.frames = Self::screening_frames(views.len()).max(2);
            for start in self.screen(source, target, Some(depth), &views, self.lost_frames) {
                let (place, contradicted, reason) = judge(&start, true);
                if reason.is_empty()
                    && self.turned_unlike_platter(&place.result.pose, now)
                    && best - place.score <= search.margin
                {
                    search.places.clear();
                    search.refuse(&place.result, contradicted, "ambiguous");
                    break;
                }
            }
        }
        // The platter need not have gone on as before: it may have been stopped or turned by hand
        // while nobody looked. A pass that knows every side also knows the one in view, and the
        // sides that look like it stand against each other.
        if stale
            && search.places.is_empty()
            && self.returns.off_rate >= WEAK_FRAMES
            && self.every_side_known()
        {
            let views = self.view_starts(source);
            search.any_turn = true;
            search.frames = Self::screening_frames(views.len()).max(2);
            for start in self.screen(source, target, Some(depth), &views, self.lost_frames) {
                let (place, _, reason) = judge(&start, true);
                if reason.is_empty() {
                    search.places.push(place);
                }
            }
        }
        // Several sparse fits can end in one place with the whole frame.
        search.places = self.distinct(search.places, usize::MAX);
        search
    }
}

/// Whether another place than the first (the best) is still in question.
pub(super) fn contended(places: &[Place]) -> bool {
    places.iter().skip(1).any(|p| p.weak < WEAK_FRAMES)
}

/// A place where one of the last frames fitted.
pub(super) struct Place {
    pub last: Transform,
    /// Device time of the last frame that fitted here, and how many did.
    seen: u64,
    pub frames: usize,
    /// Frames in a row in which it was clearly weaker than the best place, or not found.
    weak: usize,
}

/// How well an accepted frame fitted, compared with the frames before it.
#[derive(Clone, Copy)]
pub(super) struct Quality {
    pub rmse: f32,
    pub inliers: usize,
    /// [`point_to_plane::agreement`]
    pub agreement: f32,
    /// How far the frame is from where the motion so far would have put it (mm, RMS over its
    /// points).
    pub stray: f32,
}

#[derive(Default)]
pub(super) struct Returns {
    places: Vec<Place>,
    /// The last accepted frames.
    fits: Usual,
    /// Full fits that explained the last lost frame that had any, accepted or not. The scanner is
    /// still next to them on the next frame, and the stored views may not lead back there.
    near: Vec<Transform>,
    /// Continue Pass: the places a frame may be at ([`Tracker::locate_step`]).
    pub(super) located: Vec<Place>,
    /// Device time of the last frame whose place was searched.
    pub(super) searched: Option<u64>,
    /// Turntable: frames in a row that fitted nowhere the platter can have turned to.
    off_rate: usize,
}

impl Returns {
    pub(super) fn clear_pending(&mut self) {
        self.places.clear();
        self.near.clear();
        self.off_rate = 0;
    }

    pub(super) fn pending(&self) -> bool {
        !self.places.is_empty()
    }

    pub(super) fn record(&mut self, fit: Quality) {
        if !fit.rmse.is_finite() || fit.inliers == 0 {
            return;
        }
        if self.fits.0.len() == SUPPORT_HISTORY {
            self.fits.0.pop_front();
        }
        self.fits.0.push_back(fit);
    }

    /// Whether a fit is as good as those of the pass's last frames.
    pub(super) fn usual(&self, rmse: f32) -> bool {
        self.fits.known() && rmse <= self.fits.limit()
    }

    pub(super) fn out_of_line(&self, fit: &Quality) -> bool {
        self.fits.out_of_line(fit)
    }
}

/// How the last accepted frames of the pass fitted.
#[derive(Clone, Default)]
struct Usual(VecDeque<Quality>);

impl Usual {
    fn known(&self) -> bool {
        self.0.len() >= MIN_SUPPORT_HISTORY
    }

    /// Whether a fit is rougher than these frames and does not continue their motion. A sudden fast
    /// turn smears the depth image, and every start then ends somewhere beside the true place. One
    /// of the two alone is common: another distance or surface is rougher, and hands are uneven.
    fn out_of_line(&self, fit: &Quality) -> bool {
        self.known() && fit.rmse > self.limit() && fit.stray > self.most_stray()
    }

    // A three-sigma upper fence using robust historical scatter.
    // Never assume a more precise RMS than its sampling error.
    fn limit(&self) -> f32 {
        if !self.known() {
            return f32::INFINITY;
        }
        let (median, sigma) = scatter(self.0.iter().map(|x| x.rmse).collect());
        median + 3. * sigma.max(median / (2. * self.fewest() as f32).sqrt())
    }

    /// The same fence below the usual agreement.
    fn least_agreement(&self) -> f32 {
        let (median, sigma) = scatter(self.0.iter().map(|x| x.agreement).collect());
        let n = self.fewest().clamp(1, SAMPLE) as f32;
        median - 3. * sigma.max((median * (1. - median) / n).sqrt())
    }

    /// The same fence above the usual departure from a steady motion.
    fn most_stray(&self) -> f32 {
        let (median, sigma) = scatter(self.0.iter().map(|x| x.stray).collect());
        median + 3. * sigma
    }

    fn fewest(&self) -> usize {
        self.0.iter().map(|x| x.inliers).min().unwrap_or(1)
    }
}

/// Set by a frame that is [`Usual::out_of_line`]: it may be in a wrong place, and what it and the
/// next ones store would hold the pass there. They are stored all the same, because the scanner may
/// just have moved on to a new side; but the surface from before has the last word on them.
pub(super) struct Doubt {
    before: PlaneTarget,
    fits: Usual,
    pose: Transform,
    /// The first keyframe in doubt.
    from: u64,
    /// How many more frames are compared with the surface from before.
    frames: usize,
}

/// How far apart two poses put a frame (mm, RMS over its points).
fn apart(source: &[(Vec3, Vec3)], a: &Transform, b: &Transform) -> f32 {
    let squares = source.iter().map(|(p, _)| {
        a.transform_point3(*p)
            .distance_squared(b.transform_point3(*p))
    });
    (squares.sum::<f32>() / source.len().max(1) as f32).sqrt()
}

/// Median and robust standard deviation.
fn scatter(mut values: Vec<f32>) -> (f32, f32) {
    let mid = values.len() / 2;
    let median = *values.select_nth_unstable_by(mid, f32::total_cmp).1;
    for v in &mut values {
        *v = (*v - median).abs();
    }
    (
        median,
        1.4826 * *values.select_nth_unstable_by(mid, f32::total_cmp).1,
    )
}

impl Tracker {
    /// Turntable passes: whether `pose` would need a turn since the last accepted pose that the
    /// platter does not explain ([`RETURN_TURN`]): backwards, or far less or more than its own
    /// rate. Whole turns count. Nothing is refused before the turn has been measured.
    fn turned_unlike_platter(&self, pose: &Transform, now: u64) -> bool {
        let (Some(platter), Some((then, last))) = (&self.platter, self.last_accepted) else {
            return false;
        };
        let elapsed = now.saturating_sub(then);
        let angle = platter.angle(pose, &last);
        let off = |expected: f32| (angle - expected + 180.).rem_euclid(360.) - 180.;
        let reach = |turn: f32| (RETURN_TURN * turn + TURN_SLACK_DEG).min(RETURN_TURN_MAX_DEG);
        let expected = platter.deg_per_ms * elapsed as f32;
        if off(expected).abs() <= reach(expected) {
            return false;
        }
        // The user may have stopped the platter with the capture, a little later, or have started
        // it a little earlier.
        let stopped = platter.deg_per_ms * self.paused_ms.min(elapsed) as f32;
        let moved = expected - stopped;
        let ahead = (reach(moved) + stopped).min(RETURN_TURN_MAX_DEG);
        let off = off(moved);
        self.paused_ms == 0 || off < -reach(moved) || off > ahead
    }

    /// The stored view nearest to where the platter should be now.
    fn expected_view(&self, now: u64) -> Option<Transform> {
        let (platter, (then, last)) = self.platter.as_ref().zip(self.last_accepted)?;
        let expected = platter.deg_per_ms * now.saturating_sub(then) as f32;
        let off = |k: &&Keyframe| {
            let off = (platter.angle(&k.pose, &last) - expected).rem_euclid(360.);
            off.min(360. - off)
        };
        let views = self.keyframes.iter().filter(|k| k.keyframe && !k.discarded);
        let nearest = views.min_by(|a, b| off(a).total_cmp(&off(b)))?;
        (off(&nearest) <= SIDE_STEP_DEG).then_some(nearest.pose)
    }

    /// Whether the pass has seen the part from every side.
    fn every_side_known(&self) -> bool {
        let Some((platter, (_, last))) = self.platter.as_ref().zip(self.last_accepted) else {
            return false;
        };
        let views = self.keyframes.iter().filter(|k| k.keyframe && !k.discarded);
        let mut sides: Vec<f32> = views.map(|k| platter.angle(&k.pose, &last)).collect();
        sides.sort_by(f32::total_cmp);
        let Some(&first) = sides.first() else {
            return false;
        };
        sides.push(first + 360.);
        sides.windows(2).all(|w| w[1] - w[0] <= SIDE_STEP_DEG)
    }

    /// [`Self::same_fit`] for two frames: per 100 ms, at most twice as far.
    pub(super) fn same_place(&self, place: &Place, pose: &Transform, now: u64) -> bool {
        let scale = (now.saturating_sub(place.seen) as f32 / 100.).clamp(1., 2.);
        place.last.translation.distance(pose.translation) <= scale * self.config.slow_translation_mm
            && place.last.rotation.angle_between(pose.rotation)
                <= scale * self.config.slow_rotation_rad
    }

    /// The places still in question after a frame that fits at `found` (best first): those, each
    /// joined to the place of the frames `before` that lies within reach, then the ones not found
    /// again. Two that have run into one count once. A place that is not found goes at once when
    /// the frame contradicts it (the flag in `before`). Otherwise the search may have missed it, or
    /// its fit slid into the one next to it.
    pub(super) fn follow_places(
        &self,
        mut before: Vec<(Place, bool)>,
        found: &[Fit],
        margin: f32,
    ) -> Vec<Place> {
        let now = self.frame_time_ms.unwrap_or(0);
        // However slowly the frames come, a place of the frame before is still in question.
        let previous = self.returns.searched.unwrap_or(now);
        before.retain(|(p, _)| p.seen >= previous || now.saturating_sub(p.seen) <= STALE_POSE_MS);
        let mut places = Vec::new();
        for fit in found {
            let pose = fit.result.pose;
            let away = |p: &Place| p.last.translation.distance(pose.translation);
            let known = (0..before.len())
                .filter(|&i| self.same_place(&before[i].0, &pose, now))
                .min_by(|&a, &b| away(&before[a].0).total_cmp(&away(&before[b].0)));
            let mut place = match known {
                Some(i) => before.swap_remove(i).0,
                // A place that starts clearly weaker than the best one is watched, but does not
                // stand in the way.
                None => Place {
                    last: pose,
                    seen: now,
                    frames: 0,
                    weak: WEAK_FRAMES,
                },
            };
            place.last = pose;
            place.seen = now;
            place.frames += 1;
            let on_par = found[0].score - fit.score <= margin;
            place.weak = if on_par {
                0
            } else {
                (place.weak + 1).min(WEAK_FRAMES)
            };
            places.push(place);
        }
        for (mut place, contradicted) in before {
            place.weak += !found.is_empty() as usize;
            let joined = found
                .iter()
                .any(|f| self.same_place(&place, &f.result.pose, now));
            if !contradicted && !joined && place.weak < WEAK_FRAMES {
                places.push(place);
            }
        }
        places
    }

    /// Whether the scanner is back, and where. A lost frame that fits somewhere only remembers the
    /// place: the pose and the model stay as they are until a second frame agrees and no other
    /// place is left in question.
    pub(super) fn choose_return(&mut self, search: &mut Search) -> Option<Fit> {
        if !search.near.is_empty() {
            self.returns.near = std::mem::take(&mut search.near);
        }
        let refuted = std::mem::take(&mut search.refuted);
        let before = std::mem::take(&mut self.returns.places)
            .into_iter()
            .zip(refuted)
            .collect();
        let places = self.follow_places(before, &search.places, search.margin);
        self.returns.searched = self.frame_time_ms;
        if search.places.is_empty() || search.any_turn {
            self.returns.off_rate += 1;
        } else {
            self.returns.off_rate = 0;
        }
        let Some(&winner) = search.places.first() else {
            self.returns.places = places;
            return None;
        };
        // The second frame need not come from elsewhere: the scanner may be held still. With
        // little support the weak-origin hold still prevents storage.
        let rival = contended(&places);
        if rival || places[0].frames < search.frames {
            let reason = if rival { "ambiguous" } else { "confirming" };
            search.refuse(&winner.result, winner.conflict, reason);
            self.returns.places = places;
            return None;
        }
        Some(winner)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conflict_budget_is_continuous_and_independent_of_inlier_ratio() {
        let t = Tracker::new();
        let far = Transform::from_translation(Vec3::X * 100.);
        let limit = |ms| t.return_conflict_limit(ms, 400, &Transform::default(), &far);
        assert!((limit(STALE_POSE_MS) - limit(STALE_POSE_MS + 1)).abs() < 0.001);
        assert!((limit(2 * STALE_POSE_MS) - 0.025).abs() < 1e-6);
        assert!(limit(STALE_POSE_MS + 500) > limit(2 * STALE_POSE_MS));
    }

    #[test]
    fn short_delay_inside_the_normal_capture_range_keeps_local_tracking() {
        let mut tracker = Tracker::new();
        for i in 0..8 {
            let pose = Transform {
                rotation: Quat::from_rotation_y((i as f32 * 0.5).to_radians()),
                ..Default::default()
            };
            tracker.recent.push(tracker.last_accepted, i * 47, pose);
            tracker.last_accepted = Some((i * 47, pose));
        }
        tracker.frame_time_ms = Some(9 * 47);
        assert!(!tracker.missed_input());
        tracker.lost_frames = 1;
        assert!(tracker.missed_input());
        tracker.lost_frames = 0;
        tracker.frame_time_ms = Some(7 * 47 + STALE_POSE_MS + 1);
        assert!(tracker.missed_input());
        tracker.colour_pose = true;
        assert!(!tracker.missed_input());
        tracker.test_colour_recovery(true);
        assert!(tracker.missed_input());
        tracker.colour_pose = false;
        tracker.set_external_tracking(true);
        assert!(!tracker.missed_input());
        tracker.hint = Some(PoseHint {
            kind: HintKind::Prior,
            pose: Transform::default(),
        });
        assert!(!tracker.missed_input());
    }

    #[test]
    fn a_return_must_have_turned_like_the_platter() {
        let mut t = Tracker::new();
        let at = |deg: f32| Transform {
            rotation: Quat::from_rotation_y(deg.to_radians()),
            ..Default::default()
        };
        t.set_turntable_turn_limit(true);
        assert!(
            !t.turned_unlike_platter(&at(180.), 5000),
            "no turn measured yet"
        );
        for i in 0..30u64 {
            let pose = at(i as f32 * 0.5);
            t.turn_history
                .as_mut()
                .unwrap()
                .push_back((i * 100, pose.rotation));
            t.last_accepted = Some((i * 100, pose));
        }
        t.platter = Platter::measured(t.turn_history.as_ref().unwrap(), 0.01);
        // 5 degrees per second, last seen at 14.5 degrees and 2.9 s.
        let refused = |deg: f32, s: u64| t.turned_unlike_platter(&at(14.5 + deg), 2900 + s * 1000);
        assert!(
            !refused(30., 6) && !refused(0., 6) && !refused(45., 6),
            "slower and faster turns are possible"
        );
        assert!(
            refused(-60., 6) && refused(120., 6),
            "the other faces of a box"
        );
        assert!(
            !refused(180., 36) && refused(0., 36),
            "half a turn on, the opposite side looks like the last view"
        );
        assert!(
            refused(90., 36) && refused(270., 36) && !refused(110., 36),
            "however long the loss, never the next side of a box"
        );
        assert!(!refused(0., 72), "a whole turn");
        // Paused for the last 30 of the 36 seconds: the platter may have stood still for those.
        t.paused_ms = 30_000;
        let refused = |deg: f32, s: u64| t.turned_unlike_platter(&at(14.5 + deg), 2900 + s * 1000);
        assert!(
            !refused(30., 36) && !refused(180., 36),
            "stopped for the pause, or not"
        );
        assert!(refused(270., 36) && refused(-60., 36));
        t.set_turntable_turn_limit(false);
        assert!(
            !t.turned_unlike_platter(&at(134.5), 8900),
            "handheld passes are not limited"
        );
    }

    #[test]
    fn the_timed_starts_keep_their_short_history() {
        let mut h = History::default();
        let mut previous = None;
        for i in 0..100u64 {
            // Even times until the last frames, which come twice as slowly.
            let ms = if i < 92 {
                i * 50
            } else {
                4550 + (i - 91) * 100
            };
            let pose = Transform::from_translation(Vec3::X * ms as f32 * 0.01);
            h.push(previous, ms, pose);
            previous = Some((ms, pose));
        }
        assert_eq!(h.0.len(), POSE_HISTORY);
        assert_eq!(h.interval(), Some(100));
        let (ms, _) = previous.unwrap();
        for span in [2, MIN_SUPPORT_HISTORY, POSE_HISTORY] {
            let x = h.predict(ms + 3000, span).unwrap().translation.x;
            assert!((x - (ms + 3000) as f32 * 0.01).abs() < 0.01, "{span}: {x}");
        }
    }

    #[test]
    fn two_half_steps_preserve_an_off_axis_orbit_and_axial_travel() {
        let delta = Transform {
            rotation: Quat::from_rotation_y(0.7),
            translation: Vec3::new(33., 2., -10.),
            scale: Vec3::ONE,
        };
        let half = fractional_step(delta, 0.5);
        let reconstructed = compose(&half, &half);
        assert!(reconstructed.translation.distance(delta.translation) < 1e-4);
        assert!(reconstructed.rotation.abs_diff_eq(delta.rotation, 1e-5));
    }

    fn found(places: &[(f32, f32)]) -> Search {
        let fit = |&(x, score): &(f32, f32)| Fit {
            result: AlignResult {
                pose: Transform::from_translation(Vec3::X * x),
                inliers: 1000,
                inlier_ratio: 0.9,
                rmse_mm: 0.2,
            },
            conflict: 0.,
            score,
        };
        Search {
            places: places.iter().map(fit).collect(),
            margin: 0.05,
            ..Default::default()
        }
    }

    /// Frames 5 s after the loss, `dt` ms apart, each with the places it fits (x, score). Returns
    /// the frame that is accepted and where.
    fn first_return(dt: u64, frames: &[Vec<(f32, f32)>]) -> Option<(usize, f32)> {
        let mut t = Tracker::new();
        t.last_accepted = Some((0, Transform::default()));
        frames.iter().enumerate().find_map(|(i, places)| {
            t.frame_time_ms = Some(5000 + dt * i as u64);
            let mut search = found(places);
            search.refuted = vec![false; t.returns.places.len()];
            let fit = t.choose_return(&mut search)?;
            Some((i, fit.result.pose.translation.x))
        })
    }

    #[test]
    fn a_rival_that_one_frame_misses_is_still_a_rival() {
        // Two places as good as each other; from frame 6 on only one of them is found.
        let twice = |i: usize| vec![(500. + 5. * i as f32, 0.9), (1500. + 5. * i as f32, 0.88)];
        let mut frames: Vec<_> = (0..12).map(twice).collect();
        assert_eq!(first_return(47, &frames), None);
        frames[6].pop();
        assert_eq!(first_return(47, &frames), None, "missing once");
        for f in &mut frames[7..] {
            f.truncate(1);
        }
        assert_eq!(
            first_return(47, &frames),
            Some((8, 540.)),
            "gone for three frames"
        );
    }

    #[test]
    fn a_clearly_weaker_place_does_not_stand_in_the_way() {
        let at =
            |i: usize, score| vec![(500. + 5. * i as f32, 0.9), (1500. + 5. * i as f32, score)];
        let weak: Vec<_> = (0..6).map(|i| at(i, 0.7)).collect();
        assert_eq!(first_return(47, &weak), Some((1, 505.)));
        // As good at first, clearly weaker from frame 2 on.
        let fades: Vec<_> = (0..6)
            .map(|i| at(i, if i < 2 { 0.88 } else { 0.7 }))
            .collect();
        assert_eq!(first_return(47, &fades), Some((4, 520.)));
    }

    #[test]
    fn a_place_is_recognised_by_motion_per_time() {
        for (dt, step, known) in [
            (47, 10., true),
            (150, 30., true),
            (190, 40., true),
            (47, 40., false),
            (500, 60., false),
        ] {
            let frames: Vec<_> = (0..2)
                .map(|i| vec![(500. + step * i as f32, 0.9)])
                .collect();
            assert_eq!(
                first_return(dt, &frames).is_some(),
                known,
                "{step} mm in {dt} ms"
            );
        }
    }

    #[test]
    fn a_place_counts_only_frames_in_a_row() {
        // A frame that contradicts the place in between, or a long time without one.
        for (between, contradicted, back) in
            [(50, false, true), (50, true, false), (1500, false, false)]
        {
            let mut t = Tracker::new();
            t.last_accepted = Some((0, Transform::default()));
            t.frame_time_ms = Some(5000);
            assert!(
                t.choose_return(&mut found(&[(500., 0.9)])).is_none(),
                "one frame is not enough"
            );
            t.frame_time_ms = Some(5000 + between);
            let mut nothing = found(&[]);
            nothing.refuted = vec![contradicted];
            assert!(t.choose_return(&mut nothing).is_none());
            t.frame_time_ms = Some(5050 + between);
            let mut again = found(&[(500., 0.9)]);
            again.refuted = vec![false; t.returns.places.len()];
            assert_eq!(
                t.choose_return(&mut again).is_some(),
                back,
                "{between} ms, contradicted: {contradicted}"
            );
        }
    }

    #[test]
    fn two_fits_in_one_place_are_one_place() {
        let t = Tracker::new();
        let places = t.distinct(found(&[(500., 0.8), (510., 0.9), (900., 0.7)]).places, 9);
        let x: Vec<f32> = places.iter().map(|p| p.result.pose.translation.x).collect();
        assert_eq!(x, [510., 900.], "the best fit of each, best first");
    }

    #[test]
    fn a_place_must_be_reachable_in_the_time() {
        let mut t = Tracker::new();
        t.last_accepted = Some((0, Transform::default()));
        t.frame_time_ms = Some(200);
        assert!(t.reachable(&Transform::from_translation(Vec3::X * 40.)));
        assert!(!t.reachable(&Transform::from_translation(Vec3::X * 500.)));
    }

    #[test]
    fn the_search_starts_where_the_frames_before_led() {
        let mut t = Tracker::new();
        let at = |x: f32| Transform::from_translation(Vec3::X * x);
        for i in 0..20u64 {
            t.recent.push(t.last_accepted, 50 * i, at(2. * i as f32));
            t.last_accepted = Some((50 * i, at(2. * i as f32)));
        }
        t.returns.near = vec![at(-300.)];
        let starts = t.gap_starts(&[(Vec3::ZERO, Vec3::Y)], at(38.), 2950, true);
        let has = |x: f32| starts.iter().any(|p| (p.translation.x - x).abs() < 0.1);
        assert!(has(38.), "the last pose");
        assert!(has(118.), "the motion carried on for two seconds");
        assert!(has(-300.), "where the last lost frame fitted");
        assert!(!has(58.));
        t.set_turntable_turn_limit(true);
        t.paused_ms = 1500;
        let starts = t.gap_starts(&[(Vec3::ZERO, Vec3::Y)], at(38.), 2950, true);
        let has = |x: f32| starts.iter().any(|p| (p.translation.x - x).abs() < 0.1);
        assert!(
            has(58.) && has(118.),
            "the platter stood still for the pause, or not"
        );
    }

    #[test]
    fn on_a_platter_the_search_starts_at_the_side_that_should_be_in_view() {
        let turned = |deg: f32| Transform {
            rotation: Quat::from_rotation_z(deg.to_radians()),
            ..Default::default()
        };
        let mut t = Tracker::new();
        t.set_turntable_turn_limit(true);
        t.platter = Some(Platter {
            axis: Vec3::Z,
            deg_per_ms: 0.01,
        });
        t.last_accepted = Some((9000, turned(340.)));
        t.keyframes = (0..18)
            .map(|i| {
                Keyframe::from_data(crate::KeyframeData {
                    id: i,
                    pose: turned(20. * i as f32),
                    rmse_mm: 0.1,
                    visibility_conflict: 0.,
                    new_points: 0,
                    discarded: false,
                    keyframe: true,
                    imu: None,
                    centroid: Vec3::Y,
                    points: Vec::new(),
                    view: None,
                    registration: Vec::new(),
                    coarse_voxels: None,
                })
            })
            .collect();
        // 40 degrees later.
        let starts =
            |t: &Tracker| t.gap_starts(&[(Vec3::ZERO, Vec3::Y)], turned(340.), 13_000, true);
        let at = |starts: &[Transform], deg: f32| {
            let rotation = turned(deg).rotation;
            starts
                .iter()
                .any(|p| p.rotation.angle_between(rotation) < 0.02)
        };
        assert!(at(&starts(&t), 20.) && t.every_side_known());
        for k in &mut t.keyframes[..4] {
            k.discarded = true;
        }
        assert!(!at(&starts(&t), 20.) && !t.every_side_known());
    }

    #[test]
    fn a_frame_is_doubted_only_if_it_is_rough_and_off_course() {
        let fit = |rmse, stray| Quality {
            rmse,
            stray,
            inliers: 800,
            agreement: 0.95,
        };
        let mut returns = Returns::default();
        for i in 0..MIN_SUPPORT_HISTORY {
            assert!(!returns.out_of_line(&fit(0.9, 9.)), "too little to compare");
            let even = i as f32 / MIN_SUPPORT_HISTORY as f32;
            returns.record(fit(0.2 + 0.02 * even, 0.5 + 0.2 * even));
        }
        assert!(returns.out_of_line(&fit(0.4, 5.)));
        assert!(!returns.out_of_line(&fit(0.4, 0.5)), "only rougher");
        assert!(!returns.out_of_line(&fit(0.2, 5.)), "only off course");
    }

    /// 55 of 100 points lie on known surface.
    #[test]
    fn a_low_relief_must_be_explained_clearly() {
        let at = |i: usize| Vec3::new((i % 10) as f32 * 5., 250. + (i % 3) as f32, i as f32);
        let on: Vec<_> = (0..55).map(at).collect();
        let target = PlaneTarget::new(on, vec![-Vec3::Y; 55]);
        let mut shape = OffPlane {
            points: (0..100)
                .map(|i| at(i) - Vec3::Y * if i < 55 { 0. } else { 100. })
                .map(|p| (p, -Vec3::Y))
                .collect(),
            heights: vec![3.; 100],
            fine: false,
        };
        let explained = |shape: &OffPlane| shape.explained(&target, &Transform::default(), 2.);
        assert!(explained(&shape));
        shape.fine = true;
        assert!(!explained(&shape), "that may be chance");
        shape.points.truncate(60);
        shape.heights.truncate(60);
        assert!(explained(&shape));
        shape.points.truncate(40);
        assert!(!explained(&shape), "too few to say anything");
    }

    /// The frame fits at the origin on the surface from before a doubt; it was found elsewhere on
    /// the surface with what was stored since.
    #[test]
    fn the_surface_from_before_decides_only_where_it_is_clearly_better() {
        let wave = |x: f32, z: f32| {
            let y = 4. * (0.13 * x).sin() + 3. * (0.17 * z + 0.05 * x).cos();
            Vec3::new(x, 250. + y, z)
        };
        let surface = |reach: i32| -> Vec<(Vec3, Vec3)> {
            let at = |i: i32, j: i32| (2.5 * i as f32, 2.5 * j as f32);
            let cells = (-reach..=reach).flat_map(|i| (-20..=20).map(move |j| at(i, j)));
            cells
                .map(|(x, z)| {
                    let (u, v) = (
                        wave(x + 0.1, z) - wave(x - 0.1, z),
                        wave(x, z + 0.1) - wave(x, z - 0.1),
                    );
                    (wave(x, z), u.cross(v).normalize())
                })
                .collect()
        };
        let target = |points: &[(Vec3, Vec3)]| {
            PlaneTarget::new(
                points.iter().map(|p| p.0).collect(),
                points.iter().map(|p| p.1).collect(),
            )
        };
        let (known, mut frame) = (surface(30), surface(14));
        for (i, (p, _)) in frame.iter_mut().enumerate() {
            p.y += if i % 2 == 0 { 0.2 } else { -0.2 };
        }
        let taken_back = |at: Vec3, rmse: f32, before: &[(Vec3, Vec3)]| {
            let mut t = Tracker::new();
            t.registration_limit = 50;
            for _ in 0..MIN_SUPPORT_HISTORY {
                t.returns.record(Quality {
                    rmse: 0.2,
                    inliers: 800,
                    agreement: 0.95,
                    stray: 0.5,
                });
            }
            t.doubt(target(before));
            t.last_accepted = Some((0, Transform::default()));
            // What the frames in doubt stored explains the frame where it was found.
            let mut whole = before.to_vec();
            whole.extend(frame.iter().map(|&(p, n)| (p + at, n)));
            let found = AlignResult {
                pose: Transform::from_translation(at),
                inliers: frame.len(),
                inlier_ratio: 1.,
                rmse_mm: rmse,
            };
            t.refuted(&frame, &target(&whole), &found)
                .map(|(fit, first)| {
                    assert_eq!(first, t.next_keyframe_id);
                    fit.pose.translation.length()
                })
        };
        let off = Vec3::new(4., 12., 3.);
        assert!(taken_back(off, 0.6, &known).is_some_and(|mm| mm < 0.2));
        assert!(
            taken_back(off, 0.2, &known).is_none(),
            "as good as the frames before"
        );
        assert!(
            taken_back(off, 0.22, &known).is_none(),
            "hardly worse there"
        );
        assert!(
            taken_back(Vec3::X * 0.5, 0.6, &known).is_none(),
            "the same place, only rough"
        );
        let little: Vec<_> = known.iter().copied().filter(|(p, _)| p.x > 5.).collect();
        assert!(
            taken_back(off, 0.6, &little).is_none(),
            "a side that the pass did not know"
        );
    }

    #[test]
    fn a_new_device_clock_forgets_the_places_and_the_platter() {
        let mut t = Tracker::new();
        t.set_turntable_turn_limit(true);
        t.last_accepted = Some((9000, Transform::default()));
        t.platter = Some(Platter {
            axis: Vec3::Z,
            deg_per_ms: 0.01,
        });
        t.returns.places = vec![Place {
            last: Transform::default(),
            seen: 9000,
            frames: 1,
            weak: 0,
        }];
        t.set_frame_context(1, 9050, false);
        assert!(t.returns.pending() && t.platter.is_some());
        t.set_frame_context(1, 50, false);
        assert!(!t.returns.pending() && t.platter.is_none());
    }
}
