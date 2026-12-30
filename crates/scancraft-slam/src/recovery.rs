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
/// pass takes them in turns. The fits run on a sample of the frame ([`sampled`]), so a group is
/// bounded work however large the frame is.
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

/// Sides of the object one lost frame is started from ([`Tracker::rolled_starts`]), and how far
/// apart they are at least.
const ROLLED_SIDES: usize = 12;
const ROLLED_SIDE_DEG: f32 = 10.;

/// Share of the model's visible side that may lie beside the object's outline at a place found again.
/// On two recordings 2 % (median) did at 926 right places, at most 12 % at 95 % of them, and 33 %
/// (median) at 2 732 wrong ones.
const MAX_BESIDE: f32 = 0.15;
/// How far beside the outline a point is clearly not on the object (mm): the outline of a frame between
/// two answers of the live AI is what both have in common, and the cameras see the edge from two sides.
const OUTSIDE_MM: f32 = 8.;
/// Model points looked at for that.
const OUTLINE_POINTS: usize = 2000;
/// Frames over which the usual share of the known print is taken, the share from which it says anything,
/// and the printed points that a side needs for that.
const PRINT_FRAMES: usize = 40;
const USUAL_PRINT: f32 = 0.06;
const PRINT_POINTS: usize = 30;
/// Part of the usual share that a place found again has to show. On a recorded part 22 % was usual;
/// right places showed 10 % (median), wrong ones 0.2 % and up to 3 %.
const LEAST_PRINT: f32 = 0.15;
/// Frames followed without storing them after a longer loss. In eight live runs on two recordings the
/// places half a turn off that nothing refused lasted one to three.
pub(super) const TRIAL_FRAMES: u8 = 6;
/// See [`Doubt`]: the turn from the last place (radians) and the residual, over the usual one, that
/// start it; the median residual of so many frames that ends it; and the frames it may last after the
/// first.
const DOUBT_TURN: f32 = 5. * std::f32::consts::PI / 180.;
const DOUBT_FIT: f32 = 1.6;
const SETTLED_FIT: f32 = 1.25;
pub(super) const SETTLED_FRAMES: usize = 3;
pub(super) const DOUBT_FRAMES: u8 = 20;

/// The object as an ellipse in the picture (sensor frame, seen along +Y).
#[derive(Clone, Copy)]
struct Outline {
    centre: Vec3,
    /// Spread along the long side, the short side and the viewing direction, mm.
    size: [f32; 3],
    /// Direction of the long side in the picture; it means something only where one side is `long`.
    angle: f32,
    long: bool,
}

impl Outline {
    fn of(points: impl Iterator<Item = Vec3> + Clone) -> Option<Self> {
        let n = points.clone().count();
        if n < 3 {
            return None;
        }
        let centre = points.clone().sum::<Vec3>() / n as f32;
        let (mut xx, mut xz, mut zz, mut yy) = (0f32, 0f32, 0f32, 0f32);
        for d in points.map(|p| p - centre) {
            (xx, xz, zz, yy) = (xx + d.x * d.x, xz + d.x * d.z, zz + d.z * d.z, yy + d.y * d.y);
        }
        let (mean, apart) = ((xx + zz) / 2., ((xx - zz) / 2.).hypot(xz));
        let size = [mean + apart, mean - apart, yy].map(|v| (v.max(0.) / n as f32).sqrt().max(1.));
        Some(Self { centre, size, angle: 0.5 * (2. * xz).atan2(xx - zz), long: size[0] > 1.2 * size[1] })
    }

    /// How differently large two outlines are.
    fn unlike(&self, other: &Self) -> f32 {
        self.size.iter().zip(&other.size).map(|(a, b)| (a / b).ln().abs()).sum()
    }
}

/// The object alone turned quickly and suddenly fits much worse than usual: this may be the wrong
/// place. Turned fast by hand, a recorded part was laid 17 to 25 degrees off within three pictures and
/// followed there. In 36 live runs every wrong place began like this (9 of 9). Right ones fitted as
/// usual again after 7 frames (median; 95 % within 18), wrong ones never did. The frames until then
/// are followed, not stored; after [`DOUBT_FRAMES`] the tracker goes on from the last sure place.
pub(super) struct Doubt {
    usual_mm: f32,
    fits: Vec<f32>,
    frames: u8,
    /// The last sure place with its device time.
    before: (u64, Transform),
}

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

    fn forget_after(&mut self, ms: u64) {
        self.0.retain(|(t, _)| *t <= ms);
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

    #[cfg(test)]
    pub fn rate(&self) -> f32 {
        self.deg_per_ms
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
        if !self.enough() {
            return false;
        }
        // Use the very same f32 comparison on both bounds. As soon as
        // all remaining outcomes agree, further queries cannot change it.
        let n = self.points.len();
        let passes = |on: usize| on as f32 / n as f32 - margin >= OFF_PLANE_SHARE;
        let mut on = 0;
        for (i, p) in self.points.iter().enumerate() {
            if point_to_plane::offset(p, target, pose, gate).is_some_and(|along| along <= 0.5 * self.heights[i]) {
                on += 1;
            }
            if i % 32 == 31 {
                if passes(on) { return true; }
                if !passes(on + (n - i - 1)) { return false; }
            }
        }
        passes(on)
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
    /// Turntable, after a pause: places that the platter's rate excludes, but that fit like the best
    /// one. The user may have turned the platter by hand, so they stand against it. None is taken.
    rivals: Vec<Fit>,
    /// A place is clearly weaker than another when its score is lower by more than this.
    margin: f32,
    /// For each place of the frames before ([`Returns::places`]): this frame contradicts it.
    refuted: Vec<bool>,
    /// Handheld: every full fit with enough support, accepted or not.
    near: Vec<Transform>,
    /// Turntable: the places were searched wherever the platter may have turned to.
    pub any_turn: bool,
    /// Frames that must agree on a place.
    frames: usize,
    /// Groups of stored views ([`Tracker::screen`]) that must have been tried before a place is
    /// taken, and whether this frame tried one.
    groups: usize,
    screened: bool,
    /// Result of [`Tracker::sides_alike`] computed during this search, to cache on the tracker.
    alike: Option<bool>,
    pub reason: &'static str,
    pub inliers: usize,
    pub rmse: f32,
    pub conflict: f32,
}

impl Default for Search {
    fn default() -> Self {
        Self {
            places: Vec::new(),
            rivals: Vec::new(),
            margin: 0.,
            refuted: Vec::new(),
            near: Vec::new(),
            any_turn: false,
            frames: 2,
            groups: 0,
            screened: false,
            alike: None,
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
    /// How much of the view at a place may contradict the pass, `elapsed` ms after its last pose.
    /// Elsewhere hardly anything: there a contradiction is what tells a wrong place from the right
    /// one. Where the pass was (`there`) as much as for any re-lock, because the likelier cause is a
    /// thing put down or taken away.
    fn return_conflict_limit(&self, elapsed: u64, n: usize, there: bool) -> f32 {
        let normal = self
            .config
            .relocalize_max_visibility_conflict
            .min(self.config.max_visibility_conflict);
        if there {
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

    /// Color tracking of the object alone ([`Tracker::set_object_only`]): it is tracked by colour,
    /// but finds its place by shape after a loss. (Fitted by shape all the time, a round vase drifted
    /// four times as far.)
    pub(super) fn colour_object(&self) -> bool {
        self.object_only
            && self.colour_pose
            && !self.external_tracking
            && !self.pose_led
            && self.config.dense_marker.is_none()
    }

    pub(super) fn missed_input(&self) -> bool {
        if !(self.geometry_motion() || self.colour_object())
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
        if self.object_only && self.lost_frames != 0 {
            starts.extend(self.rolled_starts(source));
        }
        starts
    }

    /// Starts for an object turned by hand: it comes back rolled in the picture, as no scanner held
    /// by hand does. From the stored views whose outline has the size of the frame's, turned in the
    /// picture until the long sides agree, either way round; a view without a long side at every
    /// 60 degrees. The next group of views on every lost frame.
    fn rolled_starts(&self, source: &[(Vec3, Vec3)]) -> Vec<Transform> {
        let Some(frame) = Outline::of(source.iter().map(|(p, _)| *p)) else { return Vec::new() };
        let mut views: Vec<(f32, &Keyframe, Outline)> = self
            .keyframes
            .iter()
            .filter(|k| k.keyframe && !k.discarded)
            .filter_map(|k| {
                let points: Vec<_> = k.stored_points().collect();
                let outline = Outline::of(points.iter().step_by(1 + points.len() / 300).map(|p| p.p.into()))?;
                Some((outline.unlike(&frame), k, outline))
            })
            .collect();
        views.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut sides: Vec<(&Keyframe, Outline)> = Vec::new();
        for (_, k, outline) in views {
            // Rolled views of one side are one side.
            let looks = |k: &Keyframe| k.pose.rotation * Vec3::Y;
            if !sides.iter().any(|(s, _)| looks(s).angle_between(looks(k)) < ROLLED_SIDE_DEG.to_radians()) {
                sides.push((k, outline));
            }
        }
        let groups = sides.len().div_ceil(ROLLED_SIDES).max(1);
        let turns = std::f32::consts::TAU / 6.;
        sides
            .chunks(ROLLED_SIDES)
            .nth((self.lost_frames - 1) % groups)
            .into_iter()
            .flatten()
            .flat_map(|(k, view)| {
                let long = frame.long && view.long;
                let (first, step, n) = if long { (frame.angle - view.angle, std::f32::consts::PI, 2) } else { (0., turns, 6) };
                (0..n).map(move |i| {
                    let rotation = k.pose.rotation * Quat::from_rotation_y(first + i as f32 * step);
                    let translation = k.pose.transform_point3(view.centre) - rotation * frame.centre;
                    Transform { rotation, translation, scale: Vec3::ONE }
                })
            })
            .collect()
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

    /// Whether the model at `pose` would stick out beside the object ([`Tracker::set_beside_object`]).
    /// What something nearer hides (a hand) says nothing.
    pub(super) fn sticks_out(&self, pose: &Transform, (depth, k): (&DepthMap, PinholeIntrinsics)) -> bool {
        let Some(beside) = self.beside_object.as_ref() else { return false };
        let to_sensor = pose.inverse();
        let surfels = self.registration_model.surfels();
        let (mut seen, mut out) = (0usize, 0usize);
        for s in surfels.iter().step_by(surfels.len().div_ceil(OUTLINE_POINTS).max(1)) {
            let p = to_sensor.transform_point3(s.position);
            if (to_sensor.rotation * s.normal).dot(p) >= 0. || p.y <= 1. {
                continue;
            }
            let (u, v) = ((k.fx * p.x / p.y + k.cx).round(), (k.fy * -p.z / p.y + k.cy).round());
            if u < 0. || v < 0. || u >= depth.width as f32 || v >= depth.height as f32 {
                continue;
            }
            let measured = depth.data[v as usize * depth.width as usize + u as usize] as f32 * depth.scale_mm;
            if measured > 0. && measured < p.y - 8. {
                continue;
            }
            seen += 1;
            let far = if measured == 0. || measured > p.y + 8. { beside(p) } else { 0. };
            out += usize::from(far > OUTSIDE_MM);
        }
        out as f32 > MAX_BESIDE * seen as f32
    }

    /// Why the colour picture shows that the object is not at `pose`, a place found again.
    pub(super) fn picture_refuses(&self, pose: &Transform, depth: (&DepthMap, PinholeIntrinsics)) -> Option<&'static str> {
        if self.sticks_out(pose, depth) {
            Some("outline")
        } else {
            self.other_print(pose).then_some("print")
        }
    }

    /// Whether another print is at `pose` than the one known there ([`Tracker::set_known_print`]). Which
    /// share of it is found again depends on the object: on a plain one next to nothing, and nothing
    /// follows. A side that the pass has not seen from there says nothing either.
    fn other_print(&self, pose: &Transform) -> bool {
        let Some(print) = self.known_print.as_ref().filter(|_| self.print_shares.len() >= PRINT_FRAMES / 2) else { return false };
        let mut shares: Vec<f32> = self.print_shares.iter().copied().collect();
        let mid = shares.len() / 2;
        let usual = *shares.select_nth_unstable_by(mid, f32::total_cmp).1;
        if usual < USUAL_PRINT {
            return false;
        }
        let (expected, found) = print(pose);
        expected >= PRINT_POINTS && (found as f32) < LEAST_PRINT * usual * expected as f32
    }

    /// Whether the object was out of sight for longer, or is somewhere else at `pose` than before.
    pub(super) fn long_lost(&self, pose: &Transform) -> bool {
        self.last_accepted.zip(self.frame_time_ms).is_some_and(|((ms, last), now)| now.saturating_sub(ms) > STALE_POSE_MS || large_pose_step(&last, pose))
    }

    /// Starts, continues or ends the [`Doubt`] about the place this frame is about to get.
    pub(super) fn judge_fit(&mut self, pose: &Transform, rmse: f32, returned: bool) {
        if !self.object_only {
            return;
        }
        if self.doubt.is_none() {
            let (Some(usual_mm), Some((ms, last))) = (self.returns.fits.median(), self.last_accepted) else { return };
            if returned || rmse <= DOUBT_FIT * usual_mm || last.rotation.angle_between(pose.rotation) <= DOUBT_TURN {
                return;
            }
            self.doubt = Some(Doubt { usual_mm, fits: Vec::new(), frames: 0, before: (ms, last) });
        }
        let Some(doubt) = &mut self.doubt else { return };
        if returned {
            // Found anew: judged from the start, against the same usual fit.
            (doubt.frames, doubt.fits) = (1, Vec::new());
        }
        doubt.fits.push(rmse);
        let n = doubt.fits.len();
        if n >= SETTLED_FRAMES {
            let mut last: Vec<f32> = doubt.fits[n - SETTLED_FRAMES..].to_vec();
            let median = *last.select_nth_unstable_by(SETTLED_FRAMES / 2, f32::total_cmp).1;
            if median <= SETTLED_FIT * doubt.usual_mm {
                self.doubt = None;
            }
        }
    }

    /// A place that stayed doubtful too long is given up: this frame is searched like the first one
    /// after a loss that began at the last sure place.
    pub(super) fn end_long_doubt(&mut self) {
        let Some(doubt) = &mut self.doubt else { return };
        doubt.frames += 1;
        if doubt.frames <= DOUBT_FRAMES {
            return;
        }
        let (ms, pose) = doubt.before;
        self.doubt = None;
        self.unconfirmed = None;
        self.returns.clear_pending();
        self.recent.forget_after(ms);
        self.last_accepted = Some((ms, pose));
        self.current_pose = pose;
        self.imu_at_pose = None;
        self.velocity = Transform::default();
        self.lost_frames = self.lost_frames.max(1);
        self.state = TrackingState::Lost;
        log::info!("place given up time={:?}: it never fitted as usual", self.frame_time_ms);
    }

    /// Notes how much of the known print the frame just placed shows.
    pub(super) fn record_print(&mut self) {
        let _s = scancraft_core::prof::span("slam.record_print");
        let Some((expected, found)) = self.known_print.as_ref().map(|p| p(&self.current_pose)) else { return };
        if expected >= PRINT_POINTS {
            if self.print_shares.len() == PRINT_FRAMES {
                self.print_shares.pop_front();
            }
            self.print_shares.push_back(found as f32 / expected as f32);
        }
    }

    /// Whether a fit has the support of a place found again.
    fn enough_support(&self, fit: &AlignResult) -> bool {
        let least = self.config.relocalize_min_inlier_ratio;
        fit.inlier_ratio >= least.max(self.config.min_inlier_ratio)
    }

    /// The support a fit must have when it ran on `fit_len` of the frame's `full_len` points: the
    /// same share of the points, so capping a large frame ([`search_points`]) neither loosens nor
    /// tightens the gate.
    pub(super) fn search_support(&self, limit: usize, fit_len: usize, full_len: usize) -> usize {
        if full_len == 0 || fit_len >= full_len {
            limit
        } else {
            (limit * fit_len).div_ceil(full_len)
        }
    }

    /// Turntable: the best fit next to `fit`. A round part resists a turn about its axis so little
    /// that a fit stops several millimetres beside a better place. So start again a few millimetres
    /// on in the direction that the surface resists least, and go on from the best. Not by hand: the
    /// side in view may be one that the pass does not know, and the best of many fits beside a wrong
    /// place passes the limits too (a recording came back 58 degrees off).
    pub(super) fn beside(
        &self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        fit: AlignResult,
        scale: f32,
    ) -> AlignResult {
        use rayon::prelude::*;
        let _span = scancraft_core::prof::span("slam.beside");
        if self.turn_history.is_none() {
            return fit;
        }
        let gates = &self.config.gates_mm;
        let fine = &gates[gates.len().saturating_sub(2)..];
        let Some(&gate) = fine.last() else {
            return fit;
        };
        // Trials run on at most [`BESIDE_POINTS`] points so a large frame stays bounded; a shift
        // that improves on the initial fit is polished once on every point and kept only if it
        // wins there too. On a small frame nothing changes.
        let trial_owned;
        let trial: &[(Vec3, Vec3)] = if source.len() > BESIDE_POINTS {
            trial_owned = search_points(source, BESIDE_POINTS);
            &trial_owned
        } else {
            source
        };
        let value = |pts: &[(Vec3, Vec3)], fit: &AlignResult| {
            let inlier_ratio = point_to_plane::agreement(pts, target, &fit.pose, gate);
            evidence(
                &AlignResult {
                    inlier_ratio,
                    ..*fit
                },
                0.,
                scale,
            )
        };
        let mut best = (value(trial, &fit), fit);
        let mut moved = false;
        for _ in 0..BESIDE_ROUNDS {
            let Some(weakest) = point_to_plane::weakest(trial, target, &best.1.pose, gate) else {
                break;
            };
            let fits: Vec<_> = BESIDE_MM
                .par_iter()
                .map(|&mm| {
                    self.count_search_fit();
                    let start = weakest.moved(&best.1.pose, mm);
                    let iterations = self.config.iterations_per_gate;
                    let fit = point_to_plane::settled(trial, target, start, fine, iterations);
                    (value(trial, &fit), fit)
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
            moved = true;
        }
        if moved && trial.len() < source.len() {
            // The polish and its judgement run on at most [`SEARCH_FIT_POINTS`] points too, so a
            // large frame stays bounded; on a small frame this is every point, as before.
            let work_owned;
            let work: &[(Vec3, Vec3)] = if source.len() > SEARCH_FIT_POINTS {
                work_owned = search_points(source, SEARCH_FIT_POINTS);
                &work_owned
            } else {
                source
            };
            let polished =
                point_to_plane::settled(work, target, best.1.pose, fine, self.config.iterations_per_gate);
            self.count_search_fit();
            if self.enough_support(&polished) && self.reachable(&polished.pose) && value(work, &polished) > value(work, &fit) {
                return polished;
            }
            return fit;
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
        if starts.is_empty() {
            return Vec::new();
        }
        let sample = sampled(source);
        let group = starts.len().min(SCREENED_VIEWS);
        let first = attempt * group;
        let noise = self.config.max_rmse_mm.max(f32::EPSILON);
        let iterations = self.config.iterations_per_gate;
        let gates = &self.config.gates_mm;
        let fine_gate = gates.last().copied();
        let min_ratio = self.config.min_inlier_ratio;
        let mut fits: Vec<(f32, Transform)> = (0..group)
            .into_par_iter()
            .filter_map(|i| {
                self.count_search_fit();
                let start = starts[(first + i) % starts.len()];
                // Fast pass first (no extra +20 fine iterations on non-matching starts);
                // only settle starts that actually come near the acceptance bar.
                let mut fit = point_to_plane::align(&sample, target, start, gates, iterations);
                if fit.inlier_ratio < 0.8 * min_ratio || fit.rmse_mm > 1.5 * noise {
                    return None;
                }
                if let Some(gate) = fine_gate {
                    fit = point_to_plane::settled(&sample, target, fit.pose, &[gate], iterations);
                }
                if fit.inlier_ratio < min_ratio || fit.rmse_mm > noise {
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

    /// Searches the place of a frame that comes after missing or lost ones: many starts on a
    /// sample of the frame, then the best distinct places with the whole frame.
    pub(super) fn recover_gap(
        &self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        depth: (&DepthMap, PinholeIntrinsics),
        alike_check: &mut Option<AlikeCheck>,
    ) -> Search {
        use rayon::prelude::*;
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
        let usual = self.returns.fits.limit().max(rounding);
        let fence = usual * RETURN_RESIDUAL;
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
        let views: Vec<_> = if stale {
            self.older_views().into_iter().map(|(inv, view)| (inv.to_mat4(), view)).collect()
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
        // By hand, what is left of a scene where something was moved fits as well as before. A place
        // that needs the wider residual too is another side that looks alike (a simulated part came
        // back half a turn off).
        let conflict_limit = |fit: &AlignResult| {
            let there = !large_pose_step(&last, &fit.pose) && (turntable || fit.rmse_mm <= usual);
            self.return_conflict_limit(elapsed, sample.len(), there)
        };
        let only_flat =
            |pose: &Transform| needs_shape(pose) && !shape.explained(target, pose, gate);

        // If no start explains the sample, start again from other stored views, also from the
        // camera positions themselves.
        let mut fits = Vec::new();
        let mut tried: Vec<Transform> = Vec::new();
        let mut sampled_fits = Vec::new();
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
            let before = tried.len();
            for start in starts {
                if !tried.iter().any(|p| {
                    p.translation.distance(start.translation) < 0.1 * gate
                        && p.rotation.angle_between(start.rotation) < 1e-4
                }) {
                    tried.push(start);
                }
            }
            // Every plausible start needs its visibility check. Run it
            // alongside other starts, then judge them in their original
            // order. Refusals still need visibility only on a new best.
            let checked: Vec<_> = tried[before..]
                .par_iter()
                .map(|start| {
                    self.count_search_fit();
                    let fit = settled(&sample, *start);
                    let explains = fit.inlier_ratio >= self.config.min_inlier_ratio
                        && fit.rmse_mm <= noise
                        && self.reachable(&fit.pose);
                    let unlike = stale && self.turned_unlike_platter(&fit.pose, now);
                    let conflict = (explains && !unlike).then(|| conflict_at(&fit.pose));
                    (fit, explains, unlike, conflict)
                })
                .collect();
            for (fit, explains, unlike, checked_conflict) in checked {
                if !self.returns.places.is_empty() {
                    sampled_fits.push(fit);
                }
                let fits_here = explains && !unlike;
                let best_refused = fit.inliers > search.inliers;
                if !fits_here && !best_refused {
                    continue;
                }
                let conflict = checked_conflict.unwrap_or_else(|| conflict_at(&fit.pose));
                if best_refused {
                    let reason = if explains && unlike { "turn" } else { "no_fit" };
                    search.refuse(&fit, conflict, reason);
                }
                if let Some(reason) = fits_here.then(|| self.picture_refuses(&fit.pose, depth)).flatten() {
                    if best_refused {
                        search.refuse(&fit, conflict, reason);
                    }
                } else if fits_here {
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
            .par_iter()
            .map(|place| {
                self.count_search_fit();
                // A stale gap starts at previous places too. Reuse that
                // exact fit, never one from a nearby deduplicated start.
                let fit = tried.iter().position(|p| {
                    p.translation.to_array().map(f32::to_bits) == place.last.translation.to_array().map(f32::to_bits)
                        && p.rotation.to_array().map(f32::to_bits) == place.last.rotation.to_array().map(f32::to_bits)
                        && p.scale.to_array().map(f32::to_bits) == place.last.scale.to_array().map(f32::to_bits)
                }).map_or_else(|| settled(&sample, place.last), |i| sampled_fits[i]);
                self.same_place(place, &fit.pose, now)
                    && (conflict_at(&fit.pose).max(seen_through(&fit.pose)) > conflict_limit(&fit)
                        || !self.reachable(&fit.pose)
                        || self.picture_refuses(&fit.pose, depth).is_some()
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
        // One place with the whole frame: whether it passes every check, else why not. A large frame
        // is strided down for these fits ([`search_points`]); the support floor scales with it.
        let fit_source = search_points(source, SEARCH_FIT_POINTS);
        let support = self.search_support(self.registration_limit, fit_source.len(), source.len());
        let reference = self.search_support(self.reference_limit(), fit_source.len(), source.len());
        let worth_a_look = |fit: &AlignResult| self.enough_support(fit) && fit.rmse_mm <= noise;
        let judge = |start: &Transform, any_turn: bool| {
            self.count_search_fit();
            let mut fit = settled(&fit_source, *start);
            // Handheld the full fit passes every check by itself, wherever the sparse one stopped.
            let stable = anywhere || self.same_fit(start, &fit.pose);
            if worth_a_look(&fit) {
                fit = self.beside(source, target, fit, scale);
            }
            let conflict = conflict_at(&fit.pose);
            let contradicted = conflict.max(seen_through(&fit.pose));
            let floor = if large_pose_step(&last, &fit.pose) {
                support.max(reference)
            } else {
                support
            };
            let reason = if only_flat(&fit.pose) {
                "flat"
            } else if fit.rmse_mm > max_rmse {
                "residual"
            } else if contradicted > conflict_limit(&fit) {
                "conflict"
            } else if let Some(reason) = self.picture_refuses(&fit.pose, depth) {
                reason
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
            let judged: &[(Vec3, Vec3)] = if anywhere { &shape.points } else { &fit_source };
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
        for (_, sparse) in &fits {
            if refined.len() < places && !refined.iter().any(|p| self.same_fit(p, &sparse.pose)) {
                refined.push(sparse.pose);
            }
        }
        let judged: Vec<_> = refined.par_iter().map(|p| judge(p, false)).collect();
        for (i, &(place, contradicted, reason)) in judged.iter().enumerate() {
            let fit = place.result;
            if anywhere && worth_a_look(&fit) {
                search.near.push(fit.pose);
            }
            if reason.is_empty() {
                search.places.push(place);
            } else if i == 0
                || (search.places.is_empty() && fit.inliers >= search.inliers)
            {
                search.refuse(&fit, contradicted, reason);
            }
        }
        // The platter need not have gone on as before: it may have been stopped or turned by hand
        // while nobody looked. A pass that knows every side also knows the one in view, and the
        // sides that look like it stand against each other. With at least half a turn known (so
        // any rotational symmetry appears among the stored views), an off-rate return is still
        // allowed if it passes everything Continue Pass asks (`PlaceChecks`).
        let best = search.places.iter().map(|p| p.score).reduce(f32::max);
        let paused = turntable && self.paused_ms > 0 && best.is_some();
        let all_sides = self.every_side_known();
        let off_rate_ready = stale && (paused || best.is_none()) && self.returns.off_rate >= WEAK_FRAMES;
        let check_by_shape = off_rate_ready && !all_sides && turntable && best.is_none() && self.half_turn_known();
        let alike_done = if check_by_shape {
            if let Some(a) = self.alike {
                Some(a)
            } else {
                // Loss recovery: the verdict is needed on this frame (2cb3ff57), so the check
                // runs to its end now instead of a batch a frame.
                let check = alike_check.get_or_insert_with(|| AlikeCheck::new(self, fence));
                let a = check.finish(self, target);
                self.alike_pairs_empty.store(check.pairs.is_empty(), std::sync::atomic::Ordering::Relaxed);
                *alike_check = None;
                search.alike = Some(a);
                Some(a)
            }
        } else {
            None
        };
        let place_checks = (check_by_shape && alike_done == Some(false)).then(|| self.place_checks(source, fence));
        let flat_only = place_checks.as_ref().is_some_and(|c| !c.shape.enough());
        if flat_only && !paused && !all_sides {
            if search.places.is_empty() {
                search.reason = "flat";
            }
        }
        search.any_turn = off_rate_ready && (all_sides || (place_checks.is_some() && !flat_only));
        if paused || search.any_turn {
            let views = self.view_starts(source);
            search.groups = Self::screening_frames(views.len());
            search.frames = search.groups.max(2);
            let known = self.returns.places.iter().map(|p| p.last);
            // A start that ended where another one was judged already says nothing new.
            let (mm, rad) = (
                0.2 * self.config.slow_translation_mm,
                0.2 * self.config.slow_rotation_rad,
            );
            let done: Vec<Transform> = refined
                .iter()
                .zip(&judged)
                .filter(|(_, (.., reason))| *reason != "turn")
                .map(|(p, _)| *p)
                .collect();
            search.screened = true;
            let screened =
                self.screen(source, target, Some(depth), &views, self.returns.screened);
            let mut starts: Vec<Transform> = Vec::new();
            let extra = place_checks.is_some().then_some(last);
            for start in screened.into_iter().chain(known).chain(extra) {
                if !done.iter().chain(&starts).any(|p| {
                    p.translation.distance(start.translation) <= mm
                        && p.rotation.angle_between(start.rotation) <= rad
                }) {
                    starts.push(start);
                }
            }
            let judged: Vec<_> = starts.par_iter().map(|p| judge(p, true)).collect();
            for (place, _, reason) in judged {
                // During a pause the user can turn the platter by hand. Its rate then no longer
                // decides between places that fit alike. It still decides which of them can be
                // taken: the side in view may be one that the pass has not seen.
                let unlike = self.turned_unlike_platter(&place.result.pose, now);
                if !reason.is_empty() {
                    continue;
                }
                if let Some(checks) = place_checks.as_ref() {
                    if let Some(why) = self.refuses_place(checks, target, &place.result, place.conflict) {
                        if search.places.is_empty() && place.result.inliers >= search.inliers {
                            search.refuse(&place.result, place.conflict, why);
                        }
                        continue;
                    }
                }
                if search.any_turn || (stale && !unlike) {
                    search.places.push(place);
                } else if unlike {
                    search.rivals.push(place);
                }
            }
            let best = search.places.iter().map(|p| p.score).reduce(f32::max);
            let margin = search.margin;
            search
                .rivals
                .retain(|p| best.is_some_and(|b| b - p.score <= margin));
        }
        // Without a second frame to wait for, a rival decides at once.
        if let (false, Some(&rival)) = (stale, search.rivals.first()) {
            search.places.clear();
            search.refuse(&rival.result, rival.conflict, "ambiguous");
        }
        // Several sparse fits can end in one place with the whole frame.
        search.places = self.distinct(search.places, usize::MAX);
        search
    }
}

/// What Continue Pass asks of a place besides the re-location gates: what a return far away after a long
/// loss has to satisfy, also near the last pose and on a turntable, where the scanner or the platter
/// may have gone on. Without it a pass that knows one side of a part went on at another one that
/// looks alike, up to half a turn off (2026-12-25).
pub(super) struct PlaceChecks<'a> {
    sample: Vec<(Vec3, Vec3)>,
    shape: OffPlane,
    views: Vec<(Transform, &'a FreeSpaceView)>,
    max_rmse: f32,
    gate: f32,
}

/// Views further apart than this show different sides of a part (those of a box are 90 degrees
/// apart).
const SIDES_APART_DEG: f32 = 45.;
/// Stored views compared with each other to find sides that look alike, and the views each is started
/// from.
const ALIKE_VIEWS: (usize, usize) = (8, 32);
/// Two sides count as alike up to this many times the residual that a place may have: few pairs of
/// views are compared, and the frame that comes may show a flatter part of the side than they do.
const ALIKE_RESIDUAL: f32 = std::f32::consts::SQRT_2;
/// Stored-view pairs checked per frame by [`AlikeCheck::step`], bounding per-frame work while
/// finishing in 1–3 frames on typical passes.
const ALIKE_PAIRS_PER_FRAME: usize = 90;
/// Points a search fit runs on at most: a large frame is strided down to this many, so the frame
/// that searches it cannot stall on one fit (2026-12-26). The support a fit must have scales with
/// the points it ran on ([`Tracker::search_support`]).
pub(super) const SEARCH_FIT_POINTS: usize = 1500;
/// Points [`Tracker::beside`] trials run on at most; the winner is polished on every point once.
pub(super) const BESIDE_POINTS: usize = 2000;

/// `source` strided down to at most `cap` points, keeping the frame's spread.
pub(super) fn search_points(source: &[(Vec3, Vec3)], cap: usize) -> Vec<(Vec3, Vec3)> {
    if source.len() <= cap {
        return source.to_vec();
    }
    source.iter().step_by(source.len().div_ceil(cap)).copied().collect()
}

struct AlikeView {
    keyframe_idx: usize,
    pose: Transform,
    points: Vec<(Vec3, Vec3)>,
    shape: OffPlane,
}

/// Incremental look-alike side check across frames (best-first: symmetric angles ~180° / ~90°
/// checked first across every sampled side, bounded to [`ALIKE_PAIRS_PER_FRAME`] pairs per frame).
pub(super) struct AlikeCheck {
    views: Vec<AlikeView>,
    pairs: Vec<(usize, Transform)>,
    next: usize,
    gate: f32,
    max_rmse: f32,
}

impl AlikeCheck {
    fn new(tracker: &Tracker, fence: f32) -> Self {
        let kept: Vec<(usize, &Keyframe)> = tracker
            .keyframes
            .iter()
            .enumerate()
            .filter(|(_, k)| k.keyframe && !k.discarded)
            .collect();
        let spread = |n: usize| -> Vec<(usize, &Keyframe)> {
            let count = n.min(kept.len());
            (0..count)
                .map(|i| kept[i * (kept.len() - 1) / (count - 1).max(1)])
                .collect()
        };
        let gate = tracker.config.gates_mm.last().copied().unwrap_or(1.);
        let max_rmse = (fence * ALIKE_RESIDUAL).min(tracker.config.max_rmse_mm);
        let apart = |a: &Transform, b: &Transform| {
            a.rotation.angle_between(b.rotation).to_degrees() > SIDES_APART_DEG
        };
        let views: Vec<AlikeView> = {
            // The off-plane shape of each sampled view is independent: prepare them in parallel so
            // the first locating frame does not stall on the construction (2026-12-26).
            use rayon::prelude::*;
            let prepared: Vec<AlikeView> = spread(ALIKE_VIEWS.0)
                .into_par_iter()
                .map(|(idx, a)| {
                    let raw: Vec<(Vec3, Vec3)> = a.registration.iter().map(PackedPoint::unpack).collect();
                    let shape = off_plane(&raw, 2. * gate, 3. * fence);
                    let points = sampled(&raw);
                    AlikeView { keyframe_idx: idx, pose: a.pose, points, shape }
                })
                .collect();
            prepared
        };
        let b_views: Vec<&Keyframe> = spread(ALIKE_VIEWS.1).into_iter().map(|(_, b)| b).collect();
        // Per `a` view, rank `b` starts closest to 180° / 90° first (2-fold / 4-fold symmetry),
        // then interleave round-robin across `a` views so symmetric parts trigger on batch 1.
        let mut per_a: Vec<Vec<(f32, usize, Transform)>> = views
            .iter()
            .enumerate()
            .map(|(ai, a)| {
                let a_centroid = tracker.keyframes[a.keyframe_idx].centroid;
                let mut list: Vec<_> = b_views
                    .iter()
                    .filter(|b| apart(&a.pose, &b.pose))
                    .map(|b| {
                        let deg = a.pose.rotation.angle_between(b.pose.rotation).to_degrees();
                        let prio = (deg - 180.).abs().min((deg - 90.).abs());
                        let rotation = b.pose.rotation;
                        let translation = b.pose.transform_point3(b.centroid) - rotation * a_centroid;
                        (prio, ai, Transform { rotation, translation, scale: Vec3::ONE })
                    })
                    .collect();
                list.sort_by(|x, y| x.0.total_cmp(&y.0));
                list
            })
            .collect();
        let max_len = per_a.iter().map(Vec::len).max().unwrap_or(0);
        let mut pairs = Vec::with_capacity(per_a.iter().map(Vec::len).sum());
        for rank in 0..max_len {
            for list in &mut per_a {
                if let Some(&(_, ai, start)) = list.get(rank) {
                    pairs.push((ai, start));
                }
            }
        }
        Self { views, pairs, next: 0, gate, max_rmse }
    }

    /// Runs the whole check now, on this frame. Loss recovery needs the verdict at once (the
    /// synchronous check gave it on the first frame the check applied, 2cb3ff57); the locating
    /// path advances the same check a batch a frame instead ([`Self::step`]).
    fn finish(&mut self, tracker: &Tracker, target: &PlaneTarget) -> bool {
        while self.next < self.pairs.len() {
            if let Some(found) = self.step(tracker, target) {
                return found;
            }
        }
        false
    }

    fn step(&mut self, tracker: &Tracker, target: &PlaneTarget) -> Option<bool> {
        use rayon::prelude::*;
        let _span = scancraft_core::prof::span("slam.alike");
        if self.next >= self.pairs.len() {
            return Some(false);
        }
        let end = (self.next + ALIKE_PAIRS_PER_FRAME).min(self.pairs.len());
        let batch = &self.pairs[self.next..end];
        let older = tracker.older_views();
        let gates = &tracker.config.gates_mm;
        let iterations = tracker.config.iterations_per_gate;
        let min_ratio = tracker.config.relocalize_min_inlier_ratio;
        let apart = |a: &Transform, b: &Transform| {
            a.rotation.angle_between(b.rotation).to_degrees() > SIDES_APART_DEG
        };
        let found = batch.par_iter().any(|&(ai, start)| {
            tracker.count_search_fit();
            let a = &self.views[ai];
            // Fast pass first (no extra fine iterations on non-matching pairs); only settle
            // pairs that come near the inlier/residual bar and explain part of the off-plane shape.
            let mut fit = point_to_plane::align(&a.points, target, start, gates, iterations);
            if fit.inlier_ratio < 0.8 * min_ratio
                || fit.rmse_mm > 1.5 * self.max_rmse
                || a.shape.share(target, &fit.pose, self.gate) < 0.5 * OFF_PLANE_SHARE
            {
                return false;
            }
            if let Some(&gate) = gates.last() {
                fit = point_to_plane::settled(&a.points, target, fit.pose, &[gate], iterations);
            }
            let fits = fit.inlier_ratio >= min_ratio && fit.rmse_mm <= self.max_rmse && apart(&fit.pose, &a.pose);
            if !fits {
                return false;
            }
            let limit = tracker.return_conflict_limit(2 * STALE_POSE_MS, a.points.len(), false);
            let view = tracker.keyframes.get(a.keyframe_idx).and_then(|k| k.view.as_ref());
            a.shape.explained(target, &fit.pose, self.gate)
                && seen_through(&a.points, &fit.pose, &older, 4. * self.gate) <= limit
                && view.is_none_or(|v| tracker.hides(v, &fit.pose, 4. * self.gate) <= limit)
        });
        if found {
            self.next = self.pairs.len();
            Some(true)
        } else {
            self.next = end;
            (self.next >= self.pairs.len()).then_some(false)
        }
    }
}

/// A stored view turned by less than this from a place, with the middle of what it shows less than
/// that many millimetres away, shows the same surface.
const SAME_VIEW: (f32, f32) = (6., 10.);
/// At a place where a stored view shows the same surface, a frame may lie this much worse on the
/// model than that view does, and this share less of it on known surface. On recorded passes the
/// right place stays within 1.0 to 1.1 of the view, another side that looks alike lies at 1.3 to 1.5
/// and shows 7 to 10 % more unknown surface, although both pass every other check (2026-12-26).
const VIEW_RESIDUAL: f32 = 1.2;
const VIEW_UNKNOWN: f32 = 0.05;
/// Closer than the depth cameras measure (about 0.2 mm on a plane): a residual under this says
/// nothing against a place, however well the stored view lies there.
const VIEW_RESIDUAL_MM: f32 = 0.15;
/// Away from every stored view there is nothing to compare with: there a frame has to stay within
/// this share of the residual that a place may have, for this many frames in a row.
const AWAY_RESIDUAL: f32 = 0.75;
const AWAY_FRAMES: usize = 5;

/// Whether a frame looks at a place as the pass did there ([`Tracker::looks_known`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Look {
    /// As the stored view beside it.
    Same,
    /// No stored view is near, but the frame lies closely on the model.
    Close,
    /// Worse than the pass itself: likely another side that looks alike.
    Worse,
}

/// Angles a confirming frame is turned by about each model axis to ask whether it would fit just
/// as well turned (point D, 2026-12-26): a quarter or half turn shows sides that look alike.
pub(super) const TURN_SIDES_DEG: [f32; 3] = [90., 180., 270.];
/// Small turns: a pose the surface does not constrain (a smooth round part slides about its axis)
/// fits just as well turned by these, a constrained one (corners, relief, a handle) does not.
pub(super) const TURN_LOCAL_DEG: [f32; 4] = [15., 30., -15., -30.];
/// A turned fit counts as just as good within this much inlier share of the candidate's: noise
/// and fit error move the share a little, a feature the frame shows moves it far more.
const TURN_SHARE_MARGIN: f32 = 0.02;
/// Small-turn starts land less cleanly (the turn centre is the model's centroid, not the part's
/// axis), so the local check allows a wider share margin; its real test is how far the fit stays
/// from the candidate pose.
const TURN_LOCAL_MARGIN: f32 = 0.10;

/// A quarter/half-turned fit is judged at this multiple of the finest gate: the turn axis and
/// centre are estimated from the model, so a turned start lands a few millimetres off the surface
/// even on a perfectly round part, and the share must not punish that (point D, 2026-12-26).
const TURN_GATE_SCALE: f32 = 2.0;
/// Overriding a fired pair verdict needs clear evidence: every turned fit that stayed apart from
/// the candidate must lose at least this much share, or the pair verdict stands (point D,
/// 2026-12-26). A handle the frame shows costs far more; noise and a shallow relief cost less.
pub(super) const TURN_CLEAR_MARGIN: f32 = 0.16;

/// What the turned fits of one frame showed ([`Tracker::fits_turned`]).
pub(super) struct TurnedFit {
    /// The share of the candidate pose itself, at the judge gate.
    pub cand: f32,
    /// The best share of a fit that stayed apart from the candidate pose, if any.
    pub best_apart: Option<f32>,
    /// Whether a turned fit counts as just as good: stayed apart, passed the bars, and within the
    /// margin of the candidate's share.
    pub alike: bool,
}

/// The principal axes of the model through its centroid: what a confirming frame is turned about
/// to ask whether it would fit just as well turned ([`Tracker::fits_turned`]).
#[derive(Clone, Copy)]
pub(super) struct TurnAxes {
    /// (direction, turn centre) pairs: the refined symmetry axis from the surface itself, the
    /// likely symmetry axis from the surface normals and the model's principal axes, each with
    /// its own refined centre.
    axes: [(Vec3, Vec3); 5],
    len: usize,
}

fn push_axis(axes: &mut [(Vec3, Vec3); 5], len: &mut usize, d: Vec3, c: Vec3) {
    if *len < axes.len() && !axes[..*len].iter().any(|&(e, _)| e.dot(d).abs() > 0.996) {
        axes[*len] = (d, c);
        *len += 1;
    }
}

impl TurnAxes {
    /// From a sample of the model's surfels; `None` when there are too few to say. The first axis
    /// is the symmetry axis refined from the surface itself ([`revolution_axis`]): on a surface of
    /// revolution the side normals stand perpendicular to it and the side points lie on one
    /// circle about it, which holds even when a smooth round part tracked with a sliding pose
    /// fused one side only and its position principal axes tilt. The remaining axes are the
    /// eigenvector the surface normals stand most perpendicular to and the model's principal axes,
    /// each with its turn centre refined from the surfels whose normals stand perpendicular to it.
    pub(super) fn of(tracker: &Tracker) -> Option<Self> {
        let surfels = tracker.registration_model.surfels();
        let step = (surfels.len() / 20_000).max(1);
        let (mut n, mut mean) = (0usize, Vec3::ZERO);
        let mut ncov = [[0f64; 3]; 3];
        for s in surfels.iter().step_by(step) {
            mean += s.position;
            n += 1;
            let v = [s.normal.x as f64, s.normal.y as f64, s.normal.z as f64];
            for i in 0..3 {
                for j in 0..3 {
                    ncov[i][j] += v[i] * v[j];
                }
            }
        }
        if n < 16 {
            return None;
        }
        mean /= n as f32;
        let mut cov = [[0f64; 3]; 3];
        for s in surfels.iter().step_by(step) {
            let d = s.position - mean;
            let v = [d.x as f64, d.y as f64, d.z as f64];
            for i in 0..3 {
                for j in 0..3 {
                    cov[i][j] += v[i] * v[j];
                }
            }
        }
        let (pos_axes, _) = jacobi_axes(cov);
        let (norm_axes, norm_vals) = jacobi_axes(ncov);
        // The symmetry axis: the direction the normals stand most perpendicular to.
        let mut smallest = 0;
        for i in 1..3 {
            if norm_vals[i] < norm_vals[smallest] {
                smallest = i;
            }
        }
        let mut axes: [(Vec3, Vec3); 5] = [(Vec3::ZERO, Vec3::ZERO); 5];
        let mut len = 0;
        if let Some((d, c)) = revolution_axis(surfels, step, n) {
            push_axis(&mut axes, &mut len, d, c);
        }
        for d in [norm_axes[smallest], pos_axes[0], pos_axes[1], pos_axes[2]] {
            push_axis(&mut axes, &mut len, d, refine_center(surfels, step, d, mean));
        }
        (len > 0).then_some(Self { axes, len })
    }
}

/// The symmetry axis of a surface of revolution, refined from the surfels themselves: the
/// direction about which the side surfels (normals perpendicular to it) lie closest to one
/// circle, with the circle's centre as the turn centre. Deterministic (fixed direction grid and
/// fixed refinement steps), so a replay matches the live run.
fn revolution_axis(surfels: &[Surfel], step: usize, sampled: usize) -> Option<(Vec3, Vec3)> {
    // Fixed directions over the sphere (golden-angle spiral), antipodal ones tried once.
    let mut dirs: Vec<Vec3> = Vec::with_capacity(32);
    for i in 0..64 {
        let y = 1.0 - 2.0 * (i as f32 + 0.5) / 64.0;
        let r = (1.0 - y * y).sqrt();
        let phi = i as f32 * 2.399963229728653;
        let d = Vec3::new(phi.cos() * r, y, phi.sin() * r);
        if !dirs.iter().any(|e| e.dot(d).abs() > 0.999) {
            dirs.push(d);
        }
    }
    let mut best: Option<(f32, Vec3, Vec3)> = None;
    for d in dirs {
        if let Some((rms, c)) = circle_rms(surfels, step, sampled, d) {
            if best.as_ref().is_none_or(|(b, _, _)| rms < *b) {
                best = Some((rms, d, c));
            }
        }
    }
    let (mut rms, mut d, mut c) = best?;
    // Coordinate descent on the direction, fixed steps so the result is deterministic.
    for deg in [4.0f32, 1.5, 0.5] {
        for _ in 0..6 {
            let a = if d.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
            let e1 = d.cross(a).normalize();
            let e2 = d.cross(e1).normalize();
            let s = deg.to_radians().tan();
            let mut moved = false;
            for n in [e1, -e1, e2, -e2] {
                let nd = (d + n * s).normalize();
                if let Some((r2, c2)) = circle_rms(surfels, step, sampled, nd) {
                    if r2 < rms - 1e-4 {
                        rms = r2;
                        d = nd;
                        c = c2;
                        moved = true;
                    }
                }
            }
            if !moved {
                break;
            }
        }
    }
    Some((d, c))
}

/// How closely the side surfels of one direction lie on a single circle about it: the RMS radial
/// residual of an algebraic (Kasa) circle fit to their positions projected into the plane
/// perpendicular to `d`, and the circle's centre (a point on the axis line). `None` when too few
/// surfels stand perpendicular to `d` or the fit is degenerate.
fn circle_rms(surfels: &[Surfel], step: usize, sampled: usize, d: Vec3) -> Option<(f32, Vec3)> {
    let a = if d.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
    let e1 = d.cross(a).normalize();
    let e2 = d.cross(e1).normalize();
    let (mut n, mut su, mut sv, mut suu, mut suv, mut svv) = (0usize, 0f64, 0f64, 0f64, 0f64, 0f64);
    let (mut swu, mut swv, mut sw) = (0f64, 0f64, 0f64);
    for s in surfels.iter().step_by(step) {
        if s.normal.dot(d).abs() > 0.3 {
            continue;
        }
        let p = s.position;
        let (u, v) = (p.dot(e1) as f64, p.dot(e2) as f64);
        let w = u * u + v * v;
        n += 1;
        su += u;
        sv += v;
        suu += u * u;
        suv += u * v;
        svv += v * v;
        swu += w * u;
        swv += w * v;
        sw += w;
    }
    // At least a tenth of the sample must stand perpendicular, or a small lucky patch would win.
    if n < 64 || n * 10 < sampled {
        return None;
    }
    // Kasa fit: minimise sum (u^2 + v^2 + D u + E v + F)^2 over D, E, F.
    let m = [
        [suu, suv, su],
        [suv, svv, sv],
        [su, sv, n as f64],
    ];
    let rhs = [-swu, -swv, -sw];
    let mut a = m;
    let mut b = rhs;
    for col in 0..3 {
        let mut pivot = col;
        for row in col + 1..3 {
            if a[row][col].abs() > a[pivot][col].abs() {
                pivot = row;
            }
        }
        if a[pivot][col].abs() < 1e-9 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..3 {
            let f = a[row][col] / a[col][col];
            for k in col..3 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0f64; 3];
    for col in (0..3).rev() {
        let mut s = b[col];
        for k in col + 1..3 {
            s -= a[col][k] * x[k];
        }
        x[col] = s / a[col][col];
    }
    let (cu, cv) = (-x[0] / 2.0, -x[1] / 2.0);
    let r_sq = cu * cu + cv * cv - x[2];
    if r_sq <= 0.0 {
        return None;
    }
    let r = r_sq.sqrt();
    let mut acc = 0f64;
    for s in surfels.iter().step_by(step) {
        if s.normal.dot(d).abs() > 0.3 {
            continue;
        }
        let p = s.position;
        let (u, v) = (p.dot(e1) as f64 - cu, p.dot(e2) as f64 - cv);
        let dr = (u * u + v * v).sqrt() - r;
        acc += dr * dr;
    }
    let center = e1 * cu as f32 + e2 * cv as f32;
    Some(((acc / n as f64).sqrt() as f32, center))
}

/// The turn centre for one axis: fixed-point refinement from the surfels whose normals stand
/// perpendicular to it (on a surface of revolution they point away from the axis).
fn refine_center(surfels: &[Surfel], step: usize, d: Vec3, mean: Vec3) -> Vec3 {
    let mut c = mean;
    for _ in 0..8 {
        let (mut acc, mut m) = (Vec3::ZERO, 0usize);
        for s in surfels.iter().step_by(step) {
            if s.normal.dot(d).abs() > 0.3 {
                continue;
            }
            let p = s.position - d * s.position.dot(d);
            let cp = c - d * c.dot(d);
            let rho = (p - cp).dot(s.normal);
            acc += p - s.normal * rho;
            m += 1;
        }
        if m < 8 {
            break;
        }
        c = acc / m as f32 + d * mean.dot(d);
    }
    c
}

/// Eigenvectors of a symmetric 3x3 matrix by cyclic Jacobi rotations (fixed sweeps, so the axes
/// are deterministic and a replay matches the live run).
fn jacobi_axes(mut a: [[f64; 3]; 3]) -> ([Vec3; 3], [f64; 3]) {
    let mut v = [[1f64, 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    for _ in 0..8 {
        for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
            let apq = a[p][q];
            if apq.abs() < 1e-12 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * apq);
            let sign = if theta >= 0.0 { 1.0 } else { -1.0 };
            let t = sign / (theta.abs() + (1.0 + theta * theta).sqrt());
            let c = 1.0 / (1.0 + t * t).sqrt();
            let s = t * c;
            for k in 0..3 {
                if k != p && k != q {
                    let (akp, akq) = (a[k][p], a[k][q]);
                    a[k][p] = c * akp - s * akq;
                    a[p][k] = a[k][p];
                    a[k][q] = s * akp + c * akq;
                    a[q][k] = a[k][q];
                }
            }
            let (app, aqq) = (a[p][p], a[q][q]);
            a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
            a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
            a[p][q] = 0.0;
            a[q][p] = 0.0;
            for k in 0..3 {
                let (vkp, vkq) = (v[k][p], v[k][q]);
                v[k][p] = c * vkp - s * vkq;
                v[k][q] = s * vkp + c * vkq;
            }
        }
    }
    // The columns of `v` are the eigenvectors, the diagonal the eigenvalues.
    (
        [
            Vec3::new(v[0][0] as f32, v[1][0] as f32, v[2][0] as f32),
            Vec3::new(v[0][1] as f32, v[1][1] as f32, v[2][1] as f32),
            Vec3::new(v[0][2] as f32, v[1][2] as f32, v[2][2] as f32),
        ],
        [a[0][0], a[1][1], a[2][2]],
    )
}

impl Tracker {
    /// Continue Pass: whether `source` looks at `pose` as the pass did there. A pass that has not
    /// gone round the part does not know whether a side it never saw looks like one that it knows, so
    /// passing the gates does not tell the two apart; a side that only looks alike lies visibly
    /// worse on the model than the view that was stored there.
    pub(super) fn looks_known(&self, source: &[(Vec3, Vec3)], target: &PlaneTarget, pose: &Transform, fence: f32) -> Look {
        let gate = self.config.gates_mm.last().copied().unwrap_or(1.);
        let (known, rms) = point_to_plane::residual(source, target, pose, gate);
        let middle = pose.transform_point3(source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len().max(1) as f32);
        let away = |k: &Keyframe| {
            let turn = k.pose.rotation.angle_between(pose.rotation).to_degrees() / SAME_VIEW.0;
            turn.max(k.pose.transform_point3(k.centroid).distance(middle) / SAME_VIEW.1)
        };
        let view = self
            .keyframes
            .iter()
            .filter(|k| k.keyframe && !k.discarded && !k.registration.is_empty())
            .map(|k| (away(k), k))
            .filter(|(d, _)| *d < 1.)
            .min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, view)) = view else {
            return if rms <= AWAY_RESIDUAL * fence { Look::Close } else { Look::Worse };
        };
        let points: Vec<(Vec3, Vec3)> = view.registration.iter().map(PackedPoint::unpack).collect();
        let points = search_points(&points, SEARCH_FIT_POINTS);
        let (view_known, view_rms) = point_to_plane::residual(&points, target, &view.pose, gate);
        // The model of a short pass is little more than the view itself: what counts then is how the
        // view fitted when it came.
        let usual = if view_rms.is_finite() { view_rms } else { 0. }.max(if view.rmse_mm.is_finite() { view.rmse_mm } else { 0. });
        if rms <= (VIEW_RESIDUAL * usual).max(VIEW_RESIDUAL_MM) && known >= view_known - VIEW_UNKNOWN {
            Look::Same
        } else {
            Look::Worse
        }
    }

    /// Whether `source` fits the model just as well from a start turned about a model axis as at
    /// `pose` itself: the part looks the same from the turned side, or the surface does not
    /// constrain the pose, so the frame cannot be placed by its shape alone (point D, 2026-12-26).
    /// A fit runs from each turned start, so the start need not be exact and a constrained pose
    /// slides back instead of counting. The share is judged at [`TURN_GATE_SCALE`] times the
    /// finest gate, because the turn axis and centre are estimated from the model and a turned
    /// start lands a few millimetres off even on a perfectly round part. `local` asks about small
    /// turns (the pose must stay at least half the turn away); otherwise a quarter/half turn must
    /// land more than [`SIDES_APART_DEG`] away.
    pub(super) fn fits_turned(
        &self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        pose: &Transform,
        axes: &TurnAxes,
        angles: &[f32],
        local: bool,
    ) -> TurnedFit {
        let margin = if local { TURN_LOCAL_MARGIN } else { TURN_SHARE_MARGIN };
        let gates = &self.config.gates_mm;
        let iterations = self.config.iterations_per_gate;
        // Small turns displace a point little, so they are judged at the finest gate itself; only
        // a quarter or half turn needs the wider gate, because the estimated axis and centre put
        // its start a few millimetres off even on a perfectly round part.
        let gate = gates.last().copied().unwrap_or(1.0) * if local { 1.0 } else { TURN_GATE_SCALE };
        let cand_share = point_to_plane::agreement(source, target, pose, gate);
        let min_share = self.config.relocalize_min_inlier_ratio.max(self.config.min_inlier_ratio);
        let (mut best_apart, mut alike) = (None, false);
        for &deg in angles {
            for &(axis, center) in &axes.axes[..axes.len] {
                let rotation = Quat::from_axis_angle(axis, deg.to_radians());
                let start = Transform {
                    rotation: rotation * pose.rotation,
                    translation: rotation * (pose.translation - center) + center,
                    scale: Vec3::ONE,
                };
                self.count_search_fit();
                let fit = point_to_plane::settled(source, target, start, gates, iterations);
                let apart = fit.pose.rotation.angle_between(pose.rotation).to_degrees();
                let min_apart = if local { deg.abs() * 0.5 } else { SIDES_APART_DEG };
                if apart <= min_apart {
                    continue;
                }
                let share = point_to_plane::agreement(source, target, &fit.pose, gate);
                best_apart = Some(best_apart.map_or(share, |b: f32| b.max(share)));
                let ok = share >= min_share && fit.rmse_mm <= self.config.max_rmse_mm && share >= cand_share - margin;
                alike |= ok;
            }
        }
        TurnedFit { cand: cand_share, best_apart, alike }
    }
}

impl Tracker {
    /// Advances the incremental look-alike check by one bounded batch (`AlikeCheck::step`).
    /// Returns `Some(alike)` once finished, or `None` while more batches remain for later frames.
    pub(super) fn step_alike_with(
        &self,
        slot: &mut Option<AlikeCheck>,
        target: &PlaneTarget,
        fence: f32,
    ) -> Option<bool> {
        let check = slot.get_or_insert_with(|| AlikeCheck::new(self, fence));
        let done = check.step(self, target);
        if done.is_some() {
            self.alike_pairs_empty.store(check.pairs.is_empty(), std::sync::atomic::Ordering::Relaxed);
            *slot = None;
        }
        done
    }

    /// Advances `self.alike_check` by one bounded batch and caches the result in `self.alike` once done.
    pub(super) fn step_alike(&mut self, target: &PlaneTarget, fence: f32) -> Option<bool> {
        if let Some(a) = self.alike {
            return Some(a);
        }
        let mut slot = self.alike_check.take();
        let done = self.step_alike_with(&mut slot, target, fence);
        if let Some(a) = done {
            self.alike = Some(a);
        } else {
            self.alike_check = slot;
        }
        done
    }

    /// The share of the model's surface that `view`, taken from `pose`, looked through, of what it
    /// would show there.
    fn hides(&self, view: &FreeSpaceView, pose: &Transform, margin: f32) -> f32 {
        let inv = pose.inverse();
        let surfels = self.registration_model.surfels();
        let step = (surfels.len() / 20_000).max(1);
        let (mut shown, mut through) = (0, 0);
        for s in surfels.iter().step_by(step) {
            let p = inv.transform_point3(s.position);
            // What lies behind the measured surface is hidden, what looks away is not to be seen.
            if (inv.rotation * s.normal).dot(p) < 0. && view.sees_through(p, -margin) {
                shown += 1;
                through += usize::from(view.sees_through(p, margin));
            }
        }
        through as f32 / shown.max(1) as f32
    }

    /// The largest residual that a place may have, from what is usual for the stored views of this pass
    /// (it may come from a file).
    pub(super) fn stored_fence(&self, step_mm: f32) -> f32 {
        let views = self.keyframes.iter().rev().filter(|k| k.keyframe && !k.discarded);
        let fits = views
            .map(|k| (k.rmse_mm, k.registration.len()))
            .filter(|(rmse, n)| rmse.is_finite() && *rmse > 0. && *n > 0);
        let usual = Usual(fits.take(SUPPORT_HISTORY).collect()).limit();
        usual.max(3. * step_mm / 12_f32.sqrt()) * RETURN_RESIDUAL
    }

    pub(super) fn place_checks(&self, source: &[(Vec3, Vec3)], fence: f32) -> PlaceChecks<'_> {
        let gate = self.config.gates_mm.last().copied().unwrap_or(1.);
        PlaceChecks {
            sample: sampled(source),
            shape: off_plane(source, 2. * gate, 3. * fence),
            views: self.older_views(),
            max_rmse: fence.min(self.config.max_rmse_mm.max(f32::EPSILON)),
            gate,
        }
    }

    /// Why Continue Pass may not take `fit`, if so. Sides that look alike are not refused here:
    /// on the locating path the turned-frame check decides at the lock attempt, so a frame that
    /// shows its feature can still be placed (point D, 2026-12-26); the return path only builds
    /// these checks when the pair verdict has cleared the part.
    pub(super) fn refuses_place(&self, checks: &PlaceChecks, target: &PlaneTarget, fit: &AlignResult, conflict: f32) -> Option<&'static str> {
        let through = seen_through(&checks.sample, &fit.pose, &checks.views, 4. * checks.gate);
        let limit = self.return_conflict_limit(2 * STALE_POSE_MS, checks.sample.len(), false);
        if !checks.shape.explained(target, &fit.pose, checks.gate) {
            Some("flat")
        } else if fit.rmse_mm > checks.max_rmse {
            Some("residual")
        } else if conflict.max(through) > limit {
            Some("conflict")
        } else {
            None
        }
    }
}

/// The share of `points`, seen from `pose`, that stand where one of `views` looked through.
fn seen_through(points: &[(Vec3, Vec3)], pose: &Transform, views: &[(Transform, &FreeSpaceView)], margin: f32) -> f32 {
    let through = points.iter().filter(|(p, _)| {
        let world = pose.transform_point3(*p);
        views.iter().any(|(inv, view)| view.sees_through(inv.transform_point3(world), margin))
    });
    through.count() as f32 / points.len().max(1) as f32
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
    /// Frames in a row in which it was the best place and the frame looked as the pass did there
    /// ([`Tracker::looks_known`]).
    sure: usize,
    look: Look,
    /// A start that owes nothing to the frames before led here as well. Asked for once: a part that
    /// turns on leaves the stored views behind, and then none of them leads here again.
    reached: bool,
}

impl Place {
    /// Continue Pass may go on here.
    pub(super) fn is_sure(&self) -> bool {
        match self.look {
            Look::Same => self.sure >= 2,
            Look::Close => self.sure >= AWAY_FRAMES,
            Look::Worse => false,
        }
    }

    /// Notes whether an independent start led here on this frame; whether one ever did.
    pub(super) fn note_reached(&mut self, now: bool) -> bool {
        self.reached |= now;
        self.reached
    }

    pub(super) fn worse(&self) -> bool {
        self.look == Look::Worse
    }

    pub(super) fn note_look(&mut self, look: Look) {
        self.sure = if look == Look::Worse { 0 } else { self.sure + 1 };
        self.look = look;
    }
}

#[derive(Default)]
pub(super) struct Returns {
    places: Vec<Place>,
    /// How well the last accepted frames fitted (mm, inliers).
    fits: Usual,
    /// Full fits that explained the last lost frame that had any, accepted or not. The scanner is
    /// still next to them on the next frame, and the stored views may not lead back there.
    near: Vec<Transform>,
    /// Continue Pass: the places a frame may be at ([`Tracker::locate_step`]).
    pub(super) located: Vec<Place>,
    /// Device time of the last frame whose place was searched.
    pub(super) searched: Option<u64>,
    /// Turntable: frames in a row that fitted nowhere the platter can have turned to, or as well
    /// where it cannot.
    off_rate: usize,
    /// Turntable: groups of stored views tried since the loss, one a frame.
    screened: usize,
}

impl Returns {
    pub(super) fn clear_pending(&mut self) {
        self.places.clear();
        self.near.clear();
        self.off_rate = 0;
        self.screened = 0;
    }

    /// Forgets every place still in question, also those of Continue Pass.
    pub(super) fn forget_places(&mut self) {
        self.clear_pending();
        self.located.clear();
        self.searched = None;
    }

    pub(super) fn pending(&self) -> bool {
        !self.places.is_empty()
    }

    pub(super) fn record(&mut self, rmse: f32, inliers: usize) {
        if !rmse.is_finite() || inliers == 0 {
            return;
        }
        if self.fits.0.len() == SUPPORT_HISTORY {
            self.fits.0.pop_front();
        }
        self.fits.0.push_back((rmse, inliers));
    }

    /// Whether a fit is as good as those of the pass's last frames.
    pub(super) fn usual(&self, rmse: f32) -> bool {
        self.fits.known() && rmse <= self.fits.limit()
    }
}

/// How the last accepted frames of the pass fitted.
#[derive(Default)]
struct Usual(VecDeque<(f32, usize)>);

impl Usual {
    fn known(&self) -> bool {
        self.0.len() >= MIN_SUPPORT_HISTORY
    }

    fn median(&self) -> Option<f32> {
        if !self.known() {
            return None;
        }
        let mut values: Vec<f32> = self.0.iter().map(|x| x.0).collect();
        let mid = values.len() / 2;
        Some(*values.select_nth_unstable_by(mid, f32::total_cmp).1)
    }

    // A three-sigma upper fence using robust historical scatter.
    // Never assume a more precise RMS than its sampling error.
    fn limit(&self) -> f32 {
        if !self.known() {
            return f32::INFINITY;
        }
        let mut values: Vec<f32> = self.0.iter().map(|x| x.0).collect();
        let mid = values.len() / 2;
        let median = *values.select_nth_unstable_by(mid, f32::total_cmp).1;
        for v in &mut values {
            *v = (*v - median).abs();
        }
        let sigma = 1.4826 * *values.select_nth_unstable_by(mid, f32::total_cmp).1;
        let fewest = self.0.iter().map(|x| x.1).min().unwrap_or(1);
        median + 3. * sigma.max(median / (2. * fewest as f32).sqrt())
    }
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
        self.largest_unseen_arc_deg().is_some_and(|gap| gap <= SIDE_STEP_DEG)
    }

    /// Whether the pass has turned at least half way round (so any 2-fold or higher rotational
    /// symmetry has matching views among the stored keyframes for [`Self::sides_alike`]).
    fn half_turn_known(&self) -> bool {
        self.largest_unseen_arc_deg().is_some_and(|gap| 360. - gap >= 180. - TURN_SLACK_DEG)
    }

    /// Largest angular gap (degrees) between consecutive stored views around the platter axis.
    fn largest_unseen_arc_deg(&self) -> Option<f32> {
        let (platter, (_, last)) = self.platter.as_ref().zip(self.last_accepted)?;
        let views = self.keyframes.iter().filter(|k| k.keyframe && !k.discarded);
        let mut sides: Vec<f32> = views.map(|k| platter.angle(&k.pose, &last)).collect();
        sides.sort_by(f32::total_cmp);
        let &first = sides.first()?;
        sides.push(first + 360.);
        sides.windows(2).map(|w| w[1] - w[0]).reduce(f32::max)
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
                    sure: 0,
                    look: Look::Worse,
                    reached: false,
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
        if let Some(alike) = search.alike.take() {
            self.alike = Some(alike);
        }
        if !search.near.is_empty() {
            self.returns.near = std::mem::take(&mut search.near);
        }
        let refuted = std::mem::take(&mut search.refuted);
        let before = std::mem::take(&mut self.returns.places)
            .into_iter()
            .zip(refuted)
            .collect();
        // A rival is followed like a place, so it stays in question on the frames that do not look at
        // its side.
        let found = [&search.places[..], &search.rivals[..]].concat();
        let places = self.follow_places(before, &found, search.margin);
        self.returns.searched = self.frame_time_ms;
        self.returns.screened += search.screened as usize;
        if search.places.is_empty() || search.any_turn || !search.rivals.is_empty() {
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
        let untried = self.returns.screened < search.groups;
        if rival || untried || places[0].frames < search.frames {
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
        let limit = |ms| t.return_conflict_limit(ms, 400, false);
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
        tracker.test_colour_recovery(false);
        tracker.set_object_only(true);
        assert!(tracker.missed_input(), "Color finds an object alone by its shape too");
        assert!(!tracker.geometry_motion(), "but not in every frame");
        tracker.set_object_only(false);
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
        // However long the pause, it may have gone on for a while only, not to the next side.
        t.paused_ms = 66_000;
        let refused = |deg: f32, s: u64| t.turned_unlike_platter(&at(14.5 + deg), 2900 + s * 1000);
        assert!(!refused(60., 72) && !refused(0., 72));
        assert!(refused(120., 72) && refused(200., 72));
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
                    leave_out_still: false,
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
    fn bounded_off_plane_check_matches_the_whole_share() {
        let target = PlaneTarget::new(vec![Vec3::ZERO], vec![Vec3::Z]);
        let pose = Transform::default();
        for n in [63, 64, 65, 101, 192] {
            for hits in 0..=n {
                let mut shape = OffPlane {
                    points: (0..n).map(|i| (if i < hits { Vec3::ZERO } else { Vec3::Y * 4. }, Vec3::Z)).collect(),
                    heights: vec![1.; n],
                    fine: false,
                };
                for fine in [false, true] {
                    shape.points.reverse();
                    shape.fine = fine;
                    let margin = if fine { clear_margin(n) } else { 0. };
                    let expected = shape.enough() && shape.share(&target, &pose, 2.) - margin >= OFF_PLANE_SHARE;
                    assert_eq!(shape.explained(&target, &pose, 2.), expected);
                }
            }
        }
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
            sure: 0,
            look: Look::Worse,
            reached: false,
        }];
        t.set_frame_context(1, 9050, false);
        assert!(t.returns.pending() && t.platter.is_some());
        t.set_frame_context(1, 50, false);
        assert!(!t.returns.pending() && t.platter.is_none());
    }
}
