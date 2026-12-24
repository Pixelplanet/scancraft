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
/// Turntable: such a return must have turned between these shares of what the platter would have
/// turned at the rate before the loss (plus [`TURN_SLACK_DEG`]). A veto only: it never places a
/// frame, but shape alone cannot tell the sides of a box or a jar apart once the true side is one
/// the pass has not seen.
const RETURN_TURN: (f32, f32) = (0.5, 1.5);
/// Handheld: share of the points off the frame's largest flat piece that such a return must
/// explain, the same half that [`TrackerConfig::relocalize_min_inlier_ratio`] asks of the whole
/// frame.
const OFF_PLANE_SHARE: f32 = 0.5;
/// Accepted poses kept for the timed starts.
const POSE_HISTORY: usize = 64;
/// Distinct places refined with the whole frame after more than [`STALE_POSE_MS`]: handheld,
/// turntable. A round part has several nearly equal turns next to the true one.
const RETURN_PLACES: (usize, usize) = (3, 5);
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

/// Points of a frame that say something of their own: neighbours share their errors. The search
/// tries its starts on so many.
const SAMPLE: usize = 400;

/// By how much the score of a place judged on `points` points must be lower to call it clearly
/// weaker: two standard errors of a share, at one half.
pub(super) fn clear_margin(points: usize) -> f32 {
    1. / (points.clamp(1, SAMPLE) as f32).sqrt()
}

/// The frame without its largest flat piece (a table top, a wall, the lid of a box). A plane fits
/// a plane anywhere along it and turned any way about its normal, so however many of its points
/// match, they say nothing about the place: only the points returned here can. `band` is the
/// distance from the plane that still counts as part of it.
fn off_plane(source: &[(Vec3, Vec3)], band: f32) -> Vec<(Vec3, Vec3)> {
    // Every candidate plane is a measured point with its normal. 200 of them spread over the
    // frame, judged on 800 points, find any plane worth the name.
    let step = source.len().div_ceil(200).max(1);
    let judged = source.len().div_ceil(800).max(1);
    let near =
        |(p, n): (Vec3, Vec3), (q, m): (Vec3, Vec3)| n.dot(q - p).abs() < band && m.dot(n) > 0.9;
    let Some((p, n)) = source.iter().step_by(step).copied().max_by_key(|&c| {
        source
            .iter()
            .step_by(judged)
            .filter(|&&q| near(c, q))
            .count()
    }) else {
        return Vec::new();
    };
    source
        .iter()
        .filter(|(q, _)| n.dot(*q - p).abs() > band)
        .copied()
        .collect()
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
    // The maximum standard error of a sampled proportion is at p=1/2.
    // Use this fixed uncertainty for every fit. Ramp down over one
    // stale interval so a one millisecond change cannot flip the limit.
    fn return_conflict_limit(&self, elapsed: u64, n: usize) -> f32 {
        let normal = self
            .config
            .relocalize_max_visibility_conflict
            .min(self.config.max_visibility_conflict);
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

    /// Whether the scanner can be at `pose` now: not faster than a hand or the platter moves, and
    /// not against the IMU or the colour.
    fn reachable(&self, pose: &Transform, now: u64, stale: bool) -> bool {
        !self.quick_jump(pose)
            && !(stale && self.turned_unlike_platter(pose, now))
            && self.imu_consistent(pose)
            && self.colour_consistent(pose)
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

        let sample: Vec<_> = source
            .iter()
            .step_by(source.len().div_ceil(SAMPLE).max(1))
            .copied()
            .collect();
        let noise = self.config.max_rmse_mm.max(f32::EPSILON);
        // On very clean surfaces the recent scatter can be smaller than the rounding of a depth
        // sample (one step, uniform: sigma = step / sqrt(12)). Do not claim more than that.
        let rounding = 3. * depth.0.scale_mm / 12_f32.sqrt();
        let fence = self.returns.limit().max(rounding) * RETURN_RESIDUAL;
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
        let shape = if !turntable && (stale || self.lost_frames > 0) {
            off_plane(source, 2. * gate)
        } else {
            Vec::new()
        };
        let shape_share =
            |points: &[(Vec3, Vec3)], pose| align(points, target, pose, &[gate], 0).inlier_ratio;
        let sample_shape = if anywhere {
            off_plane(&sample, 2. * gate)
        } else {
            Vec::new()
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
        let score = |fit: &AlignResult, shape: &[(Vec3, Vec3)], contradicted| {
            let mut ranked = *fit;
            if !shape.is_empty() {
                ranked.inlier_ratio = ranked.inlier_ratio.min(shape_share(shape, fit.pose));
            }
            evidence(&ranked, contradicted, scale)
        };
        let conflict_limit = self.return_conflict_limit(elapsed, sample.len());
        let only_flat = |pose: &Transform| {
            needs_shape(pose)
                && (shape.len() < MIN_ALIGN_SURFELS || shape_share(&shape, *pose) < OFF_PLANE_SHARE)
        };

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
                let fits_here = fit.inlier_ratio >= self.config.min_inlier_ratio
                    && fit.rmse_mm <= noise
                    && self.reachable(&fit.pose, now, stale);
                let best_refused = fit.inliers > search.inliers;
                if !fits_here && !best_refused {
                    continue;
                }
                let conflict = conflict_at(&fit.pose);
                if best_refused {
                    search.refuse(&fit, conflict, "no_fit");
                }
                if fits_here {
                    let contradicted = conflict.max(seen_through(&fit.pose));
                    fits.push((score(&fit, &sample_shape, contradicted), fit));
                }
            }
        }
        fits.sort_by(|a, b| b.0.total_cmp(&a.0));
        let judged = if sample_shape.is_empty() {
            sample.len()
        } else {
            shape.len().min(sample.len())
        };
        search.margin = clear_margin(judged);
        search.refuted = self
            .returns
            .places
            .iter()
            .map(|place| {
                let fit = settled(&sample, place.last);
                self.same_place(place, &fit.pose, now)
                    && (conflict_at(&fit.pose).max(seen_through(&fit.pose)) > conflict_limit
                        || !self.reachable(&fit.pose, now, stale)
                        || (shape.len() >= MIN_ALIGN_SURFELS && only_flat(&fit.pose)))
            })
            .collect();
        let Some(&(best_score, best)) = fits.first() else {
            return search;
        };
        // Several starts that end in one place count once.
        if !stale
            && fits.iter().any(|(s, fit)| {
                best_score - s <= search.margin && !self.same_fit(&best.pose, &fit.pose)
            })
        {
            search.refuse(&best, conflict_at(&best.pose), "ambiguous");
            return search;
        }

        let places = match (stale, turntable) {
            (false, _) => 1,
            (true, false) => RETURN_PLACES.0,
            (true, true) => RETURN_PLACES.1,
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
            let fit = settled(source, sparse.pose);
            let conflict = conflict_at(&fit.pose);
            let contradicted = conflict.max(seen_through(&fit.pose));
            let enough = fit.inlier_ratio
                >= self
                    .config
                    .relocalize_min_inlier_ratio
                    .max(self.config.min_inlier_ratio);
            if anywhere && enough && fit.rmse_mm <= noise {
                search.near.push(fit.pose);
            }
            let floor = if large_pose_step(&last, &fit.pose) {
                self.registration_limit.max(self.reference_limit())
            } else {
                self.registration_limit
            };
            let reason = if only_flat(&fit.pose) {
                "flat"
            } else if fit.rmse_mm > max_rmse {
                "residual"
            } else if contradicted > conflict_limit {
                "conflict"
            } else if fit.inliers < floor || !enough {
                "support"
            } else if !self.reachable(&fit.pose, now, stale)
                // Handheld the full fit passed every check by itself, wherever the sparse one
                // had stopped.
                || (!anywhere && !self.same_fit(&sparse.pose, &fit.pose))
                || (!stale && self.unconfirmed.is_some() && !self.follows_tentative(&fit.pose))
            {
                "inconsistent"
            } else {
                // The places left all explain the frame: now one that the pass knows only in part
                // must not lose for that.
                let judged: &[(Vec3, Vec3)] = if anywhere { &shape } else { source };
                let mut agreeing = fit;
                agreeing.inlier_ratio = point_to_plane::agreement(judged, target, &fit.pose, gate);
                search.places.push(Fit {
                    result: fit,
                    conflict,
                    score: evidence(&agreeing, contradicted, scale),
                });
                continue;
            };
            if refined.len() == 1 || (search.places.is_empty() && fit.inliers >= search.inliers) {
                search.refuse(&fit, contradicted, reason);
            }
        }
        search.places.sort_by(|a, b| b.score.total_cmp(&a.score));
        search
    }
}

/// Whether another place than the first (the best) is still in question.
pub(super) fn contended(places: &[Place]) -> bool {
    places.iter().skip(1).any(|p| p.weak < WEAK_FRAMES)
}

type Points = Vec<(Vec3, Vec3)>;
struct Held {
    frame: Option<u64>,
    imu: Option<ImuSample>,
    points: Points,
    registration: Points,
    masked: Option<Points>,
    depth: DepthMap,
}

/// A place where one of the last frames fitted.
pub(super) struct Place {
    first: Transform,
    pub last: Transform,
    /// Device time of the last frame that fitted here, and how many did.
    seen: u64,
    frames: usize,
    /// Frames in a row in which it was clearly weaker than the best place, or not found.
    weak: usize,
    // At most one observation per distinct keyframe view. Rivals
    // share sensor data but each owns its pose and fit diagnostics.
    held: Vec<(std::sync::Arc<Held>, Fit)>,
}

#[derive(Default)]
pub(super) struct Returns {
    places: Vec<Place>,
    ready: Vec<(std::sync::Arc<Held>, Fit)>,
    residuals: VecDeque<(f32, usize)>,
    /// Full fits that explained the last lost frame that had any, accepted or not. The scanner is
    /// still next to them on the next frame, and the stored views may not lead back there.
    near: Vec<Transform>,
    /// Continue Pass: the places a frame may be at ([`Tracker::locate_step`]).
    pub(super) located: Vec<Place>,
}

impl Returns {
    pub(super) fn cancel_release(&mut self) {
        self.ready.clear();
    }

    pub(super) fn clear_pending(&mut self) {
        self.places.clear();
        self.near.clear();
        self.ready.clear();
    }

    pub(super) fn pending(&self) -> bool {
        !self.places.is_empty()
    }

    pub(super) fn record(&mut self, rmse: f32, count: usize) {
        if !rmse.is_finite() || count == 0 {
            return;
        }
        if self.residuals.len() == SUPPORT_HISTORY {
            self.residuals.pop_front();
        }
        self.residuals.push_back((rmse, count));
    }

    fn limit(&self) -> f32 {
        if self.residuals.len() < MIN_SUPPORT_HISTORY {
            return f32::INFINITY;
        }
        let mut errors: Vec<_> = self.residuals.iter().map(|x| x.0).collect();
        let mid = errors.len() / 2;
        let median = *errors.select_nth_unstable_by(mid, f32::total_cmp).1;
        for v in &mut errors {
            *v = (*v - median).abs();
        }
        let mad = *errors.select_nth_unstable_by(mid, f32::total_cmp).1;
        // A three-sigma upper fence using robust historical scatter.
        // Never assume a more precise RMS than its sampling error.
        let n = self.residuals.iter().map(|x| x.1).min().unwrap_or(1);
        median + 3. * (1.4826 * mad).max(median / (2. * n as f32).sqrt())
    }
}

impl Tracker {
    /// Turntable passes: whether `pose` would need a turn since the last accepted pose that the
    /// platter does not explain ([`RETURN_TURN`]): backwards, or far less or more than its own
    /// rate. Whole turns count. Nothing is refused before the turn has been measured.
    fn turned_unlike_platter(&self, pose: &Transform, now: u64) -> bool {
        let (Some(history), Some((then, last))) = (&self.turn_history, self.last_accepted) else {
            return false;
        };
        let (Some(&(t0, q0)), Some(&(t1, q1))) = (history.front(), history.back()) else {
            return false;
        };
        let turn = q1 * q0.inverse();
        let (axis, turned) = if turn.w < 0. { -turn } else { turn }.to_axis_angle();
        // The same angle the tracker needs to call two views different.
        if t1 < t0 + 1000 || turned < self.config.keyframe_rotation_rad {
            return false;
        }
        let expected = turned.to_degrees() * now.saturating_sub(then) as f32 / (t1 - t0) as f32;
        let step = pose.rotation * last.rotation.inverse();
        let angle = 2. * step.xyz().dot(axis).atan2(step.w);
        let angle = angle.to_degrees().rem_euclid(360.);
        let low = RETURN_TURN.0 * expected - TURN_SLACK_DEG;
        let high = RETURN_TURN.1 * expected + TURN_SLACK_DEG;
        !(-1..=(high / 360.) as i32).any(|k| (low..=high).contains(&(angle + 360. * k as f32)))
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
    /// again. Such a place goes at once when the frame contradicts it (the flag in `before`).
    /// Otherwise the search may have missed it, or its fit slid into the one next to it.
    pub(super) fn follow_places(
        &self,
        mut before: Vec<(Place, bool)>,
        found: &[Fit],
        margin: f32,
    ) -> Vec<Place> {
        let now = self.frame_time_ms.unwrap_or(0);
        before.retain(|(p, _)| now.saturating_sub(p.seen) <= STALE_POSE_MS);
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
                    first: pose,
                    last: pose,
                    seen: now,
                    frames: 0,
                    weak: WEAK_FRAMES,
                    held: Vec::new(),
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
            if !contradicted && place.weak < WEAK_FRAMES {
                places.push(place);
            }
        }
        places
    }

    fn new_view(&self, first: &Transform, next: &Transform, pivot: Vec3) -> bool {
        // Require motion at the measured surface, not translation of
        // a distant coordinate origin. One keyframe baseline is the
        // minimum separation already used to admit independent views.
        first
            .transform_point3(pivot)
            .distance(next.transform_point3(pivot))
            >= self.config.keyframe_translation_mm
            || first.rotation.angle_between(next.rotation) >= self.config.keyframe_rotation_rad
    }

    pub(super) fn choose_return(
        &mut self,
        oriented: &[(Vec3, Vec3)],
        source: &[(Vec3, Vec3)],
        depth: &DepthMap,
        search: &mut Search,
    ) -> Option<Fit> {
        let (_, previous) = self.last_accepted?;
        if !search.near.is_empty() {
            self.returns.near = std::mem::take(&mut search.near);
        }
        let refuted = std::mem::take(&mut search.refuted);
        let before = std::mem::take(&mut self.returns.places)
            .into_iter()
            .zip(refuted)
            .collect();
        let mut places = self.follow_places(before, &search.places, search.margin);
        let pivot = source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len() as f32;
        let mut frame = None;
        for (place, fit) in places.iter_mut().zip(&search.places) {
            let far = |(_, f): &(_, Fit)| self.new_view(&f.result.pose, &place.last, pivot);
            if !self.track_only
                && place.held.len() < MIN_SUPPORT_HISTORY
                && place.held.last().is_none_or(far)
            {
                let sensor = frame.get_or_insert_with(|| {
                    std::sync::Arc::new(Held {
                        frame: self.fusion_frame,
                        imu: self.latest_imu,
                        points: oriented.to_vec(),
                        registration: source.to_vec(),
                        masked: self.fusion_points.clone(),
                        depth: depth.clone(),
                    })
                });
                place.held.push((sensor.clone(), *fit));
            }
        }
        let Some(&winner) = search.places.first() else {
            self.returns.places = places;
            return None;
        };
        // Back where the pass was lost (Resume after a pause, a stream stall): a second frame that
        // agrees is enough, the scanner may be held still. With little support the weak-origin
        // hold still prevents storage.
        let place = &places[0];
        let close = !large_pose_step(&previous, &place.last);
        let moved = place.frames > 1 && (close || self.new_view(&place.first, &place.last, pivot));
        let rival = contended(&places);
        if rival || !moved {
            let reason = if rival {
                "ambiguous"
            } else {
                "waiting_for_movement"
            };
            search.refuse(&winner.result, winner.conflict, reason);
            self.returns.places = places;
            return None;
        }
        let mut place = places.swap_remove(0);
        // Never enqueue the current frame twice. The ordinary path
        // handles it after the final motion and slide checks.
        if let Some(frame) = frame {
            place
                .held
                .retain(|(f, _)| !std::sync::Arc::ptr_eq(f, &frame));
        }
        self.returns.ready = place.held;
        Some(winner)
    }

    pub(super) fn release_return(&mut self) {
        let previous = (self.current_pose, self.latest_imu, self.fusion_frame);
        for (frame, fit) in std::mem::take(&mut self.returns.ready) {
            self.current_pose = fit.result.pose;
            self.latest_imu = frame.imu;
            self.fusion_frame = frame.frame;
            let mask = std::mem::replace(&mut self.fusion_points, frame.masked.clone());
            let id = self.store_frame(
                &frame.points,
                &frame.registration,
                fit.result.rmse_mm,
                fit.conflict,
                Some(&frame.depth),
                true,
            );
            self.fusion_points = mask;
            if let Some(index) = frame.frame {
                self.settled_frames.push((index, id, fit.result.pose));
            }
        }
        (self.current_pose, self.latest_imu, self.fusion_frame) = previous;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conflict_budget_is_continuous_and_independent_of_inlier_ratio() {
        let t = Tracker::new();
        let limit = |ms| t.return_conflict_limit(ms, 400);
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
        assert!(!refused(0., 72), "a whole turn");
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
        let cloud: Vec<_> = (0..500)
            .map(|i| (Vec3::new(i as f32 * 0.1, 300., 0.), -Vec3::Y))
            .collect();
        let depth = DepthMap::new(2, 2, 0.1, vec![0; 4]);
        frames.iter().enumerate().find_map(|(i, places)| {
            t.frame_time_ms = Some(5000 + dt * i as u64);
            let mut search = found(places);
            search.refuted = vec![false; t.returns.places.len()];
            let fit = t.choose_return(&cloud, &cloud, &depth, &mut search)?;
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
}
