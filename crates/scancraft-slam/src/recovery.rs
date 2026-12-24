//! Geometry-only return search. Device time proposes starts, never votes for one.
use super::*;
use point_to_plane::AlignResult;
use std::collections::VecDeque;

/// Turntable passes: residual a stale return may have over the pass's own fence. Consecutive
/// frames share their viewing direction and with it most of their depth error; after a gap the
/// frame and the model saw the surface from different directions. Two independent errors double
/// the variance. Handheld passes keep the plain fence: they have no second check like
/// [`RETURN_TURN`], and with the wider one a recording came back 92 degrees off.
const RETURN_RESIDUAL: f32 = std::f32::consts::SQRT_2;
/// Turntable passes: a stale return must have turned between these shares of what the platter
/// would have turned at the rate before the loss (plus [`TURN_SLACK_DEG`]). A veto only: it never
/// places a frame, but shape alone cannot tell the sides of a box or a jar apart once the true
/// side is one the pass has not seen.
const RETURN_TURN: (f32, f32) = (0.5, 1.5);
/// Accepted poses kept for the timed starts, and distinct places refined per stale frame.
const POSE_HISTORY: usize = 64;
const RETURN_PLACES: usize = 5;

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

/// Share of the points off the frame's largest flat piece that a far handheld return must explain:
/// the same half that [`TrackerConfig::relocalize_min_inlier_ratio`] asks of the whole frame.
const OFF_PLANE_SHARE: f32 = 0.5;
/// How far above the residual fence of the pass's last frames such a return may lie. True returns
/// show other parts from other sides and were measured up to 1.13 times the fence.
const RETURN_FENCE: f32 = 1.5;

/// The frame without its largest flat piece (a table top, a wall, the lid of a box). A plane fits
/// a plane anywhere along it and turned any way about its normal, so however many of its points
/// match, they say nothing about the place: only the points returned here can. `band` is the
/// distance from the plane that still counts as part of it.
fn off_plane(source: &[(Vec3, Vec3)], band: f32) -> Vec<(Vec3, Vec3)> {
    // Every candidate plane is a measured point with its normal. 200 of them spread over the
    // frame, judged on 800 points, find any plane worth the name.
    let step = source.len().div_ceil(200).max(1);
    let judged = source.len().div_ceil(800).max(1);
    let near = |(p, n): (Vec3, Vec3), (q, m): (Vec3, Vec3)| n.dot(q - p).abs() < band && m.dot(n) > 0.9;
    let Some((p, n)) = source
        .iter()
        .step_by(step)
        .copied()
        .max_by_key(|&c| source.iter().step_by(judged).filter(|&&q| near(c, q)).count())
    else {
        return Vec::new();
    };
    source.iter().filter(|(q, _)| n.dot(*q - p).abs() > band).copied().collect()
}

pub(super) struct Refusal {
    places: Vec<Fit>,
    near: Vec<Transform>,
    pub reason: &'static str,
    pub inliers: usize,
    pub rmse: f32,
    pub conflict: f32,
}

impl Default for Refusal {
    fn default() -> Self {
        Self {
            places: Vec::new(),
            near: Vec::new(),
            reason: "no_fit",
            inliers: 0,
            rmse: f32::INFINITY,
            conflict: 0.,
        }
    }
}

impl Refusal {
    fn set(&mut self, fit: &AlignResult, conflict: f32, reason: &'static str) {
        *self = Self {
            places: std::mem::take(&mut self.places),
            near: std::mem::take(&mut self.near),
            reason,
            inliers: fit.inliers,
            rmse: fit.rmse_mm,
            conflict,
        };
    }
}

impl Tracker {
    pub(super) fn ambiguous_return(
        &self,
        fit: &AlignResult,
        conflict: f32,
        alternatives: &[(AlignResult, f32)],
        n: usize,
    ) -> bool {
        let noise = self.config.max_rmse_mm.max(f32::EPSILON);
        let score = evidence(fit, conflict, noise);
        let uncertainty = 1. / (n as f32).sqrt();
        alternatives.iter().any(|(other, c)| {
            !self.same_fit(&fit.pose, &other.pose)
                && score - evidence(other, *c, noise) <= uncertainty
        })
    }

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

    pub(super) fn recover_gap(
        &self,
        source: &[(Vec3, Vec3)],
        target: &PlaneTarget,
        depth: (&DepthMap, PinholeIntrinsics),
        refusal: &mut Refusal,
    ) -> Option<(AlignResult, f32)> {
        let _span = scancraft_core::prof::span("slam.gap");
        let (ms, last) = self.last_accepted?;
        let now = self.frame_time_ms?;
        let stale = now.saturating_sub(ms) > STALE_POSE_MS;
        let mut starts = vec![last];
        if stale {
            starts.extend(self.returns.places.iter().map(|p| p.last));
            starts.extend(self.returns.near.iter().copied());
        }
        starts.extend(self.recent.predict(now, 2));
        starts.extend(self.recent.predict(now, MIN_SUPPORT_HISTORY));
        let turntable = stale && self.turn_history.is_some();
        if turntable {
            // Eight frames are a third of a second: over a gap of five their noise grows to
            // several degrees, and a round part then settles beside the true turn.
            starts.extend(self.recent.predict(now, POSE_HISTORY));
        }
        starts.extend(self.hint.map(|h| h.pose));
        if self.unconfirmed.is_some() {
            starts.push(self.current_pose);
        }
        if stale || self.lost_frames != 0 {
            if self.lost_frames == 0 || self.latest_imu.is_some() {
                starts.extend(self.relocalization_guesses(source).into_iter().map(|g| g.0));
            } else {
                starts.extend(self.keyframe_guesses(source, self.lost_frames));
            }
        }

        // A stratified sample bounds work on dense depth maps. At 400
        // points a support fraction has at most 2.5 percentage points SE.
        let sample: Vec<_> = source
            .iter()
            .step_by(source.len().div_ceil(400).max(1))
            .copied()
            .collect();
        let noise = self.config.max_rmse_mm.max(f32::EPSILON);
        // On very clean surfaces the recent scatter can be smaller
        // than rounding a single depth sample. One uniform quantization
        // bin has sigma = width / sqrt(12). Keep the same three-sigma
        // fence but do not claim precision below that measurement.
        let rounding = 3. * depth.0.scale_mm / 12_f32.sqrt();
        let fence = if turntable {
            self.returns.limit().max(rounding) * RETURN_RESIDUAL
        } else {
            (self.returns.limit() * if stale { RETURN_FENCE } else { 1. }).max(rounding)
        };
        // Places are ranked on the pass's own residual: on the 1 mm rejection
        // ceiling a fit at twice the usual residual loses almost nothing.
        let scale = if turntable { fence.min(noise) } else { noise };
        let gate = self.config.gates_mm.last().copied()?;
        let mut fits = Vec::new();
        let views = if stale {
            self.older_views()
        } else {
            Vec::new()
        };
        // A handheld scanner that comes back after more than a second may be anywhere: the table
        // alone then fits hundreds of millimetres away as well as in the right place. Turntable
        // passes see a cropped part from a fixed camera and keep the narrow residual fence below.
        let anywhere = stale && self.turn_history.is_none();
        // The table slides just as well after a short loss (a recording came back 18 degrees off
        // after 0.66 s), so a far step asks the points off it there too. Next to the last pose a
        // close-up may be flat.
        let off_table = |fit: &Transform| {
            anywhere || (self.turn_history.is_none() && self.lost_frames > 0 && large_pose_step(&last, fit))
        };
        let sample_off = if anywhere { off_plane(&sample, 2. * gate) } else { Vec::new() };
        // Use the entire gate pyramid, even for a sparse sample. If no
        // start explains the sample, retry from stored camera positions
        // (without centroid translation) and a different group of views.
        let mut tried = Vec::new();
        for stage in 0..2 {
            if stage == 1 {
                if !fits.is_empty() {
                    break;
                }
                starts = self.keyframe_guesses(source, self.lost_frames + 1);
                starts.extend(
                    self.keyframes
                        .iter()
                        .rev()
                        .filter(|k| k.keyframe && !k.discarded)
                        .take(self.config.relocalize_candidates)
                        .map(|k| k.pose),
                );
            }
            for start in starts.drain(..) {
                if tried.iter().any(|p: &Transform| {
                    p.translation.distance(start.translation) < 0.1 * gate
                        && p.rotation.angle_between(start.rotation) < 1e-4
                }) {
                    continue;
                }
                tried.push(start);
                let fit = point_to_plane::settled(
                    &sample,
                    target,
                    start,
                    &self.config.gates_mm,
                    self.config.iterations_per_gate,
                );
                if fit.inliers > refusal.inliers {
                    refusal.set(
                        &fit,
                        self.visibility_conflict(&fit.pose, depth.0, depth.1),
                        "no_fit",
                    );
                }
                if fit.inlier_ratio < self.config.min_inlier_ratio
                    || fit.rmse_mm > noise
                    || self.quick_jump(&fit.pose)
                    || (stale && self.turned_unlike_platter(&fit.pose, now))
                    || !self.imu_consistent(&fit.pose)
                    || !self.colour_consistent(&fit.pose)
                {
                    continue;
                }
                let conflict = self.visibility_conflict(&fit.pose, depth.0, depth.1);
                let reverse = if views.is_empty() {
                    0.
                } else {
                    let contradictions = sample
                        .iter()
                        .filter(|(p, _)| {
                            let world = fit.pose.transform_point3(*p);
                            views.iter().any(|(inv, view)| {
                                view.sees_through(inv.transform_point3(world), 4. * gate)
                            })
                        })
                        .count();
                    contradictions as f32 / sample.len() as f32
                };
                // Rank by what tells places apart, so that a slide along the table neither takes
                // one of the few full fits nor swallows a better place next to it.
                let ranked = if sample_off.is_empty() {
                    fit
                } else {
                    let off = align(&sample_off, target, fit.pose, &[gate], 0).inlier_ratio;
                    AlignResult { inlier_ratio: off.min(fit.inlier_ratio), ..fit }
                };
                fits.push((evidence(&ranked, conflict.max(reverse), scale), fit, reverse));
            }
        }
        fits.sort_by(|a, b| b.0.total_cmp(&a.0));
        let &(score, best, _) = fits.first()?;
        refusal.set(
            &best,
            self.visibility_conflict(&best.pose, depth.0, depth.1),
            "ambiguous",
        );
        // Never allow multiple starts converging to the same basin to
        // outvote a distinct explanation. Two standard errors at p=0.5.
        let uncertainty = 1. / (sample.len() as f32).sqrt();
        if !stale
            && fits.iter().skip(1).any(|(s, fit, _)| {
                score - s <= uncertainty && !self.same_fit(&best.pose, &fit.pose)
            })
        {
            return None;
        }
        let source_off = if self.turn_history.is_none() { off_plane(source, 2. * gate) } else { Vec::new() };
        let mut refined: Vec<Transform> = Vec::new();
        for (_, best, reverse) in fits {
            if !refined.is_empty() && (!stale || refined.len() == if turntable { RETURN_PLACES } else { 3 }) {
                break;
            }
            if refined.iter().any(|p| self.same_fit(p, &best.pose)) {
                continue;
            }
            refined.push(best.pose);
            let fit = point_to_plane::settled(
                source,
                target,
                best.pose,
                &self.config.gates_mm,
                self.config.iterations_per_gate,
            );
            let c = self.visibility_conflict(&fit.pose, depth.0, depth.1);
            if refusal.places.is_empty()
                && (refusal.reason == "ambiguous" || fit.inliers >= refusal.inliers)
            {
                refusal.set(&fit, c.max(reverse), "conflict");
            }
            // The residual hardly judges a handheld return: a slide along a flat table fits smoother
            // than the true place, which also has edges and parts in view. The wide fence only keeps
            // out rough fits, which would stand beside the true place as rivals.
            if off_table(&fit.pose) {
                if fit.inlier_ratio >= self.config.relocalize_min_inlier_ratio && fit.rmse_mm <= noise {
                    refusal.near.push(fit.pose);
                }
                let off = align(&source_off, target, fit.pose, &[gate], 0);
                if source_off.len() < MIN_ALIGN_SURFELS || off.inlier_ratio < OFF_PLANE_SHARE {
                    if refusal.places.is_empty() {
                        refusal.reason = "flat";
                    }
                    continue;
                }
            }
            if stale && fit.rmse_mm > fence {
                if refusal.places.is_empty() {
                    refusal.reason = "residual";
                }
                continue;
            }
            if c.max(reverse) > self.return_conflict_limit(now.saturating_sub(ms), sample.len()) {
                continue;
            }
            let floor = if large_pose_step(&last, &fit.pose) {
                self.registration_limit.max(self.reference_limit())
            } else {
                self.registration_limit
            };
            let reason = if fit.inliers < floor
                || fit.inlier_ratio < self.config.relocalize_min_inlier_ratio
            {
                "support"
            } else if c > self.config.relocalize_max_visibility_conflict {
                "conflict"
            } else {
                "inconsistent"
            };
            if fit.inliers < floor
                || fit.inlier_ratio
                    < self
                        .config
                        .relocalize_min_inlier_ratio
                        .max(self.config.min_inlier_ratio)
                || fit.rmse_mm > noise
                || c > self
                    .config
                    .relocalize_max_visibility_conflict
                    .min(self.config.max_visibility_conflict)
                || self.quick_jump(&fit.pose)
                || !self.imu_consistent(&fit.pose)
                || !self.colour_consistent(&fit.pose)
                // The full fit passed every gate by itself, wherever the sparse one had stopped.
                || (!anywhere && !self.same_fit(&best.pose, &fit.pose))
                || (!stale && self.unconfirmed.is_some() && !self.follows_tentative(&fit.pose))
            {
                if refusal.places.is_empty() {
                    refusal.reason = reason;
                }
                continue;
            }
            refusal.places.push(Fit {
                result: fit,
                conflict: c,
                score: evidence(&fit, c.max(reverse), scale),
            });
        }
        refusal.places.sort_by(|a, b| b.score.total_cmp(&a.score));
        if let Some(first) = refusal.places.first().copied() {
            // On a partial view the fraction beyond the older map
            // cannot rule out a second place. Keep every distinct fit
            // that passed support, visibility and residual checks.
            Some((first.result, first.conflict))
        } else {
            None
        }
    }
}
// Every branch is evaluated against the unchanged pre-loss model.
// Only the winning branch can reach store_frame.
#[derive(Clone, Copy)]
struct Fit {
    result: AlignResult,
    conflict: f32,
    score: f32,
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

struct Place {
    first: Transform,
    last: Transform,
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
    pub(super) locate_rivals: Vec<Transform>,
    last_time: Option<u64>,
}

impl Returns {
    pub(super) fn cancel_release(&mut self) {
        self.ready.clear();
    }

    pub(super) fn clear_pending(&mut self) {
        self.places.clear();
        self.near.clear();
        self.ready.clear();
        self.last_time = None;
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
        refusal: &mut Refusal,
    ) -> Option<(AlignResult, f32)> {
        let now = self.frame_time_ms?;
        let (_, previous) = self.last_accepted?;
        if self
            .returns
            .last_time
            .is_some_and(|then| now <= then || now - then > STALE_POSE_MS)
        {
            self.returns.clear_pending();
        }
        if !refusal.near.is_empty() {
            self.returns.near = std::mem::take(&mut refusal.near);
        }
        let mut old = std::mem::take(&mut self.returns.places);
        self.returns.last_time = Some(now);
        let pivot = source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len() as f32;
        let mut frame = None;
        let mut next = Vec::new();
        let mut winner = None;
        let mut moved = false;
        for candidate in refusal.places.drain(..) {
            let pose = candidate.result.pose;
            let prior = old.iter().position(|p| self.same_fit(&p.last, &pose));
            let mut place = if let Some(i) = prior {
                old.swap_remove(i)
            } else {
                Place {
                    first: pose,
                    last: pose,
                    held: Vec::new(),
                }
            };
            if winner.is_none() {
                // Back where the pass was lost (Resume after a pause, a stream stall): a second
                // frame that agrees is enough, the scanner may be held still. With little
                // support the weak-origin hold still prevents storage.
                let close = !large_pose_step(&previous, &pose);
                moved = prior.is_some() && (close || self.new_view(&place.first, &pose, pivot));
                winner = Some(candidate);
            }
            place.last = pose;
            if !self.track_only
                && place.held.len() < MIN_SUPPORT_HISTORY
                && place
                    .held
                    .last()
                    .is_none_or(|(_, f)| self.new_view(&f.result.pose, &pose, pivot))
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
                place.held.push((sensor.clone(), candidate));
            }
            next.push(place);
        }
        self.returns.places = next;
        let winner = winner?;
        if self.returns.places.len() > 1 || !moved {
            refusal.set(
                &winner.result,
                winner.conflict,
                if self.returns.places.len() > 1 {
                    "ambiguous"
                } else {
                    "waiting_for_movement"
                },
            );
            return None;
        }
        let mut place = self.returns.places.pop()?;
        // Never enqueue the current frame twice. The ordinary path
        // handles it after the final motion and slide checks.
        if let Some(frame) = frame {
            place
                .held
                .retain(|(f, _)| !std::sync::Arc::ptr_eq(f, &frame));
        }
        self.returns.ready = place.held;
        Some((winner.result, winner.conflict))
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
        tracker.hint = Some(PoseHint { kind: HintKind::Prior, pose: Transform::default() });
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
        assert!(!t.turned_unlike_platter(&at(180.), 5000), "no turn measured yet");
        for i in 0..30u64 {
            let pose = at(i as f32 * 0.5);
            t.turn_history.as_mut().unwrap().push_back((i * 100, pose.rotation));
            t.last_accepted = Some((i * 100, pose));
        }
        // 5 degrees per second, last seen at 14.5 degrees and 2.9 s.
        let refused = |deg: f32, s: u64| t.turned_unlike_platter(&at(14.5 + deg), 2900 + s * 1000);
        assert!(!refused(30., 6) && !refused(0., 6) && !refused(45., 6), "slower and faster turns are possible");
        assert!(refused(-60., 6) && refused(120., 6), "the other faces of a box");
        assert!(!refused(180., 36) && refused(0., 36), "half a turn on, the opposite side looks like the last view");
        assert!(!refused(0., 72), "a whole turn");
        t.set_turntable_turn_limit(false);
        assert!(!t.turned_unlike_platter(&at(134.5), 8900), "handheld passes are not limited");
    }

    #[test]
    fn the_timed_starts_keep_their_short_history() {
        let mut h = History::default();
        let mut previous = None;
        for i in 0..100u64 {
            // Even times until the last frames, which come twice as slowly.
            let ms = if i < 92 { i * 50 } else { 4550 + (i - 91) * 100 };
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
}
