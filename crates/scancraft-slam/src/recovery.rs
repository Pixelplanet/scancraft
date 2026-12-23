//! Geometry-only return search. Device time proposes starts, never votes for one.
use super::*;
use point_to_plane::AlignResult;
use std::collections::VecDeque;

#[derive(Default)]
pub(super) struct History(VecDeque<(u64, Transform)>);

impl History {
    pub fn push(&mut self, previous: Option<(u64, Transform)>, time: u64, pose: Transform) {
        if previous.is_none() || self.0.back().is_some_and(|(t, _)| time <= *t) {
            self.0.clear();
        }
        if self.0.len() == MIN_SUPPORT_HISTORY {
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
        for i in 1..self.0.len() {
            dt[i - 1] = self.0[i].0 - self.0[i - 1].0;
        }
        let n = self.0.len() - 1;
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

pub(super) struct Refusal {
    pub reason: &'static str,
    pub inliers: usize,
    pub rmse: f32,
    pub conflict: f32,
}

impl Default for Refusal {
    fn default() -> Self {
        Self {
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
        !self.pose_led
            && self.config.dense_marker.is_none()
            && self
                .hint
                .is_none_or(|h| self.colour_pose && h.kind != HintKind::Fixed)
    }

    pub(super) fn missed_input(&self) -> bool {
        if self.pose_led
            || self.config.dense_marker.is_some()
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
        starts.extend(self.recent.predict(now, 2));
        starts.extend(self.recent.predict(now, MIN_SUPPORT_HISTORY));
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
        let gate = self.config.gates_mm.last().copied()?;
        let mut fits = Vec::new();
        let views = if stale {
            self.older_views()
        } else {
            Vec::new()
        };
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
                fits.push((evidence(&fit, conflict.max(reverse), noise), fit, reverse));
            }
        }
        fits.sort_by(|a, b| b.0.total_cmp(&a.0));
        let &(score, best, reverse) = fits.first()?;
        refusal.set(
            &best,
            self.visibility_conflict(&best.pose, depth.0, depth.1),
            "ambiguous",
        );
        // Never allow multiple starts converging to the same basin to
        // outvote a distinct explanation. Two standard errors at p=0.5.
        let uncertainty = 1. / (sample.len() as f32).sqrt();
        if fits
            .iter()
            .skip(1)
            .any(|(s, fit, _)| score - s <= uncertainty && !self.same_fit(&best.pose, &fit.pose))
        {
            return None;
        }
        let fit = point_to_plane::settled(
            source,
            target,
            best.pose,
            &self.config.gates_mm,
            self.config.iterations_per_gate,
        );
        let c = self.visibility_conflict(&fit.pose, depth.0, depth.1);
        refusal.set(&fit, c.max(reverse), "conflict");
        if c.max(reverse) > self.return_conflict_limit(now.saturating_sub(ms), sample.len()) {
            return None;
        }
        let floor = if large_pose_step(&last, &fit.pose) {
            self.registration_limit.max(self.reference_limit())
        } else {
            self.registration_limit
        };
        refusal.reason =
            if fit.inliers < floor || fit.inlier_ratio < self.config.relocalize_min_inlier_ratio {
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
            || !self.same_fit(&best.pose, &fit.pose)
            || (self.unconfirmed.is_some() && !self.follows_tentative(&fit.pose))
        {
            return None;
        }
        Some((fit, c))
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
