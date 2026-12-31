//! Evidence accumulated while a weak-print hold prevents fusion.
use super::{PoseEstimator, StillBackgroundVerdict as Verdict};
use scancraft_core::SensorFrame;
use scancraft_slam::{Tracker, TrackingState, TrackingStatus};

#[derive(Default)]
pub(super) struct Proof {
    start: Option<glam::Quat>,
    last: Option<(u64, glam::Quat)>,
    steps: usize,
}

impl Proof {
    pub(super) fn observe(
        &mut self,
        frame: &SensorFrame,
        status: &TrackingStatus,
        tracker: &Tracker,
        estimator: Option<&dyn PoseEstimator>,
        empty: bool,
        verdict: Verdict,
    ) -> bool {
        if !matches!(status.state, TrackingState::Tracking | TrackingState::Slow)
            || !matches!(verdict, Verdict::Quiet | Verdict::InStep)
            || tracker.on_trial()
        {
            *self = Self::default();
            return false;
        }
        // Only a new world can use relative picture motion without an absolute place.
        if empty && verdict == Verdict::InStep {
            return true;
        }
        let pose = &status.current_pose;
        let cfg = tracker.config();
        // The pass must both have demonstrated shape support and still have it
        // on this fit. A fixed hint has no scored surface ratio.
        let fit = tracker.last_fit();
        let surface = !empty && tracker.shape_holds()
            && fit.surface_hold.is_some_and(|v| f64::from(v) >= cfg.joint_colour.holds_now)
            && fit.accepted_ratio.is_some_and(|r| r >= cfg.relocalize_min_inlier_ratio.max(cfg.min_inlier_ratio))
            && status.inliers >= tracker.registration_limit()
            && status.rmse_mm <= cfg.max_rmse_mm
            && status.visibility_conflict <= cfg.relocalize_max_visibility_conflict.min(cfg.max_visibility_conflict);
        if !surface && !estimator.is_some_and(|p| p.print_anchor(pose) || (empty && p.has_platter())) {
            *self = Self::default();
            return false;
        }
        let now = frame.timestamp_ms;
        let r = pose.rotation;
        // A single jump to another alignment is not a measured turn.
        if self.last.is_some_and(|(t, q)| now <= t || now - t > 500 || q.angle_between(r).to_degrees() >= super::picture_turn::PROVEN_DEG) {
            *self = Self::default();
        }
        self.last = Some((now, r));
        self.steps += 1;
        let start = *self.start.get_or_insert(r);
        self.steps >= 3 && start.angle_between(r).to_degrees() >= super::picture_turn::PROVEN_DEG
    }
}
