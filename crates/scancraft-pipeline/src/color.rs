//! Color tracking (Revo tracking mode 3) as a [`PoseEstimator`]: RGB features matched against
//! recent colour keyframes give the sensor pose. The work is in `scancraft_color::ColorTracker`.
//!
//! Weak colour estimates are handed to the geometric tracker as a [`HintKind::Prior`] (ICP
//! refines and validates them). Strong ones are [`HintKind::Fixed`]: on flat or revolving
//! surfaces, exactly where Color tracking is needed, point-to-plane ICP cannot observe sliding
//! or turning along the surface and drifts away from a correct prior (measured with
//! `scancraft-color/examples/color_track_eval.rs`, see docs/protocol/color.md).
//!
//! Turntable capture: the depth handed to the colour tracker is cut to the capture volume
//! ([`PoseEstimator::set_turntable_volume`]), so only features on the turning object get a 3D
//! point. Keyframes keep only such points, so matches — and the pose — follow the object, not
//! the static desk that fills most of the image. Handheld passes get no volume and are unchanged.

use crate::{FrameGeometry, PoseEstimator};
use scancraft_color::{ColorTracker, ColorTrackerConfig};
use scancraft_core::{SensorFrame, Transform};
use scancraft_slam::{HintKind, PoseHint, TrackingState, TrackingStatus};

/// What the colour estimator did, for tests and diagnostics: how many estimates it produced,
/// how many it handed to the tracker (as fixed or as priors) and how many it withheld.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ColourEstimatorStats {
    pub estimates: usize,
    pub handed_fixed: usize,
    pub handed_prior: usize,
    pub withheld: usize,
    /// Inliers of the most recent estimate.
    pub last_inliers: usize,
    /// Most inliers any estimate reached.
    pub max_inliers: usize,
}

/// Turntable gate for a weak colour pose: how far it may sit from the tracker's predicted
/// pose (the constant-velocity guess registration starts from). A weak pose inside this
/// neighbourhood may nudge ICP (handed over as a prior); one outside it is withheld, so a
/// pose that slid tangentially along a revolving surface — or followed the static desk —
/// cannot seed ICP into the slide. The bounds are tight on purpose: measured on the
/// simulator's vase, a 3 deg bound admitted the sliding poses (2.7 deg / 15 mm), this one
/// keeps geometry's accuracy (0.6 deg / 2.5 mm) while still handing consistent weak poses
/// over. A strong pose is handed over as fixed ungated (below).
const TURNTABLE_MAX_ROT_DEV_DEG: f32 = 1.0;
/// On the first accepted step after a start/reset only (`allow_first_step`, still carrying
/// no step), a colour step about the axis may be this far from the prediction — otherwise
/// a symmetric part turning faster than the gate could never teach the velocity its spin,
/// because every weak pose that carries the spin is withheld for deviating by exactly that
/// spin. It must not apply whenever the prediction merely happens to be still (between
/// Step-mode jumps, after a loss): there a weak pose could slide about the axis by up to
/// this much every frame and teach the velocity the slide. Once one step is accepted the
/// tight bound above applies again.
const TURNTABLE_FIRST_ROT_DEV_DEG: f32 = 2.5;
const TURNTABLE_MAX_TRANS_DEV_MM: f32 = 6.0;
/// A colour step larger than this must turn about the turntable axis (the object's frame
/// `normal`); smaller steps carry no axis information.
const TURNTABLE_AXIS_MIN_STEP_DEG: f32 = 1.0;
const TURNTABLE_AXIS_MIN_COS: f32 = 0.9;

/// Whether `pose` may be handed to the tracker as a prior in turntable capture: close to
/// the predicted pose, and its step from `last_pose` turning about the capture volume's
/// axis. `predicted` is the same prediction the crop used for this frame.
pub fn turntable_colour_gate(pose: &Transform, predicted: &Transform, last_pose: &Transform, region: &crate::TurntableRegion, allow_first_step: bool) -> bool {
    let rot_dev = pose.rotation.angle_between(predicted.rotation).to_degrees();
    let trans_dev = (pose.translation - predicted.translation).length();
    let predicted_step = predicted.rotation.angle_between(last_pose.rotation).to_degrees();
    let rot_limit = if allow_first_step && predicted_step < 0.3 { TURNTABLE_FIRST_ROT_DEV_DEG } else { TURNTABLE_MAX_ROT_DEV_DEG };
    if rot_dev > rot_limit || trans_dev > TURNTABLE_MAX_TRANS_DEV_MM {
        return false;
    }
    let step = crate::compose(pose, &last_pose.inverse());
    let (axis, angle) = step.rotation.to_axis_angle();
    angle.to_degrees() < TURNTABLE_AXIS_MIN_STEP_DEG || axis.dot(region.normal).abs() >= TURNTABLE_AXIS_MIN_COS
}

pub struct ColorPoseEstimator {
    pub tracker: ColorTracker,
    /// Estimates with at least this many inliers ...
    pub fixed_min_inliers: usize,
    /// ... and at most this RMS reprojection error (px) are used as fixed poses. Set
    /// `fixed_min_inliers` to `usize::MAX` to always let ICP refine.
    pub fixed_max_rms_px: f32,
    /// Turntable capture volume in the tracker (object) frame with this frame's predicted
    /// pose, set before every estimate; `None` outside turntable capture.
    volume: Option<(crate::TurntableRegion, Transform)>,
    pub stats: ColourEstimatorStats,
    /// The first-step allowance (`TURNTABLE_FIRST_ROT_DEV_DEG`) is armed from construction
    /// or [`restart`](PoseEstimator::restart) until the tracker accepts a step
    /// (`observe` with Tracking/Slow) — not whenever the prediction happens to be still.
    first_step: bool,
}

impl ColorPoseEstimator {
    /// `min_mm` / `max_mm`: depth range used to give features 3D points.
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self {
            tracker: ColorTracker::new(ColorTrackerConfig { min_depth_mm: min_mm, max_depth_mm: max_mm, ..ColorTrackerConfig::default() }),
            fixed_min_inliers: 100,
            fixed_max_rms_px: 1.8,
            volume: None,
            stats: ColourEstimatorStats::default(),
            first_step: true,
        }
    }
}

impl PoseEstimator for ColorPoseEstimator {
    fn name(&self) -> &'static str {
        "colour features"
    }

    fn is_colour(&self) -> bool {
        true
    }

    fn set_turntable_volume(&mut self, volume: Option<(crate::TurntableRegion, Transform)>) {
        self.volume = volume;
    }

    fn estimate(&mut self, frame: &SensorFrame, geometry: &FrameGeometry, last_pose: &Transform) -> Option<PoseHint> {
        let color = frame.color.as_ref()?;
        let depth = geometry.depth.as_ref().or(frame.depth.as_ref());
        // Turntable: cut the depth to the capture volume at the predicted pose, so features
        // off the object get no 3D point and cannot enter a keyframe either — unless the
        // depth source already cropped its depth to this volume (`depth_cropped`: the
        // turntable filter and the dot depth both do), in which case masking again would
        // only repeat the same per-pixel pass for every frame.
        let masked;
        let depth = match (depth, self.volume.as_ref()) {
            (Some(d), Some((region, predicted))) if !geometry.depth_cropped => {
                masked = crate::turntable::mask_depth_to_volume(d, region, predicted);
                Some(&masked)
            }
            (d, _) => d,
        };
        let pose = self.tracker.estimate(color, depth, last_pose)?;
        let s = self.tracker.last_stats;
        log::trace!("colour tracking: {s:?}");
        self.stats.estimates += 1;
        self.stats.last_inliers = s.inliers;
        self.stats.max_inliers = self.stats.max_inliers.max(s.inliers);
        let kind = if s.inliers >= self.fixed_min_inliers && s.rms_px <= self.fixed_max_rms_px { HintKind::Fixed } else { HintKind::Prior };
        // Turntable: a weak pose is handed over as a prior only inside the gate around the
        // prediction (`turntable_colour_gate`). Ungated, weak poses on the simulator slid
        // tangentially (~1 deg/frame once a revolving surface's features match shading
        // edges instead of material points) and seeded ICP into the same slide — measured
        // 2.7 deg / 15 mm against 0.5 deg / 2 mm for geometry alone; blanket withholding
        // instead threw colour away exactly where geometry is blind (a rotationally
        // symmetric but textured part: ICP cannot see the turn, a gated colour step can
        // carry it, and the tracker keeps the prior because point-to-plane ICP has no
        // gradient against it). Strong poses are handed over as fixed ungated. The colour
        // tracker is unaffected internally: its estimate succeeded, so `observe` still
        // keyframes this frame at the tracker's pose and the next estimate matches against
        // correctly placed points.
        if kind == HintKind::Prior {
            if let Some((region, predicted)) = &self.volume {
                if !turntable_colour_gate(&pose, predicted, last_pose, region, self.first_step) {
                    self.stats.withheld += 1;
                    log::debug!("colour tracking (turntable): weak pose withheld by gate, {s:?}");
                    return None;
                }
            }
            self.stats.handed_prior += 1;
        } else {
            self.stats.handed_fixed += 1;
        }
        Some(PoseHint { pose, kind })
    }

    fn colour_stats(&self) -> Option<ColourEstimatorStats> {
        Some(self.stats)
    }

    fn observe(&mut self, _frame: &SensorFrame, status: &TrackingStatus) {
        if matches!(status.state, TrackingState::Tracking | TrackingState::Slow) {
            self.tracker.accept(&status.current_pose);
            // The first accepted step spends the first-step allowance (see the field).
            self.first_step = false;
        } else {
            self.tracker.reject();
        }
    }

    fn observe_recovery(&mut self, _frame: &SensorFrame, _status: &TrackingStatus) {
        self.tracker.reject();
    }

    fn restart(&mut self) {
        self.first_step = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Quat, Vec3};
    use crate::{pipeline_for, DepthSource, OnDeviceDepth, TurntableRegion};
    use scancraft_core::{DepthMap, PinholeIntrinsics};
    use scancraft_driver::{ScanConfig, TrackingMode};
    use scancraft_slam::Tracker;

    fn region() -> crate::TurntableRegion {
        crate::TurntableRegion { normal: Vec3::Z, offset: 0.0, center: Vec3::ZERO, radius_mm: 100.0, height_mm: 100.0, plane_margin_mm: 3.0 }
    }

    fn rz(deg: f32) -> Transform {
        Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO)
    }

    #[test]
    fn conflicted_fixed_colour_pose_cannot_move_or_record_the_pass() {
        use scancraft_driver::mock::{MockDevice, MockMotion};
        use std::sync::{Arc, Mutex};

        struct VolumeDepth(OnDeviceDepth);
        impl DepthSource for VolumeDepth {
            fn name(&self) -> &'static str { "test depth" }
            fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
                self.0.process(frame)
            }
            fn turntable_object_volume(&self) -> Option<(TurntableRegion, Transform)> {
                Some((region(), Transform::default()))
            }
        }

        // Supply a deterministic strong pose while exercising the real estimator's pending
        // observation and both of its pipeline verdict paths.
        struct FixedColour {
            estimator: Arc<Mutex<ColorPoseEstimator>>,
            observation: SensorFrame,
        }
        impl PoseEstimator for FixedColour {
            fn name(&self) -> &'static str { "test colour" }
            fn is_colour(&self) -> bool { true }
            fn estimate(&mut self, frame: &SensorFrame, _: &FrameGeometry, last: &Transform) -> Option<PoseHint> {
                if frame.color.is_some() {
                    self.estimator.lock().unwrap().estimate(&self.observation, &FrameGeometry::default(), last);
                }
                let pose = match frame.frame_index {
                    2 | 4 => Transform::from_translation(Vec3::X * 4.0),
                    3 => Transform::from_rotation_translation(Quat::from_rotation_x(0.05), Vec3::X * 15.0),
                    _ => Transform::default(),
                };
                Some(PoseHint { pose, kind: HintKind::Fixed })
            }
            fn observe(&mut self, frame: &SensorFrame, status: &TrackingStatus) {
                self.estimator.lock().unwrap().observe(frame, status);
            }
            fn observe_recovery(&mut self, frame: &SensorFrame, status: &TrackingStatus) {
                self.estimator.lock().unwrap().observe_recovery(frame, status);
            }
        }

        let config = ScanConfig { tracking: TrackingMode::Color, ..ScanConfig::default() };
        let mock = MockDevice::scan_frame(&config, &MockMotion::default(), 10);
        let mut pipeline = pipeline_for(&config, 150.0, 400.0).unwrap();
        pipeline.depth = Box::new(VolumeDepth(OnDeviceDepth::new(150.0, 400.0)));
        let estimator = Arc::new(Mutex::new(ColorPoseEstimator::new(150.0, 600.0)));
        pipeline.pose = Some(Box::new(FixedColour { estimator: estimator.clone(), observation: mock.clone() }));
        let mut tracker = Tracker::new();
        let k = PinholeIntrinsics { fx: 80.0, fy: 80.0, cx: 32.0, cy: 24.0 };
        let frame = |index| {
            let has_box = index != 3;
            let data = (0..48).flat_map(|y| (0..64).map(move |x| {
                if has_box && (15..50).contains(&x) && (10..39).contains(&y) { 27000 } else { 30000 }
            })).collect();
            let mut frame = SensorFrame::new(index, index * 66);
            frame.depth = Some(DepthMap::new(64, 48, 0.01, data).with_intrinsics(k));
            if index >= 3 {
                frame.color = mock.color.clone();
            }
            frame
        };

        pipeline.process(&frame(1), &mut tracker).unwrap();
        pipeline.process(&frame(2), &mut tracker).unwrap();
        let pose = tracker.current_pose;
        let predicted = tracker.predicted_pose();
        assert_ne!(pose.translation, predicted.translation);
        let status = pipeline.process(&frame(3), &mut tracker).unwrap();
        assert!(status.visibility_conflict > 0.12, "{status:?}");
        assert!(status.keyframe.is_none());
        let bad_pose = tracker.current_pose.translation != pose.translation;
        let bad_velocity = tracker.predicted_pose().translation != predicted.translation;
        let bad_reference = estimator.lock().unwrap().tracker.keyframe_count();
        let bad_recording = pipeline.color.as_ref().unwrap().keyframes().len();
        assert_eq!((bad_pose, bad_velocity, bad_reference, bad_recording), (false, false, 0, 0));
        pipeline.process(&frame(4), &mut tracker).unwrap();
        assert_eq!(estimator.lock().unwrap().tracker.keyframe_count(), 1);
        let rgb = pipeline.take_new_rgb_keyframes();
        assert_eq!(rgb.len(), 1);
        assert_eq!(rgb[0].depth_frame_index, 4);
    }

    #[test]
    fn recovery_pose_cannot_seed_the_colour_map_or_spend_the_first_step() {
        use scancraft_driver::mock::{MockDevice, MockMotion};
        use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};

        let config = ScanConfig {
            tracking: TrackingMode::Color,
            turntable_mode: TurntableMode::TurntableContinuous,
            ..ScanConfig::default()
        };
        let frame = MockDevice::scan_frame(&config, &MockMotion::default(), 10);
        let mut estimator = ColorPoseEstimator::new(150.0, 600.0);
        let mut tracker = scancraft_slam::Tracker::new();
        let shifted = Transform::from_translation(Vec3::X * 45.0);
        let mut status = tracker.follow_pose(Some(PoseHint { pose: shifted, kind: HintKind::Fixed }));
        status.state = TrackingState::Slow;
        let geometry = FrameGeometry::default();

        estimator.estimate(&frame, &geometry, &Transform::default());
        estimator.observe_recovery(&frame, &status);
        assert_eq!(estimator.tracker.keyframe_count(), 0);
        assert!(estimator.first_step);
        estimator.tracker.accept(&shifted);
        assert_eq!(estimator.tracker.keyframe_count(), 0, "recovery must drop the pending observation");

        estimator.estimate(&frame, &geometry, &Transform::default());
        let trusted = tracker.follow_pose(Some(PoseHint { pose: Transform::default(), kind: HintKind::Fixed }));
        estimator.observe(&frame, &trusted);
        assert_eq!(estimator.tracker.keyframe_count(), 1, "fixture supplies a usable colour observation");
    }

    #[test]
    fn the_gate_accepts_a_step_about_the_axis_close_to_the_prediction() {
        let last = Transform::default();
        let predicted = rz(2.0);
        // The material-texture case: colour sees the 2 deg turn geometry also predicted.
        assert!(turntable_colour_gate(&rz(2.5), &predicted, &last, &region(), false));
        // No step at all: nothing to check an axis against.
        assert!(turntable_colour_gate(&last, &last, &last, &region(), false));
    }

    #[test]
    fn the_gate_lets_a_first_axial_step_through_when_the_prediction_is_still() {
        let last = Transform::default();
        // First accepted step after a start/reset, prediction still: a 2 deg step about
        // the axis is the turn colour exists to teach the velocity.
        assert!(turntable_colour_gate(&rz(2.0), &last, &last, &region(), true));
        // The same deviation against a prediction that already steps is withheld.
        assert!(!turntable_colour_gate(&rz(4.5), &rz(2.0), &last, &region(), true));
        // And a still prediction does not admit an off-axis step.
        let side = Transform::from_rotation_translation(Quat::from_rotation_x(2.0f32.to_radians()), Vec3::ZERO);
        assert!(!turntable_colour_gate(&side, &last, &last, &region(), true));
    }

    /// M3: the first-step allowance must not fire merely because the prediction is still
    /// (between Step-mode jumps, after a loss, at rest): with the allowance spent, a 2 deg
    /// axial slide against a still prediction is withheld by the tight bound.
    #[test]
    fn a_still_prediction_without_first_step_does_not_admit_an_axial_slide() {
        let last = Transform::default();
        assert!(!turntable_colour_gate(&rz(2.0), &last, &last, &region(), false));
        assert!(turntable_colour_gate(&rz(0.5), &last, &last, &region(), false));
    }

    #[test]
    fn the_gate_rejects_slides_and_off_axis_steps() {
        let last = Transform::default();
        let predicted = rz(2.0);
        // Tangential slide: 10 deg on from the prediction.
        assert!(!turntable_colour_gate(&rz(12.0), &predicted, &last, &region(), false));
        // Close to the prediction but the step itself turns about a side axis.
        let side = Transform::from_rotation_translation(Quat::from_rotation_x(2.0f32.to_radians()), Vec3::ZERO);
        assert!(!turntable_colour_gate(&side, &predicted, &last, &region(), false));
        // Far translation.
        let far = Transform::from_rotation_translation(Quat::from_rotation_z(2.0f32.to_radians()), Vec3::new(200.0, 0.0, 0.0));
        assert!(!turntable_colour_gate(&far, &predicted, &last, &region(), false));
    }
}
