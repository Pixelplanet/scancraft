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
use scancraft_slam::{ColourConstraints, HintKind, PoseHint, TrackingState, TrackingStatus};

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

/// What the colour estimator did with one frame, for the replay's colour_diag.csv and tests
/// (stage S0 of the colour-geometry plan): the proposal it made, whether it was handed over or
/// withheld, its support, and what [`scancraft_color::ColorTracker::accept`] did with the final
/// pose. `accept` is the frame's own accept event when [`PoseEstimator::observe`] ran
/// `accept`; it stays `NoPending` (with NaN deviations) for a frame whose pending observation
/// was dropped instead (rejected, withheld, lost).
#[derive(Debug, Clone, Copy, Default)]
pub struct ColourFrameRecord {
    /// The colour proposal (world <- sensor), `None` when the estimate found no pose.
    pub pose: Option<Transform>,
    /// Handed over as `Fixed` / `Prior`; `None` when withheld or without a pose.
    pub kind: Option<HintKind>,
    /// The turntable gate withheld the pose from the tracker.
    pub withheld: bool,
    /// All deduplicated matches of the estimate (the joint fit's rows; stage S3).
    pub matches: u32,
    pub inliers: u32,
    pub depth_inliers: u32,
    pub rms_px: f32,
    /// What accept() did with the final pose of this frame.
    pub accept: scancraft_color::AcceptEvent,
}

/// Turntable gate for a weak colour pose: how far it may sit from the tracker's predicted
/// pose (the constant-velocity guess registration starts from). A weak pose inside this
/// neighbourhood may nudge ICP (handed over as a prior); one outside it is withheld, so a
/// pose that slid tangentially along a revolving surface — or followed the static desk —
/// cannot seed ICP into the slide. The bounds are tight on purpose: measured on the
/// simulator's vase, a 3 deg bound admitted the sliding poses (2.7 deg / 15 mm), this one
/// keeps geometry's accuracy (0.6 deg / 2.5 mm) while still handing consistent weak poses
/// over. Fixed poses must pass the same gate.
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
    /// The config `with_config` was given (the colour-geometry one when its switches are on).
    cg_config: ColorTrackerConfig,
    /// The legacy config (defaults + this pass's depth range). Review finding F4: the
    /// colour-geometry switches act on NoSupport passes only — with a capture volume set
    /// (cropped/supported turntable) the tracker runs this config exactly, so those passes are
    /// bit-identical to before S1. The ablation (`cg_sxc_ablation_anchor_only_vs_edge_only`)
    /// shows proposal anchoring on a cropped pass only weakens colour (withheld 21 -> 164,
    /// estimates 509 -> 390, restarts 3 -> 25) with no turn-ratio benefit, and the measured
    /// basis shows no step-drop defect on supported passes (live XC keeps share 1.00).
    legacy_config: ColorTrackerConfig,
    pub stats: ColourEstimatorStats,
    /// The first-step allowance (`TURNTABLE_FIRST_ROT_DEV_DEG`) is armed from construction
    /// or [`restart`](PoseEstimator::restart) until the tracker accepts a step
    /// (`observe` with Tracking/Slow) — not whenever the prediction happens to be still.
    first_step: bool,
    /// What the last estimate did with its frame (S0 diagnostics, [`PoseEstimator::colour_record`]).
    last_record: Option<ColourFrameRecord>,
    /// The last estimate's colour matches for the joint fit (stage S3), exported only when the
    /// joint stage is armed and the estimate was handed over (not withheld).
    last_constraints: Option<ColourConstraints>,
    /// Export the matches at all (the pipeline arms this when the joint stage is on).
    joint_export: bool,
    /// Export the matches on a capture-volume pass too (the pipeline arms this while the
    /// joint fit is armed there — the turntable volume wait, review finding 9): without the
    /// matches the wait would run the joint fit on stale or no colour.
    joint_export_with_volume: bool,
    /// Stored colour keyframes from a pass opened from disk, waiting for the first colour
    /// picture to check their camera and picture size against (review finding 7, brief point 5).
    pending_stored: Vec<scancraft_color::StoredColourKeyframe>,
    /// Actual tracking references from a live or disk session, restored only after the first new
    /// calibrated picture proves the same camera, calibration and picture size (review finding 5).
    pending_session: Option<scancraft_color::ColourSessionData>,
    /// Whether the joint fit's evidence decided the pose of the frame about to be observed;
    /// `None` when the joint fit was not armed for it.
    joint_decided: Option<bool>,
}

impl ColorPoseEstimator {
    /// `min_mm` / `max_mm`: depth range used to give features 3D points.
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self::with_config(min_mm, max_mm, ColorTrackerConfig::default())
    }

    /// On an explicit tracker config (the colour-geometry stages); the depth range still wins
    /// over the config's own.
    pub fn with_config(min_mm: f32, max_mm: f32, config: ColorTrackerConfig) -> Self {
        let cg_config = ColorTrackerConfig { min_depth_mm: min_mm, max_depth_mm: max_mm, ..config };
        let legacy_config = ColorTrackerConfig { min_depth_mm: min_mm, max_depth_mm: max_mm, ..ColorTrackerConfig::default() };
        Self {
            tracker: ColorTracker::new(cg_config.clone()),
            fixed_min_inliers: 100,
            fixed_max_rms_px: 1.8,
            volume: None,
            cg_config,
            legacy_config,
            stats: ColourEstimatorStats::default(),
            first_step: true,
            last_record: None,
            last_constraints: None,
            joint_export: false,
            joint_export_with_volume: false,
            pending_stored: Vec::new(),
            pending_session: None,
            joint_decided: None,
        }
    }

    /// Arm the export of the frame's colour matches for the joint fit (stage S3).
    pub fn set_joint_export(&mut self, on: bool) {
        self.joint_export = on;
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

    fn set_foreseen(&mut self, pose: Option<Transform>) {
        self.tracker.set_foreseen(pose);
    }

    fn set_led(&mut self, pose: Option<Transform>) {
        self.tracker.set_led(pose);
    }

    fn estimate(&mut self, frame: &SensorFrame, geometry: &FrameGeometry, last_pose: &Transform) -> Option<PoseHint> {
        self.last_record = None;
        self.last_constraints = None;
        self.joint_decided = None;
        self.stats.last_inliers = 0;
        // Review finding F4: the colour-geometry switches act on NoSupport passes only. The
        // volume is set before every estimate (lib.rs), so this picks the config for this frame:
        // cropped/supported passes run the legacy config exactly (bit-identical to before S1).
        self.tracker.config = if self.volume.is_some() { self.legacy_config.clone() } else { self.cg_config.clone() };
        // Review finding 3: an RGB picture without calibration is absent, not a reason to reuse
        // the previous frame's matches. Return before stored keyframes are drained as well.
        let Some(color) = frame.color.as_ref().filter(|colour| colour.camera.is_some()) else {
            self.tracker.abort_frame();
            return None;
        };
        // The tracker scales its camera to the picture below; every handover is judged against
        // that same camera, never just the manifest's first entry.
        let camera = color.camera.as_ref().map(|cam| {
            if (cam.width, cam.height) == (color.image.width, color.image.height) {
                cam.as_ref().clone()
            } else {
                cam.scaled(color.image.width, color.image.height)
            }
        });
        // Review finding 5: actual tracking references cross Continue only when the first new
        // calibrated picture has the same camera, calibration and picture size. Until then they
        // stay pending; an absent or uncalibrated picture returns above without consuming them.
        if let Some(session) = self.pending_session.take() {
            let camera_matches = session.keyframes.is_empty()
                || (session.camera.is_some() && session.camera.as_ref() == camera.as_ref());
            if camera_matches {
                self.tracker.restore_session(session);
            } else {
                log::info!("colour session not taken over: the new picture's camera, calibration or size changed");
                // Geometry is refused, but the one-frame mark remains a refusal-only safeguard.
                self.tracker
                    .restore_session(scancraft_color::ColourSessionData {
                        keyframes: Vec::new(),
                        repeat_seen: session.repeat_seen,
                        repeat_provisional: session.repeat_provisional,
                        camera: None,
                        locating: None,
                    });
            }
        }
        // Review finding 7 (brief point 5): stored keyframes from a pass opened from disk are
        // built into tracking keyframes at the first colour picture whose camera and picture
        // size still match theirs; a changed camera, calibration or picture size hands over
        // nothing. (A frame without a colour picture returns above and leaves them pending.)
        if !self.pending_stored.is_empty() {
            let pending = std::mem::take(&mut self.pending_stored);
            let min = self.tracker.config.min_inliers;
            // Repeat evidence is session-wide refusal state, not a property of only the views
            // that fit in the bounded restore. Reduce it before older pictures are deferred.
            let repeat_mm = pending.iter().filter_map(|k| k.repeat_mm).reduce(f32::min);
            // Newest first, and stop after the tracker's bounded set is full. In particular, do
            // not decode hundreds of older JPEGs only to have restore_keyframes trim them away.
            // Invalid newer entries are skipped; older entries can still supply a valid view.
            let mut built = Vec::with_capacity(self.tracker.config.max_keyframes);
            let mut refused = 0usize;
            for k in pending.iter().rev() {
                if built.len() >= self.tracker.config.max_keyframes {
                    break;
                }
                if let Some(kf) = camera.as_ref().and_then(|cam| self.tracker.keyframe_from_stored(k, cam, min)) {
                    built.push(kf);
                } else {
                    refused += 1;
                }
            }
            let deferred = pending.len().saturating_sub(built.len() + refused);
            built.reverse();
            if !built.is_empty() {
                self.tracker.restore_keyframes(built);
            }
            if repeat_mm.is_some() {
                // An empty restore combines the mark by minimum and cannot erase stronger
                // evidence already restored from the typed session. Stored keyframe marks are
                // self-test evidence: PROVISIONAL (clearable), not the durable one-frame mark.
                self.tracker.restore_session(scancraft_color::ColourSessionData {
                    keyframes: Vec::new(),
                    repeat_seen: None,
                    repeat_provisional: repeat_mm,
                    camera: None,
                    locating: None,
                });
            }
            if refused > 0 || deferred > 0 {
                log::info!("colour keyframes from disk not taken over: {refused} invalid and {deferred} older than the bounded newest set, of {} entries", pending.len());
            }
        }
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
        let pose = self.tracker.estimate_masked(color, depth, last_pose, self.volume.is_some());
        let s = self.tracker.last_stats;
        log::trace!("colour tracking: {s:?}");
        // S0 diagnostics: the frame's record starts here; observe() fills in the accept event.
        self.last_record = Some(ColourFrameRecord {
            pose,
            kind: None,
            withheld: false,
            matches: s.matches as u32,
            inliers: s.inliers as u32,
            depth_inliers: s.depth_inliers as u32,
            rms_px: s.rms_px,
            accept: scancraft_color::AcceptEvent::default(),
        });
        // Stage S3 (brief item 1): the frame's matches reach the joint fit with or without a
        // pose, as long as there are >= 8 of them. Not on a capture-volume pass (the joint
        // fit is not armed there either - review F4 scoping), EXCEPT while the pipeline says
        // the joint fit is armed on the volume pass after all (the turntable volume wait,
        // review finding 9 / brief point 6): there the matches must flow, or the wait runs
        // the joint fit on stale or no colour.
        if self.joint_export && (self.volume.is_none() || self.joint_export_with_volume) {
            self.last_constraints = self.tracker.last_constraints();
        }
        let pose = pose?;
        self.stats.estimates += 1;
        self.stats.last_inliers = s.inliers;
        self.stats.max_inliers = self.stats.max_inliers.max(s.inliers);
        // A zero-iteration pose needs independent depth agreement too.
        let kind = if s.inliers >= self.fixed_min_inliers && s.rms_px <= self.fixed_max_rms_px
            && depth_supported(s.depth_inliers, s.inliers, self.tracker.config.min_inliers)
        {
            HintKind::Fixed
        } else {
            HintKind::Prior
        };
        if let Some((region, predicted)) = &self.volume {
            // Strong depth-supported poses can teach spin even where
            // geometry alone predicts no motion. Bound both the rotation
            // and movement of the platter centre in camera coordinates.
            let fixed_ok = kind == HintKind::Fixed
                && pose.rotation.angle_between(predicted.rotation).to_degrees() <= TURNTABLE_FIRST_ROT_DEV_DEG
                && pose.inverse().transform_point3(region.center).distance(predicted.inverse().transform_point3(region.center)) <= TURNTABLE_MAX_TRANS_DEV_MM
                && {
                    let step = crate::compose(&pose, &last_pose.inverse());
                    let (axis, angle) = step.rotation.to_axis_angle();
                    angle.to_degrees() < TURNTABLE_AXIS_MIN_STEP_DEG || axis.dot(region.normal).abs() >= TURNTABLE_AXIS_MIN_COS
                };
            if !fixed_ok && !turntable_colour_gate(&pose, predicted, last_pose, region, self.first_step) {
                self.stats.withheld += 1;
                if let Some(r) = self.last_record.as_mut() {
                    r.withheld = true;
                }
                self.tracker.abort_frame();
                self.last_constraints = None;
                return None;
            }
        }
        if kind == HintKind::Prior {
            self.stats.handed_prior += 1;
        } else {
            self.stats.handed_fixed += 1;
        }
        if let Some(r) = self.last_record.as_mut() {
            r.kind = Some(kind);
        }
        Some(PoseHint { pose, kind })
    }

    fn colour_constraints(&self) -> Option<ColourConstraints> {
        self.last_constraints.clone()
    }

    fn colour_tracking_points(&self) -> Vec<(glam::Vec2, glam::Vec3)> {
        self.tracker.tracking_points()
    }

    fn colour_repeat_mark(&self) -> Option<f32> {
        self.tracker.repeat_mm()
    }

    fn export_colour_session(&self) -> scancraft_color::ColourSessionData {
        // A session that has not seen a calibrated new picture yet is still the newest state;
        // saving without continuing must not silently discard its references.
        self.pending_session
            .clone()
            .unwrap_or_else(|| self.tracker.export_session())
    }

    fn restore_colour_session(&mut self, data: scancraft_color::ColourSessionData) {
        self.pending_session = Some(data);
    }

    fn set_joint_decided(&mut self, decided: Option<bool>) {
        self.joint_decided = decided;
    }

    fn set_joint_repeat_provisional_cleared(&mut self, cleared: bool) {
        if cleared {
            self.tracker.clear_repeat_provisional();
        }
    }

    fn set_joint_export_with_volume(&mut self, on: bool) {
        self.joint_export_with_volume = on;
    }

    fn set_stored_colour_keyframes(&mut self, keyframes: Vec<scancraft_color::StoredColourKeyframe>) {
        self.pending_stored = keyframes;
    }

    fn colour_stats(&self) -> Option<ColourEstimatorStats> {
        Some(self.stats)
    }

    fn colour_record(&self) -> Option<ColourFrameRecord> {
        self.last_record
    }

    fn colour_tracker_config(&self) -> Option<ColorTrackerConfig> {
        Some(self.tracker.config.clone())
    }

    fn colour_counters(&self) -> Option<scancraft_color::ColorTrackCounters> {
        Some(self.tracker.counters())
    }

    fn observe(&mut self, _frame: &SensorFrame, status: &TrackingStatus) {
        if matches!(status.state, TrackingState::Tracking | TrackingState::Slow) {
            match self.joint_decided {
                Some(true) => self.tracker.accept_joint(&status.current_pose),
                // Followed, but nothing measured pins the pose: it must not anchor colour either.
                Some(false) => self.tracker.keep_bridge(Some(&status.current_pose)),
                None => self.tracker.accept(&status.current_pose),
            }
            if let Some(r) = self.last_record.as_mut() {
                r.accept = self.tracker.last_accept;
            }
            // The first accepted step spends the first-step allowance (see the field).
            self.first_step = false;
        } else if self.joint_decided.is_some() {
            self.tracker.keep_bridge(None);
        } else {
            self.tracker.reject();
        }
    }

    fn observe_recovery(&mut self, _frame: &SensorFrame, _status: &TrackingStatus) {
        self.tracker.reject();
    }

    fn restart(&mut self) {
        self.tracker.reset();
        self.pending_session = None;
        self.first_step = true;
        self.last_constraints = None;
    }
}

fn depth_supported(depth: usize, total: usize, minimum: usize) -> bool {
    depth >= minimum && depth * 2 >= total
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Quat, Vec3};

    #[test]
    fn fixed_requires_current_depth_consensus() {
        assert!(!depth_supported(49, 100, 20));
        assert!(!depth_supported(19, 20, 20));
        assert!(depth_supported(50, 100, 20));
    }

    fn region() -> crate::TurntableRegion {
        crate::TurntableRegion { normal: Vec3::Z, offset: 0.0, center: Vec3::ZERO, radius_mm: 100.0, height_mm: 100.0, plane_margin_mm: 3.0 }
    }

    fn rz(deg: f32) -> Transform {
        Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO)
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

    /// Review finding 3: absent and uncalibrated RGB both invalidate every per-frame colour
    /// output before returning. In particular, neither may re-export the previous picture's
    /// matches or consume the stored-keyframe handover meant for a later calibrated picture.
    #[test]
    fn absent_or_uncalibrated_rgb_clears_all_per_frame_state() {
        use scancraft_driver::mock::{MockDevice, MockMotion};
        use scancraft_driver::{ScanConfig, TrackingMode};

        let config = ScanConfig { tracking: TrackingMode::Color, ..ScanConfig::default() };
        let frame = MockDevice::scan_frame(&config, &MockMotion::default(), 10);
        let geometry = FrameGeometry::default();
        let camera = frame.color.as_ref().unwrap().camera.as_ref().unwrap().as_ref().clone();
        let (width, height) = (frame.color.as_ref().unwrap().image.width, frame.color.as_ref().unwrap().image.height);
        let boot = || {
            let mut est = ColorPoseEstimator::new(150.0, 600.0);
            est.set_joint_export(true);
            est.estimate(&frame, &geometry, &Transform::default());
            est.tracker.accept(&Transform::default());
            assert_eq!(est.tracker.keyframe_count(), 1, "the mock picture bootstraps one keyframe");
            est.estimate(&frame, &geometry, &Transform::default());
            assert!(est.last_constraints.is_some(), "the second calibrated picture exports fresh matches");
            assert!(!est.tracker.tracking_points().is_empty());
            est
        };

        for uncalibrated in [false, true] {
            let mut est = boot();
            let keyframes = est.tracker.keyframe_count();
            est.set_stored_colour_keyframes(vec![scancraft_color::StoredColourKeyframe {
                jpeg: std::sync::Arc::new(Vec::new()),
                sensor_pose: Transform::default(),
                points: Vec::new(),
                camera: camera.clone(),
                width,
                height,
                repeat_mm: None,
            }]);
            est.set_joint_decided(Some(true));
            let mut bad = frame.clone();
            if uncalibrated {
                bad.color.as_mut().unwrap().camera = None;
            } else {
                bad.color = None;
            }
            assert!(est.estimate(&bad, &geometry, &Transform::default()).is_none());
            assert!(est.last_record.is_none());
            assert!(est.last_constraints.is_none(), "uncalibrated={uncalibrated}: stale pipeline rows survived");
            assert!(est.tracker.last_constraints().is_none(), "uncalibrated={uncalibrated}: stale tracker rows survived");
            assert!(est.tracker.tracking_points().is_empty());
            assert_eq!(est.stats.last_inliers, 0);
            assert!(est.joint_decided.is_none());
            assert_eq!(est.pending_stored.len(), 1, "uncalibrated={uncalibrated}: the handover was drained without a calibrated picture");
            assert_eq!(est.tracker.keyframe_count(), keyframes);
            est.tracker.accept(&Transform::default());
            assert_eq!(est.tracker.last_accept.kind, scancraft_color::AcceptKind::NoPending, "uncalibrated={uncalibrated}: an old observation stayed pending");
        }

        // Direct tracker callers get the same invalidation at their own camera early return.
        let mut est = boot();
        let mut colour = frame.color.clone().unwrap();
        colour.camera = None;
        assert!(est.tracker.estimate_masked(&colour, None, &Transform::default(), false).is_none());
        assert!(est.tracker.last_constraints().is_none());
        assert!(est.tracker.tracking_points().is_empty());
        est.tracker.accept(&Transform::default());
        assert_eq!(est.tracker.last_accept.kind, scancraft_color::AcceptKind::NoPending);

        // A calibrated frame that matches but cannot solve is not an abort: its fresh rows still
        // reach the joint fit with no proposal. Only another frame's rows are invalidated.
        let mut est = boot();
        est.tracker.config.min_inliers = usize::MAX;
        let colour = frame.color.clone().unwrap();
        assert!(est.tracker.estimate_masked(&colour, frame.depth.as_ref(), &Transform::default(), false).is_none());
        let rows = est.tracker.last_constraints().expect("fresh no-pose matches still export");
        assert!(rows.proposal.is_none());
        assert!(!rows.obs.is_empty());
    }

    #[test]
    fn typed_session_waits_for_the_same_calibrated_camera_and_picture_size() {
        use scancraft_driver::mock::{MockDevice, MockMotion};
        use scancraft_driver::{ScanConfig, TrackingMode};

        let config = ScanConfig {
            tracking: TrackingMode::Color,
            ..ScanConfig::default()
        };
        let frame = MockDevice::scan_frame(&config, &MockMotion::default(), 10);
        let geometry = FrameGeometry::default();
        let colour = frame.color.as_ref().unwrap();
        let camera = colour.camera.as_ref().unwrap().as_ref().clone();
        let reference = scancraft_color::TrackKeyframeData {
            pose: Transform::default(),
            features: Vec::new(),
            world: Vec::new(),
            image: None,
            repeat_mm: None,
        };
        let session = |camera| scancraft_color::ColourSessionData {
            keyframes: vec![reference.clone()],
            repeat_seen: Some(12.0),
            repeat_provisional: None,
            camera: Some(camera),
            locating: None,
        };
        let mut changed = camera.clone();
        changed.intrinsics.fx += 1.0;
        let resized = camera.scaled(colour.image.width + 2, colour.image.height);
        for (name, stored_camera, want) in [
            ("matching", camera.clone(), 1),
            ("calibration", changed, 0),
            ("size", resized, 0),
        ] {
            let mut est = ColorPoseEstimator::new(150.0, 600.0);
            est.restore_colour_session(session(stored_camera));
            for absent in [false, true] {
                let mut bad = frame.clone();
                if absent {
                    bad.color = None;
                } else {
                    bad.color.as_mut().unwrap().camera = None;
                }
                assert!(est
                    .estimate(&bad, &geometry, &Transform::default())
                    .is_none());
                assert!(
                    est.pending_session.is_some(),
                    "{name}: absent/uncalibrated RGB consumed the session"
                );
                assert_eq!(est.tracker.keyframe_count(), 0);
                assert_eq!(
                    est.export_colour_session().keyframes.len(),
                    1,
                    "{name}: an unvalidated session was not preserved for save"
                );
            }
            est.estimate(&frame, &geometry, &Transform::default());
            assert_eq!(
                est.tracker.keyframe_count(),
                want,
                "{name}: camera validation restored the wrong geometry"
            );
            assert_eq!(
                est.tracker.repeat_mm(),
                Some(12.0),
                "{name}: refusal-only evidence was lost"
            );
        }
    }

    /// Review finding 7 (brief point 5): stored colour keyframes from a pass opened from disk
    /// become tracking keyframes at the first colour picture whose camera and picture size still
    /// match theirs; a changed calibration or picture size hands over nothing. Fails before the
    /// fix: `set_stored_colour_keyframes` did not exist and nothing was ever taken over.
    #[test]
    fn stored_keyframes_from_disk_are_taken_only_when_camera_and_size_match() {
        use scancraft_driver::mock::{MockDevice, MockMotion};
        use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};

        let config = ScanConfig {
            tracking: TrackingMode::Color,
            turntable_mode: TurntableMode::TurntableContinuous,
            ..ScanConfig::default()
        };
        let frame = MockDevice::scan_frame(&config, &MockMotion::default(), 10);
        let color = frame.color.as_ref().expect("the mock frame has a colour picture");
        let camera = color.camera.as_ref().expect("the mock colour picture is calibrated").as_ref().clone();
        let (w, h) = (color.image.width, color.image.height);
        let jpeg = scancraft_color::keyframe::encode_rgb_jpeg(&color.image).expect("the picture encodes as JPEG");
        // Every full-resolution pixel a feature can land on has a stored point within 1.5 px
        // (a 2 px grid), so feature detection, not the point supply, decides the outcome.
        let mut points = Vec::new();
        let mut y = 0.0f32;
        while y < h as f32 {
            let mut x = 0.0f32;
            while x < w as f32 {
                points.push((glam::Vec2::new(x, y), Vec3::new(x, y, 500.0)));
                x += 2.0;
            }
            y += 2.0;
        }
        let stored = |camera: scancraft_core::ColorCamera, width: u32, height: u32| {
            vec![scancraft_color::StoredColourKeyframe {
                jpeg: jpeg.clone(),
                sensor_pose: Transform::default(),
                points: points.clone(),
                camera,
                width,
                height,
                repeat_mm: None,
            }]
        };
        let geometry = FrameGeometry::default();

        let mut est = ColorPoseEstimator::new(150.0, 600.0);
        est.set_stored_colour_keyframes(stored(camera.clone(), w, h));
        est.estimate(&frame, &geometry, &Transform::default());
        assert!(est.tracker.keyframe_count() > 0, "matching camera and picture size hands the stored keyframes over");

        let mut est = ColorPoseEstimator::new(150.0, 600.0);
        let mut changed = camera.clone();
        changed.intrinsics.fx += 1.0;
        est.set_stored_colour_keyframes(stored(changed.clone(), w, h));
        est.estimate(&frame, &geometry, &Transform::default());
        assert_eq!(est.tracker.keyframe_count(), 0, "a changed calibration hands over nothing");

        let mut est = ColorPoseEstimator::new(150.0, 600.0);
        est.set_stored_colour_keyframes(stored(camera.clone(), w + 2, h));
        est.estimate(&frame, &geometry, &Transform::default());
        assert_eq!(est.tracker.keyframe_count(), 0, "a changed picture size hands over nothing");

        // Run 2: validate EVERY entry, not just pending[0]. Before this fix the first case
        // hands over nothing (the changed first entry vetoes the matching second), and the
        // second hands over both (the matching first entry lets the changed second through).
        for changed_first in [true, false] {
            let (first, second) = if changed_first {
                (stored(changed.clone(), w, h), stored(camera.clone(), w, h))
            } else {
                (stored(camera.clone(), w, h), stored(changed.clone(), w, h))
            };
            let mut est = ColorPoseEstimator::new(150.0, 600.0);
            est.set_stored_colour_keyframes(first.into_iter().chain(second).collect());
            est.estimate(&frame, &geometry, &Transform::default());
            assert_eq!(
                est.tracker.keyframe_count(), 1,
                "changed_first={changed_first}: only the entry whose camera and size match may be taken over"
            );
        }

        // Review finding 6: a long manifest must not decode every JPEG before the tracker trims
        // its ten views. Empty pairs and min_inliers=0 isolate the restore loop from feature
        // detection; the JPEG Arc is shared by all 500 entries.
        let entry = scancraft_color::StoredColourKeyframe {
            jpeg: jpeg.clone(),
            sensor_pose: Transform::default(),
            points: Vec::new(),
            camera: camera.clone(),
            width: w,
            height: h,
            repeat_mm: None,
        };
        let many: Vec<_> = (0..500)
            .map(|i| scancraft_color::StoredColourKeyframe {
                repeat_mm: (i == 0).then_some(7.5),
                ..entry.clone()
            })
            .collect();
        assert_eq!(std::sync::Arc::strong_count(&many[0].jpeg), 502, "entries must share the project's JPEG buffer (the original, the template and 500 entries)");
        // Newest entries that cannot be tracking references are skipped, not allowed to displace
        // the newest valid views or to cause grey-view construction. Camera/size refusal happens
        // before decoding; a corrupt JPEG never reaches feature detection.
        let wrong_camera = scancraft_color::StoredColourKeyframe { camera: changed.clone(), ..entry.clone() };
        let corrupt = scancraft_color::StoredColourKeyframe { jpeg: std::sync::Arc::new(vec![0; 32]), ..entry.clone() };
        let invalid: Vec<_> = (0..25).map(|_| wrong_camera.clone()).chain((0..25).map(|_| corrupt.clone())).collect();
        let mut est = ColorPoseEstimator::new(150.0, 600.0);
        est.tracker.config.min_inliers = 0;
        est.cg_config.min_inliers = 0;
        est.legacy_config.min_inliers = 0;
        est.set_stored_colour_keyframes(many.into_iter().chain(invalid).collect());
        est.estimate(&frame, &geometry, &Transform::default());
        assert_eq!(est.tracker.stored_builds(), 10, "the restore decoded older or invalid JPEGs before trimming");
        assert_eq!(est.tracker.keyframe_count(), 10, "the bounded newest valid views were not retained");
        assert_eq!(
            est.tracker.repeat_mm(),
            Some(7.5),
            "deferred pictures must not take their repeat evidence with them"
        );
    }
}
