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
}

impl ColorPoseEstimator {
    /// `min_mm` / `max_mm`: depth range used to give features 3D points.
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self {
            tracker: ColorTracker::new(ColorTrackerConfig { min_depth_mm: min_mm, max_depth_mm: max_mm, ..ColorTrackerConfig::default() }),
            fixed_min_inliers: 100,
            fixed_max_rms_px: 1.8,
            volume: None,
        }
    }
}

impl PoseEstimator for ColorPoseEstimator {
    fn name(&self) -> &'static str {
        "colour features"
    }

    fn set_turntable_volume(&mut self, volume: Option<(crate::TurntableRegion, Transform)>) {
        self.volume = volume;
    }

    fn estimate(&mut self, frame: &SensorFrame, geometry: &FrameGeometry, last_pose: &Transform) -> Option<PoseHint> {
        let color = frame.color.as_ref()?;
        let depth = geometry.depth.as_ref().or(frame.depth.as_ref());
        // Turntable: cut the depth to the capture volume at the predicted pose, so features
        // off the object get no 3D point and cannot enter a keyframe either. (The dense
        // depth source already masks its image; the dot pattern's inner pipeline does not
        // come through the turntable filter, and a mask cut by the live AI mask may not.)
        let masked;
        let depth = match (depth, self.volume.as_ref()) {
            (Some(d), Some((region, predicted))) => {
                masked = crate::turntable::mask_depth_to_volume(d, region, predicted);
                Some(&masked)
            }
            (d, _) => d,
        };
        let pose = self.tracker.estimate(color, depth, last_pose)?;
        let s = self.tracker.last_stats;
        log::trace!("colour tracking: {s:?}");
        let kind = if s.inliers >= self.fixed_min_inliers && s.rms_px <= self.fixed_max_rms_px { HintKind::Fixed } else { HintKind::Prior };
        // Turntable: weak poses are not handed over at all. On the simulator they slide
        // tangentially (~1 deg/frame once a revolving surface's features start matching
        // shading edges instead of material points) and, tried first by the geometric
        // tracker, they seed ICP into the same slide — measured 2.7 deg / 15 mm against
        // 0.5 deg / 2 mm for geometry alone on the same cropped cloud. Strong poses are
        // still handed over as fixed. The colour tracker is unaffected internally: its
        // estimate succeeded, so `observe` still keyframes this frame at the tracker's
        // pose and the next estimate matches against correctly placed points.
        if self.volume.is_some() && kind == HintKind::Prior {
            log::debug!("colour tracking (turntable): weak pose withheld, {s:?}");
            return None;
        }
        Some(PoseHint { pose, kind })
    }

    fn observe(&mut self, _frame: &SensorFrame, status: &TrackingStatus) {
        if matches!(status.state, TrackingState::Tracking | TrackingState::Slow) {
            self.tracker.accept(&status.current_pose);
        } else {
            self.tracker.reject();
        }
    }
}
