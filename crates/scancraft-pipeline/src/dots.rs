//! Tracking on the dot pattern for modes whose own geometry is too sparse to track on (Cross
//! Lines with dots, `SensorFrame::dots`).
//!
//! The laser lines of one frame cover a few thousand points on a handful of curves; aligning
//! them to the model is unreliable, and colour features need dense depth to become 3D points.
//! The dot pair of the same frame gives that dense depth. [`DotsPose`] runs a complete inner
//! pipeline on it (stereo depth, optionally colour features, its own geometric tracker) and
//! hands the resulting pose to the outer tracker as a fixed pose, so the outer model is fused
//! from the precise line points only.

use crate::{DepthSource, FrameGeometry, PassPipeline, PoseEstimator};
use scancraft_core::{SensorFrame, Transform};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;
use scancraft_slam::{HintKind, PoseHint, Tracker, TrackingState};

/// Fewest dot-depth points the frame that starts the dot tracker's model needs: the first frames
/// of a stream come before the dot projector is on and give a few hundred points of noise; a
/// model started on them made the tracker lose every real frame for good (2026-12-05, over USB:
/// unlit frames 0-330 points, lit frames 9 000-13 500 at 3-4 % coverage). Once the model exists
/// any frame is used, so a small object or a narrow depth window is not refused.
pub const MIN_DOT_POINTS_TO_START: usize = 1500;

/// Dense depth from the frame's dot pair (host stereo, as VCSEL Rapid).
pub struct DotsDepth {
    pub stereo: scancraft_stereo::StereoDepth,
    /// Frames with fewer points give no geometry (0: every frame counts). Shared with
    /// [`DotsPose`], which lowers it once its tracker has a model.
    min_points: Arc<AtomicUsize>,
}

impl DotsDepth {
    /// Every frame with dot depth counts.
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self::gated(min_mm, max_mm, Arc::new(AtomicUsize::new(0)))
    }

    fn gated(min_mm: f32, max_mm: f32, min_points: Arc<AtomicUsize>) -> Self {
        Self { stereo: scancraft_stereo::StereoDepth::new(scancraft_stereo::StereoDepthConfig::new(min_mm, max_mm)), min_points }
    }
}

impl DepthSource for DotsDepth {
    fn name(&self) -> &'static str {
        "dot-pattern stereo"
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let depth = self.stereo.compute(frame.dots.as_ref()?)?;
        let cloud = depth.to_point_cloud(self.stereo.config.min_mm, self.stereo.config.max_mm);
        (!cloud.is_empty() && cloud.len() >= self.min_points.load(Ordering::Relaxed)).then(|| FrameGeometry { cloud, depth: Some(depth) })
    }
}

/// Pose from the dot pattern: an inner pipeline and tracker on the dense dot depth.
pub struct DotsPose {
    inner: PassPipeline,
    tracker: Tracker,
    /// The inner depth source's point floor: [`MIN_DOT_POINTS_TO_START`] until the tracker has a
    /// model, then 0.
    min_points: Arc<AtomicUsize>,
    /// State of the inner tracker for the last frame (for diagnostics).
    pub last_state: Option<TrackingState>,
}

impl DotsPose {
    /// `color`: also use colour features (Color tracking); otherwise geometry of the dots only.
    pub fn new(min_mm: f32, max_mm: f32, color: bool) -> Self {
        let pose: Option<Box<dyn PoseEstimator>> = if color { Some(Box::new(crate::color::ColorPoseEstimator::new(min_mm, max_mm))) } else { None };
        let min_points = Arc::new(AtomicUsize::new(MIN_DOT_POINTS_TO_START));
        let depth = Box::new(DotsDepth::gated(min_mm, max_mm, min_points.clone()));
        Self { inner: PassPipeline { depth, pose, color: None, exported_rgb_keyframes: 0 }, tracker: Tracker::new(), min_points, last_state: None }
    }
}

impl PoseEstimator for DotsPose {
    fn name(&self) -> &'static str {
        "dot pattern"
    }

    fn estimate(&mut self, frame: &SensorFrame, _geometry: &FrameGeometry, _last_pose: &Transform) -> Option<PoseHint> {
        let status = self.inner.process(frame, &mut self.tracker);
        let started = self.tracker.keyframes().iter().any(|k| !k.discarded);
        self.min_points.store(if started { 0 } else { MIN_DOT_POINTS_TO_START }, Ordering::Relaxed);
        self.last_state = status.as_ref().map(|s| s.state);
        let status = status?;
        // Only a pose the inner tracker stands behind; while it is lost the outer tracker gets
        // no hint and reports the loss itself.
        matches!(status.state, TrackingState::Tracking | TrackingState::Slow).then_some(PoseHint { pose: status.current_pose, kind: HintKind::Fixed })
    }

    fn pose_required(&self) -> bool {
        true
    }
}

#[cfg(test)]
#[path = "dots_color_repro.rs"]
mod color_repro;
