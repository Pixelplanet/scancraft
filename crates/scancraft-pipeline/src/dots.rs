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

/// Turntable capture volume for the dot depth: the region in the inner tracker's frame (the
/// sensor frame the outer filter found it in — the inner world starts there) with this
/// frame's predicted pose. Shared between [`DotsPose`] and [`DotsDepth`].
type DotVolume = Arc<std::sync::Mutex<Option<(crate::TurntableRegion, Transform)>>>;

/// Dense depth from the frame's dot pair (host stereo, as VCSEL Rapid).
pub struct DotsDepth {
    pub stereo: scancraft_stereo::StereoDepth,
    /// Frames with fewer points give no geometry (0: every frame counts). Shared with
    /// [`DotsPose`], which lowers it once its tracker has a model.
    min_points: Arc<AtomicUsize>,
    /// Turntable crop (see [`DotVolume`]); `None` outside turntable capture.
    volume: DotVolume,
}

impl DotsDepth {
    /// Every frame with dot depth counts.
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self::gated(min_mm, max_mm, Arc::new(AtomicUsize::new(0))).0
    }

    fn gated(min_mm: f32, max_mm: f32, min_points: Arc<AtomicUsize>) -> (Self, DotVolume) {
        let volume: DotVolume = Arc::new(std::sync::Mutex::new(None));
        (Self { stereo: scancraft_stereo::StereoDepth::new(scancraft_stereo::StereoDepthConfig::new(min_mm, max_mm)), min_points, volume: volume.clone() }, volume)
    }
}

impl DepthSource for DotsDepth {
    fn name(&self) -> &'static str {
        "dot-pattern stereo"
    }

    fn set_predicted_pose(&mut self, pose: Option<Transform>) {
        if let Some(pose) = pose {
            if let Ok(mut v) = self.volume.lock() {
                if let Some((_, p)) = v.as_mut() {
                    *p = pose;
                }
            }
        }
    }

    fn turntable_object_volume(&self) -> Option<(crate::TurntableRegion, Transform)> {
        self.volume.lock().ok().and_then(|v| *v)
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let depth = self.stereo.compute(frame.dots.as_ref()?)?;
        let cloud = depth.to_point_cloud(self.stereo.config.min_mm, self.stereo.config.max_mm);
        // Turntable: the inner tracker (and the colour features inside it) must follow the
        // object, not the static desk the dot pair sees. Cut cloud and depth to the volume
        // at the predicted pose; the inner colour estimator is handed the same volume by
        // the inner pipeline (`turntable_object_volume` above) and masks again, harmlessly.
        let volume = self.volume.lock().ok().and_then(|v| *v);
        let (cloud, depth) = match volume {
            Some((region, predicted)) => {
                let cloud = scancraft_core::PointCloud::from_points(
                    cloud
                        .points
                        .iter()
                        .copied()
                        .filter(|p| region.contains(predicted.transform_point3(glam::Vec3::from(p.position))))
                        .collect(),
                );
                (cloud, crate::turntable::mask_depth_to_volume(&depth, &region, &predicted))
            }
            None => (cloud, depth),
        };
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
    /// Turntable capture volume in the sensor frame the outer filter found it in (the inner
    /// tracker's world starts in that frame); `None` outside turntable capture.
    sensor_region: Option<crate::TurntableRegion>,
    /// The crop handed to the inner depth source each frame (shared with it).
    volume: DotVolume,
}

impl DotsPose {
    /// `color`: also use colour features (Color tracking); otherwise geometry of the dots only.
    pub fn new(min_mm: f32, max_mm: f32, color: bool) -> Self {
        let pose: Option<Box<dyn PoseEstimator>> = if color { Some(Box::new(crate::color::ColorPoseEstimator::new(min_mm, max_mm))) } else { None };
        let min_points = Arc::new(AtomicUsize::new(MIN_DOT_POINTS_TO_START));
        let (depth, volume) = DotsDepth::gated(min_mm, max_mm, min_points.clone());
        Self { inner: PassPipeline { depth: Box::new(depth), pose, color: None, auto: None, exported_rgb_keyframes: 0, withhold_pose: false, pose_leads: false, timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, deferred_keyframes: Vec::new() }, tracker: Tracker::new(), min_points, last_state: None, sensor_region: None, volume }
    }
}

impl PoseEstimator for DotsPose {
    fn name(&self) -> &'static str {
        "dot pattern"
    }

    fn set_turntable_region(&mut self, region: Option<&crate::TurntableRegion>) {
        self.sensor_region = region.copied();
    }

    fn estimate(&mut self, frame: &SensorFrame, _geometry: &FrameGeometry, _last_pose: &Transform) -> Option<PoseHint> {
        // Turntable: crop the inner dot depth to the object volume (in the inner tracker's
        // frame, at its predicted pose) so neither its geometry nor its colour features
        // follow the static desk. While the inner tracker locates in a seeded model its
        // poses are not in that frame, so no crop is trusted then.
        let crop = if self.tracker.is_locating() { None } else { self.sensor_region.map(|r| (r, self.tracker.predicted_pose())) };
        if let Ok(mut v) = self.volume.lock() {
            *v = crop;
        }
        let status = self.inner.process(frame, &mut self.tracker);
        let started = self.tracker.keyframes().iter().any(|k| !k.discarded);
        self.min_points.store(if started { 0 } else { MIN_DOT_POINTS_TO_START }, Ordering::Relaxed);
        self.last_state = status.as_ref().map(|s| s.state);
        let status = status?;
        // Only a pose the inner tracker stands behind; while it is lost the outer tracker gets
        // no hint and reports the loss itself.
        // The pose is the dot pair's frame; the outer tracker places the `ir` pair's points (the
        // lines, another calibration set): world <- ir = (world <- dots) * (dots <- ir).
        let pose = frame.dots_to_ir.map_or(status.current_pose, |t| crate::compose(&status.current_pose, &t.inverse()));
        matches!(status.state, TrackingState::Tracking | TrackingState::Slow).then_some(PoseHint { pose, kind: HintKind::Fixed })
    }

    fn pose_required(&self) -> bool {
        true
    }

    /// The outer tracker locates (Continue Pass, Same Position): the dot tracker is seeded with
    /// its model, so the dot frames are located in the outer world (the two share it: the outer
    /// pose is the dot pose moved by `dots_to_ir`). Until the dot tracker has registered into the
    /// seed it is `Lost` and gives no pose, so the outer tracker fuses nothing. Without this the
    /// dot tracker started a world of its own at the first dot frame and the outer tracker took
    /// its poses as fixed (the continued pass landed at the first session's start pose).
    fn locate_in(&mut self, tracker: &Tracker) -> bool {
        if self.tracker.keyframes().iter().any(|k| !k.discarded) {
            return false;
        }
        let points = tracker.model_points();
        // The stored views are `ir` poses; as starting guesses the small rotation to the dot
        // pair's frame does not matter.
        self.tracker.seed_model(&points, &tracker.model_views())
    }
}

#[cfg(test)]
#[path = "dots_color_repro.rs"]
mod color_repro;

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Quat, Vec3};
    use scancraft_core::{ColorCamera, ColorFrame, PinholeIntrinsics, Point3D, PointCloud, RgbImage};
    use scancraft_slam::TrackingStatus;

    /// World points the scanner looks at: a wall at y = 300 and a slanted board in front of it.
    fn world_points() -> Vec<Vec3> {
        let mut pts = Vec::new();
        for i in 0..60 {
            let t = i as f32 * 0.5 - 15.0;
            pts.push(Vec3::new(t + 60.0, 300.0, 40.0));
            pts.push(Vec3::new(60.0, 300.0, t + 40.0));
            pts.push(Vec3::new(t - 50.0, 260.0 + 0.3 * t, -30.0));
        }
        pts
    }

    /// The dot pair's camera (world <- dots) in frame `i`: turning and moving.
    fn truth(i: u64) -> Transform {
        let a = i as f32;
        Transform::from_rotation_translation(Quat::from_euler(glam::EulerRot::ZXY, (2.0 * a).to_radians(), (-1.5 * a).to_radians(), (1.0 * a).to_radians()), Vec3::new(3.0 * a, -2.0 * a, 1.5 * a))
    }

    /// The red/blue rotation of the test, exaggerated (the POP 4's is ~0.04 deg).
    fn dots_to_ir() -> Transform {
        Transform::from_rotation_translation(Quat::from_axis_angle(Vec3::new(0.3, -0.5, 0.8).normalize(), 3f32.to_radians()), Vec3::ZERO)
    }

    /// Inner pose source: the true dot-camera pose, as a fixed hint (stands in for stereo depth
    /// + colour tracking on the dot pair).
    struct TruePose;
    impl PoseEstimator for TruePose {
        fn name(&self) -> &'static str {
            "truth"
        }
        fn estimate(&mut self, frame: &SensorFrame, _: &FrameGeometry, _: &Transform) -> Option<PoseHint> {
            Some(PoseHint { pose: truth(frame.frame_index), kind: HintKind::Fixed })
        }
    }

    /// Inner depth: a dense patch, enough to be aligned (its pose comes from [`TruePose`]).
    struct DensePatch;
    impl DepthSource for DensePatch {
        fn name(&self) -> &'static str {
            "dense patch"
        }
        fn process(&mut self, _: &SensorFrame) -> Option<FrameGeometry> {
            let mut cloud = PointCloud::new();
            for i in 0..80 {
                for j in 0..80 {
                    cloud.push(Point3D::new([i as f32 * 2.0 - 80.0, 300.0, j as f32 * 2.0 - 80.0]).with_normal([0.0, -1.0, 0.0]));
                }
            }
            Some(FrameGeometry { cloud, depth: None })
        }
    }

    /// The lines: the world points as the `ir` (blue) camera sees them in frame `i`.
    struct Lines;
    impl DepthSource for Lines {
        fn name(&self) -> &'static str {
            "lines"
        }
        fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
            let ir_from_world = crate::compose(&dots_to_ir(), &truth(frame.frame_index).inverse());
            let mut cloud = PointCloud::new();
            for p in world_points() {
                cloud.push(Point3D::new(ir_from_world.transform_point3(p).to_array()).with_normal([0.0, -1.0, 0.0]));
            }
            Some(FrameGeometry { cloud, depth: None })
        }
        fn pose_led(&self) -> bool {
            true
        }
    }

    fn color_frame(ts: u64) -> ColorFrame {
        let data = (0..64 * 48 * 3).map(|i| ((i * 37) % 251) as u8).collect();
        let camera = ColorCamera {
            width: 64,
            height: 48,
            intrinsics: PinholeIntrinsics { fx: 60.0, fy: 60.0, cx: 31.5, cy: 23.5 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: Vec3::ZERO,
        };
        ColorFrame { image: RgbImage { width: 64, height: 48, channels: 3, data }, jpeg: None, timestamp_ms: ts, camera: Some(std::sync::Arc::new(camera)) }
    }

    /// Runs frames 1..=8 of a moving scanner through a Cross Lines + Color pipeline; returns the
    /// largest distance of a placed line point from its true world position, mm, and the pose
    /// the first RGB keyframe was recorded at.
    fn run(with_transform: bool) -> (f32, Transform) {
        let mut dots = DotsPose::new(200.0, 600.0, true);
        dots.inner.depth = Box::new(DensePatch);
        dots.inner.pose = Some(Box::new(TruePose));
        let mut p = PassPipeline { depth: Box::new(Lines), pose: Some(Box::new(dots)), color: Some(scancraft_color::ColorRecorder::default()), auto: None, exported_rgb_keyframes: 0, withhold_pose: false, pose_leads: false, timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, deferred_keyframes: Vec::new() };
        let mut tracker = Tracker::new();
        let mut worst = 0.0f32;
        for i in 1..=8u64 {
            let mut frame = SensorFrame::new(i, i * 50);
            frame.dots_to_ir = with_transform.then(dots_to_ir);
            frame.color = Some(color_frame(i * 50));
            let status: TrackingStatus = p.process(&frame, &mut tracker).expect("status");
            assert_eq!(status.state, TrackingState::Tracking, "frame {i}");
            let lines = Lines.process(&frame).unwrap().cloud;
            for (seen, want) in lines.points.iter().zip(world_points()) {
                worst = worst.max(status.current_pose.transform_point3(Vec3::from(seen.position)).distance(want));
            }
        }
        (worst, p.rgb_keyframes().first().expect("an RGB keyframe").sensor_pose)
    }

    /// Cross Lines + Color: the dot pose is the red (dot pair) camera's, the lines are in the blue
    /// (laser) camera. Handed on as is, the lines of a moving scanner land in the wrong place
    /// (and differently in every frame); with `SensorFrame::dots_to_ir` they land on the world.
    /// The colour camera, calibrated against the dot camera, gets the dot camera's pose.
    #[test]
    fn the_dot_pose_is_turned_into_the_line_cameras_pose() {
        let (worst, rgb_pose) = run(true);
        assert!(worst < 0.01, "lines off the world by {worst:.3} mm");
        assert!(rgb_pose.translation.distance(truth(1).translation) < 1e-4 && rgb_pose.rotation.angle_between(truth(1).rotation) < 1e-5, "{rgb_pose:?}");
        // The same frames without the transform (as before): the lines are millimetres off.
        let (worst, _) = run(false);
        assert!(worst > 3.0, "the test scene must show a missing transform: {worst:.3} mm");
    }
}

