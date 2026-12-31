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

/// Turntable capture volume for the dot depth: the region in the inner tracker's frame with
/// this frame's predicted pose. Shared between [`DotsPose`] and [`DotsDepth`].
type DotVolume = Arc<std::sync::Mutex<Option<(crate::TurntableRegion, Transform)>>>;

/// The outer filter's capture volume (found in the `ir` pair's sensor frame) in the inner
/// tracker's frame: first into the dot pair's frame with the inverse of
/// [`SensorFrame::dots_to_ir`] (`p_dots = dots_to_ir^-1 * p_ir` — the two pairs are rectified
/// with different calibrations, a real rotation/translation, not a detail), then rigidly by
/// `anchor` (inner world <- dots sensor at anchor time: the inner tracker's predicted pose
/// when the region was found, or identity if the inner world starts on that frame).
fn anchor_dots_region(sensor_region: crate::TurntableRegion, dots_to_ir: Option<Transform>, anchor: &Transform) -> crate::TurntableRegion {
    let in_dots = dots_to_ir.map_or(sensor_region, |t| crate::turntable::region_in_frame(sensor_region, &t.inverse()));
    crate::turntable::region_in_frame(in_dots, anchor)
}

/// The start gate (`min_points`, see [`MIN_DOT_POINTS_TO_START`]) applies to the whole frame,
/// then the turntable crop cuts cloud and depth: a small object with sparse dots (few points
/// inside the volume) must still start the inner tracker. `None` when the uncropped cloud is
/// below the gate, or the crop leaves nothing.
fn gate_and_crop(cloud: scancraft_core::PointCloud, depth: scancraft_core::DepthMap, min_points: usize, volume: Option<(crate::TurntableRegion, Transform)>) -> Option<FrameGeometry> {
    if cloud.is_empty() || cloud.len() < min_points {
        return None;
    }
    let (cloud, depth, depth_cropped) = match volume {
        Some((region, predicted)) => {
            let cloud = scancraft_core::PointCloud::from_points(
                cloud
                    .points
                    .iter()
                    .copied()
                    .filter(|p| region.contains(predicted.transform_point3(glam::Vec3::from(p.position))))
                    .collect(),
            );
            (cloud, crate::turntable::mask_depth_to_volume(&depth, &region, &predicted), true)
        }
        None => (cloud, depth, false),
    };
    (!cloud.is_empty()).then(|| FrameGeometry { cloud, depth: Some(depth), depth_cropped })
}

/// Dense depth from the frame's dot pair (host stereo, as VCSEL Rapid).
pub struct DotsDepth {
    pub stereo: scancraft_stereo::StereoDepth,
    /// Frames with fewer points give no geometry (0: every frame counts). Shared with
    /// [`DotsPose`], which lowers it once its tracker has a model.
    min_points: Arc<AtomicUsize>,
    /// Dot points the last frame gave, before the crop.
    seen: Arc<AtomicUsize>,
    /// Turntable crop (see [`DotVolume`]); `None` outside turntable capture.
    volume: DotVolume,
    /// The inner tracker's lost/unconfirmed state and the pose to crop with, dead-reckoned
    /// while the inner tracker is lost (its prediction freezes at the last accepted pose):
    /// the shared [`crate::turntable::DeadReckonedPose`], as in the turntable filter. The
    /// crop widens while lost (never dropped, as in the filter: a dropped crop would make
    /// the inner tracker's acceptance gates unreachable), so it can re-locate.
    reckon: crate::turntable::DeadReckonedPose,
}

impl DotsDepth {
    /// Every frame with dot depth counts.
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self::gated(min_mm, max_mm, Arc::new(AtomicUsize::new(0))).0
    }

    fn gated(min_mm: f32, max_mm: f32, min_points: Arc<AtomicUsize>) -> (Self, DotVolume) {
        let volume: DotVolume = Arc::new(std::sync::Mutex::new(None));
        (Self { stereo: scancraft_stereo::StereoDepth::new(scancraft_stereo::StereoDepthConfig::new(min_mm, max_mm)), min_points, seen: Arc::default(), volume: volume.clone(), reckon: crate::turntable::DeadReckonedPose::new() }, volume)
    }
}

impl DepthSource for DotsDepth {
    fn name(&self) -> &'static str {
        "dot-pattern stereo"
    }

    fn set_predicted_pose(&mut self, pose: Option<Transform>) {
        // Dead-reckon while the inner tracker is lost (its prediction is frozen), and use
        // the re-located pose while unconfirmed — the shared reckoning the turntable
        // filter uses, so the crop does not stay behind a moving scanner.
        if let Some(pose) = self.reckon.set_predicted(pose) {
            if let Ok(mut v) = self.volume.lock() {
                if let Some((_, p)) = v.as_mut() {
                    *p = pose;
                }
            }
        }
    }

    fn set_tracker_lost(&mut self, lost_frames: usize) {
        self.reckon.set_lost(lost_frames);
    }

    fn set_tracker_unconfirmed(&mut self, unconfirmed: bool) {
        self.reckon.set_unconfirmed(unconfirmed);
    }

    fn turntable_object_volume(&self) -> Option<(crate::TurntableRegion, Transform)> {
        // Never dropped while lost (see the `reckon` field): widened instead.
        self.volume.lock().ok().and_then(|v| *v).map(|(mut region, pose)| {
            let pose = self.reckon.current().unwrap_or(pose);
            // Staged widening as in the turntable filter (`widened`): grow early for
            // completeness, tighten late for re-location purity — but grow again
            // with the reckoned step past 30 lost frames (review M4, run 2).
            let w = if self.reckon.unconfirmed {
                crate::turntable::UNCONFIRMED_WIDEN_MM
            } else if self.reckon.lost >= 30 {
                30.0 + (self.reckon.step_drift_mm() * (self.reckon.lost - 30) as f32 * 0.15).min(120.0)
            } else if self.reckon.lost > 0 {
                (self.reckon.lost as f32 * 10.0).min(60.0)
            } else {
                0.0
            };
            region.radius_mm += w;
            region.height_mm += w;
            (region, pose)
        })
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let depth = self.stereo.compute(frame.dots.as_ref()?)?;
        let cloud = depth.to_point_cloud(self.stereo.config.min_mm, self.stereo.config.max_mm);
        // Turntable: the inner tracker (and the colour features inside it) must follow the
        // object, not the static desk the dot pair sees. Cut cloud and depth to the volume
        // at the predicted pose (widened while the inner tracker is lost); the inner colour estimator is handed the same volume by the inner
        // pipeline (`turntable_object_volume` above). The start gate counts the uncropped
        // cloud (`gate_and_crop`).
        self.seen.store(cloud.len(), Ordering::Relaxed);
        let volume = self.turntable_object_volume();
        gate_and_crop(cloud, depth, self.min_points.load(Ordering::Relaxed), volume)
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
    /// Turntable capture volume in the `ir` sensor frame the outer filter found it in;
    /// `None` outside turntable capture.
    sensor_region: Option<crate::TurntableRegion>,
    /// That volume anchored in the inner tracker's frame (see `anchor_dots_region`), once
    /// the inner tracker has a pose to anchor it with.
    inner_region: Option<crate::TurntableRegion>,
    /// Whether a sensor region was already present last frame (the frame it appears is the
    /// frame it was found in).
    region_seen: bool,
    /// The crop handed to the inner depth source each frame (shared with it).
    volume: DotVolume,
    /// Start again when the model came from frames before the projector was lit
    /// ([`DotsPose::starting_again`]).
    start_again: bool,
    /// Dot points of the last frame ([`DotsDepth`] counts them).
    seen: Arc<AtomicUsize>,
    /// Most dot points of a frame this tracker placed.
    placed_with: usize,
    /// The outer tracker has a model: its world is this tracker's, which must then stay.
    outer_started: bool,
    /// The model came from the outer tracker ([`PoseEstimator::locate_in`]).
    seeded: bool,
}

/// How many times more dot points than any placed frame a lost frame must have for the model to
/// count as started before the projector was lit. On the owner's desk scan (2026-12-27) the unlit
/// frames gave 4 200-5 700 points, over [`MIN_DOT_POINTS_TO_START`], and the first lit one 34 000: all
/// 938 lit frames were lost.
const UNLIT_START_GROWTH: usize = 3;

impl DotsPose {
    /// `color`: also use colour features (Color tracking); otherwise geometry of the dots only.
    pub fn new(min_mm: f32, max_mm: f32, color: bool) -> Self {
        let pose: Option<Box<dyn PoseEstimator>> = if color { Some(Box::new(crate::color::ColorPoseEstimator::new(min_mm, max_mm))) } else { None };
        let min_points = Arc::new(AtomicUsize::new(MIN_DOT_POINTS_TO_START));
        let (depth, volume) = DotsDepth::gated(min_mm, max_mm, min_points.clone());
        let seen = depth.seen.clone();
        Self { inner: PassPipeline { color_estimate_ms: None, depth: Box::new(depth), pose, color: None, auto: None, exported_rgb_keyframes: 0, withhold_pose: false, pose_leads: false, places: None, leave_out_still: false, timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, deferred_keyframes: Vec::new(), distance_samples_mm: None, still_background: None, still_background_frame_depth: false, still_background_discarded: Vec::new(), still_background_rgb_voided: false, still_background_started_over_while_held: false, still_background_pictures: Vec::new(), follows: None }, tracker: Tracker::new(), min_points, last_state: None, sensor_region: None, inner_region: None, region_seen: false, volume, start_again: false, seen, placed_with: 0, outer_started: false, seeded: false }
    }

    /// A model started before the projector was lit is given up for a new one, as long as the
    /// outer tracker has not placed anything with it ([`crate::PipelineOptions::wide_dots`]).
    pub fn starting_again(mut self) -> Self {
        self.start_again = true;
        self
    }

    /// This tracker's frames are kept with the pass, each with its colour picture, and Continue Pass
    /// finds its place on them instead of on the laser lines ([`crate::PipelineOptions::dot_place`]).
    pub fn placing_on_pictures(mut self, min_mm: f32, max_mm: f32) -> Self {
        self.inner.places = Some(Box::new(crate::place::Places::new(min_mm, max_mm)));
        self
    }

    /// Whether the frame just lost shows that the model is one of unlit frames.
    fn started_unlit(&self) -> bool {
        self.start_again && !self.outer_started && !self.seeded && self.last_state == Some(TrackingState::Lost) && self.placed_with > 0 && self.seen.load(Ordering::Relaxed) >= UNLIT_START_GROWTH * self.placed_with
    }
}

impl PoseEstimator for DotsPose {
    fn name(&self) -> &'static str {
        "dot pattern"
    }

    fn is_colour(&self) -> bool {
        self.inner.pose.is_some()
    }

    fn set_turntable_region(&mut self, region: Option<&crate::TurntableRegion>) {
        self.sensor_region = region.copied();
    }

    fn colour_stats(&self) -> Option<crate::color::ColourEstimatorStats> {
        self.inner.colour_estimator_stats()
    }

    fn colour_tracker_config(&self) -> Option<scancraft_color::ColorTrackerConfig> {
        self.inner.pose.as_ref().and_then(|p| p.colour_tracker_config())
    }

    fn colour_counters(&self) -> Option<scancraft_color::ColorTrackCounters> {
        self.inner.pose.as_ref().and_then(|p| p.colour_counters())
    }

    fn restart(&mut self) {
        self.inner_region = None;
        self.region_seen = false;
    }

    fn estimate(&mut self, frame: &SensorFrame, _geometry: &FrameGeometry, _last_pose: &Transform) -> Option<PoseHint> {
        // Turntable: crop the inner dot depth to the object volume (in the inner tracker's
        // frame, at its predicted pose) so neither its geometry nor its colour features
        // follow the static desk. The volume arrives in the `ir` frame and on the frame it
        // was found; anchor it into the inner frame (`anchor_dots_region`) with the inner
        // tracker's predicted pose that frame — or, if the inner tracker has no model yet,
        // on the frame the region appears, when the inner world starting there makes the
        // anchor the identity. A held scanner between region-find and inner start is the
        // remaining error, as with the sensor-frame crop it replaces. While the inner
        // tracker locates in a seeded model its poses are not in that frame, so no crop is
        // trusted then.
        let just_found = self.sensor_region.is_some() && !self.region_seen;
        self.region_seen = self.sensor_region.is_some();
        if self.inner_region.is_none() && !self.tracker.is_locating() {
            if let Some(region) = self.sensor_region {
                let started = self.tracker.keyframes().iter().any(|k| !k.discarded);
                if started || just_found {
                    let anchor = if started { self.tracker.predicted_pose() } else { Transform::default() };
                    self.inner_region = Some(anchor_dots_region(region, frame.dots_to_ir, &anchor));
                }
            }
        }
        let crop = if self.tracker.is_locating() { None } else { self.inner_region.map(|r| (r, self.tracker.predicted_pose())) };
        if let Ok(mut v) = self.volume.lock() {
            *v = crop;
        }
        let mut status = self.inner.process(frame, &mut self.tracker);
        self.last_state = status.as_ref().map(|s| s.state);
        if self.started_unlit() {
            log::info!("dot pattern: the model came from unlit frames ({} points at most, now {}), starting again", self.placed_with, self.seen.load(Ordering::Relaxed));
            self.tracker = Tracker::new();
            if let Some(colour) = self.inner.pose.as_mut() {
                colour.restart();
            }
            if let Some(places) = self.inner.places.as_mut() {
                places.clear();
            }
            self.placed_with = 0;
            self.min_points.store(MIN_DOT_POINTS_TO_START, Ordering::Relaxed);
            // The new world starts on this frame: the region needs no moving but into the dot pair.
            self.inner_region = self.sensor_region.map(|r| anchor_dots_region(r, frame.dots_to_ir, &Transform::default()));
            if let Ok(mut v) = self.volume.lock() {
                *v = self.inner_region.map(|r| (r, Transform::default()));
            }
            status = self.inner.process(frame, &mut self.tracker);
        }
        if status.as_ref().is_some_and(|s| s.state != TrackingState::Lost) {
            self.placed_with = self.placed_with.max(self.seen.load(Ordering::Relaxed));
        }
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

    fn set_outer(&mut self, tracker: &Tracker) {
        self.outer_started = tracker.has_model();
        if let Some(places) = self.inner.places.as_mut() {
            places.stored = tracker.next_frame_id();
        }
    }

    fn place_frames(&mut self) -> Option<Vec<scancraft_slam::PlaceFrame>> {
        let places = self.inner.places.as_mut()?;
        Some(places.frames(&self.tracker))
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
        // Continue Pass (not a new pass put into another one's place). The lines are no model for the
        // dots: a pass without place frames has no place to find.
        if let Some(places) = self.inner.places.as_mut().filter(|_| !matches!(tracker.seed_state(), scancraft_slam::SeedState::Pending { .. })) {
            let frames = places.go_on_from(tracker);
            self.tracker = Tracker::from_keyframes(self.tracker.config.clone(), frames.into_iter().map(scancraft_slam::Keyframe::from_data).collect());
            self.seeded = self.tracker.begin_locating_at_hints();
            return self.seeded;
        }
        let points = tracker.model_points();
        // The stored views are `ir` poses; as starting guesses the small rotation to the dot
        // pair's frame does not matter.
        self.seeded = self.tracker.seed_model(&points, &tracker.model_views());
        self.seeded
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

    #[test]
    fn the_inner_colour_estimator_never_sees_the_colour_geometry_options() {
        // Cross Lines + Color builds its inner pipeline directly (`DotsPose::new`), not through
        // `pipeline_with`: the colour-geometry options have no path to it, whatever the outer
        // options say. The inner estimator must stay on the legacy config.
        let dots = DotsPose::new(150.0, 450.0, true);
        let cfg = dots.colour_tracker_config().expect("the dots run a colour estimator");
        assert_eq!(cfg.anchor, scancraft_color::KeyframeAnchor::FinalPose);
        assert_eq!(cfg.forced_keyframe_min_step, None);
        assert_eq!(cfg.edge_reject_mm, None);
    }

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
            Some(FrameGeometry { cloud, depth: None, depth_cropped: false })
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
            Some(FrameGeometry { cloud, depth: None, depth_cropped: false })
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
        let mut p = PassPipeline { color_estimate_ms: None, depth: Box::new(Lines), pose: Some(Box::new(dots)), color: Some(scancraft_color::ColorRecorder::default()), auto: None, exported_rgb_keyframes: 0, withhold_pose: false, pose_leads: false, places: None, leave_out_still: false, timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, deferred_keyframes: Vec::new(), distance_samples_mm: None, still_background: None, still_background_frame_depth: false, still_background_discarded: Vec::new(), still_background_rgb_voided: false, still_background_started_over_while_held: false, still_background_pictures: Vec::new(), follows: None };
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

    /// The dot depth of a pass whose projector lights up at frame `lit`: before it noise, over the
    /// start gate, then the scene.
    struct LateProjector {
        lit: u64,
        seen: Arc<AtomicUsize>,
    }
    impl DepthSource for LateProjector {
        fn name(&self) -> &'static str {
            "late projector"
        }
        fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
            let mut cloud = PointCloud::new();
            if frame.frame_index < self.lit {
                // A slanted band of noise, 2 000 points.
                for i in 0..100 {
                    for j in 0..20 {
                        let (x, z) = (i as f32 - 50.0, j as f32 * 2.0 + 60.0);
                        cloud.push(Point3D::new([x, 340.0 + 0.9 * x, z]).with_normal([0.67, -0.74, 0.0]));
                    }
                }
            } else {
                // Three walls of a corner, 12 000 points, seen by a moving scanner.
                let from_world = truth(frame.frame_index).inverse();
                for i in 0..80 {
                    for j in 0..50 {
                        let (a, b) = (i as f32 * 2.0 - 80.0, j as f32 * 2.0 - 50.0);
                        for (p, n) in [([a, 400.0, b], [0.0, -1.0, 0.0]), ([a, 320.0 + b, -50.0], [0.0, 0.0, 1.0]), ([-80.0, 320.0 + b, a * 0.6], [1.0, 0.0, 0.0])] {
                            cloud.push(Point3D::new(from_world.transform_point3(Vec3::from(p)).to_array()).with_normal(from_world.transform_vector3(Vec3::from(n)).to_array()));
                        }
                    }
                }
            }
            self.seen.store(cloud.len(), Ordering::Relaxed);
            Some(FrameGeometry { cloud, depth: None, depth_cropped: false })
        }
    }

    /// Frames 1..=12 of which the dots are lit from the fifth; how many lit ones got a pose.
    fn lit_frames_placed(again: bool, outer_started: bool) -> usize {
        let dots = DotsPose::new(200.0, 600.0, false);
        let mut dots = if again { dots.starting_again() } else { dots };
        dots.inner.depth = Box::new(LateProjector { lit: 5, seen: dots.seen.clone() });
        dots.outer_started = outer_started;
        let empty = FrameGeometry { cloud: PointCloud::new(), depth: None, depth_cropped: false };
        (1..=12).filter(|&i| dots.estimate(&SensorFrame::new(i, i * 50), &empty, &Transform::default()).is_some() && i >= 5).count()
    }

    /// The owner's desk scan (2026-12-27): the frames before the projector was lit gave enough noise
    /// to start the model, and every lit frame was lost.
    #[test]
    fn a_model_started_before_the_projector_was_lit_is_given_up() {
        assert_eq!(lit_frames_placed(false, false), 0, "the test scene must show the loss");
        assert_eq!(lit_frames_placed(true, false), 8);
        assert_eq!(lit_frames_placed(true, true), 0, "the pass has points in the old world: it stays");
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

    fn test_region() -> crate::TurntableRegion {
        crate::TurntableRegion { normal: Vec3::Z, offset: 0.0, center: Vec3::new(0.0, 300.0, 0.0), radius_mm: 50.0, height_mm: 100.0, plane_margin_mm: 3.0, base: None }
    }

    /// The start gate counts the whole (uncropped) frame: a cloud of 2000 points with only
    /// 10 inside the volume passes a 1500 gate and is cropped to those 10; a cloud of 1000
    /// uncropped points is refused even though all of them are inside.
    #[test]
    fn the_start_gate_counts_the_uncropped_cloud() {
        let mut cloud = PointCloud::new();
        for i in 0..10 {
            cloud.push(Point3D::new([i as f32, 310.0, 5.0]));
        }
        for _ in 10..2000 {
            cloud.push(Point3D::new([500.0, 310.0, 5.0]));
        }
        let depth = scancraft_core::DepthMap::new(2, 1, 0.1, vec![3000, 3000]);
        // Axis along +Y through (0,300,5): the points sit 10 mm above the plane (past the
        // 3 mm margin) at radial distances |x| from the axis.
        let mut region = test_region();
        region.center = Vec3::new(0.0, 300.0, 5.0);
        region.normal = Vec3::Y;
        region.offset = 300.0;
        let volume = Some((region, Transform::default()));
        let got = gate_and_crop(cloud.clone(), depth.clone(), 1500, volume).expect("2000 uncropped pass a 1500 gate");
        assert_eq!(got.cloud.len(), 10, "only the in-volume points remain");
        let mut small = cloud.clone();
        small.points.truncate(1000);
        assert!(gate_and_crop(small, depth, 1500, volume).is_none(), "1000 uncropped must not pass a 1500 gate");
    }

    /// The anchored dots volume is the `ir` volume moved by `dots_to_ir^-1` and then by the
    /// anchor pose: a point inside in the `ir` frame lands inside in the inner frame.
    #[test]
    fn the_anchored_dots_region_is_the_ir_region_in_the_inner_frame() {
        let dots_to_ir = Transform::from_rotation_translation(Quat::from_rotation_z(0.2), Vec3::new(10.0, -5.0, 2.0));
        let anchor = Transform::from_rotation_translation(Quat::from_rotation_x(-0.1), Vec3::new(3.0, 4.0, 5.0));
        let anchored = anchor_dots_region(test_region(), Some(dots_to_ir), &anchor);
        let inside_ir = Vec3::new(10.0, 300.0, 50.0);
        let inside_inner = anchor.transform_point3(dots_to_ir.inverse().transform_point3(inside_ir));
        assert!(anchored.contains(inside_inner));
        let outside_ir = Vec3::new(200.0, 300.0, 50.0);
        let outside_inner = anchor.transform_point3(dots_to_ir.inverse().transform_point3(outside_ir));
        assert!(!anchored.contains(outside_inner));
        // Without a transform the region is only anchored.
        let plain = anchor_dots_region(test_region(), None, &anchor);
        assert!(plain.contains(anchor.transform_point3(inside_ir)));
    }

    /// M5: while the inner tracker is lost its predicted pose freezes at the last accepted
    /// pose; the dot crop must dead-reckon with the last step (shared with the turntable
    /// filter) instead of staying behind a moving scanner.
    #[test]
    fn dot_crop_dead_reckons_while_the_inner_tracker_is_lost() {
        let mut depth = DotsDepth::new(200.0, 600.0);
        *depth.volume.lock().unwrap() = Some((test_region(), Transform::default()));
        let rz = |deg: f32| Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO);
        let angle = |d: &DotsDepth| {
            let (_, p) = d.turntable_object_volume().expect("volume while lost (widened)");
            p.rotation.to_axis_angle().1.to_degrees()
        };
        depth.set_tracker_lost(0);
        depth.set_predicted_pose(Some(rz(2.0)));
        depth.set_predicted_pose(Some(rz(4.0)));
        assert!((angle(&depth) - 4.0).abs() < 0.01, "tracking pose");
        for lost in 1..=3usize {
            depth.set_tracker_lost(lost);
            depth.set_predicted_pose(Some(rz(4.0))); // frozen tracker prediction
            let want = 4.0 + 2.0 * lost as f32;
            assert!((angle(&depth) - want).abs() < 0.01, "lost {lost}: crop pose at {} deg, want {want}", angle(&depth));
        }
    }
}

