//! Per-pass processing: sensor frame -> geometry (depth source) -> pose (tracking) -> fused model.
//!
//! A scan mode is a light source (which [`DepthSource`] turns frames into points) plus a tracking
//! mode (an optional [`PoseEstimator`] in front of the shared geometric [`Tracker`], which owns
//! keyframes, fusion, discard and re-location). See `docs/architecture/scan-sessions.md`.
//!
//! Adding a light source or tracking mode: implement the trait in its own crate/module and
//! return it from [`pipeline_for`].

pub mod color;
pub mod dots;
pub mod hybrid;
pub mod laser_noise;
pub mod parallel;
pub mod turntable;

pub mod smoothing;

pub use parallel::{ParallelFrames, PreparedInput};
pub use smoothing::{PoseQuality, PoseSample, PoseSmoothingConfig, PoseSmoother, SmoothedPose};

use scancraft_core::{BackProjection, DepthMap, EdgeFilter, Point3D, PointCloud, SensorFrame, Transform};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use scancraft_slam::{HintKind, PoseHint, Tracker, TrackingState, TrackingStatus};
pub use turntable::{TurntableConfig, TurntableFilter, TurntableRegion};

/// What a depth source extracts from one frame, in the sensor frame (+X right, +Y forward, +Z up).
#[derive(Debug, Clone, Default)]
pub struct FrameGeometry {
    /// Points with normals facing the sensor. May be sparse (laser lines).
    pub cloud: PointCloud,
    /// The dense depth image the points came from, with intrinsics, if there is one. Enables the
    /// tracker's visibility check.
    pub depth: Option<DepthMap>,
}

/// One frame's expensive, stateless work, done ahead of the sequential stage on a worker thread
/// ([`FramePreparer`]). Only the parts that read nothing but the frame and a pipeline's fixed
/// settings live here; pairing, pose solving, tracking and fusion stay sequential and see the
/// frames in arrival order, so results do not depend on thread timing.
pub struct PreparedFrame {
    /// Whether the depth source has a preparer and it ran for this frame. Then `geometry: None`
    /// means the frame carries no geometry (no IR pair / depth), not that nothing was prepared.
    pub geometry_prepared: bool,
    /// The depth source's work for this frame.
    pub geometry: Option<PreparedGeometry>,
    /// The pose estimator's image work for this frame (marker detection), if it has a preparer.
    pub pose: Option<PreparedPose>,
}

/// What a [`GeometryPreparer`] extracted from a frame.
pub enum PreparedGeometry {
    /// Laser lines: both images extracted, linked and triangulated into candidates.
    Lines(scancraft_laser::FrameLines),
    /// Dense depth back-projected to a point cloud.
    Cloud(PointCloud),
}

/// What a [`PosePreparer`] extracted from a frame.
pub enum PreparedPose {
    /// Marker dots found in both images and triangulated. The pose still needs the previous
    /// pose, so it is solved on the sequential stage.
    Markers(scancraft_markers::FrameDetection),
}

/// Stateless frame preparation that worker threads may run for several frames at once.
pub trait FramePreparer: Send + Sync {
    /// `None` if the frame carries nothing this pipeline can prepare; the sequential stage then
    /// processes the frame as before.
    fn prepare(&self, frame: &SensorFrame) -> Option<PreparedFrame>;
}

/// Stateless work of a [`DepthSource`] (see [`FramePreparer`]).
pub trait GeometryPreparer: Send + Sync {
    fn prepare(&self, frame: &SensorFrame) -> Option<PreparedGeometry>;
}

/// Stateless image work of a [`PoseEstimator`] (see [`FramePreparer`]).
pub trait PosePreparer: Send + Sync {
    fn prepare(&self, frame: &SensorFrame) -> Option<PreparedPose>;
}

/// A pipeline's preparers, run as one job per frame on the frame pool.
struct PipelinePreparer {
    geometry: Option<Box<dyn GeometryPreparer>>,
    pose: Option<Box<dyn PosePreparer>>,
}

impl FramePreparer for PipelinePreparer {
    fn prepare(&self, frame: &SensorFrame) -> Option<PreparedFrame> {
        let geometry = self.geometry.as_ref().and_then(|g| g.prepare(frame));
        let pose = self.pose.as_ref().and_then(|p| p.prepare(frame));
        (geometry.is_some() || pose.is_some()).then_some(PreparedFrame { geometry_prepared: self.geometry.is_some(), geometry, pose })
    }
}

/// Turns sensor frames into geometry: on-device depth, host stereo, laser-line triangulation.
pub trait DepthSource: Send {
    fn name(&self) -> &'static str;
    /// `None` if the frame yields no usable geometry.
    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry>;
    /// Ends the pass: sources that keep state between passes write it here (laser lines keep the
    /// marker-verified pairings; a replay of a pass never writes anything).
    fn finish(&mut self) {}
    /// True if the sensor stays still while the object moves (turntable capture). The pipeline
    /// then gives the tracker no IMU motion prior: the IMU measures the scanner, not the object.
    fn sensor_static(&self) -> bool {
        false
    }
    /// Turntable capture: the capture volume, once it was found (for the capture record).
    fn turntable_region(&self) -> Option<TurntableRegion> {
        None
    }
    /// Laser lines: where the planes came from and the planes the session started with (for
    /// the capture record; a replay needs them, see [`LaserPlanesChoice`]).
    fn laser_planes(&self) -> Option<(&scancraft_laser::PlanesOrigin, Option<&scancraft_laser::planes::LaserPlaneSet>)> {
        None
    }
    /// True if the frames are usually too sparse to align on their own (laser lines): the pose
    /// comes from the pose estimator. A frame without geometry (the line on a dark patch, no
    /// plane, plane calibration running) still goes to the estimator, which counts frames (the
    /// marker tracker's gates and constant-velocity confirmation) or keeps its own model going
    /// (the dot tracker), and the tracker follows a fixed pose without fusing anything. A frame
    /// too sparse to align without a fixed pose is reported as having no pose
    /// (`Tracker::register_pose_led`).
    fn pose_led(&self) -> bool {
        false
    }
    /// The markers the pose estimator found in the frame just processed (marker passes). Laser
    /// lines calibrate and check their light planes with them.
    fn observe_markers(&mut self, _markers: &[scancraft_laser::MarkerHint]) {}
    /// Still calibrating (laser planes): frames give no points meanwhile.
    fn calibrating(&self) -> bool {
        false
    }
    /// Still calibrating, and the light is too faint for it to finish (laser lines).
    fn too_faint(&self) -> bool {
        false
    }
    /// Progress of a calibration from markers, 0..=1 (laser lines in a marker pass).
    fn calibration_progress(&self) -> Option<f32> {
        None
    }
    /// The pass tracks markers: [`observe_markers`](Self::observe_markers) will follow every
    /// frame with markers (laser lines then calibrate from markers only).
    fn expect_markers(&mut self) {}
    /// The points of `depth` (a cut of a frame's depth image) as this source would fuse them, or
    /// `None` if its geometry cannot be made from a depth image alone (host stereo, laser lines,
    /// the turntable filter, which finds its capture volume from whole frames). Sources that can
    /// are used with [`PassPipeline::process_split`]: the pose is found on one depth image and a
    /// cut of it is fused.
    fn cloud_of_depth(&self, _depth: &DepthMap) -> Option<PointCloud> {
        None
    }
    /// True if [`cloud_of_depth`](Self::cloud_of_depth) works for frames of this source.
    fn splits_fusion(&self) -> bool {
        false
    }
    /// True if this source picks the part of the scene to track itself (the turntable filter: the
    /// object's capture volume). Such a source must see the whole depth image, also while an AI
    /// mask is on, or it finds no table; the mask then only narrows what is fused.
    fn selects_volume(&self) -> bool {
        false
    }
    /// A stateless extractor for frames of this source, run on worker threads ahead of this
    /// sequential stage ([`FramePreparer`]). `None` (the default) keeps frames sequential.
    /// `split_sides`: the frame pool is small enough that this job may use a second thread for
    /// the other image.
    fn preparer(&self, _split_sides: bool) -> Option<Box<dyn GeometryPreparer>> {
        None
    }
    /// [`process`](Self::process) with a [`GeometryPreparer`]'s result. The default ignores it
    /// and calls `process`, so a source without a preparer is never worse off.
    fn process_prepared(&mut self, frame: &SensorFrame, _prepared: PreparedGeometry) -> Option<FrameGeometry> {
        self.process(frame)
    }
}

/// How a laser-line pipeline gets its planes.
#[derive(Debug, Clone, Default)]
pub enum LaserPlanesChoice {
    /// As live: [`scancraft_laser::PLANES_ENV`], else the per-scanner cache, else calibrated
    /// online (and saved to the cache).
    #[default]
    Live,
    /// These planes (a replay of a session that started with them).
    Given(scancraft_laser::planes::LaserPlaneSet),
    /// Calibrated online, without reading or writing the cache (a replay of a session that
    /// calibrated online).
    Online,
}

/// How an overlay point took part in this frame's tracking.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum OverlayKind {
    /// Found in the image only.
    Detected,
    /// Found and turned into 3D (e.g. a marker seen by both cameras).
    Triangulated,
    /// Used for the pose this frame.
    Tracking,
}

/// A feature in the camera image, px.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OverlayPoint {
    pub x: f32,
    pub y: f32,
    pub radius: f32,
    pub kind: OverlayKind,
}

/// What a pose estimator saw in the last frame, for drawing over the left IR image and in the 3D
/// view: features in the image, and its map in the pass frame.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ImageOverlay {
    /// Size of the image the points are in (the left IR image), px.
    pub width: u32,
    pub height: u32,
    pub points: Vec<OverlayPoint>,
    /// The estimator's map (pass frame, mm) and whether each entry was matched this frame.
    pub map: Vec<([f32; 3], bool)>,
    /// Nothing new was observed this frame (the camera repeated the previous image).
    pub stale: bool,
}

impl ImageOverlay {
    pub fn count(&self, kind: OverlayKind) -> usize {
        self.points.iter().filter(|p| p.kind == kind).count()
    }
}

/// The overlay of a marker tracker's last frame.
pub fn marker_overlay(tracker: &scancraft_markers::MarkerTracker) -> ImageOverlay {
    let state = tracker.frame_state();
    let points = state
        .dots
        .iter()
        .map(|d| OverlayPoint {
            x: d.x,
            y: d.y,
            radius: d.radius,
            kind: if d.tracking {
                OverlayKind::Tracking
            } else if d.triangulated {
                OverlayKind::Triangulated
            } else {
                OverlayKind::Detected
            },
        })
        .collect();
    let map = tracker.map();
    let map = map.lock().map(|m| m.markers.iter().map(|mm| (mm.position, state.matched_map.contains(&mm.id))).collect()).unwrap_or_default();
    ImageOverlay { width: state.image_size.0, height: state.image_size.1, points, map, stale: state.stale }
}

/// Estimates the sensor pose from something other than geometry (markers, colour features).
pub trait PoseEstimator: Send {
    fn name(&self) -> &'static str;
    /// `last_pose` is the tracker's latest accepted pose (world <- sensor).
    fn estimate(&mut self, frame: &SensorFrame, geometry: &FrameGeometry, last_pose: &Transform) -> Option<PoseHint>;
    /// The tracker's verdict on the frame last passed to `estimate` (e.g. to keep it as a
    /// reference once its pose is final).
    fn observe(&mut self, _frame: &SensorFrame, _status: &TrackingStatus) {}
    /// True if the frame adds nothing for this estimator and should be skipped entirely (e.g. a
    /// repeated IR pair in marker tracking). Skipped frames are neither registered nor fused.
    fn repeats_previous(&self, _frame: &SensorFrame) -> bool {
        false
    }
    /// What the last frame looked like to the estimator, for the camera view. `None` if it has
    /// nothing to show.
    fn overlay(&self) -> Option<ImageOverlay> {
        None
    }
    /// True if a frame without a pose from this estimator must not be aligned by its geometry
    /// alone (sparse laser lines): it is then counted as lost.
    fn pose_required(&self) -> bool {
        false
    }
    /// Markers found in the frame last passed to `estimate`: centre in the rectified left image
    /// and depth (empty for estimators without markers).
    fn marker_hints(&self) -> Vec<scancraft_laser::MarkerHint> {
        Vec::new()
    }
    /// The quality of the pose the estimator last gave (marker inliers and Kabsch RMS), for the
    /// fixed-lag smoother's weighting ([`PoseSmoother`]). `None` if it does not know one.
    fn pose_quality(&self) -> Option<PoseQuality> {
        None
    }
    /// The estimator placed the last frame by re-locating (a jump far from its prediction). The
    /// smoother must not average across it: the poses before the jump belong to another segment.
    fn pose_relocalized(&self) -> bool {
        false
    }
    /// The marker tracker behind this estimator, if it is one (Marker / Global Marker tracking).
    fn marker_tracker(&self) -> Option<&scancraft_markers::MarkerTracker> {
        None
    }
    /// A stateless preparer for the image work of this estimator (marker detection), run on a
    /// worker thread ([`FramePreparer`]). `None` (the default) keeps the estimator sequential.
    /// `split_sides`: see [`DepthSource::preparer`].
    fn preparer(&self, _split_sides: bool) -> Option<Box<dyn PosePreparer>> {
        None
    }
    /// [`estimate`](Self::estimate) with a [`PosePreparer`]'s result, or without one (the
    /// default) when the preparation was not possible for this frame.
    fn estimate_prepared(
        &mut self,
        frame: &SensorFrame,
        geometry: &FrameGeometry,
        last_pose: &Transform,
        prepared: Option<PreparedPose>,
    ) -> Option<PoseHint> {
        let _ = prepared;
        self.estimate(frame, geometry, last_pose)
    }
}

impl PoseEstimator for scancraft_markers::MarkerTracker {
    fn name(&self) -> &'static str {
        "markers"
    }

    fn estimate(&mut self, frame: &SensorFrame, _geometry: &FrameGeometry, last_pose: &Transform) -> Option<PoseHint> {
        scancraft_markers::MarkerTracker::estimate(self, frame, last_pose)
    }

    /// Repeated IR pairs carry no marker information; registering them by geometry alone fails
    /// on the dark, sparse surfaces typical around markers and made the state flicker
    /// Tracking/Lost on every other frame (replay of a real scan, 2026-11-01).
    fn repeats_previous(&self, frame: &SensorFrame) -> bool {
        self.is_repeated_ir(frame)
    }

    fn overlay(&self) -> Option<ImageOverlay> {
        Some(marker_overlay(self))
    }

    fn marker_hints(&self) -> Vec<scancraft_laser::MarkerHint> {
        // Sensor frame: +Y forward = optical z.
        self.last_markers().iter().map(|m| scancraft_laser::MarkerHint { u: m.left.x, v: m.left.y, depth_mm: m.position.y }).collect()
    }

    fn pose_quality(&self) -> Option<PoseQuality> {
        let report = self.report();
        (report.inliers > 0).then_some(PoseQuality { inliers: report.inliers, rms_mm: report.rms_mm })
    }

    fn pose_relocalized(&self) -> bool {
        self.report().relocalized
    }

    fn marker_tracker(&self) -> Option<&scancraft_markers::MarkerTracker> {
        Some(self)
    }

    fn preparer(&self, split_sides: bool) -> Option<Box<dyn PosePreparer>> {
        Some(Box::new(MarkerPreparer { detect: scancraft_markers::MarkerDetection::new(self.config.clone(), self.right_cx_offset()), split_sides }))
    }

    fn estimate_prepared(
        &mut self,
        frame: &SensorFrame,
        _geometry: &FrameGeometry,
        last_pose: &Transform,
        prepared: Option<PreparedPose>,
    ) -> Option<PoseHint> {
        match prepared {
            Some(PreparedPose::Markers(detection)) => scancraft_markers::MarkerTracker::estimate_detected(self, frame, detection, last_pose),
            None => scancraft_markers::MarkerTracker::estimate(self, frame, last_pose),
        }
    }
}

/// Marker detection on the frame pool, from a snapshot of the tracker's settings.
struct MarkerPreparer {
    detect: scancraft_markers::MarkerDetection,
    split_sides: bool,
}

impl PosePreparer for MarkerPreparer {
    fn prepare(&self, frame: &SensorFrame) -> Option<PreparedPose> {
        self.detect.detect_with(frame, self.split_sides).map(PreparedPose::Markers)
    }
}

/// Depth computed by the scanner itself (Full-field HD and the mock).
pub struct OnDeviceDepth {
    pub min_mm: f32,
    pub max_mm: f32,
    /// Flying-pixel filter at back-projection (`None` keeps every pixel in range).
    pub edge: Option<EdgeFilter>,
}

impl OnDeviceDepth {
    /// Depth range with the default flying-pixel filter.
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self { min_mm, max_mm, edge: Some(EdgeFilter::default()) }
    }
}

impl DepthSource for OnDeviceDepth {
    fn name(&self) -> &'static str {
        "on-device depth"
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let depth = frame.depth.as_ref().filter(|d| d.intrinsics.is_some())?;
        let cloud = depth.to_point_cloud_with(&BackProjection { min_mm: self.min_mm, max_mm: self.max_mm, edge: self.edge });
        (!cloud.is_empty()).then(|| FrameGeometry { cloud, depth: Some(depth.clone()) })
    }

    fn splits_fusion(&self) -> bool {
        true
    }

    fn cloud_of_depth(&self, depth: &DepthMap) -> Option<PointCloud> {
        depth.intrinsics?;
        Some(depth.to_point_cloud_with(&BackProjection { min_mm: self.min_mm, max_mm: self.max_mm, edge: self.edge }))
    }

    fn preparer(&self, _split_sides: bool) -> Option<Box<dyn GeometryPreparer>> {
        Some(Box::new(DepthPreparer { projection: BackProjection { min_mm: self.min_mm, max_mm: self.max_mm, edge: self.edge } }))
    }

    fn process_prepared(&mut self, frame: &SensorFrame, prepared: PreparedGeometry) -> Option<FrameGeometry> {
        let PreparedGeometry::Cloud(cloud) = prepared else { return self.process(frame) };
        let depth = frame.depth.as_ref().filter(|d| d.intrinsics.is_some())?;
        (!cloud.is_empty()).then(|| FrameGeometry { cloud, depth: Some(depth.clone()) })
    }
}

/// On-device depth back-projected on the frame pool (the back-projection is stateless).
struct DepthPreparer {
    projection: BackProjection,
}

impl GeometryPreparer for DepthPreparer {
    fn prepare(&self, frame: &SensorFrame) -> Option<PreparedGeometry> {
        let depth = frame.depth.as_ref().filter(|d| d.intrinsics.is_some())?;
        Some(PreparedGeometry::Cloud(depth.to_point_cloud_with(&self.projection)))
    }
}

/// Blue laser lines triangulated on the host (`scancraft-laser`). Sparse points; tracking needs a
/// pose estimator (markers / colour) in front of the geometric tracker.
pub struct LaserLines(pub scancraft_laser::LaserLineDepth);

impl DepthSource for LaserLines {
    fn name(&self) -> &'static str {
        "laser lines"
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let result = self.0.process(frame)?;
        (!result.cloud.is_empty()).then_some(FrameGeometry { cloud: result.cloud, depth: None })
    }

    fn finish(&mut self) {
        self.0.finish();
    }

    fn laser_planes(&self) -> Option<(&scancraft_laser::PlanesOrigin, Option<&scancraft_laser::planes::LaserPlaneSet>)> {
        Some((self.0.origin(), self.0.start_planes()))
    }

    fn pose_led(&self) -> bool {
        true
    }

    fn observe_markers(&mut self, markers: &[scancraft_laser::MarkerHint]) {
        self.0.observe_markers(markers);
    }

    fn calibrating(&self) -> bool {
        self.0.calibrating()
    }

    fn too_faint(&self) -> bool {
        self.0.lines_too_faint()
    }

    fn calibration_progress(&self) -> Option<f32> {
        self.0.marker_calibration_progress()
    }

    fn expect_markers(&mut self) {
        self.0.expect_markers();
    }

    fn preparer(&self, split_sides: bool) -> Option<Box<dyn GeometryPreparer>> {
        Some(Box::new(LaserPreparer { params: self.0.params.clone(), pattern: self.0.pattern(), split_sides }))
    }

    fn process_prepared(&mut self, frame: &SensorFrame, prepared: PreparedGeometry) -> Option<FrameGeometry> {
        let PreparedGeometry::Lines(lines) = prepared else { return self.process(frame) };
        let result = self.0.process_prepared(frame, lines)?;
        (!result.cloud.is_empty()).then_some(FrameGeometry { cloud: result.cloud, depth: None })
    }
}

/// Laser-line extraction on the frame pool: both images (Steger + chain linking), stateless
/// (only the depth source's parameters and pattern are read).
struct LaserPreparer {
    params: scancraft_laser::LaserParams,
    pattern: scancraft_laser::Pattern,
    split_sides: bool,
}

impl GeometryPreparer for LaserPreparer {
    fn prepare(&self, frame: &SensorFrame) -> Option<PreparedGeometry> {
        let lines = if self.split_sides {
            scancraft_laser::extract_lines_split(frame, &self.params, self.pattern)
        } else {
            scancraft_laser::extract_lines(frame, &self.params, self.pattern)
        };
        lines.map(PreparedGeometry::Lines)
    }
}

/// Depth from host stereo matching of the IR pair (VCSEL Rapid; reusable for Hybrid HD).
pub struct StereoMatchDepth {
    pub stereo: scancraft_stereo::StereoDepth,
}

impl StereoMatchDepth {
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self { stereo: scancraft_stereo::StereoDepth::new(scancraft_stereo::StereoDepthConfig::new(min_mm, max_mm)) }
    }
}

impl DepthSource for StereoMatchDepth {
    fn name(&self) -> &'static str {
        "stereo matching"
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let depth = self.stereo.compute(frame.ir.as_ref()?)?;
        let cloud = depth.to_point_cloud(self.stereo.config.min_mm, self.stereo.config.max_mm);
        (!cloud.is_empty()).then(|| FrameGeometry { cloud, depth: Some(depth) })
    }
}

pub struct PassPipeline {
    pub depth: Box<dyn DepthSource>,
    pub pose: Option<Box<dyn PoseEstimator>>,
    /// Colour recording (colour passes and Color tracking): RGB keyframes + vertex colours.
    pub color: Option<scancraft_color::ColorRecorder>,
    exported_rgb_keyframes: usize,
    /// Fixed-lag pose smoothing of a pose-led pass (`None`: off). The geometry of the last `lag`
    /// frames is held here until their poses can be fitted (`smoothing`).
    pose_lag: Option<PoseLag>,
    /// Poses frames were fused at, drained by [`take_smoothed_poses`](Self::take_smoothed_poses).
    smoothed: Vec<SmoothedPose>,
}

/// Held-back geometry of a pose-led pass, in step with its smoother's pending samples.
struct PoseLag {
    smoother: PoseSmoother,
    pending: std::collections::VecDeque<BufferedFrame>,
    /// Device time of the last frame that went into the smoother: a longer jump (a paused
    /// capture, a stretch of frames the tracker did not process) ends the segment.
    last_device_ms: Option<u64>,
}

/// A device-time jump longer than this ends the smoothing segment: a capture paused for a
/// moment (or a long run of frames without a pose) must not be averaged across.
const POSE_GAP_MS: u64 = 1000;

struct BufferedFrame {
    sample: PoseSample,
    cloud: PointCloud,
    depth: Option<DepthMap>,
}

impl PassPipeline {
    /// A pipeline with neither colour recording nor pose smoothing (the dot pattern's inner
    /// pipeline, which tracks dense dot depth).
    pub(crate) fn bare(depth: Box<dyn DepthSource>, pose: Option<Box<dyn PoseEstimator>>) -> Self {
        Self::with_parts(depth, pose, None)
    }

    /// A pipeline from its parts, without pose smoothing (tests and the dot pattern's inner
    /// pipeline).
    pub(crate) fn with_parts(depth: Box<dyn DepthSource>, pose: Option<Box<dyn PoseEstimator>>, color: Option<scancraft_color::ColorRecorder>) -> Self {
        Self { depth, pose, color, exported_rgb_keyframes: 0, pose_lag: None, smoothed: Vec::new() }
    }

    /// Runs one frame through depth source, pose estimator and tracker. Returns the tracking
    /// status, or `None` if the frame had no usable geometry.
    pub fn process(&mut self, frame: &SensorFrame, tracker: &mut Tracker) -> Option<TrackingStatus> {
        self.run(frame, tracker, true)
    }

    /// Like [`process`](Self::process) but only follows the pose: nothing from the frame is fused,
    /// kept as a keyframe or recorded as colour (`Tracker::register_track_only`).
    pub fn track_only(&mut self, frame: &SensorFrame, tracker: &mut Tracker) -> Option<TrackingStatus> {
        self.run(frame, tracker, false)
    }

    /// A stateless per-frame preparer for this pipeline, to run on a frame pool ahead of the
    /// sequential stage (`scancraft_pipeline::ParallelFrames`). `None` if neither the depth
    /// source nor the pose estimator has one. `split_sides`: see [`DepthSource::preparer`].
    ///
    /// The preparer snapshots the depth source's parameters and the pose estimator's settings;
    /// the app never changes those while a pass runs. All state that a frame changes (pairing,
    /// calibration, pose, map) stays with the sequential [`process`](Self::process).
    pub fn preparer(&self, split_sides: bool) -> Option<Box<dyn FramePreparer>> {
        let geometry = self.depth.preparer(split_sides);
        let pose = self.pose.as_ref().and_then(|p| p.preparer(split_sides));
        (geometry.is_some() || pose.is_some()).then(|| Box::new(PipelinePreparer { geometry, pose }) as Box<dyn FramePreparer>)
    }

    /// [`process`](Self::process) with the frame's stateless work already done
    /// ([`FramePreparer`]). Identical results: the sequential stage sees the frames in arrival
    /// order and keeps every piece of state.
    pub fn process_prepared(&mut self, frame: &SensorFrame, prepared: PreparedFrame, tracker: &mut Tracker) -> Option<TrackingStatus> {
        self.run_with(frame, tracker, true, None, Some(prepared))
    }

    /// Whether [`process_split`](Self::process_split) can fuse something other than what it tracks
    /// on: the depth source must be able to make points from a cut of the depth image, and the
    /// frames must not be pose-led (laser lines).
    pub fn can_split(&self) -> bool {
        !self.depth.pose_led() && self.depth.splits_fusion()
    }

    /// Whether the depth source selects the tracked volume itself (turntable capture): it is given
    /// the whole depth image and an object mask only narrows what is fused (`process_split`),
    /// instead of replacing the depth image.
    pub fn selects_volume(&self) -> bool {
        self.depth.selects_volume()
    }

    /// Ends the pass: fuses the frames still held by the pose smoother (the last `lag` frames get
    /// a one-sided fit: no frame is lost), then lets the depth source write what it keeps between
    /// passes (laser lines: the marker-verified pairings,
    /// [`scancraft_laser::LaserLineDepth::finish`]). Called when the frames stop, live; a replay
    /// uses `Given` / `Online` planes, which never write.
    pub fn finish(&mut self, tracker: &mut Tracker) {
        self.end_pose_segment(tracker);
        self.depth.finish();
    }

    /// Smoothed poses assigned to frames since the last call (pose-led passes), for the capture
    /// log's smoothed-pose columns. A frame absent here was fused at its raw pose (or not at all).
    pub fn take_smoothed_poses(&mut self) -> Vec<SmoothedPose> {
        std::mem::take(&mut self.smoothed)
    }

    /// The fixed-lag smoothing lag in frames, 0 when off.
    pub fn pose_smoothing_lag(&self) -> usize {
        self.pose_lag.as_ref().map_or(0, |l| l.smoother.lag())
    }

    /// Ends the smoothing segment: every held frame is fused now with the fit it has (one-sided
    /// at the end), and the history is dropped so the next frames are not averaged across the
    /// gap, relocalisation or non-fixed pose that ended it.
    fn end_pose_segment(&mut self, tracker: &mut Tracker) {
        let emitted = match self.pose_lag.as_mut() {
            Some(lag) => {
                lag.last_device_ms = None;
                lag.smoother.reset()
            }
            None => Vec::new(),
        };
        for e in emitted {
            self.fuse_emitted(e, tracker);
        }
    }

    /// Fuses the oldest held frame at its smoothed pose. The tracker's own pose (`current_pose`,
    /// the live view and the pose chain) is left where the newest frame put it.
    fn fuse_emitted(&mut self, emitted: SmoothedPose, tracker: &mut Tracker) {
        let held = self.pose_lag.as_mut().and_then(|l| l.pending.pop_front());
        let mut emitted = emitted;
        if let Some(held) = held {
            debug_assert_eq!(held.sample.frame_index, emitted.frame_index, "the smoother and the held frames stay in step");
            let status = tracker.fuse_pose_led_at(&held.cloud, held.depth.as_ref(), emitted.pose);
            emitted.keyframe = status.keyframe;
        }
        self.smoothed.push(emitted);
    }

    /// A pose-led frame whose pose is fixed (the marker constellation placed it): its pose moves
    /// the live view and the pose chain now, its points are fused `lag` frames later at the
    /// smoothed pose. The frame that starts the world is fused at its own pose: with one sample
    /// there is nothing to smooth.
    fn run_smoothed(&mut self, frame: &SensorFrame, tracker: &mut Tracker, geometry: &FrameGeometry, hint: PoseHint) -> TrackingStatus {
        let quality = self.pose.as_ref().and_then(|p| p.pose_quality());
        let relocalized = self.pose.as_ref().is_some_and(|p| p.pose_relocalized());
        if relocalized {
            // A jump: the held frames belong to the old segment, this frame starts a new one.
            self.end_pose_segment(tracker);
        } else if self.pose_lag.as_ref().and_then(|l| l.last_device_ms).is_some_and(|prev| frame.timestamp_ms.saturating_sub(prev) > POSE_GAP_MS) {
            // A pause or a long run of unprocessed frames: no averaging across it either.
            self.end_pose_segment(tracker);
        }
        let sample = PoseSample { frame_index: frame.frame_index, device_ms: frame.timestamp_ms, pose: hint.pose, quality };
        if !tracker.has_model() {
            let status = tracker.register_pose_led(&geometry.cloud, geometry.depth.as_ref(), Some(hint), true);
            if tracker.has_model() {
                if let Some(lag) = self.pose_lag.as_mut() {
                    lag.last_device_ms = Some(sample.device_ms);
                    lag.smoother.seed(sample);
                }
                self.smoothed.push(SmoothedPose {
                    frame_index: sample.frame_index,
                    device_ms: sample.device_ms,
                    pose: hint.pose,
                    window: 1,
                    outliers: 0,
                    keyframe: status.keyframe,
                });
            }
            return status;
        }
        let mut status = tracker.follow_pose(Some(hint));
        status.inliers = quality.map_or(0, |q| q.inliers);
        status.rmse_mm = quality.map_or(0.0, |q| q.rms_mm);
        status.relocalized = relocalized;
        let emitted = self.pose_lag.as_mut().and_then(|lag| {
            lag.last_device_ms = Some(sample.device_ms);
            lag.pending.push_back(BufferedFrame { sample, cloud: geometry.cloud.clone(), depth: geometry.depth.clone() });
            lag.smoother.push(sample)
        });
        if let Some(e) = emitted {
            self.fuse_emitted(e, tracker);
        }
        status
    }

    /// Like [`process`](Self::process), but the pose is found on `frame` as it is (the whole
    /// scene: a desk and a wall pin a moving scanner down far better than a small object) and
    /// only `fuse_depth` (the same frame's depth cut to the object) is fused. Falls back to
    /// [`process`](Self::process) with `fuse_depth` as the frame's depth when the source cannot
    /// split ([`can_split`](Self::can_split)).
    pub fn process_split(&mut self, frame: &SensorFrame, fuse_depth: &DepthMap, tracker: &mut Tracker) -> Option<TrackingStatus> {
        if !self.can_split() {
            let mut cut = frame.clone();
            cut.depth = Some(fuse_depth.clone());
            return self.run(&cut, tracker, true);
        }
        self.run_with(frame, tracker, true, Some(fuse_depth), None)
    }

    fn run(&mut self, frame: &SensorFrame, tracker: &mut Tracker, fuse: bool) -> Option<TrackingStatus> {
        self.run_with(frame, tracker, fuse, None, None)
    }

    fn run_with(
        &mut self,
        frame: &SensorFrame,
        tracker: &mut Tracker,
        fuse: bool,
        fuse_depth: Option<&DepthMap>,
        prepared: Option<PreparedFrame>,
    ) -> Option<TrackingStatus> {
        if let Some(imu) = frame.imu.filter(|_| !self.depth.sensor_static()) {
            tracker.update_imu(imu);
        }
        if self.pose.as_ref().is_some_and(|p| p.repeats_previous(frame)) {
            return None;
        }
        let pose_led = self.depth.pose_led();
        let mut prepared = prepared;
        let geometry = match prepared.as_mut() {
            // The depth source's preparer ran; `None` means the frame carries nothing to track
            // (no IR pair / depth).
            Some(p) if p.geometry_prepared => p.geometry.take().and_then(|g| self.depth.process_prepared(frame, g)),
            _ => self.depth.process(frame),
        };
        let geometry = match geometry {
            Some(g) => g,
            // No points, but the estimator must still see the frame (`DepthSource::pose_led`).
            None if pose_led && self.pose.is_some() => FrameGeometry::default(),
            None => return None,
        };
        let hint = self.pose.as_mut().and_then(|p| {
            let pose_prepared = prepared.as_mut().and_then(|pf| pf.pose.take());
            p.estimate_prepared(frame, &geometry, &tracker.current_pose, pose_prepared)
        });
        if let Some(p) = self.pose.as_ref() {
            let markers = p.marker_hints();
            if !markers.is_empty() {
                self.depth.observe_markers(&markers);
            }
        }
        // Tracking against a stored marker map (Global Marker, step 2): the pass's world is the
        // map's frame, so the model starts only on a pose the map fixes. A prior (a far pose not
        // confirmed yet) or a frame without markers would start a world of its own.
        let waits_for_map = self.tracks_marker_map() && !tracker.has_model() && !hint.is_some_and(|h| h.kind == HintKind::Fixed);
        // Fixed-lag pose smoothing: only a pose-led pass whose pose comes from the pose source
        // (a fixed marker pose) can be smoothed; anything else ends the segment first.
        let smoothing = self.pose_lag.is_some() && pose_led && fuse && !waits_for_map && hint.is_some_and(|h| h.kind == HintKind::Fixed);
        if !smoothing {
            self.end_pose_segment(tracker);
        }
        let status = if waits_for_map {
            tracker.skip_frame_as_lost()
        } else if hint.is_none() && self.pose.as_ref().is_some_and(|p| p.pose_required()) {
            tracker.skip_frame_as_lost()
        } else if smoothing {
            self.run_smoothed(frame, tracker, &geometry, hint.expect("a fixed hint"))
        } else if pose_led {
            tracker.register_pose_led(&geometry.cloud, geometry.depth.as_ref(), hint, fuse)
        } else if let Some(cloud) = fuse.then(|| fuse_depth.and_then(|d| self.depth.cloud_of_depth(d))).flatten() {
            tracker.register_with_fusion(&geometry.cloud, geometry.depth.as_ref(), hint, &cloud)
        } else if fuse {
            tracker.register_with(&geometry.cloud, geometry.depth.as_ref(), hint)
        } else {
            tracker.register_track_only(&geometry.cloud, geometry.depth.as_ref(), hint)
        };
        let mut status = status;
        status.laser_calibrating = self.depth.calibrating();
        status.laser_faint = self.depth.too_faint();
        status.laser_progress = self.depth.calibration_progress();
        if let Some(p) = self.pose.as_mut() {
            p.observe(frame, &status);
        }
        if let Some(c) = self.color.as_mut().filter(|_| fuse && matches!(status.state, TrackingState::Tracking | TrackingState::Slow)) {
            // The colour camera is calibrated against the dot pair's frame, the pose is the `ir`
            // frame's (`SensorFrame::dots_to_ir`).
            let pose = frame.dots_to_ir.map_or(status.current_pose, |t| compose(&status.current_pose, &t));
            c.observe(frame, &pose);
        }
        Some(status)
    }

    /// Marker map capture (Global Marker, step 1): only the marker tracker sees the frame; its
    /// map grows and every observation is kept for the refinement, the scanner's path is
    /// followed from the fixed marker poses, and no surface is computed or fused. `None` for a
    /// repeated IR pair or without a marker tracker.
    pub fn markers_only(&mut self, frame: &SensorFrame, tracker: &mut Tracker) -> Option<TrackingStatus> {
        let pose = self.pose.as_mut().filter(|p| p.marker_tracker().is_some())?;
        if pose.repeats_previous(frame) {
            return None;
        }
        let hint = pose.estimate(frame, &FrameGeometry::default(), &tracker.current_pose);
        let status = tracker.follow_pose(hint);
        pose.observe(frame, &status);
        Some(status)
    }

    /// True if this pipeline tracks against a stored marker map (a fixed map).
    pub fn tracks_marker_map(&self) -> bool {
        self.pose.as_ref().and_then(|p| p.marker_tracker()).is_some_and(|m| m.mode() == scancraft_markers::MapMode::Fixed)
    }

    /// The marker tracker's map and recorded observations (Marker / Global Marker tracking), for
    /// the app to show the map and to refine it when a marker map capture ends.
    pub fn marker_handles(&self) -> Option<(scancraft_markers::SharedMarkerMap, scancraft_markers::SharedObservations)> {
        self.pose.as_ref().and_then(|p| p.marker_tracker()).map(|m| (m.map(), m.observations()))
    }

    /// Gives freshly fused points (`Tracker::take_new_points`) the colour of the frame that
    /// produced them, in colour passes. No-op otherwise.
    pub fn colorize(&self, points: &mut [Point3D]) {
        if let Some(c) = &self.color {
            c.colorize_new_points(points);
        }
    }

    /// Turntable capture: the capture volume found in the first frames (`None` before that and
    /// for handheld passes).
    pub fn turntable_region(&self) -> Option<TurntableRegion> {
        self.depth.turntable_region()
    }

    /// True if the pose estimator reports an overlay (marker tracking).
    pub fn overlay_capable(&self) -> bool {
        self.pose.as_ref().is_some_and(|p| p.overlay().is_some())
    }

    /// The pose estimator's view of the last frame (markers), if it has one.
    pub fn overlay(&self) -> Option<ImageOverlay> {
        self.pose.as_ref().and_then(|p| p.overlay())
    }

    /// RGB keyframes recorded so far in this pass (empty without colour).
    pub fn rgb_keyframes(&self) -> &[scancraft_color::RgbKeyframe] {
        self.color.as_ref().map_or(&[], |c| c.keyframes())
    }

    /// Returns RGB keyframes added since the last call.
    pub fn take_new_rgb_keyframes(&mut self) -> Vec<scancraft_color::RgbKeyframe> {
        let kfs = self.color.as_ref().map_or(&[][..], |c| c.keyframes());
        if self.exported_rgb_keyframes >= kfs.len() {
            return Vec::new();
        }
        let out = kfs[self.exported_rgb_keyframes..].to_vec();
        self.exported_rgb_keyframes = kfs.len();
        out
    }
}

/// `a * b` for rigid transforms (scale ignored): apply `b` first, then `a`.
pub(crate) fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

/// Settings of a pass pipeline that are not part of [`ScanConfig`].
#[derive(Debug, Clone, Default)]
pub struct PipelineOptions {
    /// Used when `ScanConfig::turntable_mode` is a turntable mode.
    pub turntable: TurntableConfig,
    /// Laser-line modes: where the planes come from.
    pub laser: LaserPlanesChoice,
    /// Laser-line modes: the scanner's factory UV-to-UV model (`metroExtra.bin`), needed by
    /// `PairingMode::Metro` / `MetroPlusPlanes`. A recording keeps the file in its calibration,
    /// and the replay tools parse it from there. `None` leaves the model unset (the pairing mode
    /// then falls back to the planes).
    pub laser_metro: Option<scancraft_laser::metro::MetroModel>,
    /// Laser-line pairing mode; `None` reads `SCANCRAFT_LASER_PAIRING`
    /// ([`scancraft_laser::PairingMode::from_env`]) when the depth source is made.
    pub laser_pairing: Option<scancraft_laser::PairingMode>,
    /// Global Marker tracking: which step of the workflow this pass is.
    pub global_markers: GlobalMarkerStep,
    /// Fixed-lag pose smoothing for pose-led (laser) passes. `None` reads the environment
    /// (`SCANCRAFT_POSE_SMOOTH=0` off, `SCANCRAFT_POSE_SMOOTH_K=<n>` the lag in frames,
    /// [`PoseSmoothingConfig::from_env`]); `lag: 0` turns it off.
    pub pose_smoothing: Option<PoseSmoothingConfig>,
}

/// The step of the Global Marker workflow a pass with Global Marker tracking runs
/// (`docs/architecture/scan-modes.md` section 4).
#[derive(Debug, Clone, Default, PartialEq)]
pub enum GlobalMarkerStep {
    /// No stored map chosen: a growing map with every observation recorded, the surface fused
    /// as in Marker tracking (Global Marker step 1 without a separate capture).
    #[default]
    Build,
    /// Step 1, the marker map capture: the same growing map, markers only
    /// ([`PassPipeline::markers_only`]); the app refines and stores the map when it ends.
    CaptureMap,
    /// Step 2: track against this stored map, unchanged; the pass lands in the map's frame.
    Track(scancraft_markers::MarkerMap),
}

/// The pipeline for a scan configuration, or why there is none yet.
pub fn pipeline_for(config: &ScanConfig, min_mm: f32, max_mm: f32) -> Result<PassPipeline, String> {
    pipeline_with(config, min_mm, max_mm, &PipelineOptions::default())
}

fn laser_depth(pattern: scancraft_laser::Pattern, choice: &LaserPlanesChoice, options: &PipelineOptions) -> scancraft_laser::LaserLineDepth {
    let mut depth = match choice {
        LaserPlanesChoice::Live => scancraft_laser::LaserLineDepth::new(pattern),
        LaserPlanesChoice::Given(planes) => scancraft_laser::LaserLineDepth::with_planes(pattern, planes.clone()),
        LaserPlanesChoice::Online => scancraft_laser::LaserLineDepth::without_cache(pattern),
    };
    if let Some(pairing) = options.laser_pairing {
        depth.params.pairing = pairing;
    }
    if let Some(model) = options.laser_metro.clone() {
        depth.set_metro(model);
    }
    depth
}

/// VCSEL Rapid working range, mm: Revo Scan 6 sends `0x707 200 600` for it (capture 2026-11-01).
pub const VCSEL_RANGE_MM: (f32, f32) = (200.0, 600.0);

/// [`pipeline_for`] with explicit options.
pub fn pipeline_with(config: &ScanConfig, min_mm: f32, max_mm: f32, options: &PipelineOptions) -> Result<PassPipeline, String> {
    let depth: Box<dyn DepthSource> = match config.light {
        LightSource::FullFieldHd => Box::new(OnDeviceDepth::new(min_mm, max_mm)),
        LightSource::CrossLines => Box::new(LaserLines(laser_depth(scancraft_laser::Pattern::Cross, &options.laser, options))),
        LightSource::SingleLine => Box::new(LaserLines(laser_depth(scancraft_laser::Pattern::Single, &options.laser, options))),
        LightSource::VcselRapid => {
            // The stereo search covers the VCSEL working range (`VCSEL_RANGE_MM`) at most:
            // a wider window (the app's default near limit is 150 mm) doubles the matcher cost.
            let (lo, hi) = (min_mm.max(VCSEL_RANGE_MM.0), max_mm.min(VCSEL_RANGE_MM.1));
            let (lo, hi) = if lo + 20.0 <= hi { (lo, hi) } else { VCSEL_RANGE_MM };
            Box::new(StereoMatchDepth::new(lo, hi))
        }
        LightSource::HybridHd => Box::new(hybrid::HybridStereoDepth::new(min_mm, max_mm)),
        other => return Err(format!("no depth source for {} yet", other.label())),
    };
    let mut depth = depth;
    if matches!(config.tracking, TrackingMode::Marker | TrackingMode::GlobalMarker) {
        depth.expect_markers();
    }
    // Turntable capture: only the object on the turntable is tracked and fused.
    let depth: Box<dyn DepthSource> = match config.turntable_mode {
        TurntableMode::HandheldFreeform => depth,
        TurntableMode::TurntableContinuous | TurntableMode::TurntableStep => {
            Box::new(TurntableFilter::new(depth, options.turntable.clone()))
        }
    };
    let pose: Option<Box<dyn PoseEstimator>> = match config.tracking {
        // Cross Lines + Color: the driver streams lines + dots; tracking (colour features and
        // geometry) runs on the dots, the model is fused from the lines (`dots.rs`).
        TrackingMode::Color if config.light == LightSource::CrossLines => {
            let (lo, hi) = (min_mm.max(VCSEL_RANGE_MM.0), max_mm.min(VCSEL_RANGE_MM.1));
            let (lo, hi) = if lo + 20.0 <= hi { (lo, hi) } else { VCSEL_RANGE_MM };
            Some(Box::new(dots::DotsPose::new(lo, hi, true)))
        }
        TrackingMode::Feature => None,
        // Marker tracking; Global Marker runs the step `options.global_markers` names.
        TrackingMode::Marker => Some(Box::new(scancraft_markers::MarkerTracker::new(marker_config(config.light)))),
        TrackingMode::GlobalMarker => Some(Box::new(match &options.global_markers {
            GlobalMarkerStep::Build | GlobalMarkerStep::CaptureMap => scancraft_markers::GlobalMarkerSession::phase1(marker_config(config.light)),
            GlobalMarkerStep::Track(map) => scancraft_markers::GlobalMarkerSession::phase2_with(marker_config(config.light), map.clone()),
        })),
        TrackingMode::Color => Some(Box::new(color::ColorPoseEstimator::new(min_mm, max_mm))),
    };
    // Color tracking implies colour recording (docs/architecture/scan-sessions.md section 4).
    let color = (config.color_texture || config.tracking == TrackingMode::Color).then(scancraft_color::ColorRecorder::default);
    // Fixed-lag pose smoothing of pose-led passes: created for every pipeline, used only by a
    // pose-led one whose pose comes as a fixed hint.
    let smoothing = options.pose_smoothing.unwrap_or_else(PoseSmoothingConfig::from_env);
    let pose_lag = (smoothing.lag > 0).then(|| PoseLag { smoother: PoseSmoother::new(smoothing.lag), pending: Default::default(), last_device_ms: None });
    Ok(PassPipeline { depth, pose, color, exported_rgb_keyframes: 0, pose_lag, smoothed: Vec::new() })
}

/// Marker tracker settings for a light source: Single Line lights the markers dimly (see
/// [`scancraft_markers::MarkerTrackerConfig::single_line`]).
fn marker_config(light: LightSource) -> scancraft_markers::MarkerTrackerConfig {
    match light {
        LightSource::SingleLine => scancraft_markers::MarkerTrackerConfig::single_line(),
        _ => Default::default(),
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn single_line_gets_the_dim_marker_settings() {
        use super::marker_config;
        assert_eq!(marker_config(LightSource::SingleLine), scancraft_markers::MarkerTrackerConfig::single_line());
        for light in [LightSource::CrossLines, LightSource::FullFieldHd, LightSource::ParallelLines, LightSource::VcselRapid] {
            assert_eq!(marker_config(light), scancraft_markers::MarkerTrackerConfig::default(), "{light:?}");
        }
    }

    use super::*;
    use scancraft_core::PinholeIntrinsics;

    #[test]
    fn full_field_feature_pipeline_tracks_on_device_depth() {
        let handheld = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let mut pipeline = pipeline_for(&handheld, 150.0, 400.0).expect("default mode has a pipeline");
        let k = PinholeIntrinsics { fx: 80.0, fy: 80.0, cx: 32.0, cy: 24.0 };
        let mut data = vec![30000u16; 64 * 48];
        for v in 10..30 {
            for u in 20..44 {
                data[v * 64 + u] = 27000; // a box in front of a wall
            }
        }
        let mut frame = SensorFrame::new(1, 0);
        frame.depth = Some(DepthMap::new(64, 48, 0.01, data).with_intrinsics(k));

        let mut tracker = Tracker::new();
        let status = pipeline.process(&frame, &mut tracker).expect("geometry");
        assert_eq!(status.state, scancraft_slam::TrackingState::Tracking);
        assert!(tracker.fused_points().len() > 1000);

        // Frames without depth yield nothing (instead of an empty registration).
        assert!(pipeline.process(&SensorFrame::new(2, 66), &mut tracker).is_none());

        let vcsel = ScanConfig { light: LightSource::VcselRapid, ..ScanConfig::default() };
        assert_eq!(pipeline_for(&vcsel, 300.0, 800.0).expect("VCSEL has a pipeline").depth.name(), "stereo matching");

        let color = ScanConfig { tracking: TrackingMode::Color, ..ScanConfig::default() };
        let p = pipeline_for(&color, 150.0, 400.0).expect("Color tracking has a pipeline");
        assert!(p.pose.is_some() && p.color.is_some(), "Color tracking records colour too");
        let textured = ScanConfig { color_texture: true, ..ScanConfig::default() };
        let p = pipeline_for(&textured, 150.0, 400.0).unwrap();
        assert!(p.pose.is_none() && p.color.is_some() && p.rgb_keyframes().is_empty());

        let unsupported = ScanConfig { light: LightSource::ParallelLines, ..ScanConfig::default() };
        assert!(pipeline_for(&unsupported, 150.0, 400.0).is_err());
        // Laser lines have a depth source; their tracking (markers) comes from another module.
        let laser = ScanConfig { light: LightSource::CrossLines, ..ScanConfig::default() };
        assert_eq!(pipeline_for(&laser, 150.0, 400.0).unwrap().depth.name(), "laser lines");
        for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker] {
            let marker = ScanConfig { tracking, ..ScanConfig::default() };
            assert_eq!(pipeline_for(&marker, 150.0, 400.0).unwrap().pose.unwrap().name(), "markers");
        }
    }

    #[test]
    fn marker_overlay_classifies_dots_and_flags_matched_map_markers() {
        use scancraft_markers::{MarkerTracker, MarkerTrackerConfig};
        let mut tracker = MarkerTracker::new(MarkerTrackerConfig::default());
        assert_eq!(tracker.overlay().map(|o| o.points.len()), Some(0), "nothing seen yet");
        // A frame without an IR pair gives no observation; the overlay stays empty.
        assert!(PoseEstimator::estimate(&mut tracker, &SensorFrame::new(1, 0), &FrameGeometry::default(), &Transform::default()).is_none());
        let o = tracker.overlay().unwrap();
        assert!(o.points.is_empty() && o.map.is_empty());
        let feature = pipeline_for(&ScanConfig::default(), 150.0, 400.0).unwrap();
        assert!(feature.overlay().is_none(), "geometric tracking has no overlay");
        let marker = pipeline_for(&ScanConfig { tracking: TrackingMode::Marker, ..ScanConfig::default() }, 150.0, 400.0).unwrap();
        assert!(marker.overlay().is_some());

        let overlay = ImageOverlay {
            width: 640,
            height: 512,
            points: vec![
                OverlayPoint { x: 1.0, y: 1.0, radius: 3.0, kind: OverlayKind::Tracking },
                OverlayPoint { x: 2.0, y: 1.0, radius: 3.0, kind: OverlayKind::Triangulated },
                OverlayPoint { x: 3.0, y: 1.0, radius: 3.0, kind: OverlayKind::Detected },
                OverlayPoint { x: 4.0, y: 1.0, radius: 3.0, kind: OverlayKind::Tracking },
            ],
            map: vec![],
            stale: false,
        };
        assert_eq!(overlay.count(OverlayKind::Tracking), 2);
        assert_eq!(overlay.count(OverlayKind::Detected), 1);
    }

    #[test]
    fn turntable_modes_filter_the_depth_source_and_drop_the_imu_prior() {
        let handheld = pipeline_for(&ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() }, 150.0, 400.0).unwrap();
        assert_eq!(handheld.depth.name(), "on-device depth");
        assert!(!handheld.depth.sensor_static());
        for mode in [TurntableMode::TurntableContinuous, TurntableMode::TurntableStep] {
            let p = pipeline_for(&ScanConfig { turntable_mode: mode, ..ScanConfig::default() }, 150.0, 400.0).unwrap();
            assert_eq!(p.depth.name(), "turntable");
            assert!(p.depth.sensor_static());
        }
    }

    #[test]
    fn a_split_frame_is_tracked_whole_and_fused_cut() {
        let handheld = ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() };
        let k = PinholeIntrinsics { fx: 80.0, fy: 80.0, cx: 32.0, cy: 24.0 };
        let mut data = vec![30000u16; 64 * 48];
        let mut cut = vec![0u16; 64 * 48];
        for v in 10..30 {
            for u in 20..44 {
                data[v * 64 + u] = 27000; // a box in front of a wall
                cut[v * 64 + u] = 27000;
            }
        }
        let mut frame = SensorFrame::new(1, 0);
        frame.depth = Some(DepthMap::new(64, 48, 0.01, data).with_intrinsics(k));
        let cut = DepthMap::new(64, 48, 0.01, cut).with_intrinsics(k);

        let mut whole = pipeline_for(&handheld, 150.0, 400.0).unwrap();
        let mut split = pipeline_for(&handheld, 150.0, 400.0).unwrap();
        assert!(split.can_split());
        let (mut a, mut b) = (Tracker::new(), Tracker::new());
        let sa = whole.process(&frame, &mut a).unwrap();
        let sb = split.process_split(&frame, &cut, &mut b).unwrap();
        a.flush();
        b.flush();
        assert_eq!((sa.state, sb.state), (TrackingState::Tracking, TrackingState::Tracking));
        let (all, part) = (a.fused_points().len(), b.fused_points().len());
        assert!(part > 100 && part * 3 < all * 2, "the box is {part} of {all} points");
        assert!(b.keyframes()[0].sensor_points().len() > 0 && b.keyframes()[0].point_count() * 3 < a.keyframes()[0].point_count() * 2, "the keyframe shows the box only");

        // The turntable filter splits too, but selects its volume itself: the worker gives it the
        // whole frame and the cut only narrows what is fused (the scene is not "tracked" there).
        let turntable = pipeline_for(&ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() }, 150.0, 400.0).unwrap();
        assert!(turntable.can_split() && turntable.selects_volume() && !split.selects_volume());
        // Sources that cannot make points from a cut do not split: they fuse the cut, as before.
        let vcsel = pipeline_for(&ScanConfig { light: LightSource::VcselRapid, ..ScanConfig::default() }, 300.0, 800.0).unwrap();
        assert!(!vcsel.can_split());
    }

    /// The laser options reach the depth source: the factory model and an explicit pairing mode
    /// (an environment variable is only read when the mode is not given).
    #[test]
    fn laser_options_reach_the_depth_source() {
        use scancraft_laser::{metro::MetroModel, PairingMode, Pattern};
        // A structurally valid `metroExtra.bin`: two sections of 15 zero-coefficient blocks and
        // the single-line record (enough to be parsed; the pairing is not exercised here).
        fn tiny_metro() -> MetroModel {
            let mut out = Vec::new();
            out.extend_from_slice(&[0u8; 18]);
            out.extend_from_slice(b"20260619142306");
            out.extend_from_slice(&9u32.to_le_bytes());
            for direction in 0..2u8 {
                if direction > 0 {
                    out.extend_from_slice(&[0x0a, 0x00]);
                }
                out.extend_from_slice(&[0u8; 8]);
                for _ in 0..15 {
                    for _group in 0..2 {
                        for seg in 0..5 {
                            out.extend_from_slice(&(seg as f64 * 204.8).to_le_bytes());
                            out.extend_from_slice(&((seg as f64 + 1.0) * 204.8).to_le_bytes());
                            for _ in 0..6 {
                                out.extend_from_slice(&0.0f64.to_le_bytes());
                            }
                        }
                    }
                    for _ in 0..8 {
                        out.extend_from_slice(&0.0f64.to_le_bytes());
                    }
                }
            }
            out.extend_from_slice(&[0x0a, 0x00]);
            out.extend_from_slice(&[0u8; 8]);
            for _ in 0..40 {
                out.extend_from_slice(&0.0f64.to_le_bytes());
            }
            MetroModel::parse(&out).unwrap()
        }
        let options = PipelineOptions { laser: LaserPlanesChoice::Online, laser_metro: Some(tiny_metro()), laser_pairing: Some(PairingMode::Metro), ..Default::default() };
        let depth = laser_depth(Pattern::Cross, &options.laser, &options);
        assert!(depth.metro().is_some());
        assert_eq!(depth.pairing_mode(), PairingMode::Metro);
        // Without options nothing changes: the planes, as before.
        let depth = laser_depth(Pattern::Cross, &LaserPlanesChoice::Online, &PipelineOptions::default());
        assert_eq!(depth.pairing_mode(), PairingMode::Planes);
    }
}

#[cfg(test)]
mod pose_smoothing_tests {
    use super::*;
    use glam::Vec3;

    /// Deterministic noise, 0.577*sigma per axis.
    struct Lcg(u64);

    impl Lcg {
        fn next(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((self.0 >> 33) as f32 / (1u64 << 31) as f32) * 2.0 - 1.0
        }

        fn gauss(&mut self, sigma: f32) -> f32 {
            (0..4).map(|_| self.next()).sum::<f32>() / 2.0 * sigma
        }
    }

    type Truth = std::sync::Arc<dyn Fn(u64) -> Transform + Send + Sync>;

    fn truth(i: u64) -> Transform {
        Transform::from_translation(Vec3::new(i as f32 * 0.15, 0.0, 0.0))
    }

    /// A dense-enough laser stand-in: a 12 mm line on the world plane z = 0, in the sensor frame
    /// of the frame's truth pose.
    struct PlaneLines {
        truth: Truth,
    }

    impl DepthSource for PlaneLines {
        fn name(&self) -> &'static str {
            "plane lines"
        }

        fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
            let t = (self.truth)(frame.frame_index);
            let mut cloud = PointCloud::new();
            let mut x = -6.0f32;
            while x <= 6.0 {
                let w = Vec3::new(x, 0.0, 0.0);
                let p = t.inverse().transform_point3(w);
                cloud.push(Point3D::new(p.to_array()).with_normal((t.inverse().rotation * Vec3::Z).to_array()));
                x += 0.1;
            }
            Some(FrameGeometry { cloud, depth: None })
        }

        fn pose_led(&self) -> bool {
            true
        }
    }

    /// Fixed hints with white pose noise, like a marker constellation of six markers.
    struct NoisyMarkers {
        truth: Truth,
        rng: Lcg,
        sigma_mm: f32,
        /// Poses handed out, for the comparison with the pipeline's pose chain.
        handed: std::sync::Arc<std::sync::Mutex<Vec<Transform>>>,
    }

    impl PoseEstimator for NoisyMarkers {
        fn name(&self) -> &'static str {
            "noisy markers"
        }

        fn estimate(&mut self, frame: &SensorFrame, _geometry: &FrameGeometry, _last: &Transform) -> Option<PoseHint> {
            let t = (self.truth)(frame.frame_index);
            let p = t.translation + Vec3::new(self.rng.gauss(self.sigma_mm), self.rng.gauss(self.sigma_mm), self.rng.gauss(self.sigma_mm));
            let pose = Transform::from_translation(p);
            self.handed.lock().unwrap().push(pose);
            Some(PoseHint { pose, kind: HintKind::Fixed })
        }

        fn pose_quality(&self) -> Option<PoseQuality> {
            Some(PoseQuality { inliers: 6, rms_mm: 0.1 })
        }
    }

    fn rms(v: &[f32]) -> f32 {
        (v.iter().map(|x| x * x).sum::<f32>() / v.len() as f32).sqrt()
    }

    #[test]
    fn pose_led_frames_are_fused_at_smoothed_poses_and_the_pose_chain_stays_raw() {
        let frames = 40u64;
        let lag = 5;
        let truth: Truth = std::sync::Arc::new(truth);
        let handed = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let mut pipeline = PassPipeline {
            depth: Box::new(PlaneLines { truth: truth.clone() }),
            pose: Some(Box::new(NoisyMarkers { truth: truth.clone(), rng: Lcg(7), sigma_mm: 0.06, handed: handed.clone() })),
            color: None,
            exported_rgb_keyframes: 0,
            pose_lag: Some(PoseLag { smoother: PoseSmoother::new(lag), pending: Default::default(), last_device_ms: None }),
            smoothed: Vec::new(),
        };
        let mut tracker = Tracker::new();
        let mut raw_errors = Vec::new();
        let mut last_status = None;
        let mut smoothed: Vec<SmoothedPose> = Vec::new();
        for i in 0..frames {
            let frame = SensorFrame::new(i, i * 12);
            let status = pipeline.process(&frame, &mut tracker).expect("a pose-led frame always reports");
            raw_errors.push((status.current_pose.translation - truth(i).translation).length());
            last_status = Some(status);
            let now = pipeline.take_smoothed_poses();
            // A frame is fused only once `lag` newer poses exist: the lag itself. (The frame that
            // starts the world has nothing to smooth with and is fused at once.)
            assert!(
                now.iter().all(|e| e.window == 1 || e.frame_index + lag as u64 == i),
                "frame {i}: emitted {:?}",
                now.iter().map(|e| (e.frame_index, e.window)).collect::<Vec<_>>()
            );
            smoothed.extend(now);
        }
        // The pose chain (live view) follows the raw marker pose of every frame, not the fit.
        let handed = handed.lock().unwrap();
        assert_eq!(handed.len(), frames as usize);
        assert!((last_status.unwrap().current_pose.translation - handed.last().unwrap().translation).length() < 1e-5, "the pose chain is the raw pose");
        assert_eq!(smoothed.len(), (frames - lag as u64) as usize, "the last lag frames are still held");

        pipeline.finish(&mut tracker);
        smoothed.extend(pipeline.take_smoothed_poses());
        assert_eq!(smoothed.len(), frames as usize, "every held frame was fused at the pass end");
        let smoothed_errors: Vec<f32> = smoothed.iter().map(|e| (e.pose.translation - truth(e.frame_index).translation).length()).collect();
        let (r, s) = (rms(&raw_errors), rms(&smoothed_errors));
        assert!(s < 0.6 * r, "raw {r:.4} mm, smoothed {s:.4} mm");
        assert_eq!(smoothed[0].window, 1, "the frame that started the world is fused at its own pose");
        tracker.flush();
        assert_eq!(tracker.keyframes().len(), frames as usize, "every frame reached the model");
    }

    #[test]
    fn a_pause_ends_the_smoothing_segment() {
        // A paused capture leaves a device-time gap with no processed frames, and the scanner may
        // be somewhere else when it resumes. A fixed hint after a 3 s pause must start a new
        // segment (the same rule as a tracking gap), not be averaged with the poses before it.
        let lag = 5;
        let truth_gap: Truth = std::sync::Arc::new(|i: u64| {
            let base = i as f32 * 0.15;
            // 100 mm away after the pause.
            Transform::from_translation(Vec3::new(if i >= 20 { base + 100.0 } else { base }, 0.0, 0.0))
        });
        let handed = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let mut pipeline = PassPipeline {
            depth: Box::new(PlaneLines { truth: truth_gap.clone() }),
            pose: Some(Box::new(NoisyMarkers { truth: truth_gap.clone(), rng: Lcg(11), sigma_mm: 0.06, handed: handed.clone() })),
            color: None,
            exported_rgb_keyframes: 0,
            pose_lag: Some(PoseLag { smoother: PoseSmoother::new(lag), pending: Default::default(), last_device_ms: None }),
            smoothed: Vec::new(),
        };
        let mut tracker = Tracker::new();
        let mut smoothed: Vec<SmoothedPose> = Vec::new();
        for i in 0..30u64 {
            // 3 s of nothing between frames 19 and 20.
            let t = i * 12 + if i >= 20 { 3000 } else { 0 };
            let frame = SensorFrame::new(i, t);
            pipeline.process(&frame, &mut tracker).expect("status");
            smoothed.extend(pipeline.take_smoothed_poses());
        }
        pipeline.finish(&mut tracker);
        smoothed.extend(pipeline.take_smoothed_poses());
        assert_eq!(smoothed.len(), 30);
        let after = smoothed.iter().find(|e| e.frame_index == 20).expect("frame 20 was fused");
        let truth20 = (truth_gap)(20).translation;
        let err = (after.pose.translation - truth20).length();
        assert!(err < 1.0, "the first frame after the pause was smoothed across it: {err:.2} mm off");
        // Its window has no past side: the frames before the pause were flushed on their own.
        assert!(after.window <= lag + 1, "window {} after the pause", after.window);
    }
}
