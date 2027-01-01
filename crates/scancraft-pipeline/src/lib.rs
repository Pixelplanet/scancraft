//! Per-pass processing: sensor frame -> geometry (depth source) -> pose (tracking) -> fused model.
//!
//! A scan mode is a light source (which [`DepthSource`] turns frames into points) plus a tracking
//! mode (an optional [`PoseEstimator`] in front of the shared geometric [`Tracker`], which owns
//! keyframes, fusion, discard and re-location). See `docs/architecture/scan-sessions.md`.
//!
//! Adding a light source or tracking mode: implement the trait in its own crate/module and
//! return it from [`pipeline_for`].

pub mod color;
pub mod depth_timing;
pub mod dots;
pub mod hybrid;
pub mod parallel;
mod continued;
mod hold_return;
mod picture_turn;
mod picture_return;
mod place;
pub mod room_light;
pub mod still_background;
pub mod turntable;

pub use depth_timing::{marker_depth_defaults, DepthTiming, MarkerDepthChoice};
pub use parallel::{ParallelFrames, PreparedInput};
pub use still_background::{StillBackground, Verdict as StillBackgroundVerdict};

use scancraft_core::{BackProjection, DepthMap, EdgeFilter, Point3D, PointCloud, SensorFrame, Transform};
use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
use glam::Vec3;
pub use scancraft_slam::FrameFill;
use scancraft_slam::{HintKind, JointVerdict, PoseHint, Tracker, TrackingState, TrackingStatus};
pub use turntable::{RegionBase, TurntableConfig, TurntableFilter, TurntableRegion, TurntableState};

fn sample_point_distances(cloud: &PointCloud) -> Vec<f32> {
    let step = cloud.len().div_ceil(1024).max(1);
    cloud.points.chunks(step).map(|p| p[p.len() / 2].position[1]).collect()
}

/// What a depth source extracts from one frame, in the sensor frame (+X right, +Y forward, +Z up).
#[derive(Debug, Clone, Default)]
pub struct FrameGeometry {
    /// Points with normals facing the sensor. May be sparse (laser lines).
    pub cloud: PointCloud,
    /// The dense depth image the points came from, with intrinsics, if there is one. Enables the
    /// tracker's visibility check.
    pub depth: Option<DepthMap>,
    /// `depth` was already cut to the turntable capture volume by the source that made it, so
    /// consumers handed the same volume (colour features) must not mask it again.
    pub depth_cropped: bool,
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
    /// Laser lines paired with the scanner's factory model (`PairingMode::Metro`) and turned into
    /// points on the worker thread; only the depth source's bookkeeping is left to do.
    Paired(scancraft_laser::PairedFrame),
    /// Dense depth back-projected to a point cloud.
    Cloud(PointCloud),
    /// Host stereo produces both the registration cloud and the depth
    /// used by visibility checks, colour association and free-space carving. `None`: matched, and
    /// nothing lies in the depth window; the sequential stage must not match the frame again.
    Stereo(Option<FrameGeometry>),
    /// As `Stereo`, with what [`DepthSource::take_fill`] is made from.
    StereoFilled(Option<hybrid::HybridGeometry>),
}

/// What a [`PosePreparer`] extracted from a frame.
pub enum PreparedPose {
    /// Marker dots found in both images and triangulated. The pose still needs the previous
    /// pose, so it is solved on the sequential stage.
    Markers(scancraft_markers::FrameDetection),
    /// Colour features found in the frame's colour picture (greyscale, corners, descriptors) —
    /// the picture-only part of the colour observation, found while the frame waits for the live
    /// AI mask. The pose still needs depth, mask and poses, so it is solved on the sequential
    /// stage; the features are used only when they were found with the detector settings the
    /// frame needs ([`scancraft_color::FrameFeatures::config`]).
    Colour(scancraft_color::FrameFeatures),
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

/// Cuts a depth image to the object (pixels off it become 0), `None` if it cannot be cut
/// ([`PassPipeline::process_object`]).
pub type ObjectCut<'a> = &'a dyn Fn(&DepthMap) -> Option<DepthMap>;

/// Which points (sensor frame) of the frame just processed to keep.
pub type PointFilter = Box<dyn Fn(Vec3) -> bool + Send + Sync>;

/// `fill` without the points that `keep` refuses.
pub(crate) fn filtered(fill: FrameFill, keep: PointFilter) -> FrameFill {
    Box::new(move || {
        let mut cloud = fill();
        cloud.points.retain(|p| keep(Vec3::from(p.position)));
        cloud
    })
}

/// Turns sensor frames into geometry: on-device depth, host stereo, laser-line triangulation.
pub trait DepthSource: Send {
    fn name(&self) -> &'static str;
    /// `None` if the frame yields no usable geometry.
    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry>;
    /// Ends the pass: sources that keep state between passes write it here (laser lines keep the
    /// marker-verified pairings; a replay of a pass never writes anything).
    fn finish(&mut self) {}
    /// Request uncropped range telemetry from a source that crops its inputs.
    fn sample_uncropped_distances(&mut self) {}
    fn take_uncropped_distances(&mut self) -> Option<Vec<f32>> {
        None
    }
    /// The still-background notice ([`PipelineOptions::still_background`]) judges depth before
    /// any crop. A source that computes depth on the host (Hybrid HD) keeps its last image when
    /// asked; Full-field HD reads `SensorFrame::depth` instead and needs nothing.
    fn keep_uncropped_depth(&mut self, _keep: bool) {}
    /// The depth image of the last frame before any crop, when [`Self::keep_uncropped_depth`] was
    /// asked for it.
    fn uncropped_depth(&self) -> Option<&DepthMap> {
        None
    }
    /// The still-background notice released the pass and nothing was kept: the crop region was
    /// found around the wrong scene (the still background while the part stood outside the depth
    /// range) and would cut the part that came back into range away. Search it anew from the next
    /// frames. Sources without a region ignore this.
    fn restart_region_search(&mut self) {}
    /// Surface of the frame just processed that is fused with it but takes no part in finding its
    /// pose, nor in the visibility check: measured less well than the rest (Hybrid HD: dark paint
    /// too faint for its fringes). Asked right after the frame's geometry, with the same frame, and only
    /// where the frame may keep it; the work is left to whoever calls it. `None` by default.
    fn take_fill(&mut self, _frame: &SensorFrame) -> Option<FrameFill> {
        None
    }
    /// The object alone, from the `geometry` of the `frame` just processed: its cloud with the cut
    /// depth image, and the whole depth image they were cut from. `None`: nothing of the object is
    /// there, or this source has no depth image to cut ([`Self::cuts_objects`]).
    fn object_geometry(&mut self, _frame: &SensorFrame, _geometry: FrameGeometry, _cut: ObjectCut) -> Option<(FrameGeometry, DepthMap)> {
        None
    }
    /// Whether [`object_geometry`](Self::object_geometry) works for frames of this source.
    fn cuts_objects(&self) -> bool {
        false
    }
    /// True if the sensor stays still while the object moves (turntable capture). The pipeline
    /// then gives the tracker no IMU motion prior: the IMU measures the scanner, not the object.
    fn sensor_static(&self) -> bool {
        false
    }
    fn turntable_state(&self) -> Option<TurntableState> {
        None
    }
    /// Tests only: force a turntable source onto its no-support path from the first frame,
    /// optionally arming the distant-layer split at `hybrid_split_near_mm`. Ignored by other
    /// sources.
    #[doc(hidden)]
    fn force_turntable_no_support(&mut self, _hybrid_split_near_mm: Option<f32>) {}
    /// Count of frames using a registration subset for replay diagnostics.
    fn registration_subsets(&self) -> usize { 0 }
    /// Optionally restrict registration only, returning the original cloud for fusion.
    /// A depth gap alone cannot identify which surfaces belong to the part.
    fn registration_view(&mut self, _geometry: &mut FrameGeometry) -> Option<PointCloud> {
        None
    }
    /// Turntable capture: the capture volume, once it was found (for the capture record).
    fn turntable_region(&self) -> Option<TurntableRegion> {
        None
    }
    /// Turntable capture: the capture volume in the pass's (tracker's) frame, once anchored.
    /// Saved with the pass so a continued session knows the pass's own platter.
    fn turntable_object_region(&self) -> Option<TurntableRegion> {
        None
    }
    /// Continue Pass: called when the tracker begins locating in an existing model, so a
    /// turntable filter can use the pass's own platter (known or measured from stored views).
    fn prepare_locating(&mut self, _tracker: &Tracker) {}
    /// Continue Pass: called after each frame that is still locating, so a turntable filter can
    /// try its second platter candidate if the first does not place frames.
    fn note_locating_frame(&mut self, _has_candidate: bool, _sweep_frames: usize) {}
    /// Continue Pass: called once locating locks at `pose` (pass frame <- sensor frame), so a
    /// turntable filter can adopt the pass's own platter right away when it matches the scene.
    fn note_located(&mut self, _pose: Transform) {}
    /// Turntable capture with a held scanner: how far the sensor has moved since the capture
    /// volume was found (sensor_then <- sensor_now, from the static table's markers), so the
    /// volume stays on the turntable. Ignored by other sources.
    fn set_sensor_motion(&mut self, _motion: Option<Transform>) {}
    /// The pose the next frame is expected at (tracker world <- sensor, the constant-velocity
    /// guess registration starts from), given before [`process`](Self::process) so a source that
    /// selects its own volume (turntable) can crop in the object frame even with a moving
    /// scanner. `None` while the tracker is locating in an existing model: its pose is not yet
    /// in that model's frame, so no predicted crop is trusted then.
    fn set_predicted_pose(&mut self, _pose: Option<Transform>) {}
    /// How many frames the tracker has been lost for (0 while tracking), given before
    /// [`process`](Self::process) with the predicted pose. A source that crops at the
    /// predicted pose widens or drops the crop while lost, so re-location still sees the
    /// object. Ignored by other sources.
    fn set_tracker_lost(&mut self, _lost_frames: usize) {}
    /// The tracker re-located on the previous frame and this frame must confirm it
    /// (`Tracker::has_unconfirmed`): a cropping source uses the (re-located) predicted pose
    /// as-is so the confirming frame can align against the model. Ignored by other sources.
    fn set_tracker_unconfirmed(&mut self, _unconfirmed: bool) {}
    /// The current geometry used the tighter turntable recovery crop. Register
    /// it for motion only, even when the pose is accepted.
    fn turntable_recovery_only(&self) -> bool {
        false
    }
    /// Previously observed surface made eligible by turntable radius growth.
    fn append_turntable_backfill(&self, _cloud: &mut PointCloud) {}
    /// The frame carrying the pending growth surface became a keyframe.
    fn commit_turntable_backfill(&mut self) {}
    /// Turntable capture: the capture volume in the tracker (object) frame plus the predicted
    /// pose for this frame, so a pose estimator can keep only features on the object. `None`
    /// before the volume is found, while locating, and for other sources.
    fn turntable_object_volume(&self) -> Option<(TurntableRegion, Transform)> {
        None
    }
    /// Deferred stripes must pass either the fixed object crop or the
    /// sensor-motion-compensated volume before registration.
    fn needs_line_crop(&self) -> bool { false }
    fn observe_line_support(&mut self, _markers: &scancraft_markers::MarkerTracker) {}
    /// Turntable capture with markers: whether the markers that turn with the object agree with
    /// the capture volume. If the marker tracker refused it (its plane carries none of them), a
    /// volume they do agree with replaces it. `pose`: this frame's, fixed by the markers.
    fn review_region(&mut self, _markers: &scancraft_markers::MarkerTracker, _pose: Transform) {}
    fn crop_unplaced_lines(&self, _cloud: &PointCloud) -> PointCloud { PointCloud::new() }
    /// Marker-led laser passes wait for this frame's marker fit before cutting the lines.
    fn crop_lines(&mut self, _cloud: &mut PointCloud, _markers: &scancraft_markers::MarkerTracker, _pose: Transform) {}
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
    /// What lies above the plane of the turntable region ([`turntable::RegionBase`]). The rest is left out
    /// of a cloud that has to find its own pose: a round disc looks the same at every angle, and a fit
    /// slides around on it. `None`: there is no such plane.
    fn above_base(&self) -> Option<PointFilter> {
        None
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
    /// The depth over the last frames is thin while the IR image is bright: room light drowns
    /// the projected pattern (Full-field HD, [`room_light`]).
    fn room_light(&self) -> bool {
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
    /// Stored planes only ([`scancraft_laser::PLANES_ENV`], else the per-scanner cache): without
    /// them the frames give no line points, nothing is calibrated from all pairings and nothing
    /// is written to the cache. Live, a dot-tracked pass (Feature / Color on the lines + dots
    /// stream) uses this — its planes come from a Marker pass, which calibrates them from
    /// markers (review F1, 2026-12-27).
    StoredOnly,
    /// No planes at all and the cache is not read either: a replay of a dot-tracked session that
    /// had no stored planes (live fused no lines), never the cache of the computer replaying.
    NoPlanes,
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
    /// A marker of the static table under a turntable: recognised and kept out of the object's
    /// pose (turntable passes).
    Fixed,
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
    /// Turntable passes with marker tracking: the turntable's and the table's markers.
    pub sets: Option<MarkerSets>,
    /// Handheld marker passes: the markers moved as two rigid groups in several recent frames
    /// (a turntable turning while Motion is Handheld).
    pub two_groups: bool,
}

/// What a turntable pass's marker tracker made of the markers in view
/// ([`scancraft_markers::split`]).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MarkerSets {
    /// Markers of this frame that carried the object's pose (on the turntable).
    pub turntable: usize,
    /// Markers of this frame recognised as the static table's.
    pub table: usize,
    /// Table markers known so far.
    pub table_known: usize,
    /// The table markers say the scanner has moved since the start.
    pub scanner_moved: bool,
    /// Waiting for the turntable to be found before the markers are used.
    pub waiting_for_region: bool,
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
            } else if d.fixed {
                OverlayKind::Fixed
            } else if d.triangulated {
                OverlayKind::Triangulated
            } else {
                OverlayKind::Detected
            },
        })
        .collect();
    let map = tracker.map();
    let map = map.lock().map(|m| m.markers.iter().map(|mm| (mm.position, state.matched_map.contains(&mm.id))).collect()).unwrap_or_default();
    let report = tracker.report();
    let sets = report.split.map(|r| MarkerSets {
        turntable: state.tracking(),
        table: r.static_markers,
        table_known: r.scene_size,
        scanner_moved: r.scanner_moved,
        waiting_for_region: r.waiting_for_region,
    });
    ImageOverlay { width: state.image_size.0, height: state.image_size.1, points, map, stale: state.stale, sets, two_groups: report.two_sets }
}

/// Estimates the sensor pose from something other than geometry (markers, colour features).
pub trait PoseEstimator: Send {
    fn name(&self) -> &'static str;
    /// `last_pose` is the tracker's latest accepted pose (world <- sensor).
    fn estimate(&mut self, frame: &SensorFrame, geometry: &FrameGeometry, last_pose: &Transform) -> Option<PoseHint>;
    /// The tracker's verdict on the frame last passed to `estimate` (e.g. to keep it as a
    /// reference once its pose is final).
    fn observe(&mut self, _frame: &SensorFrame, _status: &TrackingStatus) {}
    /// Reports a pose followed for turntable recovery without accepting it as a
    /// colour reference. Estimators with other pose sources can still use the verdict.
    fn observe_recovery(&mut self, frame: &SensorFrame, status: &TrackingStatus) {
        self.observe(frame, status);
    }
    /// True if the frame adds nothing for this estimator and should be skipped entirely (e.g. a
    /// repeated IR pair in marker tracking). Skipped frames are neither registered nor fused.
    fn repeats_previous(&self, _frame: &SensorFrame) -> bool {
        false
    }
    /// [`repeats_previous`](Self::repeats_previous) for a frame the preparer ran on: what it
    /// found may already say so (the marker tracker's preparer fingerprints the IR pair, which
    /// costs ~1 ms on a laser pair and is done on the worker thread, not here).
    fn repeats_previous_prepared(&self, frame: &SensorFrame, _prepared: Option<&PreparedPose>) -> bool {
        self.repeats_previous(frame)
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
    /// Keep the picture search's view of the frame just stored as `keyframe`: before observe
    /// consumes its measured corners.
    fn keep_picture(&mut self, _frame: &SensorFrame, _keyframe: u64, _tracker: &mut Tracker) {}
    /// Reset the local map. True if the current observation can seed it.
    fn restart_at_picture(&mut self) -> bool { false }
    fn picture_return(&mut self) -> Option<&mut picture_return::PictureReturn> { None }
    /// In-pass search and whether the surface must carry the next step on its own.
    /// A Feature pass still locates a continued session by shape.
    fn lost_picture_return(&mut self) -> Option<(&mut picture_return::PictureReturn, bool)> { None }

    /// True if this estimator's strong poses come from colour features (which can
    /// lock onto the static background): turntable capture gates such fixed poses
    /// on the tracker's visibility conflict before fusion (review L10, run 2).
    fn is_colour(&self) -> bool {
        false
    }
    fn set_locating_for_colour(&mut self, _locating: bool) {}
    fn shape_only(&self) -> bool { false }
    /// Whether a frame placed by shape alone is one of a pass that finds its place by shape too
    /// (Feature), with all the checks of that search. A Color pass looks for its place its own way.
    fn locates_by_shape(&self) -> bool { false }

    /// Whether two agreeing pictures may bring the joint fit back
    /// ([`Tracker::set_joint_return`]).
    fn joint_return(&self) -> bool { false }
    /// A frame placed by shape alone must be held by its own surface
    /// ([`Tracker::set_shape_must_hold`]).
    fn shape_must_hold(&self) -> bool { false }
    fn joint_enabled(&self, _turntable: bool) -> bool { false }
    fn joint_in_volume(&self) -> bool { false }

    /// The frame's colour matches for the joint fit (stage S3): `Some` when the last estimate
    /// handed over matches (with or without a pose). Default: none.
    fn colour_constraints(&self) -> Option<scancraft_slam::ColourConstraints> {
        None
    }
    /// Before [`observe`](Self::observe): whether the joint colour + geometry fit's evidence
    /// decided this frame's pose (`None`: the joint fit was not armed).
    fn set_joint_decided(&mut self, _decided: Option<bool>) {}
    /// Before [`observe`](Self::observe): the surface of a frame the joint fit decided or its shape
    /// held ([`Tracker::decided_surface`]; empty otherwise).
    fn set_decided_surface(&mut self, _surface: &[(glam::Vec3, glam::Vec3)]) {}
    /// Markers found in the frame last passed to `estimate`: centre in the rectified left image
    /// and depth (empty for estimators without markers).
    fn marker_hints(&self) -> Vec<scancraft_laser::MarkerHint> {
        Vec::new()
    }
    fn marker_tracker_mut(&mut self) -> Option<&mut scancraft_markers::MarkerTracker> {
        None
    }
    /// The marker tracker behind this estimator, if it is one (Marker / Global Marker tracking).
    fn marker_tracker(&self) -> Option<&scancraft_markers::MarkerTracker> {
        None
    }
    /// The tracker the poses go to, as it is before the frame at hand.
    fn set_outer(&mut self, _tracker: &Tracker) {}
    /// The tracker must first find its place in a model it holds or was seeded with
    /// (`Tracker::is_locating`; [`PassPipeline::start_locating`]). Returns whether this
    /// estimator's poses are in the tracker's frame from now on, so a fixed one may serve as the
    /// lock. The default (colour features) keeps no model across frames before the tracker
    /// accepts one, so it says yes. An estimator that says no sees no frame until the tracker
    /// has located itself, then [`restart`](Self::restart) is called.
    fn locate_in(&mut self, _tracker: &Tracker) -> bool {
        true
    }
    /// The frames this estimator places the scanner by, if they are its own and not the pass's:
    /// kept with the pass, a later capture finds its place on them ([`locate_in`](Self::locate_in)).
    fn place_frames(&mut self) -> Option<Vec<scancraft_slam::PlaceFrame>> {
        None
    }
    /// The tracker located itself without this estimator: drop whatever was built in a frame of
    /// its own and start over in the tracker's frame.
    fn restart(&mut self) {}
    /// The pass starts over on a new model: nothing seen before belongs to it.
    fn start_over(&mut self) {
        self.restart();
    }
    /// Called before each estimate: frames may have been discarded or restored since the last.
    fn follow_frames(&mut self, _tracker: &Tracker) {}
    /// Forgets what this estimator placed at sensor `first_frame_index` and later. Estimators
    /// without frame-tagged state start over; colour tracking overrides this to keep its earlier
    /// views and pass-level state.
    fn forget_from(&mut self, _first_frame_index: u64) {
        self.restart();
    }
    /// The still-background notice says the poses follow the part again: what the pictures show
    /// now can be trusted.
    fn poses_proven(&mut self) {}
    /// Whether a partial take-back left nothing to know the part's turn by.
    fn lost_its_map(&self) -> bool {
        false
    }
    /// While the tracker locates and [`locate_in`](Self::locate_in) said yes: only this
    /// estimator's fixed pose may place the scanner (markers), frames without one wait.
    fn leads_locating(&self) -> bool {
        false
    }
    /// Turntable capture: the capture volume the depth found (sensor frame of the first frames),
    /// given before every frame. The marker tracker tells the turntable's markers from the
    /// table's by it ([`scancraft_markers::split`]).
    fn set_turntable_region(&mut self, _region: Option<&TurntableRegion>) {}
    /// The frame's geometry holds only the object to follow ([`PassPipeline::process_object`]):
    /// image features off it must have no say.
    fn set_object_only(&mut self, _on: bool) {}
    /// [`Tracker::set_known_print`] for the frame last passed to `estimate`.
    fn known_print(&self) -> Option<scancraft_slam::KnownPrint> {
        None
    }
    /// Turntable capture: the capture volume in the tracker (object) frame plus this frame's
    /// predicted pose, given before [`estimate`](Self::estimate) so the estimator can restrict
    /// its features to the object (colour features, the dot pattern). The default ignores it.
    fn set_turntable_volume(&mut self, _volume: Option<(TurntableRegion, Transform)>) {}
    /// Colour estimator counters (estimates produced / handed over / withheld), for tests
    /// that assert colour actually carried a pass. `None` for other estimators.
    fn colour_stats(&self) -> Option<color::ColourEstimatorStats> {
        None
    }
    /// Tests only: the colour tracker's config, when this estimator runs colour tracking (the
    /// dot pattern delegates to its inner estimator). Used to assert the colour-geometry
    /// options never reach an estimator they must not act on.
    #[doc(hidden)]
    fn colour_tracker_config(&self) -> Option<scancraft_color::ColorTrackerConfig> {
        None
    }
    /// Tests only: the colour tracker's accept counters (S0/S1 diagnostics).
    #[doc(hidden)]
    fn colour_counters(&self) -> Option<scancraft_color::ColorTrackCounters> {
        None
    }
    /// Hybrid Color without a platter, trusted shape or depth-backed colour anchor.
    fn weak_turntable_print(&self) -> bool { false }

    /// Does a depth-backed colour proposal agree with the accepted pose?
    fn print_anchor(&self, _pose: &Transform) -> bool { false }

    /// A platter observed by the current estimator.
    fn has_platter(&self) -> bool { false }

    /// What the colour estimator did with the last frame (proposal, withheld, support, the
    /// accept event), for the replay's colour_diag.csv and tests (S0 diagnostics). `None`
    /// for other estimators and for frames without a colour image.
    fn colour_record(&self) -> Option<color::ColourFrameRecord> {
        None
    }
    /// Turntable capture: sensor_then <- sensor_now measured by markers on the static table
    /// (`None` if this estimator does not see them).
    fn scene_motion(&self) -> Option<Transform> {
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

    fn observe(&mut self, _frame: &SensorFrame, status: &TrackingStatus) {
        self.note_model((status.state != TrackingState::Idle).then_some(status.state != TrackingState::Lost));
    }

    /// Repeated IR pairs carry no marker information; registering them by geometry alone fails
    /// on the dark, sparse surfaces typical around markers and made the state flicker
    /// Tracking/Lost on every other frame (replay of a real scan, 2026-11-01).
    fn repeats_previous(&self, frame: &SensorFrame) -> bool {
        self.is_repeated_ir(frame)
    }

    fn repeats_previous_prepared(&self, frame: &SensorFrame, prepared: Option<&PreparedPose>) -> bool {
        match prepared {
            Some(PreparedPose::Markers(detection)) => self.is_repeated_fingerprint(detection.fingerprint),
            // A colour result never reaches the marker estimator (its own preparer makes the
            // prepared pose); ignore it like no prepared pose at all.
            Some(PreparedPose::Colour(_)) | None => self.is_repeated_ir(frame),
        }
    }

    fn overlay(&self) -> Option<ImageOverlay> {
        Some(marker_overlay(self))
    }

    fn marker_hints(&self) -> Vec<scancraft_laser::MarkerHint> {
        // Sensor frame: +Y forward = optical z.
        self.last_markers().iter().map(|m| scancraft_laser::MarkerHint { u: m.left.x, v: m.left.y, depth_mm: m.position.y }).collect()
    }

    fn marker_tracker_mut(&mut self) -> Option<&mut scancraft_markers::MarkerTracker> {
        Some(self)
    }

    fn marker_tracker(&self) -> Option<&scancraft_markers::MarkerTracker> {
        Some(self)
    }

    fn set_turntable_region(&mut self, region: Option<&TurntableRegion>) {
        scancraft_markers::MarkerTracker::set_turntable_region(
            self,
            region.map(|r| scancraft_markers::CarrierRegion {
                normal: r.normal,
                offset: r.offset,
                center: r.center,
                radius_mm: r.radius_mm,
                height_mm: r.height_mm,
                plane_tol_mm: r.plane_margin_mm,
                base_mm: r.base.map_or(0.0, |b| b.depth_mm),
            }),
        );
    }

    fn scene_motion(&self) -> Option<Transform> {
        scancraft_markers::MarkerTracker::scene_motion(self)
    }

    /// A fixed map (Global Marker step 2) or a map seeded with the set-up's markers
    /// (`PipelineOptions::marker_seed`) is in the tracker's frame. A fresh growing map would be
    /// anchored at the tracker's last pose, which is stale while it locates.
    fn locate_in(&mut self, _tracker: &Tracker) -> bool {
        self.mode() == scancraft_markers::MapMode::Fixed || self.is_seeded()
    }

    fn restart(&mut self) {
        self.restart_map();
    }

    /// Marker passes find their place by the markers: a surface fit of the partial view a moved
    /// scanner has of the model locked 0.9 deg off on the simulator, where the markers located
    /// the next frame within the map's own accuracy.
    fn leads_locating(&self) -> bool {
        self.mode() == scancraft_markers::MapMode::Fixed || self.is_seeded()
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
            // As above: a colour result is not this estimator's, so estimate in place.
            Some(PreparedPose::Colour(_)) | None => scancraft_markers::MarkerTracker::estimate(self, frame, last_pose),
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
    /// Depth coverage and IR brightness of the last frames ([`DepthSource::room_light`]).
    pub light: room_light::RoomLight,
}

impl OnDeviceDepth {
    /// Depth range with the default flying-pixel filter.
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self { min_mm, max_mm, edge: Some(EdgeFilter::default()), light: room_light::RoomLight::default() }
    }
}

impl DepthSource for OnDeviceDepth {
    fn name(&self) -> &'static str {
        "on-device depth"
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        self.light.observe(frame);
        let depth = frame.depth.as_ref().filter(|d| d.intrinsics.is_some())?;
        let cloud = depth.to_point_cloud_with(&BackProjection { min_mm: self.min_mm, max_mm: self.max_mm, edge: self.edge });
        (!cloud.is_empty()).then(|| FrameGeometry { cloud, depth: Some(depth.clone()), depth_cropped: false })
    }

    fn room_light(&self) -> bool {
        self.light.too_bright()
    }

    fn splits_fusion(&self) -> bool {
        true
    }

    fn cloud_of_depth(&self, depth: &DepthMap) -> Option<PointCloud> {
        depth.intrinsics?;
        Some(depth.to_point_cloud_with(&BackProjection { min_mm: self.min_mm, max_mm: self.max_mm, edge: self.edge }))
    }

    fn cuts_objects(&self) -> bool {
        true
    }

    fn object_geometry(&mut self, _: &SensorFrame, geometry: FrameGeometry, cut: ObjectCut) -> Option<(FrameGeometry, DepthMap)> {
        let whole = geometry.depth?;
        let depth = cut(&whole)?;
        let cloud = self.cloud_of_depth(&depth)?;
        (!cloud.is_empty()).then(|| (FrameGeometry { cloud, depth: Some(depth), depth_cropped: false }, whole))
    }

    fn preparer(&self, _split_sides: bool) -> Option<Box<dyn GeometryPreparer>> {
        Some(Box::new(DepthPreparer { projection: BackProjection { min_mm: self.min_mm, max_mm: self.max_mm, edge: self.edge } }))
    }

    fn process_prepared(&mut self, frame: &SensorFrame, prepared: PreparedGeometry) -> Option<FrameGeometry> {
        let PreparedGeometry::Cloud(cloud) = prepared else { return self.process(frame) };
        self.light.observe(frame);
        let depth = frame.depth.as_ref().filter(|d| d.intrinsics.is_some())?;
        (!cloud.is_empty()).then(|| FrameGeometry { cloud, depth: Some(depth.clone()), depth_cropped: false })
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
        (!result.cloud.is_empty()).then_some(FrameGeometry { cloud: result.cloud, depth: None, depth_cropped: false })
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
        Some(Box::new(LaserPreparer { params: self.0.params, pattern: self.0.pattern(), split_sides, pairer: self.0.metro_pairer() }))
    }

    fn process_prepared(&mut self, frame: &SensorFrame, prepared: PreparedGeometry) -> Option<FrameGeometry> {
        let result = match prepared {
            PreparedGeometry::Lines(lines) => self.0.process_prepared(frame, lines)?,
            PreparedGeometry::Paired(paired) => self.0.process_paired(frame, paired)?,
            PreparedGeometry::Cloud(_) | PreparedGeometry::Stereo(_) | PreparedGeometry::StereoFilled(_) => return self.process(frame),
        };
        (!result.cloud.is_empty()).then_some(FrameGeometry { cloud: result.cloud, depth: None, depth_cropped: false })
    }
}

/// Laser-line extraction on the frame pool: both images (Steger + chain linking), stateless
/// (only the depth source's parameters and pattern are read).
struct LaserPreparer {
    params: scancraft_laser::LaserParams,
    pattern: scancraft_laser::Pattern,
    split_sides: bool,
    /// Pairing by the factory model, when that is the whole pairing ([`scancraft_laser::PairingMode::Metro`]):
    /// stateless, so it runs here too.
    pairer: Option<scancraft_laser::MetroPairer>,
}

impl GeometryPreparer for LaserPreparer {
    fn prepare(&self, frame: &SensorFrame) -> Option<PreparedGeometry> {
        let lines = if self.split_sides {
            scancraft_laser::extract_lines_split(frame, &self.params, self.pattern)
        } else {
            scancraft_laser::extract_lines(frame, &self.params, self.pattern)
        };
        let lines = lines?;
        Some(match &self.pairer {
            Some(pairer) if frame.ir.is_some() && pairer.applies_to(frame) => PreparedGeometry::Paired(pairer.pair(lines)),
            _ => PreparedGeometry::Lines(lines),
        })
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

struct StereoPrepare(scancraft_stereo::StereoDepthConfig);

impl GeometryPreparer for StereoPrepare {
    fn prepare(&self, frame: &SensorFrame) -> Option<PreparedGeometry> {
        // Reuse the large scratch buffers without sharing mutable matcher
        // state between workers. A different configuration starts fresh.
        thread_local! {
            static LOCAL: std::cell::RefCell<Option<StereoMatchDepth>> = const { std::cell::RefCell::new(None) };
        }
        LOCAL.with(|cell| {
            let mut slot = cell.borrow_mut();
            if slot.as_ref().is_none_or(|m| m.stereo.config != self.0) {
                *slot = Some(StereoMatchDepth { stereo: scancraft_stereo::StereoDepth::new(self.0.clone()) });
            }
            Some(PreparedGeometry::Stereo(slot.as_mut()?.process(frame)))
        })
    }
}

impl DepthSource for StereoMatchDepth {
    fn name(&self) -> &'static str {
        "stereo matching"
    }

    fn preparer(&self, _: bool) -> Option<Box<dyn crate::GeometryPreparer>> {
        Some(Box::new(StereoPrepare(self.stereo.config.clone())))
    }

    fn process_prepared(&mut self, frame: &SensorFrame, work: crate::PreparedGeometry) -> Option<FrameGeometry> {
        match work {
            crate::PreparedGeometry::Stereo(geometry) => geometry,
            _ => self.process(frame),
        }
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let depth = self.stereo.compute(frame.ir.as_ref()?)?;
        let cloud = depth.to_point_cloud(self.stereo.config.min_mm, self.stereo.config.max_mm);
        (!cloud.is_empty()).then(|| FrameGeometry { cloud, depth: Some(depth), depth_cropped: false })
    }
}

/// [`Tracker::set_beside_object`] from the object's area on the frame's colour picture.
fn beside_object(area: &std::sync::Arc<scancraft_color::ObjectArea>, camera: &scancraft_core::ColorCamera) -> Option<scancraft_slam::BesideObject> {
    let (w, h) = (area.width as usize, area.height as usize);
    if w == 0 || h == 0 {
        return None;
    }
    let camera = camera.scaled(area.width, area.height);
    let area = std::sync::Arc::clone(area);
    // (Asked for only after a loss.)
    let away = std::sync::OnceLock::new();
    Some(std::sync::Arc::new(move |p| {
        let away = away.get_or_init(|| pixels_away(&area.unpack(), w, h));
        let Some((px, z)) = camera.project_sensor(p) else { return 0.0 };
        let (x, y) = (px.x.round(), px.y.round());
        if x < 0.0 || y < 0.0 || x >= w as f32 || y >= h as f32 {
            return 0.0;
        }
        away[y as usize * w + x as usize] * z / camera.intrinsics.fx
    }))
}

/// How many pixels each pixel is away from the nearest one inside (steps to the side and across).
fn pixels_away(inside: &[bool], w: usize, h: usize) -> Vec<f32> {
    let mut d: Vec<f32> = inside.iter().map(|i| if *i { 0.0 } else { f32::MAX }).collect();
    let across = std::f32::consts::SQRT_2;
    let mut pass = |order: &mut dyn Iterator<Item = usize>, sign: i64| {
        for i in order {
            let (x, y) = ((i % w) as i64, (i / w) as i64);
            for (dx, dy, step) in [(-1, 0, 1.0), (0, -1, 1.0), (-1, -1, across), (1, -1, across)] {
                let (x, y) = (x + sign * dx, y + sign * dy);
                if x >= 0 && y >= 0 && x < w as i64 && y < h as i64 {
                    d[i] = d[i].min(d[y as usize * w + x as usize] + step);
                }
            }
        }
    };
    pass(&mut (0..w * h), 1);
    pass(&mut (0..w * h).rev(), -1);
    d
}

pub struct PassPipeline {
    /// Time spent estimating a colour pose for this frame, in milliseconds.
    pub color_estimate_ms: Option<f32>,
    pub depth: Box<dyn DepthSource>,
    pub pose: Option<Box<dyn PoseEstimator>>,
    /// Colour recording (colour passes and Color tracking): RGB keyframes + vertex colours.
    pub color: Option<scancraft_color::ColorRecorder>,
    exported_rgb_keyframes: usize,
    auto: Option<Box<AutoMotion>>,
    /// The tracker is locating ([`start_locating`](Self::start_locating)) and the pose estimator's
    /// poses are not in its frame: the estimator sees no frame until the tracker has located
    /// itself by its own geometry, then it starts over ([`PoseEstimator::restart`]).
    withhold_pose: bool,
    /// The tracker is locating and the pose estimator places it ([`PoseEstimator::leads_locating`]):
    /// frames without a fixed pose wait (nothing is aligned by geometry until it comes).
    pose_leads: bool,
    /// The pictures a later capture finds its place on ([`PipelineOptions::dot_place`]).
    places: Option<Box<place::Places>>,
    /// [`PipelineOptions::leave_out_still`].
    leave_out_still: bool,
    /// Marker-placed dense depth: when each depth image was measured ([`depth_timing`]).
    timing: Option<DepthTiming>,
    /// Marker-placed dense depth: the tracker's fusion rules, handed over before the first frame.
    dense_marker: Option<scancraft_slam::DenseMarkerFusion>,
    /// Depth frames waiting for the next marker pose ([`depth_timing`]).
    pending: Vec<depth_timing::PendingDepth>,
    /// The last fixed marker pose and its time stamp, and the one before it.
    last_fixed: Option<(Transform, u64)>,
    previous_fixed: Option<(Transform, u64)>,
    /// Keyframes that waiting frames became when they were fused: (frame index, keyframe id)
    /// ([`take_deferred_keyframes`](Self::take_deferred_keyframes)).
    deferred_keyframes: Vec<(u64, u64)>,
    distance_samples_mm: Option<Vec<f32>>,
    /// The still-background notice ([`PipelineOptions::still_background`]), and whether the
    /// depth it judges comes from the frame itself (Full-field HD) rather than the source.
    still_background: Option<StillBackground>,
    still_background_frame_depth: bool,
    /// Keyframe ids the still-background notice discarded in the last frame (restorable); the
    /// worker takes them to tell the app ([`take_still_background_discarded`]).
    still_background_discarded: Vec<u64>,
    /// Set when nothing of the pass was left so the world frame started over and every colour
    /// keyframe taken so far is void; the worker takes it ([`take_still_background_rgb_voided`]).
    still_background_rgb_voided: bool,
    /// Full-field HD: `Alarm` with nothing kept already started the pass over, so the later
    /// `Release` does not emit a second redundant void.
    still_background_started_over_while_held: bool,
    /// Pictures taken at poses the notice took back while the pass keeps others: (time, frame index).
    still_background_pictures: Vec<(u64, u64)>,
    /// The poses follow something that stands still ([`StillBackground::follows_still`]) and ...
    follows: Option<Follows>,
}

/// What a pass does while its poses are not to be trusted (Hybrid HD, [`StillBackgroundVerdict::Behind`]).
#[derive(Default)]
struct Follows {
    proof: hold_return::Proof,
    next_support_check: u64,
    weak_print: bool,
    /// ... nothing of the pass was left, so it started over and fuses on trial: the frames (index,
    /// keyframe) of the new start, dropped as soon as the pictures contradict them. `None`: the pass keeps a
    /// model and is only followed in it, nothing is fused.
    trial: Option<Vec<(u64, u64)>>,
    /// Frames in a row the trial's tracker has been lost for.
    lost: u32,
}

/// A trial whose tracker is lost for this many frames starts over.
const TRIAL_LOST_FRAMES: u32 = 20;

struct AutoMotion {
    cancelled: Option<Box<dyn Fn() -> bool + Send>>,
    probe: scancraft_markers::tracker::MotionProbe,
    recorded_ms: Option<u64>,
    start: Option<usize>,
    config: TurntableConfig,
    seed: Option<scancraft_markers::MarkerMap>,
}

impl PassPipeline {
    /// Enables live range telemetry from triangulated samples (there is no depth image for laser lines).
    pub fn enable_distance_samples(&mut self) {
        self.distance_samples_mm = Some(Vec::new());
        self.depth.sample_uncropped_distances();
    }

    pub fn take_distance_samples(&mut self) -> Vec<f32> {
        self.distance_samples_mm.as_mut().map_or_else(Vec::new, std::mem::take)
    }

    /// Stop closes the live update receiver before the device drains its frames.
    /// Check it at the decision boundary, including in the markers-only path.
    pub fn cancel_auto_when(&mut self, cancelled: impl Fn() -> bool + Send + 'static) {
        if let Some(auto) = &mut self.auto {
            auto.cancelled = Some(Box::new(cancelled));
        }
    }

    /// Replay the same decision even when extra raw frames are being processed.
    pub fn replay_turntable_at(&mut self, device_ms: u64) {
        if let Some(auto) = &mut self.auto {
            auto.recorded_ms = Some(device_ms);
        }
    }

    /// Check before registration, so the deciding frame cannot add handheld points.
    /// The next fresh frame starts the ordinary turntable path.
    fn resolve_motion(&mut self, tracker: &mut Tracker, device_ms: u64) -> bool {
        let Some(auto) = self.auto.as_mut() else { return false };
        let Some(markers) = self.pose.as_mut().and_then(|p| p.marker_tracker_mut()) else { return false };
        let start = *auto.start.get_or_insert_with(|| tracker.keyframes().len());
        if !auto.recorded_ms.map_or_else(|| auto.probe.observe(markers), |ms| device_ms >= ms) {
            return false;
        }
        if auto.cancelled.as_ref().is_some_and(|stop| stop()) {
            self.auto = None;
            return false;
        }
        let auto = self.auto.take().unwrap();
        markers.restart_on_turntable(auto.seed);
        // Keep the calibrated source (including online laser planes). The wrapper
        // also accepts work already queued by the handheld frame preparer.
        let inner = std::mem::replace(&mut self.depth, Box::new(OnDeviceDepth::new(0.0, 0.0)));
        let mut filter = TurntableFilter::new(inner, auto.config);
        if filter.pose_led() {
            filter.defer_lines();
        }
        if self.distance_samples_mm.is_some() {
            filter.sample_uncropped_distances();
        }
        self.depth = Box::new(filter);
        self.pending.clear();
        self.deferred_keyframes.clear();
        self.last_fixed = None;
        self.previous_fixed = None;
        self.color = self.color.take().map(|c| c.empty_like());
        self.exported_rgb_keyframes = 0;
        tracker.rollback_capture(start);
        self.start_locating(tracker);
        true
    }

    /// Call once before the first frame when `tracker` must first find its place in a model it
    /// holds or was seeded with (`Tracker::is_locating`: Continue Pass, a replayed Same Position pass).
    /// The pose estimator is told ([`PoseEstimator::locate_in`]); one whose poses cannot be in the
    /// tracker's frame yet sees no frame until the tracker has located itself. Nothing to do for a
    /// tracker that is not locating.
    pub fn start_locating(&mut self, tracker: &Tracker) {
        if !tracker.is_locating() {
            return;
        }
        self.depth.prepare_locating(tracker);
        if let Some(p) = self.pose.as_mut() {
            self.withhold_pose = !p.locate_in(tracker);
            self.pose_leads = !self.withhold_pose && p.leads_locating();
            if self.withhold_pose {
                log::info!("pipeline: the {} pose estimator waits until the tracker has located itself", p.name());
            }
        }
    }

    /// Gets the picture search ready for a pass that is continued, before its first frame: what
    /// it compares is worked out for all the pass's views at once. Same inputs live, on replay
    /// and after a project reload.
    pub fn restore_colour_views(&mut self, tracker: &Tracker, pictures: &[scancraft_color::RgbKeyframe]) {
        if tracker.is_locating() {
            if let Some(r) = self.pose.as_mut().and_then(|p| p.picture_return()) {
                r.restore(tracker, pictures);
            } else if self.pose.as_mut().is_some_and(|p| p.lost_picture_return().is_some()) {
                // A Feature pass finds its place by shape; its pictures are for a later loss.
                crate::picture_return::prepare(tracker);
            }
        }
    }

    /// True while the pose estimator waits for the tracker to locate itself
    /// ([`start_locating`](Self::start_locating)).
    pub fn pose_withheld(&self) -> bool {
        self.withhold_pose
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
        self.run_with(frame, tracker, true, None, Some(prepared), false, None)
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

    /// Ends the pass: lets the depth source write what it keeps between passes (laser lines: the
    /// marker-verified pairings, [`scancraft_laser::LaserLineDepth::finish`]). Called when the
    /// frames stop, live; a replay uses `Given` / `Online` planes, which never write.
    pub fn finish(&mut self) {
        self.depth.finish();
    }

    /// Keyframe ids the still-background notice discarded in the last frame (restorable under
    /// Frames). The worker takes them to tell the app what was taken out and why.
    pub fn take_still_background_discarded(&mut self) -> Vec<u64> {
        std::mem::take(&mut self.still_background_discarded)
    }

    /// Colour pictures that go with the keyframes taken back last ((time, depth frame index)), when the
    /// pass keeps its others. The worker takes them out of its copies.
    pub fn take_still_background_pictures(&mut self) -> Vec<(u64, u64)> {
        std::mem::take(&mut self.still_background_pictures)
    }

    /// The pass starts over on a new model: the region search, the pose estimator and the colour recorder
    /// belong to the scene that ended.
    fn start_over(&mut self, tracker: &mut Tracker) {
        tracker.mark_world_start();
        if let Some((r, _)) = self.pose.as_mut().and_then(|p| p.lost_picture_return()) {
            *r = Default::default();
        }
        self.depth.restart_region_search();
        if let Some(p) = self.pose.as_mut() {
            p.start_over();
        }
        // The tracker's world frame starts over, so every colour keyframe taken so far belongs to the
        // ended frame: at its old pose it would be projected onto the new model on Stop, and the
        // selector's last view would skip the first colour frames of the new one. The worker is told to
        // clear the pass's copies.
        self.color = self.color.take().map(|c| c.empty_like());
        self.exported_rgb_keyframes = 0;
        self.still_background_rgb_voided = true;
    }

    /// Takes back what was fused at poses the notice does not believe; returns whether anything of the
    /// pass is left.
    fn take_back(&mut self, taken: Vec<(u64, u64)>, tracker: &mut Tracker) -> bool {
        if !taken.is_empty() {
            let flags: Vec<(u64, bool)> = taken.iter().map(|&(_, id)| (id, true)).collect();
            // Reported: what the notice turns from kept to discarded. A frame the user had
            // discarded before is not its doing.
            let kept_until_now: std::collections::HashSet<u64> = tracker.keyframes().iter().filter(|k| !k.discarded).map(|k| k.id).collect();
            tracker.set_discarded_many(&flags);
            self.still_background_discarded.extend(taken.iter().map(|&(_, id)| id).filter(|id| kept_until_now.contains(id)));
        }
        let kept = tracker.keyframes().iter().any(|k| !k.discarded);
        if let (true, Some(&(first, _)), Some(c)) = (kept, taken.first(), self.color.as_mut()) {
            if let Some((r, _)) = self.pose.as_mut().and_then(|p| p.lost_picture_return()) {
                r.waiting = None;
            }
            self.still_background_pictures.extend(c.forget_from(first));
            self.exported_rgb_keyframes = self.exported_rgb_keyframes.min(c.keyframes().len());
        }
        kept
    }

    /// Whether the still-background hold released with nothing kept in this frame, so the
    /// tracker's world frame started over: every colour keyframe taken so far belongs to the
    /// ended frame and is void ([`Pipeline::rgb_keyframes`] starts over too). The worker takes
    /// this to clear the pass's colour keyframes before the new ones arrive.
    pub fn take_still_background_rgb_voided(&mut self) -> bool {
        std::mem::take(&mut self.still_background_rgb_voided)
    }

    /// The capture is over: what a later one needs to find its place in this pass goes to the pass's
    /// tracker ([`PoseEstimator::place_frames`]). One that never found its place leaves it as it was.
    pub fn keep_place(&mut self, tracker: &mut Tracker) {
        for view in tracker.picture_views() {
            scancraft_color::picture_return::release(view);
        }
        if tracker.is_locating() {
            return;
        }
        if let Some(frames) = self.pose.as_mut().and_then(|p| p.place_frames()) {
            tracker.set_place_frames(frames);
        }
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
        self.run_with(frame, tracker, true, Some(fuse_depth), None, false, None)
    }

    /// Whether [`process_object`](Self::process_object) works in this pass.
    pub fn can_track_object(&self) -> bool {
        self.depth.cuts_objects() && self.pose.as_ref().is_none_or(|p| p.is_colour())
    }

    /// Tracks and fuses only the object `cut` leaves of the depth image: an object turned by hand
    /// in front of a scanner that stands still. The still surroundings would hold the pose, so they
    /// take no part in finding it. The tracker still sees them behind the object: a place where the
    /// scanner looks past the model at the background is a wrong one
    /// (`docs/reports/2026-12-26-hand-turned-ai-mask.md` section 5). Surface that is fused only
    /// otherwise ([`DepthSource::take_fill`]) is tracked on here too: what makes it slide is cut
    /// away. `None`: no geometry, or nothing of the object in view; the tracker does not hear of the
    /// frame. `area` is the object on the frame's colour picture. `fuse: false` only follows.
    /// `prepared` work of the frame pool does not know the object and is used as it is.
    pub fn process_object(
        &mut self,
        frame: &SensorFrame,
        prepared: Option<PreparedFrame>,
        cut: ObjectCut,
        area: Option<std::sync::Arc<scancraft_color::ObjectArea>>,
        fuse: bool,
        tracker: &mut Tracker,
    ) -> Option<TrackingStatus> {
        if !self.can_track_object() {
            return None;
        }
        let camera = frame.color.as_ref().and_then(|c| c.camera.as_ref());
        tracker.set_beside_object(area.as_ref().zip(camera).and_then(|(area, camera)| beside_object(area, camera)));
        self.show_object(area);
        let status = self.run_with(frame, tracker, fuse, None, prepared, false, Some(cut));
        self.show_object(None);
        tracker.set_beside_object(None);
        status
    }

    fn show_object(&mut self, area: Option<std::sync::Arc<scancraft_color::ObjectArea>>) {
        if let Some(c) = &mut self.color {
            c.set_object(area);
        }
    }

    fn run(&mut self, frame: &SensorFrame, tracker: &mut Tracker, fuse: bool) -> Option<TrackingStatus> {
        self.run_with(frame, tracker, fuse, None, None, false, None)
    }

    /// The coarse foreground appears too near. Let this very frame establish
    /// support before deciding whether to follow the pose without fusion.
    pub fn process_near(&mut self, frame: &SensorFrame, tracker: &mut Tracker, prepared: Option<PreparedFrame>, cut: Option<&DepthMap>) -> Option<TrackingStatus> {
        self.run_with(frame, tracker, true, cut, prepared, true, None)
    }

    #[allow(clippy::too_many_arguments)]
    fn run_with(
        &mut self,
        frame: &SensorFrame,
        tracker: &mut Tracker,
        fuse: bool,
        fuse_depth: Option<&DepthMap>,
        prepared: Option<PreparedFrame>,
        near: bool,
        object: Option<ObjectCut>,
    ) -> Option<TrackingStatus> {
        self.color_estimate_ms = None;
        let _run = scancraft_core::prof::span("pl.run");
        // The still-background notice holds the pass: while the moving surface has no depth in
        // range, nothing is registered or fused. Only the notice sees the frames, to release the
        // pass when the part comes back into range. (Hybrid HD is never held: `Follows`.)
        if self.still_background.as_ref().is_some_and(|sb| sb.held()) {
            let depth = if self.still_background_frame_depth { frame.depth.as_ref() } else { None };
            let sb = self.still_background.as_mut().unwrap();
            if sb.observe_frame(frame, tracker.current_pose, depth, false) != StillBackgroundVerdict::Release {
                let mut status = tracker.skip_frame_as_lost();
                status.state = TrackingState::Lost;
                status.out_of_range = Some(scancraft_slam::OutOfRange { distance_mm: sb.distance_mm(), follows_still: false, weak_print: false, colour_lost: false });
                return Some(status);
            }
            // Released: the moving surface has depth in range again. Where nothing was kept, the
            // crop region and the pose estimator were built around the wrong scene (the still
            // background) and would cut the part that came back away — start them over, so the
            // pass scans it. With keyframes kept, the region is still the right one and the
            // tracker re-localises in the kept model as before.
            let already_started_over = std::mem::take(&mut self.still_background_started_over_while_held);
            if !already_started_over && tracker.keyframes().iter().all(|k| k.discarded) {
                self.start_over(tracker);
                log::info!("pipeline: the still-background hold released with nothing kept; the region search and the colour recorder start over");
            }
        }
        // Poses that follow something still: a pass that keeps a model is followed in it, no more.
        let fuse = fuse && !self.follows.as_ref().is_some_and(|f| f.trial.is_none());
        if let Some(auto) = &mut self.auto {
            auto.start.get_or_insert_with(|| tracker.keyframes().len());
        }
        let prepared_pose = prepared.as_ref().and_then(|pf| pf.pose.as_ref());
        // Withheld while the tracker locates without the estimator (see `start_locating`).
        let withheld = self.withhold_pose && tracker.is_locating();
        if let Some(rules) = self.dense_marker.as_ref() {
            tracker.use_dense_marker_fusion(rules);
        }
        // Deferred placement (`depth_timing`): only for plain fused frames of a dense source.
        let defer = self.timing.is_some() && fuse && fuse_depth.is_none() && object.is_none() && !self.depth.pose_led();
        let repeat = !withheld && self.pose.as_ref().is_some_and(|p| p.repeats_previous_prepared(frame, prepared_pose));
        let keep_repeat = repeat && defer && !self.pending.is_empty() && self.timing.as_ref().is_some_and(|t| t.repeat_offset_ms.is_some());
        let update_imu = |tracker: &mut Tracker, depth: &dyn DepthSource| {
            // (The motion sensor is in the scanner: it knows nothing of an object that is turned.)
            if let Some(imu) = frame.imu.filter(|_| object.is_none() && !depth.sensor_static()) {
                tracker.update_imu(imu);
            }
        };
        if repeat && !keep_repeat {
            update_imu(tracker, self.depth.as_ref());
            return None;
        }
        let pose_led = self.depth.pose_led();
        // The turntable filter crops with the predicted pose (object frame); while the tracker
        // locates in an existing model that pose is not in the model's frame yet.
        self.depth.set_tracker_lost(tracker.lost_frames());
        self.depth.set_tracker_unconfirmed(tracker.has_unconfirmed());
        self.depth.set_predicted_pose(self.trusted_prediction(tracker));
        let mut prepared = prepared;
        let had_turntable_volume = self.depth.turntable_object_volume().is_some();
        let _s = scancraft_core::prof::span("pl.geometry");
        let geometry = match prepared.as_mut() {
            // The depth source's preparer ran; `None` means the frame carries nothing to track
            // (no IR pair / depth).
            Some(p) if p.geometry_prepared => p.geometry.take().and_then(|g| self.depth.process_prepared(frame, g)),
            _ => self.depth.process(frame),
        };
        // (An object's cut depth image has it already. It copies the frame's pictures: only where it can be used.)
        let fills = object.is_none() && fuse && fuse_depth.is_none() && !pose_led && geometry.is_some();
        let mut fill = (fills && tracker.next_keeps_fill()).then(|| self.depth.take_fill(frame)).flatten();
        drop(_s);
        if !had_turntable_volume && self.depth.turntable_object_volume().is_some() {
            tracker.reset_support_history();
        }
        // A Feature/Color turntable decides whether the scanner is static before registration.
        update_imu(tracker, self.depth.as_ref());
        if let Some(samples) = &mut self.distance_samples_mm {
            *samples = self.depth.take_uncropped_distances()
                .or_else(|| geometry.as_ref().map(|g| sample_point_distances(&g.cloud)))
                .unwrap_or_default();
        }
        let recovery_only = self.depth.turntable_recovery_only();
        if keep_repeat {
            if recovery_only {
                return None;
            }
            // A new depth image between two IR pairs: placed with the next marker pose too.
            if let (Some(g), Some((pose, ir_ms)), Some(offset)) =
                (geometry, self.last_fixed, self.timing.as_ref().and_then(|t| t.repeat_offset_ms))
            {
                self.pending.push(depth_timing::PendingDepth {
                    cloud: g.cloud,
                    depth: g.depth,
                    ir_pose: pose,
                    ir_ms,
                    previous: self.previous_fixed,
                    at_ms: frame.timestamp_ms as f64 + offset as f64,
                    fresh: false,
                    frame: frame.frame_index,
                });
            }
            return None;
        }
        let mut geometry = match geometry {
            Some(g) => g,
            // No points, but the estimator must still see the frame (`DepthSource::pose_led`).
            None if pose_led && self.pose.is_some() => FrameGeometry::default(),
            None => return None,
        };
        // The depth image before the cut, when only the object is tracked.
        let mut whole = None;
        if let Some(cut) = object {
            let (cut_geometry, uncut) = self.depth.object_geometry(frame, geometry, cut)?;
            geometry = cut_geometry;
            whole = Some(uncut);
        }
        let fuse = fuse && !(near && self.turntable_state() == Some(TurntableState::NoSupport));
        let full_cloud = self.depth.registration_view(&mut geometry);
        let _s = scancraft_core::prof::span("pl.pose");
        let region = self.depth.turntable_region();
        // Continue has no valid local map yet. An unfamiliar printed side
        // must wait. Without usable print send the frame through Feature's
        // sweep and PlaceChecks with neither a colour start nor colour mode.
        let pictures = self.pose.as_mut().filter(|_| tracker.is_locating()).and_then(|p| p.picture_return());
        let colour_continue = pictures.is_some();
        // The pictures may have been silent so long that the shape is asked as well.
        let shape_too = pictures.as_ref().is_some_and(|r| r.shape_too(frame.timestamp_ms));
        let locate_by_picture = pictures.is_some_and(|r| r.search.can_ask(frame.color.as_ref(), &r.views(tracker)));
        let by_picture_alone = locate_by_picture && !shape_too;
        let hint = self.pose.as_mut().filter(|_| !withheld && !colour_continue).and_then(|p| {
            p.set_turntable_region(region.as_ref());
            p.set_turntable_volume(self.depth.turntable_object_volume());
            p.set_object_only(object.is_some());
            p.set_locating_for_colour(tracker.is_locating());
            let pose_prepared = prepared.as_mut().and_then(|pf| pf.pose.take());
            let start = p.is_colour().then(std::time::Instant::now);
            p.set_outer(tracker);
            p.follow_frames(tracker);
            let result = p.estimate_prepared(frame, &geometry, &tracker.current_pose, pose_prepared);
            self.color_estimate_ms = start.map(|t| t.elapsed().as_secs_f32() * 1000.0);
            result
        });
        // A pass that keeps its pictures is placed again by them alone.
        let hint = match self.places.as_mut().filter(|p| p.has_before() && tracker.is_locating()) {
            Some(places) => places.find(frame, geometry.depth.as_ref()).map(|pose| PoseHint { pose, kind: HintKind::Prior }),
            None => hint,
        };
        if fuse && !withheld && self.resolve_motion(tracker, frame.timestamp_ms) {
            return None;
        }
        // A held scanner: the capture volume follows the table (for the next frame's depth).
        if let Some(p) = self.pose.as_ref() {
            self.depth.set_sensor_motion(p.scene_motion());
        }
        if let (Some(markers), Some(h)) = (self.pose.as_ref().and_then(|p| p.marker_tracker()), hint.filter(|h| h.kind == HintKind::Fixed)) {
            self.depth.review_region(markers, h.pose);
        }
        if self.depth.needs_line_crop() {
            let markers = self.pose.as_ref().and_then(|p| p.marker_tracker());
            if let Some(markers) = markers {
                self.depth.observe_line_support(markers);
            }
            if let (Some(_), Some(markers), Some(h)) = (region, markers, hint.filter(|h| h.kind == HintKind::Fixed)) {
                self.depth.crop_lines(&mut geometry.cloud, markers, h.pose);
            } else {
                // ICP may recover a weak pose from the part, never from the
                // uncropped scene. No region means no geometry at all.
                geometry = FrameGeometry { cloud: self.depth.crop_unplaced_lines(&geometry.cloud), depth: None, depth_cropped: false };
            }
        }
        drop(_s);
        let _s = scancraft_core::prof::span("pl.observe_markers");
        if let Some(p) = self.pose.as_ref().filter(|_| !withheld) {
            let markers = p.marker_hints();
            if !markers.is_empty() {
                self.depth.observe_markers(&markers);
            }
        }
        drop(_s);
        let _s = scancraft_core::prof::span("pl.register");
        // Tracking against a stored marker map (Global Marker, step 2): the pass's world is the
        // map's frame, so the model starts only on a pose the map fixes. A prior (a far pose not
        // confirmed yet) or a frame without markers would start a world of its own.
        let fixed = hint.is_some_and(|h| h.kind == HintKind::Fixed);
        if !fixed {
            if let Some(keep) = self.depth.above_base() {
                geometry.cloud.points.retain(|p| keep(Vec3::from(p.position)));
                fill = fill.map(|f| filtered(f, keep));
            }
        }
        let waits_for_map = self.tracks_marker_map() && !tracker.has_model() && !fixed;
        // Locating by markers (Continue Pass, Same Position with the set-up's markers): only a
        // fixed marker pose places the scanner, never a surface fit of a partial view.
        let waits_for_map = waits_for_map || (self.pose_leads && tracker.is_locating() && !fixed);
        // Turntable capture: stickers in view may turn with the object or stand still beside it. While
        // that is open they give no pose, and the shape alone would let a round foot slide.
        let waits_for_map = waits_for_map || (!fixed && self.pose.as_ref().and_then(|p| p.marker_tracker()).is_some_and(|m| m.turntable_undecided()));
        // What lies under the turntable's plane is in the model too: a round disc, which looks the same
        // at every angle. A frame that shows no known marker would slide around on it (11.8 degrees
        // after five dropped frames, review of 2026-12-23): better lost than guessed.
        let keeps_disc = self.depth.turntable_region().is_some_and(|r| r.base.is_some());
        let has_map = |m: &scancraft_markers::MarkerTracker| !m.map().lock().unwrap_or_else(|e| e.into_inner()).is_empty();
        let waits_for_map = waits_for_map || (hint.is_none() && keeps_disc && self.pose.as_ref().and_then(|p| p.marker_tracker()).is_some_and(has_map));
        // Turntable capture: a strong fixed pose from colour features must pass the
        // tracker's visibility-conflict check before it is fused, so a pose taken
        // from the static background cannot enter the model as "no motion".
        let gate = self.depth.turntable_object_volume().is_some() && self.pose.as_ref().is_some_and(|p| p.is_colour());
        tracker.set_fixed_conflict_gate(gate);
        // The object on a turntable turns slowly about one axis: a recovery that turns faster
        // (a re-location onto a symmetric view) is refused.
        tracker.set_turntable_turn_limit(self.turntable_state().is_some());
        tracker.set_leave_out_still(self.leave_out_still && self.turntable_state() == Some(TurntableState::NoSupport));
        let recovery_only = recovery_only || self.depth.turntable_recovery_only();
        let fuse = fuse && !recovery_only;
        let deferred_fixed = defer && fixed && !waits_for_map && fuse;
        tracker.set_frame_fill(None);
        if defer && !deferred_fixed {
            // No marker pose to place the waiting frames with: they go where the last motion
            // takes them, before this frame is handled as before.
            self.flush_deferred(tracker);
        }
        // The split cloud has an explicit per-frame mask. Historical points have
        // not passed that mask, so only an unmasked keyframe may consume them.
        let mut backfill = PointCloud::new();
        if fuse && fuse_depth.is_none() && !deferred_fixed && !pose_led {
            self.depth.append_turntable_backfill(&mut backfill);
        }
        let carries_backfill = !backfill.is_empty();
        // (The object mask of a split frame was not applied to the fill.)
        if fuse && fuse_depth.is_none() && !deferred_fixed && !pose_led {
            tracker.set_frame_fill(fill);
        }
        let colour_pose = !pose_led && self.pose.as_ref().is_some_and(|p| p.is_colour() && !p.pose_required());
        // The absence of a pose hint does not turn a marker or laser pass into Feature.
        tracker.set_external_tracking(pose_led || (self.pose.is_some() && !colour_pose));
        tracker.set_object_only(object.is_some());
        tracker.set_known_print(self.pose.as_ref().and_then(|p| p.known_print()));
        let shape_only = colour_pose && self.pose.as_ref().is_some_and(|p| p.shape_only() && (!tracker.is_locating() || p.locates_by_shape()));
        tracker.set_frame_context(frame.frame_index, frame.timestamp_ms, colour_pose && !shape_only && (!colour_continue || by_picture_alone));
        let was_locating = tracker.is_locating();
        // A continued Color session can keep its joint fit when it adopts
        // the pass's volume. Fresh cropped passes retain their original scope.
        let joint_reaches = colour_pose && !was_locating && object.is_none()
            && (self.depth.turntable_object_volume().is_none() || self.pose.as_ref().is_some_and(|p| p.joint_in_volume()));
        let joint_now = joint_reaches
            && self.pose.as_ref().is_some_and(|p| p.joint_enabled(self.turntable_state().is_some()));
        tracker.set_joint_colour(joint_now);
        tracker.set_joint_needs_matches(joint_now && self.depth.turntable_object_volume().is_some());
        tracker.set_joint_return(joint_now && self.pose.as_ref().is_some_and(|p| p.joint_return()));
        tracker.set_shape_must_hold(shape_only && self.pose.as_ref().is_some_and(|p| p.shape_must_hold()));
        // Only where the colour matches reach the tracker: elsewhere it could never say yes, and one
        // lost picture would lose the rest of the pass.
        tracker.set_colour_must_return(joint_reaches && self.pose.as_ref().is_some_and(|p| p.shape_must_hold()));
        if joint_now {
            tracker.set_colour_constraints(self.pose.as_ref().and_then(|p| p.colour_constraints()));
        }
        let mut status = if by_picture_alone {
            tracker.skip_frame_as_lost()
        } else if deferred_fixed {
            self.register_deferred(frame, std::mem::take(&mut geometry), hint.expect("a fixed hint"), tracker)
        } else if waits_for_map {
            tracker.skip_frame_as_lost()
        } else if hint.is_none() && self.pose.as_ref().is_some_and(|p| if withheld { pose_led } else { p.pose_required() }) {
            // (A withheld estimator of a dense pass leaves the frame to the tracker's own locating;
            // a pose-led frame has no pose then.)
            tracker.skip_frame_as_lost()
        } else if let Some(whole) = &whole {
            if fuse {
                tracker.register_with(&geometry.cloud, Some(whole), hint)
            } else {
                tracker.register_track_only(&geometry.cloud, Some(whole), hint)
            }
        } else if pose_led {
            tracker.register_pose_led(&geometry.cloud, geometry.depth.as_ref(), hint, fuse)
        } else if let Some(cloud) = fuse.then(|| fuse_depth.and_then(|d| self.depth.cloud_of_depth(d))).flatten() {
            tracker.register_with_fusion(&geometry.cloud, geometry.depth.as_ref(), hint, &cloud)
        } else if let Some(full) = full_cloud.as_ref().filter(|_| fuse) {
            tracker.register_with_fusion(&geometry.cloud, geometry.depth.as_ref(), hint, full)
        } else if carries_backfill {
            for &point in &geometry.cloud.points {
                backfill.push(point);
            }
            tracker.register_with_fusion(&geometry.cloud, geometry.depth.as_ref(), hint, &backfill)
        } else if fuse {
            let status = tracker.register_with(&geometry.cloud, geometry.depth.as_ref(), hint);
            if let Some(places) = self.places.as_mut() {
                places.note(frame, geometry.depth.as_ref(), &status);
            }
            status
        } else if recovery_only {
            tracker.register_recovery(&geometry.cloud, geometry.depth.as_ref(), hint)
        } else {
            tracker.register_track_only(&geometry.cloud, geometry.depth.as_ref(), hint)
        };
        // Let normal registration (including the local colour map) have
        // every frame first. A failed search must leave its result intact.
        let mut returned = false;
        if (!was_locating || locate_by_picture) && tracker.has_model() {
            if let Some((r, feature)) = self.pose.as_mut().and_then(|p| p.lost_picture_return()) {
                // A held frame cannot start or confirm a Feature return.
                let held = !fuse || tracker.on_trial() || self.follows.as_ref().is_some_and(|f| f.weak_print);
                if status.state == TrackingState::Lost && !(feature && held) {
                    if let Some(lock) = r.ask(frame, &geometry, tracker, feature) {
                        status = lock;
                        returned = true;
                    } else {
                        status.relocalized |= r.waiting.is_some();
                    }
                } else {
                    r.clear();
                }
            }
        }
        if was_locating {
            if !tracker.is_locating() {
                self.depth.note_located(status.current_pose);
                if let Some(r) = self.pose.as_mut().and_then(|p| p.picture_return()) {
                    r.continued = true;
                }
            } else {
                self.depth.note_locating_frame(tracker.has_locate_candidate(), tracker.locate_sweep_frames());
            }
        }
        if carries_backfill && status.keyframe.is_some() {
            self.depth.commit_turntable_backfill();
        }
        drop(_s);
        let mut status = status;
        let _s = scancraft_core::prof::span("pl.after");
        status.laser_calibrating = self.depth.calibrating();
        status.laser_faint = self.depth.too_faint();
        status.room_light = self.depth.room_light();
        status.laser_progress = self.depth.calibration_progress();
        // While the pictures can still answer, sides that look alike by their shape do not mean
        // that the pass cannot be continued: a known side's picture tells them apart.
        status.sides_alike &= !locate_by_picture;
        // (A capture seeded from other passes locates too; it has no pictures of its own to miss.)
        if colour_continue && status.locating && !locate_by_picture && !tracker.keyframes().is_empty() {
            let pictures = self.pose.as_mut().and_then(|p| p.picture_return());
            status.pictures_unusable = pictures.is_some_and(|r| !scancraft_color::picture_return::can_answer(&r.views(tracker)));
        }
        if returned {
            // Start the local map at the confirmed pose. The pre-loss
            // keyframes may be on the opposite side.
            self.withhold_pose = false;
            if let Some(p) = self.pose.as_mut() {
                let observed = p.restart_at_picture();
                p.set_outer(tracker);
                p.set_turntable_region(region.as_ref());
                p.set_object_only(object.is_some());
                p.set_locating_for_colour(false);
                p.set_turntable_volume(self.depth.turntable_object_volume());
                if !observed {
                    p.estimate(frame, &geometry, &status.current_pose);
                }
                p.set_joint_decided(Some(true));
                p.set_decided_surface(tracker.decided_surface());
                p.observe(frame, &status);
            }
        } else if (withheld || colour_continue) && !tracker.is_locating() {
            if let Some(r) = self.pose.as_mut().and_then(|p| p.picture_return()) {
                r.clear();
            }
            // Located by the tracker's own geometry: the estimator starts over in its frame.
            self.withhold_pose = false;
            if let Some(p) = self.pose.as_mut() {
                p.restart();
            }
        } else if let Some(p) = self.pose.as_mut().filter(|_| !withheld && !colour_continue) {
            // A held picture cannot enter the map that must place it.
            let frozen = self.follows.as_ref().is_some_and(|f| f.weak_print && f.trial.is_none());
            if recovery_only || tracker.on_trial() || frozen {
                p.observe_recovery(frame, &status);
            } else {
                if let Some(id) = status.keyframe.filter(|_| tracker.last_fit().verdict != Some(JointVerdict::Followed)) {
                    p.keep_picture(frame, id, tracker);
                }
                p.set_joint_decided(tracker.last_fit().verdict.filter(|_| joint_now).map(|v| v == JointVerdict::Decided));
                p.set_decided_surface(if joint_now || p.shape_only() && p.shape_must_hold() { tracker.decided_surface() } else { &[] });
                p.observe(frame, &status);
            }
        }
        // A followed picture's pose is pinned by nothing it measured: it must not colour the model.
        let followed = tracker.last_fit().verdict == Some(JointVerdict::Followed);
        if let Some(c) = self.color.as_mut().filter(|_| fuse && !followed && !tracker.on_trial() && matches!(status.state, TrackingState::Tracking | TrackingState::Slow)) {
            // The colour camera is calibrated against the dot pair's frame, the pose is the `ir`
            // frame's (`SensorFrame::dots_to_ir`).
            let pose = frame.dots_to_ir.map_or(status.current_pose, |t| compose(&status.current_pose, &t));
            c.observe(frame, &pose);
        }
        if object.is_none() {
            self.notice_still_background(frame, tracker, &mut status);
        } else if let Some(sb) = &mut self.still_background {
            sb.interrupt_print();
        }
        Some(status)
    }

    /// Drops what the pass fused on trial ([`Follows`]) and starts it over; nothing without a trial.
    fn drop_trial(&mut self, tracker: &mut Tracker) {
        let Some(follows) = self.follows.as_mut() else { return };
        let ids: Vec<u64> = follows.trial.iter_mut().flat_map(std::mem::take).map(|(_, id)| id).collect();
        if ids.is_empty() {
            return;
        }
        follows.lost = 0;
        tracker.forget_keyframes(&ids);
        self.start_over(tracker);
        if let Some(sb) = self.still_background.as_mut() {
            sb.restart_turn();
        }
    }

    /// The still-background notice: pictures that change steadily while the pose does not
    /// explain them and the moving surface has no depth in range mean the part stands outside
    /// the range and the pass follows the still background. Hold the pass and take back what
    /// was fused since the last honest interval (restorable, and said to the user). Hybrid HD also
    /// notices poses that stay behind the part's turn in the pictures while the part is in range.
    fn notice_still_background(&mut self, frame: &SensorFrame, tracker: &mut Tracker, status: &mut TrackingStatus) {
        let depth = if self.still_background_frame_depth { frame.depth.as_ref() } else { self.depth.uncropped_depth() };
        let Some(sb) = self.still_background.as_mut() else { return };
        if let Some(id) = status.keyframe {
            sb.note_keyframe(frame.frame_index, id, frame.timestamp_ms);
            if let Some(trial) = self.follows.as_mut().and_then(|f| f.trial.as_mut()) {
                trial.push((frame.frame_index, id));
            }
        }
        let tracking = matches!(status.state, TrackingState::Tracking | TrackingState::Slow);
        let mut verdict = sb.observe_frame(frame, status.current_pose, depth, tracking);
        let unsupported = tracking && self.pose.as_ref().is_some_and(|p| p.weak_turntable_print());
        let weak = sb.check_print(frame, status.current_pose, status.keyframe, unsupported);
        if let Some(f) = self.follows.as_mut().filter(|f| f.weak_print) {
            let empty = f.trial.is_some();
            // The ordinary platter search stops after a 30° turn. A blind trial
            // can spend that budget before the user brings the platter into view.
            if empty && frame.timestamp_ms >= f.next_support_check && self.depth.turntable_state() == Some(TurntableState::NoSupport) {
                self.depth.restart_region_search();
                f.next_support_check = frame.timestamp_ms.saturating_add(1000);
            }
            let proved = f.proof.observe(frame, status, tracker, self.pose.as_deref(), empty, verdict);
            if proved {
                sb.finish_print_hold(true);
                if empty {
                    // Relative agreement says nothing about the blind prefix. Start a
                    // fresh world on the next picture, with no deferred rows or RGB.
                    self.drop_trial(tracker);
                    status.keyframe = None;
                    status.state = TrackingState::Lost;
                }
                self.follows = None;
                return;
            }
            if matches!(verdict, StillBackgroundVerdict::InStep) {
                sb.finish_print_hold(false);
                verdict = StillBackgroundVerdict::Quiet;
            }
        }
        if weak.is_some() {
            verdict = StillBackgroundVerdict::Stands;
        }
        match verdict {
            StillBackgroundVerdict::Alarm { distance_mm } => {
                let taken = sb.take_pending_keyframes();
                let kept = self.take_back(taken, tracker);
                if !kept {
                    self.start_over(tracker);
                    self.still_background_started_over_while_held = true;
                }
                status.state = TrackingState::Lost;
                status.keyframe = None;
                status.out_of_range = Some(scancraft_slam::OutOfRange { distance_mm, follows_still: false, weak_print: false, colour_lost: false });
                log::warn!("pipeline: the moving surface has no depth in range; the pass is held");
                return;
            }
            StillBackgroundVerdict::Behind { .. } | StillBackgroundVerdict::Stands if self.follows.is_none() => {
                let weak_print = weak.is_some();
                let taken = if let Some(keys) = weak {
                    log::warn!("pipeline: print moves while the scan stands still without colour support");
                    keys
                } else if let StillBackgroundVerdict::Behind { degrees } = verdict {
                    log::warn!("pipeline: the poses stay {degrees:.0} degrees behind the turn of the part in the pictures; nothing is fused until they follow it");
                    sb.take_unproven_keyframes()
                } else {
                    log::warn!("pipeline: the poses stand still while the pictures move; nothing is fused until they follow");
                    // If the pass already turned by at least 20 degrees (whether still pending or
                    // already proven earlier), the turntable turned and then stopped (e.g.
                    // something moved behind the part): take back only keyframes stored since the
                    // poses began to look wrong, never the turned pass.
                    let mut first_rot: Option<glam::Quat> = None;
                    let turned = tracker.keyframes().iter().filter(|k| !k.discarded).any(|k| {
                        let r0 = *first_rot.get_or_insert(k.pose.rotation);
                        r0.angle_between(k.pose.rotation).to_degrees() >= still_background::HYBRID_TURNS_DEG
                    });
                    sb.take_stands_keyframes(turned)
                };
                let first_taken = taken.first().map(|&(first, _)| first);
                let kept = self.take_back(taken, tracker);
                if !kept {
                    self.start_over(tracker);
                } else if let (Some(first), Some(p)) = (first_taken, self.pose.as_mut()) {
                    // Only the suffix was drawn at wrong poses. Keep earlier colour views and
                    // the estimator's pass-level state; an empty take-back touches nothing.
                    p.forget_from(first);
                }
                self.still_background.as_mut().unwrap().restart_turn();
                self.follows = Some(Follows { next_support_check: frame.timestamp_ms.saturating_add(1000), weak_print, trial: (!kept).then(Vec::new), ..Default::default() });
            }
            StillBackgroundVerdict::InStep => {
                log::info!("pipeline: the poses follow the part again");
                if let Some(p) = self.pose.as_mut() {
                    p.poses_proven();
                }
                // What the trial fused is proven now: it goes on the log's rows late.
                let trial = self.follows.take().and_then(|f| f.trial).unwrap_or_default();
                self.deferred_keyframes.extend(trial.into_iter().filter(|&(_, id)| status.keyframe != Some(id)));
                return;
            }
            _ => {}
        }
        let Some(follows) = self.follows.as_mut() else { return };
        follows.lost = if tracking { 0 } else { follows.lost + 1 };
        let weak_print = follows.weak_print;
        let contradicted = matches!(verdict, StillBackgroundVerdict::Doubt | StillBackgroundVerdict::Behind { .. } | StillBackgroundVerdict::Stands);
        if contradicted || follows.lost >= TRIAL_LOST_FRAMES {
            self.drop_trial(tracker);
        }
        status.state = TrackingState::Lost;
        status.keyframe = None;
        let colour_lost = self.pose.as_ref().is_some_and(|p| p.lost_its_map());
        status.out_of_range = Some(scancraft_slam::OutOfRange { distance_mm: None, follows_still: true, weak_print, colour_lost });
    }

    /// A fused frame with a fixed marker pose in a pass with [`DepthTiming`]: the frames waiting
    /// for this pose are placed at their own instants and fused, then this frame's pose is
    /// followed (reported at once) and its depth waits for the next marker pose. The status is
    /// this frame's and names no keyframe (its depth is not fused yet): the keyframes the waiting
    /// frames became come from [`take_deferred_keyframes`](Self::take_deferred_keyframes).
    fn register_deferred(&mut self, frame: &SensorFrame, geometry: FrameGeometry, hint: PoseHint, tracker: &mut Tracker) -> TrackingStatus {
        let timing = self.timing.clone().expect("deferred placement needs its timing");
        let now = (hint.pose, frame.timestamp_ms);
        let stored = self.place_pending(Some(now), tracker);
        let speed = self
            .last_fixed
            .filter(|&(_, t)| frame.timestamp_ms > t && (frame.timestamp_ms - t) as f32 <= timing.max_gap_ms)
            .map(|(p, t)| depth_timing::surface_speed(&p, &hint.pose, &geometry.cloud, (frame.timestamp_ms - t) as f64));
        tracker.set_frame_context(frame.frame_index, frame.timestamp_ms, false);
        // A tracker that is locating registers nothing track-only: the frame waits like any other
        // and the next marker pose places it, which is what ends locating (`Tracker::register`).
        let was_locating = tracker.is_locating();
        let mut status = tracker.register_track_only(&geometry.cloud, geometry.depth.as_ref(), Some(hint));
        if tracker.has_model() || stored.is_some() {
            // Before the model starts (the first frame waits), `register_track_only` did nothing.
            status = TrackingStatus { keyframe: None, ..status };
        }
        if !tracker.has_model() {
            // The first frame waits for the next pose too: nothing tracked yet, the pose is known.
            status.current_pose = hint.pose;
            status.pose_without_points = true;
        }
        if speed.is_some_and(|v| v > timing.slow_mm_s) && status.state == TrackingState::Tracking {
            status.state = TrackingState::Slow;
        }
        // Moving this fast, the frame is followed but will not be fused (`place_pending`): say so
        // (also before the model starts, when the state is still `Idle`).
        status.too_fast_to_fuse = status.state != TrackingState::Lost && speed.is_some_and(|v| v > timing.max_fusion_mm_s);
        // A frame the tracker refused (its marker pose jumped, too little support) is not placed
        // again later; the locating no-op above is no refusal.
        if status.state == TrackingState::Lost && !was_locating {
            return status;
        }
        self.pending.push(depth_timing::PendingDepth {
            cloud: geometry.cloud,
            depth: geometry.depth,
            ir_pose: hint.pose,
            ir_ms: frame.timestamp_ms,
            previous: self.last_fixed,
            at_ms: frame.timestamp_ms as f64 + timing.offset_ms as f64,
            fresh: true,
            frame: frame.frame_index,
        });
        self.previous_fixed = self.last_fixed;
        self.last_fixed = Some(now);
        status
    }

    /// Places and fuses the waiting frames ([`depth_timing::place`]); returns the status of the
    /// last fresh (own IR pair) frame among them that was registered.
    fn place_pending(&mut self, next: Option<(Transform, u64)>, tracker: &mut Tracker) -> Option<TrackingStatus> {
        let timing = self.timing.clone()?;
        let mut fresh_status = None;
        for p in std::mem::take(&mut self.pending) {
            let (pose, speed) = depth_timing::place(&p, next, timing.max_gap_ms);
            if speed.is_some_and(|v| v > timing.max_fusion_mm_s) {
                continue;
            }
            let (fresh, index) = (p.fresh, p.frame);
            tracker.set_waiting_frame_context(p.frame, p.ir_ms);
            let status = tracker.register_with(&p.cloud, p.depth.as_ref(), Some(PoseHint { pose, kind: HintKind::Fixed }));
            if let Some(id) = status.keyframe {
                self.deferred_keyframes.push((index, id));
            }
            if fresh {
                fresh_status = Some(status);
            }
        }
        fresh_status
    }

    /// Fuses the frames still waiting for a marker pose ([`DepthTiming`]), placed by the last
    /// motion. Call when the frames stop (end of a pass, a pause: frames discarded while paused
    /// must not leave a waiting frame to be fused afterwards), before [`finish`](Self::finish);
    /// a frame without a marker pose does it by itself. Afterwards the tracker's pose is put back
    /// to the last frame's. Returns whether anything waited.
    pub fn flush_deferred(&mut self, tracker: &mut Tracker) -> bool {
        // Frames fused on trial (`Follows`) that nothing has proven yet do not stay in the pass.
        self.drop_trial(tracker);
        if self.pending.is_empty() {
            return false;
        }
        let back_to = tracker.current_pose;
        let had_model = tracker.has_model();
        self.place_pending(None, tracker);
        if had_model {
            tracker.current_pose = back_to;
        }
        true
    }

    /// The keyframes that frames waiting for a marker pose ([`DepthTiming`]) became when they
    /// were fused since the last call, as (frame index, keyframe id). Such a frame's own status
    /// names no keyframe (it was reported before its depth was fused), so a log of the frames
    /// puts the keyframe on that frame's row with these.
    pub fn take_deferred_keyframes(&mut self) -> Vec<(u64, u64)> {
        std::mem::take(&mut self.deferred_keyframes)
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
        // Turntable capture: the depth's first frames still find the turntable, so the table's
        // markers can be told from the turntable's (nothing is fused).
        if self.depth.selects_volume() && self.depth.turntable_region().is_none() {
            self.depth.set_tracker_lost(tracker.lost_frames());
            self.depth.set_tracker_unconfirmed(tracker.has_unconfirmed());
            self.depth.set_predicted_pose(self.trusted_prediction(tracker));
            let _ = self.depth.process(frame);
        }
        let region = self.depth.turntable_region();
        let pose = self.pose.as_mut().expect("checked above");
        pose.set_turntable_region(region.as_ref());
        let hint = pose.estimate(frame, &FrameGeometry::default(), &tracker.current_pose);
        if self.resolve_motion(tracker, frame.timestamp_ms) {
            return None;
        }
        let status = tracker.follow_pose(hint);
        self.pose.as_mut().unwrap().observe(frame, &status);
        Some(status)
    }

    /// True if this pipeline tracks against a stored marker map (a fixed map).
    pub fn tracks_marker_map(&self) -> bool {
        self.pose.as_ref().and_then(|p| p.marker_tracker()).is_some_and(|m| m.mode() == scancraft_markers::MapMode::Fixed)
    }

    /// Where the tracker expects the next frame, or `None` while that is not known in the pass's
    /// world: the tracker still locates in a model it holds, or the pass tracks against a stored
    /// marker map and no frame has been placed on it yet. A tracker without a model stands at
    /// identity, which is the first frame's own frame but not the map's: the turntable volume
    /// anchored there would lie beside the object for a map that was imported, or captured from
    /// another place.
    fn trusted_prediction(&self, tracker: &Tracker) -> Option<Transform> {
        let unplaced = tracker.is_locating() || (self.tracks_marker_map() && !tracker.has_model());
        (!unplaced).then(|| tracker.predicted_pose())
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

    /// Colour estimator counters of this pass's pose estimator (`None` if it is not colour).
    pub fn colour_estimator_stats(&self) -> Option<color::ColourEstimatorStats> {
        self.pose.as_ref().and_then(|p| p.colour_stats())
    }

    /// Turntable capture: the capture volume found in the first frames (`None` before that and
    /// for handheld passes).
    pub fn turntable_state(&self) -> Option<TurntableState> {
        self.depth.turntable_state()
    }

    /// Tests only: force a turntable pass onto the no-support path from the first frame
    /// ([`TurntableConfig::force_no_support`]); `hybrid_split_near_mm` also arms the
    /// distant-layer split so it can run on simulator depth. Does nothing for pipelines
    /// without a turntable filter.
    #[doc(hidden)]
    pub fn force_turntable_no_support(&mut self, hybrid_split_near_mm: Option<f32>) {
        self.depth.force_turntable_no_support(hybrid_split_near_mm);
    }

    pub fn turntable_region(&self) -> Option<TurntableRegion> {
        self.depth.turntable_region()
    }

    /// Turntable capture: the capture volume in the pass's (tracker's) frame, once anchored.
    pub fn turntable_object_region(&self) -> Option<TurntableRegion> {
        self.depth.turntable_object_region()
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
        if self.follows.is_some() {
            // (On trial: they come once the poses are proven.)
            return Vec::new();
        }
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
    /// Continue Pass on a turntable: the pass's own capture volume in the pass's frame (when
    /// known from the pass or earlier session). When `None`, `start_locating` measures it from
    /// the tracker's stored views.
    pub turntable_pass_region: Option<TurntableRegion>,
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
    /// Marker tracking and Global Marker without a stored map (`GlobalMarkerStep::Build`): the
    /// markers the set-up was captured with so far, in the tracker's frame (the pass's own map for
    /// Continue Pass, the placed passes' markers in the project frame for a Same Position pass).
    /// The marker tracker locates the scanner against them before it gives a fixed pose
    /// (`scancraft_markers::MarkerTracker::seed_map`).
    pub marker_seed: Option<scancraft_markers::MarkerMap>,
    /// How the scanner is connected, if known: decides the depth timing of marker-tracked dense
    /// depth ([`marker_depth_defaults`]).
    pub transport: Option<scancraft_driver::DeviceTransport>,
    /// Placement and fusion of marker-tracked dense depth ([`depth_timing`]).
    pub marker_depth: MarkerDepthChoice,
    /// The pass was captured with the short laser-line-piece rules of the marker detector (Cross
    /// Lines + Dark, [`marker_line_pieces_effective`]). `false` (the default) runs the detector as
    /// it was before the rules: what a pass captured before them replays with. The app sets it from
    /// the pass (`PassMeta::marker_line_pieces`, the optional pass field of the same name) and
    /// the capture record keeps it per session.
    pub marker_line_pieces: bool,
    /// The colour+geometry tracking changes (plan `docs/reports/2026-12-21-colour-geometry-s1.md`).
    /// Off by default; applies only to plain Color tracking (never Feature, Marker or the laser
    /// dots). A pass replays with the version its capture record names.
    pub colour_geometry: ColourGeometryOptions,
    /// Hybrid HD: what pixels give whose fringes are too weak to read, such as dark paint
    /// ([`hybrid_dots_default`]). `Off` (the default) drops them, as every pass captured before
    /// the rule did. The capture record keeps it per session (`hybrid_dots`).
    pub hybrid_dots: hybrid::DotFill,
    /// Hybrid HD: look for the fringes where the scanner's movement took them since the dots
    /// ([`scancraft_hybrid::movement`]). Off (the default) as every pass captured before it did; the
    /// capture record keeps it per session (`hybrid_movement`).
    pub hybrid_movement: bool,
    /// Cross Lines + Color / Feature ([`wide_dots_default`]): a handheld pass tracks on the dot
    /// pattern over its whole range, not only the scan's distance range, and a dot model started
    /// before the projector was lit is given up. Off by default, as every pass captured before the
    /// rule ran; the capture record keeps it per session (`wide_dots`).
    pub wide_dots: bool,
    /// Cross Lines + Color / Feature ([`dot_place_default`]): the frames the dot tracker is placed by
    /// are kept with the pass, each with its colour picture's features, and Continue Pass finds its
    /// place on them ([`PassPipeline::keep_place`], `docs/architecture/scan-sessions.md`). Off by
    /// default: a pass captured before the rule looked for its place on the laser lines, where it
    /// never found one. The capture record keeps it per session (`dot_place`).
    pub dot_place: bool,
    /// Turntable without a found region ([`TurntableState::NoSupport`]), Hybrid HD or Full-field HD with
    /// Color or Feature ([`leave_out_still_default`]): what stands still in front of the scanner while the
    /// part turns is left out of the fused surface (`docs/reports/2026-12-30-still-crop.md`). Tracking is
    /// the same either way. Off by default, as every pass captured before the rule ran; the capture
    /// record keeps it per session (`leave_out_still`).
    pub leave_out_still: bool,
    /// Colour tracking: the picture-only part of the colour observation (greyscale, corners,
    /// descriptors) is found ahead on the frame pool while the frames wait for the live AI mask
    /// (`mask_wait.rs`), instead of on the scan worker's thread when the frame is placed. Off by
    /// default; the live worker turns it on for a pass whose frames wait. The result is the same
    /// either way (the tracker uses prepared features only when they match the detector settings
    /// the frame needs), so a replay never names it.
    pub colour_ahead: bool,
    /// Turntable Color / Feature: notice that the pictures change steadily while the shape says
    /// nothing moves — the part stands outside the depth range and the pass would follow the
    /// still background ([`still_background`], open-issues 4.29). Off by default, as every pass
    /// captured before the rule ran; the capture record keeps it per session (`still_background`).
    pub still_background: bool,
}

/// Whether a new capture with `config` runs the still-background notice
/// ([`PipelineOptions::still_background`]): every turntable pass that tracks by Color or Feature
/// on Full-field HD, and on Hybrid HD where its pictures are lit (Color, and Feature with Record
/// colour: [`feature_with_pictures`]). Marker modes are unchanged, and handheld passes never run it (a
/// scanner moved by hand explains its pictures' motion by its pose).
///
/// Hybrid HD runs [`StillBackground::for_hybrid`] (`docs/reports/2026-12-31-background-notice-hybrid.md`).
/// Its infrared pictures show the projector's dots, which stand still, so without colour there is no proof.
pub fn still_background_default(config: &ScanConfig) -> bool {
    config.turntable_mode.is_turntable()
        && match config.light {
            LightSource::FullFieldHd => matches!(config.tracking, TrackingMode::Color | TrackingMode::Feature),
            LightSource::HybridHd => config.tracking == TrackingMode::Color || feature_with_pictures(config),
            _ => false,
        }
}

/// Whether a new capture with `config` tracks by [`PipelineOptions::wide_dots`]: every one that
/// tracks on the dot pattern (`docs/reports/2026-12-27-cross-lines-desk.md`).
pub fn wide_dots_default(config: &ScanConfig) -> bool {
    config.light == LightSource::CrossLines && matches!(config.tracking, TrackingMode::Color | TrackingMode::Feature)
}

/// Whether a new capture with `config` finds its place again by [`PipelineOptions::dot_place`]: every
/// handheld one that tracks on the dot pattern. (With a turntable the desk in the pictures stands
/// still while the object turns: it would say a wrong place.)
pub fn dot_place_default(config: &ScanConfig) -> bool {
    wide_dots_default(config) && !config.turntable_mode.is_turntable()
}

/// Whether [`PipelineOptions::leave_out_still`] is for a capture with `config`.
pub fn leave_out_still_default(config: &ScanConfig) -> bool {
    config.turntable_mode.is_turntable()
        && matches!(config.light, LightSource::HybridHd | LightSource::FullFieldHd)
        && matches!(config.tracking, TrackingMode::Color | TrackingMode::Feature)
}

/// What a Hybrid HD capture does with pixels whose fringes are too weak to read: in a pass that
/// fuses into one layer ([`one_layer_default`]) the speckle match and the fringes of a small window
/// read together give surface there (`docs/reports/2026-12-29-faint-stripes.md`). It is fused, and
/// never used to find the pose ([`DepthSource::take_fill`]). A pass that does not average its frames
/// goes without (`docs/reports/2026-12-26-hybrid-quality.md`).
pub fn hybrid_dots_default(one_layer: bool) -> hybrid::DotFill {
    if one_layer { hybrid::DotFill::FaintFringes } else { hybrid::DotFill::Off }
}

/// The capture record's `hybrid_dots` entry for a session that ran with `dots`.
pub fn hybrid_dots_record(dots: hybrid::DotFill) -> &'static str {
    match dots {
        hybrid::DotFill::Off => "off",
        hybrid::DotFill::WeakFringes => "weak_fringes",
        hybrid::DotFill::FaintFringes => "faint_fringes",
    }
}

/// What a recorded session's settings say ([`hybrid_dots_record`]); a session from before the
/// rule has no entry and ran without it. An unknown entry (a later version's) is an error: the
/// replay would silently run other rules.
pub fn hybrid_dots_recorded(settings: &serde_json::Value) -> Result<hybrid::DotFill, String> {
    use hybrid::DotFill;
    match settings.get("hybrid_dots") {
        None | Some(serde_json::Value::Null) => Ok(DotFill::Off),
        Some(v) => [DotFill::Off, DotFill::WeakFringes, DotFill::FaintFringes]
            .into_iter()
            .find(|d| v.as_str() == Some(hybrid_dots_record(*d)))
            .ok_or_else(|| format!("unknown hybrid_dots {v}")),
    }
}

/// Whether a new pass with `config` fuses its frames into one layer
/// (`scancraft_slam::SurfaceFilter::one_layer`): dense depth placed by aligning it, in the mode
/// that was measured (Hybrid HD with Feature or Color tracking). The pass keeps the answer
/// (optional pass field `one_layer_fusion`): a pass fused before the rule stays as it was.
pub fn one_layer_default(config: &ScanConfig) -> bool {
    config.light == LightSource::HybridHd && matches!(config.tracking, TrackingMode::Feature | TrackingMode::Color)
}

/// Where the colour-geometry changes apply ([`PipelineOptions::colour_geometry`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ColourGeometryScope {
    /// Nowhere: the pipeline behaves exactly as before.
    #[default]
    Off,
    /// Plain Color tracking on a turntable mode.
    Turntable,
    /// Also handheld Color tracking (only the keyframe anchoring and the edge rejection act
    /// there; there is no turntable filter).
    All,
}

/// The colour+geometry tracking changes, stage by stage. Only the fields of the stages built so
/// far exist; later stages (S2 static guard, S3/S4 joint fit, S5 keyframe database) add theirs.
/// Everything is off by default.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ColourGeometryOptions {
    /// Where the changes apply.
    pub scope: ColourGeometryScope,
    /// S1: anchor colour keyframes at the colour proposal instead of the final (ICP) pose, with
    /// forced keyframes below the inlier floor spaced by a minimum step.
    pub anchor_at_proposal: bool,
    /// S1: drop colour features on depth edges (silhouettes) from the 3D correspondences.
    pub edge_reject: bool,
    /// S3/S4: the joint colour+geometry fit in steady tracking (the frame's colour matches
    /// enter the ICP normal equations; acceptance is validated against colour).
    pub joint: bool,
    /// Use the ordinary shape path when the picture lacks enough depth-backed print.
    pub shape_fallback: bool,
    /// The shape path of [`shape_fallback`](Self::shape_fallback) ends once colour has led the
    /// pass, unless the part's shape holds its turn ([`Tracker::shape_holds`]): afterwards a picture
    /// of a round part without usable print is judged by the joint fit, which places it only where
    /// the measurements pin the pose.
    pub shape_until_led: bool,
    /// Where no motion is known to check a picture against (after a pause or a loss), two
    /// pictures that agree on the pose may bring the joint fit back.
    pub return_confirm: bool,
    /// Version 5: detect dim print and hold unsupported stationary poses.
    pub dim_print: bool,
    /// Version 6: independent whole-pass picture poses after loss.
    pub picture_return: bool,
    /// For comparisons: the joint fit takes every colour landmark's stored depth as given, without
    /// the landmark depths of [`scancraft_slam::landmark_depth`]. Handheld passes always do.
    pub given_depths: bool,
}

impl ColourGeometryOptions {
    /// Everything off.
    pub fn off() -> Self {
        Self::default()
    }

    /// The stages built so far, on turntable Color passes (S1: anchor + edge reject). The joint
    /// fit (S3/S4) is deliberately NOT in here: capture version 1 maps to this set, and stage-1
    /// recordings named version 1 must replay bit-identically - the joint set is reachable
    /// through [`parse`](Self::parse) (`anchor,edge,joint`). Later stages extend this when they
    /// land.
    pub fn recommended() -> Self {
        Self { scope: ColourGeometryScope::Turntable, anchor_at_proposal: true, edge_reject: true, ..Self::off() }
    }

    /// Parses a comma list: `anchor`, `edge`, `joint`, `given-depths`, `all-scope`, `off`. The scope is
    /// Turntable when any option is on, unless `all-scope` is given. Tokens of stages not built
    /// yet (`guard`, `cgate`, `db`) are refused: silently ignoring one would run a pass with
    /// less than its name says.
    pub fn parse(spec: &str) -> Result<Self, String> {
        let mut out = Self::off();
        let mut any = false;
        for token in spec.split(',').map(str::trim).filter(|t| !t.is_empty()) {
            match token {
                "anchor" => {
                    out.anchor_at_proposal = true;
                    any = true;
                }
                "edge" => {
                    out.edge_reject = true;
                    any = true;
                }
                "joint" => {
                    out.joint = true;
                    any = true;
                }
                "shape-fallback" => out.shape_fallback = true,
                "shape-until-led" => out.shape_until_led = true,
                "dim-print" => out.dim_print = true,
                "picture-return" => { out.picture_return = true; any = true; }
                "return-confirm" => out.return_confirm = true,
                "given-depths" => out.given_depths = true,
                "veto" => return Err("'veto' is gone: a pose the colour matches contradict is always refused with 'joint'".to_owned()),
                "all-scope" => {
                    out.scope = ColourGeometryScope::All;
                    any = true;
                }
                "off" => return Ok(Self::off()),
                other => {
                    return Err(format!(
                        "unknown colour-geometry option '{other}' (built: anchor, edge, joint, shape-fallback, shape-until-led, return-confirm, dim-print, picture-return, all-scope, off; not built yet: guard, cgate, db)"
                    ))
                }
            }
        }
        if any && out.scope == ColourGeometryScope::Off {
            out.scope = ColourGeometryScope::Turntable;
        }
        Ok(out)
    }

    /// The options a capture record's `colour_geometry_version` stands for (S6 of the plan):
    /// 0 — or a record without the field — is off; 1 is S1 on turntable Color passes
    /// (`recommended()`). Version 2 adds joint registration with landmark depths and weight 8.
    /// Version 3 adds the transition to shape tracking when print is weak.
    /// Version 4 ends that transition once colour has led the pass of a part whose shape does not
    /// hold its turn, and lets two agreeing pictures bring the joint fit back where no motion is known.
    /// Version 5 adds the Hybrid Color dim detector and weak-print hold.
    /// Version 6 adds whole-pass picture return, including handheld Color.
    /// An unknown version is an error, not off: replaying a pass with
    /// different rules than it ran with would silently give different poses.
    pub fn for_capture_version(version: u8) -> Result<Self, String> {
        match version {
            0 => Ok(Self::off()),
            1 => Ok(Self::recommended()),
            2 => Self::parse("anchor,edge,joint"),
            3 => Self::parse("anchor,edge,joint,shape-fallback"),
            4 => Self::parse("anchor,edge,joint,shape-fallback,shape-until-led,return-confirm"),
            5 => Ok(Self { dim_print: true, ..Self::for_capture_version(4)? }),
            6 => Ok(Self { picture_return: true, ..Self::for_capture_version(5)? }),
            v => Err(format!("unknown colour_geometry_version {v} (this build knows versions 0 through 6)")),
        }
    }
}

/// The colour-geometry options that act on a pipeline for `config`: plain Color tracking on a
/// turntable mode for scope Turntable, on any mode for scope All, and Feature tracking whose
/// pictures are lit ([`feature_with_pictures`]). Every other pass (Feature without them, Marker,
/// Global Marker, the laser dots) never sees them.
fn colour_geometry_for(config: &ScanConfig, options: &PipelineOptions) -> ColourGeometryOptions {
    let cg = options.colour_geometry;
    if feature_with_pictures(config) {
        // Only the joint fit that follows the shape where there is no print. Once colour has led the
        // pass, a part whose shape cannot hold its turn is dropped without print, as in Color: the shape
        // would slide unnoticed there.
        return if cg.joint && cg.shape_fallback { cg } else { ColourGeometryOptions::off() };
    }
    if cg.scope == ColourGeometryScope::Off || config.tracking != TrackingMode::Color {
        return ColourGeometryOptions::off();
    }
    if cg.scope == ColourGeometryScope::Turntable && !config.turntable_mode.is_turntable() {
        return ColourGeometryOptions::off();
    }
    cg
}

/// Whether a pass with `config` is one the colour-geometry capture versions apply to (version 1 is
/// scope Turntable) and a capture record names with `colour_geometry_version`: a plain Color
/// turntable pass or a Feature one with lit pictures. Every other pass records nothing.
pub fn is_colour_geometry_pass(config: &ScanConfig) -> bool {
    (config.tracking == TrackingMode::Color && config.turntable_mode.is_turntable()) || feature_with_pictures(config)
}

/// Whether a Feature pass with `config` also reads the turn from its pictures (since 2026-12-30):
/// on a turntable, with Hybrid HD and Record colour, where the white lamp lights the pictures as in
/// a Color pass. The shape alone can slide unnoticed on a side that gives little depth
/// (`docs/open-issues.md` 4.29). Handheld the joint fit loses more frames than the shape, and
/// Full-field HD's pictures are unlit, so both stay with the shape. Without Record colour a
/// Feature pass is the shape alone everywhere.
pub fn feature_with_pictures(config: &ScanConfig) -> bool {
    config.tracking == TrackingMode::Feature && config.light == LightSource::HybridHd && config.color_texture && config.turntable_mode.is_turntable()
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

/// Whether the live AI mask can cut the geometry of a scan with `config`: the scanner's own depth
/// image (`SensorFrame::depth`), which only Full-field HD delivers (also through the turntable
/// filter), or Hybrid HD's while it only follows the object ([`live_mask_waits`]). Laser lines,
/// VCSEL Rapid and the dots make their geometry inside the pipeline, with no depth image to cut.
/// The app asks this before a scan starts; the scan worker gates by it.
pub fn live_mask_can_cut(config: &ScanConfig) -> bool {
    config.light == LightSource::FullFieldHd || live_mask_waits(config)
}

/// Whether a scan with `config` holds its frames back until the AI has answered a picture at or
/// after theirs, and then tracks only the object ([`PassPipeline::process_object`]): Hybrid HD
/// with an object that may be turned by hand.
pub fn live_mask_waits(config: &ScanConfig) -> bool {
    config.light == LightSource::HybridHd && can_follow_object(config)
}

/// Whether a scan with `config` can follow an object that is turned by hand, cut out of the
/// surroundings by an object mask ([`PassPipeline::process_object`]): Full-field HD and Hybrid HD
/// with Feature or Color tracking, without a turntable.
pub fn can_follow_object(config: &ScanConfig) -> bool {
    matches!(config.light, LightSource::FullFieldHd | LightSource::HybridHd)
        && matches!(config.tracking, TrackingMode::Feature | TrackingMode::Color)
        && config.turntable_mode == TurntableMode::HandheldFreeform
}

/// The pipeline for a scan configuration, or why there is none yet.
pub fn pipeline_for(config: &ScanConfig, min_mm: f32, max_mm: f32) -> Result<PassPipeline, String> {
    pipeline_with(config, min_mm, max_mm, &PipelineOptions::default())
}

/// The pose estimator of a plain Color pass, and of a Feature pass with lit pictures.
fn colour_estimator(cg: ColourGeometryOptions, config: &ScanConfig, options: &PipelineOptions, min_mm: f32, max_mm: f32) -> color::ColorPoseEstimator {
    // The colour-geometry stages act here only (the Cross Lines + Color dots above always
    // build their inner estimator with the legacy config). The switches map independently
    // through the config's own apply_* methods; both on is
    // `ColorTrackerConfig::colour_geometry()`.
    let mut tracker_config = scancraft_color::ColorTrackerConfig::default();
    tracker_config.features.dim_print = cg.dim_print && config.light == LightSource::HybridHd
        && config.tracking == TrackingMode::Color
        && config.turntable_mode.is_turntable();
    if cg.anchor_at_proposal {
        tracker_config.apply_anchor();
    }
    if cg.edge_reject {
        tracker_config.apply_edge();
    }
    if cg.joint {
        tracker_config.apply_joint();
        // Handheld the rule was never shown to help, and its first version went on at a wrong
        // pose where the plain fit loses the pass (report section 8).
        tracker_config.landmark_depths = !cg.given_depths && config.turntable_mode.is_turntable();
    }
    let mut estimator = color::ColorPoseEstimator::with_config(min_mm, max_mm, tracker_config);
    if options.colour_geometry.picture_return && (config.tracking == TrackingMode::Color || feature_with_pictures(config)) {
        estimator.pictures = Some(Default::default());
        estimator.tracker.remember_sides();
    }
    estimator.set_joint_export(cg.joint, cg.scope == ColourGeometryScope::All);
    estimator.shape_fallback = cg.joint && cg.shape_fallback;
    estimator.shape_until_led = cg.shape_until_led;
    estimator.feature_pass = config.tracking == TrackingMode::Feature;
    estimator.return_confirm = cg.return_confirm;
    estimator.colour_ahead = options.colour_ahead;
    estimator
}

fn laser_depth(pattern: scancraft_laser::Pattern, choice: &LaserPlanesChoice, options: &PipelineOptions) -> scancraft_laser::LaserLineDepth {
    let mut depth = match choice {
        LaserPlanesChoice::Live => scancraft_laser::LaserLineDepth::new(pattern),
        LaserPlanesChoice::StoredOnly => {
            let mut d = scancraft_laser::LaserLineDepth::new(pattern);
            d.require_stored_planes();
            d
        }
        LaserPlanesChoice::NoPlanes => {
            let mut d = scancraft_laser::LaserLineDepth::without_cache(pattern);
            d.require_stored_planes();
            d
        }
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

/// The distances the dot pattern of Cross Lines + Color / Feature is matched over. `wide`: a scanner
/// moved around a still scene tracks on everything the pattern reaches. With a turntable the user's
/// distance range stays: what is behind the object does not move with it. (The laser lines have their
/// own fixed range, whatever the user's is.)
fn dots_range(config: &ScanConfig, min_mm: f32, max_mm: f32, wide: bool) -> (f32, f32) {
    let (lo, hi) = (min_mm.max(VCSEL_RANGE_MM.0), max_mm.min(VCSEL_RANGE_MM.1));
    if (wide && config.turntable_mode == TurntableMode::HandheldFreeform) || lo + 20.0 > hi { VCSEL_RANGE_MM } else { (lo, hi) }
}

/// [`pipeline_for`] with explicit options.
pub fn pipeline_with(config: &ScanConfig, min_mm: f32, max_mm: f32, options: &PipelineOptions) -> Result<PassPipeline, String> {
    let cg = colour_geometry_for(config, options);
    let depth: Box<dyn DepthSource> = match config.light {
        LightSource::FullFieldHd => Box::new(OnDeviceDepth::new(min_mm, max_mm)),
        LightSource::CrossLines => {
            // Dot-tracked passes (Feature / Color) never calibrate the planes from all pairings:
            // their planes come from a Marker pass. Without stored planes they give no line
            // points and the app says what to do first (review F1, 2026-12-27). An explicit
            // choice (a replay's Given / Online / NoPlanes) stays as it is.
            let choice = match (&options.laser, config.tracking) {
                (LaserPlanesChoice::Live, TrackingMode::Feature | TrackingMode::Color) => LaserPlanesChoice::StoredOnly,
                _ => options.laser.clone(),
            };
            Box::new(LaserLines(laser_depth(scancraft_laser::Pattern::Cross, &choice, options)))
        }
        LightSource::SingleLine => Box::new(LaserLines(laser_depth(scancraft_laser::Pattern::Single, &options.laser, options))),
        LightSource::VcselRapid => {
            // The stereo search covers the VCSEL working range (`VCSEL_RANGE_MM`) at most:
            // a wider window (the app's default near limit is 150 mm) doubles the matcher cost.
            let (lo, hi) = (min_mm.max(VCSEL_RANGE_MM.0), max_mm.min(VCSEL_RANGE_MM.1));
            let (lo, hi) = if lo + 20.0 <= hi { (lo, hi) } else { VCSEL_RANGE_MM };
            Box::new(StereoMatchDepth::new(lo, hi))
        }
        LightSource::HybridHd => Box::new(hybrid::HybridStereoDepth::new(min_mm, max_mm).with_dot_fill(options.hybrid_dots).with_movement(options.hybrid_movement)),
        other => return Err(format!("no depth source for {} yet", other.label())),
    };
    let mut depth = depth;
    if matches!(config.tracking, TrackingMode::Marker | TrackingMode::GlobalMarker) {
        depth.expect_markers();
    }
    // The still-background notice judges the depth before the turntable crop masks it.
    let still_background_on = options.still_background && still_background_default(config);
    // Turntable capture: only the object on the turntable is tracked and fused.
    let mut depth: Box<dyn DepthSource> = match config.turntable_mode {
        TurntableMode::HandheldFreeform | TurntableMode::Auto => depth,
        TurntableMode::TurntableContinuous | TurntableMode::TurntableStep => {
            let automatic_support = matches!(config.tracking, TrackingMode::Feature | TrackingMode::Color);
            let mut turntable = options.turntable.clone();
            if automatic_support {
                // Decide before registration so a fallback tracks even the first usable frame.
                turntable.init_frames = 1;
            }
            let mut filter = TurntableFilter::new(depth, turntable);
            if let Some(pass_region) = options.turntable_pass_region {
                filter.set_pass_region(pass_region);
            }
            if automatic_support {
                filter = filter.require_visible_support();
                if config.light == LightSource::HybridHd {
                    filter.hybrid_background(min_mm);
                }
            } else if filter.pose_led() {
                filter.defer_lines();
            }
            Box::new(filter)
        }
    };
    // The still-background notice judges Hybrid HD depth before the turntable crop masks it; the
    // filter (the outer source of a turntable pass) keeps that image when asked.
    if still_background_on && config.light == LightSource::HybridHd {
        depth.keep_uncropped_depth(true);
    }
    let pose: Option<Box<dyn PoseEstimator>> = match config.tracking {
        // Cross Lines + Color / Feature: the driver streams lines + dots; tracking (geometry, with
        // Color also colour features) runs on the dots, the model is fused from the lines (`dots.rs`).
        TrackingMode::Color | TrackingMode::Feature if config.light == LightSource::CrossLines => {
            let (lo, hi) = dots_range(config, min_mm, max_mm, options.wide_dots);
            let dots = dots::DotsPose::new(lo, hi, config.tracking == TrackingMode::Color);
            let dots = if options.wide_dots { dots.starting_again() } else { dots };
            Some(Box::new(if options.dot_place && dot_place_default(config) { dots.placing_on_pictures(lo, hi) } else { dots }))
        }
        // With lit pictures on a turntable: the joint fit of a Color pass (`feature_with_pictures`).
        TrackingMode::Feature if cg.joint => Some(Box::new(colour_estimator(cg, config, options, min_mm, max_mm))),
        TrackingMode::Feature => None,
        // Marker tracking; Global Marker runs the step `options.global_markers` names.
        TrackingMode::Marker => Some(Box::new(turntable_split(seeded(scancraft_markers::MarkerTracker::new(marker_config(config.light, config.object, marker_line_pieces_effective(config, options.marker_line_pieces))), &options.marker_seed), config))),
        TrackingMode::GlobalMarker => Some(Box::new(turntable_split(
            match &options.global_markers {
                // The one-step scan builds its map with phase 1 too, but without the map repair
                // (review map-code-7, 2026-12-24: at a loop closure it moved well-measured
                // entries onto the drifted ones); only the marker map capture repairs.
                GlobalMarkerStep::Build => seeded(scancraft_markers::GlobalMarkerSession::phase1(marker_config(config.light, config.object, marker_line_pieces_effective(config, options.marker_line_pieces))), &options.marker_seed),
                GlobalMarkerStep::CaptureMap => {
                    let mut cfg = marker_config(config.light, config.object, marker_line_pieces_effective(config, options.marker_line_pieces));
                    cfg.repair_map = true;
                    scancraft_markers::GlobalMarkerSession::phase1(cfg)
                }
                GlobalMarkerStep::Track(map) => scancraft_markers::GlobalMarkerSession::phase2_with(marker_config(config.light, config.object, marker_line_pieces_effective(config, options.marker_line_pieces)), map.clone()),
            },
            config,
        ))),
        TrackingMode::Color => Some(Box::new(colour_estimator(cg, config, options, min_mm, max_mm))),
    };
    // Color tracking implies colour recording (docs/architecture/scan-sessions.md section 4).
    let color = (config.color_texture || config.tracking == TrackingMode::Color).then(Default::default);
    // Marker-placed dense depth (not the marker map capture, which fuses nothing).
    let placed_by_markers = pose.as_ref().is_some_and(|p| p.marker_tracker().is_some()) && options.global_markers != GlobalMarkerStep::CaptureMap;
    let (timing, dense_marker) = match &options.marker_depth {
        _ if !placed_by_markers || depth.pose_led() => (None, None),
        MarkerDepthChoice::Auto => marker_depth_defaults(config, options.transport.as_ref()),
        MarkerDepthChoice::Off => (None, None),
        MarkerDepthChoice::Custom { timing, fusion } => (timing.clone(), fusion.clone()),
    };
    let auto = (config.turntable_mode == TurntableMode::Auto && matches!(config.tracking, TrackingMode::Marker | TrackingMode::GlobalMarker))
        .then(|| Box::new(AutoMotion {
            cancelled: None,
            probe: Default::default(),
            recorded_ms: None,
            start: None,
            config: options.turntable.clone(),
            seed: options.marker_seed.clone(),
        }));
    Ok(PassPipeline {
        color_estimate_ms: None,
        auto,
        depth,
        pose,
        color,
        exported_rgb_keyframes: 0,
        withhold_pose: false,
        pose_leads: false,
        places: None,
        leave_out_still: options.leave_out_still && leave_out_still_default(config),
        timing,
        dense_marker,
        pending: Vec::new(),
        last_fixed: None,
        previous_fixed: None,
        deferred_keyframes: Vec::new(),
        distance_samples_mm: None,
        still_background: still_background_on.then(|| match config.light {
            LightSource::HybridHd => {
                let mut notice = StillBackground::for_hybrid(min_mm, max_mm);
                notice.set_dim_print(cg.dim_print && config.tracking == TrackingMode::Color && config.turntable_mode.is_turntable());
                notice
            }
            _ => StillBackground::new(min_mm, max_mm),
        }),
        still_background_frame_depth: config.light == LightSource::FullFieldHd,
        still_background_discarded: Vec::new(),
        still_background_rgb_voided: false,
        still_background_started_over_while_held: false,
        still_background_pictures: Vec::new(),
        follows: None,
    })
}

/// Turntable passes: the marker tracker keeps the static table's markers out of the object's pose
/// and map ([`scancraft_markers::split`]). Handheld passes are left as they are.
fn turntable_split(mut tracker: scancraft_markers::MarkerTracker, config: &ScanConfig) -> scancraft_markers::MarkerTracker {
    if config.turntable_mode.is_turntable() {
        tracker.enable_turntable_split();
    }
    tracker
}

/// `tracker` with its map seeded (`PipelineOptions::marker_seed`), if there is a seed.
fn seeded(mut tracker: scancraft_markers::MarkerTracker, seed: &Option<scancraft_markers::MarkerMap>) -> scancraft_markers::MarkerTracker {
    if let Some(map) = seed.as_ref().filter(|m| !m.is_empty()) {
        tracker.seed_map(map.clone());
    }
    tracker
}

/// Marker tracker settings for a light source and object preset:
/// - Single Line lights the markers dimly (`MarkerTrackerConfig::single_line`);
/// - Cross Lines + Dark with `line_pieces` on gets the short laser-line-piece rules
///   (`MarkerTrackerConfig::cross_lines_dark`), the one place they were diagnosed;
/// - every other combination (Cross Lines with General / Reflective / Outdoor, Parallel Lines,
///   non-laser modes) uses `MarkerTrackerConfig::default`, detecting exactly as before the rules.
pub fn marker_config(light: LightSource, object: scancraft_driver::ObjectType, line_pieces: bool) -> scancraft_markers::MarkerTrackerConfig {
    match light {
        LightSource::SingleLine => scancraft_markers::MarkerTrackerConfig::single_line(),
        _ if line_pieces && marker_line_pieces_apply(light, object) => scancraft_markers::MarkerTrackerConfig::cross_lines_dark(),
        _ => Default::default(),
    }
}

/// Whether the short laser-line-piece rules exist for this scan: Cross Lines with the Dark preset.
pub fn marker_line_pieces_apply(light: LightSource, object: scancraft_driver::ObjectType) -> bool {
    light == LightSource::CrossLines && object == scancraft_driver::ObjectType::Dark
}

/// Whether a new pass of `config` is captured with the line-piece rules: only when they exist for
/// it and `SCANCRAFT_MARKER_LINE_PIECES=on` is set. Off by default since 2026-12-17: replayed on
/// the owner's Dark recordings, the rules fixed the pass with false rim / glue entries (frames more
/// than 2 mm off the cleaned reference 115 -> 10) but dropped bright round stickers crossed by a
/// laser line on the top pass (`line-crossing` / `line-arms`: 7 -> 32 frames more than 2 mm off, up
/// to 17 mm), so the margins need another round before they can be on. The value for the optional
/// pass field `marker_line_pieces`.
pub fn marker_line_pieces_default(config: &ScanConfig) -> bool {
    marker_line_pieces_apply(config.light, config.object) && scancraft_markers::line_pieces_env() == scancraft_markers::LinePiecesEnv::On
}

/// Whether a pipeline of `config` runs with the rules, given what the pass asks for
/// (`requested`: the pass's own setting, [`PipelineOptions::marker_line_pieces`]): they must exist
/// for the scan, and `SCANCRAFT_MARKER_LINE_PIECES` overrides the pass (`keep` off, `on` on, for
/// A/B replays of recordings).
pub fn marker_line_pieces_effective(config: &ScanConfig, requested: bool) -> bool {
    marker_line_pieces_apply(config.light, config.object) && scancraft_markers::line_pieces_env().forced().unwrap_or(requested)
}

/// What the capture record keeps about the rules of a session (`capture.json`, session settings
/// key `marker_line_pieces`): whether they ran, every parameter and the value of
/// `SCANCRAFT_MARKER_LINE_PIECES`. A replay reads `enabled`.
pub fn marker_line_pieces_record(config: &ScanConfig, requested: bool) -> serde_json::Value {
    let on = marker_line_pieces_effective(config, requested);
    let mut v = marker_config(config.light, config.object, on).line_pieces_json();
    v["env"] = scancraft_markers::line_pieces_env_value().map_or(serde_json::Value::Null, serde_json::Value::String);
    v["requested"] = requested.into();
    v
}

/// Whether a recorded session ran with the rules: its record's `marker_line_pieces.enabled`
/// (a session without the key, captured before the rules, did not).
pub fn marker_line_pieces_recorded(settings: &serde_json::Value) -> bool {
    settings.get("marker_line_pieces").and_then(|v| v.get("enabled")).and_then(serde_json::Value::as_bool).unwrap_or(false)
}

#[cfg(test)]
mod tests {
    /// The notice reports what it took out. A frame the user had discarded before is not its
    /// doing: the app would keep it out for good, also against Undo.
    #[test]
    fn taking_frames_back_reports_only_the_ones_that_were_kept() {
        let frame = |id: u64, discarded: bool| {
            scancraft_slam::Keyframe::from_data(scancraft_slam::KeyframeData {
                id,
                pose: Default::default(),
                rmse_mm: 0.2,
                visibility_conflict: 0.0,
                new_points: 1,
                discarded,
                keyframe: true,
                imu: None,
                centroid: glam::Vec3::ZERO,
                points: vec![([1.0, 2.0, 3.0], [0, 0, 127])],
                view: None,
                registration: vec![([1.0, 2.0, 3.0], [0, 0, 127])],
                coarse_voxels: None,
                leave_out_still: false,
            })
        };
        let mut tracker = scancraft_slam::Tracker::from_keyframes(Default::default(), vec![frame(1, true), frame(2, false), frame(3, false)]);
        let mut pipeline = super::pipeline_for(&scancraft_driver::ScanConfig::default(), 150.0, 500.0).unwrap();
        assert!(pipeline.take_back(vec![(0, 1), (0, 2)], &mut tracker), "frame 3 is left");
        assert_eq!(pipeline.take_still_background_discarded(), [2]);
        assert!(tracker.keyframes().iter().filter(|k| !k.discarded).map(|k| k.id).eq([3]));
    }

    #[test]
    fn a_point_is_beside_the_object_only_clearly_outside_its_area() {
        let camera = scancraft_core::ColorCamera {
            width: 640,
            height: 512,
            intrinsics: scancraft_core::PinholeIntrinsics { fx: 600.0, fy: 600.0, cx: 320.0, cy: 256.0 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: glam::Vec3::new(20.0, 0.0, 0.0),
        };
        let inside = |i: usize| (200..440).contains(&(i % 640)) && (100..400).contains(&(i / 640));
        let mask: Vec<u8> = (0..640 * 512).map(|i| if inside(i) { 255 } else { 0 }).collect();
        let area = std::sync::Arc::new(scancraft_color::ObjectArea::of(&mask, 640, 512));
        let beside = beside_object(&area, &camera).unwrap();
        let at = |x: f32, y: f32, z: f32| 8.0 < beside(camera.color_to_sensor(camera.unproject_color(glam::Vec2::new(x, y), z)));
        // 8 mm are 16 pixels at 300 mm and 8 pixels at 600 mm.
        assert!(!at(320.0, 250.0, 300.0) && !at(190.0, 250.0, 300.0) && !at(320.0, 412.0, 300.0));
        assert!(at(176.0, 250.0, 300.0) && at(320.0, 424.0, 300.0) && at(464.0, 250.0, 300.0) && at(182.0, 82.0, 300.0));
        assert!(at(186.0, 250.0, 600.0));
        assert!(!at(-50.0, 250.0, 300.0) && !at(320.0, 600.0, 300.0), "not on the picture");
        assert!(beside_object(&std::sync::Arc::new(scancraft_color::ObjectArea::of(&[], 0, 0)), &camera).is_none());
        // Nothing of the object on the picture: all of it is beside.
        let nothing = std::sync::Arc::new(scancraft_color::ObjectArea::of(&vec![0; 640 * 512], 640, 512));
        assert!(beside_object(&nothing, &camera).unwrap()(glam::Vec3::new(0.0, 300.0, 0.0)) > 8.0);
    }

    #[test]
    fn colour_geometry_capture_versions_map_back_to_options() {
        use super::{ColourGeometryOptions, ColourGeometryScope};
        assert_eq!(ColourGeometryOptions::for_capture_version(0).unwrap(), ColourGeometryOptions::off());
        let v1 = ColourGeometryOptions::for_capture_version(1).unwrap();
        assert_eq!(v1, ColourGeometryOptions::recommended());
        assert_eq!(v1.scope, ColourGeometryScope::Turntable);
        assert!(v1.anchor_at_proposal && v1.edge_reject);
        assert!(!v1.joint);
        let v2 = ColourGeometryOptions::for_capture_version(2).unwrap();
        assert_eq!(v2, ColourGeometryOptions { joint: true, ..v1 });
        assert!(!v2.shape_fallback);
        let v3 = ColourGeometryOptions::for_capture_version(3).unwrap();
        assert_eq!(v3, ColourGeometryOptions { shape_fallback: true, ..v2 });
        assert_eq!(ColourGeometryOptions::for_capture_version(4).unwrap(), ColourGeometryOptions { shape_until_led: true, return_confirm: true, ..v3 });
        assert_eq!(scancraft_slam::TrackerConfig::default().joint_colour.fit_weight, 8.0);
        let v5 = ColourGeometryOptions::for_capture_version(5).unwrap();
        assert!(!v5.picture_return);
        assert!(ColourGeometryOptions::parse("picture-return").unwrap().picture_return);
        assert_eq!(ColourGeometryOptions::for_capture_version(6).unwrap(), ColourGeometryOptions { picture_return: true, ..v5 });
        assert!(ColourGeometryOptions::for_capture_version(7).is_err(), "an unknown version must not replay as off");
    }

    #[test]
    fn only_passes_with_the_picture_return_remember_their_sides() {
        let config = ScanConfig { tracking: TrackingMode::Color, ..Default::default() };
        for version in 0..=6 {
            let cg = ColourGeometryOptions::for_capture_version(version).unwrap();
            let options = PipelineOptions { colour_geometry: cg, ..Default::default() };
            let estimator = super::colour_estimator(cg, &config, &options, 150.0, 600.0);
            assert_eq!(estimator.tracker.sides().is_some(), version == 6, "version {version}: an old recording replays as it was scanned");
        }
    }

    #[test]
    fn only_plain_color_turntable_passes_are_colour_geometry_passes() {
        use super::is_colour_geometry_pass;
        use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
        let color_tt = ScanConfig {
            tracking: TrackingMode::Color,
            turntable_mode: TurntableMode::TurntableContinuous,
            ..ScanConfig::default()
        };
        assert!(is_colour_geometry_pass(&color_tt));
        let feature = ScanConfig { tracking: TrackingMode::Feature, light: LightSource::HybridHd, color_texture: true, ..color_tt.clone() };
        assert!(is_colour_geometry_pass(&feature), "Feature with the lamp on reads the turn from its pictures too");
        for (other, why) in [
            (ScanConfig { color_texture: false, ..feature.clone() }, "without Record colour a Feature pass is the shape alone"),
            (ScanConfig { light: LightSource::FullFieldHd, ..feature.clone() }, "Full-field HD's pictures are unlit"),
            (ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..feature.clone() }, "handheld the shape loses fewer frames"),
        ] {
            assert!(!is_colour_geometry_pass(&other), "{why}");
        }
        // A pass recorded without a version (every Feature pass before 2026-12-30) has no picture
        // source at all, so it replays as it ran.
        let source = |colour_geometry| {
            super::pipeline_with(&feature, 200.0, 600.0, &super::PipelineOptions { colour_geometry, ..Default::default() }).unwrap().pose.is_some()
        };
        assert!(!source(ColourGeometryOptions::off()) && !source(ColourGeometryOptions::for_capture_version(2).unwrap()));
        assert!(source(ColourGeometryOptions::for_capture_version(4).unwrap()));
        assert!(!is_colour_geometry_pass(&ScanConfig { tracking: TrackingMode::Marker, ..color_tt }));
        assert!(!is_colour_geometry_pass(&ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..color_tt }), "handheld Color is not a turntable pass");
    }

    /// The landmark depths go with the joint fit on the turntable. Handheld they stay off, also with
    /// `all-scope`.
    #[test]
    fn landmark_depths_are_for_the_turntable() {
        use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
        let on = |spec: &str, turntable_mode| {
            let config = ScanConfig { tracking: TrackingMode::Color, turntable_mode, ..ScanConfig::default() };
            let options = super::PipelineOptions { colour_geometry: super::ColourGeometryOptions::parse(spec).unwrap(), ..Default::default() };
            let pipeline = super::pipeline_with(&config, 150.0, 450.0, &options).unwrap();
            pipeline.pose.as_ref().unwrap().colour_tracker_config().unwrap().landmark_depths
        };
        assert!(on("anchor,edge,joint", TurntableMode::TurntableContinuous));
        assert!(!on("anchor,edge,joint,given-depths", TurntableMode::TurntableContinuous));
        assert!(!on("anchor,edge", TurntableMode::TurntableContinuous));
        assert!(!on("anchor,edge,joint,all-scope", TurntableMode::HandheldFreeform));
    }

    #[test]
    fn a_session_says_what_it_did_with_weak_fringes_and_an_old_one_dropped_them() {
        use super::hybrid::DotFill;
        use super::{hybrid_dots_default, hybrid_dots_record, hybrid_dots_recorded};
        for dots in [DotFill::Off, DotFill::WeakFringes, DotFill::FaintFringes] {
            assert_eq!(hybrid_dots_recorded(&serde_json::json!({ "hybrid_dots": hybrid_dots_record(dots) })), Ok(dots));
        }
        assert_eq!((hybrid_dots_default(true), hybrid_dots_default(false)), (DotFill::FaintFringes, DotFill::Off));
        assert_eq!(super::PipelineOptions::default().hybrid_dots, DotFill::Off);
        assert_eq!(hybrid_dots_recorded(&serde_json::json!({ "min_mm": 150.0 })), Ok(DotFill::Off), "captured before the rule");
        assert_eq!(hybrid_dots_recorded(&serde_json::Value::Null), Ok(DotFill::Off));
        assert!(hybrid_dots_recorded(&serde_json::json!({ "hybrid_dots": "v9" })).is_err(), "a later version's rule fails the replay");
    }

    #[test]
    fn single_line_gets_the_dim_marker_settings() {
        use super::marker_config;
        use scancraft_driver::ObjectType;
        for obj in [ObjectType::General, ObjectType::Dark, ObjectType::Reflective, ObjectType::Outdoor] {
            for rules in [false, true] {
                assert_eq!(marker_config(LightSource::SingleLine, obj, rules), scancraft_markers::MarkerTrackerConfig::single_line(), "{obj:?}");
            }
        }
        // Only Cross Lines + Dark, and only for a pass captured with the rules, gets them.
        assert_eq!(marker_config(LightSource::CrossLines, ObjectType::Dark, true), scancraft_markers::MarkerTrackerConfig::cross_lines_dark());
        for rules in [false, true] {
            for obj in [ObjectType::General, ObjectType::Reflective, ObjectType::Outdoor] {
                assert_eq!(marker_config(LightSource::CrossLines, obj, rules), scancraft_markers::MarkerTrackerConfig::default(), "{obj:?} {rules}");
            }
            for light in [LightSource::FullFieldHd, LightSource::ParallelLines, LightSource::VcselRapid] {
                assert_eq!(marker_config(light, ObjectType::Dark, rules), scancraft_markers::MarkerTrackerConfig::default(), "{light:?}");
            }
        }
        // A Dark pass without the rules (captured before them) detects as before.
        assert_eq!(marker_config(LightSource::CrossLines, ObjectType::Dark, false), scancraft_markers::MarkerTrackerConfig::cross_lines_dark().without_line_pieces());
    }

    #[test]
    fn the_line_piece_setting_of_a_pass_is_recorded_and_read_back() {
        use scancraft_driver::ObjectType;
        let dark = ScanConfig { light: LightSource::CrossLines, object: ObjectType::Dark, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        let general = ScanConfig { object: ObjectType::General, ..dark.clone() };
        // Without the environment variable (these tests run with it unset).
        if scancraft_markers::line_pieces_env() == scancraft_markers::LinePiecesEnv::Unset {
            assert!(!super::marker_line_pieces_default(&dark), "off by default until the margins keep crossed stickers");
            assert!(!super::marker_line_pieces_default(&general));
            assert!(super::marker_line_pieces_effective(&dark, true) && !super::marker_line_pieces_effective(&dark, false));
            assert!(!super::marker_line_pieces_effective(&general, true), "the rules exist for Dark only");
            let on = super::marker_line_pieces_record(&dark, true);
            assert_eq!((on["enabled"].as_bool(), on["requested"].as_bool(), on["line_peak_margin"].as_f64()), (Some(true), Some(true), Some(50.0)));
            assert!(on["env"].is_null());
            assert!(super::marker_line_pieces_recorded(&serde_json::json!({ "marker_line_pieces": on })));
            let off = super::marker_line_pieces_record(&dark, false);
            assert!(!super::marker_line_pieces_recorded(&serde_json::json!({ "marker_line_pieces": off })));
        }
        // A session record from before the rules has no key: rules off.
        assert!(!super::marker_line_pieces_recorded(&serde_json::json!({ "min_mm": 150.0 })));
        assert!(!super::marker_line_pieces_recorded(&serde_json::Value::Null));
    }

    use super::*;
    use scancraft_core::PinholeIntrinsics;

    #[test]
    fn the_live_mask_cuts_only_the_depth_sources_with_a_depth_image() {
        // The pipeline's depth source must agree with what the app was told before the start.
        for light in LightSource::ALL {
            for turntable_mode in [TurntableMode::HandheldFreeform, TurntableMode::TurntableContinuous] {
                let config = ScanConfig { light, turntable_mode, ..ScanConfig::default() };
                let Ok(p) = pipeline_for(&config, 150.0, 400.0) else { continue };
                let device_depth = p.depth.name() == "on-device depth" || (p.depth.name() == "turntable" && light == LightSource::FullFieldHd);
                let object_only = light == LightSource::HybridHd && turntable_mode == TurntableMode::HandheldFreeform;
                assert_eq!(live_mask_can_cut(&config), device_depth || object_only, "{light:?} {turntable_mode:?}: {}", p.depth.name());
                assert_eq!(live_mask_waits(&config), object_only);
                assert!(!object_only || p.can_track_object());
            }
        }
        assert!(!live_mask_can_cut(&ScanConfig { light: LightSource::CrossLines, ..ScanConfig::default() }));
    }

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
        // Laser lines have a depth source; their tracking comes from another module (markers,
        // or the dot pattern for Color / Feature).
        let laser = ScanConfig { light: LightSource::CrossLines, ..ScanConfig::default() };
        assert_eq!(pipeline_for(&laser, 150.0, 400.0).unwrap().depth.name(), "laser lines");
        for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker] {
            let marker = ScanConfig { tracking, ..ScanConfig::default() };
            assert_eq!(pipeline_for(&marker, 150.0, 400.0).unwrap().pose.unwrap().name(), "markers");
        }
    }

    /// A scanner moved by hand tracks on all the dots reach; the turntable keeps the range (what is
    /// behind the object stands still), and so does every pass from before the rule.
    #[test]
    fn a_handheld_cross_lines_pass_tracks_on_the_whole_dot_range() {
        let config = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Feature, ..ScanConfig::default() };
        assert_eq!(dots_range(&config, 200.0, 350.0, true), VCSEL_RANGE_MM);
        assert_eq!(dots_range(&config, 200.0, 350.0, false), (200.0, 350.0));
        assert_eq!(dots_range(&config, 700.0, 900.0, false), VCSEL_RANGE_MM);
        let turntable = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..config.clone() };
        assert_eq!(dots_range(&turntable, 150.0, 350.0, true), (200.0, 350.0));
        assert!(!PipelineOptions::default().wide_dots);
        for (light, tracking, wide) in [
            (LightSource::CrossLines, TrackingMode::Color, true),
            (LightSource::CrossLines, TrackingMode::Feature, true),
            (LightSource::CrossLines, TrackingMode::Marker, false),
            (LightSource::HybridHd, TrackingMode::Feature, false),
        ] {
            assert_eq!(wide_dots_default(&ScanConfig { light, tracking, ..ScanConfig::default() }), wide, "{light:?} {tracking:?}");
        }
    }

    /// Cross Lines + Feature: the lines + dots stream, the pose from the geometry of the dots
    /// alone (`DotsPose` without colour), the model fused from the lines. Everything that asks
    /// "placed by markers / by colour" must answer no for it.
    #[test]
    fn cross_lines_feature_tracks_on_the_dot_geometry() {
        let config = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Feature, ..ScanConfig::default() };
        let p = pipeline_for(&config, 150.0, 450.0).expect("Cross Lines + Feature has a pipeline");
        assert_eq!(p.depth.name(), "laser lines", "the model is fused from the lines");
        assert!(p.depth.pose_led(), "a frame without a pose is lost, not aligned on the lines");
        let pose = p.pose.as_ref().expect("the dots place the frames");
        assert_eq!(pose.name(), "dot pattern");
        assert!(pose.pose_required(), "no dot pose: the frame adds nothing");
        assert!(!pose.is_colour(), "Feature on the dots is not colour tracking");
        assert!(pose.marker_tracker().is_none(), "no markers place it");
        assert!(p.color.is_none(), "no colour pictures are recorded unless asked");
        // The same stream with Color tracking: colour features on the dots, pictures recorded.
        let color = ScanConfig { tracking: TrackingMode::Color, ..config.clone() };
        let pc = pipeline_for(&color, 150.0, 450.0).expect("Cross Lines + Color has a pipeline");
        assert!(pc.pose.as_ref().is_some_and(|p| p.is_colour()));
        assert!(pc.color.is_some());
        // Colour texture on request records pictures with Feature too.
        let textured = ScanConfig { color_texture: true, ..config.clone() };
        assert!(pipeline_for(&textured, 150.0, 450.0).unwrap().color.is_some());
        // The live AI mask cannot cut this mode (no depth image to cut): the app is told so.
        assert!(!live_mask_can_cut(&config));
        assert!(!can_follow_object(&config));
        // Single Line has no dot pattern: Feature stays without a pipeline pose there.
        let single = ScanConfig { light: LightSource::SingleLine, tracking: TrackingMode::Feature, ..ScanConfig::default() };
        assert!(pipeline_for(&single, 150.0, 450.0).unwrap().pose.is_none());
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
            sets: None,
            two_groups: false,
        };
        assert_eq!(overlay.count(OverlayKind::Tracking), 2);
        assert_eq!(overlay.count(OverlayKind::Detected), 1);
    }

    #[test]
    fn marker_turntable_modes_drop_the_imu_prior_from_the_start() {
        let handheld = pipeline_for(&ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, ..ScanConfig::default() }, 150.0, 400.0).unwrap();
        assert_eq!(handheld.depth.name(), "on-device depth");
        assert!(!handheld.depth.sensor_static());
        for mode in [TurntableMode::TurntableContinuous, TurntableMode::TurntableStep] {
            let p = pipeline_for(&ScanConfig { turntable_mode: mode, tracking: TrackingMode::Marker, ..ScanConfig::default() }, 150.0, 400.0).unwrap();
            assert_eq!(p.depth.name(), "turntable");
            assert!(p.depth.sensor_static());
        }
    }

    /// A pose estimator whose poses are in a frame of its own (a fresh marker map): counts the
    /// frames it sees and the restarts.
    struct OwnFrame {
        seen: std::sync::Arc<std::sync::atomic::AtomicUsize>,
        restarts: std::sync::Arc<std::sync::atomic::AtomicUsize>,
    }

    impl PoseEstimator for OwnFrame {
        fn name(&self) -> &'static str {
            "own frame"
        }
        fn estimate(&mut self, _frame: &SensorFrame, _geometry: &FrameGeometry, _last_pose: &Transform) -> Option<PoseHint> {
            self.seen.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            // Fixed, and far from anything: taken as is, it would move the pass.
            Some(PoseHint { pose: Transform::from_translation(glam::Vec3::new(500.0, 0.0, 0.0)), kind: HintKind::Fixed })
        }
        fn locate_in(&mut self, _tracker: &Tracker) -> bool {
            false
        }
        fn restart(&mut self) {
            self.restarts.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
    }

    #[test]
    fn selective_forget_defaults_to_restart_for_other_estimators() {
        let seen = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let restarts = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let mut estimator = OwnFrame { seen, restarts: restarts.clone() };
        estimator.forget_from(42);
        assert_eq!(restarts.load(std::sync::atomic::Ordering::Relaxed), 1);
    }

    #[test]
    fn an_estimator_in_a_frame_of_its_own_waits_until_the_tracker_has_located_itself() {
        let k = PinholeIntrinsics { fx: 80.0, fy: 80.0, cx: 32.0, cy: 24.0 };
        let mut data = vec![30000u16; 64 * 48];
        for v in 10..30 {
            for u in 20..44 {
                data[v * 64 + u] = 27000 - (u as u16) * 40; // a slanted box in front of a wall
            }
        }
        let mut frame = SensorFrame::new(1, 0);
        frame.depth = Some(DepthMap::new(64, 48, 0.01, data).with_intrinsics(k));
        let mut tracker = Tracker::new();
        let mut first = pipeline_for(&ScanConfig::default(), 150.0, 400.0).unwrap();
        first.process(&frame, &mut tracker).unwrap();
        // Continued: the tracker must find its place before the estimator may help.
        assert!(tracker.begin_locating());
        let seen = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let restarts = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let mut pipeline = pipeline_for(&ScanConfig::default(), 150.0, 400.0).unwrap();
        pipeline.pose = Some(Box::new(OwnFrame { seen: seen.clone(), restarts: restarts.clone() }));
        pipeline.start_locating(&tracker);
        assert!(pipeline.pose_withheld());
        let a = pipeline.process(&frame, &mut tracker).unwrap();
        assert!(a.locating && a.state == scancraft_slam::TrackingState::Lost, "first frame: a candidate only");
        let b = pipeline.process(&frame, &mut tracker).unwrap();
        assert!(!b.locating, "second frame confirms the lock");
        assert!(b.current_pose.translation.length() < 1.0, "located by geometry, not at the estimator's pose: {:?}", b.current_pose);
        assert_eq!(seen.load(std::sync::atomic::Ordering::Relaxed), 0, "the estimator saw no frame while the tracker located");
        assert_eq!(restarts.load(std::sync::atomic::Ordering::Relaxed), 1);
        assert!(!pipeline.pose_withheld());
        pipeline.process(&frame, &mut tracker).unwrap();
        assert_eq!(seen.load(std::sync::atomic::Ordering::Relaxed), 1, "and every frame after it");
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
