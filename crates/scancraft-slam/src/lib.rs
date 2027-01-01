//! Frame-to-model tracking and fusion for handheld / turntable scanning.
//!
//! Each depth frame (sensor-frame points with normals) is subsampled and aligned to the
//! accumulated world model with robust point-to-plane ICP, seeded by a constant-velocity
//! prediction. Frames that align well are fused into two voxel maps: a coarse one that serves
//! as the registration target and a fine one whose newly occupied voxels are handed to the
//! caller as fresh surface. Frames that fail are not fused, so a bad frame cannot smear the model.
//!
//! Noise handling (docs/architecture/scan-sessions.md section 6): flying pixels at depth
//! discontinuities are dropped at back-projection, output surfels need confidence or neighbour
//! support ([`surface`]), and keyframes carve away model points they see through ([`carve`]).

pub mod carve;
pub mod colour_constraints;
mod fusion;
mod place;
mod picture_views;
mod recovery;
mod still;
pub mod icp;
pub mod joint;
pub mod kabsch;
pub mod landmark_depth;
pub mod point_to_plane;
pub mod surface;
mod voxel_index;
pub mod voxel_map;

use glam::{Quat, Vec3};
pub use colour_constraints::{ColourConstraints, ColourObservation, STILL_PX};
pub use icp::{Icp, IcpConfig, IcpResult};
pub use joint::{JointColourConfig, JointVerdict};
pub use landmark_depth::{read_depths, DepthReading, DepthSighting, LandmarkDepth, SurfaceHold};
pub use landmark_depth::surface_between;
use point_to_plane::{align, PlaneTarget};
use rayon::prelude::*;
use std::sync::{Arc, OnceLock};
pub use carve::FreeSpaceView;
pub use place::{poses_key, PictureFeature, PlaceFrame};
pub use picture_views::{PictureView, ViewCorner, MAX_PICTURE_VIEWS, VIEW_SIZE};
pub use point_to_plane::{align_joint, AlignResult, ColourTerms, JointDiag, JointResult};
use scancraft_core::{BackProjection, DepthMap, EdgeFilter, ImuSample, PinholeIntrinsics, Point3D, PointCloud, Transform};
pub use still::{PartWindow, StillLimit, StillOut, WindowVerdict};
pub use surface::{SurfaceFilter, SurfaceModel, SurfaceUpdate, View, VIEW_ROTATION_MM_PER_RAD};
pub use voxel_map::{Surfel, VoxelMap};

/// How much of the relative support limit applies ([`Tracker::relative_limit_state`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RelativeLimit {
    Active,
    Lowered,
    Dropped,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackingState {
    Idle,
    Tracking,
    /// Aligned, but the scanner moved a lot between frames; slow down to stay locked.
    Slow,
    /// The last frame could not be aligned; it was not fused.
    Lost,
}

#[derive(Debug, Clone)]
pub struct TrackingStatus {
    pub state: TrackingState,
    pub current_pose: Transform,
    pub inliers: usize,
    pub rmse_mm: f32,
    /// Surface voxels in the fused model.
    pub total_points_fused: usize,
    /// Of the model points that should be visible from the estimated pose and have a depth
    /// measurement, the fraction lying clearly *in front of* the measured surface. A correct pose
    /// gives only a few percent (silhouette edges); a wrong one sees "through" known surfaces.
    pub visibility_conflict: f32,
    /// Id of the keyframe this frame was stored as, if it was.
    pub keyframe: Option<u64>,
    /// A tentative place was found against stored keyframes. The frame is lost, and nothing is
    /// stored, until another frame confirms the place.
    pub relocalized: bool,
    /// The pose source (markers, dot pattern) placed the frame, but it had too few points to
    /// start the model (laser lines: plane calibration still running, the line on a dark patch
    /// or out of range). The state stays `Idle`; the pass waits for points, not for a pose.
    pub pose_without_points: bool,
    /// The depth source is still calibrating (laser lines: the light planes, from markers in a
    /// marker pass); set by the pipeline, frames give no points meanwhile.
    pub laser_calibrating: bool,
    /// Calibrating, and the laser lines are too faint for it to finish (set by the pipeline).
    pub laser_faint: bool,
    /// Progress of the light-plane calibration from markers, 0..=1 (set by the pipeline).
    pub laser_progress: Option<f32>,
    /// Full-field HD: the depth over the last frames is thin while the IR image is bright, room
    /// light drowns the projected pattern (set by the pipeline).
    pub room_light: bool,
    /// Marker-placed depth moved faster than the fusion limit (`DepthTiming::max_fusion_mm_s`
    /// in the pipeline): the pose is followed but the frame adds no points (set by the
    /// pipeline; the state is `Slow`, or `Idle` while nothing has been fused yet).
    pub too_fast_to_fuse: bool,
    /// Lost for a while, and the frame matches the model on flat surface at most (a table, a
    /// wall). That fits anywhere along itself, so the tracker cannot say where the scanner is
    /// until the object is in view.
    pub only_flat: bool,
    /// The tracker is still finding its place in a model it holds or was seeded with
    /// ([`Tracker::is_locating`]): nothing is fused until it has.
    pub locating: bool,
    /// `locating`, and the part looks alike from several sides (a box, a jar): by its surface alone
    /// the tracker will not find out which one is in view, so it takes no place.
    pub sides_alike: bool,
    /// Locating in a pass whose pictures cannot say where the scanner is (none, or too far apart):
    /// the shape alone decides, and if it cannot, only a new pass helps. Set by the pipeline.
    pub pictures_unusable: bool,
    /// The pictures change steadily while the shape says nothing moves: the moving surface has no
    /// depth in the scan's range, so the part stands outside it and the pass would follow the
    /// still background (open-issues 4.29). Set by the pipeline while it holds the pass;
    /// `distance_mm` is the measured distance of the moving surface when the depth image still
    /// reaches it.
    pub out_of_range: Option<OutOfRange>,
}

/// The still-background notice fired ([`TrackingStatus::out_of_range`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutOfRange {
    /// The measured distance of the moving surface, mm, when the depth image still reaches it.
    pub distance_mm: Option<f32>,
    /// The part is in range, but the poses followed something that stands still (Hybrid HD): what stands
    /// beside or behind the turntable has to go.
    pub follows_still: bool,
    /// Taking back wrong frames left nothing to know the part's turn by: a Color pass cannot find
    /// its place again by itself.
    pub colour_lost: bool,
    /// The picture moved without a reliable colour anchor while the scan stood still.
    pub weak_print: bool,
}

/// A pose for the next frame from another source (marker or colour tracking).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseHint {
    /// Sensor pose in the world frame (world <- sensor).
    pub pose: Transform,
    pub kind: HintKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HintKind {
    /// A good starting point: tried first, then refined by ICP and validated as usual.
    Prior,
    /// Trusted as is (e.g. solved from markers): no ICP refinement, the frame is fused at this
    /// pose. On the first frame it also defines the world frame.
    Fixed,
}

/// The gate values of one scored fit, for diagnostics ([`Tracker::last_fit`]).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FitScore {
    pub inliers: u32,
    /// The support floor the fit was judged against (`registration_limit`).
    pub limit: u32,
    pub ratio: f32,
    pub rmse_mm: f32,
    pub conflict: f32,
    /// Whether it passed the geometry gates (support, ratio, RMSE, conflict).
    pub passed: bool,
}

/// Diagnostics of the fit the last registered frame was accepted from (or refused with):
/// which start won, the 0-iteration fit scored at a strong colour pose, and how far the
/// accepted pose sits from the colour hint (pivot distance, [`pivot_diff`]). All `None`/
/// default when the frame gave no fit. Instrumentation only (stage S0 of the colour-geometry
/// plan, `docs/reports/2026-12-21-colour-geometry-s1.md`); it changes no decision.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FitDiag {
    /// Inlier ratio of the accepted surface fit, absent for unscored poses.
    pub accepted_ratio: Option<f32>,
    pub loss_reason: Option<&'static str>,
    /// Label of the start the accepted fit came from: "fixed", "hint", "imu", "velocity",
    /// "current", "colour", "keyframe", "keyframe+imu", "fixed_pose" ([`Tracker::apply_fixed_pose`]
    /// path) or "start_world".
    pub start: Option<&'static str>,
    /// Gate values of the 0-iteration fit scored at a strong colour pose, when one was scored.
    pub fixed_fit: Option<FitScore>,
    /// Pivot distance between the accepted pose and the colour hint pose, when a colour hint
    /// existed for the frame.
    pub colour_diff_deg: Option<f32>,
    pub colour_diff_mm: Option<f32>,
    /// Diagnostics of the best joint fit (stage S4), when the joint fit was armed.
    pub joint: Option<JointDiag>,
    /// What the frame's evidence said about that fit; `None` when the joint fit was not armed.
    pub verdict: Option<JointVerdict>,
    /// The best joint fit gives up too many of a strong colour pose's matches: dropped.
    pub colour_disagreed: bool,
    /// How well the surface alone holds that fit ([`Tracker::shape_holds`]).
    pub surface_hold: Option<f32>,
}

/// The difference of two poses about a sensor-frame pivot `p_s`, not about the world origin:
/// the rotation angle of `a * b^-1` in degrees, and the distance between where `a` and `b`
/// place `p_s` in mm. A world-origin translation turns a spin of theta into about
/// `origin distance * theta`, which is why every world-origin gate is about 5x tighter about
/// the turn axis than its constant suggests. Stage S0 of the colour-geometry plan.
pub fn pivot_diff(a: &Transform, b: &Transform, p_s: Vec3) -> (f32, f32) {
    let q = (a.rotation * b.rotation.inverse()).normalize();
    // 2*atan2(|xyz|, |w|): unlike acos(w) this resolves small angles in f32.
    let deg = 2.0 * Vec3::new(q.x, q.y, q.z).length().atan2(q.w.abs()).to_degrees();
    let mm = a.transform_point3(p_s).distance(b.transform_point3(p_s));
    (deg, mm)
}

/// An accepted frame kept with its pose, so the model can be rebuilt without frames the user
/// discards. Points are stored in the sensor frame, thinned to the fusion pitch.
#[derive(Debug, Clone)]
pub struct Keyframe {
    pub id: u64,
    pub pose: Transform,
    pub rmse_mm: f32,
    pub visibility_conflict: f32,
    /// Surface voxels this frame added to the model when it was fused.
    pub new_points: usize,
    pub discarded: bool,
    /// Whether this stored frame is also a keyframe: one the tracker re-locates against, uses as
    /// a seed view and gates the next keyframe on. Pose-led (laser-line) passes store *every*
    /// fused frame, because each shows a new line on the surface, but only frames the scanner
    /// moved far enough for are keyframes. Dense depth passes store only keyframes.
    pub keyframe: bool,
    imu: Option<Quat>,
    centroid: Vec3,
    /// (Read back from a file also those of the fill.)
    points: Vec<PackedPoint>,
    /// The points of the fill of a frame of this session ([`Tracker::set_frame_fill`]), here once they
    /// are worked out.
    fill: Option<Arc<OnceLock<Vec<PackedPoint>>>>,
    /// Coarser registration sample at capture time (sensor frame), so rebuild matches live tracking.
    registration: Vec<PackedPoint>,
    /// Free space this frame observed, so a rebuild carves exactly as live fusion did.
    view: Option<FreeSpaceView>,
    /// Coarse-cell width (`SurfaceFilter::coarse_voxels`) active when this keyframe was captured.
    coarse_voxels: Option<i32>,
    /// See [`Tracker::set_leave_out_still`].
    leave_out_still: bool,
}

#[derive(Debug, Clone, Copy)]
struct PackedPoint {
    p: [f32; 3],
    n: [i8; 3],
}

impl PackedPoint {
    fn new(p: Vec3, n: Vec3) -> Self {
        let q = |v: f32| (v.clamp(-1.0, 1.0) * 127.0).round() as i8;
        Self { p: p.to_array(), n: [q(n.x), q(n.y), q(n.z)] }
    }

    /// A point of the frame's fill ([`Tracker::set_frame_fill`]) is stored with a normal of half
    /// the length: saved keyframes keep their form, and older versions read it as any other point.
    /// A little longer with everything around it seen ([`carve::SeenPixels::all_around`]).
    fn fill(p: Vec3, n: Vec3, all_around: bool) -> Self {
        Self::new(p, n.normalize_or_zero() * if all_around { 0.65 } else { 0.5 })
    }

    fn length2(&self) -> i32 {
        self.n.iter().map(|&v| (v as i32).pow(2)).sum()
    }

    fn is_fill(&self) -> bool {
        (1..95 * 95).contains(&self.length2())
    }

    fn all_around(&self) -> bool {
        (73 * 73..95 * 95).contains(&self.length2())
    }

    fn unpack(&self) -> (Vec3, Vec3) {
        (Vec3::from(self.p), Vec3::new(self.n[0] as f32, self.n[1] as f32, self.n[2] as f32).normalize_or_zero())
    }
}

impl Keyframe {
    /// (Without a fill that is still being worked out: asked right after the frame is stored.)
    pub fn point_count(&self) -> usize {
        self.points.len() + self.fill.as_ref().and_then(|fill| fill.get()).map_or(0, Vec::len)
    }

    /// Whether all its points are there: its fill may still be being worked out.
    pub fn is_complete(&self) -> bool {
        self.fill.as_ref().is_none_or(|fill| fill.get().is_some())
    }

    /// All points; waits for the fill if it is still being worked out (that never waits for a merge).
    fn stored_points(&self) -> impl Iterator<Item = &PackedPoint> + '_ {
        self.points.iter().chain(self.fill.iter().flat_map(|fill| fill.wait()))
    }

    /// Whether the tracker also treats this stored frame as a keyframe (re-location, seed views,
    /// the keyframe gate). Pose-led passes store fused non-keyframe frames too (see the field).
    pub fn is_keyframe(&self) -> bool {
        self.keyframe
    }

    /// See [`Tracker::set_leave_out_still`].
    pub fn leaves_out_still(&self) -> bool {
        self.leave_out_still
    }

    /// The frame's points placed in the world at its pose (e.g. to highlight it).
    pub fn world_points(&self) -> Vec<Point3D> {
        self.oriented()
            .map(|(p, n)| {
                Point3D::new(self.pose.transform_point3(p).to_array()).with_normal((self.pose.rotation * n).to_array())
            })
            .collect()
    }

    fn oriented(&self) -> impl Iterator<Item = (Vec3, Vec3)> + '_ {
        self.stored_points().map(PackedPoint::unpack)
    }

    /// The frame's points and normals in the sensor frame.
    pub fn sensor_points(&self) -> Vec<(Vec3, Vec3)> {
        self.oriented().collect()
    }

    /// What the frame itself measured, without its fill, in the sensor frame. Never waits: the
    /// tracking thread can ask for it right after the frame is stored.
    pub fn measured_points(&self) -> impl Iterator<Item = Vec3> + '_ {
        self.points.iter().filter(|p| !p.is_fill()).map(|p| p.unpack().0)
    }

    /// Mean of the frame's registration sample, sensor frame.
    pub fn centroid(&self) -> Vec3 {
        self.centroid
    }

    /// Whether the frame carries the free space it observed (a rebuild then carves as live
    /// fusion did).
    pub fn has_view(&self) -> bool {
        self.view.is_some()
    }

    /// Coarse-cell width active when the frame was captured, if known.
    pub fn coarse_voxels(&self) -> Option<i32> {
        self.coarse_voxels
    }

    /// IMU orientation when the frame was stored.
    pub fn imu(&self) -> Option<Quat> {
        self.imu
    }

    /// Everything stored about the frame, as plain data (for saving a pass).
    pub fn to_data(&self) -> KeyframeData {
        KeyframeData { points: self.stored_points().map(|p| (p.p, p.n)).collect(), ..self.without_points() }
    }

    /// [`to_data`](Self::to_data) without the points: enough to track against, not to fuse again.
    pub fn without_points(&self) -> KeyframeData {
        KeyframeData {
            id: self.id,
            pose: self.pose,
            rmse_mm: self.rmse_mm,
            visibility_conflict: self.visibility_conflict,
            new_points: self.new_points,
            discarded: self.discarded,
            keyframe: self.keyframe,
            imu: self.imu,
            centroid: self.centroid,
            points: Vec::new(),
            view: self.view.clone(),
            registration: self.registration.iter().map(|p| (p.p, p.n)).collect(),
            coarse_voxels: self.coarse_voxels,
            leave_out_still: self.leave_out_still,
        }
    }

    /// A keyframe from saved data (see [`Tracker::from_keyframes`]).
    pub fn from_data(d: KeyframeData) -> Self {
        Keyframe {
            id: d.id,
            pose: d.pose,
            rmse_mm: d.rmse_mm,
            visibility_conflict: d.visibility_conflict,
            new_points: d.new_points,
            discarded: d.discarded,
            keyframe: d.keyframe,
            imu: d.imu,
            centroid: d.centroid,
            points: d.points.into_iter().map(|(p, n)| PackedPoint { p, n }).collect(),
            fill: None,
            registration: d.registration.into_iter().map(|(p, n)| PackedPoint { p, n }).collect(),
            view: d.view,
            coarse_voxels: d.coarse_voxels,
            leave_out_still: d.leave_out_still,
        }
    }
}

/// Plain data of a [`Keyframe`], for persistence. Points are in the sensor frame; normals are
/// quantised to `i8` (unit vector x 127).
#[derive(Debug, Clone, PartialEq)]
pub struct KeyframeData {
    pub id: u64,
    pub pose: Transform,
    pub rmse_mm: f32,
    pub visibility_conflict: f32,
    pub new_points: usize,
    pub discarded: bool,
    /// Also a keyframe (see [`Keyframe::keyframe`]); `true` for everything saved before
    /// pose-led passes began storing every fused frame.
    pub keyframe: bool,
    pub imu: Option<Quat>,
    pub centroid: Vec3,
    pub points: Vec<([f32; 3], [i8; 3])>,
    pub view: Option<FreeSpaceView>,
    pub registration: Vec<([f32; 3], [i8; 3])>,
    pub coarse_voxels: Option<i32>,
    /// See [`Tracker::set_leave_out_still`]; `false` for everything saved before there was the rule.
    pub leave_out_still: bool,
}

/// A stored view of an existing model a new pass can start from (see [`Tracker::seed_model`]):
/// a keyframe pose in the model's frame, its IMU orientation, and the centroid of what it saw
/// (sensor frame).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeedView {
    pub pose: Transform,
    pub imu: Option<Quat>,
    pub centroid: Vec3,
}

/// Whether a tracker started from a seeded model has registered into it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SeedState {
    /// Not seeded: the first frame defines the world frame.
    None,
    /// Seeded; the first frames are being located in the seed's frame. `attempts` frames failed.
    Pending { attempts: usize },
    /// Located: the tracker's world frame is the seed's frame.
    Registered,
    /// No frame could be located in time; the seed was dropped and the pass has its own frame.
    Abandoned,
}

/// One locating frame's result ([`Tracker::locate_step`]): `(fit, visibility conflict)`.
enum Located {
    /// Confirmed from an independent start: the lock.
    Lock(point_to_plane::AlignResult, f32),
    /// Acceptable, now waiting for the next frame to confirm it.
    Candidate(point_to_plane::AlignResult, f32),
    /// Nothing acceptable (the fit with the most inliers, for the status).
    Nothing(Option<(point_to_plane::AlignResult, f32)>),
}

struct Seed {
    points: Vec<(Vec3, Vec3)>,
    views: Vec<SeedView>,
}

#[derive(Debug, Clone)]
pub struct TrackerConfig {
    /// Grid used to subsample frames and to build the registration model.
    pub registration_voxel_mm: f32,
    /// Grid of the fused output surface.
    pub fusion_voxel_mm: f32,
    /// Coarse-to-fine correspondence gates for ICP.
    pub gates_mm: Vec<f32>,
    pub iterations_per_gate: usize,
    /// A frame is accepted when at least this fraction of its points find the model...
    pub min_inlier_ratio: f32,
    /// ...with at most this RMS point-to-plane residual.
    pub max_rmse_mm: f32,
    /// Inter-frame motion above which the state is reported as `Slow`.
    pub slow_translation_mm: f32,
    pub slow_rotation_rad: f32,
    /// Largest accepted `visibility_conflict` (only checked when a depth map is supplied).
    pub max_visibility_conflict: f32,
    /// An accepted frame becomes a keyframe (stored and fused) once the scanner has moved this
    /// far from the previous keyframe.
    pub keyframe_translation_mm: f32,
    pub keyframe_rotation_rad: f32,
    /// Keyframes tried when re-locating: those whose IMU orientation is within this angle.
    pub relocalize_max_angle_rad: f32,
    pub relocalize_candidates: usize,
    /// Stricter acceptance for re-located poses: a wrong re-location duplicates the object.
    pub relocalize_min_inlier_ratio: f32,
    pub relocalize_max_visibility_conflict: f32,
    /// Largest deviation of a re-located rotation from what the keyframe + IMU predict.
    pub relocalize_max_rotation_error_rad: f32,
    /// Rotation taking IMU-body axes to sensor axes. `None` disables the IMU motion prior.
    pub imu_to_sensor: Option<Quat>,
    /// Quaternion convention of the IMU: `true` if it maps body to world (the usual one).
    pub imu_body_to_world: bool,
    /// A seeded tracker gives up locating itself in the seed after this many frames and continues
    /// in a frame of its own ([`SeedState::Abandoned`]). Never by default: a seeded pass (Same
    /// Position) means the object has not moved, so a pass that cannot find its place keeps
    /// locating and fuses nothing; the user stops it and starts an "Object moved" pass instead.
    /// It used to be 45 frames, after which the pass silently became a pass of its own drawn over
    /// the others (2026-12-10: Same Position with Cross Lines + Marker, whose sparse frames can
    /// never be located in a surface seed).
    pub seed_max_frames: usize,
    pub noise: NoiseConfig,
    /// Fusion rules for dense depth placed by marker poses ([`DenseMarkerFusion`]), once in use
    /// ([`Tracker::use_dense_marker_fusion`]). `None`: the plain dense-depth fusion.
    pub dense_marker: Option<DenseMarkerFusion>,
    /// The joint colour+geometry fit (armed per frame by the pipeline, see
    /// [`JointColourConfig`]).
    pub joint_colour: JointColourConfig,
}

/// Fusion of dense depth (Full-field HD) whose poses come from markers as they are
/// ([`HintKind::Fixed`], no ICP). Such frames are not pulled onto the model, so their pose error
/// (timing, motion blur, marker fit) stays in them: on a handheld Full-field HD + Marker scan of
/// 2026-12-11 the plain fusion stacked the frames into a band about 1 mm thick (std 0.35 mm in
/// 1 mm patches), with loose sheets a few millimetres off. These rules average frames along the
/// normal into one layer, keep only surface several frames saw, carve with a margin matching
/// the measured noise, and keep frames that contradict the model out of it.
#[derive(Debug, Clone, PartialEq)]
pub struct DenseMarkerFusion {
    /// [`SurfaceFilter::merge_along_normal_mm`].
    pub merge_along_normal_mm: f32,
    /// [`SurfaceFilter::min_observations`].
    pub min_observations: u32,
    /// [`NoiseConfig::carve_margin_mm`] for these passes.
    pub carve_margin_mm: f32,
    /// [`NoiseConfig::carve_margin_per_mm`] for these passes.
    pub carve_margin_per_mm: f32,
    /// A frame whose fixed pose sees through more than this share of the model
    /// ([`TrackingStatus::visibility_conflict`]) is followed but not fused.
    pub max_conflict: f32,
    /// Refine the marker pose by a short point-to-plane alignment against the model, kept only
    /// when it converges within this many millimetres / degrees of the marker pose. `None`
    /// takes the marker pose as it is.
    pub refine: Option<(f32, f32)>,
    /// Registration surfels at least this many frames saw are confirmed. A frame refused for its
    /// visibility conflict still carves the registration surfels it sees through that are not
    /// (it fuses nothing and leaves confirmed surface alone). Before, a refused frame carved
    /// nothing, so strays one or two frames left (frames with little depth, such as under bright
    /// room light) refused every later frame that saw through them, for good: on the 2026-12-11
    /// afternoon recording all 113 frames after the lamp went off, the last 18 s of the pass
    /// (docs/reports/2026-12-11-ff-few-points.md).
    pub confirmed_views: u32,
}

impl Default for DenseMarkerFusion {
    fn default() -> Self {
        // Measured on the 2026-12-11 recording against the laser scan of the same scene
        // (docs/reports/2026-12-11-ff-marker-quality.md). The refinement is off: on that
        // recording (2 mm / 1 deg) it took the patch spread 0.25 -> 0.18 mm and the frames'
        // median distance 0.33 -> 0.26 mm, but on the simulator it moved continued-pass poses up
        // to 1.4 mm off the truth where the marker poses were within 0.25 mm.
        Self {
            merge_along_normal_mm: 2.0,
            min_observations: 3,
            carve_margin_mm: 1.0,
            carve_margin_per_mm: 0.003,
            max_conflict: 0.12,
            refine: None,
            confirmed_views: 3,
        }
    }
}

impl DenseMarkerFusion {
    /// `config` with these rules in its noise settings (and remembered in
    /// [`TrackerConfig::dense_marker`]), for a tracker made or rebuilt for such a pass.
    pub fn apply(&self, config: &mut TrackerConfig) {
        config.noise.carve_margin_mm = self.carve_margin_mm;
        config.noise.carve_margin_per_mm = self.carve_margin_per_mm;
        config.noise.surface.merge_along_normal_mm = self.merge_along_normal_mm;
        config.noise.surface.min_observations = self.min_observations;
        config.dense_marker = Some(self.clone());
    }
}

/// Noise suppression (docs/architecture/scan-sessions.md section 6).
#[derive(Debug, Clone, PartialEq)]
pub struct NoiseConfig {
    /// Flying-pixel filter used by [`Tracker::register_depth`] (`None` keeps every pixel).
    pub edge_filter: Option<EdgeFilter>,
    /// Which fused surfels are output.
    pub surface: SurfaceFilter,
    /// Free-space carving with each keyframe's depth image (needs depth with intrinsics).
    pub carve: bool,
    /// A model point is seen through when it lies this far in front of the measured surface...
    pub carve_margin_mm: f32,
    /// ...plus this fraction of the measured depth.
    pub carve_margin_per_mm: f32,
    /// Depth pixels per free-space cell (resolution of the stored free-space views).
    pub carve_block_px: u32,
}

impl Default for NoiseConfig {
    fn default() -> Self {
        Self {
            edge_filter: Some(EdgeFilter::default()),
            surface: SurfaceFilter::default(),
            carve: true,
            carve_margin_mm: 3.0,
            carve_margin_per_mm: 0.005,
            carve_block_px: 4,
        }
    }
}

impl NoiseConfig {
    /// Everything off: every in-range pixel is fused and output (the behaviour before noise
    /// handling, for comparisons).
    pub fn off() -> Self {
        Self { edge_filter: None, surface: SurfaceFilter { enabled: false, ..SurfaceFilter::default() }, carve: false, ..Self::default() }
    }
}

impl Default for TrackerConfig {
    fn default() -> Self {
        Self {
            registration_voxel_mm: 2.5,
            fusion_voxel_mm: 0.5,
            gates_mm: vec![30.0, 15.0, 8.0, 4.0, 2.0],
            iterations_per_gate: 6,
            min_inlier_ratio: 0.4,
            max_rmse_mm: 1.0,
            slow_translation_mm: 25.0,
            slow_rotation_rad: 0.15,
            max_visibility_conflict: 0.12,
            keyframe_translation_mm: 3.0,
            keyframe_rotation_rad: 0.035,
            relocalize_max_angle_rad: 0.55,
            relocalize_candidates: 4,
            relocalize_min_inlier_ratio: 0.5,
            relocalize_max_visibility_conflict: 0.08,
            relocalize_max_rotation_error_rad: 0.17,
            imu_to_sensor: None,
            imu_body_to_world: true,
            seed_max_frames: usize::MAX,
            noise: NoiseConfig::default(),
            dense_marker: None,
            joint_colour: JointColourConfig::default(),
        }
    }
}

/// The widest coarse support cell (fusion voxels) a rebuild accepts from stored keyframes (the
/// default is 4, adapted widths are a few); the project reader limits it the same.
const MAX_COARSE_VOXELS: i32 = 64;
/// Works out a frame's fill ([`Tracker::set_frame_fill`]).
pub type FrameFill = Box<dyn FnOnce() -> PointCloud + Send + Sync>;
/// One stored frame in this many keeps its fill ([`Tracker::set_frame_fill`]).
const FILL_EVERY: u64 = 3;

/// Fills that may be waiting to be worked out (about 7 MB each).
const FILLS_AT_ONCE: usize = 12;
/// Views a seed surfel (surface of an earlier pass) counts as in the registration model.
const SEED_VIEWS: u32 = 1000;
/// Fewest registration surfels a frame needs to be aligned by ICP.
const MIN_ALIGN_SURFELS: usize = 50;
/// The least [`point_to_plane::hold`] at which a view of the object alone has a place by its shape:
/// a simulated round vase has 0.02 to 0.06, a plastic part in two recordings 0.12 to 0.55.
const MIN_SHAPE_HOLD: f32 = 0.08;
/// Turntable turn limit ([`Tracker::set_turntable_turn_limit`]): how far back the platter's turn
/// rate is measured, the rate assumed before a second of it is known, the least rate allowed, and
/// the slack on top (pose noise, a turn that sped up).
const TURN_WINDOW_MS: u64 = 3000;
const TURN_DEFAULT_RATE_DEG_S: f32 = 10.0;
const TURN_MIN_RATE_DEG_S: f32 = 3.0;
const TURN_SLACK_DEG: f32 = 15.0;
const SUPPORT_HISTORY: usize = 20;
const MIN_SUPPORT_HISTORY: usize = 8;
const NATIVE_DEPTH_INLIERS: usize = 300;
/// A pose step of more than [`MAX_QUICK_STEP_MM`] / [`MAX_QUICK_STEP_DEG`] within this long is a
/// jump. Over a longer gap the limits grow in proportion to the elapsed device time
/// ([`quick_step_limits`]), so dropped frames and slow frame rates do not switch the check off.
pub const MAX_QUICK_STEP_MS: u64 = 200;
pub const MAX_QUICK_STEP_MM: f32 = 60.0;
pub const MAX_QUICK_STEP_DEG: f32 = 25.0;
/// Stored views the wide search of a locating frame (Continue Pass) is started from at most; the
/// next group follows on the next frame, so no frame stalls on a long pass (2026-12-26). The fits
/// run on a sample of the frame, so this bounds the work per frame however large the frame is.
const LOCATE_VIEWS_PER_FRAME: usize = 32;
/// Frames after which the turned-frame check is asked again although its pose is still near
/// (point 4, 2026-12-26): a verdict from a partly covered frame must not stay while the frame
/// goes on to show the part's feature. The cost stays bounded: the check runs at the lock
/// attempt only, so at most one re-ask in five frames.
const TURNED_REASK_FRAMES: usize = 5;
/// A gap longer than this makes the last accepted pose stale: it is no evidence about the next one
/// (the scanner may have been covered or paused), so no step limit applies.
pub const STALE_POSE_MS: u64 = 1000;
/// Frames or device time a tracker may be lost before the relative support limit (35 % of the
/// recent median) is lowered to [`LAPSED_LIMIT_SHARE`] of it: a closer, smaller view of the scene
/// may come back, a sliver of the part seen from somewhere else may not.
const RELATIVE_LIMIT_EXPIRY_FRAMES: usize = 12;
const RELATIVE_LIMIT_EXPIRY_MS: u64 = 2000;
/// Share (percent) of the recent median the lowered limit asks. The live failure's frames had
/// 56-123 registration inliers against a baseline of ~564-1700 (3-22 %); a real closer view of
/// the same part keeps clearly more.
const LAPSED_LIMIT_SHARE: usize = 15;
/// After this many lost frames or this much device time without an accepted frame (a long pause)
/// the lowered limit is dropped too and only the absolute floor remains: the scanner may have been
/// carried anywhere, and the lock-out must not be for ever.
const LAPSED_LIMIT_FRAMES: usize = 150;
const LAPSED_LIMIT_MS: u64 = 10_000;
/// Lost frames after which a pass tracked by the joint fit also tries to re-locate.
const JOINT_RELOCATE_AFTER: usize = 3;
/// A pose that only RGB features support must have this many times the support limit.
const COLOUR_ALONE_FACTOR: usize = 2;

fn strong_return(inliers: usize, ratio: f32, reference: usize) -> bool {
    (inliers >= reference.saturating_mul(2) && ratio >= 0.75)
        || (inliers >= reference && ratio >= 0.90)
}

#[test]
fn distant_return_needs_both_model_and_frame_support() {
    assert!(!strong_return(1500, 0.85, 900));
    assert!(strong_return(1500, 0.95, 900));
    assert!(!strong_return(800, 0.95, 900));
    assert!(!strong_return(2000, 0.7, 900));
    assert!(strong_return(1800, 0.8, 900));
}
/// Share (percent) of the last settled support a re-location far from the last accepted pose needs.
const SUPPORT_REFERENCE_SHARE: usize = 35;

/// The step (mm, degrees) that counts as a jump between two accepted poses `dt_ms` of device time
/// apart: the quick-step limits up to [`MAX_QUICK_STEP_MS`], growing in proportion beyond it, and
/// `None` once the earlier pose is stale ([`STALE_POSE_MS`]).
pub fn quick_step_limits(dt_ms: u64) -> Option<(f32, f32)> {
    if dt_ms > STALE_POSE_MS {
        return None;
    }
    let scale = (dt_ms as f32 / MAX_QUICK_STEP_MS as f32).max(1.0);
    Some((MAX_QUICK_STEP_MM * scale, MAX_QUICK_STEP_DEG * scale))
}

fn decisive_recovery(support: usize, floor: usize, competitor: usize) -> bool {
    2 * support >= 3 * floor.max(competitor).max(1)
}

/// A large change in sensor origin or orientation between two poses.
pub fn large_pose_step(previous: &Transform, next: &Transform) -> bool {
    previous.translation.distance(next.translation) > MAX_QUICK_STEP_MM
        || previous.rotation.angle_between(next.rotation).to_degrees() > MAX_QUICK_STEP_DEG
}
/// Spread (mm) a surfel's own observations must reach before a pose-led (laser-line) pass outputs
/// it (`SurfaceFilter::min_view_spread_mm`): the farthest scanner position from the first one plus
/// [`VIEW_ROTATION_MM_PER_RAD`] times the largest viewing-direction change. A wrong line pairing
/// produces a *dense* sheet from one viewpoint that passes the support rule by itself, and it
/// repeats over consecutive frames with a similar pose; only a real surface, which stays put in
/// the world while the scanner moves, gains observations from spread-out viewpoints. The spread is
/// per surfel, not over the neighbourhood: real surface next to a sheet does not vouch for it.
/// 4 mm is above the 3 mm keyframe spacing (`TrackerConfig::keyframe_translation_mm`), so a sheet
/// from one keyframe, or from two at the minimum spacing, is not confirmed. Pose travel rather
/// than frame count: a scanner held still repeats the same wrong pairing for any number of frames.
pub const POSE_LED_MIN_VIEW_SPREAD_MM: f32 = 4.0;
/// A refined marker pose ([`DenseMarkerFusion::refine`]) is kept only when it lowers the
/// point-to-plane RMS against the model to this share of the marker pose's: sliding along flat
/// surface lowers it little, a real offset of the frame a lot.
const REFINE_MIN_GAIN: f32 = 0.9;
/// Fewest registration surfels a frame with a fixed pose (dot pattern, markers) needs to be
/// fused: laser-line frames have a few dozen.
const MIN_FIXED_SURFELS: usize = 10;
/// Along its line, a pose-led (laser-line) frame with a fixed pose is kept even below
/// [`MIN_FIXED_SURFELS`] registration voxels when it covers at least this much surface: a short
/// trace over a small part (5–10 mm is what the scan pattern gives there) is real geometry, and
/// its pose comes from markers, so the voxel count only measured how much of the line happened
/// to fall in view. Dense depth sources never reach this rule (they are not pose-led).
// 10 mm, not 5: on a 79 fps Cross Lines recording (2026-12-10) 5 mm let short stray traces in
// (loose pieces 1.6 % -> 4.0 % of the output points).
pub const MIN_POSE_LED_TRACE_MM: f32 = 10.0;

/// Diagnostic overrides for laser (pose-led) fusion, read once: `SCANCRAFT_LASER_MIN_TRACE_MM`
/// (a large value turns the short-trace rule off) and `SCANCRAFT_LASER_THIN=1` (thin laser frames
/// to the fusion voxel like dense frames).
fn laser_fusion_overrides() -> (f32, bool) {
    static O: std::sync::OnceLock<(f32, bool)> = std::sync::OnceLock::new();
    *O.get_or_init(|| {
        let trace = std::env::var("SCANCRAFT_LASER_MIN_TRACE_MM").ok().and_then(|v| v.parse().ok()).unwrap_or(MIN_POSE_LED_TRACE_MM);
        let thin = std::env::var("SCANCRAFT_LASER_THIN").is_ok_and(|v| v == "1");
        (trace, thin)
    })
}

/// Longest extent of a set of points (bounding-box diagonal), mm: how much surface a line trace
/// spans. Zero for an empty set.
fn trace_length(points: &[(Vec3, Vec3)]) -> f32 {
    let Some(&(first, _)) = points.first() else { return 0.0 };
    let (mut lo, mut hi) = (first, first);
    for (p, _) in points {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    (hi - lo).length()
}

/// How far beside the object (mm) a point (sensor frame) would be seen; 0 on it, or where the picture
/// does not say.
pub type BesideObject = std::sync::Arc<dyn Fn(Vec3) -> f32 + Send + Sync>;

/// For a pose: how many printed points of the object would be on the picture, and how many are. None are
/// expected on a side not seen from there yet.
pub type KnownPrint = std::sync::Arc<dyn Fn(&Transform) -> (usize, usize) + Send + Sync>;

pub struct Tracker {
    pub config: TrackerConfig,
    pub current_pose: Transform,
    pub state: TrackingState,
    /// Pose change between the last two accepted frames (world frame), for prediction.
    velocity: Transform,
    recent: recovery::History,
    returns: recovery::Returns,
    registration_model: point_to_plane::RegistrationModel,
    registration_sampler: voxel_map::FrameSampler,
    fusion_sampler: voxel_map::FrameSampler,
    /// The display surface, merged on a background thread (`fusion.rs`).
    fused: fusion::Fusion,
    lost_frames: usize,
    latest_imu: Option<ImuSample>,
    /// IMU orientation when `current_pose` was last updated.
    imu_at_pose: Option<Quat>,
    keyframes: Vec<Keyframe>,
    next_keyframe_id: u64,
    /// First keyframe id belonging to the present world frame (0 when the pass never started over).
    /// Keyframes with smaller ids were stored in an ended world frame and must not be restored
    /// into this one.
    world_start_keyframe_id: u64,
    /// Which world each stored frame belongs to: from frame id `.0` on (until the next entry),
    /// world `.1`, named by the start it was stored under. Frames before the first entry are of
    /// world 0. Undo can switch the present world back, so ids alone do not say which is which.
    worlds: Vec<(u64, u64)>,
    /// After a re-location, the last confirmed pose and IMU orientation to fall back to if the
    /// next frame does not confirm it. Nothing is fused while this is set.
    unconfirmed: Option<(Transform, Option<Quat>)>,
    /// The pending re-location was taken on the strength of the colour estimate alone (read only
    /// while `unconfirmed` is set): its confirmation then needs separate evidence too.
    unconfirmed_by_colour: bool,
    tentative_ms: Option<u64>,
    tentative_keyframe: Option<u64>,
    /// Pose hint for the frame being registered (set by `register_with`).
    hint: Option<PoseHint>,
    /// Model of earlier passes this pass registers into (see [`seed_model`](Self::seed_model)).
    seed: Option<Seed>,
    seed_state: SeedState,
    /// Set while a frame is registered only to follow the pose (`register_track_only`): nothing
    /// is stored as a keyframe, fused or used to start the model.
    track_only: bool,
    /// Turntable recovery explicitly registers a frame whose prediction may span a gap.
    recovery_only: bool,
    /// Search fits (screened starts, locating fits, look-alike pairs, beside trials) the current
    /// frame has run, reset by [`set_frame_context`](Self::set_frame_context): what the wide
    /// search costs per frame, bounded since 2026-12-26 and asserted by the tests.
    search_fits: std::sync::atomic::AtomicUsize,
    /// Set while a frame of a pose-led depth source is registered (`register_pose_led`): a frame
    /// too sparse to align that has no fixed pose is counted as a frame without a pose instead of
    /// leaving the state as it was.
    pose_led: bool,
    /// Set while a frame is registered by `register_with_fusion`: the points that are fused (and
    /// kept as the keyframe's display points) when the frame becomes a keyframe, instead of the
    /// registered ones.
    fusion_points: Option<Vec<(Vec3, Vec3)>>,
    /// Median depth (mm) of `fusion_points`, for the point spacing of a model that fuses only a
    /// cut of the frame (the registered depth image also holds the desk and the wall).
    fusion_depth_mm: Option<f32>,
    /// What [`set_frame_fill`](Self::set_frame_fill) handed over for the frame being registered.
    fill: Option<FrameFill>,
    /// Set by [`begin_locating`](Self::begin_locating): the tracker holds a model but does not
    /// know where the scanner is (a continued pass). Cleared on the first confirmed lock.
    locating: bool,
    /// While `locating` (or lost on a turntable): whether the part has sides that look alike,
    /// once the incremental check [`alike_check`](Self::alike_check) finished.
    alike: Option<bool>,
    alike_check: Option<recovery::AlikeCheck>,
    /// Whether the finished look-alike check had no stored-view pairs to compare (the stored
    /// views cannot answer whether the sides look alike).
    alike_pairs_empty: std::sync::atomic::AtomicBool,
    /// The turned-frame check's verdict for the pose it ran on, once it ran (point D, 2026-12-26),
    /// and the locating attempt it ran on: asked again after [`TURNED_REASK_FRAMES`] frames, also
    /// when the pose is still near (point 4, 2026-12-26 — a refusal from a partly covered frame
    /// must not stay while the frame goes on to show the feature).
    alike_turned: Option<(Transform, bool, usize)>,
    /// The model's principal axes for the turned-frame check, computed once per model.
    turn_axes: Option<recovery::TurnAxes>,
    turn_axes_done: bool,
    /// While locating (or locating in a seed): a pose that passed the strict gates on the last
    /// frame and waits for the next frame to confirm it. Nothing is fused before.
    locate_candidate: Option<Transform>,
    /// The independent starting pose (a keyframe or seed view, a prior hint) the candidate was
    /// first reached from: tried again on the next frame, so a still scanner can confirm it
    /// without the candidate confirming itself.
    locate_origin: Option<Transform>,
    /// Frames tried while locating, to try a different handful of keyframes on each.
    locate_attempts: usize,
    /// When set (turntable capture with a colour estimator), a fixed pose whose depth
    /// visibility conflict exceeds `config.max_visibility_conflict` is followed but not
    /// fused: a strong colour pose taken from the static background must never enter the
    /// model as "no motion". `None` (the default) leaves fixed poses ungated, as before.
    fixed_conflict_limit: Option<f32>,
    /// Turntable passes ([`set_turntable_turn_limit`](Self::set_turntable_turn_limit)): the
    /// rotations of the frames accepted in the last [`TURN_WINDOW_MS`], to refuse a recovery that
    /// turns faster than the platter can. `None` (handheld) leaves recoveries unlimited.
    turn_history: Option<std::collections::VecDeque<(u64, Quat)>>,
    /// The platter's turn when it was last measured (`recovery.rs`).
    platter: Option<recovery::Platter>,
    /// How long the capture has been paused since the last accepted frame, and since when it is.
    paused_ms: u64,
    pause_from: Option<u64>,
    support_history: std::collections::VecDeque<usize>,
    rebuilding_support: bool,
    /// Median support of the last settled baseline (the history once it held
    /// [`MIN_SUPPORT_HISTORY`] frames), kept while the relative limit has expired or the history
    /// restarted: a re-location far from where the scanner was lost must still reach
    /// [`SUPPORT_REFERENCE_SHARE`] of it ([`Self::reference_limit`]). Replaced once a new baseline
    /// has settled, cleared with the history when the registered domain really changes
    /// ([`Self::clear_support`]).
    support_reference: Option<usize>,
    registration_limit: usize,
    frame_time_ms: Option<u64>,
    /// Device time of the newest frame seen. A frame that waited for its pose is older.
    clock_ms: Option<u64>,
    fusion_frame: Option<u64>,
    report_fusion_frames: bool,
    last_accepted: Option<(u64, Transform)>,
    // While rebuilding the support history after a marginal re-lock, a series
    // of individually plausible steps can walk off the observed surface.
    weak_origin: Option<Transform>,
    slide_hold_ms: Option<u64>,
    colour_pose: bool,
    external_tracking: bool,
    test_colour_recovery: bool,
    /// See [`Tracker::set_object_only`].
    object_only: bool,
    /// See [`Tracker::set_beside_object`].
    beside_object: Option<BesideObject>,
    /// See [`Tracker::set_known_print`].
    known_print: Option<KnownPrint>,
    /// Shares of the known print found again in the last tracked frames.
    print_shares: std::collections::VecDeque<f32>,
    /// See [`Tracker::on_trial`]: so many more frames.
    trial: u8,
    /// See [`recovery::Doubt`].
    doubt: Option<recovery::Doubt>,
    confirmed_relocation: bool,
    recovery_log: Option<String>,
    /// The relative support limit had expired when the frame being registered started: whatever
    /// it accepts is the new baseline (the old frames' support says nothing about this view).
    limit_was_expired: bool,
    /// A marker (fixed) pose refused as a jump away from the last accepted one, with the device
    /// time of its frame: the next pose that agrees with it is taken, so one fast move (or a bad
    /// accepted pose the markers then correct) costs a frame, not [`STALE_POSE_MS`].
    refused_fixed_jump: Option<(u64, Transform)>,
    /// While locating: the first fixed pose, which the next one must agree with before it ends
    /// locating (there is no earlier pose to judge a first one against).
    locate_fixed: Option<(u64, Transform)>,
    /// See [`Tracker::set_place_frames`].
    place_frames: std::sync::Arc<[PlaceFrame]>,
    /// See [`Tracker::add_picture_view`].
    picture_views: Vec<std::sync::Arc<PictureView>>,
    /// See [`Tracker::frames_revision`].
    frames_revision: u64,
    /// See [`Tracker::begin_locating_at_hints`].
    located_by_hints: bool,
    /// Diagnostics of the fit the last registered frame was accepted from (stage S0
    /// instrumentation; reset per frame, never read by the tracking decisions).
    last_fit: FitDiag,
    /// The frame's colour matches for the joint fit (set by the pipeline per frame, cleared
    /// like the hint after the registration).
    colour_constraints: Option<ColourConstraints>,
    /// Armed per frame by the pipeline: the pose comes from the joint colour + geometry fit.
    joint_colour: bool,
    /// See [`Tracker::set_joint_needs_matches`].
    joint_needs_matches: bool,
    /// See [`Tracker::set_joint_return`].
    joint_return: bool,
    /// See [`Tracker::set_shape_must_hold`].
    shape_must_hold: bool,
    /// See [`Tracker::set_colour_must_return`].
    colour_must_return: bool,
    /// What the joint fit remembers of earlier frames.
    joint: joint::JointHistory,
    /// See [`Tracker::set_leave_out_still`].
    leave_out_still: bool,
}

impl Default for Tracker {
    fn default() -> Self {
        Self::new()
    }
}

impl Tracker {
    pub fn new() -> Self {
        Self::with_config(TrackerConfig::default())
    }

    /// The settings it runs with (rules handed over later included).
    pub fn config(&self) -> &TrackerConfig {
        &self.config
    }

    pub fn with_config(config: TrackerConfig) -> Self {
        Self {
            registration_model: point_to_plane::RegistrationModel::new(config.registration_voxel_mm),
            registration_sampler: Default::default(),
            fusion_sampler: Default::default(),
            fused: fusion::Fusion::new(SurfaceModel::new(config.fusion_voxel_mm, config.noise.surface.clone())),
            config,
            current_pose: Transform::default(),
            state: TrackingState::Idle,
            velocity: Transform::default(),
            recent: recovery::History::default(),
            returns: recovery::Returns::default(),
            lost_frames: 0,
            latest_imu: None,
            imu_at_pose: None,
            keyframes: Vec::new(),
            next_keyframe_id: 0,
            world_start_keyframe_id: 0,
            worlds: Vec::new(),
            unconfirmed: None,
            unconfirmed_by_colour: false,
            tentative_ms: None,
            tentative_keyframe: None,
            hint: None,
            seed: None,
            seed_state: SeedState::None,
            track_only: false,
            recovery_only: false,
            search_fits: std::sync::atomic::AtomicUsize::new(0),
            pose_led: false,
            fusion_points: None,
            fusion_depth_mm: None,
            fill: None,
            locating: false,
            alike: None,
            alike_check: None,
            alike_pairs_empty: std::sync::atomic::AtomicBool::new(false),
            alike_turned: None,
            turn_axes: None,
            turn_axes_done: false,
            locate_candidate: None,
            locate_origin: None,
            locate_attempts: 0,
            fixed_conflict_limit: None,
            turn_history: None,
            platter: None,
            paused_ms: 0,
            pause_from: None,
            support_history: Default::default(),
            rebuilding_support: false,
            support_reference: None,
            registration_limit: 0,
            frame_time_ms: None,
            clock_ms: None,
            fusion_frame: None,
            report_fusion_frames: false,
            last_accepted: None,
            weak_origin: None,
            slide_hold_ms: None,
            colour_pose: false,
            external_tracking: false,
            test_colour_recovery: false,
            object_only: false,
            beside_object: None,
            known_print: None,
            print_shares: Default::default(),
            trial: 0,
            doubt: None,
            confirmed_relocation: false,
            recovery_log: None,
            limit_was_expired: false,
            refused_fixed_jump: None,
            locate_fixed: None,
            place_frames: std::sync::Arc::new([]),
            picture_views: Vec::new(),
            frames_revision: 0,
            located_by_hints: false,
            last_fit: FitDiag::default(),
            colour_constraints: None,
            joint_colour: false,
            joint_needs_matches: false,
            joint_return: false,
            shape_must_hold: false,
            colour_must_return: false,
            joint: Default::default(),
            leave_out_still: false,
        }
    }

    /// A tracker holding saved keyframes (e.g. a pass loaded from a project), with its model
    /// rebuilt from the kept ones. Capture can continue from the last kept keyframe.
    pub fn from_keyframes(mut config: TrackerConfig, keyframes: Vec<Keyframe>) -> Self {
        // A keyframe from a damaged file may carry any width: keep it within a sane range.
        if let Some(c) = keyframes.iter().filter_map(|k| k.coarse_voxels).map(|c| c.clamp(1, MAX_COARSE_VOXELS)).max() {
            config.noise.surface.coarse_voxels = config.noise.surface.coarse_voxels.max(c);
        }
        let mut t = Self::with_config(config);
        t.next_keyframe_id = keyframes.iter().map(|k| k.id + 1).max().unwrap_or(0);
        t.keyframes = keyframes;
        t.rebuild();
        t
    }

    /// Starts this (empty) tracker inside an existing model: `points` (with normals) and `views`
    /// are in the model's frame, e.g. the project frame built from earlier passes. The first
    /// frames are located against the model from the stored views; once one is, the tracker's
    /// world frame is the model's frame and tracking continues as usual (the seed stays in the
    /// registration target but is not part of [`fused_points`](Self::fused_points)). If no frame
    /// can be located within `config.seed_max_frames` frames, the seed is dropped and the next
    /// frame defines a world frame of its own ([`SeedState::Abandoned`]).
    ///
    /// Returns false (and does nothing) if the tracker already holds keyframes or `points` is
    /// empty.
    pub fn seed_model(&mut self, points: &[(Vec3, Vec3)], views: &[SeedView]) -> bool {
        if !self.keyframes.is_empty() || points.is_empty() {
            return false;
        }
        let sample = VoxelMap::from_points(self.config.registration_voxel_mm, points.iter().copied().filter(|(_, n)| n.length_squared() > 0.5));
        let points: Vec<(Vec3, Vec3)> = sample.surfels().iter().map(|s| (s.position, s.normal)).collect();
        if points.is_empty() {
            return false;
        }
        self.registration_model.edit().clear();
        for &(p, n) in &points {
            self.registration_model_insert_seed(p, n);
        }
        self.seed = Some(Seed { points, views: views.to_vec() });
        self.seed_state = SeedState::Pending { attempts: 0 };
        self.locate_fixed = None;
        self.clear_support();
        self.last_accepted = None;
        self.state = TrackingState::Lost;
        true
    }

    /// Gives up a seed that never located (a Same Position capture stopped while locating): the
    /// tracker is as if never seeded but [`SeedState::Abandoned`], so a later capture into it
    /// starts in a frame of its own, as the same pass does after a reopen. Nothing happens once
    /// a frame is stored.
    pub fn drop_seed(&mut self) {
        if !matches!(self.seed_state, SeedState::Pending { .. }) || !self.keyframes.is_empty() {
            return;
        }
        self.seed = None;
        self.seed_state = SeedState::Abandoned;
        self.registration_model.edit().clear();
        self.locate_candidate = None;
        self.locate_origin = None;
        self.current_pose = Transform::default();
        self.state = TrackingState::Idle;
    }

    pub fn seed_state(&self) -> SeedState {
        self.seed_state
    }

    /// Makes the tracker find the scanner in the model it holds before it tracks or fuses
    /// anything again: for a pass that is continued (Continue Pass, also of a reopened project).
    /// The scanner has been put down and picked up since the last frame, so the last pose is no
    /// guess to trust: until a frame is located with the strict re-location gates and the next
    /// frame confirms it, frames are `Lost` and nothing is stored or fused
    /// ([`TrackingStatus::locating`]). A fixed pose hint is taken as the lock: the caller passes
    /// only hints in this tracker's frame (`scancraft-pipeline` withholds the others while the
    /// tracker locates). Pose-led (laser-line) frames are located only by such a hint.
    ///
    /// Continue Pass means the object has not moved, only the scanner. Before, a continued pass
    /// went on from the last pose: a marker pass fused its first frames where the previous
    /// session had ended, ten minutes and a moved scanner later (2026-12-10).
    ///
    /// Returns false (and does nothing) without a model to locate against.
    pub fn begin_locating(&mut self) -> bool {
        if self.registration_model.is_empty() {
            return false;
        }
        // Surface the previous session merged in the background is in `fused_points` already
        // (the pass took it from there when it stopped): it is not this session's.
        self.fused.flush();
        let _ = self.fused.take_new();
        self.fused.forget_window();
        self.alike = None;
        self.alike_check = None;
        self.alike_pairs_empty.store(false, std::sync::atomic::Ordering::Relaxed);
        self.alike_turned = None;
        self.turn_axes = None;
        self.turn_axes_done = false;
        self.locating = true;
        self.located_by_hints = false;
        self.locate_candidate = None;
        self.locate_origin = None;
        self.locate_fixed = None;
        self.locate_attempts = 0;
        // The view the scanner finds itself in now need not look like the ones before: no relative
        // support limit from the earlier session (the absolute floor and the locating gates stay).
        self.clear_support();
        self.forget_turn();
        self.last_accepted = None;
        self.unconfirmed = None;
        self.velocity = Transform::default();
        self.lost_frames = 0;
        self.state = TrackingState::Lost;
        true
    }

    /// The pose the next frame is expected at: the last accepted pose moved by the last step
    /// (the constant-velocity guess registration starts from). While lost the velocity is zero.
    pub fn predicted_pose(&self) -> Transform {
        compose(&self.velocity, &self.current_pose)
    }

    /// Frames since the last accepted pose (0 while tracking). A depth source that crops to a
    /// volume at the predicted pose (turntable capture) must widen or drop that crop while
    /// this grows: the predicted pose is frozen at the last accepted one while lost, so the
    /// volume would otherwise stay behind a moving scanner and hide the object from
    /// re-location.
    pub fn lost_frames(&self) -> usize {
        self.lost_frames
    }

    /// True while the last frame re-located the tracker but the next frame has not confirmed
    /// it yet: `current_pose` (and therefore [`predicted_pose`](Self::predicted_pose)) is the
    /// re-location, `lost_frames` is not reset yet, and nothing has been fused from it. A
    /// depth source that crops at the predicted pose must use that pose (not dead reckoning
    /// from before the loss) and keep the crop widened, not dropped, for this frame.
    pub fn has_unconfirmed(&self) -> bool {
        self.unconfirmed.is_some()
    }

    /// True while locating ([`is_locating`](Self::is_locating)) and at least one candidate place
    /// is currently being confirmed.
    pub fn has_locate_candidate(&self) -> bool {
        self.locate_candidate.is_some() || !self.returns.located.is_empty()
    }

    /// The stored keyframes the locating search starts from: one per place the coarsest gate does
    /// not reach from another one. Shared by [`Tracker::view_starts`] and
    /// [`Tracker::locate_sweep_frames`], so the sweep count always matches what the search tries.
    fn spread_views(&self) -> Vec<&Keyframe> {
        let reach = self.config.gates_mm.first().copied().unwrap_or_default();
        let mut spread: Vec<&Keyframe> = Vec::new();
        for kf in self.keyframes.iter().filter(|k| !k.discarded && k.keyframe) {
            let near = |c: &&Keyframe| {
                c.pose.translation.distance(kf.pose.translation) < reach
                    && c.pose.rotation.angle_between(kf.pose.rotation) < 2.0 * self.config.slow_rotation_rad
            };
            if !spread.iter().any(near) {
                spread.push(kf);
            }
        }
        spread
    }

    /// Frames one full sweep of `starts` stored views needs while locating: the search tries
    /// [`LOCATE_VIEWS_PER_FRAME`] starts a frame ([`Tracker::locate_frame`]). The pipeline asks
    /// this through [`Tracker::locate_sweep_frames`] before it changes the platter cut, so it
    /// must say what the search needs, not half of it (point 3, 2026-12-26).
    fn locate_sweep_frames_for(starts: usize) -> usize {
        starts.div_ceil(LOCATE_VIEWS_PER_FRAME)
    }

    /// Frames needed for one full sweep of stored views while locating.
    pub fn locate_sweep_frames(&self) -> usize {
        Self::locate_sweep_frames_for(self.spread_views().len()).max(1)
    }

    /// True while the frames after a longer loss fit somewhere, but no place is confirmed yet
    /// (Feature passes). Unlike [`has_unconfirmed`](Self::has_unconfirmed) the pose is still the
    /// one before the loss: a depth source that crops at the predicted pose must go on as for any
    /// lost frame.
    pub fn has_pending_return(&self) -> bool {
        self.returns.pending()
    }

    /// Turntable colour hand-over gate: while `on`, a fixed pose with a visibility conflict
    /// above `max_visibility_conflict` is followed but never fused (see the field). The
    /// pipeline sets this per frame from whether a turntable capture volume is in force;
    /// handheld passes leave it off.
    pub fn set_fixed_conflict_gate(&mut self, on: bool) {
        self.fixed_conflict_limit = on.then_some(self.config.max_visibility_conflict);
    }

    /// Turntable passes: after a loss, a recovered pose may have turned from the last accepted
    /// one only as far as the platter can turn in the time between (twice the rate measured over
    /// the last accepted frames, at least [`TURN_MIN_RATE_DEG_S`], plus [`TURN_SLACK_DEG`]). A
    /// re-location onto a symmetric view (a box half a turn on) is refused and the frame stays
    /// lost. The pipeline sets this per frame; handheld passes leave it off.
    pub fn set_turntable_turn_limit(&mut self, on: bool) {
        match (on, self.turn_history.is_some()) {
            (true, false) => self.turn_history = Some(Default::default()),
            (false, true) => {
                self.turn_history = None;
                self.platter = None;
            }
            _ => {}
        }
    }

    /// Forgets how the platter turned and any pause: the next frames are not a continuation of the
    /// ones that was measured on. The limit itself stays on.
    fn forget_turn(&mut self) {
        self.platter = None;
        if let Some(history) = &mut self.turn_history {
            history.clear();
        }
        (self.paused_ms, self.pause_from) = (0, None);
    }

    /// The capture was paused between the last frame and the next one: the user may have stopped the
    /// platter for that time. Only the caller knows, frames that are merely missing look the same.
    pub fn note_pause(&mut self) {
        self.pause_from = self.frame_time_ms;
    }

    /// Whether the turn of the platter over the last frames is known (turntable passes).
    #[doc(hidden)]
    pub fn turn_measured(&self) -> bool {
        self.platter.is_some()
    }

    /// How long the capture was paused between the last accepted frame and this one, in ms.
    pub fn paused_ms(&self) -> u64 {
        self.paused_ms
    }

    /// Whether the turntable turn limit refuses `pose` as the recovered pose of this frame.
    fn turn_limit_refuses(&self, pose: &Transform) -> bool {
        let (Some(history), Some(((then, last), now))) = (&self.turn_history, self.last_accepted.zip(self.frame_time_ms)) else {
            return false;
        };
        let rate = match (history.front(), history.back()) {
            (Some(&(t0, q0)), Some(&(t1, q1))) if t1 >= t0 + 1000 => q0.angle_between(q1).to_degrees() / ((t1 - t0) as f32 / 1000.0),
            _ => TURN_DEFAULT_RATE_DEG_S,
        };
        let allowed = (2.0 * rate).max(TURN_MIN_RATE_DEG_S) * now.saturating_sub(then) as f32 / 1000.0 + TURN_SLACK_DEG;
        last.rotation.angle_between(pose.rotation).to_degrees() > allowed
    }

    /// Diagnostics of the fit the last registered frame was accepted from ([`FitDiag`]).
    pub fn last_fit(&self) -> FitDiag {
        self.last_fit
    }

    /// Surface of the frame about to be registered that was measured less well than the rest (Hybrid
    /// HD: what only the dots place). It is fused and stored with the frame, with less weight
    /// ([`SurfaceFilter::fill_weight`]), and takes no part in finding the pose, in the visibility
    /// check or in the registration model. One stored frame in three keeps it: averaging needs no
    /// more, and the points cost time and room. Replaces what an earlier frame left. A model that
    /// does not fuse into one layer ([`SurfaceFilter::one_layer`]) ignores it.
    ///
    /// Called only if the frame is stored and keeps it ([`next_keeps_fill`](Self::next_keeps_fill)).
    pub fn set_frame_fill(&mut self, fill: Option<FrameFill>) {
        self.fill = fill;
    }

    /// Whether the next frame that is stored keeps its fill ([`set_frame_fill`](Self::set_frame_fill)).
    pub fn next_keeps_fill(&self) -> bool {
        self.config.noise.surface.merge_by_column && self.next_keyframe_id % FILL_EVERY == 0
    }

    /// The frame's colour matches for the joint fit (stage S3). Cleared like the hint after
    /// each registration and in [`set_frame_context`](Self::set_frame_context).
    pub fn set_colour_constraints(&mut self, constraints: Option<ColourConstraints>) {
        self.colour_constraints = constraints;
    }

    /// Arm the joint colour+geometry fit for the frame being registered (stage S4).
    pub fn set_joint_colour(&mut self, enabled: bool) {
        self.joint_colour = enabled;
    }

    /// For a continued pass inside a capture volume: a tracked frame without enough colour
    /// matches, whose surface holds its turn, is placed by the plain fit as the first session
    /// placed its frames. The joint fit has nothing to add there, and followed or dropped them.
    pub fn set_joint_needs_matches(&mut self, needs: bool) {
        self.joint_needs_matches = needs;
    }

    /// Lets two pictures that agree bring the joint fit back where no motion is known to check
    /// one picture against (after a pause or a loss).
    pub fn set_joint_return(&mut self, enabled: bool) {
        self.joint_return = enabled;
    }

    /// The frame about to be registered is placed by shape alone in a pass that colour has led: only
    /// what moved places it (the still background would hold it at "no motion"), and a pose its own
    /// surface does not hold is dropped.
    pub fn set_shape_must_hold(&mut self, enabled: bool) {
        self.shape_must_hold = enabled;
    }

    /// Colour has led the pass: once lost, only its matches bring it back. A part that fits its own
    /// shape turned (a square box) would otherwise return on another side.
    pub fn set_colour_must_return(&mut self, enabled: bool) {
        self.colour_must_return = enabled;
    }

    /// Device time and pose source of the frame about to be registered.
    pub fn set_frame_context(&mut self, frame_index: u64, device_ms: u64, colour_pose: bool) {
        self.search_fits.store(0, std::sync::atomic::Ordering::Relaxed);
        self.last_fit = FitDiag::default();
        self.colour_constraints = None;
        self.joint.agreed = false;
        // A device clock that went back (a new session, a reconnect) makes the last accepted pose
        // and the lost-since time meaningless.
        if self.last_accepted.is_some_and(|(ms, _)| device_ms < ms) {
            self.weak_origin = None;
            self.slide_hold_ms = None;
            self.last_accepted = None;
            self.doubt = None;
            self.returns = recovery::Returns::default();
            self.forget_turn();
            self.joint = Default::default();
        } else if self.clock_ms.is_some_and(|ms| device_ms < ms) {
            // Only into the time of a loss: the places found by the old clock go. The last pose and
            // the platter's rate stay. Without them the next frame would take the first side that
            // fits.
            self.returns.forget_places();
        }
        self.clock_ms = Some(device_ms);
        if let Some(from) = self.pause_from.take() {
            self.paused_ms += device_ms.saturating_sub(from);
            self.joint = std::mem::take(&mut self.joint).keep_scene();
        }
        self.context(frame_index, device_ms, colour_pose);
    }

    /// The same for a frame that waited for its pose and is placed now, after newer ones were seen.
    /// Its time is no clock that went back, and a pause noted meanwhile is not over with it.
    pub fn set_waiting_frame_context(&mut self, frame_index: u64, device_ms: u64) {
        self.context(frame_index, device_ms, false);
    }

    /// Whether the current frame's context says that colour may give its pose.
    #[doc(hidden)]
    pub fn frame_has_colour_pose(&self) -> bool {
        self.colour_pose
    }

    fn context(&mut self, frame_index: u64, device_ms: u64, colour_pose: bool) {
        self.last_fit = FitDiag::default();
        self.frame_time_ms = Some(device_ms);
        self.fusion_frame = self.report_fusion_frames.then_some(frame_index);
        self.colour_pose = colour_pose;
        self.registration_limit = 0;
        self.recovery_log = None;
        self.confirmed_relocation = false;
    }

    /// Report completed merges by input frame, independently of display point delivery.
    pub fn report_fusion_frames(&mut self, enabled: bool) {
        self.report_fusion_frames = enabled;
        self.fusion_frame = None;
    }

    /// Set from the pass, even on frames where the estimator has no hint.
    pub fn set_external_tracking(&mut self, external: bool) {
        self.external_tracking = external;
    }

    /// Whether markers or laser lines place the frames of this pass, not its geometry.
    pub fn external_tracking(&self) -> bool {
        self.external_tracking
    }

    /// The frames hold only the scanned object, cut out of its surroundings. After a loss a pass
    /// with Color tracking then finds its place by the object's shape, as Feature does: colour alone
    /// took 15 s to come back, or came back at a wrong place
    /// (`docs/reports/2026-12-26-hand-turned-ai-mask.md` section 7).
    pub fn set_object_only(&mut self, on: bool) {
        self.object_only = on;
    }

    /// Where the colour picture of the next frame shows that the object is not. The depth image often
    /// has nothing beside it (background out of range), and then a side that the pass does not know
    /// was laid on a known one that looks alike, half a turn off, although a quarter of that side would
    /// have stuck out beside the object. `None` for a frame without an outline.
    pub fn set_beside_object(&mut self, beside: Option<BesideObject>) {
        self.beside_object = beside;
    }

    /// The object alone was just found again after a longer loss, or suddenly fits much worse
    /// ([`recovery::Doubt`]). The pose is followed, but these frames are neither stored nor fused: a
    /// wrong place is lost again after a few of them.
    pub fn on_trial(&self) -> bool {
        self.trial > 0 || self.doubt.is_some()
    }

    /// The printed points of the sides seen so far, against those of the next frame. A side with the
    /// shape of another one does not carry its print, and after a loss the part was laid on the wrong one of
    /// two sides that look alike. `None` without colour.
    pub fn set_known_print(&mut self, print: Option<KnownPrint>) {
        self.known_print = print;
    }

    /// Offline comparison only. Never enabled by live capture.
    #[doc(hidden)]
    pub fn test_colour_recovery(&mut self, enabled: bool) {
        self.test_colour_recovery = enabled;
    }

    /// Completed frame merges and their newly visible point counts, including zero-point merges.
    pub fn take_frame_fusion(&self) -> Vec<(u64, usize)> {
        self.fused.take_frame_counts()
    }

    /// Clears the rolling inlier-count history when the tracked geometry domain legitimately
    /// changes size (e.g. switching from whole-scene tracking to an object mask or turntable crop).
    /// The absolute support floor still applies on every frame while the new baseline forms.
    pub fn reset_support_history(&mut self) {
        self.clear_support();
    }

    /// Forgets the support baseline, the reference of the far re-location rule and a pending low
    /// support re-location: the registered domain changed (a new session, a seed, a rebuild, the
    /// mask basis), so what the earlier frames gave says nothing about this view.
    fn clear_support(&mut self) {
        self.returns = recovery::Returns::default();
        self.recent = recovery::History::default();
        self.doubt = None;
        self.rebuilding_support = false;
        self.weak_origin = None;
        self.slide_hold_ms = None;
        self.support_history.clear();
        self.support_reference = None;
    }

    /// Fewest registration surfels a re-location far from the last accepted pose needs: the
    /// relative share of the last settled baseline, which never expires with a lost streak (the
    /// relative limit on the frame itself does, see [`Self::relative_limit_expired`]). A frame that
    /// can only give less is not a re-location at all: it may show a degenerate view as well as a
    /// real, smaller one, and a wrong far pose must never be fused. Ways back: the view near where
    /// the scanner was lost (the absolute floor only), more of the scene in view, or a new
    /// session / seed / mask basis ([`Self::clear_support`]).
    fn reference_limit(&self) -> usize {
        self.support_reference.map_or(0, |median| (median * SUPPORT_REFERENCE_SHARE).div_ceil(100))
    }

    /// The geometric support gate used for this frame. The first view uses its occupied
    /// registration voxels instead of model matches. Fixed marker poses use their own gate.
    pub fn registration_limit(&self) -> usize {
        self.registration_limit
    }

    pub fn confirmed_relocation(&self) -> bool {
        self.confirmed_relocation
    }

    /// Fewest registration surfels a frame must register with. The absolute part is 300 for a
    /// frame whose depth is all valid (what a native 640x512 view of a scene gives), scaled by the
    /// share of valid depth pixels: a turntable crop, a dot-depth crop or the live AI mask zero
    /// most of the image and cannot give more than the part they leave. The share, not the pixel
    /// count, so the floor does not depend on the sensor's resolution (never above 300, never
    /// below [`MIN_ALIGN_SURFELS`]). The relative part is 35 % of the median of the recent accepted
    /// frames; while the tracker is lost it is lowered to 15 % and, much later, dropped
    /// ([`Self::relative_limit_state`]). Far re-locations keep their own limit
    /// ([`Self::reference_limit`]).
    fn minimum_support(&self, depth: Option<&DepthMap>) -> usize {
        let absolute = depth.map_or(MIN_ALIGN_SURFELS, |d| {
            let valid = d.data.iter().filter(|&&v| v != 0).count();
            (valid * NATIVE_DEPTH_INLIERS).div_ceil(d.data.len().max(1)).clamp(MIN_ALIGN_SURFELS, NATIVE_DEPTH_INLIERS)
        });
        let mut history = [0; SUPPORT_HISTORY];
        let count = self.support_history.len();
        for (out, &n) in history.iter_mut().zip(&self.support_history) {
            *out = n;
        }
        let relative = if count >= MIN_SUPPORT_HISTORY {
            let share = match self.relative_limit_state() {
                RelativeLimit::Active if self.rebuilding_support => LAPSED_LIMIT_SHARE,
                RelativeLimit::Active => SUPPORT_REFERENCE_SHARE,
                RelativeLimit::Lowered => LAPSED_LIMIT_SHARE,
                RelativeLimit::Dropped => 0,
            };
            let median = *history[..count].select_nth_unstable(count / 2).1;
            (median * share).div_ceil(100)
        } else {
            0
        };
        absolute.max(relative)
    }

    /// Long enough without an accepted frame that a correct view may look smaller than before
    /// (closer, part of the scene out of the depth window): lost for [`RELATIVE_LIMIT_EXPIRY_FRAMES`]
    /// frames, or [`RELATIVE_LIMIT_EXPIRY_MS`] of device time since the last accepted frame (that
    /// also covers a pause or a stall). The relative support limit then no longer applies; the
    /// absolute floor and the stricter re-lock and confirmation gates still do.
    fn relative_limit_expired(&self) -> bool {
        self.relative_limit_state() != RelativeLimit::Active
    }

    /// How much of the relative limit applies now: all of it, [`LAPSED_LIMIT_SHARE`] of the median
    /// after [`RELATIVE_LIMIT_EXPIRY_FRAMES`] lost frames or [`RELATIVE_LIMIT_EXPIRY_MS`] without
    /// an accepted frame, none after [`LAPSED_LIMIT_FRAMES`] / [`LAPSED_LIMIT_MS`].
    fn relative_limit_state(&self) -> RelativeLimit {
        let since = self.last_accepted.zip(self.frame_time_ms).map(|((ms, _), now)| now.saturating_sub(ms));
        let lost = if self.state == TrackingState::Lost { self.lost_frames } else { 0 };
        if lost >= LAPSED_LIMIT_FRAMES || since.is_some_and(|d| d >= LAPSED_LIMIT_MS) {
            RelativeLimit::Dropped
        } else if lost >= RELATIVE_LIMIT_EXPIRY_FRAMES || since.is_some_and(|d| d >= RELATIVE_LIMIT_EXPIRY_MS) {
            RelativeLimit::Lowered
        } else {
            RelativeLimit::Active
        }
    }

    fn record_acceptance(&mut self, support: Option<usize>) {
        if std::mem::take(&mut self.limit_was_expired) {
            self.support_history.clear();
            self.rebuilding_support = true;
        }
        if let Some(inliers) = support {
            if self.support_history.len() == SUPPORT_HISTORY {
                self.support_history.pop_front();
            }
            self.support_history.push_back(inliers);
            // Don't replace a settled reference with the first few views
            // after occlusion. Keep the lowered share until 12 observations.
            if self.support_history.len() >= 12 {
                self.rebuilding_support = false;
            }
            if self.support_history.len() >= MIN_SUPPORT_HISTORY && !self.rebuilding_support {
                let mut sorted: Vec<usize> = self.support_history.iter().copied().collect();
                let mid = sorted.len() / 2;
                self.support_reference = Some(*sorted.select_nth_unstable(mid).1);
            }
        }
        // The pass's model may have changed since the last loss; check sides anew next time.
        self.alike = None;
        self.alike_check = None;
        self.alike_pairs_empty.store(false, std::sync::atomic::Ordering::Relaxed);
        self.alike_turned = None;
        self.turn_axes = None;
        self.turn_axes_done = false;
        self.refused_fixed_jump = None;
        if let Some(ms) = self.frame_time_ms {
            if !self.pose_led && self.config.dense_marker.is_none() {
                self.recent.push(self.last_accepted, ms, self.current_pose);
            }
            self.last_accepted = Some((ms, self.current_pose));
            let paused = std::mem::take(&mut self.paused_ms) > 0;
            if let Some(history) = &mut self.turn_history {
                // What happened during a pause is no turn of the platter. Its rate is the one from
                // before until the new frames tell another.
                if paused {
                    history.clear();
                }
                history.retain(|&(t, _)| t <= ms && ms - t <= TURN_WINDOW_MS);
                history.push_back((ms, self.current_pose.rotation));
                self.platter = recovery::Platter::measured(history, self.config.keyframe_rotation_rad).or(self.platter);
            }
        }
    }

    /// The pose steps further from the last accepted one than the speed limit allows for the
    /// device time between them ([`quick_step_limits`]).
    fn quick_jump(&self, pose: &Transform) -> bool {
        self.last_accepted.zip(self.frame_time_ms).is_some_and(|((ms, previous), now)| {
            let Some((max_mm, max_deg)) = now.checked_sub(ms).and_then(quick_step_limits) else { return false };
            previous.translation.distance(pose.translation) > max_mm
                || previous.rotation.angle_between(pose.rotation).to_degrees() > max_deg
        })
    }

    /// Whether a fixed (marker) pose agrees with an `earlier` one `(device ms, pose)` within the
    /// speed limit for the device time between them ([`quick_step_limits`]).
    fn fixed_pose_agrees(&self, earlier: Option<(u64, Transform)>, pose: &Transform) -> bool {
        let (Some((ms, previous)), Some(now)) = (earlier, self.frame_time_ms) else { return false };
        let Some((max_mm, max_deg)) = now.checked_sub(ms).and_then(quick_step_limits) else { return false };
        previous.translation.distance(pose.translation) <= max_mm && previous.rotation.angle_between(pose.rotation).to_degrees() <= max_deg
    }

    /// Whether a fit that stayed near the last pose is about as good as one that jumped away
    /// (`inliers` / `rmse_mm` of the jump's fit): at least 90 % of its support and no clearly
    /// rougher. A wrong hint's false minimum fits as well as the truth, so it does not stop the
    /// near fit; a partial minimum the frame slid into after a real jump fits clearly worse.
    fn comparable_to_jump(&self, near: &point_to_plane::AlignResult, inliers: usize, rmse_mm: f32) -> bool {
        near.inliers * 10 >= inliers * 9 && near.rmse_mm <= 2.0 * rmse_mm + 0.1
    }

    /// A strong colour pose (`Fixed`) is separate evidence: a result found without it must agree
    /// with it. A colour `Prior` is only a starting guess and never vetoes.
    fn colour_consistent(&self, pose: &Transform) -> bool {
        !self.colour_pose
            || self.hint.is_none_or(|hint| hint.kind != HintKind::Fixed || self.confirms(pose, &hint.pose))
    }

    /// Whether a pose that only the colour estimate supports (the fit started at it, or scored
    /// at it) may be taken for a re-location or its confirmation: it needs clearly more support
    /// than the limit, and clearly more than the best fit from a start without colour that passed
    /// the geometry gates but disagreed with it (`independent_best`, 0 if there was none). A fit
    /// from a non-colour start that agrees is accepted by itself and never gets here.
    fn colour_alone_accepted(&self, inliers: usize, independent_best: usize) -> bool {
        inliers >= COLOUR_ALONE_FACTOR * self.registration_limit.max(1) && 2 * inliers >= 3 * independent_best
    }

    /// Search fits (screened starts, locating fits, look-alike pairs, beside trials) the current
    /// frame has run since [`set_frame_context`](Self::set_frame_context) reset the count.
    pub fn search_fits(&self) -> usize {
        self.search_fits.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// Counts one search fit of the current frame ([`search_fits`](Self::search_fits)).
    pub(crate) fn count_search_fit(&self) {
        self.search_fits.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }

    /// True while the tracker is finding its place in its model ([`begin_locating`](Self::begin_locating))
    /// or in a seed ([`seed_model`](Self::seed_model), [`SeedState::Pending`]).
    pub fn is_locating(&self) -> bool {
        self.locating || matches!(self.seed_state, SeedState::Pending { .. })
    }

    /// The registration model (world frame, with normals): what a pose estimator with a model of
    /// its own (the dot tracker of Cross Lines + Color) is seeded with to locate in this frame.
    pub fn model_points(&self) -> Vec<(Vec3, Vec3)> {
        self.registration_model.surfels().iter().map(|s| (s.position, s.normal)).collect()
    }

    /// Stored views of the model (kept keyframes and the seed's views), for the same purpose.
    pub fn model_views(&self) -> Vec<SeedView> {
        let mut views: Vec<SeedView> =
            self.keyframes.iter().filter(|k| !k.discarded && k.keyframe).map(|k| SeedView { pose: k.pose, imu: k.imu, centroid: k.centroid }).collect();
        if let Some(seed) = &self.seed {
            views.extend(seed.views.iter().copied());
        }
        views
    }

    /// Stored frames in capture order (discarded ones included, flagged).
    pub fn keyframes(&self) -> &[Keyframe] {
        &self.keyframes
    }

    /// Marks the tracker's next keyframe id as the start of a new world frame (after all earlier
    /// frames were discarded and the pass started over). Older frames must not be restored into
    /// this world frame.
    pub fn mark_world_start(&mut self) {
        self.frames_revision += 1;
        self.world_start_keyframe_id = self.next_keyframe_id;
        self.enter_world(self.next_keyframe_id, self.next_keyframe_id);
    }

    fn enter_world(&mut self, from: u64, world: u64) {
        self.worlds.retain(|w| w.0 < from);
        self.worlds.push((from, world));
    }

    /// The world frame a stored frame belongs to: frames of different worlds have poses that
    /// say nothing about one another.
    pub fn world_of(&self, id: u64) -> u64 {
        self.worlds.iter().rev().find(|w| w.0 <= id).map_or(0, |w| w.1)
    }

    /// What is saved of [`world_of`](Self::world_of): `(first frame id, world)`, by id.
    pub fn worlds(&self) -> &[(u64, u64)] {
        &self.worlds
    }

    /// Restores the saved [`worlds`](Self::worlds), or those of the tracker this one was
    /// rebuilt from.
    pub fn set_worlds(&mut self, mut worlds: Vec<(u64, u64)>) {
        worlds.sort_by_key(|w| w.0);
        // A list kept by a version that does not know it can lag behind the saved start: a start
        // past every entry is added.
        let start = self.world_start_keyframe_id;
        if start > 0 && worlds.iter().all(|w| w.0 < start && w.1 != start) {
            worlds.push((start, start));
        }
        self.worlds = worlds;
    }

    /// First keyframe id belonging to the present world frame (0 when the pass never started over).
    pub fn world_start_keyframe_id(&self) -> u64 {
        self.world_start_keyframe_id
    }

    /// Restores the saved [`world_start_keyframe_id`](Self::world_start_keyframe_id) when loading
    /// or rebuilding a pass.
    pub fn set_world_start_keyframe_id(&mut self, id: u64) {
        self.world_start_keyframe_id = id;
        // A saved start can lie past every stored id (the frames after it are gone).
        self.next_keyframe_id = self.next_keyframe_id.max(id);
        // A pass saved before the list of worlds was: only this start is known.
        if self.worlds.is_empty() && id > 0 {
            self.worlds.push((id, id));
        }
    }

    /// The worlds of a tracker this one was rebuilt from (same frames, same ids).
    pub fn carry_worlds(&mut self, from: &Tracker) {
        self.set_worlds(from.worlds.clone());
        self.set_world_start_keyframe_id(from.world_start_keyframe_id);
    }

    /// Discards or restores one keyframe and rebuilds the model. Returns false for unknown ids.
    pub fn set_discarded(&mut self, id: u64, discarded: bool) -> bool {
        let Some(kf) = self.keyframes.iter_mut().find(|k| k.id == id) else { return false };
        kf.discarded = discarded;
        self.rebuild();
        true
    }

    /// Applies several discard/restore flags with a single rebuild (e.g. undoing a range discard).
    pub fn set_discarded_many(&mut self, flags: &[(u64, bool)]) {
        let mut changed = false;
        for &(id, discarded) in flags {
            if let Some(kf) = self.keyframes.iter_mut().find(|k| k.id == id && k.discarded != discarded) {
                kf.discarded = discarded;
                changed = true;
            }
        }
        if changed {
            self.rebuild();
        }
    }

    /// Removes the frames `ids` for good, as if they had never been stored, then rebuilds.
    pub fn forget_keyframes(&mut self, ids: &[u64]) {
        let before = self.keyframes.len();
        self.keyframes.retain(|k| !ids.contains(&k.id));
        if self.keyframes.len() != before {
            self.picture_views.retain(|v| !ids.contains(&v.frame));
            self.rebuild();
        }
    }

    /// Discards `id` and every keyframe after it (e.g. after the scan drifted), then rebuilds.
    pub fn discard_from(&mut self, id: u64) {
        for kf in self.keyframes.iter_mut().filter(|k| k.id >= id) {
            kf.discarded = true;
        }
        self.rebuild();
    }

    /// Drop only the provisional suffix of an Auto capture. Keep earlier sessions,
    /// the registration seed and monotonically increasing IDs for the tracking log.
    pub fn rollback_capture(&mut self, start: usize) {
        let gone: std::collections::HashSet<u64> = self.keyframes.iter().skip(start).map(|k| k.id).collect();
        self.picture_views.retain(|v| !gone.contains(&v.frame));
        self.keyframes.truncate(start);
        self.fused.flush();
        let _ = self.fused.take_new();
        self.rebuild();
        self.velocity = Transform::default();
        self.lost_frames = 0;
        self.latest_imu = None;
        self.imu_at_pose = None;
        self.locating = false;
        self.begin_locating();
    }

    /// Re-fuses all kept keyframes at their stored poses. Pending new points are dropped and
    /// [`model_revision`](Self::model_revision) increases; callers should replace their copy of the
    /// model with [`fused_points`](Self::fused_points) (or use [`take_update`](Self::take_update)).
    fn rebuild(&mut self) {
        self.frames_revision += 1;
        self.registration_model.edit().clear();
        self.clear_support();
        self.forget_turn();
        self.alike = None;
        self.alike_check = None;
        self.alike_pairs_empty.store(false, std::sync::atomic::Ordering::Relaxed);
        self.alike_turned = None;
        self.turn_axes = None;
        self.turn_axes_done = false;
        self.last_accepted = None;
        self.doubt = None;
        // With no frame left a new world starts, and nothing of the old scene is in it.
        self.joint = if self.keyframes.iter().any(|k| !k.discarded) {
            std::mem::take(&mut self.joint).keep_scene()
        } else {
            Default::default()
        };
        if let Some(seed) = self.seed.take() {
            for &(p, n) in &seed.points {
                self.registration_model_insert_seed(p, n);
            }
            self.seed = Some(seed);
        }
        // Only passes that fuse into one layer have stored a fill apart from the rest.
        let with_fill = self.config.noise.surface.merge_by_column;
        let jobs: Vec<(Vec<(Vec3, Vec3)>, fusion::FuseJob)> = self
            .keyframes
            .iter()
            .filter(|k| !k.discarded)
            .map(|kf| {
                let sample: Vec<(Vec3, Vec3)> = if kf.registration.is_empty() {
                    // (Nothing registers against the fill.)
                    let own = kf.points.iter().filter(|p| !(with_fill && p.is_fill())).map(PackedPoint::unpack);
                    VoxelMap::from_points(self.config.registration_voxel_mm, own)
                        .surfels()
                        .iter()
                        .map(|s| (s.position, s.normal))
                        .collect()
                } else {
                    kf.registration.iter().map(PackedPoint::unpack).collect()
                };
                let (fill, points): (Vec<_>, Vec<_>) = kf.stored_points().copied().partition(|p| with_fill && p.is_fill());
                let job = self.fuse_job(&kf.pose, points.iter().map(PackedPoint::unpack).collect(), fill, kf.view.clone());
                (sample, fusion::FuseJob { leave_out_still: kf.leave_out_still, ..job })
            })
            .collect();
        // Synchronous, after any pending background merges, so the result is deterministic.
        for (sample, job) in &jobs {
            self.registration_model_add(&job.pose, sample, job.view.as_ref());
        }
        let mut model = self.fused.lock();
        model.clear();
        for (_, job) in &jobs {
            fusion::fuse_into(&mut model, job);
        }
        model.refresh();
        self.fused.mark_seen(&mut model);
        self.fused.take_frame_counts();
        let visible = model.len();
        drop(model);
        self.fused.set_visible(visible);
        // Continue from the last kept frame (a pose-led pass stores every fused frame, so this is
        // the latest pose); if none are left, start over with the next frame.
        match self.keyframes.iter().rev().find(|k| !k.discarded) {
            Some(kf) => {
                self.current_pose = kf.pose;
                self.imu_at_pose = kf.imu;
                self.velocity = Transform::default();
                self.state = TrackingState::Lost;
            }
            None => {
                self.current_pose = Transform::default();
                self.state = TrackingState::Idle;
                // A Continue Pass that had not found its place has none left to look for: it would
                // look for it in its own first frame.
                self.locating = false;
                self.located_by_hints = false;
                self.locate_candidate = None;
                self.locate_origin = None;
                self.locate_fixed = None;
                self.returns.located = Default::default();
                // Nothing of this pass is left: locate the next frame in the seed again.
                if self.seed.is_some() {
                    self.seed_state = SeedState::Pending { attempts: 0 };
                    self.state = TrackingState::Lost;
                }
            }
        }
        self.unconfirmed = None;
    }

    /// Records the latest IMU sample; with `imu_to_sensor` configured, the orientation change
    /// since the last accepted frame seeds the next alignment.
    pub fn update_imu(&mut self, imu: ImuSample) {
        if imu.orientation.is_finite() && (imu.orientation.length() - 1.0).abs() < 0.1 {
            self.latest_imu = Some(imu);
        }
    }

    /// Sensor-frame rotation since the last accepted frame, according to the IMU.
    fn imu_rotation_since_pose(&self) -> Option<Quat> {
        let x = self.config.imu_to_sensor?;
        let (q0, q1) = (self.imu_at_pose?, self.latest_imu?.orientation.normalize());
        let body = if self.config.imu_body_to_world { q0.inverse() * q1 } else { q0 * q1.inverse() };
        Some((x * body * x.inverse()).normalize())
    }

    /// The fused surface (world frame): one point per occupied fusion voxel that passes the noise
    /// filter (confident, or supported by its neighbours, and not carved away).
    pub fn fused_points(&self) -> Vec<Point3D> {
        self.fused.lock().points()
    }

    /// The frames from now on show a part on a turntable whose surroundings could not be cropped away:
    /// what stands still in front of the scanner while the part turns is left out of the fused surface
    /// (`docs/reports/2026-12-30-still-crop.md`). The frames are stored whole and tracking does not
    /// change; each stored frame remembers the setting, for a rebuild.
    pub fn set_leave_out_still(&mut self, on: bool) {
        self.leave_out_still = on;
    }

    /// The part's limit found that way, when there is a new one since the last call: of the points already
    /// handed out ([`take_new_points`](Self::take_new_points)), those it does not keep are left out now, and come
    /// again should a later one keep them. Nothing once the scanner was moved in the pass, or the rule switched: then
    /// no single limit holds for all points, and only [`fused_points`](Self::fused_points) is without what stands still.
    pub fn take_still_limit(&self) -> Option<StillLimit> {
        self.fused.take_new_limit()
    }

    /// What the running pass says about the depth window (open-issues 4.29): how far the
    /// turntable's axis stands from the scanner and how far out the part was seen about it,
    /// as of the last frame the background fusion merged. `None` while no axis is known — a
    /// handheld pass never says anything here.
    pub fn part_window(&self) -> Option<PartWindow> {
        self.fused.part_window()
    }

    /// Whether what stands still around the part is left out from where the scanner stands now
    /// ([`set_leave_out_still`](Self::set_leave_out_still)), as of the last merged frame.
    pub fn still_out(&self) -> StillOut {
        self.fused.still_out()
    }

    /// [`take_new_points`](Self::take_new_points) and [`take_still_limit`](Self::take_still_limit)
    /// taken atomically: apply any returned limit to points already in the live view first, then
    /// append the returned points.
    pub fn take_new_points_and_limit(&mut self) -> (Vec<Point3D>, Option<StillLimit>) {
        self.fused.take_new_with_limit()
    }

    /// How many points of the fused surface are left out that way (as of the last merge).
    pub fn still_points_left_out(&self) -> usize {
        self.fused.left_out()
    }

    /// Waits until every keyframe handed to the background fusion is merged into the surface.
    pub fn flush(&self) {
        self.fused.flush();
    }

    /// The fused surface with each surfel's observation count (world frame), e.g. for merging
    /// passes with a confidence filter. Carved and filtered surfels are not included.
    pub fn fused_surfels(&self) -> Vec<Surfel> {
        self.fused.lock().output_surfels()
    }

    /// Surface that became part of [`fused_points`](Self::fused_points) since the previous call
    /// (world frame). Holding the scanner still over already-scanned surface yields nothing.
    ///
    /// Points handed out here can later be withdrawn (carved as noise, or by a keyframe discard);
    /// [`model_revision`](Self::model_revision) increases when that happens. Consumers keeping a
    /// copy should then replace it with `fused_points()`, or simply use
    /// [`take_update`](Self::take_update), which does the bookkeeping.
    ///
    /// Never blocks: points still being merged in the background arrive with a later call
    /// (use [`flush`](Self::flush) first to get everything).
    pub fn take_new_points(&mut self) -> Vec<Point3D> {
        self.fused.take_new()
    }

    /// Increases whenever points already handed out by [`take_new_points`](Self::take_new_points)
    /// were removed from the model (noise carving, keyframe discard / restore).
    pub fn model_revision(&self) -> u64 {
        self.fused.lock().revision()
    }

    /// The change to apply to a consumer's copy of the model since the previous call: new points
    /// to append, or (after a removal) the full model to replace the copy with.
    ///
    /// Only waits for the background merge when a full replacement is due (rare).
    pub fn take_update(&mut self) -> SurfaceUpdate {
        if self.fused.withdrawn_since_seen() {
            let mut model = self.fused.lock();
            self.fused.mark_seen(&mut model);
            SurfaceUpdate::Replace(model.points())
        } else {
            SurfaceUpdate::Append(self.fused.take_new())
        }
    }

    /// The fused surface model (surfel confidences, stored vs. output counts).
    ///
    /// Holds the fusion lock: drop the guard before calling other tracker methods that read the
    /// surface (`fused_points`, `model_revision`, ...), or they wait for it forever.
    pub fn surface(&self) -> std::sync::MutexGuard<'_, SurfaceModel> {
        self.fused.lock()
    }

    /// Registers a depth frame. Preferred over [`register_frame`](Self::register_frame): with the
    /// depth image the tracker can also reject poses that contradict what the sensor sees.
    /// Flying pixels are dropped as configured in [`NoiseConfig::edge_filter`].
    pub fn register_depth(&mut self, depth: &DepthMap, min_mm: f32, max_mm: f32) -> TrackingStatus {
        let cloud = depth.to_point_cloud_with(&BackProjection { min_mm, max_mm, edge: self.config.noise.edge_filter });
        let status = self.register(&cloud, depth.intrinsics.map(|k| (depth, k)));
        self.fill = None;
        status
    }

    /// Registers a sensor-frame point cloud (with normals) without the visibility check.
    pub fn register_frame(&mut self, frame: &PointCloud) -> TrackingStatus {
        let status = self.register(frame, None);
        self.fill = None;
        status
    }

    /// General entry point for any depth source: sensor-frame points with normals, the depth image
    /// they came from if there is one (enables the visibility check), and an optional pose hint
    /// from a marker / colour pose estimator.
    pub fn register_with(&mut self, frame: &PointCloud, depth: Option<&DepthMap>, hint: Option<PoseHint>) -> TrackingStatus {
        self.hint = hint;
        let status = self.register(frame, depth.and_then(|d| d.intrinsics.map(|k| (d, k))));
        self.hint = None;
        self.colour_constraints = None;
        self.fill = None;
        status
    }

    /// Like [`register_with`](Self::register_with), but what is fused is not what is aligned:
    /// `frame` (and `depth`, for the visibility check) find the pose and become the keyframe's
    /// registration sample, while `fuse` (the same frame's points, cut to what the model is
    /// about) is what the fused surface and the keyframe's display points receive. The live AI
    /// mask uses it to track on the whole scene (a scanner moving in a static scene is pinned by
    /// the desk and wall as well as the object) and fuse only the object. An empty `fuse` fuses
    /// nothing from the frame but still tracks and keeps the keyframe.
    pub fn register_with_fusion(&mut self, frame: &PointCloud, depth: Option<&DepthMap>, hint: Option<PoseHint>, fuse: &PointCloud) -> TrackingStatus {
        let points: Vec<(Vec3, Vec3)> =
            fuse.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).filter(|(_, n)| n.length_squared() > 0.5).collect();
        // Sensor frame: +Y is the depth along the optical axis.
        let mut depths: Vec<f32> = points.iter().map(|(p, _)| p.y).filter(|&d| d > 0.0).collect();
        let mid = depths.len() / 2;
        self.fusion_depth_mm = (!depths.is_empty()).then(|| *depths.select_nth_unstable_by(mid, f32::total_cmp).1);
        self.fusion_points = Some(points);
        let status = self.register_with(frame, depth, hint);
        self.fusion_points = None;
        self.fusion_depth_mm = None;
        status
    }

    /// Like [`register_with`](Self::register_with), but only follows the pose: the frame is aligned
    /// against the model that exists, and nothing from it is fused, stored as a keyframe or used
    /// to start a model. For frames whose geometry may not be added (the live AI mask is not
    /// trusted for them) but whose motion the tracker should still see, so the pose chain does
    /// not break. Without a model, or while a seed is still being located, it does nothing.
    pub fn register_track_only(&mut self, frame: &PointCloud, depth: Option<&DepthMap>, hint: Option<PoseHint>) -> TrackingStatus {
        self.fill = None;
        if self.registration_model.is_empty() || self.is_locating() {
            return self.status(0, 0.0, 0.0, None, false);
        }
        self.track_only = true;
        let status = self.register_with(frame, depth, hint);
        self.track_only = false;
        status
    }

    /// Follows a turntable recovery pose with more iterations for the stale initial
    /// guess. The accepted jump cannot be used as the next frame's velocity.
    pub fn register_recovery(&mut self, frame: &PointCloud, depth: Option<&DepthMap>, hint: Option<PoseHint>) -> TrackingStatus {
        self.recovery_only = true;
        let status = self.register_track_only(frame, depth, hint);
        self.recovery_only = false;
        status
    }

    /// Registration for depth sources whose frames are usually too sparse to align on their own
    /// (laser lines): as [`register_with`](Self::register_with) (`fuse`) or
    /// [`register_track_only`](Self::register_track_only), but a frame that is too sparse to align
    /// and has no fixed pose is a frame without a pose ([`skip_frame_as_lost`](Self::skip_frame_as_lost):
    /// `Idle` before the model exists, `Lost` after). Without this the state stayed as it was, so
    /// the app kept saying "Tracking" while no pose came (STATUS B2). An empty `frame` is fine:
    /// a fixed pose is then followed without fusing anything.
    pub fn register_pose_led(&mut self, frame: &PointCloud, depth: Option<&DepthMap>, hint: Option<PoseHint>, fuse: bool) -> TrackingStatus {
        self.require_pose_spread_output();
        self.pose_led = true;
        let status = if fuse { self.register_with(frame, depth, hint) } else { self.register_track_only(frame, depth, hint) };
        self.pose_led = false;
        status
    }

    /// A pose-led pass outputs only surface whose own observations came from spread-out
    /// viewpoints ([`POSE_LED_MIN_VIEW_SPREAD_MM`]). Done once per pass, also for a tracker
    /// rebuilt from saved keyframes (its model is re-evaluated); dense depth sources never come
    /// here and keep exactly the old output.
    fn require_pose_spread_output(&mut self) {
        if self.config.noise.surface.min_view_spread_mm >= POSE_LED_MIN_VIEW_SPREAD_MM {
            return;
        }
        self.config.noise.surface.min_view_spread_mm = POSE_LED_MIN_VIEW_SPREAD_MM;
        let mut model = self.fused.lock();
        model.set_min_view_spread_mm(POSE_LED_MIN_VIEW_SPREAD_MM);
    }

    /// Dense depth placed by marker poses: fuse with `rules` ([`DenseMarkerFusion`]) from now on.
    /// Called by the pipeline before such a pass's frames (once is enough, again changes
    /// nothing); a tracker rebuilt for one gets the rules from its config
    /// ([`DenseMarkerFusion::apply`]). A tracker whose model was started without them (a pass
    /// fused before these rules, continued now) keeps its plain fusion: the observation minimum
    /// would hide surface that was fused one frame per keyframe.
    pub fn use_dense_marker_fusion(&mut self, rules: &DenseMarkerFusion) {
        if self.config.dense_marker.as_ref() == Some(rules) || (self.has_model() && self.config.dense_marker.is_none()) {
            return;
        }
        rules.apply(&mut self.config);
        let mut model = self.fused.lock();
        model.set_dense_rules(rules.merge_along_normal_mm, rules.min_observations);
    }

    /// True once the first frame has started the model (the world frame is defined).
    pub fn has_model(&self) -> bool {
        !self.registration_model.is_empty()
    }

    /// Follows a pose from another source without any geometry: nothing is aligned, fused or
    /// stored. For captures that only want the scanner's path (the marker map capture of the
    /// Global Marker workflow, which keeps markers and no surface). A fixed hint moves the pose
    /// and counts as tracked; a prior or no hint leaves the pose where it was and counts as lost
    /// once anything was tracked (`Idle` before).
    pub fn follow_pose(&mut self, hint: Option<PoseHint>) -> TrackingStatus {
        match hint {
            Some(PoseHint { pose, kind: HintKind::Fixed }) => {
                self.velocity = compose(&pose, &self.current_pose.inverse());
                self.current_pose = pose;
                self.imu_at_pose = self.latest_imu.map(|s| s.orientation.normalize());
                self.unconfirmed = None;
                self.lost_frames = 0;
                self.state = TrackingState::Tracking;
                self.status(0, 0.0, 0.0, None, false)
            }
            _ => {
                if self.state != TrackingState::Idle {
                    self.lost_frames += 1;
                    self.state = TrackingState::Lost;
                }
                self.velocity = Transform::default();
                self.status(0, if self.state == TrackingState::Lost { f32::INFINITY } else { 0.0 }, 0.0, None, false)
            }
        }
    }

    /// Counts a frame as having no pose without trying to align it: for frames whose pose source
    /// (dot pattern, markers) could not place them and whose own geometry is too sparse to be
    /// aligned safely. Nothing is fused. Before the model exists nothing was tracked yet, so the
    /// state stays `Idle` (waiting for a first pose) and no lost frame is counted; after that the
    /// frame is lost.
    pub fn skip_frame_as_lost(&mut self) -> TrackingStatus {
        self.fill = None;
        if self.registration_model.is_empty() {
            self.state = TrackingState::Idle;
            return self.status(0, 0.0, 0.0, None, false);
        }
        self.reject_registration(0, f32::INFINITY, 0.0)
    }

    /// Judge a picture pose *at that pose*. ICP must not slide along a
    /// symmetric surface to turn a failed proposal into a successful one.
    /// A positive first check is reported as relocalized but remains Lost.
    /// The lock itself only re-establishes tracking. Fusion resumes on the
    /// next frame, with its normal crop, fill and keyframe rules.
    pub fn register_picture_return(&mut self, cloud: &PointCloud, depth: Option<&DepthMap>, proposal: Option<Transform>, confirmed: bool) -> TrackingStatus {
        self.check_picture_return(cloud, depth, proposal, confirmed, false)
    }

    /// A Feature return needs the same proof as Color, plus a surface
    /// that constrains the turn even when the print disappears.
    pub fn register_feature_return(&mut self, cloud: &PointCloud, depth: Option<&DepthMap>, pose: Transform, confirmed: bool) -> TrackingStatus {
        self.check_picture_return(cloud, depth, Some(pose), confirmed, true)
    }

    fn check_picture_return(&mut self, cloud: &PointCloud, depth: Option<&DepthMap>, proposal: Option<Transform>, confirmed: bool, feature: bool) -> TrackingStatus {
        // A probe follows a failed registration. Do not count the loss a
        // second time, undo a tentative pose, or replace its diagnostics.
        let Some((pose, d, k)) = proposal.zip(depth).and_then(|(p, d)| Some((p, d, d.intrinsics?))) else {
            return self.status(0, f32::INFINITY, 0., None, false);
        };
        let oriented: Vec<_> = cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal)))
            .filter(|(_, n)| n.length_squared() > 0.5).collect();
        let mut source = self.registration_sampler.sample(self.config.registration_voxel_mm, &oriented);
        let full = source.len();
        if full < MIN_ALIGN_SURFELS || !self.has_model() {
            return self.status(0, f32::INFINITY, 0., None, false);
        }
        let limit = if self.leave_out_still {
            // The same last accepted keyframe must supply the stand on
            // capture and replay, independent of the fusion worker's pace.
            self.fused.flush();
            self.fused.lock().still_limit().cloned()
        } else {
            None
        };
        let unmoved = self.unmoved_points(&source, Some((d, k)));
        if let Some(mask) = &unmoved {
            source = joint::moved_points(&source, Some(mask));
        }
        if let Some(l) = &limit {
            source.retain(|(p, _)| l.keeps(pose.transform_point3(*p)));
        }
        let floor = self.minimum_support(Some(d)).max(self.reference_limit());
        let support = (floor * source.len()).div_ceil(full).max(MIN_ALIGN_SURFELS);
        if source.len() < support {
            return self.status(0, f32::INFINITY, 0., None, false);
        }
        let target = self.registration_model.target();
        if feature && !(self.surface_hold_at(&source, &target, &pose) >= self.config.joint_colour.holds_now) {
            return self.status(0, f32::INFINITY, 0., None, false);
        }
        let r = align(&source, &target, pose, &self.config.gates_mm, 0);
        let c = self.return_conflict(&pose, d, k, limit.as_ref(), unmoved.is_some());
        if r.inliers < support
            || r.inlier_ratio < self.config.relocalize_min_inlier_ratio.max(self.config.min_inlier_ratio)
            || r.rmse_mm > self.config.max_rmse_mm
            || c > self.config.relocalize_max_visibility_conflict.min(self.config.max_visibility_conflict)
        {
            return self.status(r.inliers, r.rmse_mm, c, None, false);
        }
        if !confirmed {
            return self.status(r.inliers, r.rmse_mm, c, None, true);
        }
        self.registration_limit = support;
        self.last_fit = FitDiag::default();
        self.fill = None;
        self.colour_constraints = None;
        self.limit_was_expired = self.relative_limit_expired();
        self.end_locating();
        self.forget_turn();
        self.returns = Default::default();
        self.unconfirmed = None;
        self.weak_origin = None;
        self.confirmed_relocation = true;
        self.current_pose = pose;
        self.imu_at_pose = self.latest_imu.map(|s| s.orientation.normalize());
        self.velocity = Transform::default();
        self.lost_frames = 0;
        self.state = TrackingState::Tracking;
        self.last_accepted = None;
        self.recent = Default::default();
        self.record_acceptance(Some(r.inliers));
        let references = std::mem::take(&mut self.joint.references);
        self.start_joint_history(pose, &source);
        self.joint.references = references;
        self.joint.feature_lock = feature;
        self.status(r.inliers, r.rmse_mm, c, None, false)
    }

    fn reject_registration(&mut self, inliers: usize, rmse: f32, conflict: f32) -> TrackingStatus {
        self.last_fit.loss_reason.get_or_insert(if inliers == 0 { "no_fit" }
            else if conflict > self.config.max_visibility_conflict { "conflict" }
            else if inliers < self.registration_limit { "support" } else { "rejected" });
        if let Some((pose, imu)) = self.unconfirmed.take() {
            self.current_pose = pose;
            self.imu_at_pose = imu;
        }
        self.note_lost_frame();
        self.velocity = Transform::default();
        self.status(inliers, rmse, conflict, None, false)
    }

    /// Counts a frame that was not placed.
    fn note_lost_frame(&mut self) {
        self.lost_frames += 1;
        self.state = TrackingState::Lost;
    }

    /// A frame too sparse to register with (fewer surfels than the support limit). While locating
    /// it is one more frame that did not lock (the candidate waiting for confirmation stays); a
    /// seed that this attempt gives up leaves the tracker `Idle` with no model, not lost.
    fn refuse_sparse_frame(&mut self) -> TrackingStatus {
        if let SeedState::Pending { attempts } = self.seed_state {
            if self.seed_attempt_failed(attempts) {
                return self.status(0, 0.0, 0.0, None, false);
            }
            return self.lost_while_locating(0, f32::INFINITY, 0.0);
        }
        if self.locating {
            return self.lost_while_locating(0, f32::INFINITY, 0.0);
        }
        self.reject_registration(0, f32::INFINITY, 0.0)
    }

    /// Diagnostic for the current frame only. Replay has no application logger.
    pub fn recovery_log(&self) -> Option<&str> {
        self.recovery_log.as_deref()
    }

    fn register(&mut self, frame: &PointCloud, depth: Option<(&DepthMap, PinholeIntrinsics)>) -> TrackingStatus {
        self.recovery_log = None;
        self.last_fit = FitDiag::default();
        let _reg = scancraft_core::prof::span("slam.register");
        self.registration_limit = 0;
        self.limit_was_expired = self.relative_limit_expired();
        self.confirmed_relocation = false;
        self.end_long_doubt();
        let _s = scancraft_core::prof::span("slam.from_points");
        let mut oriented: Vec<(Vec3, Vec3)> = frame
            .points
            .iter()
            .map(|p| (Vec3::from(p.position), Vec3::from(p.normal)))
            .filter(|(_, n)| n.length_squared() > 0.5)
            .collect();
        let mut source = self.registration_sampler.sample(self.config.registration_voxel_mm, &oriented);
        drop(_s);

        // A fixed pose while locating is the lock: the caller hands over only fixed poses in this
        // tracker's frame (a seeded or stored marker map, a dot tracker located in the model).
        if !self.colour_pose && matches!(self.hint, Some(PoseHint { kind: HintKind::Fixed, .. })) && self.is_locating() {
            let pose = self.hint.map(|h| h.pose).unwrap_or_default();
            // The first pose has no earlier one to be judged against (`begin_locating` and
            // `seed_model` forget it): the next must agree with it before anything is placed.
            // Without a device clock there is nothing to agree over, as before.
            let earlier = self.locate_fixed.take();
            if self.frame_time_ms.is_some() && !self.fixed_pose_agrees(earlier, &pose) {
                self.locate_fixed = self.frame_time_ms.map(|ms| (ms, pose));
                return self.lost_while_locating(0, f32::INFINITY, 0.0);
            }
            self.end_locating();
        }

        if source.len() < MIN_ALIGN_SURFELS {
            // Too sparse to align, but a fixed pose (dot pattern, markers) needs no alignment:
            // laser-line frames are this sparse by design. Before, such a frame was dropped
            // without a state change, so the lines were never fused and one frame without a pose
            // left the pass Lost for good (2026-12-04, Cross Lines + Color over USB).
            let fixed = !self.colour_pose && matches!(self.hint, Some(PoseHint { kind: HintKind::Fixed, .. }));
            // A pose-led frame's pose comes from markers: what matters is that the trace covers
            // some surface, not that 10 voxels of it are filled.
            let long_trace = self.pose_led && trace_length(&oriented) >= laser_fusion_overrides().0;
            if fixed && (source.len() >= MIN_FIXED_SURFELS || long_trace) {
                if self.registration_model.is_empty() {
                    return self.start_world(&oriented, &source, depth);
                }
                return self.apply_fixed_pose(&oriented, &source, depth, true);
            }
            // Fewer points still: the pose is known, so follow it, but keep nothing.
            if fixed && !self.registration_model.is_empty() {
                return self.apply_fixed_pose(&oriented, &source, depth, false);
            }
            if self.pose_led && !fixed {
                return self.skip_frame_as_lost();
            }
            if self.is_locating() {
                // Too sparse to locate: still locating (a candidate waiting for confirmation stays),
                // and one more attempt a pending seed gives up on.
                return self.refuse_sparse_frame();
            }
            if fixed && self.registration_model.is_empty() {
                // Placed, but nothing to start the model with: waiting for points, not for a pose
                // (review of 2026-12-06: the app said "Waiting for markers" while they were seen).
                let mut status = self.status(0, 0.0, 0.0, None, false);
                status.pose_without_points = true;
                return status;
            }
            return self.skip_frame_as_lost();
        }

        let marker_fixed = !self.colour_pose && matches!(self.hint, Some(PoseHint { kind: HintKind::Fixed, .. }));
        if !marker_fixed {
            self.registration_limit = self.minimum_support(depth.map(|(d, _)| d));
            if source.len() < self.registration_limit {
                if self.registration_model.is_empty() {
                    return self.status(source.len(), 0.0, 0.0, None, false);
                }
                return self.refuse_sparse_frame();
            }
        }

        if let Some(status) = self.seeded_start(&oriented, &source, depth) {
            return status;
        }

        if self.registration_model.is_empty() {
            self.clear_support();
            return self.start_world(&oriented, &source, depth);
        }

        if scancraft_core::prof::enabled() {
            use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
            static N: AtomicUsize = AtomicUsize::new(0);
            let n = N.fetch_add(1, Relaxed);
            if n % 200 == 0 {
                eprintln!("MODEL frame {n}: source {} surfels, model {} surfels", source.len(), self.registration_model.surfels().len());
            }
        }

        // Candidate starting poses, best first: the IMU rotation applied as an orbit around the
        // observed surface (the object stays where it was in view), constant velocity, and the
        // last pose. If none aligns, re-locate against stored keyframes.
        if let Some(PoseHint { pose, kind: HintKind::Fixed }) = self.hint.filter(|_| marker_fixed) {
            if let Some((max_mm, max_deg)) = self.config.dense_marker.as_ref().and_then(|r| r.refine).filter(|_| !self.pose_led) {
                // A short alignment from the marker pose: kept when it converges near it.
                let target = self.registration_model.target();
                let r = align(&source, &target, pose, &[4.0, 2.0, 1.0], self.config.iterations_per_gate);
                let at_marker = align(&source, &target, pose, &[1.0], 0);
                let step = compose(&r.pose, &pose.inverse());
                if r.inliers >= self.minimum_support(depth.map(|(d, _)| d))
                    && self.accepted(r.inlier_ratio, r.rmse_mm)
                    && r.rmse_mm <= REFINE_MIN_GAIN * at_marker.rmse_mm
                    && step.translation.length() <= max_mm
                    && step.rotation.angle_between(Quat::IDENTITY).to_degrees() <= max_deg
                {
                    self.hint = Some(PoseHint { pose: r.pose, kind: HintKind::Fixed });
                }
            }
            return self.apply_fixed_pose(&oriented, &source, depth, true);
        }

        let target = self.registration_model.target();
        // Earlier frames counted the background among their inliers: the limits take the share of
        // it that is left.
        let (mut whole, mut kept) = (None, 1.0);
        if self.shape_must_hold {
            if let Some(unmoved) = self.unmoved_points(&source, depth) {
                let moved = joint::moved_points(&source, Some(&unmoved));
                kept = moved.len() as f64 / source.len().max(1) as f64;
                whole = Some(std::mem::replace(&mut source, moved));
                self.registration_limit = ((self.registration_limit as f64 * kept) as usize).max(MIN_ALIGN_SURFELS);
                if source.len() < self.registration_limit {
                    return self.reject_registration(0, f32::INFINITY, 0.0);
                }
            }
        }

        // The object alone, tracked by colour: a round or flat view fits anywhere along itself, so
        // only colour can say where it is. Without a colour pose the frame is not placed. This
        // holds while locating (Continue Pass) too: the stored views fit a round part at any
        // turn, and the new session's colour estimator has no keyframes yet to say where it is.
        // As a shape-tracked pass refuses a smooth round part there ("alike"), this one refuses
        // it here, instead of locking by shape alone at a wrong turn and fusing there.
        let colour_object = self.colour_object();
        let shape_holds = !colour_object || point_to_plane::hold(&source) >= MIN_SHAPE_HOLD;
        if !shape_holds && self.hint.is_none() {
            self.last_fit.loss_reason = Some("ambiguous");
            if self.locating {
                return self.lost_while_locating(0, f32::INFINITY, 0.0);
            }
            return self.reject_registration(0, f32::INFINITY, 0.0);
        }

        if self.locating {
            return self.locate_frame(&oriented, &source, depth, &target);
        }

        let iterations = if self.recovery_only {
            self.config.iterations_per_gate.saturating_mul(2)
        } else {
            self.config.iterations_per_gate
        };
        // Starting poses, best first, each with whether it starts at a strong colour pose.
        let colour_hint = self.hint.filter(|h| self.colour_pose && h.kind == HintKind::Fixed);
        let mut guesses: Vec<(Transform, bool, &str)> = Vec::with_capacity(4);
        if let Some(hint) = self.hint {
            guesses.push((hint.pose, colour_hint.is_some(), "hint"));
        }
        if let Some(delta) = self.imu_rotation_since_pose() {
            let pivot = source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len() as f32;
            let rotation = (self.current_pose.rotation * delta).normalize();
            let translation = self.current_pose.transform_point3(pivot) - rotation * pivot;
            guesses.push((Transform { rotation, translation, scale: Vec3::ONE }, false, "imu"));
        }
        // Where its shape holds, colour only says where to start: placed by colour alone, the two
        // sides of a turned part came out 2.4 to 3.9 degrees crooked (by shape 0.3 to 1.2).
        let shape_leads = colour_object && shape_holds && self.lost_frames == 0 && self.unconfirmed.is_none();
        let settle = depth.is_some() && (self.geometry_motion() || shape_leads);
        if self.state != TrackingState::Lost {
            let prediction = self.frame_time_ms.filter(|_| settle).and_then(|now| self.recent.predict(now, 2));
            guesses.push((prediction.unwrap_or_else(|| compose(&self.velocity, &self.current_pose)), false, "velocity"));
        }
        guesses.push((self.current_pose, false, "current"));

        let mut best: Option<(point_to_plane::AlignResult, f32)> = None;
        let mut keep_best = |r: point_to_plane::AlignResult, c: f32| {
            if best.as_ref().is_none_or(|(b, _)| r.inliers > b.inliers) {
                best = Some((r, c));
            }
        };
        let mut accepted: Option<(point_to_plane::AlignResult, f32, bool, &str)> = None;
        let confirming = self.unconfirmed.is_some();
        let gap_depth = depth.filter(|_| shape_holds && self.missed_input());
        let gap = gap_depth.is_some();
        let mut turned_by_hand = false;
        let stale_gap = gap && self.last_accepted.zip(self.frame_time_ms)
            .is_some_and(|((ms,_),now)| now.saturating_sub(ms)>STALE_POSE_MS);
        if !stale_gap { self.returns.clear_pending(); }
        if let Some(view) = gap_depth {
            let mut alike_check = self.alike_check.take();
            let mut search = self.recover_gap(&source, &target, view, &mut alike_check);
            self.alike_check = alike_check;
            let found = if stale_gap {
                self.choose_return(&mut search)
            } else {
                search.places.first().copied()
            };
            let Some(recovery::Fit { result: r, conflict: c, .. }) = found else {
                self.last_fit.loss_reason = Some(search.reason);
                let mut status = self.reject_registration(search.inliers, search.rmse, search.conflict);
                status.only_flat = search.reason == "flat";
                // Found, but only by this frame: the tracker's own pose stays at the last accepted
                // view until a second frame agrees.
                status.relocalized = search.reason == "confirming";
                return status;
            };
            // Turntable recovery-only frames already withhold fusion. A
            // unique, non-stale fit can guide the next frame's crop.
            let tentative = !stale_gap && !confirming && (self.lost_frames != 0 ||
                self.last_accepted.zip(self.frame_time_ms).is_some_and(|((ms,p), now)|
                    now.saturating_sub(ms) > STALE_POSE_MS || (!self.recovery_only && large_pose_step(&p, &r.pose))));
            accepted = Some((r, c, tentative, "gap"));
            guesses.clear();
            // Found among all sides after a pause: the platter's rate says nothing about it.
            turned_by_hand = search.any_turn && self.paused_ms > 0;
        }
        let relock_ratio = self.config.relocalize_min_inlier_ratio.max(self.config.min_inlier_ratio);
        let relock_conflict = self.config.relocalize_max_visibility_conflict.min(self.config.max_visibility_conflict);
        let returning = self.lost_frames > 0;
        let stale_return = returning && (self.relative_limit_expired()
            || self.last_accepted.zip(self.frame_time_ms).is_some_and(|((ms, _), now)| now.saturating_sub(ms) > STALE_POSE_MS));
        let (ratio, conflict) = if confirming || returning {
            (relock_ratio, relock_conflict)
        } else {
            (self.config.min_inlier_ratio, self.config.max_visibility_conflict)
        };
        // The joint colour + geometry fit decides the frame. The chain below only runs to
        // re-locate a pass it could not place for a few frames, and what it finds needs the same
        // evidence (`joint_vouches`).
        let mut joint = self.joint_colour && self.colour_pose && !self.recovery_only;
        if joint && self.joint_needs_matches && self.lost_frames == 0 && self.unconfirmed.is_none() {
            let matches = self.colour_constraints.as_ref().map_or(0, |c| c.obs.len());
            let at = self.current_pose;
            // (A round or flat part without matches stays with the joint fit, which drops it.)
            joint = matches >= self.config.joint_colour.weak_proposal_inliers || !self.shape_holds_at(&source, &target, &at);
        }
        let mut joint_misfit = None;
        if joint {
            if let Some((r, c, label, misfit)) = self.joint_frame(&source, &target, depth) {
                joint_misfit = Some(misfit);
                self.unconfirmed = None;
                accepted = Some((r, c, false, label));
            } else if self.lost_frames < JOINT_RELOCATE_AFTER {
                return self.reject_registration(0, f32::INFINITY, 0.0);
            }
        }
        let confirming = self.unconfirmed.is_some();
        // A strong RGB pose can preserve tangential motion ICP cannot see. Score it at that
        // pose before falling back to ICP, which may use the same estimate as a starting guess.
        let fixed_fit = colour_hint
            .filter(|_| !shape_leads && !(joint && accepted.is_some()))
            .map(|h| (align(&source, &target, h.pose, &self.config.gates_mm, 0), true, "fixed"));
        if joint && accepted.is_some() {
            // The joint fit placed the frame.
            guesses.clear();
        }
        let mut jump_candidate: Option<(point_to_plane::AlignResult, f32, &str)> = None;
        // Support (inliers, RMSE) of the best fit that passed the geometry gates but jumped.
        // The last field: the fit started at a strong colour pose (separate evidence).
        let mut jump_fit: Option<(usize, f32, bool)> = None;
        // Fits that only the colour estimate vouches for (started or scored at it) and that would
        // confirm or re-lock: taken only with clearly more support than any fit from a start
        // without colour (`colour_alone_accepted`), never because they agree with themselves.
        let mut colour_candidates: Vec<(point_to_plane::AlignResult, f32, bool, &str)> = Vec::new();
        // Most inliers of a fit from a start without colour that passed the geometry gates but was
        // not taken (it disagreed with the colour pose, or was a jump).
        let mut independent_best = 0usize;
        // A far re-location needs the share of the last settled support ([`Self::reference_limit`]),
        // however long the tracker has been lost.
        let reference_limit = (self.reference_limit() as f64 * kept) as usize;
        // The pending re-location rests on the colour estimate alone: every start derived from its
        // pose (the pose itself, the IMU or velocity step from it) only repeats it.
        let confirming_colour = confirming && self.unconfirmed_by_colour;
        let local_fit = if settle { point_to_plane::settled } else { align };
        let fits = fixed_fit
            .into_iter()
            .chain(guesses.into_iter().map(|(g, colour, start)| (local_fit(&source, &target, g, &self.config.gates_mm, iterations), colour, start)));
        for (r, colour_start, start) in fits {
            let c = depth.map_or(0.0, |(d, k)| self.visibility_conflict(&r.pose, d, k));
            let quick_jump = self.quick_jump(&r.pose);
            let large_lost_step = self.state == TrackingState::Lost && self.last_accepted.is_some_and(|(_, p)| large_pose_step(&p, &r.pose));
            let colour_ok = self.colour_consistent(&r.pose);
            let motion_ok = if confirming {
                self.follows_tentative(&r.pose) && colour_ok
            } else {
                !quick_jump && !large_lost_step && !stale_return && (!returning || colour_ok)
            };
            let geo_ok = r.inliers >= self.registration_limit
                && r.inlier_ratio >= ratio
                && r.rmse_mm <= self.config.max_rmse_mm
                && c <= conflict
                && self.imu_consistent(&r.pose);
            if start == "fixed" {
                // Diagnostics (S0): the gate values of the 0-iteration fit scored at the
                // strong colour pose.
                self.last_fit.fixed_fit = Some(FitScore {
                    inliers: r.inliers as u32,
                    limit: self.registration_limit as u32,
                    ratio: r.inlier_ratio,
                    rmse_mm: r.rmse_mm,
                    conflict: c,
                    passed: geo_ok,
                });
            }
            let geo_ok = geo_ok && !((confirming || returning) && depth.is_some_and(|d| self.picture_refuses(&r.pose, d).is_some()));
            if geo_ok && motion_ok {
                if (colour_start || confirming_colour) && confirming {
                    colour_candidates.push((r, c, false, start));
                } else if jump_fit.is_some_and(|(inliers, rmse, strong)| strong || !self.comparable_to_jump(&r, inliers, rmse)) {
                    // A fit that stayed near the last pose, next to a jump that carried separate
                    // evidence (a strong colour pose), or that fell short of the jump's fit (a
                    // partial minimum the frame slid into): no proof the frame stayed where it
                    // was, so it does not decide - re-location does. It still counts as support
                    // that does not agree with a colour-only candidate, and the remaining starts
                    // are still tried.
                    if !colour_start {
                        independent_best = independent_best.max(r.inliers);
                    }
                    keep_best(r, c);
                    continue;
                } else {
                    if settle && !confirming && !returning {
                        // Velocity proposes a start only. A pause or reversal
                        // can give the stationary start better evidence.
                        // Rank on the same noise scale as the finest ICP gate.
                        // The rejection ceiling gives too much weight to a few
                        // extra correspondences on a partial or moving surface.
                        let gate = self.config.gates_mm.last().copied().unwrap_or(1.);
                        let noise = point_to_plane::huber_scale(gate) as f32;
                        if accepted.is_none_or(|(old, oc, ..)| recovery::evidence(&r, c, noise) > recovery::evidence(&old, oc, noise)) {
                            accepted = Some((r, c, false, start));
                        }
                        // The second start is for a frame that the first one does not explain as
                        // well as usual, and for a velocity that an uneven interval may spoil.
                        if self.returns.usual(r.rmse_mm) && self.recent.on_time(self.frame_time_ms) {
                            break;
                        }
                        continue;
                    }
                    accepted = Some((r, c, false, start));
                    break;
                }
            } else if geo_ok && !colour_start {
                independent_best = independent_best.max(r.inliers);
            }
            if !confirming && geo_ok && quick_jump {
                // Geometry confirmed a pose beyond the speed limit for the device time since the
                // last accepted one (a false minimum started from a wrong hint looks like this):
                // not taken, but the remaining starts may still track the frame. Without one the
                // frame goes to re-location, which needs a confirming frame.
                if jump_fit.is_none_or(|(inliers, ..)| r.inliers > inliers) {
                    jump_fit = Some((r.inliers, r.rmse_mm, colour_start));
                }
                keep_best(r, c);
                continue;
            }
            if !confirming && (large_lost_step || stale_return) && !quick_jump
                && r.inliers >= self.registration_limit
                && r.inlier_ratio >= relock_ratio
                && r.rmse_mm <= self.config.max_rmse_mm
                && c <= relock_conflict
                && colour_ok
                && self.imu_consistent(&r.pose)
            {
                if large_lost_step && r.inliers < reference_limit {
                    // Too little support for a far re-location.
                } else if colour_start {
                    colour_candidates.push((r, c, true, start));
                } else if jump_candidate.as_ref().is_none_or(|(b, ..)| r.inliers > b.inliers) {
                    jump_candidate = Some((r, c, start));
                }
            }
            keep_best(r, c);
        }
        // Re-location is only tried from a settled state, not to confirm a previous re-location.
        // Re-locating tries several keyframes (each a full alignment) and can take longer than a
        // frame interval; while lost, try it on every third frame only so the app keeps up.
        // A colour-only candidate is never judged against an unmeasured independent fit: it is
        // taken only on a frame where the starts without colour ran (`relocation_ran`, so on the
        // same cadence as any re-location, not on every lost frame), and the confirmation of a
        // colour-only re-location has them run on its one frame.
        let relocate_now = self.state != TrackingState::Lost || self.lost_frames % 3 == 0 || confirming_colour;
        let mut relocation_ran = false;
        let mut seed_id = None;
        if accepted.is_none() && (self.unconfirmed.is_none() || confirming_colour) {
            if let Some((r, c, start)) = jump_candidate {
                accepted = Some((r, c, true, start));
            } else if relocate_now {
                relocation_ran = true;
                let guesses = colour_hint
                    .map(|h| (h.pose, false, true, None))
                    .into_iter()
                    .chain(self.relocalization_guesses(&source).into_iter().map(|(g, imu, id)| (g, imu, false, Some(id))));
                for (guess, imu_predicted, colour_start, id) in guesses {
                    let start = if colour_start { "colour" } else if imu_predicted { "keyframe+imu" } else { "keyframe" };
                    let r = align(&source, &target, guess, &self.config.gates_mm, iterations);
                    let c = depth.map_or(0.0, |(d, k)| self.visibility_conflict(&r.pose, d, k));
                    let rotation_ok = !imu_predicted
                        || r.pose.rotation.angle_between(guess.rotation) <= self.config.relocalize_max_rotation_error_rad;
                    // A stored view can explain the geometry while being unreachable in time.
                    // Exclude that start before it can win or become a tentative colour fit.
                    if self.quick_jump(&r.pose) {
                        keep_best(r, c);
                        continue;
                    }
                    let geo_ok = r.inliers >= self.registration_limit
                        && r.inlier_ratio >= relock_ratio
                        && r.rmse_mm <= self.config.max_rmse_mm
                        && c <= relock_conflict
                        && rotation_ok;
                    // Far from the last accepted pose the support must reach the reference limit.
                    let far = self.last_accepted.is_none_or(|(_, p)| large_pose_step(&p, &r.pose));
                    let low = !confirming_colour && far && r.inliers < reference_limit;
                    if geo_ok && low {
                        // Refused: the frame can show a degenerate view (a wall, a sliver) as well
                        // as a real, smaller one, and a far wrong pose must never be fused.
                    } else if geo_ok && colour_start {
                        if self.colour_consistent(&r.pose) {
                            colour_candidates.push((r, c, !confirming_colour, start));
                        }
                    } else if geo_ok && confirming_colour && self.colour_consistent(&r.pose) && self.follows_tentative(&r.pose) {
                        // A start from a stored keyframe, independent of the colour pose, lands
                        // where the colour re-location is: that confirms it.
                        accepted = Some((r, c, false, start));
                        break;
                    } else if geo_ok && !confirming_colour && self.colour_consistent(&r.pose) {
                        seed_id = id;
                        accepted = Some((r, c, true, start));
                        break;
                    } else if geo_ok {
                        independent_best = independent_best.max(r.inliers);
                    }
                    keep_best(r, c);
                }
            }
        }
        let mut accepted_by_colour = false;
        if accepted.is_none() && (relocation_ran || (self.unconfirmed.is_some() && !confirming_colour)) {
            // The colour-only candidate with the most support, if it clears the bar.
            let wanted_relock = self.unconfirmed.is_none();
            let candidate = colour_candidates.into_iter().filter(|&(_, _, relock, _)| relock == wanted_relock).max_by_key(|(r, ..)| r.inliers);
            if let Some((r, c, relock, start)) = candidate.filter(|(r, ..)| self.colour_alone_accepted(r.inliers, independent_best)) {
                accepted = Some((r, c, relock, start));
                accepted_by_colour = true;
            }
        }

        let Some((result, conflict, relocalized, start)) = accepted else {
            let (inliers, rmse, conflict) = best.map_or((0, f32::INFINITY, 0.0), |(r, c)| (r.inliers, r.rmse_mm, c));
            return self.reject_registration(inliers, rmse, conflict);
        };
        if joint && !start.starts_with("joint") {
            joint_misfit = self.joint_vouches(&source, &target, depth, &result.pose);
            if joint_misfit.is_none() {
                return self.reject_registration(result.inliers, result.rmse_mm, conflict);
            }
        }
        if self.shape_must_hold && !self.shape_holds_at(&source, &target, &result.pose) {
            return self.reject_registration(result.inliers, result.rmse_mm, conflict);
        }
        if self.colour_must_return && (self.lost_frames > 0 || self.unconfirmed.is_some()) && !self.colour_supports(&source, depth, &result.pose) {
            return self.reject_registration(result.inliers, result.rmse_mm, conflict);
        }

        // The fit seeded by a tentative pose can reproduce the same false minimum.
        // Challenge it from the saved pre-loss pose, even without colour or an IMU.
        if let Some((before, _)) = self.unconfirmed.filter(|_| !gap) {
            let near = align(&source, &target, before, &self.config.gates_mm, iterations);
            let near_conflict = depth.map_or(0.0, |(d, k)| self.visibility_conflict(&near.pose, d, k));
            let credible = near.rmse_mm <= self.config.max_rmse_mm && near_conflict <= relock_conflict
                && near.inlier_ratio >= relock_ratio && self.imu_consistent(&near.pose);
            let agrees = credible && near.inliers >= self.registration_limit && self.same_fit(&near.pose, &result.pose);
            // Without agreement, require at least 50% more support than the best
            // competing fit AND the frame floor. Never let a weak near tie win.
            let competitor = independent_best.max(if credible { near.inliers } else { 0 });
            let far = large_pose_step(&before, &result.pose);
            let floor = if far { reference_limit.max(self.registration_limit) } else { self.registration_limit };
            // After a long gap, multiple stored starts can land on the same
            // repeated surface. Require a clear majority of the old model's
            // usual support and of this frame before accepting that jump.
            if far && !agrees && !strong_return(result.inliers, result.inlier_ratio, reference_limit) {
                return self.reject_registration(result.inliers, result.rmse_mm, conflict);
            }
            let margin = decisive_recovery(result.inliers, floor, competitor);
            if !agrees && !margin {
                // A close return can look quite different after occlusion. Require
                // agreement from another stored view, never the seed used to relock.
                // For short displacements also try recent absolute camera poses:
                // centroid shifts bias the ordinary guesses when most of the
                // image disappears during an occlusion.
                let recent = self.keyframes.iter().rev()
                    .filter(|k| !far && !k.discarded && k.keyframe)
                    .take(self.config.relocalize_candidates)
                    .map(|k| (k.pose, false, k.id));
                // Ordinary retrieval deliberately skips adjacent views. For a
                // short return, challenge it from the skipped views too, centring
                // each start on its own observed patch rather than the tentative pose.
                let centroid = source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len() as f32;
                let adjacent = self.keyframes.iter().rev()
                    .filter(|k| !far && !k.discarded && k.keyframe)
                    .filter(|k| self.tentative_keyframe.is_some_and(|id| id.abs_diff(k.id) <= 4))
                    .map(|k| {
                        let translation = k.pose.transform_point3(k.centroid) - k.pose.rotation * centroid;
                        (Transform { translation, ..k.pose }, false, k.id)
                    });
                let orbit = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z]
                    .into_iter().take(if far { 0 } else { 6 }).map(|axis| {
                        let rotation = before.rotation * Quat::from_axis_angle(axis, self.config.slow_rotation_rad);
                        let translation = before.transform_point3(centroid) - rotation * centroid;
                        (Transform { rotation, translation, scale: Vec3::ONE }, false, u64::MAX)
                    });
                let supported = result.inliers >= floor && recent.chain(adjacent).chain(orbit).chain(self.relocalization_guesses(&source)).any(|(guess, imu, id)| {
                    if Some(id) == self.tentative_keyframe {
                        return false;
                    }
                    let fit = align(&source, &target, guess, &self.config.gates_mm, iterations);
                    fit.inliers >= floor && fit.inlier_ratio >= relock_ratio && fit.rmse_mm <= self.config.max_rmse_mm
                        && (!imu || fit.pose.rotation.angle_between(guess.rotation) <= self.config.relocalize_max_rotation_error_rad)
                        && self.same_fit(&fit.pose, &result.pose) && self.colour_consistent(&fit.pose)
                        && depth.is_none_or(|(d, k)| self.visibility_conflict(&fit.pose, d, k) <= relock_conflict)
                });
                if !supported {
                    return self.reject_registration(result.inliers, result.rmse_mm, conflict);
                }
            }
        }

        if !self.pose_led && depth.is_some() && self.slide_risk(&result.pose, conflict) {
            return self.reject_registration(result.inliers, result.rmse_mm, conflict);
        }
        if (relocalized || confirming || self.lost_frames != 0) && !turned_by_hand && self.turn_limit_refuses(&result.pose) {
            log::info!("recovery refused time={:?}: turns faster than the turntable", self.frame_time_ms);
            return self.reject_registration(result.inliers, result.rmse_mm, conflict);
        }
        if let Some(misfit) = joint_misfit {
            if self.joint_return && self.last_fit.verdict == Some(JointVerdict::Decided) {
                self.try_shape_return(&target, &result.pose);
            }
            self.commit_joint(result.pose, misfit);
        }
        // Diagnostics (S0): which start won, and how far the accepted pose sits from the
        // colour hint about the registration sample's centroid (the pivot), not the world
        // origin. Read by tests and the replay's colour_diag.csv only.
        self.last_fit.start = Some(start);
        self.last_fit.accepted_ratio = Some(result.inlier_ratio);
        if self.colour_pose {
            if let Some(hint) = self.hint {
                let pivot = source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len().max(1) as f32;
                let (deg, mm) = pivot_diff(&result.pose, &hint.pose, pivot);
                self.last_fit.colour_diff_deg = Some(deg);
                self.last_fit.colour_diff_mm = Some(mm);
            }
        }
        if relocalized || confirming || self.lost_frames != 0 {
            let path = if relocalized { "relocation" } else if confirming { "confirmation" } else { "direct" };
            let step = match self.last_accepted.zip(self.frame_time_ms) {
                Some(((then, pose), now)) => format!(
                    "{}ms {:.2}mm {:.2}deg",
                    now.saturating_sub(then),
                    pose.translation.distance(result.pose.translation),
                    pose.rotation.angle_between(result.pose.rotation).to_degrees(),
                ),
                None => "unknown".to_owned(),
            };
            let line = format!(
                "recovery time={:?} path={path} start={start} support={} floor={} reference={reference_limit} ratio={:.3} conflict={conflict:.3} step={step}",
                self.frame_time_ms, result.inliers, self.registration_limit, result.inlier_ratio,
            );
            log::info!("{line}");
            self.recovery_log = Some(line);
        }
        if relocalized {
            self.last_fit.loss_reason = Some("confirming");
            // Take the pose, but fuse nothing until the next frame confirms it.
            self.unconfirmed = Some((self.current_pose, self.imu_at_pose));
            self.tentative_ms = self.frame_time_ms;
            self.tentative_keyframe = seed_id;
            self.unconfirmed_by_colour = accepted_by_colour;
            self.current_pose = result.pose;
            self.imu_at_pose = self.latest_imu.map(|s| s.orientation.normalize());
            self.velocity = Transform::default();
            self.state = TrackingState::Lost;
            return self.status(result.inliers, result.rmse_mm, conflict, None, true);
        }

        let returned = self.object_only && (returning || confirming) && self.long_lost(&result.pose);
        if returned {
            self.trial = recovery::TRIAL_FRAMES + 1;
        }
        self.judge_fit(&result.pose, result.rmse_mm, returned);
        if stale_gap {
            self.returns.clear_pending();
        }
        if (settle || (depth.is_some() && self.colour_object())) && !gap && !confirming && !returning && !self.recovery_only && self.doubt.is_none() {
            self.returns.record(result.rmse_mm, result.inliers);
        }
        let step = compose(&result.pose, &self.current_pose.inverse());
        let confirming = self.unconfirmed.take().is_some() || stale_gap;
        self.confirmed_relocation = confirming;
        self.velocity = if gap && !confirming && self.lost_frames == 0 {
            self.recent.next_step(step, self.frame_time_ms.unwrap() - self.last_accepted.unwrap().0)
        } else if confirming || self.recovery_only || self.lost_frames > 0 {
            Transform::default()
        } else {
            step
        };
        self.current_pose = result.pose;
        self.imu_at_pose = self.latest_imu.map(|s| s.orientation.normalize());
        self.lost_frames = 0;
        self.trial = self.trial.saturating_sub(1);
        if !self.on_trial() {
            self.record_print();
        }
        self.state = if step.translation.length() > self.config.slow_translation_mm
            || step.rotation.angle_between(Quat::IDENTITY) > self.config.slow_rotation_rad
        {
            TrackingState::Slow
        } else {
            TrackingState::Tracking
        };
        if confirming {
            self.weak_origin = (result.inliers < reference_limit).then_some(result.pose);
        }
        self.record_acceptance((!self.shape_must_hold).then_some(result.inliers));
        if self.support_history.len() >= SUPPORT_HISTORY {
            self.weak_origin = None;
        }
        // Dense depth: only keyframes are fused. Pose-led (laser lines): every tracked frame is,
        // because each frame shows a new line on the surface; keyframes stay on their old gate.
        // A marginal re-lock can restore tracking while its small overlap
        // is still unsafe to use as an anchor. Keep the model unchanged
        // until a view reaches the support of the settled reference.
        // A followed frame's pose agrees with the motion so far, but nothing measured pins it.
        let followed = self.last_fit.verdict == Some(JointVerdict::Followed);
        let hold = self.on_trial() || followed || !self.pose_led && self.weak_origin.is_some() && result.inliers < reference_limit;
        let is_keyframe = !self.track_only && !hold && self.is_new_keyframe();
        if let Some(whole) = whole {
            source = whole;
        }
        if is_keyframe {
            self.joint_keyframe(&mut oriented, &mut source, Some(&target), depth);
        }
        let stored = (!self.track_only && !hold && (is_keyframe || self.pose_led))
            .then(|| self.store_frame(&oriented, &source, result.rmse_mm, conflict, depth.map(|(d, _)| d), is_keyframe));
        self.status(result.inliers, result.rmse_mm, conflict, stored.filter(|_| is_keyframe), false)
    }

    /// The first frame defines the world (at the hint's pose, if any) and becomes keyframe 0.
    fn start_world(&mut self, oriented: &[(Vec3, Vec3)], source: &[(Vec3, Vec3)], depth: Option<(&DepthMap, PinholeIntrinsics)>) -> TrackingStatus {
        self.last_fit.start = Some("start_world");
        if let Some((d, k)) = depth {
            // Pixel footprint at the typical depth of the first frame.
            let mut sample: Vec<u16> = d.data.iter().step_by(97).copied().filter(|&r| r != 0).collect();
            if !sample.is_empty() {
                let mid = sample.len() / 2;
                let median = *sample.select_nth_unstable(mid).1 as f32 * d.scale_mm;
                // Fusing a cut: the spacing is that of the object, not of the whole frame.
                let median = self.fusion_depth_mm.unwrap_or(median);
                let mut fused = self.fused.lock();
                fused.set_point_spacing(median / k.fx.max(1e-3));
                self.config.noise.surface.coarse_voxels = fused.filter().coarse_voxels;
            }
        }
        self.current_pose = self.hint.map(|h| h.pose).unwrap_or_default();
        self.velocity = Transform::default();
        self.imu_at_pose = self.latest_imu.map(|s| s.orientation.normalize());
        self.unconfirmed = None;
        self.lost_frames = 0;
        self.record_acceptance(None);
        self.start_joint_history(self.current_pose, source);
        self.joint_keyframe(&mut Vec::new(), &mut Vec::new(), None, depth);
        let id = self.store_keyframe(oriented, source, 0.0, 0.0, depth.map(|(d, _)| d));
        self.state = TrackingState::Tracking;
        self.status(source.len(), 0.0, 0.0, Some(id), false)
    }

    /// Takes the hint's fixed pose as is (no alignment); with `keep`, a keyframe when the sensor
    /// has moved.
    fn apply_fixed_pose(&mut self, oriented: &[(Vec3, Vec3)], source: &[(Vec3, Vec3)], depth: Option<(&DepthMap, PinholeIntrinsics)>, keep: bool) -> TrackingStatus {
        let Some(PoseHint { pose, .. }) = self.hint else { return self.status(0, 0.0, 0.0, None, false) };
        self.last_fit.start = Some("fixed_pose");
        let _s = scancraft_core::prof::span("slam.apply_fixed_pose");
        if !self.recovery_only && self.quick_jump(&pose) {
            // Markers that agree with each other beat the last pose: a fast move, or an accepted
            // pose that was wrong, costs the one frame that disagreed and not a second of them.
            let earlier = self.refused_fixed_jump.take();
            if !self.fixed_pose_agrees(earlier, &pose) {
                self.refused_fixed_jump = self.frame_time_ms.map(|ms| (ms, pose));
                return self.reject_registration(0, f32::INFINITY, 0.0);
            }
        }
        let conflict = depth.map_or(0.0, |(d, k)| self.visibility_conflict(&pose, d, k));
        // Dense marker-placed depth: a pose that sees through the model is followed, not fused.
        // The turntable colour gate (`fixed_conflict_limit`) applies the same refusal to
        // strong colour poses: one taken from the static desk would otherwise be fused as
        // "no motion" and poison the model the tracker then locks onto.
        let refused_dense = keep && !self.pose_led && self.config.dense_marker.as_ref().is_some_and(|r| conflict > r.max_conflict);
        let refused = refused_dense || (keep && !self.pose_led && self.fixed_conflict_limit.is_some_and(|m| conflict > m));
        // A track-only frame takes nothing from the model either: no carving. In a pass with
        // `DepthTiming` the same depth is registered again where it is placed (one carve per
        // frame, as `carve_unconfirmed` counts misses), and frames too fast to fuse or kept out
        // by the live AI mask must not carve at all.
        // Only the dense-marker refusal carves; a colour pose refused by the gate is simply
        // not fused (carving at its pose could eat model surfels).
        if refused_dense && !self.track_only {
            self.carve_unconfirmed(&pose, depth);
        }
        let keep = keep && !refused;
        let step = compose(&pose, &self.current_pose.inverse());
        self.velocity = if self.recovery_only || self.lost_frames > 0 || self.unconfirmed.is_some() {
            Transform::default()
        } else {
            step
        };
        self.current_pose = pose;
        self.imu_at_pose = self.latest_imu.map(|s| s.orientation.normalize());
        self.unconfirmed = None;
        self.lost_frames = 0;
        self.state = TrackingState::Tracking;
        self.record_acceptance(None);
        let is_keyframe = keep && !self.track_only && self.is_new_keyframe();
        // Dense marker-placed depth, like pose-led frames, fuses every frame: its surface is
        // output only once several frames saw it (`DenseMarkerFusion::min_observations`), which
        // a scanner held still would otherwise never reach between keyframes.
        let every_frame = self.pose_led || self.config.dense_marker.is_some();
        let stored = (keep && !self.track_only && (is_keyframe || every_frame))
            .then(|| self.store_frame(oriented, source, 0.0, conflict, depth.map(|(d, _)| d), is_keyframe));
        self.status(source.len(), 0.0, conflict, stored.filter(|_| is_keyframe), false)
    }

    /// While a seed is pending: tries to locate the frame in the seed from its stored views.
    /// Returns `None` when there is nothing to do (not seeded, or the seed was just abandoned and
    /// the frame should start a frame of its own).
    fn seeded_start(&mut self, oriented: &[(Vec3, Vec3)], source: &[(Vec3, Vec3)], depth: Option<(&DepthMap, PinholeIntrinsics)>) -> Option<TrackingStatus> {
        let SeedState::Pending { attempts } = self.seed_state else { return None };
        if !self.keyframes.iter().all(|k| k.discarded) {
            return None;
        }
        // A laser trace is no surface to locate on: only a fixed pose places a pose-led frame.
        if self.pose_led {
            return Some(self.lost_while_locating(0, f32::INFINITY, 0.0));
        }
        let target = self.registration_model.target();
        // The pose waiting for confirmation and the start it was reached from first; then the
        // hint and the seed's views.
        let mut guesses: Vec<(Transform, bool)> = self.locate_candidate.map(|p| (p, false)).into_iter().collect();
        // (A strong colour pose is not an independent start: it would confirm itself.)
        guesses.extend(self.hint.map(|h| (h.pose, !(self.colour_pose && h.kind == HintKind::Fixed))));
        guesses.extend(self.locate_origin.map(|p| (p, true)));
        guesses.extend(self.seed_guesses(source, attempts).into_iter().map(|p| (p, true)));
        match self.locate_step(source, &target, depth, guesses, 1) {
            Located::Lock(r, c) => {
                self.current_pose = r.pose;
                self.velocity = Transform::default();
                self.imu_at_pose = self.latest_imu.map(|s| s.orientation.normalize());
                self.lost_frames = 0;
                self.state = TrackingState::Tracking;
                self.seed_state = SeedState::Registered;
                self.confirmed_relocation = true;
                self.record_acceptance(Some(r.inliers));
                let id = self.store_keyframe(oriented, source, r.rmse_mm, c, depth.map(|(d, _)| d));
                return Some(self.status(r.inliers, r.rmse_mm, c, Some(id), false));
            }
            Located::Candidate(r, c) => {
                self.current_pose = r.pose;
                self.state = TrackingState::Lost;
                self.seed_state = SeedState::Pending { attempts: attempts + 1 };
                return Some(self.status(r.inliers, r.rmse_mm, c, None, true));
            }
            Located::Nothing(best) => {
                if self.seed_attempt_failed(attempts) {
                    return None;
                }
                let (inliers, rmse, conflict) = best.map_or((0, f32::INFINITY, 0.0), |(r, c)| (r.inliers, r.rmse_mm, c));
                Some(self.status(inliers, rmse, conflict, None, false))
            }
        }
    }

    /// Ends locating (a fixed pose in this tracker's frame arrived): a pending seed is registered.
    fn end_locating(&mut self) {
        self.locating = false;
        self.locate_fixed = None;
        self.locate_candidate = None;
        self.locate_origin = None;
        if matches!(self.seed_state, SeedState::Pending { .. }) && self.keyframes.iter().all(|k| k.discarded) {
            self.seed_state = SeedState::Registered;
        }
    }

    /// A frame that did not lock while locating: `Lost`, nothing fused, no velocity.
    fn lost_while_locating(&mut self, inliers: usize, rmse_mm: f32, conflict: f32) -> TrackingStatus {
        self.note_lost_frame();
        self.velocity = Transform::default();
        self.status(inliers, rmse_mm, conflict, None, false)
    }

    /// Whether a located pose agrees with the one the frame before was located at (within one
    /// frame's motion at the speed that still counts as tracked).
    // Same-frame starts must agree at the camera centre. Comparing the
    // composed transform here would depend on the choice of world origin.
    fn same_fit(&self, a: &Transform, b: &Transform) -> bool {
        a.translation.distance(b.translation) <= self.config.slow_translation_mm
            && a.rotation.angle_between(b.rotation) <= self.config.slow_rotation_rad
    }

    // A weak re-lock is not a settled reference. Watch the whole excursion
    // for a rising visibility conflict, even if each step stayed under Slow.
    // After a refusal, don't immediately seed another return in the same run.
    fn slide_risk(&mut self, pose: &Transform, conflict: f32) -> bool {
        let Some(now) = self.frame_time_ms else { return false };
        if let Some(start) = self.slide_hold_ms {
            if now >= start && now - start < 500 {
                return true;
            }
            self.slide_hold_ms = None;
        }
        let drift = self.weak_origin.is_some_and(|p| {
            p.translation.distance(pose.translation) > MAX_QUICK_STEP_MM
                && p.rotation.angle_between(pose.rotation) > self.config.slow_rotation_rad
                && conflict >= self.config.max_visibility_conflict * 0.1
        });
        let fast_turn = self.last_accepted.is_some_and(|(t, p)| {
            now.saturating_sub(t) <= 150 && p.rotation.angle_between(pose.rotation) > self.config.slow_rotation_rad
                && conflict >= self.config.max_visibility_conflict * 0.4
        });
        if drift || fast_turn {
            self.weak_origin = None;
            // An object turned by hand turns this far all the time, and after half a second it shows
            // another side: only this frame is refused, the next one is searched for as after any loss.
            self.slide_hold_ms = (!self.object_only).then_some(now);
            return true;
        }
        false
    }

    // Only the two successive observations have a time interval. Never
    // expand the same-frame colour gate or the independent fit tolerance.
    fn follows_tentative(&self, pose: &Transform) -> bool {
        let dt = self.frame_time_ms.zip(self.tentative_ms)
            .map_or(0, |(now, then)| now.saturating_sub(then));
        let scale = (dt as f32 / 100.0).clamp(1.0, 2.0);
        let step = compose(pose, &self.current_pose.inverse());
        step.translation.length() <= scale * self.config.slow_translation_mm
            && step.rotation.angle_between(Quat::IDENTITY) <= scale * self.config.slow_rotation_rad
    }

    fn confirms(&self, pose: &Transform, candidate: &Transform) -> bool {
        let step = compose(pose, &candidate.inverse());
        step.translation.length() <= self.config.slow_translation_mm && step.rotation.angle_between(Quat::IDENTITY) <= self.config.slow_rotation_rad
    }

    /// Whether the turned-frame check must run before a lock: the pair check fired, or it had no
    /// pairs to compare (points D and 1, 2026-12-26: a smooth round part stores one view, and a
    /// round part off the platter's centre slid over 12-14 degrees, too little for a pair and too
    /// much for one view). A pair verdict of "not alike" with pairs present clears the part
    /// without it.
    fn needs_turned_check(&self) -> bool {
        self.alike == Some(true) || self.alike_pairs_empty.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// The look-alike verdict for the status: the pair check's own verdict (a box, a jar), and
    /// where it had no pairs to compare, the turned-frame check's once it ran (points D and 1,
    /// 2026-12-26). The turned-frame check decides the lock, not this flag: a frame that shows a
    /// handle still goes on although the stored views look alike.
    fn alike_verdict(&self) -> Option<bool> {
        match self.alike {
            None => None,
            Some(true) => Some(true),
            Some(false) if !self.alike_pairs_empty.load(std::sync::atomic::Ordering::Relaxed) => Some(false),
            _ => self.alike_turned.as_ref().map(|(_, refuse, _)| *refuse),
        }
    }

    /// The model's principal axes for the turned-frame check, computed once per model.
    fn turn_axes(&mut self) -> Option<recovery::TurnAxes> {
        if !self.turn_axes_done {
            self.turn_axes = recovery::TurnAxes::of(self);
            self.turn_axes_done = true;
        }
        self.turn_axes
    }

    /// One dense frame while locating in the tracker's own model ([`begin_locating`](Self::begin_locating)):
    /// aligned from the pose waiting for confirmation, a prior hint, the last pose and a handful
    /// of stored keyframes (another handful on each frame), accepted only with the re-location
    /// gates (inlier ratio, visibility conflict), the best acceptable fit kept. The first such
    /// pose waits for the next frame to confirm it from an independent start
    /// ([`locate_step`](Self::locate_step)); nothing is stored or fused before.
    fn locate_frame(
        &mut self,
        oriented: &[(Vec3, Vec3)],
        source: &[(Vec3, Vec3)],
        depth: Option<(&DepthMap, PinholeIntrinsics)>,
        target: &PlaneTarget,
    ) -> TrackingStatus {
        if self.pose_led {
            return self.lost_while_locating(0, f32::INFINITY, 0.0);
        }
        if self.located_by_hints {
            let step = self.locate_at_hint(source, target, depth);
            return self.take_located(oriented, source, depth, step);
        }
        // The pose waiting for confirmation and the last pose (stale after a pause: never
        // evidence on their own), the start the candidate was reached from, a prior hint and
        // stored keyframes: by the surface alone all of them, screened with a sample of the frame,
        // else a handful (another handful on each frame).
        let mut guesses: Vec<(Transform, bool)> = Vec::new();
        let mut frames = 1;
        if self.geometry_motion() {
            let step_mm = depth.map_or(0.0, |(d, _)| d.scale_mm);
            let fence = self.stored_fence(step_mm);
            let alike = self.step_alike(target, fence);
            // A pair verdict of "alike" no longer refuses here: whether the frame itself fits
            // just as well turned is asked at the lock attempt (point D, 2026-12-26), so a part
            // whose frame shows its feature can still be placed.
            if alike == Some(false) {
                let gate = self.config.gates_mm.last().copied().unwrap_or(1.0);
                if !recovery::off_plane(source, 2. * gate, 3. * fence).enough() {
                    self.last_fit.loss_reason = Some("flat");
                    self.returns.searched = self.frame_time_ms;
                    self.locate_attempts += 1;
                    return self.lost_while_locating(0, f32::INFINITY, 0.0);
                }
            }
            let views = self.view_starts(source);
            // The wide search over the stored views is bounded per frame: a few views a frame,
            // the next group on the next frame, so the first frame that shows no known surface
            // cannot stall on a long pass (2026-12-26). No place is taken before every group was
            // tried (`frames` below), as before.
            frames = Self::locate_sweep_frames_for(views.len());
            let group = views.len().min(LOCATE_VIEWS_PER_FRAME);
            let first = self.locate_attempts * group;
            let subset: Vec<Transform> = (0..group).map(|i| views[(first + i) % views.len()]).collect();
            // Best first: while a candidate waits for confirmation, the stored views nearest to it
            // are tried every frame as well, so an independent start lands next to the candidate on
            // the next frame instead of waiting for its group's turn.
            if let Some(candidate) = self.locate_candidate {
                let rank = |p: &Transform| {
                    p.translation.distance(candidate.translation) + 200.0 * p.rotation.angle_between(candidate.rotation)
                };
                let mut nearest: Vec<Transform> = views.clone();
                nearest.sort_by(|a, b| rank(a).total_cmp(&rank(b)));
                nearest.truncate(LOCATE_VIEWS_PER_FRAME / 2);
                guesses.extend(self.screen(source, target, depth, &nearest, 0).into_iter().map(|p| (p, true)));
            }
            guesses.extend(self.screen(source, target, depth, &subset, 0).into_iter().map(|p| (p, true)));
            let beside: Vec<Transform> = [self.locate_candidate, Some(self.current_pose)]
                .into_iter()
                .flatten()
                .filter(|p| !guesses.iter().any(|(g, _)| self.same_fit(g, p)))
                .collect();
            guesses.extend(beside.into_iter().map(|p| (p, false)));
        } else {
            guesses.extend(self.locate_candidate.map(|p| (p, false)));
        }
        if let Some(PoseHint { pose, kind: HintKind::Prior }) = self.hint {
            guesses.push((pose, true));
        }
        if !self.geometry_motion() {
            guesses.extend(self.locate_origin.map(|p| (p, true)));
            guesses.push((self.current_pose, false));
            guesses.extend(self.keyframe_guesses(source, self.locate_attempts).into_iter().map(|p| (p, true)));
        }
        self.locate_attempts += 1;
        let step = self.locate_step(source, target, depth, guesses, frames);
        self.take_located(oriented, source, depth, step)
    }

    /// What a locating frame's search came to: the lock, from where the pass goes on, or still lost.
    fn take_located(&mut self, oriented: &[(Vec3, Vec3)], source: &[(Vec3, Vec3)], depth: Option<(&DepthMap, PinholeIntrinsics)>, step: Located) -> TrackingStatus {
        let (r, c) = match step {
            Located::Lock(r, c) => (r, c),
            Located::Candidate(r, c) => {
                self.current_pose = r.pose;
                self.imu_at_pose = self.latest_imu.map(|s| s.orientation.normalize());
                self.velocity = Transform::default();
                self.state = TrackingState::Lost;
                return self.status(r.inliers, r.rmse_mm, c, None, true);
            }
            Located::Nothing(best) => {
                let (inliers, rmse, conflict) = best.map_or((0, f32::INFINITY, 0.0), |(r, c)| (r.inliers, r.rmse_mm, c));
                return self.lost_while_locating(inliers, rmse, conflict);
            }
        };
        // Locked: from here on the pass goes on as usual.
        self.confirmed_relocation = true;
        self.locating = false;
        self.current_pose = r.pose;
        self.imu_at_pose = self.latest_imu.map(|s| s.orientation.normalize());
        self.velocity = Transform::default();
        self.lost_frames = 0;
        self.state = TrackingState::Tracking;
        self.record_acceptance(Some(r.inliers));
        let is_keyframe = !self.track_only && self.is_new_keyframe();
        let stored = (!self.track_only && is_keyframe).then(|| self.store_frame(oriented, source, r.rmse_mm, c, depth.map(|(d, _)| d), true));
        self.status(r.inliers, r.rmse_mm, c, stored, false)
    }

    /// One locating frame's fits from `guesses` (`(start, independent)`), accepted only with the
    /// re-location gates (inlier ratio, RMSE, visibility conflict).
    ///
    /// A lock needs a fit from an *independent* start (a keyframe or seed view, a prior hint, the
    /// start the candidate was first reached from) that lands next to the candidate of the frame
    /// before. A fit started from the candidate itself or from the stale last pose stays in the
    /// minimum it started in when the scanner is held still, so it would confirm a slide along a
    /// flat face or a turn about a revolved part's axis by itself (2026-12-10 review). Without a
    /// lock the best acceptable fit becomes the candidate. Updates `locate_candidate` /
    /// `locate_origin`.
    ///
    /// A continued pass also has to satisfy [`recovery::PlaceChecks`].
    fn locate_step(&mut self, source: &[(Vec3, Vec3)], target: &PlaneTarget, depth: Option<(&DepthMap, PinholeIntrinsics)>, guesses: Vec<(Transform, bool)>, frames: usize) -> Located {
        let candidate = self.locate_candidate;
        let better = |r: &point_to_plane::AlignResult, a: &point_to_plane::AlignResult| r.inliers > a.inliers || (r.inliers == a.inliers && r.rmse_mm < a.rmse_mm);
        let mut best: Option<(point_to_plane::AlignResult, f32)> = None;
        let mut accepted: Option<(point_to_plane::AlignResult, f32, Transform, bool)> = None;
        let mut confirming: Option<(point_to_plane::AlignResult, f32)> = None;
        let mut found: Vec<recovery::Fit> = Vec::new();
        let geometry = self.geometry_motion();
        // The other places in question stay in it while the keyframe schedule rotates. They are
        // never independent confirmation. (Empty unless `geometry`.)
        let known = std::mem::take(&mut self.returns.located);
        let mut refuted = vec![false; known.len()];
        let mut guesses = guesses;
        let first_known = guesses.len();
        guesses.extend(known.iter().map(|p| (p.last, false)));
        let step_mm = depth.map_or(0.0, |(d, _)| d.scale_mm);
        let fence = (geometry && self.locating).then(|| self.stored_fence(step_mm));
        let checks = fence.map(|f| self.place_checks(source, f));
        let mut refused = None;
        let locate_fit = if geometry { point_to_plane::settled } else { align };
        // A large frame is strided down for the search fits so no frame stalls on one fit; the
        // support gate scales with the points the fit ran on.
        let fit_source = recovery::search_points(source, recovery::SEARCH_FIT_POINTS);
        let support = self.search_support(self.registration_limit, fit_source.len(), source.len());
        let fits: Vec<_> = guesses
            .par_iter()
            .map(|(guess, _)| {
                self.count_search_fit();
                locate_fit(&fit_source, target, *guess, &self.config.gates_mm, self.config.iterations_per_gate)
            })
            .collect();
        for (i, ((guess, independent), r)) in guesses.into_iter().zip(fits).enumerate() {
            let c = depth.map_or(0.0, |(d, k)| self.visibility_conflict(&r.pose, d, k));
            if r.inliers >= support
                && r.inlier_ratio >= self.config.relocalize_min_inlier_ratio.max(self.config.min_inlier_ratio)
                && r.rmse_mm <= self.config.max_rmse_mm
                && c <= self.config.relocalize_max_visibility_conflict.min(self.config.max_visibility_conflict)
                && self.colour_consistent(&r.pose)
                && checks.as_ref().is_none_or(|k| {
                    let why = self.refuses_place(k, target, &r, c);
                    refused = refused.or(why);
                    why.is_none()
                })
            {
                let gate = self.config.gates_mm.last().copied().unwrap_or(1.0);
                let share = if geometry { point_to_plane::agreement(&fit_source, target, &r.pose, gate) } else { 0.0 };
                let score = recovery::evidence(&point_to_plane::AlignResult { inlier_ratio: share, ..r }, c, self.config.max_rmse_mm);
                found.push(recovery::Fit { result: r, conflict: c, score });
                if independent && candidate.is_some_and(|p| self.confirms(&r.pose, &p)) && confirming.as_ref().is_none_or(|(a, _)| better(&r, a)) {
                    confirming = Some((r, c));
                }
                if accepted.as_ref().is_none_or(|(a, ..)| better(&r, a)) {
                    accepted = Some((r, c, guess, independent));
                }
            }
            if let Some(k) = i.checked_sub(first_known) {
                refuted[k] = c > self.config.relocalize_max_visibility_conflict && self.same_place(&known[k], &r.pose, self.frame_time_ms.unwrap_or(0));
            }
            if best.as_ref().is_none_or(|(b, _)| r.inliers > b.inliers) {
                best = Some((r, c));
            }
        }
        if geometry {
            // Compared, and taken, at the best fit of each place, not where the first one stopped.
            let gate = self.config.gates_mm.last().copied().unwrap_or(1.0);
            let mut distinct = self.distinct(found, 3);
            distinct.par_iter_mut().for_each(|fit| {
                let result = self.beside(source, target, fit.result, point_to_plane::huber_scale(gate) as f32);
                let conflict = depth.map_or(0.0, |(d, k)| self.visibility_conflict(&result.pose, d, k));
                if conflict <= self.config.relocalize_max_visibility_conflict.min(self.config.max_visibility_conflict) && self.colour_consistent(&result.pose)
                    && checks.as_ref().is_none_or(|k| self.refuses_place(k, target, &result, conflict).is_none())
                {
                    let inlier_ratio = point_to_plane::agreement(&fit_source, target, &result.pose, gate);
                    let score = recovery::evidence(&point_to_plane::AlignResult { inlier_ratio, ..result }, conflict, self.config.max_rmse_mm);
                    *fit = recovery::Fit { result, conflict, score };
                }
            });
            let distinct = self.distinct(distinct, 3);
            let known = known.into_iter().zip(refuted).collect();
            self.returns.located = self.follow_places(known, &distinct, recovery::clear_margin(source.len()));
            if let (true, Some(why)) = (distinct.is_empty(), refused) {
                self.last_fit.loss_reason = Some(why);
            }
            if let Some(fence) = fence {
                let looks: Vec<recovery::Look> = self
                    .returns
                    .located
                    .iter()
                    .enumerate()
                    .map(|(i, p)| if i == 0 && !distinct.is_empty() { self.looks_known(&fit_source, target, &p.last, fence) } else { recovery::Look::Worse })
                    .collect();
                for (place, look) in self.returns.located.iter_mut().zip(looks) {
                    place.note_look(look);
                }
                if let Some(fit) = distinct.first() {
                    let led = confirming.as_ref().is_some_and(|(r, _)| self.same_fit(&r.pose, &fit.result.pose));
                    let reached = self.returns.located.first_mut().is_some_and(|p| p.note_reached(led));
                    if confirming.is_none() && reached {
                        confirming = Some((fit.result, fit.conflict));
                    }
                }
            }
            if recovery::contended(&self.returns.located) {
                // A fired pair verdict explains the loss better than the contention does: the
                // stored views already say the sides look alike (point D, 2026-12-26).
                self.last_fit.loss_reason = Some(if self.alike == Some(true) { "alike" } else { "ambiguous" });
                confirming = None;
            }
            self.returns.searched = self.frame_time_ms;
            // Only the best place can be confirmed, not a weaker one that is merely watched, and
            // only once every stored view has been tried (and the look-alike check has finished).
            let first = self.returns.located.first().filter(|p| p.frames >= frames).map(|p| p.last);
            // Points D and 1 (2026-12-26): a frame that fits just as well turned about a model
            // axis cannot be placed by its shape. Asked at the lock attempt, once per pose, when
            // the stored views could not clear the part (the pair check fired or had no pairs).
            if fence.is_some() && self.alike.is_some() && confirming.is_some() && self.needs_turned_check() {
                let (r, _) = confirming.as_ref().unwrap();
                let asked = self.alike_turned.as_ref().is_some_and(|(p, _, at)| {
                    self.same_fit(p, &r.pose) && self.locate_attempts.saturating_sub(*at) < TURNED_REASK_FRAMES
                });
                let refuse = if asked {
                    self.alike_turned.as_ref().unwrap().1
                } else {
                    let axes = self.turn_axes();
                    let pair_fired = self.alike == Some(true);
                    let refuse = axes.is_some_and(|axes| {
                        if pair_fired {
                            // The pair verdict stands unless the frame clearly does not fit
                            // turned: every fit that stayed apart must lose clear share (a handle
                            // or relief the frame shows), so a part whose sides differ can still
                            // be placed and a marginal fit cannot talk its way past the verdict.
                            let t = self.fits_turned(&fit_source, target, &r.pose, &axes, &recovery::TURN_SIDES_DEG, false);
                            t.best_apart.is_none_or(|s| s >= t.cand - recovery::TURN_CLEAR_MARGIN)
                        } else {
                            // No two stored views far enough apart to compare (a smooth round
                            // part stores one; a round part off the platter's centre slid over
                            // 12-14 degrees, point 1): refused only when the surface does not
                            // constrain the pose either, so a frame with corners or relief still
                            // places it.
                            self.fits_turned(&fit_source, target, &r.pose, &axes, &recovery::TURN_LOCAL_DEG, true).alike
                        }
                    });
                    self.alike_turned = Some((r.pose, refuse, self.locate_attempts));
                    refuse
                };
                if refuse {
                    self.last_fit.loss_reason = Some("alike");
                    self.returns.searched = self.frame_time_ms;
                    confirming = None;
                }
            }
            if fence.is_some() && self.alike.is_none() {
                if confirming.is_some() {
                    self.last_fit.loss_reason = Some("confirming");
                }
                confirming = None;
            }
            // Last, so that a reason that says more is kept.
            if fence.is_some() && confirming.is_some() && !self.returns.located.first().is_some_and(recovery::Place::is_sure) {
                let worse = self.returns.located.first().is_none_or(recovery::Place::worse);
                self.last_fit.loss_reason = Some(if worse { "residual" } else { "confirming" });
                confirming = None;
            }
            confirming = confirming
                .filter(|(r, _)| first.is_some_and(|p| self.same_fit(&p, &r.pose)))
                .map(|(r, c)| distinct.first().map_or((r, c), |f| (f.result, f.conflict)));
        }
        if let Some((r, c)) = confirming {
            self.locate_candidate = None;
            self.locate_origin = None;
            self.returns.located.clear();
            return Located::Lock(r, c);
        }
        if let Some((r, c, start, independent)) = accepted {
            // The start to try again next frame: this fit's own if independent, else the one the
            // candidate it follows was reached from.
            let follows = candidate.is_some_and(|p| self.confirms(&r.pose, &p));
            self.locate_origin = if independent { Some(start) } else if follows { self.locate_origin } else { None };
            self.locate_candidate = Some(r.pose);
            return Located::Candidate(r, c);
        }
        self.locate_candidate = None;
        self.locate_origin = None;
        Located::Nothing(best)
    }

    /// A start at every stored view that the coarsest gate does not reach from another one, each
    /// placed by matching the frame's centroid to the keyframe's.
    fn view_starts(&self, source: &[(Vec3, Vec3)]) -> Vec<Transform> {
        let centroid = source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len().max(1) as f32;
        self.spread_views()
            .into_iter()
            .map(|kf| {
                let rotation = kf.pose.rotation;
                let translation = kf.pose.transform_point3(kf.centroid) - rotation * centroid;
                Transform { rotation, translation, scale: Vec3::ONE }
            })
            .collect()
    }

    /// Starting poses from the stored keyframes for a frame located from nowhere: the first
    /// keyframe and a spread of the others (15 mm apart), a different handful on each attempt,
    /// each placed by matching the frame's centroid to the keyframe's.
    fn keyframe_guesses(&self, source: &[(Vec3, Vec3)], attempt: usize) -> Vec<Transform> {
        let kept: Vec<&Keyframe> = self.keyframes.iter().filter(|k| !k.discarded && k.keyframe).collect();
        if kept.is_empty() || source.is_empty() {
            return Vec::new();
        }
        let centroid = source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len() as f32;
        let mut spread: Vec<&Keyframe> = Vec::new();
        for kf in kept {
            if spread.iter().any(|c| (c.pose.translation - kf.pose.translation).length() < 15.0) {
                continue;
            }
            spread.push(kf);
        }
        let per_frame = self.config.relocalize_candidates.max(1).min(spread.len());
        let start = (attempt * per_frame) % spread.len();
        (0..per_frame)
            .map(|i| {
                let kf = spread[(start + i) % spread.len()];
                let rotation = kf.pose.rotation;
                let translation = kf.pose.transform_point3(kf.centroid) - rotation * centroid;
                Transform { rotation, translation, scale: Vec3::ONE }
            })
            .collect()
    }

    /// Counts a frame that could not be located in the seed. After `seed_max_frames` of them the
    /// seed is given up (returns true): this pass gets a frame of its own, starting with the
    /// current frame. Otherwise the tracker stays Lost while it keeps trying.
    fn seed_attempt_failed(&mut self, attempts: usize) -> bool {
        if attempts + 1 >= self.config.seed_max_frames {
            self.seed = None;
            self.seed_state = SeedState::Abandoned;
            self.registration_model.edit().clear();
            self.current_pose = Transform::default();
            self.state = TrackingState::Idle;
            return true;
        }
        self.seed_state = SeedState::Pending { attempts: attempts + 1 };
        self.state = TrackingState::Lost;
        false
    }

    /// Starting poses in the seed for a frame: stored views (closest IMU orientation first when
    /// known), a different handful on each attempt, each placed by matching centroids. The first
    /// attempt also tries the seed frame's origin (a pass started where the first one started).
    fn seed_guesses(&self, source: &[(Vec3, Vec3)], attempt: usize) -> Vec<Transform> {
        let Some(seed) = &self.seed else { return Vec::new() };
        let mut out: Vec<Transform> = Vec::new();
        if attempt == 0 || seed.views.is_empty() {
            out.push(Transform::default());
        }
        if seed.views.is_empty() {
            return out;
        }
        let centroid = source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len() as f32;
        let now = self.latest_imu.map(|s| s.orientation.normalize());
        let mut ranked: Vec<(f32, &SeedView)> = seed
            .views
            .iter()
            .map(|v| {
                let a = match (now, v.imu, self.config.imu_to_sensor) {
                    (Some(q), Some(qv), Some(_)) => qv.angle_between(q),
                    _ => 0.0,
                };
                (a, v)
            })
            .collect();
        ranked.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut spread: Vec<&SeedView> = Vec::new();
        for (_, v) in ranked {
            if spread.iter().any(|c| (c.pose.translation - v.pose.translation).length() < 15.0) {
                continue;
            }
            spread.push(v);
        }
        let per_frame = self.config.relocalize_candidates.max(1).min(spread.len());
        let start = (attempt * per_frame) % spread.len();
        out.extend((0..per_frame).map(|i| {
            let v = spread[(start + i) % spread.len()];
            let rotation = v.pose.rotation;
            let translation = v.pose.transform_point3(v.centroid) - rotation * centroid;
            Transform { rotation, translation, scale: Vec3::ONE }
        }));
        out
    }

    fn is_new_keyframe(&self) -> bool {
        // Measured from the last *keyframe*: pose-led passes store every frame in between, and
        // those must not reset the gate to the previous frame (it would never fire again).
        let Some(last) = self.keyframes.iter().rev().find(|k| !k.discarded && k.keyframe) else { return true };
        let step = compose(&self.current_pose, &last.pose.inverse());
        step.translation.length() >= self.config.keyframe_translation_mm
            || step.rotation.angle_between(Quat::IDENTITY) >= self.config.keyframe_rotation_rad
    }

    /// Starting poses for re-locating against stored keyframes: those viewing from a similar
    /// direction (by IMU orientation; without an IMU, a spread of keyframes), each seeded by
    /// matching the frame's centroid to the keyframe's.
    fn relocalization_guesses(&self, source: &[(Vec3, Vec3)]) -> Vec<(Transform, bool, u64)> {
        let centroid = source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len() as f32;
        // Re-location goes by keyframes only: a pose-led pass stores every frame, and hundreds
        // of fused-only frames a few millimetres apart would be near-duplicates of each other.
        let kept: Vec<&Keyframe> = self.keyframes.iter().filter(|k| !k.discarded && k.keyframe).collect();
        if kept.is_empty() {
            return Vec::new();
        }
        let now = self.latest_imu.map(|s| s.orientation.normalize());
        let mut ranked: Vec<(f32, &Keyframe)> = match (now, self.config.imu_to_sensor) {
            (Some(q), Some(_)) => kept
                .iter()
                .filter_map(|k| k.imu.map(|qk| (qk.angle_between(q), *k)))
                .filter(|(a, _)| *a <= self.config.relocalize_max_angle_rad)
                .collect(),
            _ => {
                // No orientation to go by: the first keyframe (people return to where they
                // started) plus a spread over the rest, newest first.
                let step = (kept.len() / self.config.relocalize_candidates.max(1)).max(1);
                std::iter::once((0.0, kept[0])).chain(kept.iter().rev().step_by(step).map(|k| (1.0, *k))).collect()
            }
        };
        ranked.sort_by(|a, b| a.0.total_cmp(&b.0));

        let mut chosen: Vec<&Keyframe> = Vec::new();
        for (_, kf) in ranked {
            // Spread the attempts: skip keyframes almost at an already chosen pose.
            if chosen.iter().any(|c| (c.pose.translation - kf.pose.translation).length() < 15.0) {
                continue;
            }
            chosen.push(kf);
            if chosen.len() >= self.config.relocalize_candidates {
                break;
            }
        }
        chosen
            .into_iter()
            .map(|kf| {
                // The rotation is trustworthy when it comes from keyframe + IMU; then the result
                // may not stray far from it (`.1`).
                let (rotation, imu_predicted) = match (kf.imu, now, self.config.imu_to_sensor) {
                    (Some(qk), Some(q), Some(x)) => {
                        let body = if self.config.imu_body_to_world { qk.inverse() * q } else { qk * q.inverse() };
                        ((kf.pose.rotation * (x * body * x.inverse())).normalize(), true)
                    }
                    _ => (kf.pose.rotation, false),
                };
                let translation = kf.pose.transform_point3(kf.centroid) - rotation * centroid;
                (Transform { rotation, translation, scale: Vec3::ONE }, imu_predicted, kf.id)
            })
            .collect()
    }

    /// Rejects alignments whose rotation since the last accepted frame grossly contradicts the
    /// IMU. Tolerant on purpose: the IMU sample is not taken at the exact exposure time.
    fn imu_consistent(&self, pose: &Transform) -> bool {
        let Some(imu_delta) = self.imu_rotation_since_pose() else { return true };
        let icp_delta = (self.current_pose.rotation.inverse() * pose.rotation).normalize();
        let imu_angle = imu_delta.angle_between(Quat::IDENTITY);
        icp_delta.angle_between(imu_delta) <= 0.14 + 0.8 * imu_angle
    }

    pub fn reset(&mut self) {
        let report_fusion_frames = self.report_fusion_frames;
        *self = Self::with_config(self.config.clone());
        self.report_fusion_frames = report_fusion_frames;
    }

    fn accepted(&self, inlier_ratio: f32, rmse_mm: f32) -> bool {
        inlier_ratio >= self.config.min_inlier_ratio && rmse_mm <= self.config.max_rmse_mm
    }

    /// Fuses the frame at the current pose and keeps it as a keyframe. Returns its id.
    fn store_keyframe(
        &mut self,
        dense: &[(Vec3, Vec3)],
        sample: &[(Vec3, Vec3)],
        rmse_mm: f32,
        conflict: f32,
        depth: Option<&DepthMap>,
    ) -> u64 {
        self.store_frame(dense, sample, rmse_mm, conflict, depth, true)
    }

    /// Fuses the frame at the current pose and keeps it. `keyframe` marks it for re-location and
    /// as a seed view; pose-led passes pass `false` for the frames between keyframes, whose
    /// points are still fused and stored (so a rebuild keeps them). Returns its id.
    fn store_frame(
        &mut self,
        dense: &[(Vec3, Vec3)],
        sample: &[(Vec3, Vec3)],
        rmse_mm: f32,
        conflict: f32,
        depth: Option<&DepthMap>,
        keyframe: bool,
    ) -> u64 {
        let _store = scancraft_core::prof::span("slam.store_frame");
        let keeps_fill = self.next_keeps_fill();
        let pose = self.current_pose;
        // What is fused may hold earlier frames' points too: what this one saw is counted from its own.
        let (own, dense) = (dense, self.fusion_points.as_deref().unwrap_or(dense));
        let view = if self.config.noise.carve { depth.and_then(|d| FreeSpaceView::from_depth(d, self.config.noise.carve_block_px)) } else { None };
        // A pose-led (laser) frame is already sparse along its line (one sample per image row,
        // ~0.2 mm apart at 300 mm): binning it into 0.3 mm cubes in the sensor frame keeps only
        // one point per cube and rounds off a 0.2-0.3 mm relief edge. Those frames keep their
        // samples; dense depth modes keep the thinning that merges repeated views.
        let voxel_mm = self.config.fusion_voxel_mm;
        let fused_points: Vec<(Vec3, Vec3)> = if self.pose_led && !laser_fusion_overrides().1 { dense.to_vec() } else { self.fusion_sampler.sample(voxel_mm, dense) };
        // Worked out beside tracking: a frame that keeps its fill would take longer than the next one to come.
        let fill = self.fill.take().filter(|_| keeps_fill).map(|fill| {
            // Each holds its frame's pictures: a replay that outruns them waits here.
            if let Some(earlier) = self.keyframes.iter().rev().filter_map(|k| k.fill.as_ref()).nth(FILLS_AT_ONCE - 1) {
                earlier.wait();
            }
            let points = Arc::new(OnceLock::new());
            let done = points.clone();
            let seen = view.as_ref().map(|v| carve::SeenPixels::of(v, self.config.noise.carve_block_px, own));
            fusion::on_a_fill_thread(move || {
                let _s = scancraft_core::prof::span("slam.fill");
                // Whatever happens here, there is a fill in the end: merging, saving and closing wait for it.
                let made = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| fusion::thinned_fill(&fill(), voxel_mm, seen)));
                let _ = done.set(made.unwrap_or_else(|_| {
                    log::error!("working out a frame's fill panicked: the frame goes without");
                    Vec::new()
                }));
            });
            points
        });
        // Quantise normals before both live fusion and storage so a rebuilt model gets the exact
        // same inputs (confidence and borderline surface decisions cannot drift on reload).
        let packed: Vec<PackedPoint> = fused_points.iter().map(|&(p, n)| PackedPoint::new(p, n)).collect();
        let points: Vec<(Vec3, Vec3)> = packed.iter().map(PackedPoint::unpack).collect();
        let packed_reg: Vec<PackedPoint> = sample.iter().map(|&(p, n)| PackedPoint::new(p, n)).collect();
        let reg_points: Vec<(Vec3, Vec3)> = packed_reg.iter().map(PackedPoint::unpack).collect();
        // Tracking needs the registration model now; the fine surface is merged in the background.
        // The new-point count is estimated from the coarse model (new registration voxels scaled
        // to the fusion pitch) so it is known immediately.
        let _s = scancraft_core::prof::span("slam.registration_add");
        let new_coarse = self.registration_model_add(&pose, &reg_points, view.as_ref());
        drop(_s);
        let ratio = self.config.registration_voxel_mm / self.config.fusion_voxel_mm.max(1e-3);
        // With a cut fused apart from the registered frame, the share of the registration sample
        // that is new says how much of the cut is.
        let new_points = if self.fusion_points.is_some() {
            (points.len() as f32 * new_coarse as f32 / reg_points.len().max(1) as f32).round().min(points.len() as f32) as usize
        } else {
            (new_coarse as f32 * ratio * ratio) as usize
        };
        let _s = scancraft_core::prof::span("slam.fuse_submit");
        let mut job = self.fuse_job(&pose, points, Vec::new(), view.clone());
        job.frame = self.fusion_frame;
        job.later = fill.clone();
        job.leave_out_still = self.leave_out_still;
        self.fused.submit(job);
        drop(_s);
        let id = self.next_keyframe_id;
        self.next_keyframe_id += 1;
        if self.world_of(id) != self.world_start_keyframe_id {
            self.enter_world(id, self.world_start_keyframe_id);
        }
        let centroid = reg_points.iter().map(|(p, _)| *p).sum::<Vec3>() / reg_points.len().max(1) as f32;
        self.keyframes.push(Keyframe {
            id,
            pose,
            rmse_mm,
            visibility_conflict: conflict,
            new_points,
            discarded: false,
            keyframe,
            imu: self.latest_imu.map(|s| s.orientation.normalize()),
            centroid,
            points: packed,
            fill,
            registration: packed_reg,
            view,
            coarse_voxels: Some(self.config.noise.surface.coarse_voxels),
            leave_out_still: self.leave_out_still,
        });
        id
    }

    /// Adds one keyframe to both maps at `pose` (registration sample and fusion-pitch points,
    /// sensor frame), then carves both with the frame's free-space view. Returns the number of
    /// new fusion surfels. Shared by live fusion and rebuilds so both give the same model.
    /// Adds a keyframe's registration sample (sensor frame) at `pose` to the registration model
    /// and carves it with the keyframe's free-space view. Returns the number of new voxels.
    fn registration_model_add(&mut self, pose: &Transform, sample: &[(Vec3, Vec3)], view: Option<&FreeSpaceView>) -> usize {
        let mut new_voxels = 0;
        // One view per frame (`DenseMarkerFusion::confirmed_views`).
        let model = self.registration_model.edit();
        model.begin_view();
        let to_world = pose.to_mat4();
        for &(p, n) in sample {
            if model.insert(to_world.transform_point3(p), pose.rotation * n).is_some() {
                new_voxels += 1;
            }
        }
        if let Some(view) = view {
            let to_sensor = pose.inverse().to_mat4();
            let (margin, per_mm) = (self.config.noise.carve_margin_mm, self.config.noise.carve_margin_per_mm);
            // Registration surfels are averages over a coarser voxel: allow for that.
            let extra = self.config.registration_voxel_mm;
            model.carve(move |p: Vec3| {
                let q = to_sensor.transform_point3(p);
                view.sees_through(q, margin + extra + per_mm * q.y)
            });
        }
        new_voxels
    }

    /// A dense marker frame refused for its visibility conflict still carves the registration
    /// surfels it sees through that fewer than [`DenseMarkerFusion::confirmed_views`] frames
    /// saw (the carve rule needs as many misses as observations). Strays of frames with little
    /// depth (bright room light) would otherwise stay in the model and refuse every later frame
    /// that sees through them: on the 2026-12-11 afternoon recording the last 18 s of the pass.
    /// Surface several frames confirmed is never touched by a refused frame. Nothing is carved
    /// when carving is off ([`NoiseConfig::carve`]), as for fused frames.
    fn carve_unconfirmed(&mut self, pose: &Transform, depth: Option<(&DepthMap, PinholeIntrinsics)>) {
        if !self.config.noise.carve {
            return;
        }
        let Some(rules) = self.config.dense_marker.as_ref() else { return };
        let Some(view) = depth.and_then(|(d, _)| FreeSpaceView::from_depth(d, self.config.noise.carve_block_px)) else { return };
        let to_sensor = pose.inverse().to_mat4();
        let margin = self.config.noise.carve_margin_mm + self.config.registration_voxel_mm;
        let per_mm = self.config.noise.carve_margin_per_mm;
        self.registration_model.edit().carve_below_views(rules.confirmed_views, move |p: Vec3| {
            let q = to_sensor.transform_point3(p);
            view.sees_through(q, margin + per_mm * q.y)
        });
    }

    /// Adds a seed point (surface of an earlier pass) to the registration model; it counts as
    /// seen by many views.
    fn registration_model_insert_seed(&mut self, p: Vec3, n: Vec3) {
        let model = self.registration_model.edit();
        model.begin_view();
        if let Some(i) = model.insert(p, n) {
            model.set_min_views(i, SEED_VIEWS);
        }
    }

    /// The fusion job for a keyframe's fusion-pitch points (sensor frame) at `pose`.
    fn fuse_job(&self, pose: &Transform, points: Vec<(Vec3, Vec3)>, fill: Vec<PackedPoint>, view: Option<FreeSpaceView>) -> fusion::FuseJob {
        fusion::FuseJob {
            frame: None,
            pose: *pose,
            points,
            fill,
            later: None,
            view,
            leave_out_still: false,
            carve_margin_mm: self.config.noise.carve_margin_mm,
            carve_margin_per_mm: self.config.noise.carve_margin_per_mm,
        }
    }

    fn status(&self, inliers: usize, rmse_mm: f32, visibility_conflict: f32, keyframe: Option<u64>, relocalized: bool) -> TrackingStatus {
        TrackingStatus {
            state: self.state,
            current_pose: self.current_pose,
            inliers,
            rmse_mm,
            total_points_fused: self.fused.visible(),
            visibility_conflict,
            keyframe,
            relocalized,
            pose_without_points: false,
            laser_calibrating: false,
            laser_faint: false,
            laser_progress: None,
            room_light: false,
            too_fast_to_fuse: false,
            only_flat: false,
            locating: self.is_locating(),
            sides_alike: self.locating && self.alike_verdict() == Some(true),
            pictures_unusable: false,
            out_of_range: None,
        }
    }

    /// Projects the model into the depth image as seen from `pose` and returns the fraction of
    /// comparable points that lie clearly in front of the measured surface (see
    /// [`TrackingStatus::visibility_conflict`]). Model points behind the measurement are just
    /// occluded and do not count; points without a measurement are skipped.
    fn visibility_conflict(&self, pose: &Transform, depth: &DepthMap, k: PinholeIntrinsics) -> f32 {
        if self.shape_must_hold {
            if self.joint.feature_lock {
                return self.return_conflict(pose, depth, k, None, true);
            }
            return self.moved_conflict(pose, depth, k);
        }
        self.visibility_conflict_of(pose, depth, k, |_| true)
    }

    /// [`Self::visibility_conflict`], where only model points (world) that `counts` holds for can
    /// contradict the pose.
    fn visibility_conflict_of(&self, pose: &Transform, depth: &DepthMap, k: PinholeIntrinsics, counts: impl Fn(Vec3) -> bool) -> f32 {
        self.visibility_on(pose, depth, k, counts, |_, _| true)
    }

    fn visibility_on(&self, pose: &Transform, depth: &DepthMap, k: PinholeIntrinsics, counts: impl Fn(Vec3) -> bool, measured: impl Fn(Vec3, Vec3) -> bool) -> f32 {
        let _vc = scancraft_core::prof::span("x.visibility_conflict");
        const AGREE_MM: f32 = 4.0;
        const IN_FRONT_MM: f32 = 8.0;
        const EDGE_MM: f32 = 10.0;
        let to_sensor = pose.inverse();
        let matrix = to_sensor.to_mat4();
        let surfels = self.registration_model.surfels();
        let stride = (surfels.len() / 20_000).max(1);
        let (w, h) = (depth.width as i64, depth.height as i64);
        let (mut agree, mut conflict) = (0usize, 0usize);
        for s in surfels.iter().step_by(stride) {
            let p = matrix.transform_point3(s.position);
            // Only surfaces facing the sensor can be seen.
            if (to_sensor.rotation * s.normal).dot(p) >= 0.0 || p.y <= 1.0 {
                continue;
            }
            // Scanner frame (x right, y forward, z up) -> optical (x right, y down, z forward).
            let u = (k.fx * p.x / p.y + k.cx).round() as i64;
            let v = (k.fy * -p.z / p.y + k.cy).round() as i64;
            if u < 0 || v < 0 || u >= w || v >= h {
                continue;
            }
            let raw = depth.data[(v * w + u) as usize];
            if raw == 0 {
                continue;
            }
            // Skip depth discontinuities: at silhouettes a sub-pixel projection error lands model
            // points on the background behind an object, which is not a real contradiction.
            if u == 0 || v == 0 || u + 1 >= w || v + 1 >= h {
                continue;
            }
            let at_edge = [(-1i64, 0i64), (1, 0), (0, -1), (0, 1)].iter().any(|(du, dv)| {
                let n = depth.data[((v + dv) * w + u + du) as usize];
                n == 0 || (n as f32 - raw as f32).abs() * depth.scale_mm > EDGE_MM
            });
            if at_edge || !measured(s.position, p) {
                continue;
            }
            let diff = p.y - raw as f32 * depth.scale_mm;
            if diff.abs() <= AGREE_MM {
                agree += 1;
            } else if diff < -IN_FRONT_MM && counts(s.position) {
                conflict += 1;
            }
        }
        if agree + conflict < 200 {
            return 0.0; // too little shared view to judge either way
        }
        conflict as f32 / (agree + conflict) as f32
    }
}

/// `a ∘ b`: apply `b`, then `a`.
fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform {
        rotation: (a.rotation * b.rotation).normalize(),
        translation: a.rotation * b.translation + a.translation,
        scale: Vec3::ONE,
    }
}

pub(crate) fn surfel_point(s: &Surfel) -> Point3D {
    Point3D::new(s.position.to_array()).with_normal(s.normal.to_array()).with_color(scancraft_core::ColorRgba::GRAY)
}

#[cfg(test)]
mod return_tests;

#[cfg(test)]
mod continue_probes;

#[cfg(test)]
mod tests {
    use super::*;

    /// Three faces of a corner at (0, 300, 0): held in every direction.
    fn corner() -> PointCloud {
        let mut cloud = PointCloud::new();
        for i in 0..40 {
            for j in 0..40 {
                let (a, b) = (i as f32, j as f32);
                cloud.push(Point3D::new([a, 300.0, b]).with_normal([0.0, -1.0, 0.0]));
                cloud.push(Point3D::new([0.0, 300.0 - a, b]).with_normal([1.0, 0.0, 0.0]));
                cloud.push(Point3D::new([a, 300.0 - b, 0.0]).with_normal([0.0, 0.0, 1.0]));
            }
        }
        cloud
    }

    /// A picture the shape placed carries only what moved: it does not count towards the support a
    /// re-location has to reach.
    #[test]
    fn a_picture_placed_by_shape_does_not_count_as_usual_support() {
        for (by_shape, counted) in [(false, 3), (true, 0)] {
            let mut tracker = Tracker::new();
            tracker.register_frame(&corner());
            tracker.set_shape_must_hold(by_shape);
            for _ in 0..3 {
                assert_ne!(tracker.register_frame(&corner()).state, TrackingState::Lost);
            }
            assert_eq!(tracker.support_history.len(), counted, "by shape {by_shape}");
        }
    }

    /// Without print the still background, which the model holds from the first pictures, does not
    /// contradict a pose.
    #[test]
    fn the_still_background_does_not_contradict_a_pose_by_shape() {
        let k = PinholeIntrinsics { fx: 200.0, fy: 200.0, cx: 80.0, cy: 64.0 };
        // A wall that comes nearer in its right half.
        let data = (0..160 * 128).map(|i| if i % 160 < 80 { 3000 } else { 2600 }).collect();
        let depth = DepthMap { width: 160, height: 128, data, scale_mm: 0.1, intrinsics: Some(k) };
        let mut tracker = Tracker::new();
        tracker.register_frame(&depth.to_point_cloud(10.0, 500.0));
        tracker.joint.references.push_back((Transform::default(), depth.clone()));
        let aside = Transform::from_translation(Vec3::X * 15.0);
        assert!(tracker.visibility_conflict(&aside, &depth, k) > 0.05);
        tracker.set_shape_must_hold(true);
        assert!(tracker.visibility_conflict(&aside, &depth, k) < 0.01);
    }

    /// A laser cross as a line scanner sees it: 120 points on two 30 mm lines, under
    /// `MIN_ALIGN_SURFELS` registration surfels but over `MIN_FIXED_SURFELS`.
    fn sparse_cross(offset: Vec3) -> PointCloud {
        let mut cloud = PointCloud::new();
        for i in 0..60 {
            let t = i as f32 * 0.5 - 15.0;
            cloud.push(Point3D::new((offset + Vec3::new(t, 300.0, 0.0)).to_array()).with_normal([0.0, -1.0, 0.0]));
            cloud.push(Point3D::new((offset + Vec3::new(0.0, 300.0, t)).to_array()).with_normal([0.0, -1.0, 0.0]));
        }
        cloud
    }

    fn fixed(pose: Transform) -> Option<PoseHint> {
        Some(PoseHint { pose, kind: HintKind::Fixed })
    }

    /// A dense 24 x 24 mm patch on the world plane y = 100, as seen from a scanner at `t`.
    fn plane_seen_from(t: Vec3) -> PointCloud {
        let mut cloud = PointCloud::new();
        for i in 0..40 {
            for j in 0..40 {
                cloud.push(Point3D::new([i as f32 * 0.6 - t.x, 100.0, j as f32 * 0.6 - t.z]).with_normal([0.0, -1.0, 0.0]));
            }
        }
        cloud
    }

    /// A dense 24 x 24 mm patch on the world plane y = 100, shifted along world x by `ox`, as
    /// seen from a scanner at `t` (so the content changes while the pose barely moves).
    fn patch_seen_from(t: Vec3, ox: f32) -> PointCloud {
        let mut cloud = PointCloud::new();
        for i in 0..40 {
            for j in 0..40 {
                cloud.push(Point3D::new([ox + i as f32 * 0.6 - t.x, 100.0 - t.y, j as f32 * 0.6 - t.z]).with_normal([0.0, -1.0, 0.0]));
            }
        }
        cloud
    }

    /// 600 points on a 0.6 mm grid, a busy laser frame's worth, on a fresh patch every frame.
    fn busy_laser_frame(t: Vec3, ox: f32) -> PointCloud {
        let mut cloud = PointCloud::new();
        for i in 0..25 {
            for j in 0..24 {
                cloud.push(Point3D::new([ox + i as f32 * 0.6 - t.x, 100.0 - t.y, j as f32 * 0.6 - t.z]).with_normal([0.0, -1.0, 0.0]));
            }
        }
        cloud
    }

    #[test]
    fn a_turntable_recovery_cannot_turn_faster_than_the_platter() {
        // A box on a turntable at 4.4 deg/s (the owner's live pass): after a one-second loss the
        // re-location jumped 173 deg onto the box's symmetric view.
        let at = |deg: f32| Transform { rotation: Quat::from_rotation_z(deg.to_radians()), ..Transform::default() };
        let mut t = Tracker::new();
        t.set_turntable_turn_limit(true);
        for i in 0..30u64 {
            t.frame_time_ms = Some(i * 100);
            t.current_pose = at(4.4 * i as f32 / 10.0);
            t.record_acceptance(None);
        }
        let last = 4.4 * 2.9;
        t.frame_time_ms = Some(3900);
        assert!(!t.turn_limit_refuses(&at(last + 4.4)), "the platter's own turn is allowed");
        assert!(!t.turn_limit_refuses(&at(last - 10.0)), "noise and a slower turn are allowed");
        assert!(t.turn_limit_refuses(&at(last + 173.0)), "half a turn in a second is refused");
        assert!(t.turn_limit_refuses(&at(last - 40.0)));
        // A long loss allows more, but never the symmetric view of a slow turn.
        t.frame_time_ms = Some(2900 + 15_000);
        assert!(!t.turn_limit_refuses(&at(last + 66.0)));
        assert!(t.turn_limit_refuses(&at(last + 180.0)));
        // Handheld passes are not limited.
        t.set_turntable_turn_limit(false);
        assert!(!t.turn_limit_refuses(&at(last + 173.0)));
    }

    #[test]
    fn pose_led_passes_store_every_fused_frame_but_only_keyframes_on_the_gate() {
        // A laser line shows a new strip of surface in every frame, so every tracked frame is
        // fused and stored; the 3 mm / 2 deg keyframe gate must still decide what a keyframe is
        // (re-location, seed views, a reopened project's views). Before 2026-12-09 only the
        // keyframes were fused, so roughly every second frame's line was lost.
        let mut laser = Tracker::new();
        for k in 0..6 {
            let pose = Transform::from_translation(Vec3::new(0.5 * k as f32, 0.0, 0.0));
            laser.register_pose_led(&patch_seen_from(pose.translation, 40.0 * k as f32), None, fixed(pose), true);
        }
        laser.flush();
        assert_eq!(laser.keyframes().len(), 6, "every pose-led frame is stored");
        let keyframes: Vec<u64> = laser.keyframes().iter().filter(|k| k.is_keyframe()).map(|k| k.id).collect();
        assert_eq!(keyframes, vec![0], "0.5 mm steps stay under the keyframe gate");
        let stored = laser.surface().stored();
        assert!(stored > 5 * 1000, "every frame's points reached the model, not only the keyframe's ({stored})");

        // A rebuild from the saved frames keeps the non-keyframes' points too (the project only
        // stores keyframe data), and the keyframes stay what they were.
        let data: Vec<KeyframeData> = laser.keyframes().iter().map(Keyframe::to_data).collect();
        // The app rebuilds a laser pass with the pose-spread output rule on (`tracker_config`).
        let config = TrackerConfig { noise: NoiseConfig { surface: SurfaceFilter { min_view_spread_mm: POSE_LED_MIN_VIEW_SPREAD_MM, ..SurfaceFilter::default() }, ..NoiseConfig::default() }, ..TrackerConfig::default() };
        let rebuilt = Tracker::from_keyframes(config, data.into_iter().map(Keyframe::from_data).collect());
        assert_eq!(rebuilt.keyframes().len(), 6, "every stored frame is rebuilt");
        assert_eq!(rebuilt.keyframes().iter().filter(|k| k.is_keyframe()).count(), 1, "the keyframe set survives a rebuild");
        assert_eq!(rebuilt.surface().stored(), stored, "a reopened pass has the same model");
        assert_eq!(rebuilt.fused_points().len(), laser.fused_points().len());

        // A scanner held still over already-scanned surface repeats the same line: every frame
        // is now fused, but each surfel's own observations all come from one place, so the
        // pose-led output rule still confirms nothing (this is what keeps wrong pairings out).
        let mut still = Tracker::new();
        for _ in 0..6 {
            still.register_pose_led(&patch_seen_from(Vec3::ZERO, 0.0), None, fixed(Transform::default()), true);
        }
        still.flush();
        assert_eq!(still.keyframes().len(), 6, "every frame is stored");
        assert!(still.surface().stored() > 1000, "and fused");
        assert!(still.fused_points().is_empty(), "one viewpoint is still not confirmation");
    }

    #[test]
    fn dense_depth_passes_still_store_keyframes_only() {
        // Full-field HD, VCSEL and Hybrid see the same surface again: nothing changes for them;
        // a frame that does not cross the gate is neither fused nor stored.
        let mut depth = Tracker::new();
        for k in 0..6 {
            let pose = Transform::from_translation(Vec3::new(0.5 * k as f32, 0.0, 0.0));
            depth.register_with(&patch_seen_from(pose.translation, 40.0 * k as f32), None, fixed(pose));
        }
        depth.flush();
        assert_eq!(depth.keyframes().len(), 1, "a dense pass stores only keyframes");
        assert!(depth.keyframes().iter().all(|k| k.is_keyframe()));
        let stored = depth.surface().stored();
        assert!((1000..2500).contains(&stored), "only the first frame was fused ({stored})");
    }

    #[test]
    fn a_pose_led_frame_fuses_well_inside_a_frame_interval() {
        // Fusing every laser frame must stay cheap: 600 points a frame, 60 frames. The scanner's
        // frames arrive every ~35 ms; before, the same work happened only for keyframes (about
        // every second frame). Generous bound: the measured value is printed for the report.
        let mut laser = Tracker::new();
        let started = std::time::Instant::now();
        for k in 0..60 {
            let pose = Transform::from_translation(Vec3::new(0.5 * k as f32, 0.0, 0.0));
            laser.register_pose_led(&busy_laser_frame(pose.translation, 6.0 * k as f32), None, fixed(pose), true);
        }
        laser.flush();
        let per_frame = started.elapsed().as_secs_f64() * 1e3 / 60.0;
        println!("pose-led tracking + fusion: {per_frame:.2} ms per frame (600 points, fusion flushed each frame)");
        assert!(per_frame < 20.0, "{per_frame:.2} ms per frame would not keep up with the scanner");
    }

    #[test]
    fn pose_led_output_needs_a_spread_out_view_but_depth_tracking_does_not() {
        let start = Transform::default();
        // Dense depth tracking (Full-field HD, VCSEL, Hybrid): the first keyframe is output at
        // once, exactly as before; the pose-spread rule never turns on.
        let mut depth = Tracker::new();
        depth.register_with(&plane_seen_from(start.translation), None, fixed(start));
        depth.flush();
        assert!(!depth.fused_points().is_empty(), "depth frames keep their old output");
        assert_eq!(depth.config.noise.surface.min_view_spread_mm, 0.0);

        // Pose-led (laser lines): one viewpoint is not confirmation...
        let mut laser = Tracker::new();
        laser.register_pose_led(&plane_seen_from(start.translation), None, fixed(start), true);
        laser.flush();
        assert_eq!(laser.config.noise.surface.min_view_spread_mm, POSE_LED_MIN_VIEW_SPREAD_MM);
        assert!(laser.fused_points().is_empty(), "a single viewpoint is not confirmed surface");

        // ...until the scanner has moved far enough for the same surface to be seen from there.
        let moved = Transform::from_translation(Vec3::new(-5.0, 0.0, 0.0));
        laser.register_pose_led(&plane_seen_from(moved.translation), None, fixed(moved), true);
        laser.flush();
        assert!(!laser.fused_points().is_empty(), "surface seen from two spread-out positions is output");
    }

    #[test]
    fn follow_pose_moves_on_fixed_poses_only_and_keeps_nothing() {
        let mut t = Tracker::new();
        let prior = Some(PoseHint { pose: Transform::from_translation(Vec3::X), kind: HintKind::Prior });
        assert_eq!(t.follow_pose(prior).state, TrackingState::Idle, "nothing tracked yet: idle, not lost");
        let a = Transform::from_translation(Vec3::new(5.0, 0.0, 0.0));
        let s = t.follow_pose(fixed(a));
        assert_eq!((s.state, s.current_pose), (TrackingState::Tracking, a));
        let s = t.follow_pose(prior);
        assert_eq!((s.state, s.current_pose), (TrackingState::Lost, a), "a prior does not move the pose");
        assert_eq!(t.follow_pose(None).state, TrackingState::Lost);
        assert!(!t.has_model() && t.fused_points().is_empty() && t.keyframes().is_empty());
    }

    /// A 12 mm laser trace over a small part: 16 points, ~5 registration voxels of 2.5 mm, well
    /// under `MIN_FIXED_SURFELS` but a real stretch of surface.
    fn short_trace() -> PointCloud {
        let mut cloud = PointCloud::new();
        for k in 0..16 {
            let x = -6.0 + 0.8 * k as f32;
            cloud.push(Point3D::new([x, 100.0, 0.0]).with_normal([0.0, -1.0, 0.0]));
        }
        cloud
    }

    #[test]
    fn a_short_pose_led_trace_fuses_when_the_pose_comes_from_markers() {
        let cloud = short_trace();
        let surfels = VoxelMap::from_points(TrackerConfig::default().registration_voxel_mm, cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal)))).surfels().len();
        assert!(surfels < MIN_FIXED_SURFELS, "{surfels} registration surfels");
        assert!(trace_length(&cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).collect::<Vec<_>>()) >= MIN_POSE_LED_TRACE_MM);

        // Pose-led (laser lines) with a fixed pose: kept, because the trace covers 12 mm.
        let mut laser = Tracker::new();
        let s = laser.register_pose_led(&cloud, None, fixed(Transform::default()), true);
        assert_eq!(s.state, TrackingState::Tracking);
        assert!(s.keyframe.is_some(), "the first frame starts the world");
        assert_eq!(laser.keyframes().len(), 1, "the short trace was fused");

        // Dense depth with the same sparse cloud is unchanged: no pose-led rule applies, and a
        // frame this sparse is not stored.
        let mut depth = Tracker::new();
        depth.register_with(&cloud, None, fixed(Transform::default()));
        assert!(depth.keyframes().is_empty(), "a dense frame this sparse is still not stored");
    }

    /// A laser line over a 0.25 mm step, sampled every 0.2 mm: the step falls inside one 0.3 mm
    /// fusion voxel, so thinning in the sensor frame would average the two levels there.
    fn relief_line() -> PointCloud {
        let mut cloud = PointCloud::new();
        for k in 0..51 {
            let x = -5.0 + 0.2 * k as f32;
            let y = if x < -0.21 { 100.0 } else { 100.25 };
            cloud.push(Point3D::new([x, y, 0.0]).with_normal([0.0, -1.0, 0.0]));
        }
        cloud
    }

    #[test]
    fn a_laser_frame_keeps_its_relief_step_through_fusion() {
        // What the old 0.3 mm sensor-frame thinning did to the same line, for the report.
        let cloud = relief_line();
        let thinned = VoxelMap::from_points(0.3, cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))));
        let inter = thinned.surfels().iter().filter(|s| s.position.y > 100.06 && s.position.y < 100.19).count();
        println!("0.3 mm thinning: {} of {} samples kept, {inter} averaged across the step", thinned.len(), cloud.points.len());
        let mut laser = Tracker::new();
        laser.register_pose_led(&cloud, None, fixed(Transform::default()), true);
        let pts = laser.keyframes()[0].sensor_points();
        assert!(pts.len() >= 45, "kept {} of 51 samples", pts.len());
        let levels = |lo: f32, hi: f32| pts.iter().filter(|(p, _)| (lo..=hi).contains(&p.y)).count();
        assert!(levels(99.95, 100.05) >= 10, "the lower level survives");
        assert!(levels(100.20, 100.30) >= 10, "the raised level survives");
        let intermediate = pts.iter().filter(|(p, _)| p.y > 100.06 && p.y < 100.19).count();
        assert_eq!(intermediate, 0, "{intermediate} points averaged across the 0.25 mm step");
    }

    #[test]
    fn a_sparse_frame_with_a_fixed_pose_starts_the_world_and_leaves_lost() {
        let cloud = sparse_cross(Vec3::ZERO);
        let surfels = VoxelMap::from_points(TrackerConfig::default().registration_voxel_mm, cloud.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal)))).surfels().len();
        assert!((MIN_FIXED_SURFELS..MIN_ALIGN_SURFELS).contains(&surfels), "{surfels} surfels");

        // Without a pose such a frame is still not aligned.
        let mut t = Tracker::new();
        assert_eq!(t.register_with(&cloud, None, None).state, TrackingState::Idle);

        // With a fixed pose the first frame starts the world.
        let mut t = Tracker::new();
        let first = t.register_with(&cloud, None, fixed(Transform::default()));
        assert_eq!(first.state, TrackingState::Tracking);
        assert_eq!(t.keyframes().len(), 1);

        // One frame without a pose, then the fixed pose again: tracking resumes (it stayed Lost
        // for good before 2026-12-05), and a moved frame is kept.
        assert_eq!(t.skip_frame_as_lost().state, TrackingState::Lost);
        let moved = Transform { translation: Vec3::new(5.0, 0.0, 0.0), ..Transform::default() };
        let back = t.register_with(&cloud, None, fixed(moved));
        assert_eq!(back.state, TrackingState::Tracking);
        assert_eq!(t.keyframes().len(), 2);

        // A frame too sparse to keep follows the fixed pose but stores nothing (it used to repeat
        // the previous state, e.g. Lost, without looking at the pose).
        t.skip_frame_as_lost();
        let mut few = PointCloud::new();
        for i in 0..4 {
            few.push(Point3D::new([i as f32 * 10.0, 300.0, 0.0]).with_normal([0.0, -1.0, 0.0]));
        }
        let far = Transform { translation: Vec3::new(20.0, 0.0, 0.0), ..Transform::default() };
        let followed = t.register_with(&few, None, fixed(far));
        assert_eq!(followed.state, TrackingState::Tracking);
        assert!((followed.current_pose.translation - far.translation).length() < 1e-6);
        assert_eq!(followed.keyframe, None);
        assert_eq!(t.keyframes().len(), 2);

        // Lost from the very first frame (run B's pattern) also recovers.
        let mut t = Tracker::new();
        t.skip_frame_as_lost();
        assert_eq!(t.register_with(&cloud, None, fixed(Transform::default())).state, TrackingState::Tracking);
        assert_eq!(t.keyframes().len(), 1);
    }

    /// STATUS B2: a pose-led (laser) frame without a fixed pose reported the previous state, so
    /// the app said "Tracking" while no pose came. It is `Idle` before the model exists (no lost
    /// frame counted) and `Lost` after; an empty frame follows a fixed pose without fusing.
    #[test]
    fn pose_led_frames_without_a_fixed_pose_say_so() {
        let cloud = sparse_cross(Vec3::ZERO);
        let mut t = Tracker::new();
        assert_eq!(t.register_pose_led(&cloud, None, None, true).state, TrackingState::Idle);
        assert_eq!(t.skip_frame_as_lost().state, TrackingState::Idle, "nothing tracked yet: waiting, not lost");
        assert_eq!(t.lost_frames, 0);
        assert_eq!(t.register_pose_led(&cloud, None, fixed(Transform::default()), true).state, TrackingState::Tracking);

        // No pose (or only a prior, which a frame this sparse cannot use): lost, pose kept.
        let s = t.register_pose_led(&cloud, None, None, true);
        assert_eq!((s.state, s.current_pose), (TrackingState::Lost, Transform::default()));
        let prior = Some(PoseHint { pose: Transform::from_translation(Vec3::new(3.0, 0.0, 0.0)), kind: HintKind::Prior });
        assert_eq!(t.register_pose_led(&cloud, None, prior, true).state, TrackingState::Lost);
        // The plain entry point keeps its old behaviour for other callers.
        assert_eq!(t.register_with(&cloud, None, None).state, TrackingState::Lost);

        // An empty frame with a fixed pose: followed, nothing kept.
        let moved = Transform::from_translation(Vec3::new(4.0, 0.0, 0.0));
        let s = t.register_pose_led(&PointCloud::new(), None, fixed(moved), true);
        assert_eq!(s.state, TrackingState::Tracking);
        assert_eq!(s.current_pose, moved);
        assert_eq!((s.keyframe, t.keyframes().len()), (None, 1));
    }

    #[test]
    fn a_few_stray_points_with_a_fixed_pose_are_not_fused() {
        let mut cloud = PointCloud::new();
        for i in 0..5 {
            cloud.push(Point3D::new([i as f32 * 10.0, 300.0, 0.0]).with_normal([0.0, -1.0, 0.0]));
        }
        let mut t = Tracker::new();
        assert_eq!(t.register_with(&cloud, None, fixed(Transform::default())).state, TrackingState::Idle);
        assert!(t.keyframes().is_empty());
    }

    /// A bumpy, non-symmetric surface patch ~120 x 120 mm with normals, in world coordinates.
    pub(super) fn scene() -> Vec<(Vec3, Vec3)> {
        let height = |x: f32, z: f32| {
            8.0 * (x * 0.05).sin() * (z * 0.07).cos() + 15.0 * (-((x - 20.0).powi(2) + (z + 10.0).powi(2)) / 400.0).exp()
                + 0.04 * x
        };
        let mut pts = Vec::new();
        let step = 0.6;
        let n = (120.0 / step) as i32;
        for i in 0..n {
            for j in 0..n {
                let (x, z) = (-60.0 + i as f32 * step, -60.0 + j as f32 * step);
                let y = 250.0 - height(x, z);
                let dx = (height(x + 0.1, z) - height(x - 0.1, z)) / 0.2;
                let dz = (height(x, z + 0.1) - height(x, z - 0.1)) / 0.2;
                // Surface y = 250 - h(x,z); normal facing the scanner (-Y).
                let normal = Vec3::new(-dx, -1.0, -dz).normalize();
                pts.push((Vec3::new(x, y, z), normal));
            }
        }
        pts
    }

    /// What the sensor sees from `pose` (world <- sensor): the scene in sensor coordinates,
    /// cropped to a 90 mm wide window around the optical axis, with deterministic noise.
    fn observe(scene: &[(Vec3, Vec3)], pose: &Transform, seed: u32) -> PointCloud {
        let inv = pose.inverse();
        let mut s = seed.wrapping_mul(2654435761).max(1);
        let mut noise = || {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            (s as f32 / u32::MAX as f32 - 0.5) * 0.5 // +-0.25 mm
        };
        let mut cloud = PointCloud::new();
        for &(p, n) in scene {
            let q = inv.transform_point3(p);
            if q.x.abs() < 45.0 && q.z.abs() < 45.0 {
                let q = q + Vec3::new(0.0, noise(), 0.0);
                cloud.push(Point3D::new(q.to_array()).with_normal((inv.rotation * n).to_array()));
            }
        }
        cloud
    }

    fn pose_at(k: usize) -> Transform {
        let t = k as f32;
        Transform {
            translation: Vec3::new(t * 1.5, (t * 0.3).sin() * 4.0, -t * 1.0),
            rotation: Quat::from_euler(glam::EulerRot::XYZ, t * 0.008, 0.0, t * 0.012),
            scale: Vec3::ONE,
        }
    }

    #[test]
    fn follows_a_moving_scanner_without_drift() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..25 {
            let status = tracker.register_frame(&observe(&scene, &pose_at(k), k as u32 + 1));
            assert_ne!(status.state, TrackingState::Lost, "frame {k}");
            let truth = pose_at(k);
            let err_t = (status.current_pose.translation - truth.translation).length();
            let err_r = status.current_pose.rotation.angle_between(truth.rotation);
            assert!(err_t < 0.6, "frame {k}: translation error {err_t:.3} mm");
            assert!(err_r < 0.006, "frame {k}: rotation error {err_r:.4} rad");
        }
    }

    #[test]
    fn track_only_frames_follow_the_pose_but_fuse_and_keep_nothing() {
        let scene = scene();
        let mut tracker = Tracker::new();
        // Without a model there is nothing to follow, and nothing may start one.
        let status = tracker.register_track_only(&observe(&scene, &pose_at(0), 1), None, None);
        assert_eq!((status.inliers, tracker.keyframes().len(), tracker.fused_points().len()), (0, 0, 0));
        for k in 0..5 {
            tracker.register_frame(&observe(&scene, &pose_at(k), k as u32 + 1));
        }
        tracker.flush();
        let (keyframes, fused) = (tracker.keyframes().len(), tracker.fused_points().len());
        // Frames 5-9 only follow: the pose moves with the scanner, the model stays as it is.
        for k in 5..10 {
            let status = tracker.register_track_only(&observe(&scene, &pose_at(k), k as u32 + 1), None, None);
            assert_ne!(status.state, TrackingState::Lost, "frame {k}");
            assert!(status.keyframe.is_none());
            let err_t = (status.current_pose.translation - pose_at(k).translation).length();
            assert!(err_t < 0.6, "frame {k}: translation error {err_t:.3} mm");
        }
        tracker.flush();
        assert_eq!(tracker.keyframes().len(), keyframes, "a followed frame became a keyframe");
        assert_eq!(tracker.fused_points().len(), fused, "a followed frame was fused");
        // The next fused frame continues from there, without re-location.
        let status = tracker.register_frame(&observe(&scene, &pose_at(10), 11));
        assert!(!status.relocalized && status.state != TrackingState::Lost);
        assert!((status.current_pose.translation - pose_at(10).translation).length() < 0.6);
    }

    #[test]
    fn stale_near_return_requires_a_second_view() {
        let scene = scene();
        let mut tracker = Tracker::new();
        tracker.set_frame_context(1, 1000, false);
        tracker.register_frame(&observe(&scene, &pose_at(0), 1));
        tracker.skip_frame_as_lost();
        tracker.set_frame_context(2, 2010, false);
        let back = tracker.register_frame(&observe(&scene, &pose_at(1), 2));
        assert!(back.relocalized && back.keyframe.is_none());
        tracker.set_frame_context(3, 2060, false);
        let next = tracker.register_frame(&observe(&scene, &pose_at(2), 3));
        assert_ne!(next.state, TrackingState::Lost);
        assert!(tracker.confirmed_relocation());
    }

    #[test]
    fn direct_recovery_does_not_extrapolate_the_whole_jump() {
        let scene = scene();
        for (delivery_gap, fixed) in [(true, false), (false, false), (true, true), (false, true)] {
            let mut tracker = Tracker::new();
            for k in 0..5 {
                tracker.register_frame(&observe(&scene, &pose_at(k), k as u32 + 1));
            }
            if !delivery_gap {
                for _ in 0..3 {
                    tracker.skip_frame_as_lost();
                }
            }
            let pose = pose_at(8);
            let cloud = observe(&scene, &pose, 9);
            let hint = fixed.then_some(PoseHint { pose, kind: HintKind::Fixed });
            let status = if delivery_gap {
                tracker.register_recovery(&cloud, None, hint)
            } else {
                tracker.register_with(&cloud, None, hint)
            };
            assert_ne!(status.state, TrackingState::Lost);
            assert!(!status.relocalized);
            assert!(status.current_pose.translation.distance(pose.translation) < 0.6);
            let next = tracker.predicted_pose();
            assert!(next.translation.distance(status.current_pose.translation) < 0.01,
                "jump became velocity (delivery_gap={delivery_gap}, fixed={fixed})");
            assert!(next.rotation.angle_between(status.current_pose.rotation) < 0.001);
        }
    }

    #[test]
    fn holding_still_adds_no_new_surface() {
        let scene = scene();
        let mut tracker = Tracker::new();
        tracker.register_frame(&observe(&scene, &pose_at(0), 1));
        tracker.flush();
        let first = tracker.take_new_points().len();
        assert!(first > 1000);
        for k in 0..10 {
            tracker.register_frame(&observe(&scene, &pose_at(0), 100 + k));
        }
        tracker.flush();
        let later = tracker.take_new_points().len();
        // Noise touches a few neighbouring voxels; the model must not keep growing like a stack.
        assert!(later < first / 3, "first {first}, after 10 still frames {later}");
        assert!(tracker.current_pose.translation.length() < 0.3);
    }


    /// The depth image a scanner at `pose` takes of `scene`: the nearest point in every pixel.
    pub(crate) fn depth_of(scene: &[(Vec3, Vec3)], pose: &Transform) -> DepthMap {
        let mut depth = wall_depth(false);
        depth.data.fill(0);
        let (k, inv) = (depth.intrinsics.unwrap(), pose.inverse());
        for &(p, _) in scene {
            let q = inv.transform_point3(p);
            let (u, v) = ((k.fx * q.x / q.y + k.cx).round(), (k.cy - k.fy * q.z / q.y).round());
            if q.y < 1. || u < 0. || v < 0. || u >= depth.width as f32 || v >= depth.height as f32 {
                continue;
            }
            let pixel = &mut depth.data[v as usize * depth.width as usize + u as usize];
            let raw = (q.y / depth.scale_mm) as u16;
            if *pixel == 0 || raw < *pixel {
                *pixel = raw;
            }
        }
        depth
    }

    /// Registers what a scanner at `pose` sees at `ms`.
    fn see(t: &mut Tracker, ms: u64, scene: &[(Vec3, Vec3)], pose: &Transform, seed: u32) -> TrackingStatus {
        t.set_frame_context(ms / 10, ms, false);
        t.register_with(&observe(scene, pose, seed), Some(&depth_of(scene, pose)), None)
    }

    #[test]
    fn recovery_uses_the_elapsed_time_after_tracking_only() {
        let mut t = Tracker::new();
        let shape = scene_wide();
        for i in 0..9 {
            see(&mut t, 50 * i, &shape, &at_x(i as f32 * 2.), i as u32);
        }
        t.set_frame_context(14, 700, false);
        let status = t.register_recovery(&observe(&shape, &at_x(28.), 14), Some(&depth_of(&shape, &at_x(28.))), None);
        assert_ne!(status.state, TrackingState::Lost);
        let predicted = t.predicted_pose();
        assert!((predicted.translation.x - 30.).abs() < 1., "{predicted:?}");
        let next = see(&mut t, 750, &shape, &at_x(30.), 15);
        assert!(next.current_pose.translation.distance(at_x(30.).translation) < 5.);
        assert!(next.current_pose.rotation.angle_between(Quat::IDENTITY).to_degrees() < 1.);
    }

    #[test]
    fn second_view_after_five_missing_turntable_frames_follows_the_orbit() {
        let mut t = Tracker::new();
        let shape = scene_wide();
        let centre = Vec3::new(0., 250., 0.);
        let orbit = |i: u64| {
            let rotation = Quat::from_rotation_z((i as f32 * 1.5).to_radians());
            Transform { rotation, translation: centre - rotation * centre, scale: Vec3::ONE }
        };
        for i in (0..9).chain(14..=15) {
            t.set_frame_context(i, 50 * i, false);
            let (cloud, depth) = (observe(&shape, &orbit(i), i as u32), depth_of(&shape, &orbit(i)));
            let status = if i == 14 {
                t.register_recovery(&cloud, Some(&depth), None)
            } else {
                t.register_with(&cloud, Some(&depth), None)
            };
            assert_ne!(status.state, TrackingState::Lost, "frame {i}");
            if i == 15 {
                assert!(status.current_pose.translation.distance(orbit(i).translation) < 5.);
                assert!(status.current_pose.rotation.angle_between(orbit(i).rotation).to_degrees() < 1.);
            }
        }
    }

    #[test]
    fn recovery_near_the_last_view_can_use_less_than_reference_support() {
        let model = scene_wide();
        let last = at_x(156.);
        let depth = depth_of(&model, &last);
        // After more than a second a 40 mm patch of this surface is flat to within the 4 mm band
        // and stays lost; 50 mm have enough shape.
        for (missing, half) in [(12, 20.), (30, 25.), (160, 25.)] {
            let mut tracker = wide_pass_then_lost(missing);
            let mut recovered = false;
            for k in 0..2 {
                context(&mut tracker, 40 + missing + k, false);
                let patch = crop(&observe(&model, &last, 100 + k as u32), half);
                let status = tracker.register_with(&patch, Some(&depth), None);
                if status.state != TrackingState::Lost {
                    assert!(status.current_pose.translation.distance(last.translation) < 5.);
                    recovered = true;
                    break;
                }
            }
            assert!(recovered, "still lost after {missing} missing frames");
        }
    }

    #[test]
    fn recovery_prediction_has_a_time_horizon_not_a_frame_count() {
        for period in [10, 47, 66, 155] {
            let mut t = Tracker::new();
            for frame in 0..10 {
                let ms = frame * period;
                let pose = at_x(ms as f32 * 0.01);
                t.recent.push(t.last_accepted, ms, pose);
                t.last_accepted = Some((ms, pose));
            }
            let now = 9 * period + 3500;
            let pose = t.recent.predict(now, MIN_SUPPORT_HISTORY).unwrap();
            assert!(pose.translation.distance(at_x(now as f32 * 0.01).translation) < 0.01);
        }
    }

    #[test]
    fn recovery_from_a_different_handheld_direction() {
        let mut tracker = Tracker::new();
        let model = scene();
        let pivot = Vec3::Y * 250.;
        for k in 0..8 {
            see(&mut tracker, k * 50, &model, &Transform::default(), k as u32);
        }
        let mut placed = false;
        for i in 0..10 {
            let rotation = Quat::from_rotation_z((25. + i as f32).to_radians());
            let pose = Transform { rotation, translation: pivot - rotation * pivot - rotation * Vec3::Y * 80., scale: Vec3::ONE };
            let status = see(&mut tracker, 3500 + i * 50, &model, &pose, 80 + i as u32);
            if status.state != TrackingState::Lost {
                assert!(status.current_pose.translation.distance(pose.translation) < 5., "{status:?}");
                assert!(status.current_pose.rotation.angle_between(rotation).to_degrees() < 1.);
                placed = true;
                break;
            }
        }
        assert!(placed, "no start reached the handheld view");
    }


    /// A flat table 400 mm wide at 250 mm, and on it a box of three visible faces at x = 100 mm or
    /// a ramp at x = 0.
    fn table_with(ramp: bool) -> Vec<(Vec3, Vec3)> {
        let mut pts = Vec::new();
        for i in -200..200 {
            for j in -60..60 {
                pts.push((Vec3::new(i as f32, 250., j as f32), -Vec3::Y));
            }
        }
        for i in 0..30 {
            for j in 0..30 {
                let (a, b) = (i as f32, j as f32);
                if ramp {
                    let n = Vec3::new(0.6, -1., 0.6).normalize();
                    pts.push((Vec3::new(a - 15., 212. + 0.6 * (a + b), b - 15.), n));
                } else {
                    pts.push((Vec3::new(100. + a, 220. - 0.1 * a, b - 15.), Vec3::new(-0.1, -1., 0.).normalize()));
                    pts.push((Vec3::new(100., 220. + a, b - 15.), -Vec3::X));
                    pts.push((Vec3::new(100. + b, 220. + a, -15.), -Vec3::Z));
                }
            }
        }
        pts
    }

    /// Handheld return after 3 s. The table is flat everywhere; only what stands on it says where
    /// the scanner is. A view of an unknown ramp must stay lost, however well its table fits, and a
    /// view of the known box must come back although its residual is above the pass's own.
    #[test]
    fn a_far_handheld_return_is_not_decided_by_the_table_alone() {
        let known = table_with(false);
        let unknown = table_with(true);
        for (right, scene, at) in [(false, &unknown, -15.), (true, &known, 110.)] {
            let mut t = Tracker::new();
            for k in 0..12 {
                see(&mut t, k * 50, &known, &at_x(110. + k as f32), k as u32);
            }
            assert_ne!(t.state, TrackingState::Lost);
            let kept = t.keyframes().len();
            let mut placed = false;
            for i in 0..8 {
                t.set_frame_context(70 + i, 3500 + i * 50, false);
                let pose = at_x(at + 4. * i as f32);
                let mut view = observe(scene, &pose, 80 + i as u32);
                for (j, p) in view.points.iter_mut().enumerate() {
                    p.position[1] += if j % 2 == 0 { 0.25 } else { -0.25 };
                }
                let status = t.register_with(&view, Some(&depth_of(scene, &pose)), None);
                if status.state != TrackingState::Lost {
                    assert!(right, "placed an unknown view by its table: {status:?}");
                    // The first frame, at x = 110, is the origin of the pass.
                    let truth = at_x(pose.translation.x - 110.);
                    assert!(status.current_pose.translation.distance(truth.translation) < 3., "{status:?}");
                    placed = true;
                    break;
                }
                assert_eq!(t.keyframes().len(), kept);
            }
            assert_eq!(placed, right, "{:?}", t.last_fit().loss_reason);
        }
    }

    /// Resume after a pause: the scanner is held still where it was, or already moving.
    #[test]
    fn a_pause_ends_where_it_began_without_moving_the_scanner() {
        let known = table_with(false);
        for (step, noise) in [(0f32, 0f32), (0., 0.1), (1., 0.1)] {
            let mut t = Tracker::new();
            for k in 0..30 {
                see(&mut t, k * 50, &known, &at_x(80. + k as f32), k as u32);
            }
            assert_ne!(t.state, TrackingState::Lost);
            let back = (0..10u64).find(|&i| {
                t.set_frame_context(130 + i, 6450 + i * 50, false);
                let pose = at_x(109. + step * i as f32);
                let mut view = observe(&known, &pose, 80 + i as u32);
                for (j, p) in view.points.iter_mut().enumerate() {
                    p.position[1] += if j % 2 == 0 { noise } else { -noise };
                }
                t.register_with(&view, Some(&depth_of(&known, &pose)), None).state != TrackingState::Lost
            });
            assert!(back.is_some_and(|i| i <= 1), "step {step}, noise {noise}: back {back:?}, {:?}", t.last_fit().loss_reason);
        }
    }

    #[test]
    fn recovery_free_space_samples_only_the_retained_views() {
        let mut t = Tracker::new();
        let cloud = observe(&scene(), &Transform::default(), 11);
        let depth = wall_depth(false);
        for i in 0..24 {
            t.register_with(&cloud, None, fixed(at_x(5. * i as f32)));
        }
        let count = t.keyframes.len();
        for (i,k) in t.keyframes.iter_mut().enumerate() {
            k.discarded = i % 2 == 0;
            k.view = FreeSpaceView::from_depth(&depth, 2);
        }
        let views = t.older_views();
        assert_eq!(views.len(), MIN_SUPPORT_HISTORY);
        assert!(views.last().unwrap().0.translation.distance(t.keyframes[count - 1].pose.inverse().translation) < 0.01);
    }


    /// Back far from where the pass was lost: the first frame that fits is only remembered, the
    /// second one that agrees counts, also when the scanner is held still or moves 30 mm between
    /// two slow frames.
    #[test]
    fn a_return_needs_a_second_frame_that_agrees() {
        let model = scene_wide();
        for (dt, step) in [(50, 0f32), (50, 4.), (150, 30.)] {
            let mut t = wide_pass_then_lost(40);
            let before = t.keyframes().len();
            let start = 1000 + 50 * 80;
            let first = see(&mut t, start, &model, &at_x(60.), 42);
            assert_eq!((first.state, first.relocalized), (TrackingState::Lost, true), "{step} mm in {dt} ms: {first:?}");
            assert!(t.has_pending_return() && !t.has_unconfirmed(), "the pose is still the one before the loss");
            assert!(t.predicted_pose().translation.distance(at_x(156.).translation) < 8.);
            assert_eq!(t.keyframes().len(), before);
            let pose = at_x(60. + step);
            let second = see(&mut t, start + dt, &model, &pose, 43);
            assert_ne!(second.state, TrackingState::Lost, "{step} mm in {dt} ms: {:?}", t.last_fit().loss_reason);
            assert!(second.current_pose.translation.distance(pose.translation) < 2., "{second:?}");
            assert!(!t.has_pending_return());
        }
    }

    /// The pass's own scatter decides how rough a returning view may be. From another direction a
    /// view is rougher than its neighbours in the pass; much rougher it is another surface.
    #[test]
    fn a_returning_view_may_be_rougher_than_the_pass_but_not_much() {
        let model = scene_wide();
        // `observe` has 0.144 mm; the pass is 0.17 to 0.20 mm rough.
        let rough = |pose: &Transform, seed: u32, mm: f32| {
            let mut view = observe(&model, pose, seed);
            let more = (mm * mm - 0.144 * 0.144).max(0.).sqrt();
            for (j, p) in view.points.iter_mut().enumerate() {
                p.position[1] += if j % 2 == 0 { more } else { -more };
            }
            view
        };
        for (times, back) in [(1f32, true), (1.5, true), (3., false)] {
            let mut t = Tracker::new();
            for k in 0..40u64 {
                let pose = at_x(k as f32 * 4.);
                t.set_frame_context(k, 50 * k, false);
                t.register_with(&rough(&pose, k as u32, 0.17 + 0.01 * (k % 4) as f32), Some(&depth_of(&model, &pose)), None);
            }
            assert_ne!(t.state, TrackingState::Lost);
            let mut state = TrackingState::Lost;
            for i in 0..4u64 {
                let pose = at_x(60. + 4. * i as f32);
                t.set_frame_context(100 + i, 5000 + 50 * i, false);
                let status = t.register_with(&rough(&pose, 80 + i as u32, times * 0.185), Some(&depth_of(&model, &pose)), None);
                state = status.state;
                if state != TrackingState::Lost {
                    assert!(status.current_pose.translation.distance(pose.translation) < 2., "{status:?}");
                    break;
                }
            }
            assert_eq!(state != TrackingState::Lost, back, "{times} times as rough: {:?}", t.last_fit().loss_reason);
        }
    }

    /// Only the table is in view after a loss. It fits the model of the table anywhere, but the
    /// depth image shows no box where the model has one, and nothing says where the scanner is.
    #[test]
    fn a_view_of_the_table_alone_stays_lost() {
        let known = table_with(false);
        for away in [600, 3000] {
            let mut t = Tracker::new();
            for k in 0..30 {
                see(&mut t, k * 50, &known, &at_x(80. + k as f32), k as u32);
            }
            assert_ne!(t.state, TrackingState::Lost);
            let kept = t.keyframes().len();
            // One frame that shows nothing: the tracker knows that it is lost.
            t.set_frame_context(200, 1500, false);
            t.skip_frame_as_lost();
            for i in 0..8 {
                let pose = at_x(-60. - 2. * i as f32);
                let status = see(&mut t, 1450 + away + i * 50, &known, &pose, 80 + i as u32);
                assert_eq!(status.state, TrackingState::Lost, "{away} ms, frame {i}: {status:?}");
                assert!(away < 1000 || status.only_flat, "{away} ms, frame {i}: {:?}", t.last_fit().loss_reason);
            }
            assert_eq!(t.keyframes().len(), kept);
            // Back at the box.
            let back = (0..3u64).any(|i| {
                let pose = at_x(100. + 2. * i as f32);
                let status = see(&mut t, 1450 + away + 1500 + i * 50, &known, &pose, 90 + i as u32);
                // The first frame of the pass, at x = 80, is its origin.
                status.state != TrackingState::Lost && {
                    assert!(status.current_pose.translation.distance(at_x(pose.translation.x - 80.).translation) < 2., "{status:?}");
                    true
                }
            });
            assert!(back, "{away} ms: {:?}", t.last_fit().loss_reason);
        }
    }

    /// A post on a platter whose two sides are alike: turned by half it looks the same.
    fn twin_post() -> Vec<(Vec3, Vec3)> {
        let radius = |a: f32| 32. + 7. * (2. * a).cos() + 2.5 * (4. * a + 0.7).sin();
        let mut pts = Vec::new();
        for i in 0..360 {
            let a = (i as f32).to_radians();
            let (r, dr) = (radius(a), (radius(a + 0.01) - radius(a - 0.01)) / 0.02);
            let out = Vec3::new(a.cos(), a.sin(), 0.);
            let normal = (out * r - Vec3::new(-a.sin(), a.cos(), 0.) * dr).normalize();
            for j in -40..=40 {
                let z = 0.8 * j as f32;
                let swell = 1. + 0.08 * (z * 0.12).sin();
                let slope = -r * 0.08 * 0.12 * (z * 0.12).cos();
                pts.push((Vec3::new(0., 250., z) + out * r * swell, (normal + Vec3::Z * slope).normalize()));
            }
        }
        pts
    }

    /// A scanner that stands still in front of a platter. `turn` gives its angle in degrees at a
    /// time in ms; the pass tracks for three seconds, then sees nothing until `back`. Returns
    /// where the first accepted frame of the next two seconds was, and where it is in truth.
    fn platter_return(back: u64, turn: impl Fn(u64) -> f32) -> Option<(f32, f32)> {
        let post = twin_post();
        let centre = Vec3::Y * 250.;
        let pose = |ms| {
            let rotation = Quat::from_rotation_z(turn(ms).to_radians());
            Transform { rotation, translation: centre - rotation * centre, scale: Vec3::ONE }
        };
        let mut t = Tracker::new();
        t.set_turntable_turn_limit(true);
        let mut show = |ms: u64| {
            let pose = pose(ms);
            // Only the side towards the scanner is seen.
            let eye = pose.translation;
            let side: Vec<_> = post.iter().copied().filter(|(p, n)| n.dot((eye - *p).normalize()) > 0.2).collect();
            let (cloud, depth) = (observe(&side, &pose, ms as u32 + 1), depth_of(&side, &pose));
            t.set_frame_context(ms / 50, ms, false);
            if t.lost_frames() > 0 || ms >= back {
                t.register_recovery(&cloud, Some(&depth), None)
            } else {
                t.register_with(&cloud, Some(&depth), None)
            }
        };
        for ms in (0..3000).step_by(50) {
            assert_ne!(show(ms).state, TrackingState::Lost, "at {ms} ms");
        }
        (back..back + 2000).step_by(50).find_map(|ms| {
            let status = show(ms);
            (status.state != TrackingState::Lost).then(|| {
                let q = status.current_pose.rotation;
                let angle = (2. * q.z.atan2(q.w)).to_degrees().rem_euclid(360.);
                (angle, turn(ms).rem_euclid(360.))
            })
        })
    }

    #[test]
    fn a_turntable_twin_is_told_apart_by_the_turn_or_not_at_all() {
        // After six seconds at 10 degrees a second only one of the two sides can have come round.
        let (angle, truth) = platter_return(9000, |ms| 0.01 * ms as f32).expect("back after six seconds");
        assert!((angle - truth).abs() < 2., "at {angle}, truth {truth}");
        // After 35 seconds at 5 degrees a second the scanner sees the side the pass does not know.
        // It fits the known one, 180 degrees off.
        let found = platter_return(38000, |ms| 0.005 * ms as f32);
        assert!(found.is_none_or(|(angle, truth)| (angle - truth).abs() < 2.), "{found:?}");
    }

    /// The turn check takes the platter's rate from before the loss. When the platter was stopped
    /// meanwhile, the pass stays lost; it must not take the other side instead.
    #[test]
    fn a_platter_stopped_during_a_loss_never_gives_a_wrong_place() {
        for back in [8000, 12000, 21000] {
            let found = platter_return(back, |ms| 0.01 * ms.min(3000) as f32);
            assert!(found.is_none_or(|(angle, truth)| (angle - truth).abs() < 2.), "after {back} ms: {found:?}");
        }
    }

    fn two_sites(views: usize) -> Tracker {
        let mut t = Tracker::new();
        let model = scene();
        let mut frame = 0;
        for offset in [1000., 0.] {
            for i in 0..views {
                let local = Transform::from_translation(Vec3::new((i%3) as f32-1., 0., (i/3) as f32-1.) * 16.);
                let mut pose = local;
                pose.translation.x += offset;
                for _ in 0..3 {
                    t.set_frame_context(frame, frame*1200, false);
                    t.register_with(&observe(&model,&local,11+i as u32), None, fixed(pose));
                    frame += 1;
                }
            }
        }
        t.flush();
        t
    }

    #[test]
    fn recovery_checks_twins_over_multiple_keyframes() {
        let model = scene();
        for views in [1,3,5,8] {
            for resume in [true,false] {
                let mut t = two_sites(views);
                if resume {
                    assert!(t.begin_locating());
                } else {
                    for i in 50..58 {
                        t.set_frame_context(i,i*1200,false);
                        t.register_with(&observe(&model,&Transform::default(),11),None,fixed(Transform::default()));
                    }
                }
                let count = t.keyframes().len();
                for i in 0..12 {
                    t.set_frame_context(90+i,90000+50*i,false);
                    let pose = at_x((i%4) as f32*3.);
                    let (cloud, depth) = (observe(&model,&pose,80+i as u32), depth_of(&model,&pose));
                    let f = t.register_with(&cloud,(!resume).then_some(&depth),None);
                    assert_eq!(f.state,TrackingState::Lost,"{views} views, continue={resume}, frame {i}");
                    assert_eq!(count,t.keyframes().len());
                }
            }
        }
    }

    /// Depth image of a wall at 300 mm, optionally with a 120 x 100 mm box face at 270 mm.
    fn wall_depth(with_box: bool) -> DepthMap {
        let k = PinholeIntrinsics { fx: 80.0, fy: 80.0, cx: 32.0, cy: 24.0 };
        let mut data = vec![0u16; 64 * 48];
        for v in 0..48 {
            for u in 0..64 {
                let (x, z) = ((u as f32 - k.cx) * 270.0 / k.fx, -(v as f32 - k.cy) * 270.0 / k.fy);
                let on_box = with_box && x.abs() < 60.0 && z.abs() < 50.0;
                data[v * 64 + u] = if on_box { 27000 } else { 30000 };
            }
        }
        DepthMap::new(64, 48, 0.01, data).with_intrinsics(k)
    }

    /// A wall at 600 mm with a 80 x 60 mm block face at 200 mm in front of it (what the
    /// scanner sees); `only_block` leaves the wall out (the same depth image cut to the block).
    fn block_on_wall(only_block: bool) -> DepthMap {
        let k = PinholeIntrinsics { fx: 120.0, fy: 120.0, cx: 64.0, cy: 48.0 };
        let (w, h) = (128usize, 96usize);
        let mut data = vec![0u16; w * h];
        for v in 0..h {
            for u in 0..w {
                let (x, z) = ((u as f32 - k.cx) * 200.0 / k.fx, -(v as f32 - k.cy) * 200.0 / k.fy);
                let on_block = x.abs() < 40.0 && z.abs() < 30.0;
                data[v * w + u] = if on_block { 20000 } else if only_block { 0 } else { 60000 };
            }
        }
        DepthMap::new(w as u32, h as u32, 0.01, data).with_intrinsics(k)
    }

    #[test]
    fn a_fused_cut_sets_the_point_spacing_from_the_cut_not_from_the_whole_frame() {
        let (whole, block) = (block_on_wall(false), block_on_wall(true));
        let cloud = |d: &DepthMap| d.to_point_cloud_with(&BackProjection::filtered(100.0, 700.0));
        let mut split = Tracker::new();
        let status = split.register_with_fusion(&cloud(&whole), Some(&whole), None, &cloud(&block));
        assert_eq!(status.state, TrackingState::Tracking, "{status:?}");
        let mut object_only = Tracker::new();
        object_only.register_with(&cloud(&block), Some(&block), None);
        let mut plain = Tracker::new();
        plain.register_with(&cloud(&whole), Some(&whole), None);
        let coarse = |t: &Tracker| t.keyframes()[0].to_data().coarse_voxels;
        assert_eq!(coarse(&split), coarse(&object_only), "the spacing follows the object at 200 mm");
        assert_ne!(coarse(&split), coarse(&plain), "the wall at 600 mm would give a coarser spacing");
        // The spacing is not kept as a leftover: the next plain frame is not affected.
        assert!(split.fusion_depth_mm.is_none());
    }

    #[test]
    fn the_new_point_count_of_a_fused_cut_is_the_share_of_the_cut_that_is_new() {
        let (whole, block) = (block_on_wall(false), block_on_wall(true));
        let cloud = |d: &DepthMap| d.to_point_cloud_with(&BackProjection::filtered(100.0, 700.0));
        let mut tracker = Tracker::new();
        tracker.register_with_fusion(&cloud(&whole), Some(&whole), None, &cloud(&block));
        let first = &tracker.keyframes()[0];
        // The first frame is all new, so every fused point of the cut counts.
        assert_eq!(first.new_points, first.points.len());
        assert!(first.new_points > 0);
    }

    #[test]
    fn frame_contradicting_visible_model_is_rejected() {
        let mut tracker = Tracker::new();
        tracker.register_depth(&wall_depth(true), 150.0, 400.0);
        let fused = tracker.fused_points().len();

        // Plain wall only: point-to-plane fits it perfectly, but the box would have to be seen.
        let status = tracker.register_depth(&wall_depth(false), 150.0, 400.0);
        assert!(status.visibility_conflict > 0.15, "conflict {}", status.visibility_conflict);
        assert_eq!(status.state, TrackingState::Lost);
        assert_eq!(tracker.fused_points().len(), fused, "a contradicting frame must not be fused");

        // The same view again is consistent and accepted.
        let status = tracker.register_depth(&wall_depth(true), 150.0, 400.0);
        assert_ne!(status.state, TrackingState::Lost);
        assert!(status.visibility_conflict < 0.05, "conflict {}", status.visibility_conflict);
    }

    /// M3 (slam side): with the fixed-conflict gate on (turntable colour hand-over), a
    /// strong fixed pose whose depth contradicts the model (the box is not in the plain-wall
    /// depth) is followed but not fused; with the gate off the same pose is stored.
    #[test]
    fn fixed_pose_behind_a_visibility_conflict_is_not_fused_when_the_gate_is_on() {
        let run = |gate: bool| {
            let mut tracker = Tracker::new();
            tracker.register_depth(&wall_depth(true), 150.0, 400.0);
            let plain = wall_depth(false);
            let cloud = plain.to_point_cloud_with(&BackProjection::filtered(150.0, 400.0));
            let pose = Transform::from_rotation_translation(Quat::from_axis_angle(Vec3::X, 0.05), Vec3::new(15.0, 0.0, 0.0));
            tracker.set_fixed_conflict_gate(gate);
            let status = tracker.register_with(&cloud, Some(&plain), Some(PoseHint { pose, kind: HintKind::Fixed }));
            (status, tracker.keyframes().len())
        };
        let (gated, gated_kf) = run(true);
        assert!(gated.visibility_conflict > 0.12, "conflict {}", gated.visibility_conflict);
        assert_eq!(gated.state, TrackingState::Tracking, "the pose is followed");
        assert!(gated.keyframe.is_none() && gated_kf == 1, "but nothing is fused: keyframe {:?}, {gated_kf} keyframes", gated.keyframe);
        let (ungated, ungated_kf) = run(false);
        assert!(ungated.keyframe.is_some() && ungated_kf == 2, "without the gate the same fixed pose is stored");
    }

    #[test]
    fn confirmation_needs_more_than_its_own_marginal_fit() {
        assert!(!decisive_recovery(948, 937, 0));
        assert!(!decisive_recovery(1100, 300, 1000));
        assert!(decisive_recovery(1500, 300, 1000));
    }

    /// M2 (slam side): a re-location leaves the tracker unconfirmed (pose taken, nothing
    /// fused, lost count not reset) until the next frame confirms it; the pipeline reads
    /// exactly that state to crop the confirming frame at the re-located pose.
    #[test]
    fn a_relocation_is_exposed_as_unconfirmed_until_confirmed() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..30 {
            assert_ne!(tracker.register_frame(&observe(&scene, &pose_at(k), k as u32 + 1)).state, TrackingState::Lost);
        }
        let mut wall = PointCloud::new();
        for i in 0..80 {
            for j in 0..80 {
                wall.push(Point3D::new([i as f32 - 40.0, 380.0 + (i * j % 7) as f32, j as f32 - 40.0]).with_normal([0.0, -1.0, 0.0]));
            }
        }
        assert_eq!(tracker.register_frame(&wall).state, TrackingState::Lost);
        // Move the current pose far away with a fixed pose, so the guess loop cannot bridge
        // back and only re-location against the keyframes can place the returning frame.
        let far = Transform::from_rotation_translation(Quat::IDENTITY, Vec3::new(500.0, 0.0, 0.0));
        tracker.register_with(&wall, None, Some(PoseHint { pose: far, kind: HintKind::Fixed }));
        let status = tracker.register_frame(&observe(&scene, &pose_at(1), 99));
        assert!(status.relocalized, "the returning frame re-locates against keyframes: {status:?}");
        assert!(tracker.has_unconfirmed(), "re-location is exposed as unconfirmed");
        assert_eq!(tracker.predicted_pose().translation, tracker.current_pose.translation, "predicted pose is the re-located pose (velocity zeroed)");
        tracker.register_frame(&observe(&scene, &pose_at(2), 100));
        assert!(!tracker.has_unconfirmed(), "the confirming frame clears the unconfirmed state");
    }

    #[test]
    fn thinning_view_stops_contributing_to_the_model() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..20 {
            let pose = Transform::from_translation(Vec3::X * (k as f32 * 0.6));
            let frame = observe(&scene, &pose, k + 1);
            assert_ne!(tracker.register_frame(&frame).state, TrackingState::Lost);
        }
        // Sweep across the edge of the patch. Supply the correct starting pose to isolate
        // insufficient overlap from an ICP initial-guess failure.
        for (i, x) in [25.0, 55.0, 78.0, 97.0, 106.0].into_iter().enumerate() {
            let pose = Transform::from_translation(Vec3::X * x);
            let frame = observe(&scene, &pose, 21 + i as u32);
            let stored = tracker.keyframes().len();
            let status = tracker.register_with(&frame, None, Some(PoseHint { pose, kind: HintKind::Prior }));
            if i >= 2 {
                assert_eq!(status.state, TrackingState::Lost, "frame {i}: {status:?}");
                assert!(status.keyframe.is_none());
                assert_eq!(tracker.keyframes().len(), stored);
            } else {
                assert_ne!(status.state, TrackingState::Lost, "frame {i}: {status:?}");
            }
        }
    }

    #[test]
    fn sparse_distant_relocation_is_refused_before_a_genuine_return() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..20 {
            let frame = observe(&scene, &pose_at(k), k as u32 + 1);
            assert_ne!(tracker.register_frame(&frame).state, TrackingState::Lost);
        }
        // The current view is far from the model. A sparse subset looks like an old view.
        tracker.current_pose.translation += Vec3::X * 500.0;
        tracker.velocity = Transform::default();
        let full = observe(&scene, &pose_at(1), 99);
        let mut sparse = PointCloud::new();
        for point in full.points.iter().step_by(full.points.len().div_ceil(125).max(1)) {
            sparse.push(*point);
        }
        let stored = tracker.keyframes().len();
        let rejected = tracker.register_frame(&sparse);
        assert_eq!(rejected.state, TrackingState::Lost);
        assert!(!rejected.relocalized && !tracker.has_unconfirmed(), "{rejected:?}");
        assert_eq!(tracker.keyframes().len(), stored);

        // Relocation tries on every third lost frame.
        tracker.skip_frame_as_lost();
        tracker.skip_frame_as_lost();
        let returning = tracker.register_frame(&full);
        assert_eq!(returning.state, TrackingState::Lost, "{returning:?}");
        assert!(returning.relocalized && tracker.has_unconfirmed(), "{returning:?}");
        assert_eq!(tracker.keyframes().len(), stored);
        let confirmed = tracker.register_frame(&observe(&scene, &pose_at(2), 100));
        assert_ne!(confirmed.state, TrackingState::Lost, "{confirmed:?}");
        assert!((confirmed.current_pose.translation - pose_at(2).translation).length() < 0.8, "{confirmed:?}");
        assert!(confirmed.current_pose.rotation.angle_between(pose_at(2).rotation).to_degrees() < 0.3, "{confirmed:?}");
    }

    #[test]
    fn fast_pose_jump_cannot_fuse_on_its_first_frame() {
        let scene = scene();
        let mut tracker = Tracker::new();
        tracker.report_fusion_frames(true);
        tracker.set_frame_context(1, 1000, false);
        let start = observe(&scene, &Transform::default(), 1);
        assert!(tracker.register_frame(&start).keyframe.is_some());

        let far_pose = Transform::from_rotation_translation(Quat::IDENTITY, Vec3::X * 80.0);
        let moved = observe(&scene, &far_pose, 2);
        tracker.set_frame_context(2, 1047, false);
        let status = tracker.register_with(&moved, None, Some(PoseHint { pose: far_pose, kind: HintKind::Prior }));
        assert_eq!(status.state, TrackingState::Lost, "{status:?}");
        assert!(status.keyframe.is_none());
        assert_eq!(tracker.keyframes().len(), 1);

        // Reading the display delta on a later frame does not change its source frame.
        tracker.flush();
        assert!(!tracker.take_new_points().is_empty());
        let merges = tracker.take_frame_fusion();
        assert_eq!(merges.len(), 1);
        assert_eq!(merges[0].0, 1);
        assert!(merges[0].1 > 0);
    }

    #[test]
    fn picture_return_needs_depth_and_checks_the_pose_before_confirmation() {
        let scene = scene();
        let here = Transform::default();
        let frame = observe(&scene, &here, 1);
        let depth = depth_of(&scene, &here);
        let mut tracker = Tracker::new();
        tracker.register_with(&frame, Some(&depth), None);
        tracker.skip_frame_as_lost();
        let before = (tracker.lost_frames(), tracker.registration_limit(), tracker.last_fit().loss_reason, tracker.current_pose);
        let far = Transform { translation: Vec3::Y * 90., ..here };
        for (pose, measurement) in [(here, None), (far, Some(&depth))] {
            let refused = tracker.register_picture_return(&frame, measurement, Some(pose), true);
            assert_eq!(refused.state, TrackingState::Lost);
            assert!(!refused.relocalized);
        }
        let waiting = tracker.register_picture_return(&frame, Some(&depth), Some(here), false);
        assert!(waiting.relocalized && waiting.state == TrackingState::Lost);
        assert_eq!((tracker.lost_frames(), tracker.registration_limit(), tracker.last_fit().loss_reason, tracker.current_pose), before);
        assert_eq!(tracker.keyframes().len(), 1);
        let back = tracker.register_picture_return(&frame, Some(&depth), Some(here), true);
        assert_eq!(back.state, TrackingState::Tracking);
        assert!(tracker.confirmed_relocation());
    }

    #[test]
    fn relocalizes_when_returning_to_an_earlier_view() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..30 {
            assert_ne!(tracker.register_frame(&observe(&scene, &pose_at(k), k as u32 + 1)).state, TrackingState::Lost);
        }
        // Lose tracking (look at something unrelated)...
        let mut wall = PointCloud::new();
        for i in 0..80 {
            for j in 0..80 {
                wall.push(Point3D::new([i as f32 - 40.0, 380.0 + (i * j % 7) as f32, j as f32 - 40.0]).with_normal([0.0, -1.0, 0.0]));
            }
        }
        assert_eq!(tracker.register_frame(&wall).state, TrackingState::Lost);

        // ...then come back near the start: ~55 mm and ~20 degrees from the last good pose, beyond
        // what tracking from the last pose can bridge.
        let back = observe(&scene, &pose_at(1), 99);
        // The keyframe candidates alone must already put the frame close to where it belongs.
        let source: Vec<(Vec3, Vec3)> = VoxelMap::from_points(2.5, back.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))))
            .surfels()
            .iter()
            .map(|s| (s.position, s.normal))
            .collect();
        let guesses = tracker.relocalization_guesses(&source);
        let best = guesses.iter().map(|(g, ..)| (g.translation - pose_at(1).translation).length()).fold(f32::MAX, f32::min);
        assert!(best < 20.0, "closest relocalization guess is {best:.1} mm off (first ICP gate is 30 mm)");

        let status = tracker.register_frame(&back);
        assert_ne!(status.state, TrackingState::Lost, "should re-locate against stored keyframes");
        let err = (status.current_pose.translation - pose_at(1).translation).length();
        assert!(err < 0.8, "relocalized pose error {err:.3} mm");
    }

    #[test]
    fn rolling_back_auto_motion_preserves_earlier_sessions_and_relocates() {
        let mut t = Tracker::new();
        let first = Transform::default();
        t.register_with(&plane_seen_from(first.translation), None, fixed(first));
        t.flush();
        let start = t.keyframes().len();
        let count = t.fused_points().len();
        assert!(start > 0 && count > 0);
        let moved = Transform::from_rotation_translation(Quat::IDENTITY, Vec3::X * 50.);
        t.register_with(&plane_seen_from(moved.translation), None, fixed(moved));
        assert!(t.keyframes().len() > start);
        t.rollback_capture(start);
        assert_eq!(t.keyframes().len(), start);
        assert_eq!(t.fused_points().len(), count);
        assert!(t.is_locating());
        assert!(t.take_new_points().is_empty());
    }

    #[test]
    fn cached_target_matches_fresh_after_edits_undo_and_continue() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..8 {
            let pose = pose_at(k);
            tracker.register_with(&observe(&scene, &pose, k as u32), None, fixed(pose));
            tracker.registration_model.check_target();
        }
        let model = &mut tracker.registration_model;
        let s = model.surfels()[0];
        let count = model.len();
        // An average changes without a change of length.
        model.edit().insert(s.position, Vec3::X);
        assert_eq!(model.len(), count);
        model.check_target();
        let p = Vec3::splat(500.);
        model.edit().insert(p, Vec3::Z);
        model.check_target();
        assert_eq!(model.edit().carve(|q| q == p), 1);
        model.check_target();
        tracker.rebuild();
        tracker.registration_model.check_target();
        let id = tracker.keyframes().last().unwrap().id;
        assert!(tracker.set_discarded(id, true));
        tracker.registration_model.check_target();
        tracker.set_discarded_many(&[(id, false)]);
        tracker.registration_model.check_target();
        let mut resumed = Tracker::from_keyframes(tracker.config.clone(), tracker.keyframes().to_vec());
        resumed.registration_model.check_target();
        assert!(resumed.begin_locating());
        for k in 0..8 {
            resumed.register_frame(&observe(&scene, &pose_at(k), 100 + k as u32));
            resumed.registration_model.check_target();
        }
        assert!(!resumed.is_locating());
    }

    /// Frames forgotten leave no trace: the model is that of a pass that never stored them, and a pass
    /// that forgets all of them starts anew.
    #[test]
    fn forgotten_keyframes_are_as_if_never_stored() {
        let scene = scene();
        let mut tracker = Tracker::new();
        let mut before = 0;
        for k in 0..12 {
            if k == 6 {
                before = tracker.fused_points().len();
            }
            tracker.register_frame(&observe(&scene, &pose_at(k * 2), k as u32 + 1));
        }
        let ids: Vec<u64> = tracker.keyframes().iter().map(|k| k.id).collect();
        assert!(ids.len() >= 10 && tracker.fused_points().len() > before);
        tracker.forget_keyframes(&ids[6..]);
        assert_eq!(tracker.keyframes().iter().map(|k| k.id).collect::<Vec<_>>(), ids[..6]);
        let resumed = Tracker::from_keyframes(tracker.config.clone(), tracker.keyframes().to_vec());
        assert_eq!(tracker.fused_points().len(), resumed.fused_points().len());
        tracker.forget_keyframes(&ids);
        assert!(tracker.keyframes().is_empty() && tracker.fused_points().is_empty() && !tracker.has_model());
        let status = tracker.register_frame(&observe(&scene, &pose_at(3), 50));
        assert!(status.keyframe.is_some_and(|id| !ids.contains(&id)), "a new start, under a new id: {status:?}");
    }

    /// saving-3: a saved world start can lie past every stored id. The ids go on from it.
    #[test]
    fn a_restored_world_start_moves_the_next_frame_id() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..6 {
            tracker.register_frame(&observe(&scene, &pose_at(k * 2), k as u32 + 1));
        }
        assert_eq!(tracker.keyframes().iter().map(|k| k.id).collect::<Vec<_>>(), [0, 1, 2, 3, 4, 5]);
        tracker.discard_from(0);
        let mut reopened = Tracker::from_keyframes(tracker.config.clone(), tracker.keyframes().to_vec());
        reopened.set_world_start_keyframe_id(11);
        reopened.mark_world_start();
        assert_eq!(reopened.world_start_keyframe_id(), 11);
        let status = reopened.register_frame(&observe(&scene, &pose_at(3), 50));
        assert!(status.keyframe.is_some_and(|id| id >= reopened.world_start_keyframe_id()), "{status:?}");
    }

    /// Which world a frame belongs to stays known after the present one is switched back.
    #[test]
    fn every_frame_keeps_the_world_it_was_stored_in() {
        let scene = scene();
        let mut tracker = Tracker::new();
        let store = |tracker: &mut Tracker, k: usize| {
            let status = tracker.register_frame(&observe(&scene, &pose_at(k * 2), k as u32 + 1));
            status.keyframe.unwrap_or_else(|| panic!("no frame stored: {status:?}"))
        };
        let first = store(&mut tracker, 0);
        store(&mut tracker, 1);
        tracker.mark_world_start();
        let start = tracker.world_start_keyframe_id();
        let second = store(&mut tracker, 2);
        // Undo takes the pass back to its first world; what is stored from here on belongs there.
        tracker.set_world_start_keyframe_id(0);
        let third = store(&mut tracker, 3);
        assert_eq!([tracker.world_of(first), tracker.world_of(second), tracker.world_of(third)], [0, start, 0]);
        // A mark of which nothing was stored leaves no trace on the frames after it.
        tracker.mark_world_start();
        tracker.set_world_start_keyframe_id(0);
        let fourth = store(&mut tracker, 4);
        assert_eq!(tracker.world_of(fourth), 0);
        // What is saved brings it back.
        let mut reopened = Tracker::from_keyframes(tracker.config.clone(), tracker.keyframes().to_vec());
        reopened.set_world_start_keyframe_id(0);
        reopened.set_worlds(tracker.worlds().to_vec());
        assert_eq!([reopened.world_of(first), reopened.world_of(second), reopened.world_of(third)], [0, start, 0]);
        // An older version keeps the list as it found it and marks a later start of its own.
        let mut behind = Tracker::from_keyframes(tracker.config.clone(), tracker.keyframes().to_vec());
        behind.set_world_start_keyframe_id(100);
        behind.set_worlds(tracker.worlds().to_vec());
        assert_eq!([behind.world_of(third), behind.world_of(100)], [0, 100]);
        // A file from before the list: only the start itself is known.
        let mut old = Tracker::from_keyframes(tracker.config.clone(), tracker.keyframes().to_vec());
        old.set_world_start_keyframe_id(second);
        assert_eq!([old.world_of(first), old.world_of(second)], [0, second]);
    }

    #[test]
    fn discarding_keyframes_rebuilds_the_model() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..12 {
            tracker.register_frame(&observe(&scene, &pose_at(k * 2), k as u32 + 1));
        }
        let kfs: Vec<u64> = tracker.keyframes().iter().map(|k| k.id).collect();
        assert!(kfs.len() >= 10, "moving frames become keyframes: {}", kfs.len());
        let full = tracker.fused_points().len();

        tracker.discard_from(kfs[6]);
        let trimmed = tracker.fused_points().len();
        assert!(trimmed < full, "discarding later frames removes their surface ({trimmed} vs {full})");
        assert!(tracker.keyframes()[6..].iter().all(|k| k.discarded));

        for &id in &kfs[6..] {
            assert!(tracker.set_discarded(id, false));
        }
        assert_eq!(tracker.fused_points().len(), full, "restoring gives the same model back");

        // Tracking continues from the last kept keyframe.
        let status = tracker.register_frame(&observe(&scene, &pose_at(23), 77));
        assert_ne!(status.state, TrackingState::Lost);
    }

    #[test]
    fn fixed_pose_hints_define_the_world_frame_and_are_fused_as_given() {
        let scene = scene();
        let offset = Transform { translation: Vec3::new(100.0, -20.0, 5.0), rotation: Quat::from_rotation_z(0.3), scale: Vec3::ONE };
        let mut tracker = Tracker::new();
        for k in 0..4 {
            let truth = compose(&offset, &pose_at(k * 3));
            let hint = PoseHint { pose: truth, kind: HintKind::Fixed };
            let status = tracker.register_with(&observe(&scene, &pose_at(k * 3), k as u32 + 1), None, Some(hint));
            assert_eq!(status.current_pose, truth, "fixed hints are used unchanged");
        }
        // The model lives in the hint's frame: a prior near the truth is refined onto it.
        let truth = compose(&offset, &pose_at(10));
        let rough = Transform { translation: truth.translation + Vec3::new(3.0, -2.0, 1.0), ..truth };
        let status = tracker.register_with(&observe(&scene, &pose_at(10), 50), None, Some(PoseHint { pose: rough, kind: HintKind::Prior }));
        assert_ne!(status.state, TrackingState::Lost);
        assert!((status.current_pose.translation - truth.translation).length() < 0.6);
    }

    #[test]
    fn keyframes_round_trip_through_data() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..10 {
            tracker.register_frame(&observe(&scene, &pose_at(k * 2), k as u32 + 1));
        }
        let ids: Vec<u64> = tracker.keyframes().iter().map(|k| k.id).collect();
        tracker.set_discarded(ids[3], true);
        let data: Vec<KeyframeData> = tracker.keyframes().iter().map(Keyframe::to_data).collect();
        let mut restored = Tracker::from_keyframes(TrackerConfig::default(), data.iter().cloned().map(Keyframe::from_data).collect());
        assert_eq!(restored.keyframes().len(), tracker.keyframes().len());
        assert_eq!(restored.fused_points().len(), tracker.fused_points().len());
        assert!(restored.keyframes()[3].discarded);
        let again: Vec<KeyframeData> = restored.keyframes().iter().map(Keyframe::to_data).collect();
        assert_eq!(again, data);
        // Capture continues; new keyframes get fresh ids.
        let status = restored.register_frame(&observe(&scene, &pose_at(21), 99));
        assert_ne!(status.state, TrackingState::Lost);
        if let Some(id) = status.keyframe {
            assert!(id > *ids.last().unwrap());
        }
    }

    /// A model of the scene from an earlier pass, as a project would seed it: the earlier
    /// tracker's world points and its keyframes as views, expressed in a "project frame".
    fn earlier_pass(scene: &[(Vec3, Vec3)], offset: &Transform) -> (Vec<(Vec3, Vec3)>, Vec<SeedView>) {
        let mut earlier = Tracker::new();
        for k in 0..12 {
            earlier.register_frame(&observe(scene, &pose_at(k * 2), k as u32 + 1));
        }
        let points = earlier
            .fused_points()
            .iter()
            .map(|p| (offset.transform_point3(Vec3::from(p.position)), offset.rotation * Vec3::from(p.normal)))
            .collect();
        let views = earlier.keyframes().iter().map(|k| SeedView { pose: compose(offset, &k.pose), imu: None, centroid: k.centroid() }).collect();
        (points, views)
    }

    #[test]
    fn seeded_tracker_registers_into_the_seed_frame() {
        let scene = scene();
        let offset = Transform { translation: Vec3::new(40.0, -15.0, 8.0), rotation: Quat::from_rotation_z(0.25), scale: Vec3::ONE };
        let (points, views) = earlier_pass(&scene, &offset);
        let mut tracker = Tracker::new();
        assert!(tracker.seed_model(&points, &views));
        assert_eq!(tracker.seed_state(), SeedState::Pending { attempts: 0 });
        // The new pass starts near a later view of the earlier pass, not at its origin.
        let mut registered_at = None;
        for k in 0..10 {
            let truth = compose(&offset, &pose_at(15 + k));
            let status = tracker.register_frame(&observe(&scene, &pose_at(15 + k), 200 + k as u32));
            if tracker.seed_state() == SeedState::Registered {
                registered_at.get_or_insert(k);
                let err = (status.current_pose.translation - truth.translation).length();
                assert!(err < 0.8, "frame {k}: pose error {err:.3} mm in the seed frame");
            }
        }
        assert!(registered_at.is_some_and(|k| k <= 2), "located within the first frames: {registered_at:?}");
        // The pass's own model holds only its own frames.
        let own = tracker.fused_points();
        assert!(!own.is_empty());
        assert!(own.len() < points.len() * 2);
    }

    #[test]
    fn seeded_tracker_falls_back_to_its_own_frame() {
        let scene = scene();
        let (points, views) = earlier_pass(&scene, &Transform::default());
        let config = TrackerConfig { seed_max_frames: 3, ..TrackerConfig::default() };
        let mut tracker = Tracker::with_config(config);
        assert!(tracker.seed_model(&points, &views));
        // Something unrelated to the seed.
        let mut wall = PointCloud::new();
        for i in 0..80 {
            for j in 0..80 {
                wall.push(Point3D::new([i as f32 - 40.0, 380.0 + (i * j % 7) as f32, j as f32 - 40.0]).with_normal([0.0, -1.0, 0.0]));
            }
        }
        for _ in 0..2 {
            assert_eq!(tracker.register_frame(&wall).state, TrackingState::Lost);
            assert!(tracker.fused_points().is_empty());
        }
        let status = tracker.register_frame(&wall);
        assert_eq!(tracker.seed_state(), SeedState::Abandoned);
        assert_eq!(status.state, TrackingState::Tracking, "the frame starts a frame of its own");
        assert!(status.current_pose.translation.length() < 1e-6);
        assert!(!tracker.fused_points().is_empty());
    }

    #[test]
    fn a_seeded_laser_pass_is_located_only_by_a_fixed_pose_and_never_gives_up() {
        // Sparse laser frames cannot be located in a surface seed. They used to count as failed
        // attempts until the seed was dropped and the pass started a frame of its own, drawn over
        // the placed passes (2026-12-10, Same Position with Cross Lines + Marker). Now they keep
        // the pass locating, fusing nothing, until a fixed pose in the seed's frame (a marker map
        // seeded with the placed passes' markers) places them.
        let scene = scene();
        let (points, views) = earlier_pass(&scene, &Transform::default());
        let mut tracker = Tracker::new();
        assert!(tracker.seed_model(&points, &views));
        let cloud = sparse_cross(Vec3::ZERO);
        for _ in 0..100 {
            let status = tracker.register_pose_led(&cloud, None, None, true);
            assert_eq!(status.state, TrackingState::Lost);
            assert!(status.locating);
        }
        assert!(matches!(tracker.seed_state(), SeedState::Pending { .. }));
        assert!(tracker.fused_points().is_empty() && tracker.keyframes().is_empty());
        let pose = Transform { translation: Vec3::new(3.0, 0.0, 0.0), ..Transform::default() };
        let status = tracker.register_pose_led(&cloud, None, fixed(pose), true);
        assert_eq!(tracker.seed_state(), SeedState::Registered);
        assert_eq!((status.state, status.locating), (TrackingState::Tracking, false));
        assert_eq!(status.current_pose, pose, "the fixed pose is in the seed's frame");
        assert_eq!(tracker.keyframes().len(), 1);
    }

    /// A tracker that scanned frames 0..30 of the scene, as a pass that is then continued.
    fn scanned_pass(scene: &[(Vec3, Vec3)]) -> Tracker {
        let mut tracker = Tracker::new();
        for k in 0..30 {
            tracker.register_frame(&observe(scene, &pose_at(k), k as u32 + 1));
        }
        tracker.flush();
        tracker
    }

    #[test]
    fn picture_views_follow_their_frames() {
        let scene = scene();
        let mut pass = scanned_pass(&scene);
        let ids: Vec<u64> = pass.keyframes().iter().map(|k| k.id).collect();
        assert!(ids.len() >= 3);
        for &frame in &ids[..3] {
            assert!(pass.add_picture_view(PictureView { frame, ..Default::default() }).is_some());
        }
        assert!(pass.add_picture_view(PictureView { frame: 10_000, ..Default::default() }).is_none(), "no such frame");
        let placed = |t: &Tracker| -> Vec<u64> { t.placed_views(t.picture_views()).iter().map(|v| v.0.frame).collect() };
        assert_eq!(placed(&pass), ids[..3]);
        // The place is the frame's present one.
        let pose = pass.keyframes()[1].pose;
        assert_eq!(pass.placed_views(pass.picture_views())[1].1, pose);

        let revision = pass.frames_revision();
        pass.set_discarded(ids[1], true);
        assert_eq!(placed(&pass), [ids[0], ids[2]]);
        assert!(pass.frames_revision() > revision);
        pass.set_discarded(ids[1], false);
        assert_eq!(placed(&pass), ids[..3], "a restored frame gives its view back");
        pass.discard_from(ids[1]);
        assert_eq!(placed(&pass), ids[..1]);

        // A new world: the old frames' poses say nothing in it, also when they are restored.
        pass.discard_from(ids[0]);
        pass.mark_world_start();
        pass.set_discarded_many(&[(ids[0], false)]);
        assert!(placed(&pass).is_empty(), "of another world");
        pass.set_world_start_keyframe_id(pass.world_of(ids[0]));
        assert_eq!(placed(&pass), ids[..1]);

        // Carried to a rebuilt tracker of the same frames, and gone with a removed frame.
        let data: Vec<KeyframeData> = pass.keyframes().iter().map(Keyframe::to_data).collect();
        let mut rebuilt = Tracker::from_keyframes(pass.config.clone(), data.into_iter().skip(1).map(Keyframe::from_data).collect());
        rebuilt.set_picture_views(pass.picture_views().to_vec());
        assert_eq!(rebuilt.picture_views().iter().map(|v| v.frame).collect::<Vec<_>>(), ids[1..3]);
        pass.forget_keyframes(&ids[..1]);
        assert_eq!(pass.picture_views().iter().map(|v| v.frame).collect::<Vec<_>>(), ids[1..3]);
        pass.rollback_capture(0);
        assert!(pass.picture_views().is_empty());
    }

    /// At the limit the views of discarded frames make room: a part that is scanned again gets
    /// views again (join review, 2027-01-01).
    #[test]
    fn hidden_picture_views_make_room_for_new_ones() {
        let frame = |id: u64, x: f32| {
            let points = (0..80).map(|i| ([i as f32, 300., 0.], [0i8, -127, 0])).collect();
            let pose = Transform::from_translation(Vec3::new(x, 0., 0.));
            Keyframe::from_data(KeyframeData { id, pose, rmse_mm: 0., visibility_conflict: 0., new_points: 0, discarded: false, keyframe: true, imu: None, centroid: Vec3::new(0., 300., 0.), points, view: None, registration: Vec::new(), coarse_voxels: None, leave_out_still: false })
        };
        let full = MAX_PICTURE_VIEWS as u64;
        let add = |t: &mut Tracker, frame| t.add_picture_view(PictureView { frame, ..Default::default() }).is_some();
        // A view per frame up to the limit, discarded from the 160th; then those places again.
        let again = |i: u64| full + i;
        let frames = (0..full).map(|i| frame(i, i as f32 * 12.)).chain((160..full).map(|i| frame(again(i), i as f32 * 12.)));
        let mut pass = Tracker::from_keyframes(TrackerConfig::default(), frames.collect());
        pass.set_discarded_many(&(160..full).map(|i| (again(i), true)).collect::<Vec<_>>());
        assert!((0..full).all(|i| add(&mut pass, i)));
        let mut flags: Vec<(u64, bool)> = (160..full).map(|i| (i, true)).collect();
        flags.extend((160..full).map(|i| (again(i), false)));
        pass.set_discarded_many(&flags);
        let got = (160..full).filter(|&i| add(&mut pass, again(i))).count();
        assert_eq!(got as u64, full - 160, "every frame of the new scan gets a view");
        assert_eq!(pass.picture_views().len(), MAX_PICTURE_VIEWS);
        assert_eq!(pass.placed_views(pass.picture_views()).len(), MAX_PICTURE_VIEWS);
    }

    #[test]
    fn a_continued_pass_locates_the_moved_scanner_before_it_fuses_anything() {
        let scene = scene();
        let mut tracker = scanned_pass(&scene);
        let kept = tracker.keyframes().len();
        let fused = tracker.fused_points().len();
        assert!(tracker.begin_locating());
        assert!(tracker.take_new_points().is_empty(), "the previous session's surface is not handed out again");
        // Put down after frame 29, picked up near frame 4's pose: 38 mm and 17 deg off the last pose.
        let turn = Transform { rotation: Quat::from_rotation_y(0.2), ..Transform::default() };
        let truth = |k: usize| compose(&pose_at(4 + k), &turn);
        let mut locked_at = None;
        for k in 0..6 {
            let status = tracker.register_frame(&observe(&scene, &truth(k), 300 + k as u32));
            if locked_at.is_none() && !status.locating {
                locked_at = Some(k);
                assert_ne!(status.state, TrackingState::Lost);
            }
            if locked_at.is_none() {
                assert_eq!(status.state, TrackingState::Lost, "frame {k}");
                assert_eq!(tracker.keyframes().len(), kept, "frame {k}: nothing stored before the lock");
                tracker.flush();
                assert!(tracker.take_new_points().is_empty(), "frame {k}: nothing fused before the lock");
            } else {
                let err = (status.current_pose.translation - truth(k).translation).length();
                assert!(err < 0.8, "frame {k}: {err:.3} mm off the truth after the lock");
            }
        }
        // No stored view shows quite the same surface: five frames in a row have to fit closely there.
        assert_eq!(locked_at, Some(4), "located on the first frame, sure on the fifth");
        assert!(tracker.fused_points().len() >= fused);
    }

    /// A pass that keeps its pictures (Cross Lines on the dot pattern) is continued on poses found on
    /// them. On a scene that repeats itself: by its shape no frame says where it is.
    #[test]
    fn a_pass_located_at_hints_takes_two_that_the_shape_bears_out_and_no_other_place() {
        let scene = periodic_scene();
        let mut first = Tracker::new();
        for k in 0..30u32 {
            first.register_frame(&observe(&scene, &at_x(k as f32 * 3.0), k + 1));
        }
        let kept: Vec<PlaceFrame> = first.keyframes().iter().map(|k| PlaceFrame { stored: k.id, frame: k.without_points(), picture: [].into() }).collect();
        let again = || {
            let mut t = Tracker::from_keyframes(first.config.clone(), kept.iter().cloned().map(|f| Keyframe::from_data(f.frame)).collect());
            assert!(t.begin_locating_at_hints());
            t
        };
        let hint = |x: f32| Some(PoseHint { pose: at_x(x), kind: HintKind::Prior });
        let see = |t: &mut Tracker, x: f32, seed: u32, hint| t.register_with(&observe(&scene, &at_x(x), seed), None, hint);

        // Without a hint nothing is placed, however well the frame fits somewhere.
        let mut t = again();
        for k in 0..6 {
            assert!(see(&mut t, 30.0, 100 + k, None).locating, "frame {k}");
        }
        // One hint waits for a second; frames without one in between are followed by the shape.
        assert!(see(&mut t, 30.0, 110, hint(31.0)).locating);
        assert!(see(&mut t, 31.0, 111, None).locating);
        assert_eq!(t.keyframes().len(), kept.len(), "nothing is stored before the lock");
        let status = see(&mut t, 32.0, 112, hint(31.5));
        assert!(!status.locating && status.state != TrackingState::Lost, "{status:?}");
        assert!(status.current_pose.translation.distance(at_x(32.0).translation) < 0.8, "{status:?}");

        // Hints the surface does not bear out, or that contradict each other, place nothing.
        let mut t = again();
        for (k, x) in [50.0, 50.0, 50.0, 30.0, 110.0, 30.0, 110.0].into_iter().enumerate() {
            assert!(see(&mut t, 30.0, 120 + k as u32, hint(x)).locating, "hint {k}");
        }
        // An ordinary search afterwards is one again.
        assert!(t.begin_locating() && !t.located_by_hints);
    }

    #[test]
    fn place_frames_follow_what_is_discarded_and_do_not_outlive_the_poses() {
        let scene = scene();
        let mut pass = scanned_pass(&scene);
        let ids: Vec<u64> = pass.keyframes().iter().map(|k| k.id).collect();
        assert!(ids.len() >= 4);
        let middle = ids[ids.len() / 2];
        // (The last one was taken after the pass's last stored frame.)
        let stored = [ids[0], middle, pass.next_frame_id()];
        let frame = pass.keyframes()[0].without_points();
        assert!(!pass.has_place_frames());
        pass.set_place_frames(stored.iter().map(|&stored| PlaceFrame { stored, frame: frame.clone(), picture: [].into() }).collect());
        let left = |t: &Tracker| -> Vec<u64> { t.place_frames().iter().filter(|f| t.is_place(f)).map(|f| f.stored).collect() };
        assert_eq!(left(&pass), stored);
        let data = |t: &Tracker| -> Vec<KeyframeData> { t.keyframes().iter().map(Keyframe::to_data).collect() };
        let key = poses_key(&data(&pass));
        // What an undone or cut-off stretch brought does not count, until it is back.
        pass.discard_from(middle);
        assert_eq!((left(&pass), pass.place_frames().len()), (vec![ids[0]], 3), "kept, for when the stretch comes back");
        assert_eq!(poses_key(&data(&pass)), key, "discarding moves nothing");
        pass.set_discarded_many(&ids.iter().map(|&id| (id, false)).collect::<Vec<_>>());
        assert_eq!(left(&pass), stored);
        // A tracker made anew has other poses, or may have.
        let mut moved = data(&pass);
        assert!(!Tracker::from_keyframes(pass.config.clone(), moved.iter().cloned().map(Keyframe::from_data).collect()).has_place_frames());
        moved[1].pose.translation.x += 0.001;
        assert_ne!(poses_key(&moved), key);
        moved.pop();
        assert_ne!(poses_key(&moved), key);
    }

    #[test]
    fn stale_return_compares_identical_sites_and_waits_for_a_clear_view() {
        let shape = scene();
        let cloud = observe(&shape, &Transform::default(), 11);
        let mut depth = wall_depth(false);
        // No comparable depth pixels. All placement evidence is in the cloud.
        depth.data.fill(0);
        for duplicate in [true, false] {
            let mut tracker = Tracker::new();
            for i in 0..8 {
                tracker.set_frame_context(i, 50*i, false);
                let x = if i == 0 && duplicate { 250. } else { 0. };
                let pose = Transform { translation: Vec3::X * x, ..Default::default() };
                tracker.register_with(&cloud, None, fixed(pose));
            }
            tracker.flush();
            let kept = tracker.keyframes().len();
            for i in 0..3 {
                tracker.set_frame_context(50+i, 2500+50*i, false);
                let view = observe(&shape, &at_x(i as f32 * 5.), 11);
                let status = tracker.register_with(&view, Some(&depth), None);
                if duplicate || i == 0 {
                    assert_eq!(status.state, TrackingState::Lost);
                    assert_eq!(tracker.keyframes().len(), kept);
                } else {
                    assert_ne!(status.state, TrackingState::Lost);
                    assert!(status.current_pose.translation.distance(at_x(i as f32 * 5.).translation) < 1.);
                }
            }
        }
    }

    #[test]
    fn continue_refuses_a_part_moved_between_two_identical_sites() {
        let shape = scene();
        let cloud = observe(&shape, &Transform::default(), 11);
        let mut tracker = Tracker::new();
        // Two identical copies observed in separate places. With the part
        // moved, a close-up has no evidence which site it belongs to.
        for x in [0., 250.] {
            let pose = Transform { translation: Vec3::X * x, ..Default::default() };
            tracker.register_with(&cloud, None, fixed(pose));
        }
        tracker.flush();
        assert_eq!(tracker.keyframes().len(), 2);
        let count = tracker.fused_points().len();
        assert!(tracker.begin_locating());
        for i in 0..4 {
            let status = tracker.register_frame(&observe(&shape, &Transform::default(), 80+i));
            assert!(status.locating && status.keyframe.is_none());
        }
        tracker.flush();
        assert_eq!(count, tracker.fused_points().len());
    }

    #[test]
    fn a_locating_candidate_never_confirms_itself() {
        // 2026-12-10 review: the frame after a candidate started its fit from the candidate (and
        // the stale last pose), so with the scanner held still a wrong minimum that passes the
        // gates (a slide, a turn about a revolved part's axis) "confirmed" itself. Here the only
        // starts are the candidate and the last pose (no keyframe may be tried): nothing locks,
        // however well they fit. With the keyframes back, an independent start confirms it.
        let scene = scene();
        let mut tracker = scanned_pass(&scene);
        let kept = tracker.keyframes().len();
        assert!(tracker.begin_locating());
        let flags: Vec<bool> = tracker.keyframes.iter().map(|k| k.keyframe).collect();
        for k in tracker.keyframes.iter_mut() {
            k.keyframe = false;
        }
        // The scanner still where the last session ended: the stale pose fits perfectly.
        let pose = pose_at(29);
        for k in 0..6 {
            let status = tracker.register_frame(&observe(&scene, &pose, 400 + k));
            assert_eq!((status.state, status.locating, status.keyframe), (TrackingState::Lost, true, None), "frame {k}");
        }
        assert_eq!(tracker.keyframes().len(), kept, "nothing stored without an independent confirmation");
        for (k, f) in tracker.keyframes.iter_mut().zip(flags) {
            k.keyframe = f;
        }
        let mut locked_at = None;
        for k in 0..4 {
            let status = tracker.register_frame(&observe(&scene, &pose, 500 + k));
            if !status.locating {
                locked_at.get_or_insert(k);
                assert!((status.current_pose.translation - pose.translation).length() < 0.8);
            }
        }
        assert!(locked_at.is_some_and(|k| k <= 1), "confirmed from a keyframe start: {locked_at:?}");
    }

    #[test]
    fn a_continued_pass_that_finds_no_place_keeps_locating_and_fuses_nothing() {
        let scene = scene();
        let mut tracker = scanned_pass(&scene);
        let kept = tracker.keyframes().len();
        let fused = tracker.fused_points().len();
        let last = tracker.current_pose;
        assert!(tracker.begin_locating());
        let mut wall = PointCloud::new();
        for i in 0..80 {
            for j in 0..80 {
                wall.push(Point3D::new([i as f32 - 40.0, 380.0 + (i * j % 7) as f32, j as f32 - 40.0]).with_normal([0.0, -1.0, 0.0]));
            }
        }
        for k in 0..60 {
            let status = tracker.register_frame(&wall);
            assert_eq!((status.state, status.locating, status.keyframe), (TrackingState::Lost, true, None), "frame {k}");
        }
        assert_eq!(tracker.keyframes().len(), kept);
        assert_eq!(tracker.fused_points().len(), fused);
        assert!((tracker.current_pose.translation - last.translation).length() < 1e-3, "the pose stays where the pass ended");
        // A fixed pose in the pass frame (a seeded marker map) is the lock.
        let pose = pose_at(10);
        let status = tracker.register_with(&observe(&scene, &pose, 9), None, fixed(pose));
        assert_eq!((status.state, status.locating), (TrackingState::Tracking, false));
    }

    #[test]
    fn a_dropped_seed_leaves_nothing_to_locate_against() {
        let scene = scene();
        let (points, views) = earlier_pass(&scene, &Transform::default());
        let mut tracker = Tracker::new();
        assert!(tracker.seed_model(&points, &views));
        tracker.drop_seed();
        assert_eq!(tracker.seed_state(), SeedState::Abandoned);
        assert!(!tracker.is_locating() && !tracker.begin_locating(), "no model left to locate in");
        let status = tracker.register_frame(&observe(&scene, &pose_at(3), 1));
        assert_eq!(status.state, TrackingState::Tracking, "a frame of its own");
        assert!(status.current_pose.translation.length() < 1e-6);
    }

    #[test]
    fn seeding_needs_an_empty_tracker() {
        let scene = scene();
        let mut tracker = Tracker::new();
        tracker.register_frame(&observe(&scene, &pose_at(0), 1));
        assert!(!tracker.seed_model(&[(Vec3::ZERO, Vec3::Y)], &[]));
        assert_eq!(tracker.seed_state(), SeedState::None);
    }

    #[test]
    fn unrelated_frame_is_lost_and_not_fused() {
        let scene = scene();
        let mut tracker = Tracker::new();
        tracker.register_frame(&observe(&scene, &pose_at(0), 1));
        let fused = tracker.fused_points().len();

        // A wall far behind the model: no overlap.
        let mut wall = PointCloud::new();
        for i in 0..80 {
            for j in 0..80 {
                wall.push(Point3D::new([i as f32 - 40.0, 380.0 + (i * j % 7) as f32, j as f32 - 40.0]).with_normal([0.0, -1.0, 0.0]));
            }
        }
        let status = tracker.register_frame(&wall);
        assert_eq!(status.state, TrackingState::Lost);
        assert_eq!(tracker.fused_points().len(), fused, "a lost frame must not be fused");

        // Coming back over the scanned surface recovers.
        let status = tracker.register_frame(&observe(&scene, &pose_at(1), 2));
        assert_ne!(status.state, TrackingState::Lost);
        assert!((status.current_pose.translation - pose_at(1).translation).length() < 0.6);
    }

    /// Depth image (64 x 48) seen from a sensor shifted by `tx` mm along X: wall at 300 mm, a box
    /// face at 270 mm and optionally a floating patch at 200 mm (e.g. something that moved away).
    fn carving_scene(tx: f32, with_patch: bool) -> DepthMap {
        let k = PinholeIntrinsics { fx: 80.0, fy: 80.0, cx: 31.5, cy: 23.5 };
        let mut data = vec![0u16; 64 * 48];
        for v in 0..48 {
            for u in 0..64 {
                let at = |d: f32| ((u as f32 - k.cx) * d / k.fx + tx, -(v as f32 - k.cy) * d / k.fy);
                let (px, pz) = at(200.0);
                let (bx, bz) = at(270.0);
                let d = if with_patch && (-45.0..-5.0).contains(&px) && pz.abs() < 20.0 {
                    200.0
                } else if (10.0..50.0).contains(&bx) && bz.abs() < 30.0 {
                    270.0
                } else {
                    300.0
                };
                data[v * 64 + u] = (d * 100.0) as u16;
            }
        }
        DepthMap::new(64, 48, 0.01, data).with_intrinsics(k)
    }

    #[test]
    fn surface_seen_through_later_is_carved_and_rebuilds_carve_the_same() {
        let mut tracker = Tracker::new();
        let fixed = |tx: f32| PoseHint { pose: Transform::from_translation(Vec3::new(tx, 0.0, 0.0)), kind: HintKind::Fixed };
        let geometry = |d: &DepthMap| d.to_point_cloud_with(&BackProjection::filtered(150.0, 400.0));
        let on_patch = |pts: &[Point3D]| pts.iter().filter(|p| (p.position[1] - 200.0).abs() < 2.0).count();

        let first = carving_scene(0.0, true);
        tracker.register_with(&geometry(&first), Some(&first), Some(fixed(0.0)));
        tracker.flush();
        let shown = tracker.take_new_points();
        assert!(on_patch(&shown) > 100, "the patch is fused and shown: {}", on_patch(&shown));
        assert_eq!(tracker.model_revision(), 0);

        // The patch has gone: the next view looks through where it was.
        let second = carving_scene(5.0, false);
        let status = tracker.register_with(&geometry(&second), Some(&second), Some(fixed(5.0)));
        assert!(status.keyframe.is_some());
        assert_eq!(on_patch(&tracker.fused_points()), 0, "seen-through surface is carved");
        assert!(tracker.fused_points().len() > 1000, "the rest stays");
        assert!(tracker.model_revision() > 0, "handed-out points were withdrawn");
        tracker.flush();
        match tracker.take_update() {
            SurfaceUpdate::Replace(points) => assert_eq!(on_patch(&points), 0),
            SurfaceUpdate::Append(_) => panic!("withdrawn points require a full replacement"),
        }
        let carved = tracker.fused_points().len();

        // Rebuilds carve with the stored views exactly as live fusion did.
        let ids: Vec<u64> = tracker.keyframes().iter().map(|k| k.id).collect();
        tracker.set_discarded(ids[1], true);
        assert!(on_patch(&tracker.fused_points()) > 100, "without the second view the patch is back");
        tracker.set_discarded(ids[1], false);
        assert_eq!(tracker.fused_points().len(), carved);
        assert_eq!(on_patch(&tracker.fused_points()), 0);
    }

    #[test]
    fn noise_handling_can_be_switched_off() {
        let config = TrackerConfig { noise: NoiseConfig::off(), ..TrackerConfig::default() };
        let mut tracker = Tracker::with_config(config);
        let depth = carving_scene(0.0, true);
        tracker.register_depth(&depth, 150.0, 400.0);
        // Every pixel becomes a point (64 x 48 pixels, each in its own fusion voxel).
        assert_eq!(tracker.fused_points().len(), 64 * 48);
        assert_eq!(Tracker::new().config.noise, NoiseConfig::default());
    }

    /// A keyframe of a damaged file may claim any coarse-cell width; the rebuild keeps it sane
    /// (a billion voxels per cell would make every surfel "supported" by the whole model).
    #[test]
    fn from_keyframes_limits_a_stored_coarse_width() {
        let s = scene();
        let mut tracker = Tracker::new();
        for k in 0..3 {
            tracker.register_frame(&observe(&s, &pose_at(k * 2), k as u32 + 1));
        }
        tracker.flush();
        let widen = |c: Option<i32>| {
            let kfs: Vec<Keyframe> = tracker.keyframes().iter().map(|k| Keyframe::from_data(KeyframeData { coarse_voxels: c, ..k.to_data() })).collect();
            Tracker::from_keyframes(TrackerConfig::default(), kfs).config.noise.surface.coarse_voxels
        };
        assert_eq!(widen(Some(1_000_000_000)), MAX_COARSE_VOXELS);
        assert_eq!(widen(Some(i32::MAX)), MAX_COARSE_VOXELS);
        assert_eq!(widen(Some(6)), 6.max(TrackerConfig::default().noise.surface.coarse_voxels));
        assert_eq!(widen(Some(-5)), TrackerConfig::default().noise.surface.coarse_voxels);
        assert_eq!(widen(None), TrackerConfig::default().noise.surface.coarse_voxels);
    }

    fn one_layer_rules() -> TrackerConfig {
        let mut c = TrackerConfig::default();
        c.noise.surface = c.noise.surface.clone().one_layer();
        c
    }

    #[test]
    fn a_fill_that_fails_leaves_its_frame_without_one() {
        let (s, mut t) = (scene(), Tracker::with_config(one_layer_rules()));
        for k in 0..5 {
            t.set_frame_fill(Some(Box::new(|| panic!("on purpose"))));
            t.register_frame(&observe(&s, &pose_at(k * 2), k as u32 + 1));
        }
        t.flush();
        assert!(t.keyframes().len() > 3 && t.fused_points().len() > 5000);
        assert!(t.keyframes().iter().all(|k| k.is_complete() && k.stored_points().all(|p| !p.is_fill())));
    }

    /// The tracking thread asks for the points of the frame it has just stored: it must not wait for
    /// the fill, which takes longer than a frame.
    #[test]
    fn measured_points_do_not_wait_for_the_fill() {
        let (s, mut t) = (scene(), Tracker::with_config(one_layer_rules()));
        t.register_frame(&observe(&s, &pose_at(0), 1));
        while !t.next_keeps_fill() {
            let k = t.keyframes().len();
            t.register_frame(&observe(&s, &pose_at(k * 2), k as u32 + 1));
        }
        let (go, wait) = std::sync::mpsc::channel::<()>();
        let wait = std::sync::Mutex::new(wait);
        t.set_frame_fill(Some(Box::new(move || { let _ = wait.lock().unwrap().recv(); PointCloud::from_points(vec![Point3D::new([0.0, 300.0, 0.0]).with_normal([0.0, -1.0, 0.0])]) })));
        let k = t.keyframes().len();
        t.register_frame(&observe(&s, &pose_at(k * 2), k as u32 + 1));
        let frame = t.keyframes().last().unwrap();
        assert!(!frame.is_complete(), "the fill is still being worked out");
        let measured = frame.measured_points().count();
        go.send(()).unwrap();
        assert!(measured > 1000 && frame.sensor_points().len() >= measured);
    }

    #[test]
    fn a_fill_goes_with_its_own_frame_or_with_none() {
        let (s, mut t, token) = (scene(), Tracker::with_config(one_layer_rules()), Arc::new(()));
        let fill = || {
            let token = token.clone();
            Some(Box::new(move || { drop(token); PointCloud::new() }) as FrameFill)
        };
        let kept = || Arc::strong_count(&token) - 1;
        let at = |k: usize, seed| observe(&s, &pose_at(k), seed);
        for k in 0..3 {
            t.register_frame(&at(k * 2, k as u32));
        }
        assert!(t.next_keeps_fill(), "{} frames stored", t.keyframes().len());
        // The scanner did not move: nothing is stored.
        t.set_frame_fill(fill());
        t.register_frame(&at(4, 9));
        assert_eq!((t.keyframes().len(), kept()), (3, 0), "not stored");
        t.set_frame_fill(fill());
        t.register_track_only(&at(4, 10), None, None);
        assert_eq!(kept(), 0, "only followed");
        let mut empty = Tracker::with_config(one_layer_rules());
        empty.set_frame_fill(fill());
        empty.register_track_only(&at(4, 10), None, None);
        assert_eq!(kept(), 0, "nothing to follow yet");
        t.set_frame_fill(fill());
        t.skip_frame_as_lost();
        assert_eq!(kept(), 0, "lost");
    }

    #[test]
    fn a_run_that_outruns_its_fills_waits_for_them() {
        let (s, mut t, token) = (scene(), Tracker::with_config(one_layer_rules()), Arc::new(()));
        // The fills take their time until the run has had some to outrun them (and give up in the end).
        let (start, full) = (std::time::Instant::now(), Arc::new(OnceLock::<std::time::Instant>::new()));
        let mut most = 0;
        for k in 0..50 {
            let (held, since) = (token.clone(), full.clone());
            t.set_frame_fill(Some(Box::new(move || {
                while since.get().is_none_or(|t| t.elapsed().as_secs() < 2) && start.elapsed().as_secs() < 60 {
                    std::thread::sleep(std::time::Duration::from_millis(5));
                }
                drop(held);
                PointCloud::new()
            })));
            // To and fro over the scene.
            t.register_frame(&observe(&s, &pose_at(2 * (k % 12).min(12 - k % 12)), k as u32 + 1));
            most = most.max(Arc::strong_count(&token) - 1);
            if most == FILLS_AT_ONCE {
                full.get_or_init(std::time::Instant::now);
            }
        }
        t.flush();
        let fills = t.keyframes().iter().filter(|k| k.fill.is_some()).count();
        assert!(fills > FILLS_AT_ONCE + 2, "{fills} fills");
        assert_eq!(most, FILLS_AT_ONCE, "at once, of {fills}");
        assert_eq!(Arc::strong_count(&token), 1);
    }

    #[test]
    fn earlier_frames_fused_with_a_frame_do_not_say_what_it_saw() {
        let k = scancraft_core::PinholeIntrinsics { fx: 742.0, fy: 742.0, cx: 119.5, cy: 95.5 };
        let depth = DepthMap::new(240, 192, 0.1, vec![3000; 240 * 192]).with_intrinsics(k);
        // Every second pixel is measured, half of the others are filled.
        let pixels = |every: u32, from: u32| -> Vec<Point3D> {
            let at = |i: u32| [((i % 240) as f32 - k.cx) / k.fx * 300.0, 300.0, (k.cy - (i / 240) as f32) / k.fy * 300.0];
            (from..240 * 192).step_by(every as usize).map(|i| Point3D::new(at(i)).with_normal([0.0, -1.0, 0.0])).collect()
        };
        let (measured, fill) = (pixels(2, 0), pixels(4, 1));
        let mut c = TrackerConfig::default();
        c.noise.surface = c.noise.surface.clone().one_layer();
        let mut t = Tracker::with_config(c);
        t.set_frame_fill(Some(Box::new(move || PointCloud::from_points(fill))));
        t.register_with_fusion(&PointCloud::from_points(measured.clone()), Some(&depth), None, &PointCloud::from_points(measured.repeat(3)));
        t.flush();
        let fills: Vec<bool> = t.keyframes()[0].stored_points().filter(|p| p.is_fill()).map(|p| p.all_around()).collect();
        assert!(!fills.is_empty() && !fills.contains(&true), "{} of {}", fills.iter().filter(|a| **a).count(), fills.len());
    }

    #[test]
    fn a_frames_fill_is_fused_and_stored_apart_and_a_rebuild_matches() {
        let one_layer = || {
            let mut c = TrackerConfig::default();
            c.noise.surface = c.noise.surface.clone().one_layer();
            c
        };
        let s = scene();
        // A frame's fill: its own surface 0.4 mm behind where it was measured (overlapping the
        // measured surface), and a patch far behind the scanner, where nothing else is.
        let worked_out = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let run = |config: TrackerConfig, fill: bool| {
            let mut t = Tracker::with_config(config);
            worked_out.store(0, std::sync::atomic::Ordering::Relaxed);
            for k in 0..7 {
                let frame = observe(&s, &pose_at(k * 2), k as u32 + 1);
                if fill {
                    let mut patch: Vec<Point3D> = frame
                        .points
                        .iter()
                        .map(|p| Point3D::new([p.position[0], p.position[1] + 0.4, p.position[2]]).with_normal(p.normal))
                        .collect();
                    patch.extend((0..1600).map(|i| Point3D::new([(i % 40) as f32, 900.0, (i / 40) as f32]).with_normal([0.0, -1.0, 0.0])));
                    let worked_out = worked_out.clone();
                    t.set_frame_fill(Some(Box::new(move || {
                        // (Longer than the frame's own merge: that has to wait for it.)
                        std::thread::sleep(std::time::Duration::from_millis(30));
                        worked_out.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        PointCloud::from_points(patch)
                    })));
                }
                t.register_frame(&frame);
            }
            t.flush();
            t
        };
        let bits = |t: &Tracker| -> Vec<[u32; 7]> {
            let of = |p: Point3D| [p.position[0], p.position[1], p.position[2], p.normal[0], p.normal[1], p.normal[2], p.confidence].map(f32::to_bits);
            t.fused_points().into_iter().map(of).collect()
        };
        let registration = |t: &Tracker| -> Vec<Vec3> { t.registration_model.surfels().iter().map(|s| s.position).collect() };
        let far = |t: &Tracker| t.fused_points().iter().filter(|p| p.position[1] > 700.0).count();
        let with = run(one_layer(), true);
        let fills = worked_out.load(std::sync::atomic::Ordering::Relaxed);
        let without = run(one_layer(), false);
        assert!(far(&with) > 1000 && far(&without) == 0, "{} points of the fill", far(&with));
        assert_eq!(with.current_pose, without.current_pose);
        assert_eq!(registration(&with), registration(&without), "nothing registers against the fill");

        // One stored frame in three keeps its fill (FILL_EVERY = 3): exactly those keyframes
        // carry fill points, stored apart from the surface (PackedPoint::fill).
        let ids: Vec<u64> = with.keyframes().iter().map(|k| k.id).collect();
        let fill_ids: Vec<u64> = with.keyframes().iter().filter(|k| k.stored_points().any(|p| p.is_fill())).map(|k| k.id).collect();
        assert!(ids.len() >= 4, "the run stores several keyframes: {ids:?}");
        assert_eq!(
            fill_ids,
            ids.iter().copied().filter(|id| id % 3 == 0).collect::<Vec<_>>(),
            "keyframes carrying the fill: {fill_ids:?} of {ids:?}"
        );
        assert_eq!(fills, fill_ids.len(), "worked out for no other frame");

        // A picture view's mark holds through saving, where the fill joins the measured points.
        let mut live = run(one_layer(), true);
        for &frame in &ids {
            live.add_picture_view(PictureView { frame, ..Default::default() }).unwrap();
        }
        let reopened = with.keyframes().iter().map(|k| Keyframe::from_data(k.to_data())).collect();
        let mut again = Tracker::from_keyframes(one_layer(), reopened);
        again.set_picture_views(live.picture_views().to_vec());
        assert_eq!(again.picture_views().len(), ids.len(), "every view finds its frame again");
        // Not a frame with other points under the same id (an older version tracked the pass again).
        let mut other: Vec<KeyframeData> = with.keyframes().iter().map(Keyframe::to_data).collect();
        other[1].points[0].0[0] += 1.0;
        let mut other = Tracker::from_keyframes(one_layer(), other.into_iter().map(Keyframe::from_data).collect());
        other.set_picture_views(live.picture_views().to_vec());
        let kept: Vec<u64> = other.picture_views().iter().map(|v| v.frame).collect();
        assert_eq!(kept, ids.iter().copied().filter(|&id| id != ids[1]).collect::<Vec<_>>());

        // Where the fill overlaps the measured surface it may hardly move it. Measured as the
        // distance from each measured point to its nearest neighbour in the filled model (the
        // same surfel, within 0.3 mm), over the inner region: a fill fused at full weight pulls
        // the surface off by its whole share of the observations instead of a tenth.
        let inner = |p: &Point3D| p.position[0].abs() < 30.0 && p.position[2].abs() < 30.0 && p.position[1] < 700.0;
        let pull = |base: &Tracker, filled: &Tracker| -> (f32, f32) {
            let base: Vec<Vec3> = base.fused_points().iter().filter(|p| inner(p)).map(|p| Vec3::from(p.position)).collect();
            let filled: Vec<Vec3> = filled.fused_points().iter().filter(|p| inner(p)).map(|p| Vec3::from(p.position)).collect();
            assert!(base.len() > 5000, "{} measured points in the overlap", base.len());
            let mut grid: std::collections::HashMap<(i32, i32, i32), Vec<Vec3>> = std::collections::HashMap::new();
            for &p in &filled {
                grid.entry((p.x.floor() as i32, p.y.floor() as i32, p.z.floor() as i32)).or_default().push(p);
            }
            let mut dists: Vec<f32> = Vec::new();
            for &p in &base {
                let (cx, cy, cz) = (p.x.floor() as i32, p.y.floor() as i32, p.z.floor() as i32);
                let mut best = f32::INFINITY;
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if let Some(cell) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                                for &q in cell {
                                    best = best.min(p.distance_squared(q));
                                }
                            }
                        }
                    }
                }
                if best < 0.09 {
                    dists.push(best.sqrt());
                }
            }
            dists.sort_by(f32::total_cmp);
            let share = dists.len() as f32 / base.len() as f32;
            let p99 = dists[((dists.len() as f32 * 0.99) as usize).min(dists.len() - 1)];
            (share, p99)
        };
        let (share, p99) = pull(&without, &with);
        assert!(share > 0.9, "only {share} of the measured points keep their place");
        // The same fill at full weight (what a broken fusion does) must pull visibly more.
        let mut heavy_rules = one_layer();
        heavy_rules.noise.surface.fill_weight = 1.0;
        let heavy = run(heavy_rules, true);
        let (heavy_share, heavy_p99) = pull(&without, &heavy);
        println!("fill pull on the measured surface: p99 {p99:.4} mm (share {share:.3}), at full weight p99 {heavy_p99:.4} mm (share {heavy_share:.3})");
        assert!(p99 < 0.08, "the fill moved the measured surface by {p99:.4} mm");
        assert!(heavy_p99 > 3.0 * p99, "full weight pulls {heavy_p99:.4} mm, a tenth only {p99:.4} mm");

        // Live, rebuilt from the stored keyframes, and rebuilt after a discard round-trip are
        // bit for bit the same.
        let live_bits = bits(&with);
        let saved = |t: &Tracker, views: bool| -> Vec<Keyframe> {
            let data = t.keyframes().iter().map(Keyframe::to_data);
            data.map(|d| Keyframe::from_data(if views { d } else { KeyframeData { registration: Vec::new(), ..d } })).collect()
        };
        let restored = Tracker::from_keyframes(one_layer(), saved(&with, true));
        assert_eq!(bits(&restored), live_bits);
        assert_eq!(registration(&restored), registration(&with));
        assert!(registration(&Tracker::from_keyframes(one_layer(), saved(&with, false))).iter().all(|p| p.y < 700.0));
        let mut live = with;
        let id = live.keyframes()[3].id;
        assert!(live.set_discarded(id, true));
        let discarded = bits(&live);
        assert_ne!(discarded, live_bits, "discarding a keyframe changes the model");
        let reloaded = Tracker::from_keyframes(one_layer(), live.keyframes().iter().map(Keyframe::to_data).map(Keyframe::from_data).collect());
        assert_eq!(bits(&reloaded), discarded, "a rebuild of the discarded state matches it live");
        assert!(live.set_discarded(id, false));
        assert_eq!(bits(&live), live_bits, "restoring the keyframe brings the model back");
        // Without the one-layer rules there is no such surface.
        assert_eq!(bits(&run(TrackerConfig::default(), true)), bits(&run(TrackerConfig::default(), false)));
    }

    #[test]
    fn from_keyframes_matches_live_fused_points_and_registration_model_exactly() {
        // 1. Depth capture with carving (fixed poses avoid flat-plane kiddo ties): live and
        //    from_keyframes must carve and fuse identically.
        let mut carved = Tracker::new();
        let geometry = |d: &DepthMap| d.to_point_cloud_with(&BackProjection::filtered(150.0, 400.0));
        let fixed = |tx: f32| PoseHint { pose: Transform::from_translation(Vec3::new(tx, 0.0, 0.0)), kind: HintKind::Fixed };
        for (depth, tx) in [(carving_scene(0.0, true), 0.0), (carving_scene(5.0, false), 5.0)] {
            carved.register_with(&geometry(&depth), Some(&depth), Some(fixed(tx)));
        }
        carved.flush();
        let live_fused = carved.fused_points();
        let live_reg: Vec<([f32; 3], [f32; 3])> = carved
            .registration_model
            .surfels()
            .iter()
            .map(|s| (s.position.to_array(), s.normal.to_array()))
            .collect();

        let data: Vec<KeyframeData> = carved.keyframes().iter().map(Keyframe::to_data).collect();
        let restored = Tracker::from_keyframes(TrackerConfig::default(), data.into_iter().map(Keyframe::from_data).collect());
        let rebuilt_fused = restored.fused_points();
        let rebuilt_reg: Vec<([f32; 3], [f32; 3])> = restored
            .registration_model
            .surfels()
            .iter()
            .map(|s| (s.position.to_array(), s.normal.to_array()))
            .collect();

        assert_eq!(rebuilt_fused.len(), live_fused.len());
        for (a, b) in rebuilt_fused.iter().zip(&live_fused) {
            assert_eq!(a.position.map(f32::to_bits), b.position.map(f32::to_bits));
            assert_eq!(a.normal.map(f32::to_bits), b.normal.map(f32::to_bits));
            assert_eq!(a.confidence.to_bits(), b.confidence.to_bits());
        }
        assert_eq!(rebuilt_reg.len(), live_reg.len());
        for (a, b) in rebuilt_reg.iter().zip(&live_reg) {
            assert_eq!(a.0.map(f32::to_bits), b.0.map(f32::to_bits));
            assert_eq!(a.1.map(f32::to_bits), b.1.map(f32::to_bits));
        }

        // 2. Normal ICP capture: continuing from `from_keyframes` matches live registration.
        let s = scene();
        let mut tracker = Tracker::new();
        for k in 0..8 {
            tracker.register_frame(&observe(&s, &pose_at(k * 2), k as u32 + 1));
        }
        tracker.flush();
        let live_pts = tracker.fused_points();
        let kdata: Vec<KeyframeData> = tracker.keyframes().iter().map(Keyframe::to_data).collect();
        let mut resumed = Tracker::from_keyframes(TrackerConfig::default(), kdata.into_iter().map(Keyframe::from_data).collect());
        assert_eq!(resumed.fused_points().len(), live_pts.len());
        let next = observe(&s, &pose_at(16), 99);
        let p_live = tracker.register_frame(&next).current_pose;
        let p_resumed = resumed.register_frame(&next).current_pose;
        assert!((p_live.translation - p_resumed.translation).length() < 1e-3, "{p_live:?} vs {p_resumed:?}");
        assert!(p_live.rotation.angle_between(p_resumed.rotation) < 1e-4);
    }

    /// Tracking on the whole frame while fusing only part of it: the poses are those of plain
    /// registration, the fused model holds the chosen part only, and a model rebuilt from the
    /// keyframes is the same (the registration sample keeps the whole frame).
    #[test]
    fn register_with_fusion_tracks_on_the_whole_frame_and_fuses_the_chosen_part() {
        let s = scene();
        let object: Vec<(Vec3, Vec3)> = s.iter().copied().filter(|(p, _)| p.x > 10.0).collect();
        assert!(object.len() > 2000 && object.len() < s.len() / 2);
        let (mut plain, mut split) = (Tracker::new(), Tracker::new());
        for k in 0..8 {
            let pose = pose_at(k * 2);
            let full = observe(&s, &pose, k as u32 + 1);
            let part = observe(&object, &pose, k as u32 + 1);
            let a = plain.register_frame(&full);
            let b = split.register_with_fusion(&full, None, None, &part);
            assert_eq!(a.state, b.state, "frame {k}");
            assert!((a.current_pose.translation - b.current_pose.translation).length() < 1e-4, "frame {k}: {a:?} vs {b:?}");
            assert_eq!(a.keyframe.is_some(), b.keyframe.is_some(), "the keyframes are the same");
        }
        plain.flush();
        split.flush();
        let (all, only) = (plain.fused_points(), split.fused_points());
        assert!(!only.is_empty() && only.len() < all.len() * 2 / 3, "{} of {}", only.len(), all.len());
        // Fused points are on the object's side of the scene (the sensor saw the frame from
        // poses moving along x, so allow the voxel size around the cut).
        assert!(only.iter().all(|p| p.position[0] > 10.0 - 3.0 - 16.0), "a point of the other part was fused");
        let far = only.iter().filter(|p| p.position[0] < 10.0 - 3.0).count();
        assert!(far * 20 < only.len(), "{far} of {} fused points lie on the rest of the scene", only.len());
        // The registration model still holds the whole frame: tracking can lock on the rest.
        assert!(split.registration_model.len() > plain.registration_model.len() * 9 / 10);

        // An empty part fuses nothing from the frame but tracks it.
        let before = split.fused_points().len();
        let pose = pose_at(40);
        let status = split.register_with_fusion(&observe(&s, &pose, 99), None, None, &PointCloud::new());
        assert_ne!(status.state, TrackingState::Lost);
        split.flush();
        assert_eq!(split.fused_points().len(), before);

        // Rebuilt from the keyframes it is the same model.
        let data: Vec<KeyframeData> = split.keyframes().iter().map(Keyframe::to_data).collect();
        let rebuilt = Tracker::from_keyframes(TrackerConfig::default(), data.into_iter().map(Keyframe::from_data).collect());
        assert_eq!(rebuilt.fused_points().len(), split.fused_points().len());
        assert_eq!(rebuilt.registration_model.len(), split.registration_model.len());
    }

    /// The height of [`scene`]'s surface at `(x, z)` (world y = 250 - height).
    fn scene_y(x: f32, z: f32) -> f32 {
        250.0 - (8.0 * (x * 0.05).sin() * (z * 0.07).cos() + 15.0 * (-((x - 20.0).powi(2) + (z + 10.0).powi(2)) / 400.0).exp() + 0.04 * x)
    }

    /// Fuses 20 frames of [`scene`] at fixed (marker) poses that are wrong by `offset_mm` along
    /// world y, alternating in sign (the first `exact` frames exact); returns the median distance
    /// of the fused points from the true surface and the mean pose error of the stored frames.
    fn fuse_offset_frames(rules: Option<DenseMarkerFusion>, offset_mm: f32, exact: usize) -> (f32, f32, Tracker) {
        let scene = scene();
        let mut tracker = Tracker::new();
        if let Some(r) = rules.as_ref() {
            tracker.use_dense_marker_fusion(r);
        }
        for k in 0..20 {
            let truth = pose_at(k);
            let sign = if k < exact { 0.0 } else if k % 2 == 0 { -1.0 } else { 1.0 };
            let hint = Transform { translation: truth.translation + Vec3::Y * sign * offset_mm, ..truth };
            tracker.register_with(&observe(&scene, &truth, k as u32 + 1), None, fixed(hint));
        }
        tracker.flush();
        let mut dev: Vec<f32> = tracker.fused_points().iter().map(|p| (p.position[1] - scene_y(p.position[0], p.position[2])).abs()).collect();
        let mid = dev.len() / 2;
        let median = *dev.select_nth_unstable_by(mid, f32::total_cmp).1;
        let kept: Vec<&Keyframe> = tracker.keyframes().iter().filter(|k| !k.discarded).collect();
        let pose_err = kept.iter().map(|k| {
            let i = (0..20).min_by(|&a, &b| (pose_at(a).translation - k.pose.translation).length().total_cmp(&(pose_at(b).translation - k.pose.translation).length())).unwrap();
            (pose_at(i).translation - k.pose.translation).length()
        }).sum::<f32>() / kept.len() as f32;
        (median, pose_err, tracker)
    }

    #[test]
    fn marker_placed_frames_with_pose_errors_fuse_into_one_layer_with_the_dense_marker_rules() {
        // +-0.8 mm pose errors: the plain fusion keeps each frame's layer, the rules average them.
        let (plain, _, _) = fuse_offset_frames(None, 0.8, 1);
        let no_refine = DenseMarkerFusion { refine: None, ..DenseMarkerFusion::default() };
        let (merged, _, _) = fuse_offset_frames(Some(no_refine), 0.8, 1);
        assert!(plain > 0.55, "plain fusion: median {plain:.3} mm off the surface");
        assert!(merged < 0.35 && merged < plain * 0.5, "rules: median {merged:.3} mm (plain {plain:.3})");
    }

    #[test]
    fn a_marker_pose_is_refined_onto_the_model_within_its_limits_and_a_rebuild_matches() {
        let no_refine = DenseMarkerFusion { refine: None, ..DenseMarkerFusion::default() };
        // A model from 8 exact frames, then frames 1.2 mm off either way.
        let (_, err_marker, _) = fuse_offset_frames(Some(no_refine), 1.2, 8);
        // The refinement is off by default (see `DenseMarkerFusion::default`): turned on here.
        let refine = DenseMarkerFusion { refine: Some((2.0, 1.0)), ..DenseMarkerFusion::default() };
        let (_, err_refined, tracker) = fuse_offset_frames(Some(refine.clone()), 1.2, 8);
        assert!(err_marker > 0.5, "marker poses as they are: {err_marker:.3} mm");
        assert!(err_refined < err_marker * 0.6, "refined: {err_refined:.3} mm (marker {err_marker:.3} mm)");
        // A pose error beyond the limit is not "corrected" (the marker pose stands).
        let tight = DenseMarkerFusion { refine: Some((0.3, 0.2)), ..DenseMarkerFusion::default() };
        let (_, err_tight, _) = fuse_offset_frames(Some(tight), 1.2, 8);
        assert!((err_tight - err_marker).abs() < 0.05, "limit 0.3 mm: {err_tight:.3} mm");
        // The stored (refined) poses rebuild the same model, with the rules from the config.
        let mut config = TrackerConfig::default();
        refine.apply(&mut config);
        let data: Vec<KeyframeData> = tracker.keyframes().iter().map(|k| k.to_data()).collect();
        let rebuilt = Tracker::from_keyframes(config, data.into_iter().map(Keyframe::from_data).collect());
        assert_eq!(rebuilt.fused_points().len(), tracker.fused_points().len());
    }

    #[test]
    fn a_marker_pose_that_sees_through_the_model_is_followed_but_not_fused_with_the_dense_marker_rules() {
        let moved = Transform { translation: Vec3::new(6.0, 0.0, 0.0), ..Transform::default() };
        let run = |rules: Option<DenseMarkerFusion>| {
            let mut tracker = Tracker::new();
            if let Some(r) = rules.as_ref() {
                tracker.use_dense_marker_fusion(r);
            }
            let first = wall_depth(true);
            tracker.register_with(&first.to_point_cloud_with(&BackProjection::filtered(150.0, 400.0)), Some(&first), fixed(Transform::default()));
            // The box is gone from this view: the fixed pose contradicts what the model shows.
            let second = wall_depth(false);
            let status = tracker.register_with(&second.to_point_cloud_with(&BackProjection::filtered(150.0, 400.0)), Some(&second), fixed(moved));
            (status, tracker.keyframes().len())
        };
        let (status, stored) = run(Some(DenseMarkerFusion { refine: None, ..DenseMarkerFusion::default() }));
        assert!(status.visibility_conflict > 0.12, "conflict {}", status.visibility_conflict);
        assert_eq!(status.state, TrackingState::Tracking, "the marker pose is still followed");
        assert_eq!(status.current_pose.translation, moved.translation);
        assert_eq!(stored, 1, "but the frame is not fused");
        let (_, stored) = run(None);
        assert_eq!(stored, 2, "without the rules a fixed pose is always fused");
    }
    /// [`wall_depth`] with the wall and the box face sloping slightly (1 mm over the width), so
    /// no two registration surfels share a depth (kiddo's immutable tree panics on exact ties).
    fn sloped_wall_depth(with_box: bool) -> DepthMap {
        let mut d = wall_depth(with_box);
        for v in 0..48 {
            for u in 0..64 {
                d.data[v * 64 + u] += (u * 2 + v) as u16;
            }
        }
        d
    }

    /// Dense marker rules; frames of [`sloped_wall_depth`]: `box_frames` with the box at the origin,
    /// then `after` without it at a pose 6 mm along x. Returns each later frame's status.
    fn box_then_gone(box_frames: usize, after: usize) -> (Vec<TrackingStatus>, Tracker) {
        let rules = DenseMarkerFusion { refine: None, ..DenseMarkerFusion::default() };
        let mut tracker = Tracker::new();
        tracker.use_dense_marker_fusion(&rules);
        let cloud = |d: &DepthMap| d.to_point_cloud_with(&BackProjection::filtered(150.0, 400.0));
        let with_box = sloped_wall_depth(true);
        for _ in 0..box_frames {
            tracker.register_with(&cloud(&with_box), Some(&with_box), fixed(Transform::default()));
        }
        let gone = sloped_wall_depth(false);
        let moved = Transform { translation: Vec3::new(6.0, 0.0, 0.0), ..Transform::default() };
        let statuses = (0..after).map(|_| tracker.register_with(&cloud(&gone), Some(&gone), fixed(moved))).collect();
        (statuses, tracker)
    }

    #[test]
    fn a_refused_frame_carves_what_one_frame_saw_so_the_conflict_gate_does_not_lock_up() {
        // 2026-12-11 afternoon: strays of frames under room light, seen by one or two frames,
        // refused every later frame for the rest of the pass (a refused frame carved nothing).
        let (statuses, tracker) = box_then_gone(1, 3);
        assert!(statuses[0].visibility_conflict > 0.12, "conflict {}", statuses[0].visibility_conflict);
        assert_eq!(statuses[0].state, TrackingState::Tracking);
        assert!(statuses[1].visibility_conflict < 0.05, "the stray is carved by the refused frame: {}", statuses[1].visibility_conflict);
        assert_eq!(tracker.keyframes().len(), 3, "the box frame, then the frames after the refused one are fused");
    }

    #[test]
    fn a_refused_frame_carves_nothing_when_carving_is_off() {
        // The carving switch holds for refused frames as for fused ones: the stray one frame
        // left stays, and the frames that see through it stay refused.
        let rules = DenseMarkerFusion { refine: None, ..DenseMarkerFusion::default() };
        let mut tracker = Tracker::new();
        tracker.use_dense_marker_fusion(&rules);
        tracker.config.noise.carve = false;
        let cloud = |d: &DepthMap| d.to_point_cloud_with(&BackProjection::filtered(150.0, 400.0));
        let with_box = sloped_wall_depth(true);
        tracker.register_with(&cloud(&with_box), Some(&with_box), fixed(Transform::default()));
        let before = tracker.registration_model.len();
        let gone = sloped_wall_depth(false);
        let moved = Transform { translation: Vec3::new(6.0, 0.0, 0.0), ..Transform::default() };
        for i in 0..3 {
            let s = tracker.register_with(&cloud(&gone), Some(&gone), fixed(moved));
            assert!(s.visibility_conflict > 0.12, "frame {i}: conflict {}", s.visibility_conflict);
        }
        assert_eq!(tracker.registration_model.len(), before, "nothing carved");
        assert_eq!(tracker.keyframes().len(), 1);
    }

    #[test]
    fn a_refused_track_only_frame_carves_nothing() {
        // `register_track_only` promises to take nothing from the model: a refused frame there
        // (the IR-instant registration of a `DepthTiming` pass, a frame too fast to fuse, one the
        // live AI mask keeps out) must not carve, or a placed frame carves twice.
        let rules = DenseMarkerFusion { refine: None, ..DenseMarkerFusion::default() };
        let mut tracker = Tracker::new();
        tracker.use_dense_marker_fusion(&rules);
        let cloud = |d: &DepthMap| d.to_point_cloud_with(&BackProjection::filtered(150.0, 400.0));
        let with_box = sloped_wall_depth(true);
        tracker.register_with(&cloud(&with_box), Some(&with_box), fixed(Transform::default()));
        let before = tracker.registration_model.len();
        let gone = sloped_wall_depth(false);
        let moved = Transform { translation: Vec3::new(6.0, 0.0, 0.0), ..Transform::default() };
        for i in 0..3 {
            let s = tracker.register_track_only(&cloud(&gone), Some(&gone), fixed(moved));
            assert!(s.visibility_conflict > 0.12, "frame {i}: conflict {}", s.visibility_conflict);
            assert_eq!(s.current_pose.translation, moved.translation, "the pose is still followed");
        }
        assert_eq!(tracker.registration_model.len(), before, "nothing carved");
        assert_eq!(tracker.keyframes().len(), 1);
        // The same frame registered to be fused carves the one-frame stray as before.
        tracker.register_with(&cloud(&gone), Some(&gone), fixed(moved));
        let s = tracker.register_with(&cloud(&gone), Some(&gone), fixed(moved));
        assert!(s.visibility_conflict < 0.05, "carved by the fused registration: {}", s.visibility_conflict);
    }

    #[test]
    fn surface_several_frames_saw_is_not_carved_by_refused_frames() {
        // Three frames saw the box: a pose that sees through it stays refused, frame after frame,
        // and the box stays in the model.
        let (statuses, tracker) = box_then_gone(3, 4);
        for (i, s) in statuses.iter().enumerate() {
            assert!(s.visibility_conflict > 0.12, "frame {i}: conflict {}", s.visibility_conflict);
        }
        assert_eq!(tracker.keyframes().len(), 3, "none of the contradicting frames is fused");
    }

    #[test]
    fn a_model_fused_without_the_dense_marker_rules_keeps_its_fusion_when_continued() {
        // A pass fused one keyframe at a time before the rules (or by Feature tracking): the
        // observation minimum would hide all of it, so the rules are not taken on.
        let scene = scene();
        let mut tracker = Tracker::new();
        tracker.register_with(&observe(&scene, &pose_at(0), 1), None, fixed(pose_at(0)));
        tracker.flush();
        let before = tracker.fused_points().len();
        assert!(before > 1000, "{before} points");
        tracker.use_dense_marker_fusion(&DenseMarkerFusion::default());
        assert_eq!(tracker.config.dense_marker, None);
        assert_eq!(tracker.fused_points().len(), before);
        // A new tracker takes them on.
        let mut fresh = Tracker::new();
        fresh.use_dense_marker_fusion(&DenseMarkerFusion::default());
        assert_eq!(fresh.config.dense_marker, Some(DenseMarkerFusion::default()));
    }

    // ---- Review of the tracking gates (2026-12-15) ----

    /// Keeps the points of `cloud` within `half` mm of the optical axis (a smaller view).
    fn crop(cloud: &PointCloud, half: f32) -> PointCloud {
        let mut out = PointCloud::new();
        for p in cloud.points.iter().filter(|p| p.position[0].abs() < half && p.position[2].abs() < half) {
            out.push(*p);
        }
        out
    }

    fn context(tracker: &mut Tracker, k: u64, colour: bool) {
        tracker.set_frame_context(k, 1000 + 50 * k, colour);
    }

    fn depth_with_valid_share(width: u32, height: u32, valid: f32) -> DepthMap {
        let n = (width * height) as usize;
        let keep = (n as f32 * valid) as usize;
        let data = (0..n).map(|i| if i < keep { 30000 } else { 0 }).collect();
        DepthMap::new(width, height, 0.01, data)
    }

    #[test]
    fn the_absolute_support_floor_follows_the_valid_depth_share_not_the_pixel_count() {
        let tracker = Tracker::new();
        // A full native frame keeps the floor of 300 registration surfels.
        assert_eq!(tracker.minimum_support(Some(&depth_with_valid_share(640, 512, 1.0))), 300);
        // A crop (turntable, dot depth, live AI mask on the object) leaves a small share valid:
        // the floor follows what the frame can give, never below the alignment minimum.
        assert_eq!(tracker.minimum_support(Some(&depth_with_valid_share(640, 512, 0.4))), 120);
        assert_eq!(tracker.minimum_support(Some(&depth_with_valid_share(640, 512, 0.05))), MIN_ALIGN_SURFELS);
        assert_eq!(tracker.minimum_support(None), MIN_ALIGN_SURFELS);
        // Surfels depend on the surface, not on the resolution: 1280x1024 asks no more.
        assert_eq!(tracker.minimum_support(Some(&depth_with_valid_share(1280, 1024, 1.0))), 300);
        assert_eq!(tracker.minimum_support(Some(&depth_with_valid_share(1280, 1024, 0.4))), 120);
    }

    #[test]
    fn a_small_part_in_a_masked_depth_map_starts_the_model_and_is_tracked() {
        // 60 x 60 pixels of a 640 x 512 map: ~100 registration surfels, above the alignment
        // minimum, below the 300 a full frame needs (the first frame of a ~30 mm part).
        let scene = scene();
        let k = PinholeIntrinsics { fx: 600.0, fy: 600.0, cx: 320.0, cy: 256.0 };
        let mut data = vec![0u16; 640 * 512];
        for v in 226..286 {
            for u in 290..350 {
                data[v * 640 + u] = 25000;
            }
        }
        let depth = DepthMap { intrinsics: Some(k), ..DepthMap::new(640, 512, 0.01, data) };
        let mut tracker = Tracker::new();
        let mut first = None;
        for i in 0..6 {
            let frame = crop(&observe(&scene, &pose_at(i), i as u32 + 1), 15.0);
            let surfels = VoxelMap::from_points(2.5, frame.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal)))).surfels().len();
            assert!((MIN_ALIGN_SURFELS + 1..300).contains(&surfels), "{surfels} registration surfels");
            context(&mut tracker, i as u64, false);
            let status = tracker.register_with(&frame, Some(&depth), None);
            first.get_or_insert(status.state);
            assert!(tracker.has_model(), "frame {i}: the part starts the model: {status:?}");
            assert_eq!(status.state, TrackingState::Tracking, "frame {i}: {status:?}");
        }
        assert_eq!(first, Some(TrackingState::Tracking));
        // (The depth map is not what the frame was cut from, so it is only used for its share.)
    }

    #[test]
    fn the_relative_support_limit_expires_while_lost() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..20u64 {
            context(&mut tracker, k, false);
            assert_ne!(tracker.register_frame(&observe(&scene, &pose_at(k as usize), k as u32 + 1)).state, TrackingState::Lost);
        }
        assert!(tracker.minimum_support(None) > 400, "35 % of a ~1300 surfel median");
        // A closer, smaller but correct view (~300 surfels): below 35 % of the median.
        let pose = pose_at(20);
        let mut recovered = None;
        for i in 0..24u64 {
            context(&mut tracker, 20 + i, false);
            let status = tracker.register_frame(&crop(&observe(&scene, &pose, 100 + i as u32), 22.0));
            if status.state != TrackingState::Lost || status.relocalized {
                recovered = Some(i);
                break;
            }
            assert!(status.keyframe.is_none());
        }
        let at = recovered.expect("the small correct view is accepted once the relative limit has expired");
        assert!(at >= RELATIVE_LIMIT_EXPIRY_FRAMES as u64 - 1, "not before the expiry: frame {at}");
        // The next frames confirm it at the right pose.
        let mut last = None;
        for i in 0..3u64 {
            context(&mut tracker, 60 + i, false);
            last = Some(tracker.register_frame(&crop(&observe(&scene, &pose, 200 + i as u32), 22.0)));
        }
        let last = last.unwrap();
        assert_eq!(last.state, TrackingState::Tracking, "{last:?}");
        assert!((last.current_pose.translation - pose.translation).length() < 1.0, "{last:?}");
        // Accepted again, the limit is back at 35 % of the history.
        assert!(tracker.minimum_support(None) < 400);
    }

    #[test]
    fn the_relative_support_limit_expires_by_device_time_too() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..20u64 {
            context(&mut tracker, k, false);
            tracker.register_frame(&observe(&scene, &pose_at(k as usize), k as u32 + 1));
        }
        let last_ms = 1000 + 19 * 50;
        let small = crop(&observe(&scene, &pose_at(20), 99), 22.0);
        tracker.set_frame_context(30, last_ms + 50, false);
        assert_eq!(tracker.register_frame(&small).state, TrackingState::Lost);
        tracker.set_frame_context(31, last_ms + RELATIVE_LIMIT_EXPIRY_MS - 10, false);
        assert!(tracker.minimum_support(None) > 400, "not yet");
        tracker.set_frame_context(32, last_ms + RELATIVE_LIMIT_EXPIRY_MS + 10, false);
        let lowered = tracker.minimum_support(None);
        assert!((150..400).contains(&lowered), "two seconds without an accepted frame: 15 % of the median, not 35 %: {lowered}");
        tracker.set_frame_context(33, last_ms + LAPSED_LIMIT_MS + 10, false);
        assert_eq!(tracker.minimum_support(None), MIN_ALIGN_SURFELS, "ten seconds: only the absolute floor");
    }

    #[test]
    fn after_a_pause_a_smaller_view_starts_a_new_support_baseline() {
        let scene = scene();
        let mut tracker = Tracker::new();
        for k in 0..20u64 {
            context(&mut tracker, k, false);
            tracker.register_frame(&observe(&scene, &pose_at(k as usize), k as u32 + 1));
        }
        // Resumed 10 s later with the scanner closer to the part (a smaller view): not refused for
        // having fewer surfels than before the pause, and the baseline starts again.
        tracker.set_frame_context(60, 1000 + 19 * 50 + 10_000, false);
        let status = tracker.register_frame(&crop(&observe(&scene, &pose_at(20), 99), 22.0));
        assert_ne!(status.state, TrackingState::Lost, "{status:?}");
        assert_eq!(tracker.support_history.len(), 1, "history restarted with this frame");
        assert!(tracker.minimum_support(None) < 100);
    }

    #[test]
    fn locating_and_seeding_start_the_support_history_afresh() {
        let scene = scene();
        let mut tracker = scanned_pass(&scene);
        assert!(tracker.minimum_support(None) > 400);
        assert!(tracker.begin_locating());
        assert_eq!(tracker.minimum_support(None), MIN_ALIGN_SURFELS, "a continued pass finds itself from any sized view");

        let (points, views) = earlier_pass(&scene, &Transform::default());
        let mut seeded = Tracker::new();
        seeded.support_history.extend([1000usize; 10]);
        assert!(seeded.minimum_support(None) > 300);
        assert!(seeded.seed_model(&points, &views));
        assert_eq!(seeded.minimum_support(None), MIN_ALIGN_SURFELS);
    }

    #[test]
    fn a_sparse_frame_while_locating_keeps_the_candidate_waiting_for_confirmation() {
        let scene = scene();
        let mut tracker = scanned_pass(&scene);
        assert!(tracker.begin_locating());
        let first = tracker.register_frame(&observe(&scene, &pose_at(28), 400));
        assert!(first.locating && first.state == TrackingState::Lost, "{first:?}");
        assert!(tracker.locate_candidate.is_some());
        // One frame with too few points to locate: lost, but the candidate stays.
        let sparse = crop(&observe(&scene, &pose_at(28), 401), 3.0);
        let status = tracker.register_frame(&sparse);
        assert!(status.locating && status.state == TrackingState::Lost, "{status:?}");
        assert!(tracker.locate_candidate.is_some(), "the candidate survives a sparse frame");
        let locked = tracker.register_frame(&observe(&scene, &pose_at(29), 402));
        assert!(!locked.locating && locked.state != TrackingState::Lost, "the next full frame confirms: {locked:?}");
    }

    #[test]
    fn a_seed_is_given_up_on_frames_below_the_alignment_minimum_too() {
        let scene = scene();
        let (points, views) = earlier_pass(&scene, &Transform::default());
        let mut tracker = Tracker::with_config(TrackerConfig { seed_max_frames: 2, ..TrackerConfig::default() });
        assert!(tracker.seed_model(&points, &views));
        // Fewer than MIN_ALIGN_SURFELS registration surfels: before, such a frame never counted as
        // an attempt, so the seed stayed pending for ever.
        let sliver = crop(&observe(&scene, &pose_at(3), 5), 1.5);
        let n = VoxelMap::from_points(2.5, sliver.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal)))).surfels().len();
        assert!(n < MIN_ALIGN_SURFELS, "{n} surfels");
        for i in 0..2 {
            let status = tracker.register_frame(&sliver);
            assert!(i == 1 || status.state == TrackingState::Lost, "{status:?}");
            if i == 1 {
                assert_eq!(status.state, TrackingState::Idle, "the seed is given up: {status:?}");
            }
        }
        assert!(!tracker.is_locating() && !tracker.has_model());
    }

    #[test]
    fn a_seed_given_up_on_a_sparse_frame_leaves_the_tracker_idle_not_lost() {
        let scene = scene();
        let (points, views) = earlier_pass(&scene, &Transform::default());
        let mut tracker = Tracker::with_config(TrackerConfig { seed_max_frames: 1, ..TrackerConfig::default() });
        assert!(tracker.seed_model(&points, &views));
        // A mostly valid depth map asks 300 surfels; the frame has ~64.
        let k = PinholeIntrinsics { fx: 80.0, fy: 80.0, cx: 32.0, cy: 24.0 };
        let depth = DepthMap { intrinsics: Some(k), ..DepthMap::new(64, 48, 0.01, vec![30000; 64 * 48]) };
        let frame = crop(&observe(&scene, &pose_at(3), 5), 10.0);
        let status = tracker.register_with(&frame, Some(&depth), None);
        assert_eq!(tracker.seed_state(), SeedState::Abandoned);
        assert_eq!(status.state, TrackingState::Idle, "{status:?}");
        assert_eq!(tracker.lost_frames(), 0);
        assert!(!tracker.has_model());
    }

    /// A surface that repeats every 80 mm along x, so a fit one period away is as good as the
    /// right one: a false minimum for a wrong hint to fall into.
    fn periodic_scene() -> Vec<(Vec3, Vec3)> {
        let height = |x: f32, z: f32| {
            let w = std::f32::consts::TAU / 80.0;
            7.0 * (x * w).sin() + 3.0 * (2.0 * x * w + 1.0).sin() + 5.0 * (z * 0.09).cos()
        };
        let mut pts = Vec::new();
        let step = 0.8;
        for i in 0..(300.0 / step) as i32 {
            for j in 0..(110.0 / step) as i32 {
                let (x, z) = (-60.0 + i as f32 * step, -55.0 + j as f32 * step);
                let dx = (height(x + 0.1, z) - height(x - 0.1, z)) / 0.2;
                let dz = (height(x, z + 0.1) - height(x, z - 0.1)) / 0.2;
                pts.push((Vec3::new(x, 250.0 - height(x, z), z), Vec3::new(-dx, -1.0, -dz).normalize()));
            }
        }
        pts
    }

    pub(crate) fn at_x(x: f32) -> Transform {
        Transform::from_translation(Vec3::X * x)
    }

    #[test]
    fn a_wrong_far_hint_does_not_stop_the_other_starts_from_tracking_the_frame() {
        let scene = periodic_scene();
        let mut tracker = Tracker::new();
        for k in 0..30u64 {
            context(&mut tracker, k, false);
            assert_ne!(tracker.register_frame(&observe(&scene, &at_x(k as f32 * 3.0), k as u32 + 1)).state, TrackingState::Lost);
        }
        // The scanner moved 3 mm; the hint is one period (80 mm) behind: its fit is as good.
        context(&mut tracker, 30, false);
        let truth = at_x(30.0 * 3.0);
        let hint = PoseHint { pose: at_x(30.0 * 3.0 - 80.0), kind: HintKind::Prior };
        let status = tracker.register_with(&observe(&scene, &truth, 77), None, Some(hint));
        assert_eq!(status.state, TrackingState::Tracking, "tracked from the velocity / last pose: {status:?}");
        assert!(!status.relocalized);
        assert!((status.current_pose.translation - truth.translation).length() < 1.0, "{status:?}");
    }

    /// S0 instrumentation: `last_fit` names the start the accepted frame came from, and
    /// measures the accepted pose against the colour hint about the pivot.
    #[test]
    fn last_fit_names_the_start_an_accepted_frame_came_from() {
        let scene = scene_wide();
        let mut tracker = Tracker::new();
        context(&mut tracker, 0, true);
        let first = tracker.register_with(&observe(&scene, &at_x(0.0), 1), None, Some(PoseHint { pose: at_x(0.0), kind: HintKind::Prior }));
        assert_eq!(first.state, TrackingState::Tracking, "{first:?}");
        assert_eq!(tracker.last_fit().start, Some("start_world"));
        for k in 1..10u64 {
            context(&mut tracker, k, true);
            let x = k as f32 * 4.0;
            let status = tracker.register_with(&observe(&scene, &at_x(x), k as u32 + 1), None, Some(PoseHint { pose: at_x(x), kind: HintKind::Prior }));
            assert_eq!(status.state, TrackingState::Tracking, "frame {k}: {status:?}");
            assert_eq!(tracker.last_fit().start, Some("hint"), "frame {k} accepted from the prior hint");
            let diag = tracker.last_fit();
            assert!(diag.colour_diff_deg.is_some() && diag.colour_diff_mm.is_some(), "frame {k}: {diag:?}");
            assert!(diag.colour_diff_deg.unwrap() < 1.0, "frame {k}: {diag:?}");
        }
    }

    #[test]
    fn a_jump_after_a_long_gap_is_still_caught_by_the_speed_limit() {
        let scene = scene_wide();
        let step = 4.0;
        let build = || {
            let mut tracker = Tracker::new();
            for k in 0..40u64 {
                context(&mut tracker, k, false);
                assert_ne!(tracker.register_frame(&observe(&scene, &at_x(k as f32 * step), k as u32 + 1)).state, TrackingState::Lost);
            }
            tracker
        };
        let last_ms = 1000 + 39 * 50;
        let hint = |x: f32| Some(PoseHint { pose: at_x(x), kind: HintKind::Prior });
        // 156 mm back in 400 ms (a slow frame rate or dropped frames): 390 mm/s, above the limit
        // of 60 mm per 200 ms. Old rule: no check beyond 200 ms.
        let mut tracker = build();
        let kf = tracker.keyframes().len();
        tracker.set_frame_context(99, last_ms + 400, false);
        let status = tracker.register_with(&observe(&scene, &at_x(0.0), 5), None, hint(0.0));
        assert!(!status.relocalized && !tracker.has_unconfirmed(), "stored start bypassed the speed limit: {status:?}");
        assert_eq!(status.state, TrackingState::Lost, "{status:?}");
        assert!(status.keyframe.is_none() && tracker.keyframes().len() == kf);
        // The same step at a speed inside the limit (100 mm in 400 ms) is tracked.
        let mut tracker = build();
        tracker.set_frame_context(99, last_ms + 400, false);
        let to = 39.0 * step - 100.0;
        let status = tracker.register_with(&observe(&scene, &at_x(to), 6), None, hint(to));
        assert_ne!(status.state, TrackingState::Lost, "{status:?}");
        // After a gap past the stale limit the last pose is no evidence at all.
        let mut tracker = build();
        tracker.set_frame_context(99, last_ms + STALE_POSE_MS + 200, false);
        let status = tracker.register_with(&observe(&scene, &at_x(0.0), 7), None, hint(0.0));
        assert_ne!(status.state, TrackingState::Lost, "{status:?}");
        // A device clock that went back (a new session) drops the last pose too.
        let mut tracker = build();
        tracker.set_frame_context(99, 10, false);
        let status = tracker.register_with(&observe(&scene, &at_x(0.0), 8), None, hint(0.0));
        assert_ne!(status.state, TrackingState::Lost, "{status:?}");
    }

    #[test]
    fn the_step_limits_grow_with_the_elapsed_device_time() {
        assert_eq!(quick_step_limits(0), Some((60.0, 25.0)));
        assert_eq!(quick_step_limits(200), Some((60.0, 25.0)));
        let (mm, deg) = quick_step_limits(400).unwrap();
        assert!((mm - 120.0).abs() < 1e-3 && (deg - 50.0).abs() < 1e-3);
        assert!(quick_step_limits(STALE_POSE_MS).is_some());
        assert_eq!(quick_step_limits(STALE_POSE_MS + 1), None);
    }

    /// A bumpy surface 320 mm long in x with no repeating part (a chirp, three different bumps),
    /// so a 150 mm move stays on the surface and nothing far away looks like the view here.
    fn scene_wide() -> Vec<(Vec3, Vec3)> {
        let height = |x: f32, z: f32| {
            let bump = |cx: f32, cz: f32, amp: f32, s2: f32| amp * (-((x - cx).powi(2) + (z - cz).powi(2)) / s2).exp();
            8.0 * (x * 0.05).sin() * (z * 0.07 + x * 0.01).cos()
                + 6.0 * (x * x * 0.0004).sin()
                + bump(20.0, -10.0, 15.0, 400.0)
                + bump(95.0, 20.0, 11.0, 120.0)
                + bump(170.0, -25.0, 9.0, 700.0)
                + 0.04 * x
        };
        let mut pts = Vec::new();
        let step = 0.8;
        for i in 0..(320.0 / step) as i32 {
            for j in 0..(110.0 / step) as i32 {
                let (x, z) = (-60.0 + i as f32 * step, -55.0 + j as f32 * step);
                let dx = (height(x + 0.1, z) - height(x - 0.1, z)) / 0.2;
                let dz = (height(x, z + 0.1) - height(x, z - 0.1)) / 0.2;
                pts.push((Vec3::new(x, 250.0 - height(x, z), z), Vec3::new(-dx, -1.0, -dz).normalize()));
            }
        }
        pts
    }

    /// 24 frames along the world plane y = 100: the scanner moves 4 mm along x each frame and sees a
    /// 24 mm patch of it (a plane does not constrain a slide: the pose comes from the hint).
    fn plane_pass(colour: bool) -> Tracker {
        plane_pass_of(colour, 24)
    }

    /// [`plane_pass`] over `frames` frames (a longer model).
    fn plane_pass_of(colour: bool, frames: u64) -> Tracker {
        let mut tracker = Tracker::new();
        for k in 0..frames {
            context(&mut tracker, k, colour);
            let x = k as f32 * 4.0;
            let status = tracker.register_with(
                &patch_seen_from(Vec3::new(x, 0.0, 0.0), x),
                None,
                Some(PoseHint { pose: Transform::from_translation(Vec3::new(x, 0.0, 0.0)), kind: HintKind::Prior }),
            );
            assert_ne!(status.state, TrackingState::Lost, "frame {k}: {status:?}");
        }
        tracker
    }

    #[test]
    fn a_weak_colour_prior_does_not_block_a_clear_geometric_relock() {
        let scene = scene_wide();
        let mut tracker = Tracker::new();
        for k in 0..40u64 {
            context(&mut tracker, k, true);
            assert_ne!(tracker.register_frame(&observe(&scene, &at_x(k as f32 * 4.0), k as u32 + 1)).state, TrackingState::Lost);
        }
        for k in 0..3u64 {
            context(&mut tracker, 40 + k, true);
            assert_eq!(tracker.skip_frame_as_lost().state, TrackingState::Lost);
        }
        // The scanner is somewhere the model does not reach (a start from the last pose finds
        // nothing). Back near the start (~150 mm from the last good pose); the colour estimate
        // (a prior, only a starting guess) is far off.
        tracker.current_pose.translation += Vec3::new(0.0, 0.0, 400.0);
        let prior = Some(PoseHint { pose: at_x(300.0), kind: HintKind::Prior });
        context(&mut tracker, 50, true);
        let status = tracker.register_with(&observe(&scene, &at_x(4.0), 99), None, prior);
        assert!(status.relocalized && tracker.has_unconfirmed(), "geometry re-locks although the prior disagrees: {status:?}");
        context(&mut tracker, 51, true);
        let confirmed = tracker.register_with(&observe(&scene, &at_x(8.0), 100), None, prior);
        assert_eq!(confirmed.state, TrackingState::Tracking, "{confirmed:?}");
        assert!((confirmed.current_pose.translation - at_x(8.0).translation).length() < 1.0);
    }

    #[test]
    fn a_colour_pose_cannot_relock_on_its_own_agreement_with_itself() {
        // A flat model: a fit anywhere along it passes the geometry gates. The colour pose is 72 mm
        // from the last pose; the one start without colour (the newest keyframe) lands at the
        // last pose and disagrees with it. The colour fit is as good
        // as theirs but nothing independent agrees with it and it has no clearly higher support:
        // the frame stays lost (the colour fit used to be accepted as a re-location because it
        // was compared with the very pose it started from).
        let mut tracker = plane_pass(true);
        for k in 0..3u64 {
            context(&mut tracker, 30 + k, true);
            tracker.skip_frame_as_lost();
        }
        tracker.current_pose.translation += Vec3::new(0.0, 0.0, 400.0);
        // Only the newest keyframe (at x = 92) is a start for re-location.
        let newest = tracker.keyframes.len() - 1;
        for kf in &mut tracker.keyframes[..newest] {
            kf.keyframe = false;
        }
        let colour = Some(PoseHint { pose: Transform::from_translation(Vec3::new(20.0, 0.0, 0.0)), kind: HintKind::Fixed });
        context(&mut tracker, 40, true);
        let status = tracker.register_with(&patch_seen_from(Vec3::new(60.0, 0.0, 0.0), 60.0), None, colour);
        assert_eq!(status.state, TrackingState::Lost, "{status:?}");
        assert!(!status.relocalized && !tracker.has_unconfirmed(), "{status:?}");
    }

    #[test]
    fn a_colour_pose_with_clearly_more_support_than_anything_else_may_relock() {
        // A strong colour pose that is right, while the starts without colour reach nothing (the
        // frame sits where no keyframe is close and the IMU is silent): its fit has the support of
        // the whole frame, far above the limit, and may re-lock - tentatively, like any re-lock.
        let scene = scene_wide();
        let mut tracker = Tracker::new();
        for k in 0..40u64 {
            context(&mut tracker, k, true);
            assert_ne!(tracker.register_frame(&observe(&scene, &at_x(k as f32 * 4.0), k as u32 + 1)).state, TrackingState::Lost);
        }
        for k in 0..3u64 {
            context(&mut tracker, 40 + k, true);
            tracker.skip_frame_as_lost();
        }
        tracker.current_pose.translation += Vec3::new(0.0, 0.0, 400.0);
        for kf in &mut tracker.keyframes {
            kf.keyframe = false;
        }
        let colour = Some(PoseHint { pose: at_x(4.0), kind: HintKind::Fixed });
        context(&mut tracker, 50, true);
        let status = tracker.register_with(&observe(&scene, &at_x(4.0), 98), None, colour);
        assert!(status.relocalized && status.state == TrackingState::Lost, "tentative until confirmed: {status:?}");
        assert!((status.current_pose.translation - at_x(4.0).translation).length() < 1.0);
    }

    /// The 2026-12-15 review: the colour-alone check used to be judged against an independent fit
    /// that had never been measured on three of every four lost frames.
    #[test]
    fn a_colour_pose_is_judged_against_independent_starts_on_every_lost_frame() {
        for lost in 1..=6u64 {
            let mut tracker = plane_pass(true);
            for k in 0..lost {
                context(&mut tracker, 30 + k, true);
                tracker.skip_frame_as_lost();
            }
            tracker.current_pose.translation += Vec3::new(0.0, 0.0, 400.0);
            // Only the newest keyframe (at x = 92) is a start for re-location.
            let newest = tracker.keyframes.len() - 1;
            for kf in &mut tracker.keyframes[..newest] {
                kf.keyframe = false;
            }
            let colour = Some(PoseHint { pose: at_x(20.0), kind: HintKind::Fixed });
            context(&mut tracker, 40, true);
            let status = tracker.register_with(&patch_seen_from(Vec3::new(60.0, 0.0, 0.0), 60.0), None, colour);
            assert_eq!(status.state, TrackingState::Lost, "{lost} lost frames: {status:?}");
            assert!(!status.relocalized && !tracker.has_unconfirmed() && status.keyframe.is_none(), "{lost} lost frames: {status:?}");
            // The next frame (the colour estimate unchanged) must not confirm anything either.
            context(&mut tracker, 41, true);
            let next = tracker.register_with(&patch_seen_from(Vec3::new(60.0, 0.0, 0.0), 60.0), None, colour);
            assert!(next.keyframe.is_none() && !next.relocalized, "{lost} lost frames: {next:?}");
        }
    }

    /// A re-location taken on the colour alone is confirmed by the next frame only with a start
    /// that does not come from it: the fit from the tentative pose agrees with it by construction.
    #[test]
    fn a_colour_only_relocation_is_not_confirmed_by_a_fit_from_its_own_pose() {
        let mut tracker = plane_pass(true);
        for k in 0..3u64 {
            context(&mut tracker, 30 + k, true);
            tracker.skip_frame_as_lost();
        }
        tracker.current_pose.translation += Vec3::new(0.0, 0.0, 400.0);
        // No stored start is usable on the frame of the re-location: nothing independent to hear.
        let newest = tracker.keyframes.len() - 1;
        let newest_was_a_keyframe = tracker.keyframes[newest].keyframe;
        for kf in &mut tracker.keyframes {
            kf.keyframe = false;
        }
        let colour = Some(PoseHint { pose: at_x(20.0), kind: HintKind::Fixed });
        context(&mut tracker, 40, true);
        let first = tracker.register_with(&patch_seen_from(Vec3::new(60.0, 0.0, 0.0), 60.0), None, colour);
        assert!(first.relocalized && tracker.has_unconfirmed(), "tentative on the colour alone: {first:?}");
        // On the next frame the newest keyframe is a start again (the stored views were there all
        // the time): it lands at x = 92, away from the colour pose, with as much support.
        assert!(newest_was_a_keyframe);
        tracker.keyframes[newest].keyframe = true;
        context(&mut tracker, 41, true);
        let second = tracker.register_with(&patch_seen_from(Vec3::new(60.0, 0.0, 0.0), 60.0), None, colour);
        assert!(second.keyframe.is_none(), "a colour pose confirmed itself and was fused: {second:?}");
        assert_eq!(second.state, TrackingState::Lost, "{second:?}");
        assert!(!tracker.has_unconfirmed(), "{second:?}");
    }

    /// A strong colour pose that jumps is separate evidence: a fit that stayed near the last pose
    /// on ambiguous geometry (a plane fits anywhere) does not replace it just by being as good.
    #[test]
    fn a_near_fit_does_not_overrule_a_strong_colour_jump_on_ambiguous_geometry() {
        let (mut tracker, colour, view) = jump_on_a_plane();
        let (keyframes, fused) = (tracker.keyframes().len(), tracker.fused_points().len());
        context(&mut tracker, 60, true);
        let status = tracker.register_with(&view, None, colour);
        tracker.flush();
        // The frame may be left unplaced or taken tentatively at the colour pose; it is never
        // fused at the near pose (64 mm from where the colour estimate puts it, on a plane that
        // fits anywhere).
        assert!(status.keyframe.is_none() && tracker.keyframes().len() == keyframes, "{status:?}");
        assert_eq!(tracker.fused_points().len(), fused, "a frame was fused at the near pose");
        assert!(status.state != TrackingState::Tracking, "{status:?}");
    }

    /// A tracked plane model 240 mm long, the scanner (as last accepted) in the middle of it, and a
    /// frame whose strong colour pose is 64 mm back (above the speed limit): the colour pose and
    /// the pose where the scanner stood fit the plane equally well.
    fn jump_on_a_plane() -> (Tracker, Option<PoseHint>, PointCloud) {
        let mut tracker = plane_pass_of(true, 60);
        let (ms, _) = tracker.last_accepted.expect("a tracked pass");
        let here = at_x(120.0);
        tracker.current_pose = here;
        tracker.velocity = Transform::default();
        tracker.last_accepted = Some((ms, here));
        let truth = at_x(120.0 - 64.0);
        let colour = Some(PoseHint { pose: truth, kind: HintKind::Fixed });
        (tracker, colour, patch_seen_from(Vec3::new(truth.translation.x, 0.0, 0.0), truth.translation.x))
    }

    /// The near fit also counts as separate support when nothing else is measured: with no stored
    /// view to start from, a colour pose that fits no better than the fit it jumped away from is
    /// not taken as a re-location (it used to be, as the near fit ended the search unseen).
    #[test]
    fn a_near_fit_that_was_set_aside_still_counts_against_a_colour_only_candidate() {
        let (mut tracker, colour, view) = jump_on_a_plane();
        for kf in &mut tracker.keyframes {
            kf.keyframe = false;
        }
        context(&mut tracker, 60, true);
        let status = tracker.register_with(&view, None, colour);
        assert!(!status.relocalized && !tracker.has_unconfirmed() && status.keyframe.is_none(), "{status:?}");
        assert_eq!(status.state, TrackingState::Lost, "{status:?}");
    }

    /// With a weak (Prior) hint the near fit that is as good as the jump still wins: the hint's
    /// false minimum on a repeating surface must not move the scanner (the periodic-scene rule).
    #[test]
    fn a_near_fit_as_good_as_a_weak_prior_jump_still_tracks() {
        let scene = periodic_scene();
        let mut tracker = Tracker::new();
        for k in 0..30u64 {
            context(&mut tracker, k, false);
            tracker.register_frame(&observe(&scene, &at_x(k as f32 * 3.0), k as u32 + 1));
        }
        context(&mut tracker, 30, false);
        let truth = at_x(30.0 * 3.0);
        let hint = PoseHint { pose: at_x(30.0 * 3.0 + 80.0), kind: HintKind::Prior };
        let status = tracker.register_with(&observe(&scene, &truth, 78), None, Some(hint));
        assert_eq!(status.state, TrackingState::Tracking, "{status:?}");
        assert!((status.current_pose.translation - truth.translation).length() < 1.0, "{status:?}");
    }

    /// A tracker that followed `scene_wide` along x (4 mm a frame, 40 frames), then lost `lost`
    /// frames at the far end.
    fn wide_pass_then_lost(lost: u64) -> Tracker {
        let scene = scene_wide();
        let mut tracker = Tracker::new();
        for k in 0..40u64 {
            context(&mut tracker, k, false);
            assert_ne!(tracker.register_frame(&observe(&scene, &at_x(k as f32 * 4.0), k as u32 + 1)).state, TrackingState::Lost);
        }
        for k in 0..lost {
            context(&mut tracker, 40 + k, false);
            tracker.skip_frame_as_lost();
        }
        tracker
    }

    /// The owner's live failure: support collapsing while lost, then a 73-inlier re-location far
    /// away. The relative limit expires after a lost streak, but a re-location far from the last
    /// accepted pose must still reach the share of the last settled support.
    #[test]
    fn a_sparse_far_relocation_is_refused_however_long_the_tracker_was_lost() {
        let scene = scene_wide();
        for lost in [3u64, 12, 30, 60] {
            let mut tracker = wide_pass_then_lost(lost);
            let (keyframes, fused) = (tracker.keyframes().len(), tracker.fused_points().len());
            // Not where the model reaches from the last pose: only a stored view can place it.
            tracker.current_pose.translation += Vec3::new(0.0, 0.0, 400.0);
            for i in 0..2u64 {
                context(&mut tracker, 40 + lost + i, false);
                let sparse = crop(&observe(&scene, &at_x(4.0 + 4.0 * i as f32), 99 + i as u32), 12.0);
                let status = tracker.register_frame(&sparse);
                assert_eq!(status.state, TrackingState::Lost, "{lost} lost frames, sparse frame {i}: {status:?}");
                assert!(!status.relocalized && !tracker.has_unconfirmed(), "{lost} lost frames, sparse frame {i}: {status:?}");
                assert!(status.keyframe.is_none(), "{lost} lost frames, sparse frame {i}: {status:?}");
            }
            tracker.flush();
            assert_eq!((tracker.keyframes().len(), tracker.fused_points().len()), (keyframes, fused), "{lost} lost frames");
        }
    }

    /// The same sparse view seen where the tracker thinks it is (a start from the last pose fits
    /// it): after the relative limit expired, 15 % of the median is still asked, so a sliver
    /// of the part does not take the pose; a closer view that keeps more does, and a very long
    /// loss lets go of the share altogether.
    #[test]
    fn a_sparse_view_near_the_last_pose_needs_the_lowered_share_until_the_loss_is_very_long() {
        let scene = scene_wide();
        let near = at_x(39.0 * 4.0);
        for lost in [12u64, 30, 60] {
            let mut tracker = wide_pass_then_lost(lost);
            assert!(tracker.minimum_support(None) > 250 && tracker.minimum_support(None) < 400, "{lost}: lowered to 15 %");
            context(&mut tracker, 40 + lost, false);
            let sliver = tracker.register_frame(&crop(&observe(&scene, &near, 99), 12.0));
            assert_eq!(sliver.state, TrackingState::Lost, "{lost} lost frames: {sliver:?}");
            assert!(sliver.keyframe.is_none() && !sliver.relocalized, "{lost} lost frames: {sliver:?}");
            context(&mut tracker, 41 + lost, false);
            let closer = tracker.register_frame(&crop(&observe(&scene, &near, 100), 20.0));
            assert!(closer.relocalized && tracker.has_unconfirmed() && closer.keyframe.is_none());
            context(&mut tracker, 42 + lost, false);
            let confirmed = tracker.register_frame(&crop(&observe(&scene, &near, 101), 20.0));
            assert_ne!(confirmed.state, TrackingState::Lost, "{confirmed:?}");
            assert!(confirmed.current_pose.translation.distance(near.translation) < 1.0);
        }
        let mut tracker = wide_pass_then_lost(LAPSED_LIMIT_FRAMES as u64);
        assert_eq!(tracker.minimum_support(None), MIN_ALIGN_SURFELS);
        context(&mut tracker, 400, false);
        let sliver = tracker.register_frame(&crop(&observe(&scene, &near, 101), 12.0));
        assert!(sliver.relocalized && tracker.has_unconfirmed() && sliver.keyframe.is_none());
        context(&mut tracker, 401, false);
        let confirmed = tracker.register_frame(&crop(&observe(&scene, &near, 102), 12.0));
        assert_ne!(confirmed.state, TrackingState::Lost, "{confirmed:?}");
        assert!(confirmed.current_pose.translation.distance(near.translation) < 1.0);
    }

    /// The control: the same far re-location with the whole view is a genuine re-lock, at any length
    /// of lost streak.
    #[test]
    fn a_full_far_relocation_is_accepted_after_a_long_lost_streak() {
        let scene = scene_wide();
        for lost in [12u64, 30, 60] {
            let mut tracker = wide_pass_then_lost(lost);
            tracker.current_pose.translation += Vec3::new(0.0, 0.0, 400.0);
            context(&mut tracker, 40 + lost, false);
            let first = tracker.register_frame(&observe(&scene, &at_x(4.0), 99));
            assert!(first.relocalized && tracker.has_unconfirmed(), "{lost} lost frames: {first:?}");
            context(&mut tracker, 41 + lost, false);
            let second = tracker.register_frame(&observe(&scene, &at_x(8.0), 100));
            assert_eq!(second.state, TrackingState::Tracking, "{lost} lost frames: {second:?}");
            assert!((second.current_pose.translation - at_x(8.0).translation).length() < 1.0, "{second:?}");
        }
    }

    /// The way back from a smaller view of the scene: near where the scanner was lost the absolute
    /// floor is all it needs (the old baseline then restarts), and once the new baseline has
    /// settled a far re-location is measured against it, not against the old one.
    #[test]
    fn the_far_reference_follows_a_real_change_of_view() {
        let scene = scene_wide();
        let mut tracker = wide_pass_then_lost(30);
        let old = tracker.support_reference.expect("a settled baseline");
        let near = at_x(39.0 * 4.0);
        // The first observation is tentative. It takes twelve accepted
        // samples after that to replace the settled reference.
        for i in 0..13u64 {
            context(&mut tracker, 80 + i, false);
            let status = tracker.register_frame(&crop(&observe(&scene, &near, 300 + i as u32), 18.0));
            if i == 0 {
                assert!(status.relocalized && status.keyframe.is_none());
            }
            if i == 11 {
                assert_eq!(tracker.support_reference, Some(old));
            }
            if i > 2 {
                assert_ne!(status.state, TrackingState::Lost, "small view {i}: {status:?}");
            }
        }
        let new = tracker.support_reference.expect("a new baseline");
        assert!(new * 3 < old, "reference {old} -> {new}");
        // Lost again, then a view of the same small size far away: it reaches the new reference.
        for k in 0..3u64 {
            context(&mut tracker, 100 + k, false);
            tracker.skip_frame_as_lost();
        }
        tracker.current_pose.translation += Vec3::new(0.0, 0.0, 400.0);
        context(&mut tracker, 104, false);
        let status = tracker.register_frame(&crop(&observe(&scene, &at_x(4.0), 400), 18.0));
        assert!(status.relocalized, "{status:?}");
        // An explicit new session forgets the reference altogether.
        let mut fresh = wide_pass_then_lost(30);
        assert!(fresh.begin_locating());
        assert_eq!(fresh.reference_limit(), 0);
        fresh.reset_support_history();
        assert_eq!(fresh.reference_limit(), 0);
    }

    /// The re-location (a full alignment per stored view) runs on every third lost frame, also for
    /// a colour pose that fits: it is judged against the starts without colour on those frames,
    /// not forced on every lost frame (2026-12-16: it used to run each time a colour fit passed).
    #[test]
    fn a_strong_colour_pose_is_taken_only_on_the_relocation_cadence() {
        let scene = scene_wide();
        for lost in 3..=8u64 {
            let mut tracker = Tracker::new();
            for k in 0..40u64 {
                context(&mut tracker, k, true);
                tracker.register_frame(&observe(&scene, &at_x(k as f32 * 4.0), k as u32 + 1));
            }
            for k in 0..lost {
                context(&mut tracker, 40 + k, true);
                tracker.skip_frame_as_lost();
            }
            tracker.current_pose.translation += Vec3::new(0.0, 0.0, 400.0);
            for kf in &mut tracker.keyframes {
                kf.keyframe = false;
            }
            let colour = Some(PoseHint { pose: at_x(4.0), kind: HintKind::Fixed });
            context(&mut tracker, 60, true);
            let status = tracker.register_with(&observe(&scene, &at_x(4.0), 98), None, colour);
            assert_eq!(status.relocalized, lost % 3 == 0, "{lost} lost frames: {status:?}");
        }
    }

    /// A tracker following `scene_wide` by fixed (marker) poses, 4 mm a frame, 50 ms apart.
    fn marker_pass(frames: u64) -> (Tracker, PointCloud) {
        let scene = scene_wide();
        let mut tracker = Tracker::new();
        for k in 0..frames {
            context(&mut tracker, k, false);
            let hint = Some(PoseHint { pose: at_x(k as f32 * 4.0), kind: HintKind::Fixed });
            assert_ne!(tracker.register_with(&observe(&scene, &at_x(k as f32 * 4.0), k as u32 + 1), None, hint).state, TrackingState::Lost);
        }
        (tracker, observe(&scene, &at_x(0.0), 500))
    }

    fn marker_frame(tracker: &mut Tracker, k: u64, x: f32) -> TrackingStatus {
        let scene = scene_wide();
        context(tracker, k, false);
        tracker.register_with(&observe(&scene, &at_x(x), 600 + k as u32), None, Some(PoseHint { pose: at_x(x), kind: HintKind::Fixed }))
    }

    /// A marker pose that jumps beyond the speed limit is refused once; the next marker pose that
    /// agrees with it is taken (the scanner really moved fast, or the pose before was the wrong
    /// one): it used to cost every frame for up to a second.
    #[test]
    fn markers_that_agree_with_each_other_end_a_jump_refusal_after_one_frame() {
        let (mut tracker, _) = marker_pass(30);
        let from = 29.0 * 4.0;
        let kf = tracker.keyframes().len();
        let first = marker_frame(&mut tracker, 30, from + 100.0);
        assert_eq!(first.state, TrackingState::Lost, "a 100 mm step in 50 ms is refused: {first:?}");
        assert!(first.keyframe.is_none() && tracker.keyframes().len() == kf);
        let second = marker_frame(&mut tracker, 31, from + 104.0);
        assert_ne!(second.state, TrackingState::Lost, "the second pose agrees with the first: {second:?}");
        assert!((second.current_pose.translation.x - (from + 104.0)).abs() < 1e-3);
        // Moving on from there is tracking again.
        let third = marker_frame(&mut tracker, 32, from + 108.0);
        assert_ne!(third.state, TrackingState::Lost, "{third:?}");
    }

    /// The guard stays: a lone wrong pose is refused, and the poses that follow it back where the
    /// scanner is are taken at once; two poses that do not agree with each other never lock.
    #[test]
    fn a_lone_wrong_marker_pose_is_refused_and_two_that_disagree_do_not_agree() {
        let (mut tracker, _) = marker_pass(30);
        let from = 29.0 * 4.0;
        assert_eq!(marker_frame(&mut tracker, 30, from + 300.0).state, TrackingState::Lost);
        let back = marker_frame(&mut tracker, 31, from + 4.0);
        assert_ne!(back.state, TrackingState::Lost, "back near the last pose: {back:?}");
        assert!((back.current_pose.translation.x - (from + 4.0)).abs() < 1e-3);
        // Two refused poses that are not near each other: both refused.
        let (mut tracker, _) = marker_pass(30);
        assert_eq!(marker_frame(&mut tracker, 30, from + 300.0).state, TrackingState::Lost);
        assert_eq!(marker_frame(&mut tracker, 31, from - 200.0).state, TrackingState::Lost);
        // And one that jumps again after a long gap is not "agreeing" with a stale refusal.
        let late = marker_frame(&mut tracker, 31 + 40, from + 300.0);
        assert_ne!(late.state, TrackingState::Lost, "after the stale time no step limit: {late:?}");
    }

    /// A tracker that begins locating has no earlier pose to judge the first marker pose against:
    /// a wild first pose does not place anything, a second that agrees with it does.
    #[test]
    fn locating_with_marker_poses_needs_two_that_agree() {
        let (mut tracker, _) = marker_pass(30);
        assert!(tracker.begin_locating());
        let kf = tracker.keyframes().len();
        let first = marker_frame(&mut tracker, 30, 700.0);
        assert!(first.locating && first.state == TrackingState::Lost && first.keyframe.is_none(), "{first:?}");
        // The scanner is really at 120: the wild pose is not agreed with.
        let second = marker_frame(&mut tracker, 31, 120.0);
        assert!(second.locating && second.keyframe.is_none(), "{second:?}");
        let third = marker_frame(&mut tracker, 32, 124.0);
        assert!(!third.locating && third.state != TrackingState::Lost, "two agreeing poses place the frame: {third:?}");
        assert_eq!(tracker.keyframes().len(), kf + 1);
    }
}

#[test]
fn accumulating_motion_after_a_weak_return_needs_clean_visibility() {
    let mut t = Tracker::new();
    t.weak_origin = Some(Transform::default());
    for i in 1..=4 {
        t.frame_time_ms = Some(i * 90);
        let pose = Transform::from_rotation_translation(Quat::from_rotation_y(0.06 * i as f32), Vec3::X * (18.0 * i as f32));
        assert!(!t.slide_risk(&pose, 0.0));
        assert_eq!(t.slide_risk(&pose, 0.055), i == 4);
        t.last_accepted = Some((i * 90, pose));
    }
    t.frame_time_ms = Some(650);
    assert!(t.slide_risk(&Transform::default(), 0.0));
    t.frame_time_ms = Some(900);
    assert!(!t.slide_risk(&Transform::default(), 0.0));

    // The object alone: only the frame itself.
    t.set_object_only(true);
    t.weak_origin = Some(Transform::default());
    let turned = Transform { translation: Vec3::X * 80.0, rotation: Quat::from_rotation_y(0.4), scale: Vec3::ONE };
    assert!(t.slide_risk(&turned, 0.055));
    assert!(!t.slide_risk(&turned, 0.0), "the next frame is looked at");
}

#[test]
fn confirmation_scales_only_with_time_since_the_candidate() {
    let mut t = Tracker::new();
    let pose = Transform::from_translation(Vec3::X * (1.5 * t.config.slow_translation_mm));
    t.tentative_ms = Some(2000);
    for dt in [0, 47, 94, 100, 189, 5000] {
        t.frame_time_ms = Some(2000 + dt);
        assert_eq!(t.follows_tentative(&pose), dt >= 150);
        assert!(!t.confirms(&pose, &t.current_pose));
        assert!(!t.follows_tentative(&Transform::from_translation(pose.translation * 2.0)));
    }
}

#[test]
fn nine_samples_cannot_replace_the_settled_support_after_a_gap() {
    let mut t = Tracker::new();
    t.support_reference = Some(2000);
    t.limit_was_expired = true;
    for _ in 0..9 { t.record_acceptance(Some(3300)); }
    assert!(t.rebuilding_support);
    assert_eq!(t.support_reference, Some(2000));
    for _ in 0..3 { t.record_acceptance(Some(3300)); }
    assert!(!t.rebuilding_support);
    assert_eq!(t.support_reference, Some(3300));
}

/// Stage S4 tests: the joint colour+geometry fit in steady tracking (plan section S4,
/// `docs/reports/2026-12-22-colour-geometry-s2.md`).
#[cfg(test)]
mod joint_s4_tests {
    use super::*;
    use glam::{Mat3, Vec2};
    use scancraft_core::ColorCamera;

    /// A cylinder of revolution about the world z axis through (0, 300, 0), r 40 mm, 80 mm
    /// tall: spinning about its axis is invisible to point-to-plane geometry, so only the
    /// colour rows can hold the spin (the S3 null-direction scene, as a tracker model).
    fn cylinder() -> Vec<(Vec3, Vec3)> {
        let axis = Vec3::new(0.0, 300.0, 0.0);
        let (r, half_h) = (40.0f32, 40.0f32);
        let mut pts = Vec::new();
        for iz in 0..33 {
            let z = -half_h + 2.0 * half_h * iz as f32 / 32.0;
            for it in 0..100 {
                let th = 2.0 * std::f32::consts::PI * it as f32 / 100.0;
                let n = Vec3::new(th.cos(), th.sin(), 0.0);
                pts.push((axis + n * r + Vec3::Z * z, n));
            }
        }
        pts
    }

    fn spin(deg: f32) -> Transform {
        let axis = Vec3::new(0.0, 300.0, 0.0);
        let r = Quat::from_rotation_z(deg.to_radians());
        Transform::from_rotation_translation(r, axis - r * axis)
    }

    fn camera() -> ColorCamera {
        ColorCamera {
            width: 640,
            height: 512,
            intrinsics: PinholeIntrinsics { fx: 780.0, fy: 780.0, cx: 320.0, cy: 256.0 },
            distortion: [0.0; 5],
            rotation: Mat3::from_rotation_y(3.0f32.to_radians()),
            translation: Vec3::new(-24.0, 0.0, 0.0),
        }
    }

    /// The frame's cloud at `pose`: the visible (front-facing) surface points in the sensor
    /// frame, with +-0.25 mm depth noise, like the other tests' `observe`.
    fn observe(scene: &[(Vec3, Vec3)], pose: &Transform, seed: u32) -> PointCloud {
        let inv = pose.inverse();
        let eye = pose.translation;
        let mut s = seed.wrapping_mul(2654435761).max(1);
        let mut noise = || {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            (s as f32 / u32::MAX as f32 - 0.5) * 0.5
        };
        let mut cloud = PointCloud::new();
        for &(p, n) in scene {
            if n.dot(eye - p) <= 0.0 {
                continue;
            }
            let q = inv.transform_point3(p);
            if q.x.abs() < 45.0 && q.z.abs() < 45.0 {
                let q = q + Vec3::new(0.0, noise(), 0.0);
                cloud.push(Point3D::new(q.to_array()).with_normal((inv.rotation * n).to_array()));
            }
        }
        cloud
    }

    /// Colour landmarks on the visible surface, projected through `cam` at `pose`, optionally
    /// shifted in image x. Their feature moved since its keyframe;
    /// [`still`] ones did not.
    fn landmarks(scene: &[(Vec3, Vec3)], pose: &Transform, cam: &ColorCamera, count: usize, shift_px: f32) -> Vec<ColourObservation> {
        let eye = pose.translation;
        let inv = pose.inverse();
        let visible: Vec<Vec3> = scene.iter().filter(|(p, n)| n.dot(eye - *p) > 0.0).map(|(p, _)| *p).collect();
        let step = (visible.len() / count).max(1);
        let mut obs = Vec::new();
        for p in visible.iter().step_by(step).take(count) {
            let c = cam.sensor_to_color(inv.transform_point3(*p));
            assert!(c.z > 1.0, "landmark behind the colour camera");
            obs.push(ColourObservation {
                ray: Vec3::ZERO,
                depth_sigma: 0.0,
                world: *p,
                norm: Vec2::new(c.x / c.z + shift_px / cam.intrinsics.fx, c.y / c.z),
                keyframe: 0,
                moved_px: 10.0, sensor: None,
            });
        }
        obs
    }

    fn still(mut obs: Vec<ColourObservation>) -> Vec<ColourObservation> {
        obs.iter_mut().for_each(|o| o.moved_px = 0.0);
        obs
    }

    /// Every match wrong in its own way (12-28 px off): no pose explains them.
    fn scattered(mut obs: Vec<ColourObservation>, cam: &ColorCamera) -> Vec<ColourObservation> {
        for (i, o) in obs.iter_mut().enumerate() {
            o.norm += Vec2::from_angle(i as f32 * 2.4) * (12.0 + (i % 5) as f32 * 4.0) / cam.intrinsics.fx;
        }
        obs
    }

    /// Error of the tracker's pose against `truth`, degrees and mm.
    fn error(tracker: &Tracker, truth: &Transform) -> (f32, f32) {
        pivot_diff(&tracker.current_pose, truth, pivot())
    }

    /// One frame with the joint fit armed.
    fn joint_step(tracker: &mut Tracker, k: u64, truth: &Transform, c: Option<ColourConstraints>) -> TrackingStatus {
        let hint = c.as_ref().and_then(|c| c.proposal).map(|pose| PoseHint { pose, kind: HintKind::Prior });
        tracker.set_frame_context(k, k * 100, true);
        tracker.set_joint_colour(true);
        tracker.set_colour_constraints(c);
        tracker.register_with(&observe(&cylinder(), truth, 40 + k as u32), None, hint)
    }

    fn constraints(cam: &ColorCamera, obs: Vec<ColourObservation>, proposal: Option<Transform>, support: usize, rms_px: f32) -> ColourConstraints {
        ColourConstraints { obs, camera: cam.clone(), proposal, moving: None, proposal_support: support, proposal_rms_px: rms_px }
    }

    /// A tracker that has seen frame 0 (the unspun cylinder) and holds its model.
    fn tracker_with_model(scene: &[(Vec3, Vec3)]) -> Tracker {
        let mut tracker = Tracker::new();
        tracker.set_frame_context(0, 0, true);
        tracker.set_joint_colour(true);
        let status = tracker.register_frame(&observe(scene, &Transform::default(), 1));
        assert_eq!(status.state, TrackingState::Tracking, "frame 0 starts the world: {status:?}");
        tracker
    }

    /// The sensor-frame pivot that lands on the cylinder axis at the spun pose.
    fn pivot() -> Vec3 {
        Vec3::new(0.0, 300.0, 0.0)
    }

    #[test]
    fn joint_fit_holds_the_spin_geometry_cannot_see() {
        let scene = cylinder();
        let cam = camera();
        let truth1 = spin(3.0);
        let mut tracker = tracker_with_model(&scene);
        // Frame 1: the object spun 3 deg; the colour estimate saw it (60 landmarks at the true
        // pose, a strong proposal).
        let obs = landmarks(&scene, &truth1, &cam, 60, 0.0);
        assert_eq!(obs.len(), 60);
        tracker.set_frame_context(1, 100, true);
        tracker.set_joint_colour(true);
        tracker.set_colour_constraints(Some(constraints(&cam, obs, Some(truth1), 60, 1.0)));
        let status = tracker.register_with(&observe(&scene, &truth1, 2), None, Some(PoseHint { pose: truth1, kind: HintKind::Prior }));
        assert_eq!(status.state, TrackingState::Tracking, "the joint fit accepts the frame: {status:?}");
        let (deg, mm) = pivot_diff(&status.current_pose, &truth1, pivot());
        assert!(deg < 0.2 && mm < 0.3, "accepted pose {deg:.3} deg / {mm:.3} mm off the truth");
        assert_eq!(tracker.last_fit().start, Some("joint"));
        assert!(tracker.last_fit().joint.is_some(), "joint diagnostics recorded");
    }

    /// A strong colour pose whose matches no fitted pose explains: dropped, nothing fused.
    #[test]
    fn refused_joint_turn_does_not_change_the_motion_history() {
        let scene = cylinder();
        let mut tracker = tracker_with_model(&scene);
        let cam = camera();
        let turn = spin(3.0);
        let obs = landmarks(&scene, &turn, &cam, 60, 0.0);
        tracker.set_frame_context(1, 100, true);
        tracker.set_colour_constraints(Some(constraints(&cam, obs, Some(turn), 60, 1.0)));
        let target = tracker.registration_model.target();
        let sensor = turn.inverse();
        let source: Vec<_> = scene.iter().map(|&(p, n)| (sensor.transform_point3(p), sensor.rotation * n)).collect();
        let fit = tracker.joint_frame(&source, &target, None).expect("supported joint fit");
        assert_eq!(tracker.last_fit().verdict, Some(JointVerdict::Decided));
        // A later registration gate refuses this otherwise supported fit.
        tracker.reject_registration(fit.0.inliers, fit.0.rmse_mm, fit.1);
        assert_eq!(tracker.joint.last.map(|(ms, _)| ms), Some(0));
    }

    #[test]
    fn a_pose_the_colour_contradicts_is_dropped() {
        let scene = cylinder();
        let cam = camera();
        let truth = spin(3.0);
        let mut tracker = tracker_with_model(&scene);
        let fused = tracker.fused_points().len();
        let c = constraints(&cam, scattered(landmarks(&scene, &truth, &cam, 60, 0.0), &cam), Some(truth), 60, 1.0);
        let status = joint_step(&mut tracker, 1, &truth, Some(c));
        assert_eq!(status.state, TrackingState::Lost, "{status:?}");
        assert_eq!(tracker.last_fit().verdict, Some(JointVerdict::Dropped));
        assert_eq!(tracker.fused_points().len(), fused, "nothing is fused at a refused pose");
    }

    /// [`Tracker::set_joint_needs_matches`]: a frame without colour matches goes to the plain
    /// fit only where its shape holds the turn. A round part stays with the joint fit.
    #[test]
    fn without_matches_only_a_shape_that_holds_leaves_the_joint_fit() {
        for (name, surface, joint) in [("round", cylinder(), true), ("shaped", super::tests::scene(), false)] {
            let mut tracker = Tracker::new();
            tracker.set_frame_context(0, 0, true);
            tracker.set_joint_colour(true);
            tracker.register_frame(&observe(&surface, &Transform::default(), 1));
            tracker.set_joint_needs_matches(true);
            tracker.set_frame_context(1, 100, true);
            let status = tracker.register_frame(&observe(&surface, &Transform::default(), 2));
            assert_eq!(tracker.last_fit().verdict.is_some(), joint, "{name}: {status:?}");
            assert!(joint || status.state == TrackingState::Tracking, "{name}: {status:?}");
        }
    }

    /// Constraints alone change nothing: only the armed joint fit reads them.
    #[test]
    fn constraints_without_the_joint_fit_change_nothing() {
        let scene = cylinder();
        let cam = camera();
        let mut plain = Tracker::new();
        let mut constrained = Tracker::new();
        for k in 0..30u64 {
            let pose = spin(k as f32 * 0.5);
            let cloud = observe(&scene, &pose, 10 + k as u32);
            let obs = landmarks(&scene, &pose, &cam, 20, 0.0);
            for t in [&mut plain, &mut constrained] {
                t.set_frame_context(k, k * 100, true);
            }
            constrained.set_colour_constraints(Some(constraints(&cam, obs, Some(pose), 20, 1.0)));
            for t in [&mut plain, &mut constrained] {
                assert_eq!(t.register_frame(&cloud).state, TrackingState::Tracking, "frame {k}");
                assert_eq!(t.last_fit().verdict, None);
            }
            assert_eq!(constrained.current_pose, plain.current_pose, "frame {k}: inert constraints changed the pose");
        }
    }

    /// Review finding 1: without a colour pose, matches on the static desk (seen at the same
    /// pixels while the object turns) must not hold the pass still.
    #[test]
    fn static_matches_without_a_colour_pose_do_not_freeze_the_pass() {
        let scene = cylinder();
        let cam = camera();
        let mut tracker = tracker_with_model(&scene);
        for k in 1..=4u64 {
            let truth = spin(k as f32);
            let c = constraints(&cam, landmarks(&scene, &truth, &cam, 60, 0.0), Some(truth), 60, 1.0);
            assert_eq!(joint_step(&mut tracker, k, &truth, Some(c)).state, TrackingState::Tracking);
        }
        let mut followed = 0;
        for k in 5..=16u64 {
            let truth = spin(k as f32);
            // 12 matches that did not move in the image since their keyframe (frame 4).
            let obs = still(landmarks(&scene, &spin(4.0), &cam, 12, 0.0));
            let status = joint_step(&mut tracker, k, &truth, Some(constraints(&cam, obs, None, 0, 2.0)));
            assert_eq!(status.keyframe, None, "frame {k}: nothing pins the spin, so nothing may be fused");
            if status.state == TrackingState::Tracking {
                followed += 1;
                let (deg, mm) = error(&tracker, &truth);
                assert!(deg < 1.0 && mm < 1.0, "frame {k}: followed {deg:.2} deg / {mm:.2} mm off");
            }
        }
        assert!((3..=6).contains(&followed), "followed {followed} frames: a short gap is bridged, a long one is lost");
    }

    /// The same matches are evidence when the object did stop: then there are as many of them as
    /// the pass usually has.
    #[test]
    fn an_object_that_stops_is_tracked_as_stopped() {
        let scene = cylinder();
        let cam = camera();
        let mut tracker = tracker_with_model(&scene);
        for k in 1..=10u64 {
            let truth = spin(k.min(4) as f32 * 3.0);
            let obs = landmarks(&scene, &truth, &cam, 40, 0.0);
            let obs = if k > 4 { still(obs) } else { obs };
            let status = joint_step(&mut tracker, k, &truth, Some(constraints(&cam, obs, Some(truth), 40, 1.0)));
            assert_eq!(status.state, TrackingState::Tracking, "frame {k}");
            assert_eq!(tracker.last_fit().verdict, Some(JointVerdict::Decided), "frame {k}");
            let (deg, mm) = error(&tracker, &truth);
            assert!(deg < 0.2 && mm < 0.3, "frame {k}: {deg:.2} deg / {mm:.2} mm off");
        }
    }

    /// Neither start wins by rule. A colour pose from 20 matches competes with the measured motion:
    /// once the colour pose is wrong (the owner's slow pass), once the motion is (his fast one: the
    /// turn is uneven). The matches decide both.
    #[test]
    fn the_evidence_chooses_between_a_weak_colour_pose_and_the_measured_motion() {
        let scene = cylinder();
        let cam = camera();
        for (name, truth_deg, colour_deg) in [("colour pose off", 16.0, 11.0), ("motion off", 9.0, 9.0)] {
            let mut tracker = tracker_with_model(&scene);
            for k in 1..=2u64 {
                let truth = spin(k as f32 * 5.0);
                let c = constraints(&cam, landmarks(&scene, &truth, &cam, 60, 0.0), Some(truth), 60, 1.0);
                joint_step(&mut tracker, k, &truth, Some(c));
            }
            let truth = spin(truth_deg);
            let c = constraints(&cam, landmarks(&scene, &truth, &cam, 20, 0.5), Some(spin(colour_deg)), 20, 2.0);
            let status = joint_step(&mut tracker, 3, &truth, Some(c));
            assert_ne!(status.state, TrackingState::Lost, "{name}");
            let (deg, mm) = error(&tracker, &truth);
            println!("{name}: {deg:.2} deg / {mm:.2} mm from start {:?}", tracker.last_fit().start);
            assert!(deg < 0.4 && mm < 0.5, "{name}: {deg:.2} deg / {mm:.2} mm off");
        }
    }

    /// Review finding 2: the frames after a dropped one are judged like it. (Before: the first
    /// was dropped, the second accepted at the same guessed pose and fused.)
    #[test]
    fn a_weak_contradicted_pose_is_never_fused_after_a_drop_either() {
        let scene = cylinder();
        let cam = camera();
        let truth = spin(3.0);
        let mut tracker = tracker_with_model(&scene);
        let fused = tracker.fused_points().len();
        for k in 1..=8u64 {
            let c = constraints(&cam, scattered(landmarks(&scene, &truth, &cam, 18, 0.0), &cam), Some(truth), 18, 1.0);
            let status = joint_step(&mut tracker, k, &truth, Some(c));
            assert_eq!(status.state, TrackingState::Lost, "frame {k}: {status:?}");
            assert_eq!(status.keyframe, None, "frame {k}");
        }
        assert_eq!(tracker.fused_points().len(), fused, "nothing is fused");
    }

    /// On a round object any few matches agree on some spin. After a loss, 9 of 45 say nothing; in a
    /// tracked pass the same 9 at the spin the motion leads to are enough. (Before the share was asked
    /// for, a held-out pass was picked up 74 degrees wrong and fused 11 frames there.)
    #[test]
    fn a_handful_of_matches_counts_only_where_the_motion_leads() {
        let scene = cylinder();
        let cam = camera();
        for lost_frames in [0, 8u64] {
            let mut tracker = tracker_with_model(&scene);
            for k in 1..=3u64 {
                let truth = spin(k as f32 * 5.0);
                let c = constraints(&cam, landmarks(&scene, &truth, &cam, 60, 0.0), Some(truth), 60, 1.0);
                assert_ne!(joint_step(&mut tracker, k, &truth, Some(c)).state, TrackingState::Lost);
            }
            for k in 4..4 + lost_frames {
                let truth = spin(k as f32 * 5.0);
                let c = constraints(&cam, scattered(landmarks(&scene, &truth, &cam, 40, 0.0), &cam), None, 0, 2.0);
                joint_step(&mut tracker, k, &truth, Some(c));
            }
            let (k, truth) = (4 + lost_frames, spin((4 + lost_frames) as f32 * 5.0));
            let agreed = if lost_frames == 0 { truth } else { spin(-40.0) };
            let mut obs = scattered(landmarks(&scene, &truth, &cam, 36, 0.0), &cam);
            obs.extend(landmarks(&scene, &agreed, &cam, 9, 0.0));
            let fused = tracker.fused_points().len();
            let status = joint_step(&mut tracker, k, &truth, Some(constraints(&cam, obs, Some(agreed), 9, 2.0)));
            if lost_frames == 0 {
                assert_eq!(tracker.last_fit().verdict, Some(JointVerdict::Decided), "{status:?}");
                let (deg, mm) = error(&tracker, &truth);
                assert!(deg < 0.3 && mm < 0.5, "{deg:.2} deg / {mm:.2} mm off");
            } else {
                assert_eq!(status.state, TrackingState::Lost, "{status:?}");
                assert_eq!(tracker.fused_points().len(), fused, "nothing is fused");
            }
        }
    }

    /// Discarding a stretch rebuilds the model: what stood still is still known from the earlier
    /// keyframes' depth images, unless nothing of the pass is left and a new world starts.
    #[test]
    fn a_rebuild_keeps_the_seen_scene_only_while_frames_are_left() {
        let scene = cylinder();
        let mut tracker = tracker_with_model(&scene);
        let first = tracker.keyframes()[0].id;
        let image = scancraft_core::DepthMap { width: 2, height: 2, data: vec![0; 4], scale_mm: 1.0, intrinsics: None };
        tracker.joint.references.push_back((Transform::default(), image));
        tracker.set_discarded(first + 1000, true);
        tracker.rebuild();
        assert_eq!(tracker.joint.references.len(), 1, "a kept frame keeps the scene");
        tracker.set_discarded(first, true);
        assert!(tracker.joint.references.is_empty(), "a new world has nothing of the old scene");
    }

    /// One picture placed after a long loss is no measure of how the platter turns: the "step"
    /// it gives spans the whole loss. It counted as known motion for three times that long and so
    /// blocked the two-picture return after the next loss.
    #[test]
    fn the_step_across_a_long_loss_does_not_block_the_next_return() {
        let scene = cylinder();
        let cam = camera();
        let mut tracker = tracker_with_model(&scene);
        tracker.set_joint_return(true);
        let lose = |tracker: &mut Tracker, frames: std::ops::Range<u64>, deg: f32| {
            for k in frames {
                let c = constraints(&cam, scattered(landmarks(&scene, &spin(deg), &cam, 40, 0.0), &cam), None, 0, 2.0);
                joint_step(tracker, k, &spin(deg), Some(c));
            }
        };
        for k in 1..=3u64 {
            let truth = spin(k as f32 * 5.0);
            let c = constraints(&cam, landmarks(&scene, &truth, &cam, 60, 0.0), Some(truth), 60, 1.0);
            joint_step(&mut tracker, k, &truth, Some(c));
        }
        // Ten seconds lost, then one picture that says enough.
        lose(&mut tracker, 4..104, 40.0);
        let c = constraints(&cam, landmarks(&scene, &spin(40.0), &cam, 60, 0.0), Some(spin(40.0)), 60, 1.0);
        joint_step(&mut tracker, 104, &spin(40.0), Some(c));
        assert_eq!(tracker.last_fit().verdict, Some(JointVerdict::Decided), "one full picture places the pass");
        // Two seconds lost, the platter turns on, and two pictures with a handful of matches agree.
        lose(&mut tracker, 105..124, 70.0);
        for k in [124u64, 125] {
            let truth = spin(70.0);
            // Enough matches to be strong, too few to be taken from one picture alone.
            let mut obs = scattered(landmarks(&scene, &truth, &cam, 50, 0.0), &cam);
            obs.extend(landmarks(&scene, &truth, &cam, 28, 0.0));
            joint_step(&mut tracker, k, &truth, Some(constraints(&cam, obs, Some(truth), 28, 2.0)));
            if k == 124 {
                assert_ne!(tracker.last_fit().verdict, Some(JointVerdict::Decided), "one picture is not enough");
            }
        }
        assert_eq!(tracker.last_fit().verdict, Some(JointVerdict::Decided), "the second agreeing picture is taken");
        let (deg, mm) = error(&tracker, &spin(70.0));
        assert!(deg < 0.3 && mm < 0.5, "{deg:.2} deg / {mm:.2} mm off");
    }

    /// Review finding 3: of two poses with the same surface fit, the one that explains more
    /// matches costs less. (Before, matches outside the gate were left out of the cost, and the
    /// few exact ones won: 0.0147 against 0.0331.)
    #[test]
    fn the_joint_cost_prefers_the_pose_that_explains_more_matches() {
        let scene = cylinder();
        let cam = camera();
        // 30 matches at the truth with 2 px of error, 8 exact ones at a pose 6 deg away.
        let mut obs = landmarks(&scene, &Transform::default(), &cam, 30, 2.0);
        obs.extend(landmarks(&scene, &spin(6.0), &cam, 8, 0.0));
        let c = constraints(&cam, obs, None, 0, 2.0);
        let [truth, other] = [0.0, 6.0].map(|deg| (c.support(&spin(deg), 4.0).0, c.cost(&spin(deg), 4.0)));
        assert!(truth.0 > 2 * other.0, "support {} against {}", truth.0, other.0);
        assert!(truth.1 < other.1, "cost {:.1} against {:.1}", truth.1, other.1);
    }
}
