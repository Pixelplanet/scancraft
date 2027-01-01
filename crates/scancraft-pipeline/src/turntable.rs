//! Turntable capture (docs/architecture/scan-sessions.md section 7).
//!
//! With the scanner fixed and the object turning, the static table and background dominate
//! geometric tracking, which then reports "no motion" and smears the object. [`TurntableFilter`]
//! wraps any [`DepthSource`]: from the first frames it fits the table / turntable plane and finds
//! the object standing on it, then passes on only the points inside a cylinder above the plane
//! (the object and anything turning with it). An object-frame crop also masks depth
//! for the visibility check and carving.

use crate::continued::{Fit, PassSurface};
use crate::{DepthSource, FrameGeometry};
use glam::{Vec2, Vec3};
use scancraft_core::{PointCloud, SensorFrame};
use scancraft_fusion::{cell_components, ransac_plane, refine_plane, CellComponents, NormalOrientation, Plane, PlaneSearch};
use std::collections::{HashMap, VecDeque};

#[derive(Debug, Clone, PartialEq)]
pub struct TurntableConfig {
    /// Frames whose points are pooled to find the plane and the object.
    pub init_frames: usize,
    /// Points closer than this to the plane belong to it and are removed.
    pub plane_margin_mm: f32,
    /// Cylinder radius around the turntable axis; `None`: estimated from the object.
    pub radius_mm: Option<f32>,
    /// Cylinder height above the plane; `None`: estimated from the object.
    pub height_mm: Option<f32>,
    /// Estimated radius = object extent around its centre * `radius_factor` + `auto_margin_mm`
    /// (the object shows other sides as it turns, and its centre is not exactly on the axis).
    pub radius_factor: f32,
    /// Added to estimated radius and height.
    pub auto_margin_mm: f32,
    /// Upper bound of the estimated radius.
    pub max_radius_mm: f32,
    /// The table normal must have at least this component along the sensor's up axis (+Z), so a
    /// wall facing the scanner is not taken for the table. Automatic crops without marker
    /// evidence require at least 0.5.
    pub min_up: f32,
    /// Tests only: take the no-support path from the first frame and never retry (whole frames
    /// are registered, platter and desk stay in depth), as on a live NoSupport pass.
    pub force_no_support: bool,
    /// Replay of a capture from before the support check: any support found is taken, also one that
    /// would cut the pass's own surface or a face of the part. Captures record the check
    /// (`support_check`).
    pub trust_any_support: bool,
}

impl Default for TurntableConfig {
    fn default() -> Self {
        Self {
            init_frames: 3,
            plane_margin_mm: 3.0,
            radius_mm: None,
            height_mm: None,
            radius_factor: 1.5,
            auto_margin_mm: 25.0,
            max_radius_mm: 250.0,
            min_up: 0.3,
            force_no_support: false,
            trust_any_support: false,
        }
    }
}

/// Whether turntable capture has established support for a crop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TurntableState {
    Pending,
    Cropped,
    NoSupport,
}

/// The capture volume, in the (static) sensor frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurntableRegion {
    /// Unit normal of the turntable plane, pointing to the object side.
    pub normal: Vec3,
    /// The plane is `normal . p = offset`.
    pub offset: f32,
    /// Where the cylinder axis meets the plane.
    pub center: Vec3,
    pub radius_mm: f32,
    pub height_mm: f32,
    /// Plane margin used by [`contains`](Self::contains).
    pub plane_margin_mm: f32,
    /// What lies below the plane and belongs to the volume all the same.
    pub base: Option<RegionBase>,
}

/// The body under a region's plane, kept when the plane is the top of a round layer that may not be
/// the turntable's disc: in one view a disc and the round foot of a part look the same. A disc too
/// many is cleaned up later, a foot cut off is lost.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RegionBase {
    /// How far the lowest support lies under the plane, mm.
    pub depth_mm: f32,
    /// Radius of the body around the region's axis, mm.
    pub radius_mm: f32,
}

impl TurntableRegion {
    /// Signed height above the plane.
    pub fn height_of(&self, p: Vec3) -> f32 {
        self.normal.dot(p) - self.offset
    }

    pub fn contains(&self, p: Vec3) -> bool {
        let h = self.height_of(p);
        if h > self.height_mm {
            return false;
        }
        let radius = match self.base {
            _ if h > self.plane_margin_mm => self.radius_mm,
            Some(base) if h > self.plane_margin_mm - base.depth_mm => base.radius_mm,
            _ => return false,
        };
        let radial = (p - self.center) - self.normal * self.normal.dot(p - self.center);
        radial.length_squared() <= radius * radius
    }

    /// Height of the lowest support the volume stands on, over the plane (0, or negative with a
    /// [`base`](Self::base)).
    fn support_height(&self) -> f32 {
        self.base.map_or(0.0, |b| -b.depth_mm)
    }
}

/// Margin between the fitted disc radius and the capture radius when the disc rim was
/// fitted: the cylinder must cover the whole disc (platter markers between a tighter
/// extent-based radius and the rim stay on the turntable), while the static wall behind
/// the disc (160 mm in the simulator, disc ~100 mm) stays outside.
pub(crate) const DISC_RADIUS_MARGIN_MM: f32 = 15.0;

/// Recovery ICP rejects a crescent of disc samples lifted by a tilted prediction.
const DISC_RIM_GUARD_HEIGHT_UNCERTAIN_MM: f32 = 20.0;
const DISC_RIM_GUARD_SLACK_MM: f32 = 2.0;
/// Extra plane margin on track-only recovery frames.
const UNCERTAIN_PLANE_MARGIN_MM: f32 = 10.0;

/// Voxel size (mm, in the capture plane) and confirmation span for radius growth: a voxel
/// just outside the current radius that is hit in the object frame, in one contiguous
/// episode, by frames at least this many frames and this many degrees of turn apart holds
/// part surface (stationary in the object frame while it is visible, a quarter turn or
/// more). Static background sweeps through the voxel: a rotating wall plane dwells in a
/// tangent voxel for up to ~40 degrees of turn (measured on the simulator: one voxel
/// spanning 40 deg / 40 frames at 1 deg/frame false-confirmed at a 40 deg threshold),
/// and revisits it half a turn later — the episode reset in `observe_growth` keeps the
/// revisit from extending the span. 60 deg stays well inside a part voxel's visible
/// episode (a surface point facing the scanner spans ~90 deg or more of turn).
const GROWTH_CELL_MM: f32 = 10.0;
const GROWTH_MIN_TURN_DEG: f32 = 60.0;
const GROWTH_MIN_FRAME_SPAN: usize = 25;
/// A voxel not hit for more than this many frames starts a new episode.
const GROWTH_EPISODE_GAP_FRAMES: usize = 3;
/// While the tracker confirms a re-location the crop stays widened by this much (the
/// re-located pose is accurate; this covers the confirming frame's own step).
pub(crate) const UNCONFIRMED_WIDEN_MM: f32 = 30.0;

/// The pose a cropping source uses for this frame while the tracker may be lost: while
/// tracking it is the tracker's prediction; while lost the tracker's prediction freezes at
/// the last accepted pose, so this dead-reckons with the last tracking step; while a
/// re-location is unconfirmed it is the re-located pose as given. Shared by
/// [`TurntableFilter`] and the dot depth (`dots.rs`), which had the same failure.
#[derive(Debug, Clone)]
pub(crate) struct DeadReckonedPose {
    current: Option<scancraft_core::Transform>,
    last_step: Option<scancraft_core::Transform>,
    prev_predicted: Option<scancraft_core::Transform>,
    step_stale: bool,
    pub(crate) lost: usize,
    pub(crate) unconfirmed: bool,
    /// Estimated displacement (mm) of the observed surface per one-frame step, from
    /// the last learned step: dead-reckoning drift over a long loss grows with it,
    /// so the late-loss crop widening uses it (a fixed scanner needs little, a
    /// moving one a lot). 0 until a step is learned.
    step_drift_mm: f32,
    /// The previous `set_predicted` call was a clean tracking frame: only then does
    /// the step to this frame span exactly one frame and may be learned. A step
    /// after a lost spell spans the spell (review L7, run 2).
    prev_clean: bool,
    /// The first prediction after recovery has no velocity. Skip its difference
    /// to the next extrapolated prediction, which includes the return of velocity.
    rebase_prediction: bool,
}

impl DeadReckonedPose {
    pub(crate) fn new() -> Self {
        Self {
            current: None,
            last_step: None,
            prev_predicted: None,
            step_stale: true,
            lost: 0,
            unconfirmed: false,
            step_drift_mm: 0.0,
            prev_clean: false,
            rebase_prediction: false,
        }
    }

    pub(crate) fn step_drift_mm(&self) -> f32 {
        self.step_drift_mm
    }

    /// The predicted pose may be materially off. Skip growth sampling or backfill.
    pub(crate) fn uncertain(&self) -> bool {
        self.lost > 0 || self.unconfirmed || self.step_stale
    }

    pub(crate) fn set_lost(&mut self, lost: usize) {
        self.lost = lost;
        if lost > 0 {
            self.invalidate_step();
        }
    }

    pub(crate) fn set_unconfirmed(&mut self, unconfirmed: bool) {
        self.unconfirmed = unconfirmed;
    }

    pub(crate) fn clear(&mut self) {
        self.current = None;
        self.prev_predicted = None;
        self.step_stale = true;
        self.prev_clean = false;
        self.rebase_prediction = false;
    }

    fn invalidate_step(&mut self) {
        self.step_stale = true;
        self.prev_clean = false;
        self.rebase_prediction = true;
    }

    pub(crate) fn current(&self) -> Option<scancraft_core::Transform> {
        self.current
    }

    /// Feeds this frame's tracker prediction (`None` while locating) and returns the pose
    /// to crop with.
    pub(crate) fn set_predicted(&mut self, pose: Option<scancraft_core::Transform>) -> Option<scancraft_core::Transform> {
        let Some(pose) = pose else {
            self.clear();
            return None;
        };
        if self.unconfirmed {
            // The tracker re-located: its predicted pose is the re-location. Use it as-is
            // (never dead-reckon across it from the pre-loss prediction).
            self.current = Some(pose);
            self.prev_predicted = Some(pose);
            self.invalidate_step();
        } else if self.lost == 0 {
            // Learn the step only when it spans exactly one frame. A step spanning a
            // delivery gap (dropped frames: the tracker was never fed, so no loss was
            // reported) or a lost spell is several frames of motion, not one step:
            // learning it would make dead reckoning overshoot by that many frames per
            // lost frame. Such a step keeps the last sane step and leaves `step_stale`
            // set until consecutive predictions use ordinary one-frame velocity again.
            // Per-frame steps in
            // turntable capture are a few degrees / a few tens of mm (the fast-sway
            // stress case peaks near 4 deg and ~25 mm a frame).
            match self.prev_predicted {
                Some(prev) if self.prev_clean => {
                    let step = crate::compose(&pose, &prev.inverse());
                    let rot = step.rotation.angle_between(glam::Quat::IDENTITY);
                    if rot.to_degrees() <= 15.0 && step.translation.length() <= 40.0 {
                        // Surface displacement for this step, for the late-loss
                        // widening: translation plus rotation about a point at the
                        // subject's distance from this pose.
                        let dist = pose.translation.length().clamp(100.0, 600.0);
                        self.step_drift_mm = step.translation.length() + rot * dist;
                        self.last_step = Some(step);
                        self.step_stale = false;
                    } else {
                        self.step_stale = true;
                    }
                }
                _ => self.step_stale = true,
            }
            self.prev_predicted = Some(pose);
            self.current = Some(pose);
            self.prev_clean = !std::mem::take(&mut self.rebase_prediction);
        } else {
            self.prev_clean = false;
            let base = self.current.unwrap_or(pose);
            self.current = Some(match self.last_step {
                Some(step) => crate::compose(&step, &base),
                None => pose,
            });
        }
        self.current
    }
}

/// One probe voxel outside the current radius: the turn/frame span of its hits in the
/// object frame and the largest radius at which it was hit.
#[derive(Debug, Clone, Copy)]
struct GrowthVoxel {
    first_turn: f32,
    last_turn: f32,
    first_frame: usize,
    last_frame: usize,
    hits: usize,
    max_radius: f32,
}

/// The marker tracker refused the region (its plane carries none of the stickers that turn), and
/// the plane is known to stand still ([`TurntableFilter::review`]): the disc is looked for again,
/// now and then, until one fits the stickers.
#[derive(Default)]
struct RegionReview {
    frames: usize,
    /// Found in this frame (its sensor frame), not judged by the markers yet. Only this frame's
    /// marker pose can judge it: it is dropped when the next frame starts.
    candidate: Option<RegionEstimate>,
}

/// The disc is looked for again in every fifth frame of a review ...
const REVIEW_EVERY_FRAMES: usize = 5;
/// ... at most this often in a pass.
const REVIEW_TRIES: usize = 12;
/// The stickers on the region's plane stand still if the object has turned this far against them,
/// degrees.
const STILL_TURN_DEG: f32 = 5.0;

struct ProbeOccupancy {
    first_frame: usize,
    last_frame: usize,
    first_turn: f32,
}

/// Low points outside the disc ([`TurntableFilter::guarded_rim`]).
fn beyond_rim(region: &TurntableRegion, disc_r: f32, q: Vec3) -> bool {
    let d = q - region.center;
    region.height_of(q) < DISC_RIM_GUARD_HEIGHT_UNCERTAIN_MM && (d - region.normal * d.dot(region.normal)).length() > disc_r + DISC_RIM_GUARD_SLACK_MM
}

#[derive(Clone, Copy)]
struct MeasuredDisc {
    plane: Plane,
    center: Vec3,
    radius_mm: f32,
}

impl MeasuredDisc {
    fn contains(self, point: Vec3) -> bool {
        self.plane.abs_distance(point) <= 1.5
            && point.distance_squared(self.center) <= (self.radius_mm + 1.5).powi(2)
    }
}

/// Depth source wrapper for turntable capture (see the module docs).
pub struct TurntableFilter {
    inner: Box<dyn DepthSource>,
    config: TurntableConfig,
    region: Option<TurntableRegion>,
    // Keep the region used for marker classification stable when correcting the fusion crop.
    defer_lines: bool,
    line_region: Option<TurntableRegion>,
    platter: Vec<Vec3>,
    // Initial cylinder frame <- marker world. A seeded pass need not start at identity.
    line_anchor: Option<scancraft_core::Transform>,
    // Last fixed crop <- table. During a marker gap keep the platter angle
    // and still compensate sensor motion measured from the table stickers.
    crop_from_table: Option<scancraft_core::Transform>,
    pool: Vec<Vec3>,
    /// The same frames sampled more densely, for the rim of the disc only.
    rim_pool: Vec<Vec3>,
    /// Set while the markers contradict the region ([`DepthSource::review_region`]).
    review: Option<RegionReview>,
    /// Regions looked for by reviews so far in the pass.
    review_tries: usize,
    pooled_frames: usize,
    /// Feature/Color passes need a visible support surface before discarding points.
    require_support: bool,
    /// Only Hybrid with the normal near range has been validated for
    /// separating a distant layer without a visible support plane. The enabled
    /// choice lasts for the pass; `split_distant_layer` is the pending one-shot
    /// attempt consumed by `registration_view`.
    split_distant_layer_enabled: bool,
    split_distant_layer: bool,
    registration_limit_mm: Option<f32>,
    registration_subsets: usize,
    uncropped: bool,
    retry_frames: usize,
    retry_start_rotation: Option<glam::Quat>,
    retry_stopped: bool,
    uncropped_distances_mm: Option<Vec<f32>>,
    /// Held scanner: sensor_then <- sensor_now since the region was found
    /// ([`DepthSource::set_sensor_motion`]); `None`: not measured (no table markers).
    motion: Option<scancraft_core::Transform>,
    /// The capture volume in the tracker (object) frame, anchored when the region was found:
    /// points are tested there with this frame's predicted pose, so the volume stays on the
    /// turntable when the scanner moves without table markers. `None` if the region was found
    /// while the tracker was locating (its poses were not in the object frame then): the
    /// sensor-motion crop above is the fallback, as before.
    object_region: Option<TurntableRegion>,
    /// This frame's pose to crop with (world <- sensor), dead-reckoned while lost and the
    /// re-located pose while unconfirmed ([`DeadReckonedPose`]); fed before every frame
    /// ([`DepthSource::set_predicted_pose`], [`DepthSource::set_tracker_lost`],
    /// [`DepthSource::set_tracker_unconfirmed`]). The crop widens while lost (never
    /// dropped: see the staged widening in `widened`), so re-location keeps seeing an object-dominated
    /// frame.
    reckon: DeadReckonedPose,
    /// Per-frame displacement (mm) of `object_region` in the sensor frame while tracking cleanly:
    /// pure turntable spin about the platter axis moves the cylinder by ~0 mm, whereas scanner
    /// motion (sway, elevation, distance change) moves it directly. Used for late-loss widening.
    volume_drift_mm: f32,
    /// Pre-merge laser floor for the radius (extent x factor + margin, from
    /// [`estimate_region_detailed`]): `line_volume` never goes below it (see there).
    radius_floor_mm: Option<f32>,
    /// Fitted disc radius when the rim fit succeeded (`None` for preset regions): the rim
    /// guard in `keeps` rejects static side/table points beyond it at low heights.
    disc_radius_mm: Option<f32>,
    measured_disc: Option<MeasuredDisc>,
    /// Tight disc-centred radius for the object-frame crop (see
    /// `RegionEstimate::tight_radius_mm`); the sensor-frame `region` keeps the
    /// floored radius for the Marker zone/crop.
    tight_radius_mm: Option<f32>,
    /// A continued pass raised the ceiling of its platter volume because this session had
    /// measured none: the pass's own height, which stands for the part's size where one is
    /// needed. `None` while `region` carries a measured height.
    unmeasured_ceiling: Option<f32>,
    /// Object-frame voxels just outside the current radius, for radius growth (see
    /// [`observe_growth`](Self::observe_growth)).
    growth: HashMap<[i32; 3], GrowthVoxel>,
    /// Continuous occupancy in the sensor frame, for rejecting stationary probe points.
    stationary_probe: HashMap<[i32; 3], ProbeOccupancy>,
    /// Frames fed to the growth observation since the region was found.
    growth_frame: usize,
    /// Cumulative signed rotation of the predicted pose about the capture axis (degrees of
    /// turn), for the growth confirmation span.
    turn_deg: f32,
    /// Previous predicted pose given while tracking (the turn step's other end).
    turn_prev: Option<scancraft_core::Transform>,
    /// Last timestamp fed to `process`, the running frame period, and whether this
    /// frame follows a delivery gap: the predicted pose then lags the truth by the
    /// gap's motion, however clean the predicted-to-predicted step looks. Read from
    /// timestamps, not frame indices (review M3, run 2): the driver numbers packets,
    /// and dropped duplicates/pairing skips jump the index with no lost time.
    last_ts_ms: Option<u64>,
    recent_intervals: VecDeque<u64>,
    /// Suspected longer cadence and whether one short interval may still follow it.
    long_interval: Option<(u64, bool)>,
    gap_uncertain: bool,
    /// Confirmed radius through which a keyframe can collect held probe points.
    backfill_radius_mm: Option<f32>,
    /// Object-frame probe points, grouped by the frame that observed them.
    pending_probe: VecDeque<Vec<scancraft_core::Point3D>>,
    /// Region found while no predicted pose was trusted (locating): anchor it in the
    /// tracker frame at the first predicted pose after the lock (the sensor-then frame the
    /// region stands in is then the pose at the lock, as the sensor-motion fallback already
    /// assumes the scanner stood still between finding and locking).
    pending_anchor: bool,
    /// Continue Pass: the pass's own platter region in the pass's (tracker's) frame, known from
    /// the pass or measured from its stored views. Adopted once a place is found (if it matches
    /// the scene or was what placed the frame) and projected into the sensor frame as a second
    /// candidate while locating.
    pass_region: Option<TurntableRegion>,
    /// `pass_region` was handed over with the pass, not measured from its stored views.
    pass_region_known: bool,
    /// `pass_region` in the sensor frame (same camera-to-platter geometry as the pass's views),
    /// tried as a second candidate while locating when the session's own detection differs.
    pass_sensor_region: Option<TurntableRegion>,
    /// While locating with a second candidate: cut this frame with `pass_sensor_region` instead
    /// of the session's own detection `self.region`.
    using_pass_candidate: bool,
    /// Locating frames run on the current candidate without locking.
    candidate_frames: usize,
    /// Small sample of the last raw (uncropped) frame while locating, to check whether the
    /// pass's platter is still present at the locked pose vs really changed.
    last_frame_sample: Vec<Vec3>,
    /// The still-background notice ([`crate::PipelineOptions::still_background`]): the last
    /// frame's depth image before this filter masks it, kept when asked.
    keep_uncropped_depth: bool,
    uncropped_depth: Option<scancraft_core::DepthMap>,
    /// Continue Pass: what a support found in this session is checked against. `None` in a first
    /// session.
    pass_surface: Option<PassSurface>,
    /// The session has not found its place in the pass yet.
    locating: bool,
    /// `region` was found while locating and has not been checked against the pass.
    candidate: bool,
    /// A support found while locating that does not fit the pass's views: a face of the part, or
    /// the platter seen by a scanner that was moved. It cuts only in its turn, between whole
    /// frames, and is judged at the lock in the pass's frame. One that is likely the turntable
    /// ([`Fit::Likely`]) has the first turn.
    doubtful: Option<RegionEstimate>,
    /// While locating: cut this frame with `doubtful`.
    using_doubtful: bool,
}

fn with_radius(mut region: TurntableRegion, radius_mm: Option<f32>) -> TurntableRegion {
    if let Some(radius) = radius_mm {
        region.radius_mm = radius;
    }
    region
}

/// Distance of `p` from the axis of the region's cylinder.
fn in_plane_distance(region: &TurntableRegion, p: Vec3) -> f32 {
    let d = p - region.center;
    (d - region.normal * d.dot(region.normal)).length()
}

fn probe_radius(region: TurntableRegion, point: &scancraft_core::Point3D) -> f32 {
    in_plane_distance(&region, Vec3::from(point.position))
}

/// About `count` points of a frame, evenly picked.
fn samples(cloud: &PointCloud, count: usize) -> impl Iterator<Item = Vec3> + '_ {
    cloud.points.iter().step_by((cloud.len() / count).max(1)).map(|p| Vec3::from(p.position))
}

impl TurntableFilter {
    pub fn new(inner: Box<dyn DepthSource>, config: TurntableConfig) -> Self {
        Self {
            inner,
            config,
            region: None,
            defer_lines: false,
            line_region: None,
            platter: Vec::new(),
            line_anchor: None,
            crop_from_table: None,
            pool: Vec::new(),
            rim_pool: Vec::new(),
            review: None,
            review_tries: 0,
            pooled_frames: 0,
            require_support: false,
            split_distant_layer_enabled: false,
            split_distant_layer: false,
            registration_limit_mm: None,
            registration_subsets: 0,
            uncropped: false,
            retry_frames: 0,
            retry_start_rotation: None,
            retry_stopped: false,
            uncropped_distances_mm: None,
            motion: None,
            object_region: None,
            reckon: DeadReckonedPose::new(),
            volume_drift_mm: 0.0,
            radius_floor_mm: None,
            disc_radius_mm: None,
            measured_disc: None,
            tight_radius_mm: None,
            unmeasured_ceiling: None,
            growth: HashMap::new(),
            stationary_probe: HashMap::new(),
            growth_frame: 0,
            turn_deg: 0.0,
            turn_prev: None,
            last_ts_ms: None,
            recent_intervals: VecDeque::new(),
            long_interval: None,
            gap_uncertain: false,
            backfill_radius_mm: None,
            pending_probe: VecDeque::new(),
            pending_anchor: false,
            pass_region: None,
            pass_region_known: false,
            pass_sensor_region: None,
            using_pass_candidate: false,
            candidate_frames: 0,
            last_frame_sample: Vec::new(),
            keep_uncropped_depth: false,
            uncropped_depth: None,
            pass_surface: None,
            locating: false,
            candidate: false,
            doubtful: None,
            using_doubtful: false,
        }
    }

    /// Continue Pass: supplies the pass's own platter region in the pass's (tracker's) frame.
    pub fn set_pass_region(&mut self, region: TurntableRegion) {
        self.pass_region = Some(region);
        self.pass_region_known = true;
    }

    /// Feature / Color tracking: the region must keep visible support (the static surround) in
    /// view, so the filter does not follow the object off the table. Public so a test can build
    /// the same filter around a stand-in depth source as [`crate::pipeline_with`] builds around
    /// the real one.
    pub fn require_visible_support(mut self) -> Self {
        self.require_support = true;
        self
    }

    pub(crate) fn hybrid_background(&mut self, near_mm: f32) {
        // A tightened near window may remove most of the rotating part
        // before we even see it. Splitting on the remainder is unstable.
        let enabled = near_mm <= 200.0;
        self.split_distant_layer_enabled = enabled;
        self.split_distant_layer = enabled;
    }

    pub fn defer_lines(&mut self) {
        self.defer_lines = true;
    }

    fn line_volume(&self, initial: TurntableRegion, fixed: bool) -> TurntableRegion {
        // Fixed frames: whenever a table correction exists, its base (the table
        // stickers' plane) wins. Markers on the estimated plane must not veto it:
        // they may sit on a broad horizontal face of the part that the stripes took
        // for the support, and keeping that base would cut the part body below the
        // face for the whole pass. On a real raised platter the lower base only
        // admits the rotationally symmetric housing.
        // Unplaced frames feed ICP (`lib.rs`: "ICP may recover a weak pose from the
        // part, never from the uncropped scene"), so they keep the old veto: there
        // the confirmed estimated plane wins and the lowered base (and a tilted
        // correction's max radius/height) stays out, else static points above the
        // rim can win ICP with "no turn" on a symmetric pedestal/housing.
        let on_top = self.platter.iter().filter(|p| initial.height_of(**p).abs() <= 1.).count();
        let confirmed = on_top >= 3 && on_top * 2 >= self.platter.len();
        let correction = if fixed { self.line_region } else { self.line_region.filter(|_| !confirmed) };
        let mut region = correction.unwrap_or(initial);
        // Map positions live in the object frame. Anchor them once in the
        // cylinder frame even when the first successful relocalisation was late.
        // Re-centre only on evidence that surrounds the centre: the circle fit of a
        // rim, or a centroid whose markers cover at least 240 degrees around it
        // (4 evenly spaced markers give ~270 degrees; jitter must not dip a
        // legitimate surround set just under the bar). A one-sided set would
        // shift the crop towards the scanner and cut the far side.
        if let Some(rim) = self.rim_limit(region) {
            region.center = rim.center - region.normal * region.height_of(rim.center);
        } else if let Some(mean) = self.platter_center(region) {
            let candidate = mean - region.normal * region.height_of(mean);
            if angular_coverage_deg(&self.platter, candidate, region.normal, region.radius_mm + self.config.auto_margin_mm) >= 240. - 0.01 {
                region.center = candidate;
            }
        }
        // A handful of stripes only samples the near side. Allow the same margin
        // on the unseen side, and do not infer a ceiling from a partial sweep.
        // The radius never drops below the pre-merge floor for this pass
        // (`radius_floor_mm`: extent x factor + margin, the generous estimate the
        // laser volumes were widened on in R1-R5): the tight disc-centred radius
        // estimated from the first frames must not shrink what fixed laser frames keep.
        if self.config.radius_mm.is_none() {
            let floor = self.radius_floor_mm.unwrap_or(0.0);
            region.radius_mm = (region.radius_mm.max(floor) + self.config.auto_margin_mm).min(self.config.max_radius_mm);
        }
        // Fixed frames always get the raised ceiling (unless the user set a height):
        // the estimated height comes from a few frames of sparse stripes and misses
        // tall thin features. Non-fixed frames keep the estimated height (plus the
        // gap when the base was lowered, already in the correction).
        if fixed && self.config.height_mm.is_none() {
            region.height_mm = region.height_mm.max(self.config.max_radius_mm);
        }
        region
    }

    fn platter_center(&self, region: TurntableRegion) -> Option<Vec3> {
        let count = self.platter.len();
        if count < 3 {
            return None;
        }
        let mean = self.platter.iter().copied().sum::<Vec3>() / count as f32;
        // A seed can include a remote group from the background. Restrict
        // the centre vote, never the map, when a strict majority is separated
        // from the rest by more than a complete crop diameter in the plane.
        let diameter = 2. * (region.radius_mm + self.config.auto_margin_mm);
        let flat = |d: Vec3| d - region.normal * d.dot(region.normal);
        if self.platter.iter().all(|p| flat(*p - mean).length() <= diameter) {
            return Some(mean);
        }
        let mut sum = Vec3::ZERO;
        let mut votes = 0;
        for &p in &self.platter {
            if self.platter.iter().filter(|q| flat(**q - p).length() <= diameter).count() > count / 2 {
                sum += p;
                votes += 1;
            }
        }
        Some(if votes >= 3 && votes > count / 2 { sum / votes as f32 } else { mean })
    }

    /// A tilted stripe fit tells us nothing about radius. When turning stickers
    /// form a rim, reject scenery beyond that rim independently of the depth
    /// cylinder. A partial arc biases the centroid, so fit its circle in-plane.
    fn rim_limit(&self, region: TurntableRegion) -> Option<TurntableRegion> {
        if self.config.radius_mm.is_some() || self.platter.len() < 6 {
            return None;
        }
        let n = region.normal;
        let u = n.any_orthonormal_vector();
        let v = n.cross(u);
        let h = region.height_of(self.platter[0]);
        let mut lhs = glam::Mat3::ZERO;
        let mut rhs = Vec3::ZERO;
        for &p in &self.platter {
            if (region.height_of(p) - h).abs() > 2. {
                return None;
            }
            let d = p - region.center;
            let row = Vec3::new(d.dot(u), d.dot(v), 1.);
            lhs += glam::Mat3::from_cols(row * row.x, row * row.y, row);
            rhs += row * row.truncate().length_squared();
        }
        if lhs.determinant().abs() < 1e-5 {
            return None;
        }
        let fit = lhs.inverse() * rhs;
        let center = region.center + (u * fit.x + v * fit.y) * 0.5;
        let radius = (fit.z + fit.truncate().length_squared() * 0.25).sqrt();
        // Reject narrow arcs and layouts inconsistent with a rim.
        if !radius.is_finite() || center.distance(region.center) > 0.8 * radius
            || self.platter.iter().any(|p| ((p - center - n * h).length() - radius).abs() > 0.17 * radius) {
            return None;
        }
        Some(TurntableRegion { center, radius_mm: radius + 30., ..region })
    }

    /// Is the fitted sticker ring credibly the platter top, so a rim limit may cut
    /// below it at all? Only with a table correction in hand, and only when the ring
    /// sits at (within 5 mm of) the height the correction lowered from — the
    /// estimated support plane above the corrected base. A ring of stickers on a
    /// part face well above that support (or with no correction at all) is not a
    /// rim: cutting everything at/below it beyond ring+30 mm would remove the part
    /// body under the face for the whole pass. Without a trusted rim the fixed
    /// crop falls back to the region radius alone (keep-more policy).
    fn rim_is_platter_top(&self, region: TurntableRegion) -> bool {
        let (Some(first), Some(initial)) = (self.platter.first(), self.region) else { return false };
        if self.line_region.is_none() {
            return false;
        }
        let gap = region.height_of(initial.center).max(0.);
        let ring_h = region.height_of(*first);
        (-5. ..= gap + 5.).contains(&ring_h)
    }

    fn cropped(&self, cloud: &PointCloud, region: TurntableRegion, to_crop: scancraft_core::Transform, fixed: bool) -> PointCloud {
        let rim = self.rim_limit(region);
        // Fixed frames: the rim limit only cuts where the static housing and table
        // lie — at or below a trusted platter top + 5 mm (see `rim_is_platter_top`).
        // Above that the region radius alone applies, so a part longer than the
        // platter keeps its ends in every frame.
        // Unplaced frames feed ICP, so they keep the full rim at every height (the
        // pre-R1 behaviour): static points above the rim must not reach ICP.
        let rim_top = rim.and_then(|_| self.platter.first().map(|p| region.height_of(*p) + 5.));
        let rim_trusted = fixed && self.rim_is_platter_top(region);
        PointCloud::from_points(cloud.points.iter().copied().filter(|p| {
            let q = to_crop.transform_point3(Vec3::from(p.position));
            if !region.contains(q) {
                return false;
            }
            match rim {
                Some(r) if !fixed => r.contains(q),
                Some(r) if rim_trusted => region.height_of(q) > rim_top.unwrap_or(f32::MAX) || r.contains(q),
                _ => true,
            }
        }).collect())
    }

    /// Uses a known capture volume instead of estimating one (e.g. adjusted by the user).
    pub fn with_region(mut self, region: TurntableRegion) -> Self {
        self.region = Some(region);
        // No tracker pose is known for a preset region: it stands in the sensor frame it was
        // given in, which callers that crop with a pose of their own keep using.
        self.object_region = None;
        self.pending_anchor = false;
        self
    }

    /// The capture volume, once estimated.
    pub fn region(&self) -> Option<&TurntableRegion> {
        self.region.as_ref()
    }

    /// `region` (sensor frame) anchored in the tracker frame at `pose`, with the
    /// tight disc-centred radius for the object-frame crop when one was estimated
    /// (the sensor-frame region keeps the floored radius, see `tight_radius_mm`).
    fn anchor_object_region(&self, region: TurntableRegion, pose: &scancraft_core::Transform) -> TurntableRegion {
        with_radius(region_in_frame(region, pose), self.tight_radius_mm)
    }

    /// [`anchor_object_region`](Self::anchor_object_region) of a region not taken yet.
    fn anchor_object_region_of(&self, found: &RegionEstimate, pose: &scancraft_core::Transform) -> TurntableRegion {
        with_radius(region_in_frame(found.region, pose), found.tight_radius_mm)
    }

    /// The object-frame volume, widened while the tracker is lost: the predicted pose (even
    /// dead-reckoned) drifts from the truth the longer the loss lasts.
    fn effective_object_region(&self) -> Option<TurntableRegion> {
        self.object_region.map(|r| self.widened(r))
    }

    fn widened(&self, mut region: TurntableRegion) -> TurntableRegion {
        // Staged by lost duration, because recovery has two regimes:
        // - early: completeness — widen so the accepted-pose guess still sees the whole
        //   object despite prediction error (the guess alignment's inlier ratio needs
        //   the full object in the source; widening more than that only dilutes it).
        // - late (>= 30 lost): purity — tighten back to a modest widening so the source
        //   stays object-dominated for re-location (its seeds match the source centroid,
        //   and its acceptance ratio is over the source surfels: a wide crop admitting
        //   the wall makes both unreachable). Dead reckoning drift in turntable capture
        //   is bounded by the sway amplitude, so the object is still largely inside.
        // - unconfirmed: the re-located pose is accurate; a modest widening covers the
        //   confirming frame's own step, and the crop is never dropped (see
        //   the staged widening), so the frame that may fuse is always cropped.
        let w = if self.reckon.unconfirmed {
            UNCONFIRMED_WIDEN_MM
        } else if self.reckon.lost >= 30 {
            // Late: purity for a turntable-only loss (+30 mm was measured to keep
            // re-location's gates reachable), but dead-reckoning drift with a
            // moving scanner grows with the reckoned step and the loss length —
            // widen by half the drift accumulated past 30 lost frames (capped),
            // so the crop cannot miss the object entirely (review M4, run 2).
            let drift = self.volume_drift_mm * (self.reckon.lost - 30) as f32 * 0.15;
            30.0 + drift.min(120.0)
        } else if self.reckon.lost > 0 {
            (self.reckon.lost as f32 * 10.0).min(60.0)
        } else {
            0.0
        };
        region.radius_mm += w;
        region.height_mm += w;
        // A tilted prediction can admit enough disc top to defeat recovery.
        // Tighten the plane margin only on frames withheld from fusion.
        if self.turntable_recovery_only() {
            region.plane_margin_mm += UNCERTAIN_PLANE_MARGIN_MM;
            region.base = None;
        }
        region
    }

    /// Keep a tilted prediction from feeding the static rim into recovery ICP.
    /// The guard also removes low overhangs, so guarded frames never fuse.
    /// `None`: this frame needs no guard, else the disc's radius for [`beyond_rim`].
    fn guarded_rim(&self) -> Option<f32> {
        self.disc_radius_mm.filter(|_| self.turntable_recovery_only())
    }

    fn keeps(&self, region: &TurntableRegion, p: Vec3) -> bool {
        self.kept(region)(p)
    }

    /// Which points of this frame the volume keeps.
    fn kept(&self, region: &TurntableRegion) -> impl Fn(Vec3) -> bool + Send + Sync + 'static {
        let (volume, place) = self.volume_now(region);
        let rim = self.guarded_rim();
        move |p| {
            let q = place.transform_point3(p);
            volume.contains(q) && !rim.is_some_and(|r| beyond_rim(&volume, r, q))
        }
    }

    /// The volume that cuts this frame's points, and the transform that takes them into its frame.
    fn volume_now(&self, region: &TurntableRegion) -> (TurntableRegion, scancraft_core::Transform) {
        // Measured table-marker motion first: it is this pass's own measurement of a held
        // scanner (the sensor-motion crop marker passes always had), not a one-frame
        // constant-velocity guess, and it is in the sensor frame these points are in — the
        // object-frame test below would misplace a depth image of a different frame (deferred
        // placement) or a marker-gap frame. The object frame is for the passes with no such
        // measurement (Feature, Color tracking).
        if let Some(m) = self.motion {
            return (self.widened(*region), m);
        }
        // Object frame: the volume is fixed in the tracker frame, this frame's points reach
        // it through the predicted pose (the guess registration starts from, dead-reckoned
        // while lost). The volume is generous (radius/height margins), and the turntable axis
        // does not move in the object frame, so a one-step prediction error costs a few mm
        // of margin, not the part. Never for deferred line crops (`defer_lines`): those are
        // cut by `crop_lines` at the marker pose of their own frame.
        if !self.defer_lines {
            if let (Some(obj), Some(pred)) = (self.effective_object_region(), self.reckon.current()) {
                return (obj, pred);
            }
        }
        (self.widened(*region), scancraft_core::Transform::default())
    }

    /// The volume in the object frame plus this frame's predicted pose, for pose estimators
    /// that must keep their features on the object (colour, dots).
    fn object_volume(&self) -> Option<(TurntableRegion, scancraft_core::Transform)> {
        // Not for pose-led (laser) sources: their points are cut at their own frame's
        // marker pose (`crop_lines`), and a colour estimator of such a pass (Cross Lines +
        // Color) gets its volume in the dot pair's frame through `DotsPose` instead. And
        // not while table-marker motion is measured: `keeps` then crops by that motion in
        // the sensor frame, and the depth image must use the same decision — masking it
        // with the object-frame volume at the predicted pose (a one-step guess, of a
        // possibly different frame under deferred placement) zeroes edge pixels the cloud
        // keeps (M1).
        if self.defer_lines || self.inner.pose_led() || self.motion.is_some() {
            return None;
        }
        Some((self.effective_object_region()?, self.reckon.current()?))
    }
}

impl DepthSource for TurntableFilter {
    fn name(&self) -> &'static str {
        "turntable"
    }

    fn sensor_static(&self) -> bool {
        true
    }

    fn force_turntable_no_support(&mut self, hybrid_split_near_mm: Option<f32>) {
        self.config.force_no_support = true;
        if let Some(near) = hybrid_split_near_mm {
            self.hybrid_background(near);
        }
    }

    fn registration_subsets(&self) -> usize { self.registration_subsets }

    fn registration_view(&mut self, g: &mut FrameGeometry) -> Option<PointCloud> {
        if !self.uncropped || self.region.is_some() {
            return None;
        }
        // Choose once on the first usable unsupported view. Do not switch
        // layers as their relative sample counts change during rotation.
        if self.split_distant_layer && g.cloud.len() >= 1000 {
            self.split_distant_layer = false;
            self.registration_limit_mm = registration_limit(&g.cloud);
        }
        let limit = self.registration_limit_mm?;
        let points: Vec<_> = g.cloud.points.iter().filter(|p| p.position[1] < limit).copied().collect();
        if points.len() == g.cloud.len() { return None; }
        self.registration_subsets += 1;
        let full = std::mem::replace(&mut g.cloud, PointCloud::from_points(points));
        if let Some(d) = &mut g.depth {
            for pixel in &mut d.data {
                if *pixel as f32 * d.scale_mm >= limit { *pixel = 0; }
            }
            g.depth_cropped = true;
        }
        Some(full)
    }

    fn turntable_state(&self) -> Option<TurntableState> {
        Some(if self.region.is_some() {
            TurntableState::Cropped
        } else if self.uncropped {
            TurntableState::NoSupport
        } else {
            TurntableState::Pending
        })
    }

    fn sample_uncropped_distances(&mut self) {
        self.uncropped_distances_mm = Some(Vec::new());
    }

    fn take_uncropped_distances(&mut self) -> Option<Vec<f32>> {
        self.uncropped_distances_mm.as_mut().map(std::mem::take)
    }

    fn keep_uncropped_depth(&mut self, keep: bool) {
        self.keep_uncropped_depth = keep;
    }

    fn uncropped_depth(&self) -> Option<&scancraft_core::DepthMap> {
        self.uncropped_depth.as_ref()
    }

    fn restart_region_search(&mut self) {
        // The region was found around the wrong scene (the still background while the part stood
        // outside the depth range); search it anew from the next frames. The Continue Pass
        // candidates and the marker state are left alone.
        self.region = None;
        self.object_region = None;
        self.pool.clear();
        self.rim_pool.clear();
        self.pooled_frames = 0;
        self.uncropped = false;
        // The abandoned scene's registration boundary must not cut the next
        // part. Re-arm the pass's Hybrid split even when the previous armed
        // view found no boundary and returned None.
        self.registration_limit_mm = None;
        self.split_distant_layer = self.split_distant_layer_enabled;
        self.retry_frames = 0;
        self.retry_start_rotation = None;
        self.retry_stopped = false;
        self.radius_floor_mm = None;
        self.disc_radius_mm = None;
        self.tight_radius_mm = None;
        self.unmeasured_ceiling = None;
        self.measured_disc = None;
        self.growth.clear();
        self.stationary_probe.clear();
        self.growth_frame = 0;
        self.turn_deg = 0.0;
        self.turn_prev = None;
        self.backfill_radius_mm = None;
        self.pending_probe.clear();
        self.pending_anchor = false;
        self.volume_drift_mm = 0.0;
        // A new world frame: the pass it was checked against has ended.
        self.pass_surface = None;
        self.locating = false;
        self.candidate = false;
        self.doubtful = None;
        self.using_doubtful = false;
    }

    fn set_sensor_motion(&mut self, motion: Option<scancraft_core::Transform>) {
        self.motion = motion;
    }

    fn set_tracker_lost(&mut self, lost_frames: usize) {
        self.reckon.set_lost(lost_frames);
    }

    fn set_tracker_unconfirmed(&mut self, unconfirmed: bool) {
        self.reckon.set_unconfirmed(unconfirmed);
    }

    fn set_predicted_pose(&mut self, pose: Option<scancraft_core::Transform>) {
        let Some(pose) = pose else {
            // Locating (or a fresh tracker): a pose anchored in the previous tracker frame
            // must not be applied in another one. Re-anchor after the lock instead.
            self.reckon.clear();
            self.volume_drift_mm = 0.0;
            self.turn_prev = None;
            self.growth.clear();
            self.stationary_probe.clear();
            self.pending_probe.clear();
            self.backfill_radius_mm = None;
            self.object_region = None;
            self.pending_anchor = self.region.is_some();
            return;
        };
        if self.require_support && self.region.is_none() && self.reckon.lost == 0 && !self.reckon.unconfirmed {
            let start = *self.retry_start_rotation.get_or_insert(pose.rotation);
            self.retry_stopped |= start.angle_between(pose.rotation).to_degrees() >= 30.0;
        }
        // Cumulative turn about the capture axis (for radius growth), from clean tracking
        // steps only; a jump (loss, re-location, reset) re-syncs without accumulating.
        if self.reckon.lost == 0 && !self.reckon.unconfirmed {
            if let Some(prev) = self.turn_prev {
                if !self.reckon.step_stale {
                    let normal = self.object_region.map(|r| r.normal)
                        .or_else(|| self.region.map(|r| (pose.rotation * r.normal).normalize()))
                        .unwrap_or(Vec3::Z);
                    let step = crate::compose(&pose, &prev.inverse());
                    // Canonicalise the quaternion sign first: q and -q are the same
                    // rotation, but to_axis_angle reads w<0 as a ~360-degree turn, which
                    // would inflate the accumulated turn by a full turn in one step.
                    let q = if step.rotation.w < 0.0 { -step.rotation } else { step.rotation };
                    let (axis, angle) = q.to_axis_angle();
                    self.turn_deg += axis.dot(normal) * angle.to_degrees();
                }
            }
        }
        let prev_pose = self.turn_prev;
        self.turn_prev = Some(pose);
        self.reckon.set_predicted(Some(pose));
        if let (Some(prev), Some(obj)) = (prev_pose, self.object_region) {
            if self.reckon.lost == 0 && !self.reckon.unconfirmed && !self.reckon.step_stale {
                let a = region_in_frame(obj, &prev.inverse());
                let b = region_in_frame(obj, &pose.inverse());
                let tilt = a.normal.angle_between(b.normal);
                let height = self.unmeasured_ceiling.unwrap_or(obj.height_mm);
                let extent = obj.radius_mm.max(height).max(50.0);
                self.volume_drift_mm = a.center.distance(b.center) + tilt * extent;
            }
        }
        if self.reckon.lost == 0 && self.pending_anchor {
            self.anchor_after_locate(pose);
        }
        self.locating = false;
    }

    fn turntable_object_volume(&self) -> Option<(TurntableRegion, scancraft_core::Transform)> {
        self.object_volume()
    }

    fn turntable_object_region(&self) -> Option<TurntableRegion> {
        self.object_region
    }

    fn prepare_locating(&mut self, tracker: &scancraft_slam::Tracker) {
        if self.defer_lines || self.inner.pose_led() {
            return;
        }
        if self.pass_region.is_none() {
            self.pass_region = infer_pass_region(tracker, &self.config);
        }
        self.pass_sensor_region = self.pass_region.and_then(|r| sensor_region_from_pass(r, tracker));
        self.pass_surface = if self.config.trust_any_support { None } else { PassSurface::new(tracker, self.pass_region.map(|r| r.normal)) };
        self.locating = true;
        self.doubtful = None;
        self.using_doubtful = false;
        self.using_pass_candidate = false;
        self.candidate_frames = 0;
        self.last_frame_sample.clear();
    }

    fn note_locating_frame(&mut self, has_candidate: bool, sweep_frames: usize) {
        let doubtful = self.region.is_none() && self.doubtful.is_some();
        if self.object_region.is_some() || !(doubtful || self.has_distinct_pass_candidate()) {
            self.using_pass_candidate = false;
            self.using_doubtful = false;
            self.candidate_frames = 0;
            return;
        }
        self.candidate_frames += 1;
        let limit = if has_candidate {
            // Long enough to become sure of the candidate (up to five frames in a row) with this cut.
            sweep_frames.max(1).saturating_mul(2).saturating_add(7)
        } else {
            sweep_frames.max(1)
        };
        if self.candidate_frames >= limit {
            // Own detection or whole frames, then the doubtful support, then the pass's platter.
            if self.using_pass_candidate {
                self.using_pass_candidate = false;
            } else if doubtful && !self.using_doubtful {
                self.using_doubtful = true;
            } else {
                self.using_doubtful = false;
                self.using_pass_candidate = self.has_distinct_pass_candidate();
            }
            self.candidate_frames = 0;
        }
    }

    fn note_located(&mut self, pose: scancraft_core::Transform) {
        self.anchor_after_locate(pose);
    }

    fn turntable_recovery_only(&self) -> bool {
        self.region.is_some()
            && self.object_region.is_some()
            && !self.defer_lines
            && !self.inner.pose_led()
            && self.motion.is_none()
            && (self.gap_uncertain || self.reckon.lost > 0 || self.reckon.unconfirmed)
    }

    fn append_turntable_backfill(&self, cloud: &mut PointCloud) {
        if self.reckon.uncertain() || self.motion.is_some() {
            return;
        }
        let (Some(radius), Some(obj), Some(region), Some(pred)) =
            (self.backfill_radius_mm, self.object_region, self.region, self.reckon.current())
        else { return };
        let inv = pred.inverse();
        for points in &self.pending_probe {
            for p in points.iter().filter(|p| probe_radius(obj, p) <= radius) {
                let mut back = *p;
                let sensor = inv.transform_point3(Vec3::from(p.position));
                if !self.keeps(&region, sensor) || self.measured_disc.is_some_and(|disc| disc.contains(sensor)) {
                    continue;
                }
                back.position = sensor.to_array();
                back.normal = (inv.rotation * Vec3::from(p.normal)).to_array();
                cloud.push(back);
            }
        }
    }

    fn commit_turntable_backfill(&mut self) {
        let (Some(radius), Some(obj)) = (self.backfill_radius_mm.take(), self.object_region)
        else { return };
        self.pending_probe.retain_mut(|points| {
            points.retain(|p| probe_radius(obj, p) > radius);
            !points.is_empty()
        });
    }

    fn needs_line_crop(&self) -> bool { self.defer_lines }

    fn crop_unplaced_lines(&self, cloud: &PointCloud) -> PointCloud {
        let Some(region) = self.region else { return PointCloud::new() };
        if !self.defer_lines {
            let keeps = self.kept(&region);
            return PointCloud::from_points(cloud.points.iter().copied()
                .filter(|p| keeps(Vec3::from(p.position))).collect());
        }
        let region = self.line_volume(region, false);
        let to_crop = crate::compose(&self.crop_from_table.unwrap_or_default(), &self.motion.unwrap_or_default());
        self.cropped(cloud, region, to_crop, false)
    }

    fn observe_line_support(&mut self, markers: &scancraft_markers::MarkerTracker) {
        if self.line_region.is_none() && self.motion.is_some() {
            if let Some(initial) = self.region {
                self.line_region = table_correction(initial, &markers.scene_markers(), &self.config);
            }
        }
    }

    fn review_region(&mut self, markers: &scancraft_markers::MarkerTracker, pose: scancraft_core::Transform) {
        if self.search() != Search::Dense {
            return;
        }
        let refused = markers.turntable_region_refused();
        if !refused && !markers.low_markers_turn() {
            self.review = None;
            return;
        }
        let turning: Vec<Vec3> = markers.map().lock().unwrap_or_else(|e| e.into_inner()).markers.iter().map(|m| m.pos()).collect();
        if !refused {
            // Stickers lie on the plane, and others that turn as well lie below it: it is the top of
            // the part's foot.
            self.review = None;
            self.lower_region(&turning, &pose);
            return;
        }
        let turned = markers.turned_against_scene(&pose).is_some_and(|deg| deg >= STILL_TURN_DEG);
        self.review(&turning, if turned { markers.scene_markers() } else { Vec::new() }.as_slice(), &pose);
    }

    /// Cut like the frame's own points ([`Self::filter_geometry`]); it finds no region and grows none.
    fn take_fill(&mut self, frame: &SensorFrame) -> Option<crate::FrameFill> {
        let fill = self.inner.take_fill(frame)?;
        if self.uncropped {
            return Some(fill);
        }
        let (keeps, disc) = (self.kept(&self.region?), self.measured_disc);
        Some(crate::filtered(fill, Box::new(move |p| keeps(p) && !disc.is_some_and(|d| d.contains(p)))))
    }

    fn above_base(&self) -> Option<crate::PointFilter> {
        let (volume, place) = self.volume_now(&self.region.filter(|r| r.base.is_some())?);
        Some(Box::new(move |p| volume.height_of(place.transform_point3(p)) > volume.plane_margin_mm))
    }

    fn crop_lines(&mut self, cloud: &mut PointCloud, markers: &scancraft_markers::MarkerTracker, pose: scancraft_core::Transform) {
        if !self.defer_lines {
            return;
        }
        let Some(initial) = self.region else { return };
        // The object can move relative to the table even when the scanner is still.
        // Use the current fixed marker pose, including when table markers go out of view.
        let anchor = *self.line_anchor.get_or_insert_with(|| crate::compose(&self.motion.unwrap_or_default(), &pose.inverse()));
        let map = markers.map();
        let map = map.lock().unwrap();
        self.platter.clear();
        self.platter.extend(map.markers.iter().map(|p| anchor.transform_point3(p.pos())));
        drop(map);
        let region = self.line_volume(initial, true);
        let to_crop = crate::compose(&anchor, &pose);
        self.crop_from_table = Some(crate::compose(&to_crop, &self.motion.unwrap_or_default().inverse()));
        *cloud = self.cropped(cloud, region, to_crop, true);
    }

    fn turntable_region(&self) -> Option<TurntableRegion> {
        self.region
    }

    fn laser_planes(&self) -> Option<(&scancraft_laser::PlanesOrigin, Option<&scancraft_laser::planes::LaserPlaneSet>)> {
        self.inner.laser_planes()
    }

    fn pose_led(&self) -> bool {
        self.inner.pose_led()
    }

    fn observe_markers(&mut self, markers: &[scancraft_laser::MarkerHint]) {
        self.inner.observe_markers(markers);
    }

    fn finish(&mut self) {
        self.inner.finish();
    }

    fn calibrating(&self) -> bool {
        self.inner.calibrating()
    }

    fn too_faint(&self) -> bool {
        self.inner.too_faint()
    }

    fn room_light(&self) -> bool {
        self.inner.room_light()
    }

    fn calibration_progress(&self) -> Option<f32> {
        self.inner.calibration_progress()
    }

    fn expect_markers(&mut self) {
        self.inner.expect_markers();
    }

    fn selects_volume(&self) -> bool {
        !self.uncropped
    }

    fn splits_fusion(&self) -> bool {
        self.inner.splits_fusion()
    }

    /// Back-projects a depth cut into the capture volume once it is estimated. An uncropped
    /// pass uses the inner depth source directly.
    fn cloud_of_depth(&self, depth: &scancraft_core::DepthMap) -> Option<PointCloud> {
        if self.uncropped {
            return self.inner.cloud_of_depth(depth);
        }
        let region = self.region?;
        let cloud = self.inner.cloud_of_depth(depth)?;
        let mut kept = PointCloud::new();
        for p in cloud.points {
            let q = Vec3::from(p.position);
            if self.keeps(&region, q) && !self.measured_disc.is_some_and(|disc| disc.contains(q)) {
                kept.push(p);
            }
        }
        Some(kept)
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        self.note_frame_timing(frame.frame_index, frame.timestamp_ms);
        let geometry = self.inner.process(frame)?;
        self.filter_geometry(geometry).map(|g| self.cut_doubtful(g))
    }

    fn preparer(&self, split_sides: bool) -> Option<Box<dyn crate::GeometryPreparer>> {
        // Feature/Color can prepare dense depth just as handheld does. The
        // support decision and any crop still run in arrival order.
        if self.require_support && !self.inner.pose_led() {
            self.inner.preparer(split_sides)
        } else {
            None
        }
    }

    fn process_prepared(&mut self, frame: &SensorFrame, work: crate::PreparedGeometry) -> Option<FrameGeometry> {
        self.note_frame_timing(frame.frame_index, frame.timestamp_ms);
        let geometry = self.inner.process_prepared(frame, work)?;
        self.filter_geometry(geometry).map(|g| self.cut_doubtful(g))
    }
}

impl TurntableFilter {
    /// Learn the upper end of the recent cadence, including both intervals of a
    /// paired stream. Packet indices can skip even when frames arrive on schedule.
    fn note_frame_timing(&mut self, _index: u64, ts_ms: u64) {
        self.gap_uncertain = false;
        if let Some(delta) = self.last_ts_ms.and_then(|last| ts_ms.checked_sub(last)).filter(|&dt| dt > 0) {
            let upper = self.recent_intervals.iter().copied().max().unwrap_or(delta);
            let gap_threshold = upper.saturating_mul(2).saturating_add(upper / 2);
            let long = self.recent_intervals.len() >= 2 && delta > gap_threshold;
            // Two similarly long intervals indicate a rate change, even with one
            // short interval in between (a paired stream). An isolated gap should
            // not raise the baseline and hide a subsequent delivery gap.
            let new_rate = long && self.long_interval.is_some_and(|(prev, _)| {
                prev.abs_diff(delta) <= prev.min(delta) / 4
            });
            self.gap_uncertain = long && !new_rate;
            self.long_interval = if self.gap_uncertain {
                Some((delta, true))
            } else if long {
                None
            } else {
                self.long_interval.filter(|&(_, allow_short)| allow_short).map(|(prev, _)| (prev, false))
            };
            if !self.gap_uncertain {
                if self.recent_intervals.len() == 6 {
                    self.recent_intervals.pop_front();
                }
                self.recent_intervals.push_back(delta);
            }
        }
        self.last_ts_ms = Some(ts_ms);
        if self.gap_uncertain {
            self.reckon.invalidate_step();
        }
    }

    /// Radius growth from evidence (H1): the radius estimated from the first frames covers
    /// only what was visible then, so a part feature that was hidden (a mug handle facing
    /// away) and turns into view later must extend it. Points just outside the current
    /// radius (probe band) are binned into object-frame voxels; a voxel hit by frames at
    /// least [`GROWTH_MIN_FRAME_SPAN`] frames and [`GROWTH_MIN_TURN_DEG`] degrees of turn
    /// apart is part surface — it stays put in the object frame while the turntable turns.
    /// Static points cross individual object voxels quickly. Broad static surfaces
    /// can keep an object voxel occupied by successive points, so also reject hits
    /// in probe cells that stay occupied in the sensor frame as the part turns.
    /// This runs for the object-frame crop. Passes with measured table-marker motion
    /// have their own crop and use the disc-fitted radius with the existing floor.
    /// Returns the new radius so a later keyframe can backfill the newly eligible points.
    fn observe_growth(&mut self, points: &[scancraft_core::Point3D]) -> Option<f32> {
        if self.reckon.uncertain() || self.gap_uncertain || self.motion.is_some() || self.config.radius_mm.is_some() {
            return None;
        }
        let (Some(obj), Some(pred)) = (self.object_region, self.reckon.current()) else { return None };
        self.growth_frame += 1;
        let frame = self.growth_frame;
        let (n, u) = (obj.normal, obj.normal.any_orthonormal_vector());
        let v = n.cross(u);
        let current = obj.radius_mm;
        let probe = (current + 80.0).min(self.config.max_radius_mm);
        if probe <= current {
            return None;
        }
        let step = (points.len() / 2000).max(1);
        let mut grown = current;
        self.stationary_probe.retain(|_, cell| frame - cell.last_frame <= 2);
        // An old episode must not contribute if the voxel is revisited later.
        self.growth.retain(|_, voxel| frame - voxel.last_frame <= GROWTH_EPISODE_GAP_FRAMES);
        let mut probe_points: Vec<scancraft_core::Point3D> = Vec::new();
        for p in points.iter().step_by(step) {
            let sensor = Vec3::from(p.position);
            let q = pred.transform_point3(sensor);
            let h = obj.height_of(q);
            if h <= obj.plane_margin_mm || h > obj.height_mm + 80.0 {
                continue;
            }
            let d = q - obj.center;
            let radial = (d - n * d.dot(n)).length();
            if radial <= current || radial > probe {
                continue;
            }
            // A 5 mm cell is traversed in only a few degrees by the rotating
            // surface at probe radius. Allow one missed sample of a static cell.
            let sensor_key = (sensor / 5.0).floor().as_ivec3().to_array();
            let occupancy = self.stationary_probe.entry(sensor_key).or_insert(ProbeOccupancy {
                first_frame: frame,
                last_frame: frame,
                first_turn: self.turn_deg,
            });
            occupancy.last_frame = frame;
            if frame - occupancy.first_frame >= 4 && (self.turn_deg - occupancy.first_turn).abs() >= 18.0 {
                continue;
            }
            let key = [(u.dot(d) / GROWTH_CELL_MM).floor() as i32, (v.dot(d) / GROWTH_CELL_MM).floor() as i32,
                (h / GROWTH_CELL_MM).floor() as i32];
            let e = self.growth.entry(key).or_insert(GrowthVoxel { first_turn: self.turn_deg, last_turn: self.turn_deg, first_frame: frame, last_frame: frame, hits: 0, max_radius: radial });
            e.last_turn = self.turn_deg;
            e.last_frame = frame;
            e.hits += 1;
            e.max_radius = e.max_radius.max(radial);
            let normal = pred.rotation * Vec3::from(p.normal);
            let mut probe = *p;
            probe.position = q.to_array();
            probe.normal = normal.to_array();
            probe_points.push(probe);
        }
        if !probe_points.is_empty() {
            // Hold this frame's probe points for backfill (bounded: last 120 frames).
            self.pending_probe.push_back(probe_points);
            while self.pending_probe.len() > 120 {
                self.pending_probe.pop_front();
            }
        }
        for e in self.growth.values() {
            if e.last_frame == frame
                && e.last_frame - e.first_frame >= GROWTH_MIN_FRAME_SPAN
                && (e.last_turn - e.first_turn).abs() >= GROWTH_MIN_TURN_DEG
                && e.hits >= 5
            {
                grown = grown.max(e.max_radius + 5.0);
            }
        }
        let grown = grown.min(self.config.max_radius_mm);
        if grown > current {
            log::info!("turntable: capture radius grows {current:.0} -> {grown:.0} mm (confirmed part surface outside it)");
            if let Some(o) = &mut self.object_region {
                o.radius_mm = grown;
            }
            if let Some(r) = &mut self.region {
                r.radius_mm = r.radius_mm.max(grown);
            }
            Some(grown)
        } else {
            None
        }
    }

    /// How this pass looks for its region.
    fn search(&self) -> Search {
        if self.require_support {
            Search::Support
        } else if self.defer_lines || self.inner.pose_led() {
            Search::Lines
        } else {
            Search::Dense
        }
    }

    /// The region of a pass with dense depth placed by markers, from the pooled frames; the newest
    /// one begins at `newest` in the pool and at `newest_rim` in the rim pool.
    fn dense_region(&self, newest: usize, newest_rim: usize) -> Option<RegionEstimate> {
        let of = |points: &[Vec3], rim: &[Vec3], how: Search| estimate_region_detailed(points, rim, &self.config, how);
        // Only sparse stripes need all the pooled frames. A scanner held in the hand moves between
        // them, and a plane through three displaced copies of the table and the disc is tilted (up
        // to 2.7 degrees in the simulator). A dense frame stands on its own, and it is the frame
        // the region is anchored in.
        let mut found = of(&self.pool[newest..], &self.rim_pool[newest_rim..], Search::Dense);
        if newest > 0 && found.as_ref().is_none_or(|e| e.disc_radius_mm.is_none()) {
            let all = of(&self.pool, &self.rim_pool, Search::Dense);
            if found.is_none() || all.as_ref().is_some_and(|e| e.disc_radius_mm.is_some()) {
                found = all;
            }
        }
        // The body under a disc's top always stays (`base`), however wide the disc: the round foot of
        // a part can be as wide as a turntable, and both searches find it (review, 2026-12-23).
        if let Some(f) = found.as_mut().filter(|f| f.disc_radius_mm.is_none()) {
            // Now and then only the strict search of the other passes finds a wide disc.
            if let Some(mut s) = of(&self.pool, &[], Search::Lines).filter(|e| e.disc_radius_mm.is_some_and(|r| r >= WIDE_DISC_RADIUS_MM)) {
                let depth_mm = f.region.height_of(s.region.center);
                if depth_mm > s.region.plane_margin_mm {
                    let disc = s.disc_radius_mm.unwrap_or(0.0) + BASE_MARGIN_MM;
                    s.region.base = Some(RegionBase { depth_mm, radius_mm: disc.max(f.region.radius_mm) });
                }
                *f = s;
            }
        }
        found
    }

    /// The marker tracker refused the region. `turning`: the stickers that turn with the object
    /// (tracker frame); `still`: the ones known to stand still (sensor frame of the start);
    /// `pose`: tracker <- sensor, this frame's.
    ///
    /// - Turning stickers clearly below the plane: the plane stands on the part. It goes down to
    ///   them, and everything the volume held stays in it.
    /// - The plane stands still, because still stickers lie on it: the turntable is something
    ///   higher. A disc that carries the turning stickers takes over. No sticker on the plane is
    ///   not enough for that: they may all stick to the part, on a turntable without any
    ///   (review, 2026-12-23).
    fn review(&mut self, turning: &[Vec3], still: &[Vec3], pose: &scancraft_core::Transform) {
        // (A preset region has no anchor in the tracker frame.)
        let (Some(region), Some(start)) = (self.object_region, self.region) else { return };
        let candidate = self.review.as_mut().and_then(|r| r.candidate.take());
        if self.lower_region(turning, pose) {
            return;
        }
        let on_support = |p: &&Vec3| (start.height_of(**p) - start.support_height()).abs() <= start.plane_margin_mm;
        if still.iter().filter(on_support).count() < 3 {
            self.review = None;
            return;
        }
        self.review.get_or_insert_with(RegionReview::default);
        let Some(mut found) = candidate else { return };
        let disc = region_in_frame(found.region, pose);
        let on_top = turning.iter().filter(|p| disc.height_of(**p).abs() <= disc.plane_margin_mm && in_plane_distance(&disc, **p) <= disc.radius_mm).count();
        if on_top < 3 || turning.iter().any(|p| disc.height_of(*p) < -disc.plane_margin_mm) {
            return;
        }
        // The volume still reaches down to the support it had.
        let support = region.center + region.normal * region.support_height();
        let depth_mm = found.region.base.map_or(0.0, |b| b.depth_mm).max(-disc.height_of(support));
        let radius_mm = found.region.base.map_or(0.0, |b| b.radius_mm).max(found.disc_radius_mm.unwrap_or(0.0) + BASE_MARGIN_MM);
        found.region.base = Some(RegionBase { depth_mm, radius_mm });
        self.correct_region(found.region, Some(&found), pose);
    }

    /// Moves the plane down to the `turning` stickers below it, if there are enough. Nothing the volume
    /// held is lost.
    fn lower_region(&mut self, turning: &[Vec3], pose: &scancraft_core::Transform) -> bool {
        let lower = self.object_region.and_then(|region| lowered_to_markers(region, turning, pose.translation, &self.config));
        if let Some(lower) = lower {
            self.correct_region(region_in_frame(lower, &pose.inverse()), None, pose);
        }
        lower.is_some()
    }

    /// During a review: looks for the disc again in this frame, for the markers to judge.
    fn look_for_region(&mut self, cloud: &PointCloud) {
        let Some(review) = self.review.as_mut() else { return };
        // A disc found in an earlier frame does not stand where this frame's pose would put it.
        review.candidate = None;
        review.frames += 1;
        if self.review_tries >= REVIEW_TRIES || review.frames % REVIEW_EVERY_FRAMES != 1 {
            return;
        }
        self.review_tries += 1;
        let points: Vec<Vec3> = samples(cloud, POOL_POINTS).collect();
        let rim: Vec<Vec3> = samples(cloud, RIM_POOL_POINTS).collect();
        review.candidate = estimate_region_detailed(&points, &rim, &self.config, Search::Judged).filter(|e| e.disc_radius_mm.is_some());
    }

    /// Replaces the region. `now` stands in this frame's sensor frame, `pose` is this frame's
    /// (tracker <- sensor).
    fn correct_region(&mut self, now: TurntableRegion, found: Option<&RegionEstimate>, pose: &scancraft_core::Transform) {
        let volume = with_radius(region_in_frame(now, pose), found.and_then(|e| e.tight_radius_mm));
        if self.pass_surface.as_ref().is_some_and(|p| !p.carries(&volume, std::iter::empty())) {
            self.review = None;
            return;
        }
        log::info!(
            "turntable: the turning markers do not lie on the plane found first; corrected by {:.1} mm to normal {:.2?}, centre {:.1?}, radius {:.0} mm",
            self.region.map_or(0.0, |r| r.height_of(self.motion.unwrap_or_default().transform_point3(now.center))),
            now.normal, now.center, now.radius_mm
        );
        self.disc_radius_mm = found.and_then(|e| e.disc_radius_mm);
        self.tight_radius_mm = found.and_then(|e| e.tight_radius_mm);
        self.radius_floor_mm = found.filter(|_| self.config.radius_mm.is_none())
            .map(|e| (e.extent_mm * self.config.radius_factor + self.config.auto_margin_mm).min(self.config.max_radius_mm));
        // The region stands in the sensor frame of the start (see `keeps`).
        self.unmeasured_ceiling = None;
        self.region = Some(region_in_frame(now, &self.motion.unwrap_or_default()));
        self.object_region = Some(self.anchor_object_region(now, pose));
        self.pending_anchor = false;
        self.candidate = false;
        self.growth.clear();
        self.stationary_probe.clear();
        self.pending_probe.clear();
        self.backfill_radius_mm = None;
        self.review = None;
    }

    /// Reobserve the platter top and rim independently of the object pose.
    /// A tilted prediction can lift disc samples into the crop on a clean frame.
    /// Removing the measured disc itself leaves clear space for overhanging feet.
    fn measure_disc(&self, cloud: &PointCloud) -> Option<MeasuredDisc> {
        if self.turntable_recovery_only() {
            return None;
        }
        let disc_radius = self.disc_radius_mm?;
        let (region, pred) = self.object_volume()?;
        if region.base.is_some() {
            return None; // The disc is kept: it may be the part's foot.
        }
        let region = region_in_frame(region, &pred.inverse());
        let points: Vec<_> = cloud.points.iter().step_by((cloud.len() / 2500).max(1))
            .map(|p| Vec3::from(p.position))
            .filter(|&p| {
                let d = p - region.center;
                let h = d.dot(region.normal);
                let r = (d - h * region.normal).length();
                h.abs() < 15.0 && (0.5 * disc_radius..0.9 * disc_radius).contains(&r)
            })
            .collect();
        let search = PlaneSearch {
            iterations: 60,
            inlier_mm: 0.8,
            orientation: NormalOrientation::Along(region.normal),
            prefer: Some((region.normal, 0.98)),
            ..PlaneSearch::default()
        };
        let candidate = ransac_plane(&points, None, &search)?;
        if !candidate.preferred || candidate.inliers < 50 || candidate.inliers * 2 < points.len() {
            return None;
        }
        let plane = refine_plane(&points, candidate.plane, &[0.8])?;
        if plane.abs_distance(region.center) > 10.0 {
            return None;
        }
        let u = plane.normal.any_orthonormal_vector();
        let v = plane.normal.cross(u);
        let flat = |p: Vec3| Vec2::new(u.dot(p), v.dot(p));
        let expected_center = flat(region.center);
        let layer: Vec<_> = cloud.points.iter().map(|p| Vec3::from(p.position))
            .filter(|&p| plane.abs_distance(p) <= 1.0)
            .map(flat)
            .filter(|p| p.distance_squared(expected_center) <= (disc_radius + 35.0).powi(2))
            .collect();
        let (center, radius_mm) = disc_circle_fit(&layer, expected_center)?;
        if (radius_mm - disc_radius).abs() > 5.0 || center.distance(expected_center) > 25.0 {
            return None;
        }
        let center = u * center.x + v * center.y - plane.normal * plane.d;
        Some(MeasuredDisc { plane, center, radius_mm })
    }

    /// Continue Pass: the doubtful support's turn to cut, unless too little would be left.
    fn cut_doubtful(&self, mut geometry: FrameGeometry) -> FrameGeometry {
        if let Some(found) = self.doubtful.as_ref().filter(|_| self.using_doubtful && self.region.is_none()) {
            let cut: Vec<_> = geometry.cloud.points.iter().copied().filter(|p| found.region.contains(Vec3::from(p.position))).collect();
            if cut.len() >= 50 {
                geometry.cloud = PointCloud::from_points(cut);
            }
        }
        geometry
    }

    /// Takes what a search found (or nothing) as the region.
    fn take(&mut self, estimate: Option<RegionEstimate>) {
        self.radius_floor_mm = estimate.as_ref().filter(|_| self.config.radius_mm.is_none())
            .map(|e| (e.extent_mm * self.config.radius_factor + self.config.auto_margin_mm).min(self.config.max_radius_mm));
        self.disc_radius_mm = estimate.as_ref().and_then(|e| e.disc_radius_mm);
        self.tight_radius_mm = estimate.as_ref().and_then(|e| e.tight_radius_mm);
        self.region = estimate.map(|e| e.region);
        self.unmeasured_ceiling = None;
    }

    fn filter_geometry(&mut self, geometry: FrameGeometry) -> Option<FrameGeometry> {
        let _prof = scancraft_core::prof::span("turntable.filter");
        self.measured_disc = None;
        // The still-background notice judges this depth before any crop here masks it.
        if self.keep_uncropped_depth {
            self.uncropped_depth = geometry.depth.clone();
        }
        if let Some(samples) = &mut self.uncropped_distances_mm {
            *samples = crate::sample_point_distances(&geometry.cloud);
        }
        if self.config.force_no_support {
            // Tests only: the no-support path from frame 1, never retried. The whole frame is
            // registered and the depth stays whole (a live NoSupport pass keeps the platter
            // and the desk in depth).
            self.uncropped = true;
            return Some(geometry);
        }
        let locating = self.pass_region.is_some() && self.object_region.is_none();
        if locating || self.locating {
            self.last_frame_sample = samples(&geometry.cloud, 2000).collect();
        }
        let retrying = self.uncropped;
        if retrying && !self.using_pass_candidate {
            if self.retry_stopped {
                return Some(geometry);
            }
            self.retry_frames += 1;
            if self.retry_frames < 5 {
                return Some(geometry);
            }
            self.retry_frames = 0;
        }
        if self.region.is_none() && !(retrying && self.using_pass_candidate) {
            let search = self.search();
            let (pooled, pooled_rim) = (self.pool.len(), self.rim_pool.len());
            self.pool.extend(samples(&geometry.cloud, POOL_POINTS));
            if search == Search::Dense {
                self.rim_pool.extend(samples(&geometry.cloud, RIM_POOL_POINTS));
            }
            self.pooled_frames += 1;
            if !retrying && self.pooled_frames < self.config.init_frames.max(1) {
                return None;
            }
            let estimate = {
                let _span = scancraft_core::prof::span("turntable.support");
                if search == Search::Dense {
                    self.dense_region(pooled, pooled_rim)
                } else {
                    estimate_region_detailed(&self.pool, &[], &self.config, search)
                }
            };
            let found = estimate.is_some();
            let mut estimate = estimate;
            if let Some(e) = estimate.take() {
                if self.may_adopt(&e, &geometry.cloud) {
                    (self.doubtful, self.using_doubtful) = (None, false);
                    estimate = Some(e);
                } else if self.locating && !self.using_doubtful {
                    // The first turn goes to what is likely the turntable: on a turning platter
                    // the place is found by the first frames or not at all.
                    if self.doubtful.is_none() && self.pass_surface.as_ref().is_some_and(|s| s.judge(&e.region) == Fit::Likely) {
                        (self.using_doubtful, self.using_pass_candidate, self.candidate_frames) = (true, false, 0);
                    }
                    self.doubtful = Some(e);
                }
            }
            let refused = found && estimate.is_none();
            self.candidate = estimate.is_some() && self.locating;
            self.take(estimate);
            self.pool.clear();
            self.rim_pool.clear();
            self.pooled_frames = 0;
            match &self.region {
                Some(r) => {
                    self.uncropped = false;
                    log::info!(
                        "turntable: plane normal {:.2?}, centre {:.1?}, radius {:.0} mm, height {:.0} mm",
                        r.normal,
                        r.center,
                        r.radius_mm,
                        r.height_mm
                    );
                    // Anchor the volume in the object (tracker) frame once, with the pose
                    // predicted for the frame that found it. A fresh tracker stands at
                    // identity here, so it is the pooled sensor frame; while locating no
                    // pose is trusted (`predicted_pose: None`), there is no anchor yet and
                    // `keeps` falls back to the sensor-motion crop until the lock, when
                    // `set_predicted_pose` anchors it (`pending_anchor`).
                    if self.reckon.lost == 0 {
                        self.object_region = self.reckon.current().map(|p| self.anchor_object_region(*r, &p));
                        self.pending_anchor = self.object_region.is_none();
                    } else {
                        self.pending_anchor = true;
                    }
                }
                None if self.require_support || refused => {
                    self.uncropped = true;
                    if !retrying && !refused {
                        log::warn!("turntable: no support plane, checking for a separated background");
                    }
                    if !self.using_pass_candidate {
                        return Some(geometry);
                    }
                }
                None => {
                    log::warn!("turntable: no table plane with an object on it found yet");
                    if !self.using_pass_candidate {
                        return None;
                    }
                }
            }
        }
        if self.defer_lines {
            // Deferred lines are cut at their own marker pose. A long-lost tracker keeps
            // the widened, dead-reckoned crop (`keeps`, never dropped: see `widened`),
            // and while a re-location is unconfirmed it is cropped at the re-located pose,
            // widened, so whatever is fused after a long loss was cropped.
            return Some(geometry);
        }
        // Second candidate while locating: cut with the pass's own sensor-frame platter. If
        // the scanner moved away so that volume leaves too few points, fall back to own detection.
        if locating && self.using_pass_candidate {
            if let Some(pass_s) = self.pass_sensor_region {
                let cloud = PointCloud::from_points(
                    geometry.cloud.points.iter().copied().filter(|p| pass_s.contains(Vec3::from(p.position))).collect(),
                );
                if cloud.len() >= 50 {
                    return Some(FrameGeometry { cloud, depth: geometry.depth, depth_cropped: geometry.depth_cropped });
                }
                self.using_pass_candidate = false;
                self.candidate_frames = 0;
                if self.region.is_none() {
                    return if self.require_support { Some(geometry) } else { None };
                }
            }
        }
        // Growth needs the raw geometry. Held points are offered later, just before
        // registration, and removed only once a keyframe consumes them.
        if let Some(grown) = self.observe_growth(&geometry.cloud.points) {
            self.backfill_radius_mm = Some(grown);
        }
        self.look_for_region(&geometry.cloud);
        self.measured_disc = self.measure_disc(&geometry.cloud);
        let mut cloud = self.crop_unplaced_lines(&geometry.cloud);
        if let Some(disc) = self.measured_disc {
            cloud.points.retain(|p| !disc.contains(Vec3::from(p.position)));
        }
        // The depth image feeds the tracker's visibility check and colour features: cut it to
        // the same volume, so neither sees the static desk/wall as free space or features.
        // The depth mask carries the same rim guard as the cloud (review M5, run 2), so
        // the visibility check does not see the crescent the cloud refused.
        let was_cropped = geometry.depth_cropped;
        let guard = if self.turntable_recovery_only() { DISC_RIM_GUARD_HEIGHT_UNCERTAIN_MM } else { 0.0 };
        let (depth, depth_cropped) = match geometry.depth {
            Some(d) => match self.object_volume() {
                Some((region, pred)) => (Some(mask_depth_to_volume_guarded(&d, &region, &pred, self.disc_radius_mm, guard)), true),
                None => (Some(d), was_cropped),
            },
            None => (None, false),
        };
        Some(FrameGeometry { cloud, depth, depth_cropped })
    }

    /// Whether the search may take what it found. In a continued pass: while locating, only what
    /// fits the pass's views (it cuts the frames that look for the place, and is checked again at
    /// the lock); later, only what carries the pass.
    fn may_adopt(&self, found: &RegionEstimate, cloud: &PointCloud) -> bool {
        let Some(surface) = &self.pass_surface else { return true };
        if self.locating {
            return surface.judge(&found.region) == Fit::Fits;
        }
        let trusted = self.reckon.lost == 0 && !self.reckon.unconfirmed;
        let Some(pose) = self.reckon.current().filter(|_| trusted) else { return false };
        let frame = samples(cloud, 2000).map(|p| pose.transform_point3(p));
        self.may_stay(surface, &found.region, &self.anchor_object_region_of(found, &pose), frame)
    }

    /// Whether a support found in this session may stay, `found` in the sensor frame and `volume`
    /// the same in the pass's frame: it carries the pass, or it stands where the scanner saw the
    /// first session's measured platter and keeps the part in this frame. The second holds after
    /// the part was turned over, when the pass's frame no longer stands on the platter as before.
    fn may_stay(&self, surface: &PassSurface, found: &TurntableRegion, volume: &TurntableRegion, frame: impl Iterator<Item = Vec3>) -> bool {
        let stood_there = self.pass_region_known && self.pass_sensor_region.is_some_and(|stood| {
            stood.normal.angle_between(found.normal) <= 5f32.to_radians()
                && stood.height_of(found.center).abs() <= 4.0
                && in_plane_distance(&stood, found.center) <= 40.0
        });
        if stood_there {
            surface.keeps_frame(volume, frame)
        } else {
            surface.carries(volume, frame)
        }
    }

    /// Takes the region back: the search goes on and the frames stay whole.
    fn drop_region(&mut self) {
        self.region = None;
        self.object_region = None;
        self.candidate = false;
        self.pending_anchor = false;
        self.radius_floor_mm = None;
        self.disc_radius_mm = None;
        self.tight_radius_mm = None;
        self.unmeasured_ceiling = None;
        self.measured_disc = None;
        self.uncropped = true;
        self.retry_frames = 0;
        self.retry_start_rotation = None;
        self.retry_stopped = false;
    }

    /// Whether the pass's sensor-frame platter differs meaningfully from the new session's own
    /// detection (so trying it as a second candidate while locating makes sense).
    fn has_distinct_pass_candidate(&self) -> bool {
        let Some(pass_s) = self.pass_sensor_region else { return false };
        match self.region {
            None => true,
            Some(own) => {
                own.normal.dot(pass_s.normal) < 3.0_f32.to_radians().cos()
                    || (own.offset - pass_s.offset).abs() > 2.0
                    || in_plane_distance(&pass_s, own.center) > 15.0
                    || (own.radius_mm - pass_s.radius_mm).abs() > 25.0
            }
        }
    }

    /// Anchors the capture volume once a continued session finds its place at `pose` (pass frame
    /// <- sensor frame): adopts the pass's own platter unless the new session's own detection
    /// locked and shows that the platter really changed (higher plane, tilted, shifted, or the
    /// old platter surface is no longer present).
    fn anchor_after_locate(&mut self, pose: scancraft_core::Transform) {
        // Nothing fitted the pass's views: the doubtful support is judged like a candidate.
        if let Some(found) = self.doubtful.take().filter(|_| self.region.is_none()) {
            self.take(Some(found));
            self.candidate = true;
            self.uncropped = false;
        }
        self.using_doubtful = false;
        let mut adopt_pass = self.pass_region.is_some_and(|pass_reg| {
            // No platter in view. A pass that knows its own keeps it; one measured from the stored
            // views may not exist at all, even if the frame was placed with that cut: a pass whose
            // platter was never in view was tracked without one, and most of what the cut leaves
            // is then unknown to it.
            let Some(own) = self.region else { return self.pass_region_known };
            if self.using_pass_candidate {
                return true;
            }
            let own_in_pass = region_in_frame(own, &pose);
            if own_in_pass.normal.dot(pass_reg.normal) < 10.0_f32.to_radians().cos()
                || in_plane_distance(&pass_reg, own_in_pass.center) > 40.0
            {
                return false;
            }
            let dh = pass_reg.height_of(own_in_pass.center);
            if dh.abs() <= 4.0 {
                return true;
            }
            // Own detection picked a lower plane (e.g. the static table 8 mm below the disc):
            // adopt the pass's platter only if the frame actually shows surface at its plane.
            if (-40.0..-4.0).contains(&dh) {
                let pass_now = region_in_frame(pass_reg, &pose.inverse());
                let on_pass = self
                    .last_frame_sample
                    .iter()
                    .filter(|&&p| pass_now.height_of(p).abs() <= 1.5 && in_plane_distance(&pass_now, p) <= pass_now.radius_mm)
                    .count();
                return on_pass >= 30;
            }
            // Own detection found a clearly higher support plane: the platter changed.
            false
        });
        // What this session found while locating is only a candidate. A platter measured in the
        // first session is trusted; everything else has to carry the pass.
        if let Some(surface) = self.pass_surface.as_ref().filter(|_| self.candidate) {
            let frame = || self.last_frame_sample.iter().map(|&p| pose.transform_point3(p));
            let carries = |volume: &TurntableRegion| surface.carries(volume, frame());
            let own = self.region;
            // A region only measured from the stored views is checked too; its ceiling is raised
            // below in any case.
            let inferred = self.pass_region.map(|mut r| {
                r.height_mm = self.config.height_mm.unwrap_or(r.height_mm.max(self.config.max_radius_mm));
                r
            });
            if adopt_pass && !self.pass_region_known && !inferred.is_some_and(|r| carries(&r)) {
                adopt_pass = false;
            }
            if let Some(own) = own.filter(|_| !adopt_pass) {
                let volume = self.anchor_object_region(own, &pose);
                if !self.may_stay(surface, &own, &volume, frame()) {
                    // The pass's platter takes over from a face parallel to it. From anything else
                    // it must not: after the part was turned over it would cut the side now on top,
                    // and its own frame test cannot see that.
                    adopt_pass = self.pass_region_known && surface.parallel(volume.normal) && inferred.is_some_and(|r| carries(&r));
                    if !adopt_pass {
                        self.drop_region();
                    }
                }
            }
        }
        self.candidate = false;
        self.locating = false;
        if adopt_pass {
            let mut pass_reg = self.pass_region.unwrap();
            // What this session measured itself. A region adopted before without a
            // measurement, and the pass's own cut that placed the frame, prove nothing about
            // the part's size.
            let own = self.region.filter(|_| !self.using_pass_candidate && self.unmeasured_ceiling.is_none());
            // The pass's volume comes from its first frames. A part seen higher up or further
            // out now must not be cut off (2026-12-31).
            if self.config.height_mm.is_none() {
                let pass_height = self.unmeasured_ceiling.unwrap_or(pass_reg.height_mm);
                match own {
                    Some(own) => {
                        let own_top = own.height_mm + pass_reg.height_of(region_in_frame(own, &pose).center);
                        pass_reg.height_mm = pass_height.max(own_top);
                        self.unmeasured_ceiling = None;
                    }
                    None => {
                        pass_reg.height_mm = pass_height.max(self.config.max_radius_mm);
                        self.unmeasured_ceiling = Some(pass_height);
                    }
                }
            }
            // The sensor-frame volume (marker passes cut with it) keeps the generous radius.
            let mut sensor_reg = pass_reg;
            if self.config.radius_mm.is_none() {
                let floor = self.radius_floor_mm.unwrap_or(0.0);
                let wide = sensor_reg.radius_mm.max(own.map_or(0.0, |r| r.radius_mm)).max(floor);
                sensor_reg.radius_mm = wide.min(self.config.max_radius_mm).max(sensor_reg.radius_mm);
            }
            let own_agreed = self.region.is_some_and(|own| {
                let own_in_pass = region_in_frame(own, &pose);
                own_in_pass.normal.dot(pass_reg.normal) >= 10.0_f32.to_radians().cos()
                    && pass_reg.height_of(own_in_pass.center).abs() <= 4.0
            });
            if !own_agreed {
                self.disc_radius_mm = None;
                self.tight_radius_mm = None;
            }
            self.object_region = Some(pass_reg);
            self.region = Some(region_in_frame(sensor_reg, &pose.inverse()));
            self.uncropped = false;
            log::info!(
                "turntable: continued pass adopted pass platter (normal {:.2?}, offset {:.1} mm, radius {:.0} mm)",
                self.region.unwrap().normal,
                self.region.unwrap().offset,
                pass_reg.radius_mm
            );
        } else if let Some(r) = self.region {
            self.object_region = Some(self.anchor_object_region(r, &pose));
        }
        self.pending_anchor = false;
        self.using_pass_candidate = false;
        self.candidate_frames = 0;
        self.last_frame_sample.clear();
    }
}

/// Measures a turntable pass's platter region in the pass's frame from its stored keyframes
/// (axis and centre from the orbiting camera poses; plane height, radius and height from the
/// cropped surface points). Returns `None` when the pass has not turned enough to fix an axis.
pub fn infer_pass_region(tracker: &scancraft_slam::Tracker, config: &TurntableConfig) -> Option<TurntableRegion> {
    let kfs: Vec<&scancraft_slam::Keyframe> = tracker.keyframes().iter().filter(|k| !k.discarded && k.keyframe).collect();
    if kfs.len() < 2 {
        return None;
    }
    let step = kfs.len().div_ceil(40).max(1);
    let spread: Vec<&scancraft_slam::Keyframe> = kfs.iter().step_by(step).copied().collect();
    let mut axis_sum = Vec3::ZERO;
    let mut pair_axes = Vec::new();
    for i in 0..spread.len() {
        for j in i + 1..spread.len() {
            let q = spread[j].pose.rotation * spread[i].pose.rotation.inverse();
            let q = if q.w < 0.0 { -q } else { q };
            let (axis, angle) = q.to_axis_angle();
            let deg = angle.to_degrees();
            if !(10.0..=170.0).contains(&deg) {
                continue;
            }
            let up = spread[i].pose.rotation * Vec3::Z;
            let axis = if axis.dot(up) < 0.0 { -axis } else { axis };
            axis_sum += axis * angle.sin();
            pair_axes.push(axis);
        }
    }
    if pair_axes.is_empty() || axis_sum.length() < 1e-3 {
        return None;
    }
    let normal = axis_sum.normalize();
    let mut tilts: Vec<f32> = pair_axes.iter().map(|a| a.dot(normal).clamp(-1.0, 1.0).acos().to_degrees()).collect();
    if median(&mut tilts) > 15.0 {
        return None;
    }
    let min_up = config.min_up.max(0.5);
    let mut ups: Vec<f32> = spread.iter().map(|k| (k.pose.rotation * Vec3::Z).dot(normal)).collect();
    if median(&mut ups) < min_up {
        return None;
    }

    let u = normal.any_orthonormal_vector();
    let v = normal.cross(u);
    let flat = |p: Vec3| Vec2::new(u.dot(p), v.dot(p));
    let (mut cxs, mut cys) = (Vec::new(), Vec::new());
    for i in 0..spread.len() {
        for j in i + 1..spread.len() {
            let q = spread[j].pose.rotation * spread[i].pose.rotation.inverse();
            let theta = 2.0 * q.xyz().dot(normal).atan2(q.w);
            let deg = theta.abs().to_degrees();
            if !(20.0..=160.0).contains(&deg) {
                continue;
            }
            let (a, b) = (flat(spread[i].pose.translation), flat(spread[j].pose.translation));
            let mid = 0.5 * (a + b);
            let d = b - a;
            let perp = Vec2::new(-d.y, d.x);
            let t = (0.5 * theta).tan();
            if t.abs() < 1e-4 {
                continue;
            }
            let c = mid + perp / (2.0 * t);
            if c.is_finite() {
                cxs.push(c.x);
                cys.push(c.y);
            }
        }
    }
    if cxs.is_empty() {
        return None;
    }
    let c2d = Vec2::new(median(&mut cxs), median(&mut cys));

    let mut heights = Vec::new();
    let mut radii = Vec::new();
    let per_kf = (20_000 / spread.len()).max(200);
    for kf in &spread {
        let pts = kf.sensor_points();
        let stride = pts.len().div_ceil(per_kf).max(1);
        for &(p, _) in pts.iter().step_by(stride) {
            let w = kf.pose.transform_point3(p);
            heights.push(normal.dot(w));
            radii.push((flat(w) - c2d).length());
        }
    }
    if heights.len() < 100 {
        for (w, _) in tracker.model_points() {
            heights.push(normal.dot(w));
            radii.push((flat(w) - c2d).length());
        }
    }
    if heights.len() < 100 {
        return None;
    }
    heights.sort_by(f32::total_cmp);
    radii.sort_by(f32::total_cmp);
    let margin = config.plane_margin_mm;
    let h_lo = heights[heights.len() / 500];
    let h_hi = heights[heights.len() * 199 / 200];
    let r_hi = radii[radii.len() * 199 / 200];
    if h_hi - h_lo <= margin {
        return None;
    }
    let offset = h_lo - margin;
    let radius_mm = config.radius_mm.unwrap_or((r_hi + 15.0).min(config.max_radius_mm));
    let height_mm = config.height_mm.unwrap_or((h_hi - offset) + config.auto_margin_mm);
    let center = u * c2d.x + v * c2d.y + normal * offset;
    Some(TurntableRegion { normal, offset, center, radius_mm, height_mm, plane_margin_mm: margin, base: None })
}

/// Projects `pass_region` (pass frame) into the nominal sensor frame of the pass's stored views:
/// for a fixed scanner looking at a turning platter, every keyframe sees the platter at the same
/// sensor-frame plane and axis.
fn sensor_region_from_pass(pass_region: TurntableRegion, tracker: &scancraft_slam::Tracker) -> Option<TurntableRegion> {
    let kfs: Vec<&scancraft_slam::Keyframe> = tracker.keyframes().iter().filter(|k| !k.discarded && k.keyframe).collect();
    if kfs.is_empty() {
        return None;
    }
    let step = kfs.len().div_ceil(32).max(1);
    let (mut nx, mut ny, mut nz) = (Vec::new(), Vec::new(), Vec::new());
    let (mut cx, mut cy, mut cz) = (Vec::new(), Vec::new(), Vec::new());
    let mut offsets = Vec::new();
    for kf in kfs.iter().step_by(step) {
        let r = region_in_frame(pass_region, &kf.pose.inverse());
        nx.push(r.normal.x);
        ny.push(r.normal.y);
        nz.push(r.normal.z);
        cx.push(r.center.x);
        cy.push(r.center.y);
        cz.push(r.center.z);
        offsets.push(r.offset);
    }
    let normal = Vec3::new(median(&mut nx), median(&mut ny), median(&mut nz)).normalize_or_zero();
    if normal == Vec3::ZERO {
        return None;
    }
    let offset = median(&mut offsets);
    let raw_center = Vec3::new(median(&mut cx), median(&mut cy), median(&mut cz));
    let center = raw_center - normal * (normal.dot(raw_center) - offset);
    Some(TurntableRegion { normal, offset, center, ..pass_region })
}

/// A remote wall can dominate colour and ICP. Bias registration only:
/// the complete surface is retained for every accepted keyframe.
fn registration_limit(cloud: &PointCloud) -> Option<f32> {
    let n = cloud.len();
    let mut bins = [0usize; 256];
    for p in &cloud.points {
        let i = (p.position[1] / 5.0) as usize;
        if let Some(b) = bins.get_mut(i) { *b += 1; }
    }
    let mut front = 0;
    let mut last = 0;
    for (i, &count) in bins.iter().enumerate() {
        if count < 5 { continue; }
        // A broadside face can have tens of thousands of samples. A wall
        // far behind it can still anchor tracking even below 20% of the cloud.
        let rear_min = if i >= last + 30 { 500 } else { n / 5 };
        if i >= last + 15 && front >= (n / 10).max(500) && n - front >= rear_min {
            // Leave room for sparse samples near the rear face.
            return Some((i - 3) as f32 * 5.0);
        }
        front += count;
        last = i;
    }
    None
}

/// Angular coverage (degrees, 0..=360) of `points` around `center` in the plane with this
/// normal: 360 minus the largest empty sector. Points farther than `within_mm` from the centre
/// (a remote group excluded from the centroid) and points essentially on it do not vote.
fn angular_coverage_deg(points: &[Vec3], center: Vec3, normal: Vec3, within_mm: f32) -> f32 {
    let u = normal.any_orthonormal_vector();
    let v = normal.cross(u);
    let mut angles: Vec<f32> = points.iter()
        .map(|p| {
            let d = *p - center;
            let d = d - normal * d.dot(normal);
            (d.length(), v.dot(d).atan2(u.dot(d)))
        })
        .filter(|(len, _)| *len > 1. && *len <= within_mm)
        .map(|(_, a)| a)
        .collect();
    if angles.len() < 3 {
        return 0.;
    }
    angles.sort_by(f32::total_cmp);
    let mut max_gap: f32 = 0.;
    for w in angles.windows(2) {
        max_gap = max_gap.max(w[1] - w[0]);
    }
    max_gap = max_gap.max(angles[0] + std::f32::consts::TAU - angles[angles.len() - 1]);
    360. - max_gap.to_degrees()
}

/// The capture volume with its plane/axis moved by `pose` (world <- sensor): plane
/// `n.p = off` becomes `(R n).p = off + (R n).t`, the centre moves rigidly. Radius and
/// height are unchanged.
pub fn region_in_frame(region: TurntableRegion, pose: &scancraft_core::Transform) -> TurntableRegion {
    let normal = (pose.rotation * region.normal).normalize();
    TurntableRegion {
        normal,
        offset: region.offset + normal.dot(pose.translation),
        center: pose.transform_point3(region.center),
        ..region
    }
}

/// A copy of `depth` with every pixel outside `region` zeroed: the pixel's sensor-frame point
/// (from its intrinsics) is taken to the object frame with `pose` and tested against the
/// volume. A depth without intrinsics passes through unchanged (there is nothing to test
/// pixels with) — harmless: every consumer of the masked depth needs intrinsics to use it
/// (the tracker's visibility check and carving pair depth with them, the colour tracker
/// needs them for feature depths), so such a depth is no measurement either way. Used for
/// the tracker's visibility check and for colour features, so neither follows the static
/// background on a turntable.
pub fn mask_depth_to_volume(depth: &scancraft_core::DepthMap, region: &TurntableRegion, pose: &scancraft_core::Transform) -> scancraft_core::DepthMap {
    mask_depth_to_volume_guarded(depth, region, pose, None, 0.0)
}

/// As [`mask_depth_to_volume`], plus the rim guard: a pixel whose object-frame point
/// lies beyond the fitted disc rim (+ slack) below `guard_height_mm` is zeroed like
/// the cloud refuses it (`guard_height_mm` 0 disables the guard). The visibility
/// check then sees no crescent the cloud refused (review M5, run 2).
pub fn mask_depth_to_volume_guarded(depth: &scancraft_core::DepthMap, region: &TurntableRegion, pose: &scancraft_core::Transform, disc_radius_mm: Option<f32>, guard_height_mm: f32) -> scancraft_core::DepthMap {
    let Some(k) = depth.intrinsics else { return depth.clone() };
    let (w, h) = (depth.width as usize, depth.height as usize);
    let mut out = depth.clone();
    for v in 0..h {
        for u in 0..w {
            let i = v * w + u;
            let raw = depth.data[i];
            if raw == 0 {
                continue;
            }
            let z = raw as f32 * depth.scale_mm;
            let p = Vec3::new((u as f32 - k.cx) * z / k.fx, z, -(v as f32 - k.cy) * z / k.fy);
            let q = pose.transform_point3(p);
            let guarded = disc_radius_mm.is_some_and(|disc_r| {
                guard_height_mm > 0.0
                    && region.height_of(q) < guard_height_mm
                    && (q - region.center - region.normal * (q - region.center).dot(region.normal)).length() > disc_r + DISC_RIM_GUARD_SLACK_MM
            });
            if guarded || !region.contains(q) {
                out.data[i] = 0;
            }
        }
    }
    out
}

fn median(values: &mut [f32]) -> f32 {
    if values.is_empty() {
        return f32::MAX;
    }
    let mid = values.len() / 2;
    *values.select_nth_unstable_by(mid, f32::total_cmp).1
}

/// Directions in which the rim of a disc is looked for (5 degrees each).
const RIM_DIRECTIONS: usize = 72;
/// A rim point lies within this of the circle, mm.
const RIM_TOLERANCE_MM: f32 = 2.5;
/// The disc ends where nothing of its height follows for this far beyond the rim, mm. What stands
/// further away (a wall, a box) does not count against the rim.
const RIM_GAP_MM: f32 = 15.0;

/// The outermost point of `layer` in each of [`RIM_DIRECTIONS`] directions seen from `from`, among
/// the points at a distance within `reach` (a direction may have none).
fn outermost_points(layer: &[Vec2], from: Vec2, reach: std::ops::Range<f32>) -> Vec<Vec2> {
    let mut farthest: [Option<(f32, Vec2)>; RIM_DIRECTIONS] = [None; RIM_DIRECTIONS];
    for &q in layer {
        let dist = q.distance(from);
        if !reach.contains(&dist) {
            continue;
        }
        let bin = &mut farthest[rim_direction(q - from)];
        if bin.is_none_or(|(b, _)| dist > b) {
            *bin = Some((dist, q));
        }
    }
    farthest.iter().flatten().map(|(_, q)| *q).collect()
}

fn rim_direction(d: Vec2) -> usize {
    (d.y.atan2(d.x).to_degrees().rem_euclid(360.0) / 5.0) as usize % RIM_DIRECTIONS
}

fn on_circle(points: &[Vec2], centre: Vec2, radius: f32) -> Vec<Vec2> {
    points.iter().copied().filter(|q| (q.distance(centre) - radius).abs() <= RIM_TOLERANCE_MM).collect()
}

/// RANSAC over triples of the rim points: the circle (radius 40-400 mm) with the most of them on
/// it, among those whose centre lies within `off_axis_limit(radius)` of `near`. Returns its centre
/// and the points on it.
fn rim_circle(rim: &[Vec2], near: Vec2, off_axis_limit: impl Fn(f32) -> f32) -> Option<(Vec2, Vec<Vec2>)> {
    let mut state = 0x2545_f491_4f6c_dd1du64;
    let mut rnd = |n: usize| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state % n as u64) as usize
    };
    let circle = |a: Vec2, b: Vec2, c: Vec2| -> Option<(Vec2, f32)> {
        let d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
        if d.abs() < 1e-6 {
            return None;
        }
        let (a2, b2, c2) = (a.length_squared(), b.length_squared(), c.length_squared());
        let centre = Vec2::new(
            (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d,
            (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d,
        );
        Some((centre, centre.distance(a)))
    };
    let mut best: Option<(Vec2, Vec<Vec2>)> = None;
    for _ in 0..400 {
        let Some((centre, radius)) = circle(rim[rnd(rim.len())], rim[rnd(rim.len())], rim[rnd(rim.len())]) else { continue };
        if !(40.0..=400.0).contains(&radius) || centre.distance(near) > off_axis_limit(radius) {
            continue;
        }
        let inliers = on_circle(rim, centre, radius);
        if best.as_ref().is_none_or(|(_, b)| inliers.len() > b.len()) {
            best = Some((centre, inliers));
        }
    }
    best
}

/// Least-squares circle through `points` (distance to the circle), starting from `centre`.
fn refine_circle(points: &[Vec2], mut centre: Vec2) -> (Vec2, f32) {
    let mean_radius = |centre: Vec2| points.iter().map(|q| q.distance(centre)).sum::<f32>() / points.len() as f32;
    for _ in 0..10 {
        let radius = mean_radius(centre);
        let (mut gx, mut gy) = (0f64, 0f64);
        let (mut h00, mut h01, mut h11) = (0f64, 0f64, 0f64);
        for q in points {
            let (dx, dy) = ((q.x - centre.x) as f64, (q.y - centre.y) as f64);
            let r = (dx * dx + dy * dy).sqrt().max(1e-6);
            let res = r - radius as f64;
            let (jx, jy) = (-dx / r, -dy / r);
            h00 += jx * jx;
            h01 += jx * jy;
            h11 += jy * jy;
            gx += jx * res;
            gy += jy * res;
        }
        let det = h00 * h11 - h01 * h01;
        if det.abs() < 1e-12 {
            break;
        }
        centre.x += ((-h11 * gx + h01 * gy) / det) as f32;
        centre.y += ((h01 * gx - h00 * gy) / det) as f32;
    }
    (centre, mean_radius(centre))
}

fn circle_rms(points: &[Vec2], centre: Vec2, radius: f32) -> f32 {
    (points.iter().map(|q| (q.distance(centre) - radius).powi(2)).sum::<f32>() / points.len() as f32).sqrt()
}

/// Centre and radius of the turntable disc's rim in plane coordinates, from the outermost points
/// of its layer as seen from the object's centroid `near` (the disc top itself is a filled
/// annulus, only its rim lies on the circle). Accepted only with enough rim points spanning most
/// of the circle, within 60 mm of the centroid: a filled plane (no disc found) must not produce a
/// spurious circle.
///
/// The gaps this leaves in the rim of a disc the object stands beside the middle of count as
/// missing rim (see [`disc_rim_fit`]). Feature, Color and laser passes still use it.
fn disc_circle_fit(layer: &[Vec2], near: Vec2) -> Option<(Vec2, f32)> {
    if layer.len() < 400 {
        return None;
    }
    let rim = outermost_points(layer, near, 0.0..f32::INFINITY);
    if rim.len() < 40 {
        return None;
    }
    let (centre, inliers) = rim_circle(&rim, near, |_| 60.0)?;
    // A short arc cannot fix a centre.
    let mut seen = [false; RIM_DIRECTIONS];
    inliers.iter().for_each(|q| seen[rim_direction(*q - centre)] = true);
    if seen.iter().filter(|s| **s).count() < RIM_DIRECTIONS / 2 {
        return None;
    }
    let (centre, radius) = refine_circle(&inliers, centre);
    (centre.distance(near) <= 60.0 && circle_rms(&inliers, centre, radius) <= 2.0).then_some((centre, radius))
}

/// As [`disc_circle_fit`], for a densely sampled layer, with the rim counted from the disc's own
/// centre: the layer has to end on the circle in at least half of the directions around it.
///
/// The object can stand 35 mm off the axis, and directions evenly spaced around it crowd on the
/// near side of the rim and leave gaps on the far side. Those gaps counted as missing rim, and the
/// noise of the frame decided whether a disc with two thirds of its rim in view was found or the
/// plane stayed on the table under it (2026-12-22).
fn disc_rim_fit(layer: &[Vec2], near: Vec2) -> Option<(Vec2, f32)> {
    if layer.len() < 400 {
        return None;
    }
    let rim = outermost_points(layer, near, 0.0..f32::INFINITY);
    if rim.len() < 40 {
        return None;
    }
    // The object stands near the axis: within 60 mm, on a disc of more than 100 mm radius within
    // 60 % of it (a broad part shows its near side only, which moves the centroid).
    let off_axis_limit = |radius: f32| (0.6 * radius).max(60.0);
    let (centre, mut inliers) = rim_circle(&rim, near, off_axis_limit)?;
    if inliers.len() < RIM_DIRECTIONS / 4 {
        return None;
    }
    let (mut centre, mut radius) = refine_circle(&inliers, centre);
    for _ in 0..3 {
        inliers = on_circle(&outermost_points(layer, centre, radius - 2.0 * RIM_TOLERANCE_MM..radius + RIM_GAP_MM), centre, radius);
        if inliers.len() < RIM_DIRECTIONS / 2 {
            return None;
        }
        (centre, radius) = refine_circle(&inliers, centre);
    }
    (centre.distance(near) <= off_axis_limit(radius) && circle_rms(&inliers, centre, radius) <= 2.0).then_some((centre, radius))
}

/// A turntable disc found above the plane: the height of its top, and its rim in plane coordinates.
struct DiscLayer {
    top: f32,
    circle: (Vec2, f32),
}

/// A disc's top lies at most this high over the plane: a disc stands on the table, a shoulder high
/// on the part does not.
const MAX_DISC_TOP_MM: f32 = 40.0;

/// Looks for the turntable disc in the object's cluster (`heights` above the plane, ascending;
/// `centroid` in plane coordinates): a thin, dominant layer of constant height low in the cluster
/// (curved object surfaces spread over many heights), with enough of the cluster standing on it,
/// low over the plane and with a circular rim. Feature, Color and laser passes.
fn dominant_disc(heights: &[f32], centroid: Vec2, margin: f32, layer_at: &dyn Fn(f32) -> Vec<Vec2>) -> Option<DiscLayer> {
    let n = heights.len();
    let median = heights[n / 2];
    let mut bins: HashMap<i32, usize> = HashMap::new();
    // `<= median`, not `<`: when the disc top dominates the cluster (a single small object
    // on a large disc) its layer sits exactly at the median height, and the strict
    // inequality missed it — the plane stayed on the table below the disc, the cylinder
    // grew to the disc's extent and fused the disc top and a band of wall (simulator
    // single-vase scene: radius 199 mm instead of ~90). The guards below (peak share,
    // layer share, enough standing above) still require a dominant thin layer.
    for h in heights.iter().filter(|h| **h <= median) {
        *bins.entry(h.floor() as i32).or_default() += 1;
    }
    let (&bin, &peak) = bins.iter().max_by_key(|(b, c)| (**c, -**b))?;
    let centre = bin as f32 + 0.5;
    let layer: Vec<f32> = heights.iter().copied().filter(|h| (h - centre).abs() <= 1.5).collect();
    let top = layer.iter().sum::<f32>() / layer.len() as f32;
    // Raising the plane cuts what lies below it (review L2): a dominant flat layer is not
    // necessarily the disc, it can be a part shoulder well above the table, or a layer whose rim
    // no circle fits.
    // Standing share 25 %, not 30 %: a single small object on a large disc stands at ~28 % of
    // the cluster (simulator single-vase scene) and was refused.
    let standing = heights.iter().filter(|h| **h > top + margin).count();
    if peak * 10 < n || layer.len() * 4 < n || standing * 4 < n || top > MAX_DISC_TOP_MM {
        return None;
    }
    disc_circle_fit(&layer_at(top), centroid).map(|circle| DiscLayer { top, circle })
}

/// As [`dominant_disc`], for dense depth placed by markers. The lowest flat layer decides,
/// whatever comes of it: a round part lying on the disc has the disc under it. The plane itself
/// may be the disc's top already. With `any` the layer need not dominate the cluster: the turning
/// stickers judge the result.
fn lowest_disc(heights: &[f32], centroid: Vec2, margin: f32, layer_at: &dyn Fn(f32) -> Vec<Vec2>, any: bool) -> Option<DiscLayer> {
    // The plane found first is the disc itself when it fills most of the view.
    if let Some(circle) = disc_rim_fit(&layer_at(0.0), centroid) {
        return Some(DiscLayer { top: 0.0, circle });
    }
    let n = heights.len();
    let between = |low: f32, high: f32| heights.partition_point(|h| *h <= high) - heights.partition_point(|h| *h < low);
    // A layer is 3 mm around a peak of the 1 mm height histogram that holds 5 % of the cluster;
    // walls and round surfaces stay below that.
    let bins: Vec<usize> = (0..MAX_DISC_TOP_MM as usize + 3).map(|b| between(b as f32, (b as f32 + 1.0).next_down())).collect();
    let (from, count, peak) = (0..bins.len()).find_map(|b| {
        let around = &bins[b.saturating_sub(2)..(b + 3).min(bins.len())];
        let low = b as f32 - 1.0;
        let count = between(low, low + 3.0);
        (around.iter().all(|c| *c <= bins[b]) && count * 20 >= n).then(|| (heights.partition_point(|h| *h < low), count, bins[b]))
    })?;
    let top = heights[from..from + count].iter().sum::<f32>() / count as f32;
    let standing = n - heights.partition_point(|h| *h <= top + margin);
    let dominant = peak * 10 >= n && count * 4 >= n && standing * 4 >= n;
    if top > MAX_DISC_TOP_MM || standing < 50 || !(dominant || any) {
        return None;
    }
    disc_rim_fit(&layer_at(top), centroid).map(|circle| DiscLayer { top, circle })
}

/// A disc that only the strict search finds is used from this radius on, mm.
const WIDE_DISC_RADIUS_MM: f32 = 95.0;
/// Added to the radius of the body under a disc's top, mm: enough for the noise of its side, and
/// little of the still table around it.
const BASE_MARGIN_MM: f32 = 5.0;
/// What lies beside a disc this low over the support is no part of it (a cable, tape), mm.
const LYING_MM: f32 = 10.0;

/// The body under the top of a round layer ([`RegionBase`]). `points`: (plane coordinates, height
/// over the top) of the object's cluster, or of all points if the top is the plane found first;
/// `top`: the height of the top over that plane.
fn body_under(points: &[(Vec2, f32)], circle: (Vec2, f32), top: f32, margin: f32) -> Option<RegionBase> {
    let (centre, disc) = circle;
    let around = |q: Vec2| q.distance(centre);
    let depth_mm = if top > 0.0 {
        top
    } else {
        // The lowest thing seen at the body or right beside it.
        let mut low: Vec<f32> = points.iter().filter(|(q, h)| *h < -margin && around(*q) <= disc + BASE_MARGIN_MM).map(|(_, h)| -h).collect();
        if low.len() < 30 {
            return None;
        }
        low.sort_by(f32::total_cmp);
        low[low.len() * 98 / 100]
    };
    // A body wider than its flat top: a skirt, a handle below a lid. (Lone noisy points are not in
    // the cluster; two more are left out here.)
    let mut wide: Vec<f32> = points.iter()
        .filter(|(_, h)| top > 0.0 && (LYING_MM - top..-margin).contains(h))
        .map(|(q, _)| around(*q))
        .filter(|r| *r > disc + RIM_TOLERANCE_MM)
        .collect();
    wide.sort_by(f32::total_cmp);
    let widest = if wide.len() >= 5 { wide[wide.len() - 3] } else { disc };
    Some(RegionBase { depth_mm, radius_mm: widest + BASE_MARGIN_MM })
}

/// How a pass looks for its region.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Search {
    /// Feature/Color passes: nothing checks the region later, so the support must be in view.
    Support,
    /// Marker passes with laser lines: a few sparse stripes.
    Lines,
    /// Marker passes with dense depth. The turning stickers check the region later
    /// ([`DepthSource::review_region`]).
    Dense,
    /// The same, for a region the stickers judge before it is used: any disc with a verified rim
    /// will do.
    Judged,
}

/// What [`estimate_region`] found, plus the visible radial extent it was measured from
/// (the laser floor and the disc-fitted radius need it after the fact).
struct RegionEstimate {
    region: TurntableRegion,
    extent_mm: f32,
    disc_radius_mm: Option<f32>,
    /// The tight disc-centred radius for the object-frame (Feature/Color) crop,
    /// when it differs from `region.radius_mm` (the floored sensor-frame radius
    /// for the Marker zone/crop, review H1 run 2): the floored radius admits the
    /// wall behind a large part and breaks re-location purity there, so the
    /// object-frame crop keeps the tight value and grows from evidence.
    tight_radius_mm: Option<f32>,
}

/// Voxels in which surface is followed from a support downwards, mm: above the spacing of the
/// pooled points.
const HANG_CELL_MM: f32 = 8.0;
/// Surface this far under the plane margin hangs below a support. The front of a face tilted towards
/// the scanner is only a couple of centimetres high.
const HANG_DEPTH_MM: f32 = 8.0;
/// A support with a twelfth of its own point count hanging below it is none. The faces taken for one
/// in the simulator had 10 to 40 %, the supports of the tests 5 % at most.
const HANG_SHARE: usize = 12;
/// A floor under a support is level with it within this and holds this share (in %) of what is seen
/// below. In the simulator a floor is under 1 degree off and holds a third (beside a tall plate's
/// front) or more. The planes found through the part's own sides under a sloped face are 2.3 degrees
/// off and more and hold a quarter at most.
const FLOOR_TILT_DEG: f32 = 2.0;
const FLOOR_SHARE_PERCENT: usize = 30;

/// A support lies below the part it carries. A sloped face of a part, with a knob or a cap on it,
/// has the part's sides hanging from its edges, also where these are far from what stands on it
/// (2026-12-31). A support is level with the floor under it: where one is seen, what hangs below
/// is the support's own body (a turntable's housing, the sides of a plate) and says nothing. So
/// does what lies outside a round rim.
///
/// Counted: points deeper than [`HANG_DEPTH_MM`] that hang together with the part of the support
/// under the object (`footprint`: centre and radius in plane coordinates), against the points of
/// that part ([`HANG_SHARE`]).
fn surface_hangs_below(points: &[Vec3], support: Plane, margin: f32, footprint: (Vec2, f32), rim: Option<(Vec2, f32)>) -> bool {
    let normal = support.normal;
    let u_axis = normal.any_orthonormal_vector();
    let v_axis = normal.cross(u_axis);
    let flat = |p: Vec3| Vec2::new(u_axis.dot(p), v_axis.dot(p));
    let (foot, radius) = footprint;

    // The patch of the support the object stands on, out to where it ends.
    let inliers: Vec<Vec3> = points.iter().copied().filter(|&p| support.abs_distance(p) <= REGION_INLIER_MM).collect();
    let cell = |q: Vec2| [(q.x / HANG_CELL_MM).floor() as i32, (q.y / HANG_CELL_MM).floor() as i32];
    let mut occupancy: HashMap<[i32; 2], usize> = HashMap::new();
    for &p in &inliers {
        *occupancy.entry(cell(flat(p))).or_default() += 1;
    }
    let CellComponents { label, .. } = cell_components(&occupancy, 2, 1);
    let under: std::collections::HashSet<usize> = inliers.iter()
        .filter(|&&p| flat(p).distance_squared(foot) <= radius * radius)
        .filter_map(|&p| label.get(&cell(flat(p))).copied())
        .collect();
    let patch: Vec<Vec3> = inliers.iter().copied().filter(|&p| label.get(&cell(flat(p))).is_some_and(|l| under.contains(l))).collect();
    if patch.is_empty() {
        return false;
    }
    // What is farther away than the patch is behind it, not under it.
    let far_y = patch.iter().map(|p| p.y).fold(f32::NEG_INFINITY, f32::max);
    let below: Vec<Vec3> = points.iter().copied().filter(|&p| support.distance(p) < -margin && p.y <= far_y).collect();
    let deep = |p: Vec3| support.distance(p) < -(margin + HANG_DEPTH_MM);
    if below.iter().filter(|p| deep(**p)).count() < 50 {
        return false;
    }
    let level = PlaneSearch {
        iterations: 100,
        inlier_mm: 2.0,
        orientation: NormalOrientation::Along(normal),
        prefer: Some((normal, FLOOR_TILT_DEG.to_radians().cos())),
        ..PlaneSearch::default()
    };
    let is_level = |n: Vec3| n.dot(normal) >= FLOOR_TILT_DEG.to_radians().cos();
    if ransac_plane(&below, None, &level).is_some_and(|c| c.preferred && c.inliers >= 100 && c.inliers * 100 >= below.len() * FLOOR_SHARE_PERCENT && is_level(c.plane.normal)) {
        return false;
    }

    // A round rim marks a platter: what lies outside it stands beside the platter.
    let rim = rim.or_else(|| disc_circle_fit(&patch.iter().map(|&p| flat(p)).collect::<Vec<_>>(), foot));
    let voxel = |p: Vec3| (p / HANG_CELL_MM).floor().as_ivec3();
    let mut under_it: HashMap<glam::IVec3, Vec<Vec3>> = HashMap::new();
    for &p in &below {
        under_it.entry(voxel(p)).or_default().push(p);
    }
    let around = |c: glam::IVec3| (-1..=1).flat_map(move |x| (-1..=1).flat_map(move |y| (-1..=1).map(move |z| c + glam::IVec3::new(x, y, z))));
    // From the patch downwards, through surface that touches.
    let mut open: Vec<glam::IVec3> = patch.iter().flat_map(|&p| around(voxel(p))).collect();
    let mut hanging = 0;
    while let Some(c) = open.pop() {
        let Some(found) = under_it.remove(&c) else { continue };
        hanging += found.iter().filter(|&&p| deep(p)).filter(|&&p| {
            rim.is_none_or(|(centre, r)| {
                let distance = flat(p).distance(centre);
                distance < r - 2.5 || (distance <= r && support.distance(p) < -40.0)
            })
        }).count();
        open.extend(around(c));
    }
    let hangs = hanging >= 50 && hanging * HANG_SHARE >= patch.len();
    if hangs {
        log::info!("turntable: support rejected, surface hangs below it ({hanging} points, {} on the support)", patch.len());
    }
    hangs
}

/// Finds the turntable plane and the object on it in pooled sensor-frame points.
pub fn estimate_region(points: &[Vec3], config: &TurntableConfig) -> Option<TurntableRegion> {
    estimate_region_detailed(points, points, config, Search::Support).map(|e| e.region)
}

const REGION_INLIER_MM: f32 = 1.0;
/// Points of a frame the plane and the object are looked for in.
const POOL_POINTS: usize = 6000;
/// Points of a frame the rim of the disc is looked for in ([`Search::Dense`]). The plane needs few
/// points; the rim shows only in the outermost ones, and among 6000 points they lie up to 5 mm
/// inside it.
const RIM_POOL_POINTS: usize = 60_000;
const SUPPORT_CLEARANCE_MM: f32 = 15.0;

/// `points`: what the plane and the object are found in; `rim_points`: the same frames, sampled
/// more densely, for the rim of the disc (used by the dense searches only).
fn estimate_region_detailed(points: &[Vec3], rim_points: &[Vec3], config: &TurntableConfig, how: Search) -> Option<RegionEstimate> {
    let require_support = how == Search::Support;
    if points.len() < 500 {
        return None;
    }
    // 1. Plane: RANSAC, preferring planes whose normal points up in the sensor frame, oriented
    //    towards the sensor (origin): the object side. Then refined on all inliers.
    // 1 mm, not 2: a turntable disc a few mm above the table, seen at a grazing angle, let a
    // plane tilted by ~2 degrees through both collect more points within 2 mm than either plane
    // (simulator turntable scene, 2026-11-28); the depth noise of a plane is ~0.25 mm RMS.
    let sample: Vec<Vec3> = points.iter().step_by((points.len() / 4000).max(1)).copied().collect();
    // Marker-assisted modes retain their configurable search. For an automatic
    // crop without marker evidence, a 22-degree tilted vertical face is too steep.
    let min_up = if require_support { config.min_up.max(0.5) } else { config.min_up };
    let search = PlaneSearch {
        iterations: 400,
        inlier_mm: REGION_INLIER_MM,
        orientation: NormalOrientation::TowardsPoint(Vec3::ZERO),
        prefer: Some((Vec3::Z, min_up)),
        seed: 0x9e37_79b9,
        ..PlaneSearch::default()
    };
    let fit = |samples: &[Vec3], search: &PlaneSearch| {
        let candidate = ransac_plane(samples, None, search)?;
        if require_support && (candidate.inliers < 50 || candidate.inliers * 10 < sample.len()) {
            return None;
        }
        let plane = refine_plane(points, candidate.plane, &[REGION_INLIER_MM; 2])?;
        if require_support && plane.normal.z < min_up {
            if region_on_plane(points, rim_points, config, how, plane).is_some() {
                log::info!("turntable: support rejected on tilt alone (up component {:.2}, need {:.2})", plane.normal.z, min_up);
            }
            return None;
        }
        (!require_support || candidate.preferred).then_some(plane)
    };
    let plane = fit(&sample, &search)?;
    let region = region_on_plane(points, rim_points, config, how, plane);
    if region.is_some() || !require_support {
        return region;
    }

    // A broad part top can outvote the visible platter. Try a distinctly lower,
    // nearly parallel plane with the same inlier threshold against the full sample.
    let clearance = config.plane_margin_mm + SUPPORT_CLEARANCE_MM;
    let lower: Vec<_> = sample.iter().copied().filter(|&p| plane.distance(p) < -clearance).collect();
    if lower.len() < 50 || lower.len() * 10 < sample.len() {
        return None;
    }
    let parallel = 10.0_f32.to_radians().cos();
    let lower_plane = fit(&lower, &PlaneSearch { prefer: Some((plane.normal, parallel)), ..search })?;
    if lower_plane.normal.dot(plane.normal) < parallel {
        return None;
    }
    region_on_plane(points, rim_points, config, how, lower_plane)
}

fn region_on_plane(points: &[Vec3], rim_points: &[Vec3], config: &TurntableConfig, how: Search, plane: Plane) -> Option<RegionEstimate> {
    let require_support = how == Search::Support;
    let normal = plane.normal;
    let mut offset = -plane.d;

    // 2. Object: points above the plane, clustered on a grid in plane coordinates, starting from
    //    the one nearest the optical axis (the user aims at the object).
    let margin = config.plane_margin_mm;
    let above: Vec<(Vec3, f32)> = points
        .iter()
        .map(|p| (*p, normal.dot(*p) - offset))
        .filter(|(_, h)| *h > margin && *h < 1000.0)
        .collect();
    if above.len() < 100 {
        return None;
    }
    let u_axis = normal.any_orthonormal_vector();
    let v_axis = normal.cross(u_axis);
    let flat = |p: Vec3| Vec2::new(u_axis.dot(p), v_axis.dot(p));
    const CELL_MM: f32 = 5.0;
    let cell = |q: Vec2| [(q.x / CELL_MM).floor() as i32, (q.y / CELL_MM).floor() as i32];
    let mut occupancy: HashMap<[i32; 2], usize> = HashMap::new();
    for (p, _) in &above {
        *occupancy.entry(cell(flat(*p))).or_default() += 1;
    }
    // Connected components of occupied cells. Gaps of up to one empty cell are bridged: parts of
    // one object often do not touch in view (occlusion, dropped silhouette pixels), while the
    // background is usually further away. Cells with a single point are noise and bridge nothing.
    let CellComponents { label: component, sizes } = cell_components(&occupancy, 2, 2);
    // The object: the user aims at it, and it stands in front of any background. Among the
    // sizeable components (at least 5 % of the points above the plane) reaching within 15 degrees
    // of the optical axis, take the nearest one (median distance); failing that, the component
    // closest to the axis.
    let off_axis = |p: Vec3| (p.x * p.x + p.z * p.z).sqrt() / p.y.max(1e-3);
    let mut per_component: Vec<(f32, Vec<f32>)> = vec![(f32::MAX, Vec::new()); sizes.len()];
    for (p, _) in above.iter().filter(|(p, _)| p.y > 1.0) {
        if let Some(&id) = component.get(&cell(flat(*p))) {
            per_component[id].0 = per_component[id].0.min(off_axis(*p));
            per_component[id].1.push(p.length());
        }
    }
    let min_size = above.len() / 20;
    let near_axis = 15f32.to_radians().tan();
    let chosen = (0..sizes.len())
        .filter(|&id| sizes[id] >= min_size.max(20) && per_component[id].0 <= near_axis)
        .min_by(|&a, &b| median(&mut per_component[a].1.clone()).total_cmp(&median(&mut per_component[b].1.clone())))
        .or_else(|| (0..sizes.len()).min_by(|&a, &b| per_component[a].0.total_cmp(&per_component[b].0)))?;
    let mut object: Vec<(Vec3, f32)> =
        above.iter().filter(|(p, _)| component.get(&cell(flat(*p))) == Some(&chosen)).copied().collect();
    if object.len() < 50 {
        return None;
    }

    // 3. A turntable disc standing on the table: raise the plane to its top.
    let mut heights: Vec<f32> = object.iter().map(|(_, h)| *h).collect();
    heights.sort_by(f32::total_cmp);
    let centroid = object.iter().map(|(p, _)| flat(*p)).sum::<Vec2>() / object.len() as f32;
    let layer_of = |from: &[Vec3], top: f32| -> Vec<Vec2> { from.iter().filter(|p| (normal.dot(**p) - offset - top).abs() <= 2.0).map(|p| flat(*p)).collect() };
    let dense = matches!(how, Search::Dense | Search::Judged);
    let disc = if dense {
        lowest_disc(&heights, centroid, margin, &|top| layer_of(rim_points, top), how == Search::Judged)
    } else {
        dominant_disc(&heights, centroid, margin, &|top| layer_of(points, top))
    };
    let mut disc_fit = None;
    let mut base = None;
    if let Some(DiscLayer { top, circle }) = disc {
        if dense {
            let over_top = |(p, h): &(Vec3, f32)| (flat(*p), h - top);
            let seen: Vec<(Vec2, f32)> = if top > 0.0 {
                object.iter().map(over_top).collect()
            } else {
                points.iter().map(|p| (*p, normal.dot(*p) - offset)).filter(|(_, h)| *h < -margin).map(|p| over_top(&p)).collect()
            };
            base = body_under(&seen, circle, top, margin);
        }
        offset += top;
        disc_fit = Some(circle);
        object = object.into_iter().map(|(p, h)| (p, h - top)).filter(|(_, h)| *h > margin).collect();
    }

    if require_support {
        // The low visible part of the object must approach a two-dimensional support
        // patch. The footprint centre can sit under an opaque part, so check the
        // distance from exposed low samples to the plane inliers.
        const CONTACT_MM: f32 = 25.0;
        let mut base = Vec::new();
        let mut base_far_y = f32::NEG_INFINITY;
        for &(p, h) in &object {
            if h <= margin + 20.0 {
                base.push(flat(p));
                base_far_y = base_far_y.max(p.y);
            }
        }
        if base.len() < 10 {
            return None;
        }
        let foot = base.iter().sum::<Vec2>() / base.len() as f32;
        let radius = base.iter().map(|p| p.distance(foot)).fold(0.0, f32::max) + CONTACT_MM;
        let near_footprint = |p: Vec2| p.distance_squared(foot) <= radius * radius;

        // A box top can have a cap or a nearby wall above it, with the box body
        // clearly below. Compare that nearby foreground with inliers to the original
        // plane. Allow shallow dips, including a thin platter's skirt.
        let below: Vec<_> = points.iter().filter_map(|&p| {
            let h = plane.distance(p);
            if p.y > base_far_y + CONTACT_MM || h >= -(margin + SUPPORT_CLEARANCE_MM) {
                return None;
            }
            let q = flat(p);
            near_footprint(q).then_some((q, h))
        }).collect();
        if below.len() >= 50 {
            let inliers: Vec<_> = points.iter().filter(|&&p| plane.abs_distance(p) <= REGION_INLIER_MM)
                .map(|&p| flat(p)).collect();
            let local_count = inliers.iter().filter(|&&p| near_footprint(p)).count();
            if below.len() * 10 >= local_count {
                // A verified circular rim identifies the concentric skirt and the desk
                // outside it. Foreground inside that rim can still veto the support.
                let rim = disc_circle_fit(&inliers, foot);
                let interior = rim.map_or(below.len(), |(center, radius)| {
                    below.iter().filter(|&&(p, h)| {
                        let distance = p.distance(center);
                        distance < radius - 2.5 || (distance <= radius && h < -40.0)
                    }).count()
                });
                if interior >= 50 && interior * 10 >= local_count {
                    return None;
                }
                if disc_fit.is_none() && (offset + plane.d).abs() <= REGION_INLIER_MM {
                    disc_fit = rim;
                }
            }
        }

        let support: Vec<_> = points.iter()
            .filter(|p| (normal.dot(**p) - offset).abs() <= REGION_INLIER_MM)
            .map(|&p| flat(p))
            .filter(|&p| near_footprint(p))
            .collect();
        if !config.trust_any_support && surface_hangs_below(points, Plane { normal, d: -offset }, margin, (foot, radius), disc_fit) {
            return None;
        }
        base.sort_unstable_by(|a, b| a.x.total_cmp(&b.x));
        let near_base = |p: Vec2| {
            let start = base.partition_point(|b| b.x < p.x - CONTACT_MM);
            base[start..].iter().take_while(|b| b.x <= p.x + CONTACT_MM)
                .any(|b| b.distance_squared(p) <= CONTACT_MM * CONTACT_MM)
        };
        if support.len() < 30 || support.iter().filter(|&&p| near_base(p)).take(5).count() < 5 {
            return None;
        }
        let mean = support.iter().sum::<Vec2>() / support.len() as f32;
        let (xx, yy, xy) = support.iter().map(|p| *p - mean).fold((0.0, 0.0, 0.0), |(xx, yy, xy), p| {
            (xx + p.x * p.x, yy + p.y * p.y, xy + p.x * p.y)
        });
        let minor_variance = (xx + yy - (xx - yy).hypot(2.0 * xy)) / (2.0 * support.len() as f32);
        if minor_variance < 25.0 {
            return None;
        }
    }

    // 4. Cylinder around the object. Its axis is the turntable's: when the disc itself was
    //    found (step 3), fit its rim circle and centre the cylinder there — the object
    //    centroid can sit 10-25 mm off the axis, and an off-axis cylinder, cropped in the
    //    object frame as the part turns, sweeps a band of static background (the wall
    //    behind it) into the volume once per turn. On the true axis the object-frame crop
    //    keeps exactly the points the sensor-frame crop kept (height and radius from the
    //    axis are rotation invariants), and still follows the object when the scanner moves.
    let centroid_2d = object.iter().map(|(p, _)| flat(*p)).sum::<Vec2>() / object.len() as f32;
    let centred_on_disc = disc_fit.is_some();
    let centre_2d = disc_fit.map_or(centroid_2d, |(c, _)| c);
    let mut radii: Vec<f32> = object.iter().map(|(p, _)| (flat(*p) - centre_2d).length()).collect();
    radii.sort_by(f32::total_cmp);
    let extent = radii[(radii.len() * 98 / 100).min(radii.len() - 1)];
    let mut tops: Vec<f32> = object.iter().map(|(_, h)| *h).collect();
    tops.sort_by(f32::total_cmp);
    let top = tops[(tops.len() * 98 / 100).min(tops.len() - 1)];
    if require_support && top <= margin + 5.0 {
        return None;
    }
    // On the disc's true axis the object's radial extent is rotation-invariant, so a tight
    // factor suffices — and it matters: the generous factor's cylinder (extent 115 mm →
    // 198 mm radius in the simulator scene) sweeps the static wall behind the turntable
    // into the crop, whose points then anchor ICP to the static scene and lag the turn
    // until tracking diverges at fast sway (measured: 30°/45-frame sway lost at frame 63
    // with radius 172 mm, tracked throughout at ~123 mm, the wall at 160 mm excluded).
    // Around an unfitted centroid the generous factor still covers the centre offset and
    // the unseen side.
    let (radius, tight_radius_mm) = match config.radius_mm {
        Some(r) => (r, None),
        None if centred_on_disc => {
            // Tight on the visible extent (the wall stays out), but never below the fitted
            // disc radius + margin: the extent comes only from the first frames' visible
            // points, and a part feature hidden then (handle, spout, arm reaching past the
            // visible body) must not be cut for the whole pass. The radius can still grow
            // during the pass (`TurntableFilter::observe_growth`).
            // Nor below what reaches further out under the disc's top.
            let disc_radius = disc_fit.map_or(0.0, |(_, r)| r);
            let below = base.map_or(0.0, |b: RegionBase| b.radius_mm);
            let tight = (extent * 1.15 + 10.0).max(disc_radius + DISC_RADIUS_MARGIN_MM).max(below).min(config.max_radius_mm);
            // The sensor-frame region keeps the pre-merge floor (extent x factor +
            // margin): it feeds the Marker split zone and the Marker-pass crop,
            // which must never shrink below what they had (review H1, run 2 — at
            // extent 90 on a 100 mm disc the tight value alone is 115 mm where the
            // floor was 160 mm). The object-frame Feature/Color crop keeps the
            // tight radius: at the floored radius the wall behind a large part
            // enters the crop and re-location's purity gates fail (measured on
            // the simulator recovery tests, run 2).
            let floor = extent * config.radius_factor + config.auto_margin_mm;
            (tight.max(floor).min(config.max_radius_mm), Some(tight))
        }
        None => {
            let r = (extent * config.radius_factor + config.auto_margin_mm).min(config.max_radius_mm);
            (r, None)
        }
    };
    let height = config.height_mm.unwrap_or(top + config.auto_margin_mm);
    let center = u_axis * centre_2d.x + v_axis * centre_2d.y + normal * offset;
    let base = base.map(|b: RegionBase| RegionBase { radius_mm: b.radius_mm.min(radius), ..b });
    Some(RegionEstimate { region: TurntableRegion { normal, offset, center, radius_mm: radius, height_mm: height, plane_margin_mm: margin, base }, extent_mm: extent, disc_radius_mm: disc_fit.map(|(_, r)| r), tight_radius_mm })
}

// Sparse laser stripes can fit a face of the part instead of the support. A consensus
// of static table stickers gives a lower bound even when the platter itself is invisible.
fn table_correction(mut r: TurntableRegion, scene: &[Vec3], cfg: &TurntableConfig) -> Option<TurntableRegion> {
    if scene.len() < 4 {
        return None;
    }
    let search = PlaneSearch {
        iterations: 64,
        inlier_mm: 1.0,
        orientation: NormalOrientation::TowardsPoint(Vec3::ZERO),
        ..Default::default()
    };
    let fit = ransac_plane(scene, None, &search)?;
    if fit.inliers < 4 || fit.inliers * 2 <= scene.len() {
        return None;
    }
    let plane = refine_plane(scene, fit.plane, &[1.0])?;
    // A broad face can be almost parallel to the table. Accept a lower
    // support only with a majority of at least six stickers, no competing
    // layer below it and a substantial gap to the depth cylinder's base.
    let lower = fit.inliers >= 6 && plane.normal.dot(r.center) + plane.d > 10.
        && scene.iter().all(|p| plane.normal.dot(*p) + plane.d >= -2.);
    let tilted = fit.inliers * 3 >= scene.len() * 2 && plane.normal.dot(r.normal) <= 30f32.to_radians().cos();
    if plane.normal.z < cfg.min_up || !(lower || tilted) {
        return None;
    }
    // A row of stickers constrains a line, not a plane. Require inliers
    // spanning at least 10 mm transverse to a long chord of the layout.
    let inliers: Vec<_> = scene.iter().copied().filter(|p| (plane.normal.dot(*p) + plane.d).abs() <= 1.).collect();
    let origin = *inliers.first()?;
    let chord = inliers.iter().map(|p| *p - origin).max_by(|a,b| a.length_squared().total_cmp(&b.length_squared()))?.normalize_or_zero();
    if !inliers.iter().any(|p| chord.cross(*p - origin).length() >= 10.) {
        return None;
    }
    let gap = plane.normal.dot(r.center) + plane.d;
    let inclination = plane.normal.angle_between(r.normal);
    r.normal = plane.normal;
    r.offset = -plane.d;
    r.center -= r.normal * r.height_of(r.center);
    if tilted {
        // Extents measured relative to a rejected wall have no meaning in this frame.
        r.radius_mm = cfg.radius_mm.unwrap_or(cfg.max_radius_mm);
        r.height_mm = cfg.height_mm.unwrap_or(cfg.max_radius_mm);
    } else {
        // A moderately inclined face with only a bare majority of table
        // stickers does not justify the full wall fallback. Preserve the
        // horizontal projection of the estimated cylinder instead. Its top
        // projects sideways by height * sin(angle) at every inclination —
        // at 15 degrees with an 80 mm height that is already ~21 mm — so
        // widen at all angles, not only above 15 degrees. Explicit radii
        // keep their original footprint.
        let old_height = r.height_mm;
        let old_radius = r.radius_mm;
        if cfg.radius_mm.is_none() {
            let extent = old_height * inclination.sin() + old_radius * inclination.cos();
            r.radius_mm = old_radius.max(extent).min(cfg.max_radius_mm);
        }
        // The ceiling must reach the uphill side of the old cylinder, which stands
        // h*cos(t) + r_old*sin(t) above the new base beside the gap — not just gap + h.
        r.height_mm = gap + old_height.max(old_height * inclination.cos() + old_radius * inclination.sin());
    }
    Some(r)
}

/// The region moved down to the plane of the `turning` markers below it, or `None` if there is no
/// such plane. For a region that stands on a flat face of the part instead of the turntable: the
/// stickers on the turntable then lie lower and turn all the same, most of them outside a radius
/// that was taken from the part. Everything the region held is still in it, and it reaches out to
/// those stickers: what lies between them turns. All in the tracker frame, with the scanner at
/// `sensor`.
fn lowered_to_markers(region: TurntableRegion, turning: &[Vec3], sensor: Vec3, config: &TurntableConfig) -> Option<TurntableRegion> {
    let low: Vec<Vec3> = turning.iter().copied()
        .filter(|p| region.height_of(*p) < -region.plane_margin_mm && in_plane_distance(&region, *p) <= config.max_radius_mm)
        .collect();
    let plane = marker_plane(&low, sensor)?;
    // One layer with nothing below it, and seen under about the same angle as before.
    if low.iter().any(|p| plane.distance(*p) < -2.0) || plane.normal.dot(region.normal) < 30f32.to_radians().cos() {
        return None;
    }
    let drop = plane.distance(region.center);
    let mut lower = TurntableRegion { normal: plane.normal, offset: -plane.d, height_mm: region.height_mm + drop, ..region };
    lower.center -= plane.normal * drop;
    // What still lies under the new plane.
    lower.base = region.base.map(|b| RegionBase { depth_mm: b.depth_mm - drop, ..b }).filter(|b| b.depth_mm > region.plane_margin_mm);
    if config.radius_mm.is_none() {
        // Leaning the cylinder moves its top sideways.
        let held = region.radius_mm.max(region.base.map_or(0.0, |b| b.radius_mm)) + region.height_mm * plane.normal.angle_between(region.normal).sin();
        let stickers = low.iter().filter(|p| plane.abs_distance(**p) <= 2.0).map(|p| in_plane_distance(&lower, *p)).fold(0.0, f32::max);
        lower.radius_mm = held.max(stickers.min(config.max_radius_mm));
    }
    Some(lower)
}

/// The plane through a majority (at least four) of `markers`, facing `sensor`. A row of stickers
/// gives a line, not a plane: the ones on it must span 10 mm across their longest chord.
fn marker_plane(markers: &[Vec3], sensor: Vec3) -> Option<Plane> {
    if markers.len() < 4 {
        return None;
    }
    let search = PlaneSearch { iterations: 64, inlier_mm: 1.0, orientation: NormalOrientation::TowardsPoint(sensor), ..Default::default() };
    let fit = ransac_plane(markers, None, &search)?;
    if fit.inliers < 4 || fit.inliers * 2 <= markers.len() {
        return None;
    }
    let plane = refine_plane(markers, fit.plane, &[1.0])?;
    let on: Vec<Vec3> = markers.iter().copied().filter(|p| plane.abs_distance(*p) <= 1.0).collect();
    let origin = *on.first()?;
    let chord = on.iter().map(|p| *p - origin).max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))?.normalize_or_zero();
    on.iter().any(|p| chord.cross(*p - origin).length() >= 10.0).then_some(plane)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::OnDeviceDepth;
    use glam::{Mat3, Quat};
    use scancraft_core::{DepthMap, PinholeIntrinsics, Transform};
    use scancraft_slam::{Tracker, TrackingState};

    const W: usize = 160;
    const H: usize = 128;
    const DISC_R: f32 = 100.0;
    const DISC_TOP: f32 = 15.0;

    /// Spheres (object frame: turntable axis = z, disc top at z = 15) making up the object.
    fn object() -> [(Vec3, f32); 3] {
        [
            (Vec3::new(24.0, 6.0, DISC_TOP + 24.0), 24.0),
            (Vec3::new(-12.0, -12.0, DISC_TOP + 17.0), 17.0),
            (Vec3::new(2.0, 26.0, DISC_TOP + 12.0), 12.0),
        ]
    }

    fn intrinsics() -> PinholeIntrinsics {
        PinholeIntrinsics { fx: 185.0, fy: 185.0, cx: 79.5, cy: 63.5 }
    }

    /// Sensor pose in the world (world <- sensor): 300 mm from the axis, looking 35 degrees down.
    fn sensor_pose() -> Transform {
        let target = Vec3::new(0.0, 0.0, 35.0);
        let elevation = 35f32.to_radians();
        let position = target + Vec3::new(0.0, -elevation.cos(), elevation.sin()) * 300.0;
        let forward = (target - position).normalize();
        let right = forward.cross(Vec3::Z).normalize();
        let up = right.cross(forward);
        Transform { rotation: Quat::from_mat3(&Mat3::from_cols(right, forward, up)), translation: position, scale: Vec3::ONE }
    }

    fn ray_sphere(o: Vec3, d: Vec3, c: Vec3, r: f32) -> Option<f32> {
        let oc = o - c;
        let (a, b, cc) = (d.dot(d), 2.0 * oc.dot(d), oc.dot(oc) - r * r);
        let disc = b * b - 4.0 * a * cc;
        (disc >= 0.0).then(|| (-b - disc.sqrt()) / (2.0 * a)).filter(|t| *t > 0.0)
    }

    /// Depth image of the scene with the turntable turned by `angle` (radians): table (z = 0), a
    /// back wall (y = 180), the disc and the object on it.
    fn render(angle: f32) -> DepthMap {
        render_scene(angle, false)
    }

    /// As [`render`], plus (when `handle`) a tab reaching 85 mm from the axis at object-frame
    /// angle +Y: hidden behind the body in the first frames, turning into view later.
    fn render_scene(angle: f32, handle: bool) -> DepthMap {
        let handle_spheres = [(Vec3::new(0.0, 72.0, DISC_TOP + 24.0), 13.0), (Vec3::new(0.0, 52.0, DISC_TOP + 24.0), 9.0)];
        render_with_extra(angle, if handle { &handle_spheres } else { &[] })
    }

    fn render_with_extra(angle: f32, extra: &[(Vec3, f32)]) -> DepthMap {
        let k = intrinsics();
        let pose = sensor_pose();
        let o = pose.translation;
        let to_object = Quat::from_rotation_z(-angle);
        let mut data = vec![0u16; W * H];
        for v in 0..H {
            for u in 0..W {
                // Unnormalised ray with unit forward component: the ray parameter is the depth.
                let d_sensor = Vec3::new((u as f32 - k.cx) / k.fx, 1.0, -(v as f32 - k.cy) / k.fy);
                let d = pose.rotation * d_sensor;
                let mut t = f32::MAX;
                if d.z < 0.0 {
                    t = t.min(-o.z / d.z); // table
                }
                if d.y > 0.0 {
                    t = t.min((180.0 - o.y) / d.y); // wall
                }
                // Disc top.
                if d.z < 0.0 {
                    let td = (DISC_TOP - o.z) / d.z;
                    let p = o + d * td;
                    if p.truncate().length() <= DISC_R {
                        t = t.min(td);
                    }
                }
                // Disc side (cylinder r = 100, 0 <= z <= 15).
                let (a, b, c) = (d.x * d.x + d.y * d.y, 2.0 * (o.x * d.x + o.y * d.y), o.x * o.x + o.y * o.y - DISC_R * DISC_R);
                let disc = b * b - 4.0 * a * c;
                if disc >= 0.0 {
                    let ts = (-b - disc.sqrt()) / (2.0 * a);
                    let z = o.z + d.z * ts;
                    if ts > 0.0 && (0.0..=DISC_TOP).contains(&z) {
                        t = t.min(ts);
                    }
                }
                let (oo, dd) = (to_object * o, to_object * d);
                for (c, r) in object() {
                    if let Some(ts) = ray_sphere(oo, dd, c, r) {
                        t = t.min(ts);
                    }
                }
                for &(c, r) in extra {
                    if let Some(ts) = ray_sphere(oo, dd, c, r) {
                        t = t.min(ts);
                    }
                }
                if t < 600.0 {
                    data[v * W + u] = (t * 100.0).round() as u16;
                }
            }
        }
        DepthMap::new(W as u32, H as u32, 0.01, data).with_intrinsics(k)
    }

    fn frame(i: u64, angle: f32) -> SensorFrame {
        let mut f = SensorFrame::new(i, i * 66);
        f.depth = Some(render(angle));
        f
    }

    const STEP: f32 = 0.035; // 2 degrees per frame

    fn simple_region() -> TurntableRegion {
        TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(0., 300., -50.),
            radius_mm: 50., height_mm: 80., plane_margin_mm: 3., base: None }
    }

    fn plain_filter(region: TurntableRegion) -> TurntableFilter {
        TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(region)
    }

    /// Measured table-marker motion beats the object-frame guess in `keeps`: marker passes
    /// keep the sensor-motion crop they always had, and a point the object volume (anchored
    /// 1000 mm away here) would refuse is kept by the motion-compensated sensor volume.
    #[test]
    fn measured_motion_beats_the_object_frame_guess() {
        let region = simple_region();
        let mut filter = plain_filter(region);
        let shifted = Transform::from_rotation_translation(Quat::IDENTITY, Vec3::X * 1000.);
        filter.object_region = Some(region_in_frame(region, &shifted));
        filter.set_tracker_lost(0);
        filter.set_predicted_pose(Some(Transform::default()));
        let p = region.center + Vec3::Z * 40.;
        assert!(!filter.object_region.unwrap().contains(p), "the object volume is somewhere else");
        filter.set_sensor_motion(Some(Transform::default()));
        assert!(filter.keeps(&region, p), "measured motion (identity) keeps the sensor-frame point");
        filter.set_sensor_motion(None);
        assert!(!filter.keeps(&region, p), "without motion the object-frame test applies");
        assert!(filter.object_volume().is_some());
        // Deferred (pose-led laser) filters never hand out an object volume.
        filter.defer_lines();
        assert!(filter.keeps(&region, p), "deferred lines fall back to the sensor volume, not the object guess (which refuses p)");
        filter.set_sensor_motion(Some(Transform::default()));
        assert!(filter.keeps(&region, p));
        assert!(filter.object_volume().is_none());
    }

    /// While lost the crop widens (and dead-reckons); it is never dropped, however long
    /// the loss (see the staged widening in `widened`: a dropped crop makes re-location's acceptance
    /// gates unreachable over the whole scene).
    #[test]
    fn lost_frames_widen_and_dead_reckon_never_skip_the_crop() {
        let region = simple_region();
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        let rz = |deg: f32| Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO);
        filter.set_tracker_lost(0);
        filter.set_predicted_pose(Some(rz(2.0)));
        filter.set_predicted_pose(Some(rz(4.0)));
        // A point 80 mm off-axis: outside the 50 mm radius, inside the widened one.
        let p = region.center + Vec3::X * 80. + Vec3::Z * 40.;
        assert!(!filter.keeps(&region, p));
        filter.set_tracker_lost(5);
        filter.set_predicted_pose(Some(rz(4.0))); // frozen tracker prediction while lost
        let angle = filter.reckon.current().unwrap().rotation.to_axis_angle().1.to_degrees();
        assert!((angle - 6.0).abs() < 0.01, "dead-reckoned one more 2 deg step, got {angle}");
        assert!(filter.keeps(&region, p), "radius widened by 5 lost frames");
        filter.set_tracker_lost(40);
        assert!(!filter.keeps(&region, Vec3::new(9999.0, 9999.0, 9999.0)), "crop never dropped, however long the loss");
        let (volume, _) = filter.object_volume().expect("volume while lost (widened)");
        assert!(volume.radius_mm >= region.radius_mm + 30.0 && volume.radius_mm < region.radius_mm + 60.0, "late-loss widening starts at 30 mm and grows with the reckoned step: {}", volume.radius_mm);
    }

    /// M2: after a long loss the tracker re-locates (unconfirmed): the crop must follow the
    /// re-located pose (not dead reckoning from before the loss) and stay widened, not
    /// skipped, so the confirming frame — the one that may fuse — is always cropped.
    #[test]
    fn unconfirmed_relocation_crops_at_the_relocated_pose() {
        let region = simple_region();
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        let rz = |deg: f32| Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO);
        filter.set_tracker_lost(0);
        filter.set_predicted_pose(Some(rz(2.0)));
        filter.set_predicted_pose(Some(rz(4.0)));
        // Long loss: dead reckoning would put the pose near 6 deg.
        filter.set_tracker_lost(40);
        filter.set_tracker_unconfirmed(true);
        filter.set_predicted_pose(Some(rz(70.0))); // the re-located pose
        let angle = filter.reckon.current().unwrap().rotation.to_axis_angle().1.to_degrees();
        assert!((angle - 70.0).abs() < 0.01, "crop follows the re-located pose, got {angle}");
        let (volume, _) = filter.object_volume().expect("volume while unconfirmed");
        assert!((volume.radius_mm - (region.radius_mm + UNCONFIRMED_WIDEN_MM)).abs() < 0.01, "widened by the unconfirmed margin: {}", volume.radius_mm);
        // A point on the object at the re-located pose is kept; a far static point is not.
        let on_object = region.center + Vec3::X * 70. + Vec3::Z * 40.;
        let sensor_pt = rz(70.0).inverse().transform_point3(on_object);
        assert!(filter.keeps(&region, sensor_pt), "object point kept at the re-located pose");
        assert!(!filter.keeps(&region, Vec3::new(9999.0, 0.0, 9999.0)), "static far point still cropped");
        // Confirmation lost again without a lock: back to lost widening (never skipped).
        filter.set_tracker_unconfirmed(false);
        filter.set_tracker_lost(41);
        assert!(!filter.keeps(&region, Vec3::new(9999.0, 0.0, 9999.0)), "still cropped while lost");
    }

    /// A volume found while locating gets its object anchor at the lock, and an anchor is
    /// dropped when the predicted pose goes away (a new tracker frame must not inherit it).
    #[test]
    fn a_pending_anchor_is_taken_at_the_lock_and_dropped_without_a_pose() {
        let region = simple_region();
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default());
        filter.region = Some(region);
        filter.set_predicted_pose(None);
        assert!(filter.object_region.is_none() && filter.pending_anchor);
        let lock = Transform::from_rotation_translation(Quat::from_rotation_z(0.3), Vec3::new(10.0, 20.0, 30.0));
        filter.set_tracker_lost(0);
        filter.set_predicted_pose(Some(lock));
        let anchored = filter.object_region.expect("anchored at the lock");
        assert!(anchored.center.distance(lock.transform_point3(region.center)) < 0.01);
        assert!(!filter.pending_anchor);
        filter.set_predicted_pose(None);
        assert!(filter.object_region.is_none(), "stale anchor dropped with the pose");
    }

    /// A pass continued with no platter in view: the platter that was handed over with the pass is
    /// kept, one only measured from its stored views is not. A pass whose platter was never in view
    /// was tracked without a cut and lost its place at once when it got one (2026-12-26).
    #[test]
    fn without_a_platter_in_view_only_a_known_one_is_kept() {
        let region = simple_region();
        for (known, placed_with_it) in [(true, false), (true, true), (false, false), (false, true)] {
            let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default());
            filter.using_pass_candidate = placed_with_it;
            if known {
                filter.set_pass_region(region);
            } else {
                filter.pass_region = Some(region);
            }
            filter.note_located(Transform::default());
            assert_eq!(filter.region.is_some(), known, "known {known}, placed with it {placed_with_it}");
            assert_eq!(filter.object_region.is_some(), known, "known {known}, placed with it {placed_with_it}");
        }
    }

    /// A continued pass must not cut off what the new session sees higher or further out than
    /// the pass's first frames did (2026-12-31).
    #[test]
    fn a_continued_pass_keeps_the_part_above_the_old_volume() {
        let pass = TurntableRegion { height_mm: 135., radius_mm: 100., ..simple_region() };
        let own = TurntableRegion { height_mm: 200., ..pass };
        // 170 mm above the plane, on the axis.
        let top = pass.center + Vec3::Z * 170.;
        for (label, own, placed_with_pass_cut) in
            [("own measured", Some(own), false), ("no own region", None, false), ("placed with the pass's cut", Some(pass), true)]
        {
            let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default());
            filter.region = own;
            filter.using_pass_candidate = placed_with_pass_cut;
            filter.set_pass_region(pass);
            filter.note_located(Transform::default());
            assert!(filter.region.unwrap().contains(top), "{label}: sensor volume");
            assert!(filter.object_region.unwrap().contains(top), "{label}: object volume");
            // A second lock (the place was lost and found again) keeps it.
            filter.set_predicted_pose(None);
            filter.note_located(Transform::default());
            assert!(filter.region.unwrap().contains(top), "{label}: sensor volume after a second lock");
        }
    }

    /// The sensor-frame radius that marker passes cut with stays the generous one; the object
    /// frame keeps the pass's platter radius.
    #[test]
    fn a_continued_pass_keeps_the_generous_sensor_radius() {
        let pass = TurntableRegion { height_mm: 135., radius_mm: 115., ..simple_region() };
        let own = TurntableRegion { radius_mm: 160., ..pass };
        let mut filter = plain_filter(own);
        filter.set_pass_region(pass);
        filter.note_located(Transform::default());
        filter.set_sensor_motion(Some(Transform::default()));
        let outer = pass.center + Vec3::X * 140. + Vec3::Z * 30.;
        assert!(filter.keeps(filter.region.as_ref().unwrap(), outer), "a point 140 mm out is kept");
        assert_eq!(filter.object_region.unwrap().radius_mm, 115.);
    }

    /// A ceiling raised because nothing measured it must not count as the part's size when the
    /// drift of a moving volume is estimated.
    #[test]
    fn a_raised_ceiling_does_not_widen_the_crop_of_a_loss() {
        let pass = TurntableRegion { height_mm: 135., radius_mm: 100., ..simple_region() };
        let drift = |own: Option<TurntableRegion>| {
            let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default());
            filter.region = own;
            filter.set_pass_region(pass);
            filter.note_located(Transform::default());
            let tilt = |deg: f32| Transform::from_rotation_translation(Quat::from_rotation_x(deg.to_radians()), Vec3::ZERO);
            filter.set_predicted_pose(Some(tilt(0.0)));
            filter.set_predicted_pose(Some(tilt(2.0)));
            filter.volume_drift_mm
        };
        // The same pose step, with the pass's own height measured again and with no own region.
        let measured = drift(Some(pass));
        let raised = drift(None);
        assert!((raised - measured).abs() < 0.01, "raised {raised} mm, measured {measured} mm");
    }

    #[test]
    fn the_disc_rim_fit_centres_on_the_disc_not_the_centroid() {
        let centre = Vec2::new(12.0, -7.0);
        let mut layer = Vec::new();
        for ix in -40..=40 {
            for iy in -40..=40 {
                let q = Vec2::new(ix as f32 * 3.0, iy as f32 * 3.0);
                if q.distance(centre) <= 100.0 {
                    layer.push(q);
                }
            }
        }
        let near = Vec2::ZERO; // the object centroid, ~14 mm off the axis
        let (fit, fit_radius) = disc_circle_fit(&layer, near).expect("a full disc rim fits");
        assert!(fit.distance(centre) < 2.0, "centre {fit:?} vs {centre:?}");
        assert!((fit_radius - 100.0).abs() < 3.0, "radius {fit_radius}");
        // A short arc cannot fix a centre.
        let arc: Vec<Vec2> = layer.iter().copied().filter(|q| {
            let a = (*q - centre).y.atan2(q.x - centre.x).to_degrees();
            (-40.0..=40.0).contains(&a)
        }).collect();
        assert!(disc_circle_fit(&arc, near).is_none(), "an 80-degree arc is refused");
        // A disc whose centre is beyond the 60 mm guard is refused, not fitted.
        let far: Vec<Vec2> = layer.iter().map(|q| *q + Vec2::new(68.0, 7.0)).collect();
        assert!(disc_circle_fit(&far, near).is_none(), "centre 80 mm from the centroid is refused");
        // Too few points altogether.
        assert!(disc_circle_fit(&layer[..100], near).is_none());
    }

    #[test]
    fn marker_lines_keep_the_same_part_when_scanner_and_platter_both_move() {
        let region = TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(0., 300., -50.),
            radius_mm: 50., height_mm: 80., plane_margin_mm: 3., base: None };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(region);
        filter.defer_lines();
        let tracker = scancraft_markers::MarkerTracker::new(Default::default());
        let seed = Transform::from_rotation_translation(Quat::IDENTITY, Vec3::X * 150.);
        let moved = Transform::from_rotation_translation(Quat::from_rotation_z(0.65), Vec3::X * 110.);
        for pose in [seed, crate::compose(&seed, &moved)] {
            let view = crate::compose(&pose.inverse(), &seed);
            let mut cloud = PointCloud::new();
            for p in [region.center, region.center + Vec3::Z * 40.] {
                cloud.push(scancraft_core::Point3D::new(view.transform_point3(p).to_array()));
            }
            let raw = cloud.clone();
            filter.crop_lines(&mut cloud, &tracker, pose);
            let fallback = filter.crop_unplaced_lines(&raw);
            assert_eq!(fallback.len(), 1);
            assert_eq!(fallback.points[0].position, cloud.points[0].position);
            assert_eq!(cloud.len(), 1);
            assert!(Vec3::from(cloud.points[0].position).distance(view.transform_point3(region.center + Vec3::Z * 40.)) < 0.01);
        }
    }

    #[test]
    fn late_fix_centres_manual_radius_on_seeded_platter() {
        let region = TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(45., 300., -50.),
            radius_mm: 50., height_mm: 80., plane_margin_mm: 3., base: None };
        let cfg = TurntableConfig { radius_mm: Some(50.), ..Default::default() };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150., 600.)), cfg).with_region(region);
        filter.defer_lines();
        let pose = Transform::from_rotation_translation(Quat::from_rotation_z(1.6), Vec3::X * 150.);
        let mut map = scancraft_markers::MarkerMap::new();
        for x in [-40., 40.] {
            for y in [260., 340.] {
                map.add(pose.transform_point3(Vec3::new(x, y, -50.)), 6.);
            }
        }
        // Two remote stickers must not pull the projected centre away.
        for x in [220., 245.] {
            map.add(pose.transform_point3(Vec3::new(x, 550., 100.)), 6.);
        }
        let tracker = scancraft_markers::MarkerTracker::with_fixed_map(Default::default(), map);
        let mut cloud = PointCloud::new();
        for x in [-49., 49., 55.] {
            cloud.push(scancraft_core::Point3D::new([x, 300., -10.]));
        }
        let raw = cloud.clone();
        let mut high = PointCloud::new();
        high.push(scancraft_core::Point3D::new([45., 300., 100.]));
        assert!(filter.crop_unplaced_lines(&high).is_empty());
        filter.crop_lines(&mut cloud, &tracker, pose);
        assert_eq!(cloud.points.iter().map(|p| p.position[0]).collect::<Vec<_>>(), [-49., 49.]);
        assert_eq!(filter.crop_unplaced_lines(&raw).len(), 2);
    }

    #[test]
    fn parallel_part_face_does_not_hide_the_lower_surface() {
        let face = TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(0., 300., -50.),
            radius_mm: 80., height_mm: 80., plane_margin_mm: 3., base: None };
        let mut scene: Vec<_> = (0..8).map(|i| Vec3::new((i%4) as f32 * 40., 200. + (i/4) as f32 * 150., -100.)).collect();
        let lower = table_correction(face, &scene, &Default::default()).unwrap();
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150., 600.)), Default::default()).with_region(face);
        filter.line_region = Some(lower);
        filter.platter = scene.iter().map(|p| *p + Vec3::Z * 50.).collect();
        // Fixed frames: markers on the face no longer veto the lowering (R2), and
        // they get the raised ceiling (R3). Unplaced frames feed ICP, so the veto
        // still applies there: the confirmed face plane and its height are kept.
        let volume = filter.line_volume(face, false);
        assert_eq!(volume.offset, face.offset, "unplaced keeps the confirmed plane for ICP");
        assert_eq!(volume.height_mm, face.height_mm);
        let volume = filter.line_volume(face, true);
        assert_eq!(volume.offset, lower.offset);
        assert_eq!(volume.height_mm, TurntableConfig::default().max_radius_mm);
        assert_eq!(lower.radius_mm, face.radius_mm);
        assert!((lower.height_mm - 130.).abs() < 0.01);
        assert!(lower.contains(Vec3::new(10., 300., -70.)));
        assert!(!lower.contains(scene[0]));
        let inclined = TurntableRegion { normal: Quat::from_rotation_x(28f32.to_radians()) * Vec3::Z, ..face };
        let projected = table_correction(inclined, &scene, &Default::default()).unwrap();
        assert!(projected.radius_mm > 105. && projected.radius_mm < 110.);
        let manual = TurntableConfig { radius_mm: Some(face.radius_mm), ..Default::default() };
        assert_eq!(table_correction(inclined, &scene, &manual).unwrap().radius_mm, face.radius_mm);
        scene.push(Vec3::new(0., 300., -130.));
        assert!(table_correction(face, &scene, &Default::default()).is_none());
    }

    #[test]
    fn laser_face_cannot_cut_off_the_object_above_stationary_stickers() {
        let face = TurntableRegion { normal: -Vec3::Y, offset: -200., center: Vec3::new(0., 200., 0.),
            radius_mm: 59., height_mm: 29., plane_margin_mm: 3., base: None };
        let scene = [(-80., 180.), (70., 220.), (80., 350.), (-90., 320.)].map(|(x,y)| Vec3::new(x,y,-50.));
        let part = Vec3::new(40., 290., 50.);
        assert!(!face.contains(part));
        let cfg = TurntableConfig::default();
        assert!(table_correction(face, &scene[..3], &cfg).is_none());
        let row = [(-80., 0.), (-10., 0.1), (10., -0.1), (80., 0.)].map(|(x,y)| Vec3::new(x,200.+y,-50.));
        assert!(table_correction(face, &row, &cfg).is_none());
        let corrected = table_correction(face, &scene, &cfg).unwrap();
        assert!(corrected.contains(part));
        assert!(!corrected.contains(scene[0]));
        assert!(table_correction(corrected, &scene, &cfg).is_none());
    }

    /// A fixed marker map holding `points` (identity pose: map points are crop-frame points).
    fn fixed_tracker(points: &[Vec3]) -> scancraft_markers::MarkerTracker {
        let mut map = scancraft_markers::MarkerMap::new();
        for p in points {
            map.add(*p, 6.);
        }
        scancraft_markers::MarkerTracker::with_fixed_map(Default::default(), map)
    }

    fn cloud_of(points: &[Vec3]) -> PointCloud {
        let mut cloud = PointCloud::new();
        for p in points {
            cloud.push(scancraft_core::Point3D::new(p.to_array()));
        }
        cloud
    }

    fn kept(cloud: &PointCloud) -> Vec<Vec3> {
        cloud.points.iter().map(|p| Vec3::from(p.position)).collect()
    }

    /// R1: the rim limit (sticker ring + 30 mm) must only cut at heights at or below the platter
    /// top + 5 mm. A part reaching past the ring keeps its surface above the platter; static
    /// housing beyond the rim below that height is still cut. This needs a trusted rim: a table
    /// correction lowered the base to the table (z = 0) and the ring sits on the estimated
    /// disc top (z = 8) it lowered from. Unplaced frames keep the full rim at every height.
    #[test]
    fn rim_limit_does_not_cut_part_above_the_platter_top() {
        let region = TurntableRegion { normal: Vec3::Z, offset: 8., center: Vec3::new(0., 0., 8.),
            radius_mm: 180., height_mm: 150., plane_margin_mm: 3., base: None };
        let lowered = TurntableRegion { offset: 0., center: Vec3::ZERO, height_mm: 158., ..region };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(region);
        filter.defer_lines();
        filter.line_region = Some(lowered);
        // Sticker ring: radius 100 mm on the platter top (z = 8).
        let ring: Vec<Vec3> = (0..8).map(|i| {
            let a = i as f32 * std::f32::consts::FRAC_PI_4;
            Vec3::new(100. * a.cos(), 100. * a.sin(), 8.)
        }).collect();
        let tracker = fixed_tracker(&ring);
        // Part surface past the ring (radius 170 > 100 + 30), above the platter top + 5 mm.
        let part = [Vec3::new(170., 0., 50.), Vec3::new(-170., 0., 50.), Vec3::new(0., 170., 60.), Vec3::new(170., 0., 14.)];
        // Static housing / disc beyond the rim at or below platter top + 5 mm: still cut.
        let housing_cut = [Vec3::new(170., 0., 5.), Vec3::new(170., 0., 13.)];
        // Housing inside the rim below the platter top: kept.
        let housing_kept = [Vec3::new(120., 0., 5.), Vec3::new(50., 0., 8.)];
        let mut cloud = cloud_of(&[part.as_slice(), &housing_cut, &housing_kept].concat());
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        let got = kept(&cloud);
        for p in &part {
            assert!(got.contains(p), "part point {p:?} was cut; kept {got:?}");
        }
        for p in &housing_cut {
            assert!(!got.contains(p), "housing point {p:?} beyond the rim was kept");
        }
        for p in &housing_kept {
            assert!(got.contains(p), "housing point {p:?} inside the rim was cut");
        }
        assert_eq!(got.len(), part.len() + housing_kept.len(), "part coverage 100 %, housing unchanged: {got:?}");
        // Unplaced (ICP) path: the full rim applies at every height, so the part
        // point past the rim at height 50 is cut there even though fixed keeps it;
        // a point inside the rim above the disc plane still reaches ICP.
        let unplaced = kept(&filter.crop_unplaced_lines(&cloud_of(&[part[0], Vec3::new(50., 0., 50.)])));
        assert!(!unplaced.contains(&part[0]), "unplaced must not see past the rim: {unplaced:?}");
        assert!(unplaced.contains(&Vec3::new(50., 0., 50.)), "unplaced keeps inside-rim part: {unplaced:?}");
    }

    /// Review finding 2: a sticker ring on a part face is not the platter rim. With no
    /// table correction (or a ring well above the support the correction lowered from),
    /// the rim cut must not remove the part body below the ring plane.
    #[test]
    fn ring_on_a_part_face_does_not_define_the_rim() {
        let body = [Vec3::new(100., 0., 20.), Vec3::new(100., 0., 30.), Vec3::new(100., 0., 54.)];
        let ring: Vec<Vec3> = (0..6).map(|i| {
            let a = i as f32 * std::f32::consts::FRAC_PI_3;
            Vec3::new(40. * a.cos(), 40. * a.sin(), 50.)
        }).collect();
        let tracker = fixed_tracker(&ring);
        // No table correction: ring at z = 50 on a part face over a base at z = 0.
        let region = TurntableRegion { normal: Vec3::Z, offset: 0., center: Vec3::ZERO,
            radius_mm: 180., height_mm: 150., plane_margin_mm: 3., base: None };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(region);
        filter.defer_lines();
        let mut cloud = cloud_of(&body);
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        assert_eq!(kept(&cloud).len(), body.len(), "part body below a face ring kept: {:?}", kept(&cloud));
        // With a correction (disc top z = 8 lowered to table z = 0), a ring at z = 50
        // is still a part face, not the disc rim: the body is kept again.
        let disc = TurntableRegion { offset: 8., center: Vec3::new(0., 0., 8.), ..region };
        let lowered = TurntableRegion { offset: 0., center: Vec3::ZERO, height_mm: 158., ..disc };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(disc);
        filter.defer_lines();
        filter.line_region = Some(lowered);
        let mut cloud = cloud_of(&body);
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        assert_eq!(kept(&cloud).len(), body.len(), "part body below a face ring kept with correction: {:?}", kept(&cloud));
    }

    /// R2: markers on a broad horizontal part face must not veto lowering the base to the table
    /// stickers' plane; the part body below that face belongs to the pass.
    #[test]
    fn lowered_table_base_is_not_vetoed_by_markers_on_a_part_face() {
        // Stripes took the part's top face (z = -50) for the support.
        let face = TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(0., 300., -50.),
            radius_mm: 100., height_mm: 80., plane_margin_mm: 3., base: None };
        // Table stickers on the real table (z = -100), 50 mm below the face.
        let scene: Vec<Vec3> = [(-80., 220.), (80., 220.), (-80., 380.), (80., 380.), (-120., 300.), (120., 300.), (0., 180.), (0., 420.)]
            .iter().map(|(x, y)| Vec3::new(*x, *y, -100.)).collect();
        let lowered = table_correction(face, &scene, &Default::default()).unwrap();
        assert_eq!(lowered.offset, -100.);
        assert!((lowered.height_mm - 130.).abs() < 0.01, "{}", lowered.height_mm);
        // Moving markers sit on the part face (z = -50): the old `confirmed` veto kept the face base.
        let face_markers: Vec<Vec3> = [(-60., 240.), (60., 240.), (-60., 360.), (60., 360.)].iter().map(|(x, y)| Vec3::new(*x, *y, -50.)).collect();
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(face);
        filter.defer_lines();
        filter.line_region = Some(lowered);
        filter.platter = face_markers.clone();
        // Fixed frames: no veto, the base is lowered. Unplaced frames (ICP) keep
        // the veto: markers confirm the face plane, so the estimated base/height
        // stay and static points below the face never reach ICP.
        let volume = filter.line_volume(face, true);
        assert_eq!(volume.offset, -100., "fixed: base lowered to the table plane");
        let volume = filter.line_volume(face, false);
        assert_eq!(volume.offset, -50., "unplaced: confirmed face plane kept for ICP");
        assert!((volume.height_mm - 80.).abs() < 0.01, "unplaced keeps the face height: {}", volume.height_mm);
        // Coverage: the part body below the face (z = -90..-66) is fused by fixed
        // frames, not cut; the unplaced path excludes it (and a static pedestal
        // point below the face at the same heights).
        let tracker = fixed_tracker(&face_markers);
        let body = [Vec3::new(0., 300., -90.), Vec3::new(40., 300., -80.), Vec3::new(-40., 300., -66.), Vec3::new(0., 300., 0.)];
        let mut cloud = cloud_of(&body);
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        assert_eq!(kept(&cloud).len(), body.len(), "part coverage below the face: kept {:?}", kept(&cloud));
        let unplaced = kept(&filter.crop_unplaced_lines(&cloud_of(&body)));
        assert_eq!(unplaced.len(), 1, "unplaced sees only above the confirmed face: {unplaced:?}");
        assert_eq!(unplaced[0], body[3]);
    }

    /// R3: fixed frames always get the raised ceiling (unless the user set a height), even with a
    /// table correction or markers confirming the estimated plane. Non-fixed frames keep the
    /// estimated height (plus the lowering gap).
    #[test]
    fn fixed_frames_always_get_the_raised_ceiling() {
        let face = TurntableRegion { normal: Vec3::Z, offset: 35., center: Vec3::new(0., 0., 35.),
            radius_mm: 100., height_mm: 80., plane_margin_mm: 3., base: None };
        let lowered = TurntableRegion { offset: 0., height_mm: 115., ..face };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(face);
        filter.defer_lines();
        filter.line_region = Some(lowered);
        let fixed = filter.line_volume(face, true);
        assert_eq!(fixed.offset, 0.);
        assert_eq!(fixed.height_mm, TurntableConfig::default().max_radius_mm, "fixed frames get the raised ceiling");
        let unfixed = filter.line_volume(face, false);
        assert!((unfixed.height_mm - 115.).abs() < 0.01, "non-fixed keeps the lowered height: {}", unfixed.height_mm);
        // A userconfigured height wins.
        let mut manual = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)),
            TurntableConfig { height_mm: Some(90.), ..Default::default() }).with_region(face);
        manual.defer_lines();
        manual.line_region = Some(TurntableRegion { offset: 0., height_mm: 90., ..face });
        assert_eq!(manual.line_volume(face, true).height_mm, 90.);
        // Coverage: a tall thin feature far above the lowered ceiling (115) survives a fixed frame.
        let tracker = fixed_tracker(&[]);
        let feature = [Vec3::new(0., 0., 100.), Vec3::new(10., 0., 230.)];
        let mut cloud = cloud_of(&feature);
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        assert_eq!(kept(&cloud).len(), feature.len(), "tall feature kept: {:?}", kept(&cloud));
    }

    /// R4: markers on one side only must not pull the region centre towards the scanner; the
    /// estimated centre stays. Markers surrounding the candidate centre do re-centre it.
    #[test]
    fn one_sided_markers_do_not_pull_the_centre() {
        let region = TurntableRegion { normal: Vec3::Z, offset: 0., center: Vec3::ZERO,
            radius_mm: 100., height_mm: 120., plane_margin_mm: 3., base: None };
        let arc: Vec<Vec3> = [-45f32, -15., 15., 45.].iter().map(|d| {
            let a = d.to_radians();
            Vec3::new(90. * a.cos(), 90. * a.sin(), 8.)
        }).collect();
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(region);
        filter.defer_lines();
        filter.platter = arc.clone();
        let volume = filter.line_volume(region, false);
        assert_eq!(volume.center, Vec3::ZERO, "one-sided markers must not shift the centre: {:?}", volume.center);
        // Coverage: the far side of the part (opposite the markers) stays in the crop.
        let tracker = fixed_tracker(&arc);
        let part = [Vec3::new(-110., 0., 50.), Vec3::new(110., 0., 50.), Vec3::new(-110., 0., 20.)];
        let mut cloud = cloud_of(&part);
        filter.crop_lines(&mut cloud, &tracker, Transform::default());
        assert_eq!(kept(&cloud).len(), part.len(), "far-side part kept: {:?}", kept(&cloud));
        // Control: markers surrounding the candidate centre do re-centre an offset estimate.
        let around: Vec<Vec3> = [(-60., -60.), (60., -60.), (-60., 60.), (60., 60.)].iter().map(|(x, y)| Vec3::new(*x, *y, 8.)).collect();
        let offset_region = TurntableRegion { center: Vec3::new(30., 0., 0.), ..region };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(offset_region);
        filter.defer_lines();
        filter.platter = around;
        assert_eq!(filter.line_volume(offset_region, false).center, Vec3::ZERO);
        // Four markers evenly spaced (~270 degrees of coverage, jittered just under)
        // still re-centre: the bar is 240 degrees, not 270.
        let jittered: Vec<Vec3> = [0f32, 95., 185., 275.].iter().map(|d| {
            let a = d.to_radians();
            Vec3::new(85. * a.cos(), 85. * a.sin(), 8.)
        }).collect();
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).with_region(offset_region);
        filter.defer_lines();
        filter.platter = jittered;
        let centre = filter.line_volume(offset_region, false).center;
        assert!(centre.truncate().length() < 20., "jittered surround still re-centres: {centre:?}");
    }

    /// R5: on an inclined face the corrected cylinder must still contain the whole old
    /// cylinder — geometrically, every point of the old top rim (and the old side wall)
    /// lies inside the corrected region. This checks the ceiling *and* the lateral
    /// projection at every inclination, not a re-derivation of the formula.
    #[test]
    fn inclined_correction_preserves_the_uphill_ceiling() {
        let face = TurntableRegion { normal: Vec3::Z, offset: -50., center: Vec3::new(0., 300., -50.),
            radius_mm: 80., height_mm: 80., plane_margin_mm: 3., base: None };
        let scene: Vec<Vec3> = (0..8).map(|i| Vec3::new((i % 4) as f32 * 40., 200. + (i / 4) as f32 * 150., -100.)).collect();
        for tilt in [5f32, 10., 15., 28.] {
            let t = tilt.to_radians();
            let n = Quat::from_rotation_x(t) * Vec3::Z;
            // The old cylinder's centre lies on its (inclined) plane, as `estimate_region`
            // produces it; sample its top rim and side wall in that frame.
            let inclined = TurntableRegion { normal: n, offset: n.dot(face.center), ..face };
            let c = inclined.center;
            let u = n.any_orthonormal_vector();
            let v = n.cross(u);
            let corrected = table_correction(inclined, &scene, &Default::default()).unwrap();
            for k in 0..24 {
                let a = k as f32 * std::f32::consts::TAU / 24.;
                // 0.999: the exact rim point sits on the corrected boundary by
                // construction (f32 equality there is meaningless).
                let rim_pt = c + (n * inclined.height_mm + (u * a.cos() + v * a.sin()) * inclined.radius_mm) * 0.999;
                assert!(corrected.contains(rim_pt),
                    "tilt {tilt}: old top-rim point {rim_pt:?} outside corrected region (centre {:?} r {} h {}): height {:.1}",
                    corrected.center, corrected.radius_mm, corrected.height_mm, corrected.height_of(rim_pt));
                let wall_pt = c + (n * (inclined.height_mm * 0.5) + (u * a.cos() + v * a.sin()) * inclined.radius_mm) * 0.999;
                assert!(corrected.contains(wall_pt), "tilt {tilt}: old wall point {wall_pt:?} outside corrected region");
            }
            // And the ceiling itself: the formula value is retained as a pin.
            let expected = 50. + 80f32.max(80. * t.cos() + 80. * t.sin());
            assert!((corrected.height_mm - expected).abs() < 0.1,
                "tilt {tilt}: ceiling {} vs uphill {expected} (gap + h alone would be 130)", corrected.height_mm);
        }
    }

    #[test]
    fn a_box_face_without_a_visible_table_keeps_uncropped_geometry() {
        let config = TurntableConfig::default();
        for tilt in [0.0, 22.0_f32.to_radians()] {
            let rotation = Quat::from_rotation_x(-tilt);
            let mut cloud = PointCloud::new();
            for (depth, width, height) in [(230.0, 48, 38), (460.0, 155, 110)] {
                for x in (-width..=width).step_by(2) {
                    for z in (-height..=height).step_by(2) {
                        let p = rotation * Vec3::new(x as f32, depth, z as f32);
                        cloud.points.push(scancraft_core::Point3D::new(p.to_array()));
                    }
                }
            }
            let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(200.0, 600.0)), config.clone()).require_visible_support();
            for _ in 1..config.init_frames {
                let _ = filter.filter_geometry(FrameGeometry { cloud: cloud.clone(), depth: None, depth_cropped: false });
            }
            let geometry = filter.filter_geometry(FrameGeometry { cloud: cloud.clone(), depth: None, depth_cropped: false });
            assert!(filter.region().is_none(), "tilt {tilt}: {:?}", filter.region());
            assert_eq!(geometry.expect("geometry without a table").cloud.len(), cloud.len());
        }
    }

    /// A part inside [`simple_region`] (its plane at z = -50), from `bottom` up to z = 20.
    fn part_from(bottom: f32) -> Vec<Vec3> {
        let mut points = Vec::new();
        for x in (-30..=30).step_by(5) {
            for y in (270..=330).step_by(5) {
                let mut z = bottom;
                while z <= 20.0 {
                    points.push(Vec3::new(x as f32, y as f32, z));
                    z += 5.0;
                }
            }
        }
        points
    }

    fn tilted_region() -> TurntableRegion {
        let normal = Quat::from_rotation_x(22f32.to_radians()) * Vec3::Z;
        let center = Vec3::new(0., 300., -50.);
        TurntableRegion { normal, offset: normal.dot(center), center, ..simple_region() }
    }

    /// A continued session that holds `candidate` and has just found its place at identity.
    fn lock(surface: Vec<Vec3>, candidate: TurntableRegion, known: Option<TurntableRegion>, frame: Vec<Vec3>) -> TurntableFilter {
        lock_at(surface, candidate, known, None, frame, Transform::default())
    }

    /// [`lock`] at `pose`; `stood`: the pass's platter as its views saw it (sensor frame).
    fn lock_at(surface: Vec<Vec3>, candidate: TurntableRegion, known: Option<TurntableRegion>, stood: Option<TurntableRegion>,
        frame: Vec<Vec3>, pose: Transform) -> TurntableFilter {
        let mut filter = plain_filter(candidate).require_visible_support();
        if let Some(r) = known {
            filter.set_pass_region(r);
        }
        filter.pass_sensor_region = stood;
        filter.pass_surface = Some(PassSurface::of(surface, Some(Vec3::Z)));
        (filter.locating, filter.candidate) = (true, true);
        filter.last_frame_sample = frame;
        filter.note_located(pose);
        assert!(!filter.locating && !filter.candidate);
        filter
    }

    #[test]
    fn a_support_the_pass_stands_on_is_taken_at_the_lock() {
        let filter = lock(part_from(-40.0), simple_region(), None, part_from(-40.0));
        assert_eq!(filter.region, Some(simple_region()));
        assert!(filter.object_region.is_some());
    }

    #[test]
    fn a_candidate_that_does_not_carry_the_pass_is_dropped_at_the_lock() {
        // Off the axis; with the pass's surface under it; with the frame just placed outside it;
        // with much of the pass in its plane.
        let mut wider = part_from(-40.0);
        wider.extend(part_from(-40.0).iter().map(|p| *p + Vec3::X * 65.0));
        let flat: Vec<_> = part_from(-50.0).into_iter().map(|p| Vec3::new(p.x, p.y, -50.0 + (p.z + 50.0) * 0.05)).collect();
        for (name, surface, candidate, frame) in [
            ("tilted", part_from(-40.0), tilted_region(), part_from(-40.0)),
            ("surface below", part_from(-80.0), simple_region(), part_from(-40.0)),
            ("frame outside", part_from(-40.0), simple_region(), wider),
            ("in the plane", flat, simple_region(), Vec::new()),
        ] {
            let filter = lock(surface, candidate, None, frame);
            assert!(filter.region.is_none() && filter.object_region.is_none() && filter.uncropped, "{name}");
            assert!(!filter.retry_stopped, "{name}: the search goes on");
        }
    }

    #[test]
    fn a_platter_measured_in_the_first_session_replaces_a_face_parallel_to_it() {
        // A face halfway up: square to the axis, but much of the pass lies under it.
        let mut face = simple_region();
        (face.offset, face.center.z) = (-20.0, -20.0);
        let filter = lock(part_from(-40.0), face, Some(simple_region()), part_from(-40.0));
        let platter = filter.region.expect("the pass's platter");
        assert_eq!((platter.normal, platter.offset), (Vec3::Z, -50.0));
        // Not one off the axis: the part may have been put down another way.
        let filter = lock(part_from(-40.0), tilted_region(), Some(simple_region()), part_from(-40.0));
        assert!(filter.region.is_none() && filter.uncropped, "{:?}", filter.region);
    }

    /// The part was turned over: the platter stands where it stood, the pass's frame hangs on the
    /// part and sees it from the other side. The former bottom face is on top now.
    #[test]
    fn a_turned_over_part_does_not_get_the_old_platter_back() {
        let turn = Quat::from_rotation_x(std::f32::consts::PI);
        let middle = Vec3::new(0.0, 300.0, -15.0);
        let pose = Transform::from_rotation_translation(turn, middle - turn * middle);
        let platter = simple_region();
        let surface = part_from(-50.0);
        // Where the scanner saw the platter before: it is that platter, whichever way the part stands.
        let filter = lock_at(surface.clone(), platter, Some(platter), Some(platter), part_from(-40.0), pose);
        assert_eq!(filter.region, Some(platter));
        assert!(filter.object_region.expect("anchored").normal.dot(Vec3::Z) < -0.999);
        // The scanner moved as well: nothing proves the platter, so nothing is cut.
        let mut before = platter;
        (before.offset, before.center.z) = (-110.0, -110.0);
        let filter = lock_at(surface.clone(), platter, Some(platter), Some(before), part_from(-40.0), pose);
        assert!(filter.region.is_none() && filter.object_region.is_none() && filter.uncropped, "{:?}", filter.region);
        // A face where the platter was, after the scanner moved by the part's height: the part under
        // it says no.
        let mut face = platter;
        (face.offset, face.center.z) = (-10.0, -10.0);
        let filter = lock_at(surface, face, Some(platter), Some(face), part_from(-40.0), Transform::default());
        let taken = filter.region.expect("the pass's platter takes over");
        assert_eq!((taken.normal, taken.offset), (Vec3::Z, -50.0));
    }

    #[test]
    fn a_candidate_that_would_cut_the_passes_views_does_not_cut_while_locating() {
        // What the views hold lies under the disc of the scene, or on it.
        let in_scene = |region: &TurntableRegion, height: f32| -> Vec<Vec3> {
            let u = region.normal.any_orthonormal_vector();
            (0..400).map(|i| region.center + region.normal * height + u * (i % 20) as f32 + region.normal.cross(u) * (i / 20) as f32).collect()
        };
        let source = || Box::new(OnDeviceDepth { edge: None, ..OnDeviceDepth::new(150.0, 600.0) });
        let mut fresh = TurntableFilter::new(source(), TurntableConfig::default()).require_visible_support();
        for i in 0..3 {
            fresh.process(&frame(i, 0.0));
        }
        let disc = fresh.region.expect("the disc of the scene");
        for (height, cuts) in [(20.0, true), (-20.0, false)] {
            let mut filter = TurntableFilter::new(source(), TurntableConfig::default()).require_visible_support();
            filter.pass_surface = Some(PassSurface::of(in_scene(&disc, height), Some(disc.normal)));
            filter.locating = true;
            let mut kept = None;
            for i in 0..3 {
                kept = filter.process(&frame(i, 0.0));
            }
            let kept = kept.expect("the frame goes on").cloud.len();
            let whole = frame(0, 0.0).depth.unwrap().to_point_cloud(150.0, 600.0).len();
            assert_eq!(filter.region.is_some(), cuts, "height {height}");
            assert_eq!(kept < whole, cuts, "height {height}: {kept} of {whole}");
        }
    }

    #[test]
    fn a_later_search_and_a_correction_are_checked_as_well() {
        let mut filter = plain_filter(simple_region()).require_visible_support();
        filter.pass_surface = Some(PassSurface::of(part_from(-40.0), Some(Vec3::Z)));
        let found = |region| RegionEstimate { region, extent_mm: 40.0, disc_radius_mm: None, tight_radius_mm: None };
        let cloud = PointCloud::from_points(part_from(-40.0).iter().map(|p| scancraft_core::Point3D::new(p.to_array())).collect());
        // No pose to check with: not taken.
        assert!(!filter.may_adopt(&found(simple_region()), &cloud));
        filter.set_predicted_pose(Some(Transform::default()));
        assert!(filter.may_adopt(&found(simple_region()), &cloud));
        assert!(!filter.may_adopt(&found(tilted_region()), &cloud));
        filter.object_region = Some(simple_region());
        filter.correct_region(tilted_region(), None, &Transform::default());
        assert_eq!(filter.region, Some(simple_region()), "a correction off the axis is refused");
        // A plane lowered to the stickers loses nothing and is taken.
        let mut lower = simple_region();
        (lower.offset, lower.center.z, lower.height_mm) = (-60.0, -60.0, 90.0);
        filter.correct_region(lower, None, &Transform::default());
        assert_eq!(filter.region, Some(lower));
    }

    fn ray_box(o: Vec3, d: Vec3, min: Vec3, max: Vec3) -> Option<f32> {
        let a = (min - o) / d;
        let b = (max - o) / d;
        let near = a.min(b).max_element();
        let far = a.max(b).min_element();
        (near > 0.0 && near <= far).then_some(near)
    }

    fn ray_cylinder(o: Vec3, d: Vec3, radius: f32, bottom: f32, top: f32) -> Option<f32> {
        let (xy, direction) = (o.truncate(), d.truncate());
        let a = direction.length_squared();
        let b = xy.dot(direction);
        let discriminant = b * b - a * (xy.length_squared() - radius * radius);
        let side = (-b - discriminant.sqrt()) / a;
        let cap = (top - o.z) / d.z;
        let hits_side = side > 0.0 && (bottom..=top).contains(&(o.z + side * d.z));
        let hits_cap = cap > 0.0 && (xy + direction * cap).length_squared() <= radius * radius;
        [hits_side.then_some(side), hits_cap.then_some(cap)]
            .into_iter()
            .flatten()
            .min_by(f32::total_cmp)
    }

    fn solid_scene(tilt: f32, target_height: f32, mut hit: impl FnMut(Vec3, Vec3) -> f32) -> DepthMap {
        let k = intrinsics();
        let rotation = Quat::from_rotation_x(-tilt.to_radians());
        let position = Vec3::Z * target_height - rotation * Vec3::Y * 300.0;
        let mut data = vec![0; W * H];
        for v in 0..H {
            for u in 0..W {
                let ray = rotation * Vec3::new((u as f32 - k.cx) / k.fx, 1.0, -(v as f32 - k.cy) / k.fy);
                let t = hit(position, ray);
                if (200.0..=600.0).contains(&t) {
                    data[v * W + u] = (t * 100.0).round() as u16;
                }
            }
        }
        DepthMap::new(W as u32, H as u32, 0.01, data).with_intrinsics(k)
    }

    fn initialize_solid_scene(depth: DepthMap) -> (TurntableFilter, FrameGeometry) {
        let config = TurntableConfig::default();
        let source = OnDeviceDepth { edge: None, ..OnDeviceDepth::new(200.0, 600.0) };
        let mut filter = TurntableFilter::new(Box::new(source), config.clone()).require_visible_support();
        let mut frame = SensorFrame::new(0, 0);
        frame.depth = Some(depth);
        for _ in 1..config.init_frames {
            assert!(filter.process(&frame).is_none());
        }
        let geometry = filter.process(&frame).expect("geometry after initialization");
        (filter, geometry)
    }

    fn assert_uncropped_solid_scene(depth: DepthMap) {
        let (filter, geometry) = initialize_solid_scene(depth.clone());
        assert!(filter.region().is_none(), "{:?}", filter.region());
        assert!(filter.uncropped);
        assert_eq!(geometry.cloud.len(), depth.to_point_cloud(200.0, 600.0).len());
        assert_eq!(geometry.depth.unwrap().data, depth.data);
        assert!(!geometry.depth_cropped);
    }

    #[test]
    fn box_top_in_front_of_a_wall_is_not_turntable_support() {
        let depth = solid_scene(30.0, 45.0, |o, d| {
            let body = ray_box(o, d, Vec3::new(-60.0, -50.0, 0.0), Vec3::new(60.0, 50.0, 80.0));
            body.unwrap_or((65.0 - o.y) / d.y)
        });
        assert_uncropped_solid_scene(depth);
    }

    #[test]
    fn capped_box_top_is_not_turntable_support() {
        let depth = solid_scene(30.0, 40.0, |o, d| {
            let body = ray_box(o, d, Vec3::new(-60.0, -50.0, 0.0), Vec3::new(60.0, 50.0, 80.0));
            let lid = ray_box(o, d, Vec3::new(-25.0, -25.0, 80.0), Vec3::new(25.0, 25.0, 100.0));
            body.unwrap_or(f32::INFINITY).min(lid.unwrap_or(f32::INFINITY))
        });
        assert_uncropped_solid_scene(depth);
    }

    #[test]
    fn protrusion_on_a_tilted_box_face_is_not_turntable_support() {
        let depth = solid_scene(-22.0, 40.0, |o, d| {
            let body = ray_box(o, d, Vec3::new(-60.0, -40.0, 0.0), Vec3::new(60.0, -39.0, 80.0));
            let lid = ray_box(o, d, Vec3::new(-30.0, -58.0, 20.0), Vec3::new(30.0, -40.0, 60.0));
            body.unwrap_or(f32::INFINITY).min(lid.unwrap_or(f32::INFINITY))
        });
        assert_uncropped_solid_scene(depth);
    }

    fn opaque_object_has_visible_support(cylinder: bool) {
        let to_object = Quat::from_rotation_z(-std::f32::consts::FRAC_PI_4);
        let tilt = 35.0_f32;
        let target_height = if cylinder { 35.0 } else { 65.0 };
        let depth = solid_scene(tilt, target_height, |o, d| {
            let object = if cylinder {
                ray_cylinder(o, d, 80.0, DISC_TOP, DISC_TOP + 70.0)
            } else {
                ray_box(to_object * o, to_object * d, Vec3::new(-55.0, -55.0, DISC_TOP), Vec3::new(55.0, 55.0, DISC_TOP + 70.0))
            };
            let platter = ray_cylinder(o, d, DISC_R, 0.0, DISC_TOP);
            let table = if !cylinder && d.z < 0.0 { -o.z / d.z } else { f32::INFINITY };
            table.min(platter.unwrap_or(f32::INFINITY)).min(object.unwrap_or(f32::INFINITY))
        });
        let (filter, geometry) = initialize_solid_scene(depth.clone());
        let region = filter.region().expect("visible support around the opaque object");
        let world_to_sensor = Quat::from_rotation_x(tilt.to_radians());
        let sensor_at_platter = Vec3::Y * 300.0 + world_to_sensor * (Vec3::Z * (DISC_TOP - target_height));
        let height = region.height_of(sensor_at_platter);
        assert!(region.normal.dot(world_to_sensor * Vec3::Z) > 0.999, "{region:?}");
        assert!(height.abs() < 1.0 || (!cylinder && (height - DISC_TOP).abs() < 1.0), "platter height {height}, {region:?}");
        assert!(geometry.cloud.len() < depth.to_point_cloud(200.0, 600.0).len());
    }

    #[test]
    fn visible_support_around_an_opaque_box() {
        opaque_object_has_visible_support(false);
    }

    #[test]
    fn visible_support_around_a_wide_opaque_cylinder() {
        opaque_object_has_visible_support(true);
    }

    /// Solids standing on a table (z = 0) or on a disc, for the plane tests below.
    #[derive(Clone, Copy)]
    enum Solid {
        /// Centre (x, y), size (x, y), bottom and top.
        Block([f32; 2], [f32; 2], f32, f32),
        /// Centre (x, y), radius, bottom and top.
        Round([f32; 2], f32, f32, f32),
    }

    /// The scene as a scanner 330 mm away sees it from `elevation` degrees above the table, at an
    /// angle `turn` around it: a table, a wall 200 mm behind, `solids`. 0.1 mm of noise per point.
    /// Returns the cloud and the pose world <- sensor.
    fn table_scene(solids: &[Solid], elevation: f32, turn: f32, seed: u64) -> (PointCloud, Transform) {
        let (w, h, f) = (400usize, 320usize, 410.0f32);
        let rotation = Quat::from_rotation_z(turn.to_radians()) * Quat::from_rotation_x(-elevation.to_radians());
        let eye = Vec3::Z * 35.0 - rotation * Vec3::Y * 330.0;
        let wall = Quat::from_rotation_z(turn.to_radians()) * Vec3::Y;
        let mut state = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
        let mut noise = move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state % 10_001) as f32 / 10_000.0 - 0.5
        };
        let mut cloud = PointCloud::new();
        for v in 0..h {
            for u in 0..w {
                let local = Vec3::new((u as f32 - w as f32 / 2.0) / f, 1.0, -(v as f32 - h as f32 / 2.0) / f);
                let ray = rotation * local;
                let mut t = if ray.z < 0.0 { -eye.z / ray.z } else { f32::INFINITY };
                t = t.min((200.0 - wall.dot(eye)) / wall.dot(ray));
                for solid in solids {
                    let hit = match *solid {
                        Solid::Block(c, size, bottom, top) => ray_box(eye, ray,
                            Vec3::new(c[0] - size[0] / 2.0, c[1] - size[1] / 2.0, bottom), Vec3::new(c[0] + size[0] / 2.0, c[1] + size[1] / 2.0, top)),
                        Solid::Round(c, radius, bottom, top) => ray_cylinder(eye - Vec3::new(c[0], c[1], 0.0), ray, radius, bottom, top),
                    };
                    t = t.min(hit.unwrap_or(f32::INFINITY));
                }
                if (200.0..=600.0).contains(&t) {
                    let t = t + 0.17 * (noise() + noise() + noise() + noise());
                    cloud.push(scancraft_core::Point3D::new((local * t).to_array()));
                }
            }
        }
        (cloud, Transform::from_rotation_translation(rotation, eye))
    }

    /// A disc on a narrower body, and a square plate, are supports: what is seen under them is
    /// their own body, with the level desk under it (review, 2026-12-31).
    #[test]
    fn a_platter_on_a_narrower_body_and_a_square_plate_are_supports() {
        let disc = |body: f32| vec![Solid::Round([0.0; 2], body, 0.0, 15.0), Solid::Round([0.0; 2], 100.0, 15.0, 25.0)];
        let plate = |size: f32, height: f32| vec![Solid::Block([0.0; 2], [size; 2], 0.0, height)];
        let mut refused = Vec::new();
        for (name, top, support, part, elevations) in [
            ("body 90", 25.0, disc(90.0), 55.0, [20.0, 25.0, 30.0]),
            ("body 95", 25.0, disc(95.0), 55.0, [20.0, 25.0, 30.0]),
            ("plate 260 x 30", 30.0, plate(260.0, 30.0), 40.0, [25.0, 35.0, 45.0]),
            ("plate 260 x 60", 60.0, plate(260.0, 60.0), 40.0, [20.0, 30.0, 35.0]),
        ] {
            let mut solids = support;
            solids.push(Solid::Round([0.0; 2], part, top, top + 60.0));
            for elevation in elevations {
                let (cloud, pose) = table_scene(&solids, elevation, 20.0, 7);
                let points: Vec<Vec3> = cloud.points.iter().map(|p| Vec3::from(p.position)).collect();
                match estimate_region(&points, &TurntableConfig::default()).map(|r| plane_in_world(&r, &pose).0) {
                    Some(plane) if (plane - top).abs() < 1.5 => {}
                    other => refused.push((name, elevation, other)),
                }
            }
        }
        assert!(refused.is_empty(), "{refused:?}");
    }

    /// The filter of a marker pass (or of a Feature/Color one) after its first frames, `clouds`.
    /// The tracker frame is the sensor frame.
    fn filter_after(clouds: &[PointCloud], markers: bool) -> TurntableFilter {
        let config = TurntableConfig { init_frames: clouds.len(), ..Default::default() };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(200.0, 600.0)), config);
        if !markers {
            filter = filter.require_visible_support();
        }
        filter.set_predicted_pose(Some(Transform::default()));
        for cloud in clouds {
            see(&mut filter, cloud);
        }
        filter
    }

    fn see(filter: &mut TurntableFilter, cloud: &PointCloud) -> Option<FrameGeometry> {
        filter.filter_geometry(FrameGeometry { cloud: cloud.clone(), depth: None, depth_cropped: false })
    }

    fn region_of(clouds: &[PointCloud], markers: bool) -> Option<TurntableRegion> {
        filter_after(clouds, markers).region().copied()
    }

    /// Height of the region's plane over the table at the turntable's axis, mm, and its tilt, degrees.
    fn plane_in_world(region: &TurntableRegion, pose: &Transform) -> (f32, f32) {
        let r = region_in_frame(*region, pose);
        (r.offset / r.normal.z, r.normal.z.clamp(-1.0, 1.0).acos().to_degrees())
    }

    /// How many of the points of `cloud` that `part` selects (table frame) lie more than 4 mm over
    /// the table, and how many of those the region leaves out.
    fn part_left_out(region: &TurntableRegion, cloud: &PointCloud, pose: &Transform, part: impl Fn(Vec3) -> bool) -> (usize, usize) {
        let points = cloud.points.iter().map(|p| Vec3::from(p.position)).filter(|p| {
            let q = pose.transform_point3(*p);
            q.z > 4.0 && part(q)
        });
        points.fold((0, 0), |(all, out), p| (all + 1, out + usize::from(!region.contains(p))))
    }

    /// The cause of 2026-12-22. An object 35 mm off the axis hides part of the disc behind it. The 72
    /// directions spread evenly around the object leave gaps in the rim that is in view, and the
    /// gaps counted as missing rim. Counted around the disc, all of the visible rim is there.
    #[test]
    fn the_rim_of_a_disc_is_counted_from_its_own_centre() {
        let (centre, radius) = (Vec2::new(12.0, -7.0), 102.0f32);
        let object = centre + Vec2::new(0.0, -35.0);
        let mut missed = 0;
        for turn in 0..24 {
            // The object hides what lies behind it, seen from the scanner.
            let behind = Vec2::from_angle(turn as f32 * 15.0f32.to_radians());
            let layer: Vec<Vec2> = (-105..=105).flat_map(|x| (-105..=105).map(move |y| centre + Vec2::new(x as f32, y as f32)))
                .filter(|q| q.distance(centre) <= radius && (*q - object).angle_to(behind).abs() > 70f32.to_radians())
                .collect();
            missed += usize::from(disc_circle_fit(&layer, object).is_none());
            let (c, r) = disc_rim_fit(&layer, object).unwrap_or_else(|| panic!("hidden around {} deg: not found", turn * 15));
            assert!(c.distance(centre) < 1.0 && (r - radius).abs() < 1.5, "hidden around {} deg: {c} {r}", turn * 15);
        }
        assert!(missed > 0, "the count around the object finds them all: this is no test of the cause");
    }

    /// The same as the depth of a pass shows it, with a wall behind the turntable and few points on
    /// the rim's far side.
    #[test]
    fn an_object_off_the_axis_does_not_hide_the_disc() {
        for turn in (0..360).step_by(45) {
            for (elevation, height) in [(28.0, 90.0), (36.0, 110.0)] {
                let a = 35.0 * Vec2::from_angle((turn as f32 + 70.0).to_radians());
                let solids = [Solid::Round([0.0; 2], 105.0, 0.0, 8.0), Solid::Round([a.x, a.y], 42.0, 8.0, 8.0 + height)];
                let views: Vec<_> = (0..3).map(|k| table_scene(&solids, elevation, turn as f32, 100 * turn as u64 + k)).collect();
                let clouds: Vec<_> = views.iter().map(|v| v.0.clone()).collect();
                let region = region_of(&clouds, true).expect("region");
                let (top, tilt) = plane_in_world(&region, &views[0].1);
                assert!((top - 8.0).abs() < 0.5 && tilt < 0.3, "turn {turn}: plane {top:.2} mm over the table, tilt {tilt:.2} deg");
                let axis = views[0].1.transform_point3(region.center).truncate().length();
                assert!(axis < 4.0, "turn {turn}: centre {axis:.1} mm off the axis");
                // The strict search misses this disc, so it could be the foot of a part: it stays.
                let base = region.base.expect("base");
                assert!((base.depth_mm - 8.0).abs() < 0.5, "turn {turn}: {base:?}");
            }
        }
    }

    /// Whatever its size and whichever search finds it, a disc may be the round foot of a part. The
    /// body under its top stays (review of 2026-12-23: feet of 95 mm radius and more were cut off).
    #[test]
    fn a_disc_that_both_searches_find_is_kept_whatever_its_size() {
        for radius in [100.0, 75.0] {
            let mut filter = filter_after(&[], true);
            filter.pool = scene_with_disc(radius);
            filter.rim_pool = filter.pool.clone();
            let strict = estimate_region_detailed(&filter.pool, &[], &filter.config, Search::Lines).and_then(|e| e.disc_radius_mm);
            assert!(strict.is_some_and(|r| (r - radius).abs() < 2.0), "R{radius}: strict search {strict:?}");
            let region = filter.dense_region(0, 0).expect("region").region;
            assert!((region.offset.abs() - 15.0).abs() < 0.5, "R{radius}: {region:?}");
            assert!(region.base.is_some_and(|b| (b.depth_mm - 15.0).abs() < 1.0 && b.radius_mm >= radius), "R{radius}: {region:?}");
        }
    }

    /// A round flat foot looks like a turntable's disc in one view. Whatever it is taken for,
    /// nothing of the part may be left out, in marker passes.
    #[test]
    fn a_round_foot_is_never_cut_off() {
        let parts: [(&str, Vec<Solid>); 8] = [
            ("foot R98 h12", vec![Solid::Round([0.0; 2], 98.0, 0.0, 12.0), Solid::Round([4.0, 3.0], 48.0, 12.0, 122.0)]),
            ("foot R105 h12", vec![Solid::Round([0.0; 2], 105.0, 0.0, 12.0), Solid::Round([4.0, 3.0], 48.0, 12.0, 122.0)]),
            ("foot R45 h12", vec![Solid::Round([0.0; 2], 45.0, 0.0, 12.0), Solid::Round([4.0, 3.0], 25.0, 12.0, 67.0)]),
            ("foot R60 h15", vec![Solid::Round([0.0; 2], 60.0, 0.0, 15.0), Solid::Round([4.0, 3.0], 25.0, 15.0, 70.0)]),
            ("foot R75 h20", vec![Solid::Round([0.0; 2], 75.0, 0.0, 20.0), Solid::Round([4.0, 3.0], 30.0, 20.0, 80.0)]),
            ("foot R60 h15 on a disc", vec![Solid::Round([0.0; 2], 105.0, 0.0, 8.0), Solid::Round([0.0; 2], 60.0, 8.0, 23.0), Solid::Round([4.0, 3.0], 25.0, 23.0, 80.0)]),
            ("wider below its flat top", vec![Solid::Round([0.0; 2], 80.0, 0.0, 14.0), Solid::Round([0.0; 2], 60.0, 14.0, 30.0), Solid::Round([4.0, 3.0], 28.0, 30.0, 90.0)]),
            ("a handle below its lid", vec![Solid::Round([0.0; 2], 60.0, 0.0, 30.0), Solid::Block([82.0, -10.0], [50.0, 14.0], 12.0, 24.0), Solid::Round([4.0, 3.0], 28.0, 30.0, 90.0)]),
        ];
        let mut raised = 0;
        for (name, solids) in &parts {
            for (elevation, seed) in [(25.0, 1), (35.0, 2), (50.0, 3)] {
                let views: Vec<_> = (0..3).map(|k| table_scene(solids, elevation, 0.0, 10 * seed + k)).collect();
                let clouds: Vec<_> = views.iter().map(|v| v.0.clone()).collect();
                let region = region_of(&clouds, true).expect("region");
                let (cloud, pose) = &views[2];
                raised += usize::from(plane_in_world(&region, pose).0 > 4.0);
                let (all, out) = part_left_out(&region, cloud, pose, |q| q.truncate().length() < 108.0);
                assert!(all > 1000 && out * 200 <= all, "{name}, {elevation} deg: {out} of {all} points of the part left out ({region:?})");
            }
        }
        assert!(raised > 0, "no foot was taken for a disc: this is no test");
    }

    /// What is wider than the flat round top it lies under belongs to the part: a skirt, a handle.
    #[test]
    fn the_base_reaches_out_to_what_is_wider_than_its_top() {
        let ring = |r: f32, h: f32| (0..60).map(move |k| (Vec2::from_angle(k as f32 * 0.1047) * r, h));
        let handle = |r: f32, h: f32| (0..40).map(move |k| (Vec2::new(r, k as f32 - 20.0), h));
        let circle = (Vec2::ZERO, 60.0);
        let with = |more: Vec<(Vec2, f32)>| {
            let points: Vec<_> = ring(55.0, 0.0).chain(ring(60.0, -10.0)).chain(more).collect();
            body_under(&points, circle, 30.0, 3.0).expect("a body")
        };
        assert!((with(Vec::new()).radius_mm - 65.0).abs() < 0.1);
        assert!(with(ring(80.0, -14.0).collect()).radius_mm >= 84.0, "a skirt");
        assert!(with(handle(105.0, -12.0).collect()).radius_mm >= 108.0, "a handle");
        // Lying beside it on the table: no part of it.
        assert!((with(handle(105.0, -26.0).collect()).radius_mm - 65.0).abs() < 0.1, "a cable");

        let solids = [Solid::Round([0.0; 2], 75.0, 0.0, 30.0), Solid::Block([98.0, -10.0], [50.0, 14.0], 12.0, 24.0), Solid::Round([4.0, 3.0], 34.0, 30.0, 90.0)];
        for (elevation, seed) in [(35.0, 2), (50.0, 3)] {
            let (cloud, pose) = table_scene(&solids, elevation, 0.0, seed);
            let region = region_of(&[cloud.clone()], true).expect("region");
            assert!((plane_in_world(&region, &pose).0 - 30.0).abs() < 0.5, "{elevation} deg: the lid was not taken for a disc, this is no test: {region:?}");
            let (all, out) = part_left_out(&region, &cloud, &pose, |q| q.x > 80.0 && q.x < 122.0 && q.y.abs() < 20.0 && q.z > 11.0);
            assert!(all > 100 && out * 50 <= all, "{elevation} deg: {out} of {all} points of the handle left out ({region:?})");
        }
    }

    /// Feature and Color passes have no stickers that could correct a region later, and cut all that
    /// lies under its plane: they keep the older, stricter count of the rim, which leaves the plane
    /// under a small round foot. With the count from the disc's own centre these feet were cut off
    /// (review of 2026-12-22).
    #[test]
    fn a_feature_pass_leaves_a_small_round_foot_alone() {
        for (height, elevation) in [(12.0, 35.0), (12.0, 50.0), (20.0, 35.0), (20.0, 50.0)] {
            let solids = [Solid::Round([0.0; 2], 45.0, 0.0, height), Solid::Round([4.0, 3.0], 25.0, height, height + 55.0)];
            let (cloud, pose) = table_scene(&solids, elevation, 0.0, 1);
            let region = region_of(&[cloud.clone()], false).expect("region");
            let (all, out) = part_left_out(&region, &cloud, &pose, |q| q.truncate().length() < 50.0);
            assert!(all > 1000 && out == 0, "foot {height} mm high, {elevation} deg: {out} of {all} points of the part left out");
        }
    }

    /// A scanner held in the hand moves between the pooled frames: the plane must be that of the
    /// newest frame, not one leaning through three displaced tables.
    #[test]
    fn a_moving_scanner_does_not_tilt_the_plane() {
        let solids = [Solid::Round([0.0; 2], 105.0, 0.0, 8.0), Solid::Round([20.0, 10.0], 40.0, 8.0, 90.0)];
        for step in [1.5f32, -1.5] {
            let views: Vec<_> = (0..3).map(|k| table_scene(&solids, 32.0 + step * k as f32, 2.0 * k as f32, k as u64)).collect();
            let clouds: Vec<_> = views.iter().map(|v| v.0.clone()).collect();
            let region = region_of(&clouds, true).expect("region");
            let (top, tilt) = plane_in_world(&region, &views[2].1);
            assert!((top - 8.0).abs() < 0.5 && tilt < 0.3, "plane {top:.2} mm over the table, tilt {tilt:.2} deg");
        }
    }

    /// Without a disc the plane stays on the table, whatever flat face the part has: raising it
    /// would cut the part up to that face.
    #[test]
    fn a_table_without_a_disc_keeps_the_table_plane() {
        let parts: [(&str, Vec<Solid>); 4] = [
            ("round part", vec![Solid::Round([0.0; 2], 35.0, 0.0, 80.0)]),
            ("flat box", vec![Solid::Block([0.0; 2], [130.0, 120.0], 0.0, 25.0)]),
            ("flat box with a knob", vec![Solid::Block([0.0; 2], [130.0, 120.0], 0.0, 25.0), Solid::Round([10.0; 2], 25.0, 25.0, 65.0)]),
            ("flat round part", vec![Solid::Round([0.0; 2], 60.0, 0.0, 15.0)]),
        ];
        for (name, solids) in &parts {
            for elevation in [25.0, 35.0, 50.0] {
                for (frames, markers) in [(3, true), (1, false)] {
                    let views: Vec<_> = (0..frames).map(|k| table_scene(solids, elevation, 0.0, k)).collect();
                    let clouds: Vec<_> = views.iter().map(|v| v.0.clone()).collect();
                    let region = region_of(&clouds, markers).expect("region");
                    let (top, _) = plane_in_world(&region, &views[0].1);
                    assert!(top.abs() < 0.5 && region.base.is_none(), "{name}, {elevation} deg, markers {markers}: plane {top:.2} mm over the table");
                }
            }
        }
    }

    /// The plane goes to the disc, thin or thick, and never on to a flat face of the part on it.
    #[test]
    fn a_disc_is_found_under_flat_parts() {
        for (radius, top) in [(105.0, 5.0), (80.0, 5.0), (105.0, 15.0), (125.0, 30.0)] {
            let parts: [(&str, Vec<Solid>); 4] = [
                ("round part", vec![Solid::Round([0.0; 2], 35.0, top, top + 80.0)]),
                ("flat box with a knob", vec![Solid::Block([0.0; 2], [100.0, 90.0], top, top + 25.0), Solid::Round([10.0; 2], 25.0, top + 25.0, top + 65.0)]),
                ("flat round part with a knob", vec![Solid::Round([0.0; 2], 60.0, top, top + 20.0), Solid::Round([5.0; 2], 22.0, top + 20.0, top + 65.0)]),
                ("thin round part with a knob", vec![Solid::Round([0.0; 2], 60.0, top, top + 6.0), Solid::Round([5.0; 2], 22.0, top + 6.0, top + 65.0)]),
            ];
            for (name, solids) in &parts {
                let solids: Vec<_> = solids.iter().copied().chain([Solid::Round([0.0; 2], radius, 0.0, top)]).collect();
                for elevation in [35.0, 50.0] {
                    let views: Vec<_> = (0..3).map(|k| table_scene(&solids, elevation, 0.0, k)).collect();
                    let clouds: Vec<_> = views.iter().map(|v| v.0.clone()).collect();
                    let region = region_of(&clouds, true).expect("region");
                    let (height, _) = plane_in_world(&region, &views[0].1);
                    assert!((height - top).abs() < 0.5, "{name} on a disc R {radius} h {top}, {elevation} deg: plane {height:.2} mm over the table");
                }
            }
        }
    }

    /// A marker pass on the simulator's turntable whose region was wrong at first: `shift` mm
    /// above the disc's top. Returns the plane's height over the disc's top at the end, and the
    /// share of the fused points that lies off the turntable.
    fn marker_pass_from_a_wrong_region(shift: f32) -> (f32, f32) {
        marker_pass(shift, scancraft_driver::mock::MockMotion::default().turntable_step_rad)
    }

    /// The same, `step` radians of turn a frame, 40 frames.
    fn marker_pass(shift: f32, step: f32) -> (f32, f32) {
        use scancraft_driver::mock::{MockDevice, MockMotion};
        let config = scancraft_driver::ScanConfig {
            turntable_mode: scancraft_driver::TurntableMode::TurntableContinuous,
            tracking: scancraft_driver::TrackingMode::Marker,
            color_texture: false,
            ..Default::default()
        };
        let motion = MockMotion { table_markers: 13, turntable_step_rad: step, ..Default::default() };
        let options = crate::PipelineOptions { laser: crate::LaserPlanesChoice::Online, ..Default::default() };
        let mut pipeline = crate::pipeline_with(&config, 250.0, 500.0, &options).unwrap();
        let truth = MockDevice::scan_truth(&config, &motion, 1);
        let top = region_in_frame(TurntableRegion { normal: Vec3::Z, offset: 0.0, center: Vec3::ZERO, radius_mm: 145.0, height_mm: 120.0, plane_margin_mm: 3.0, base: None }, &truth.inverse());
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(250.0, 500.0)), TurntableConfig::default());
        filter.region = Some(TurntableRegion { offset: top.offset + shift, center: top.center + top.normal * shift, ..top });
        filter.pending_anchor = true;
        pipeline.depth = Box::new(filter);
        let mut tracker = Tracker::with_config(scancraft_slam::TrackerConfig { fusion_voxel_mm: 1.0, ..Default::default() });
        let mut to_disc = None;
        for i in 1..=40 {
            let status = pipeline.process(&MockDevice::scan_frame(&config, &motion, i), &mut tracker);
            if let Some(s) = status.filter(|s| !matches!(s.state, TrackingState::Lost | TrackingState::Idle) && to_disc.is_none()) {
                to_disc = Some(crate::compose(&MockDevice::scan_truth(&config, &motion, i), &s.current_pose.inverse()));
            }
        }
        let to_disc = to_disc.expect("tracked");
        let fused = tracker.fused_points();
        let off = fused.iter().filter(|p| {
            let q = to_disc.transform_point3(Vec3::from(p.position));
            q.z < -4.0 || q.truncate().length() > 110.0
        }).count();
        let region = pipeline.turntable_region().expect("region");
        (region.height_of(top.center) * -1.0, off as f32 / fused.len().max(1) as f32)
    }

    /// 2026-12-22: the marker tracker noticed after five frames that the region's plane carries
    /// none of the stickers that turn, but the crop kept the region for the whole pass. The still
    /// stickers on the table show that the plane is the table's.
    #[test]
    fn turning_stickers_correct_a_region_on_the_table() {
        let (height, off) = marker_pass_from_a_wrong_region(-8.0);
        assert!(height.abs() < 1.0, "plane {height:.2} mm over the disc");
        assert!(off < 0.10, "{:.1} % of the cloud is off the turntable", 100.0 * off);
    }

    /// Stickers count as still from about 1.5 degrees of turn on. The plane goes up only when the
    /// object has turned [`STILL_TURN_DEG`] against them: after 4 degrees it is where it was.
    #[test]
    fn a_plane_is_not_raised_before_the_object_has_turned_enough() {
        let (height, _) = marker_pass(-8.0, 0.1f32.to_radians());
        assert!((height + 8.0).abs() < 1.0, "plane {height:.2} mm over the disc after 4 degrees");
        let (height, _) = marker_pass(-8.0, 0.25f32.to_radians());
        assert!(height.abs() < 1.0, "plane {height:.2} mm over the disc after 10 degrees");
    }

    /// The same for a region on a flat face of the part: the stickers below it turn too, so what
    /// they stick to belongs to the object.
    #[test]
    fn turning_stickers_lower_a_region_on_the_part() {
        let (height, _) = marker_pass_from_a_wrong_region(20.0);
        assert!(height.abs() < 1.0, "plane {height:.2} mm over the disc");
    }

    /// A flat round part of 85 mm radius and 35 mm height with a small knob, on a table without a
    /// disc: the frames of a marker pass, the filter after the first three, and where four stickers
    /// `on` a circle of radius `at` and height `z` are (sensor frame).
    fn flat_round_part() -> (Vec<PointCloud>, Transform, TurntableFilter) {
        let solids = [Solid::Round([0.0; 2], 85.0, 0.0, 35.0), Solid::Round([5.0; 2], 15.0, 35.0, 95.0)];
        let views: Vec<_> = (0..12).map(|k| table_scene(&solids, 35.0, 0.0, k)).collect();
        let clouds: Vec<_> = views.iter().map(|v| v.0.clone()).collect();
        let filter = filter_after(&clouds[..3], true);
        (clouds, views[0].1, filter)
    }

    fn stickers(count: usize, at: f32, z: f32, pose: &Transform) -> Vec<Vec3> {
        (0..count).map(|k| Vec2::from_angle(k as f32 * 2.1) * at).map(|q| pose.inverse().transform_point3(q.extend(z))).collect()
    }

    /// Review of 2026-12-22: with all stickers on a flat round part and none on the turntable, "no
    /// sticker lies on the plane" lifted the right plane onto the part and cut its side off.
    #[test]
    fn stickers_on_the_part_alone_do_not_move_the_plane() {
        let (clouds, pose, mut filter) = flat_round_part();
        let before = *filter.region().unwrap();
        assert!(plane_in_world(&before, &pose).0.abs() < 0.5, "the first plane is the table");
        let on_the_part = stickers(6, 70.0, 35.0, &pose);
        for cloud in &clouds[3..] {
            see(&mut filter, cloud).unwrap();
            filter.review(&on_the_part, &[], &Transform::default());
        }
        assert_eq!(*filter.region().unwrap(), before);
        // Two still stickers on the table are no proof either.
        for cloud in &clouds[3..] {
            see(&mut filter, cloud).unwrap();
            filter.review(&on_the_part, &stickers(2, 130.0, 0.0, &pose), &Transform::default());
        }
        assert_eq!(*filter.region().unwrap(), before);
    }

    /// Still stickers lie on the plane, and all turning ones but one on a flat face higher up. That one
    /// sticks to the side of the part under the face: the face is no turntable.
    #[test]
    fn a_turning_sticker_below_a_face_keeps_the_plane_down() {
        let (clouds, pose, mut filter) = flat_round_part();
        let before = *filter.region().unwrap();
        let turning = [stickers(6, 70.0, 35.0, &pose), stickers(1, 85.0, 15.0, &pose)].concat();
        for cloud in &clouds[3..] {
            see(&mut filter, cloud).unwrap();
            filter.review(&turning, &stickers(5, 130.0, 0.0, &pose), &Transform::default());
        }
        assert_eq!(*filter.region().unwrap(), before);
    }

    /// If still stickers show that the plane found first is the table, the turning ones may lift
    /// it, but what stands between the two stays: it turns too.
    #[test]
    fn a_plane_shown_to_stand_still_is_raised_without_a_cut() {
        let (clouds, pose, mut filter) = flat_round_part();
        for cloud in &clouds[3..] {
            see(&mut filter, cloud).unwrap();
            filter.review(&stickers(6, 70.0, 35.0, &pose), &stickers(5, 130.0, 0.0, &pose), &Transform::default());
        }
        let region = *filter.region().unwrap();
        assert!((plane_in_world(&region, &pose).0 - 35.0).abs() < 0.5, "{region:?}");
        let (all, out) = part_left_out(&region, &clouds[0], &pose, |q| q.truncate().length() < 87.0);
        assert!(all > 1000 && out * 200 <= all, "{out} of {all} points of the part left out");
        assert!(!region.contains(pose.inverse().transform_point3(Vec3::new(120.0, 0.0, 0.5))), "the table stays out");
    }

    /// A disc found in one frame is judged with that frame's marker pose or not at all: a scanner
    /// held in the hand is somewhere else in the next one.
    #[test]
    fn a_disc_found_in_an_earlier_frame_is_forgotten() {
        let (clouds, pose, mut filter) = flat_round_part();
        let (turning, still) = (stickers(6, 70.0, 35.0, &pose), stickers(5, 130.0, 0.0, &pose));
        see(&mut filter, &clouds[3]).unwrap();
        filter.review(&turning, &still, &Transform::default()); // the search begins
        see(&mut filter, &clouds[4]).unwrap();
        assert!(filter.review.as_ref().is_some_and(|r| r.candidate.is_some()), "found, and the markers give no pose in this frame");
        see(&mut filter, &clouds[5]).unwrap();
        assert!(filter.review.as_ref().is_some_and(|r| r.candidate.is_none()));
    }

    /// The region of a marker pass taken from the round foot of the part (the turntable's rim is
    /// out of view), with stickers on the turntable around it: they turn and lie below the plane,
    /// further out than the foot reaches.
    #[test]
    fn stickers_beside_a_round_foot_lower_the_plane_to_the_turntable() {
        let solids = [Solid::Round([0.0; 2], 60.0, 0.0, 15.0), Solid::Round([4.0, 3.0], 25.0, 15.0, 70.0)];
        let (cloud, pose) = table_scene(&solids, 35.0, 0.0, 2);
        let mut filter = filter_after(&[cloud.clone()], true);
        let first = *filter.region().unwrap();
        assert!((plane_in_world(&first, &pose).0 - 15.0).abs() < 0.5 && first.radius_mm < 95.0, "the foot was not taken for the disc: {first:?}");
        filter.review(&stickers(6, 102.0, 0.0, &pose), &[], &Transform::default());
        let region = *filter.region().unwrap();
        assert!(plane_in_world(&region, &pose).0.abs() < 0.5, "{region:?}");
        assert!((100.0..110.0).contains(&region.radius_mm) && region.base.is_none(), "reaches out to the stickers: {region:?}");
        let (all, out) = part_left_out(&region, &cloud, &pose, |q| q.truncate().length() < 62.0);
        assert!(all > 1000 && out == 0, "{out} of {all} points of the part left out");
    }

    fn unsupported_layers(front: usize, rear: usize) -> FrameGeometry {
        let config = TurntableConfig { init_frames: 1, ..Default::default() };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(200., 600.)), config).require_visible_support();
        filter.hybrid_background(200.);
        let mut points = vec![scancraft_core::Point3D::new([0., 240., 0.]); front];
        points.extend(vec![scancraft_core::Point3D::new([0., 410., 0.]); rear]);
        let depth = scancraft_core::DepthMap::new(2, 1, 1., vec![240, 410]);
        filter.filter_geometry(FrameGeometry { cloud: PointCloud::from_points(points), depth: Some(depth), depth_cropped: false }).unwrap()
    }

    #[test]
    fn flange_behind_cap_survives_for_fusion() {
        let g = unsupported_layers(6000, 1800);
        assert_eq!(g.cloud.len(), 7800);
        assert_eq!(g.depth.unwrap().data, [240, 410]);
    }

    #[test]
    fn foreground_card_cannot_erase_the_part() {
        let g = unsupported_layers(2000, 8000);
        assert_eq!(g.cloud.points.iter().filter(|p| p.position[1] == 410.).count(), 8000);
    }

    #[test]
    fn registration_subset_still_fuses_both_layers_of_the_keyframe() {
        let config = TurntableConfig { init_frames: 1, ..Default::default() };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(200., 600.)), config).require_visible_support();
        filter.hybrid_background(200.);
        let mut pipeline = crate::pipeline_with(&Default::default(), 200., 600., &Default::default()).unwrap();
        pipeline.depth = Box::new(filter);
        let mut tracker = Tracker::new();
        // Two vertical surfaces separated by 170 mm. A foreground card
        // covers 2,000 pixels, leaving 8,000 visible on the rear surface.
        let mut frame = SensorFrame::new(1, 66);
        let pixels = (0..10000).map(|i| if i % 100 < 20 { 240 } else { 410 }).collect();
        frame.depth = Some(DepthMap::new(100, 100, 1., pixels).with_intrinsics(
            PinholeIntrinsics { fx: 160., fy: 160., cx: 50., cy: 50. },
        ));
        assert!(pipeline.process(&frame, &mut tracker).unwrap().keyframe.is_some());
        tracker.flush();
        let cloud = tracker.fused_points();
        assert!(cloud.iter().any(|p| p.position[1] > 400.));
        assert!(cloud.iter().any(|p| p.position[1] < 250.));
        assert_eq!(pipeline.depth.registration_subsets(), 1);
    }

    #[test]
    fn separated_background_does_not_anchor_an_unsupported_turntable() {
        let config = TurntableConfig { init_frames: 1, ..Default::default() };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), config).require_visible_support();
        let mut points = Vec::new();
        for y in [250., 280., 450., 490.] {
            for x in 0..50 {
                for z in 0..40 {
                    points.push(scancraft_core::Point3D::new([x as f32, y, z as f32]));
                }
            }
        }
        let cloud = PointCloud::from_points(points);
        filter.hybrid_background(250.);
        assert!(!filter.split_distant_layer);
        filter.hybrid_background(200.);
        for _ in 0..8 {
            let depth = scancraft_core::DepthMap::new(4, 1, 0.1, vec![2500, 2800, 4500, 4900]);
            let mut g = filter.filter_geometry(FrameGeometry { cloud: cloud.clone(), depth: Some(depth), depth_cropped: false }).unwrap();
            assert_eq!(filter.registration_view(&mut g).unwrap().len(), 8000);
            assert_eq!(g.depth.unwrap().data, vec![2500, 2800, 0, 0]);
            assert_eq!(g.cloud.len(), 4000);
            assert!(g.cloud.points.iter().all(|p| p.position[1] <= 280.));
        }
        // The rear layer now has too few samples to trigger a fresh
        // split. Registration keeps its established boundary anyway.
        let mut g = FrameGeometry { cloud: cloud.clone(), ..Default::default() };
        g.cloud.points.truncate(4100);
        assert!(registration_limit(&g.cloud).is_none());
        assert_eq!(filter.registration_view(&mut g).unwrap().len(), 4100);
        assert_eq!(g.cloud.len(), 4000);
    }

    #[test]
    fn restart_resets_distant_layer_registration_state() {
        let config = TurntableConfig { init_frames: 1, ..Default::default() };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(200., 600.)), config).require_visible_support();
        filter.hybrid_background(200.);
        filter.uncropped = true;
        let layered = |front_y: f32, rear_y: f32| {
            let mut points = vec![scancraft_core::Point3D::new([0., front_y, 0.]); 2000];
            points.extend(vec![scancraft_core::Point3D::new([0., rear_y, 0.]); 8000]);
            FrameGeometry { cloud: PointCloud::from_points(points), ..Default::default() }
        };

        // An armed search that finds no boundary returns None. Restarting must
        // not spend the pass's only opportunity to choose one.
        let mut no_boundary = FrameGeometry {
            cloud: PointCloud::from_points(vec![scancraft_core::Point3D::new([0., 240., 0.]); 1000]),
            ..Default::default()
        };
        assert!(filter.registration_view(&mut no_boundary).is_none());
        filter.restart_region_search();
        filter.uncropped = true;
        let mut part = layered(500., 670.);
        assert_eq!(filter.registration_view(&mut part).expect("restart re-arms the split").len(), 10000);
        assert_eq!(part.cloud.len(), 2000);
        assert!(part.cloud.points.iter().all(|p| p.position[1] == 500.));
        assert_eq!(filter.registration_subsets(), 1);

        // The boundary latched for that part belongs to the abandoned scene,
        // and the diagnostic count remains cumulative across the restart.
        filter.restart_region_search();
        assert_eq!(filter.registration_limit_mm, None);
        assert!(filter.split_distant_layer);
        assert_eq!(filter.registration_subsets(), 1);
        filter.uncropped = true;
        let mut later_part = layered(800., 970.);
        assert_eq!(filter.registration_view(&mut later_part).expect("restart chooses a fresh boundary").len(), 10000);
        assert_eq!(later_part.cloud.len(), 2000);
        assert!(later_part.cloud.points.iter().all(|p| p.position[1] == 800.));
        assert_eq!(filter.registration_subsets(), 2);
    }

    /// On-device depth whose surface comes as the fill as well.
    struct Doubled(OnDeviceDepth, PointCloud);

    impl DepthSource for Doubled {
        fn name(&self) -> &'static str {
            "doubled"
        }
        fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
            let geometry = self.0.process(frame)?;
            self.1 = geometry.cloud.clone();
            Some(geometry)
        }
        fn take_fill(&mut self, _: &SensorFrame) -> Option<crate::FrameFill> {
            let cloud = std::mem::take(&mut self.1);
            (!cloud.is_empty()).then(|| Box::new(move || cloud) as crate::FrameFill)
        }
    }

    #[test]
    fn what_only_the_dots_place_is_cut_like_the_frame() {
        let config = TurntableConfig { init_frames: 1, ..Default::default() };
        let mut filter = TurntableFilter::new(Box::new(Doubled(OnDeviceDepth::new(150.0, 600.0), PointCloud::new())), config);
        let (mut kept, mut seen) = (0, 0);
        for i in 0..6 {
            let all = OnDeviceDepth::new(150.0, 600.0).process(&frame(i, 0.0)).unwrap().cloud.len();
            let Some(geometry) = filter.process(&frame(i, 0.0)) else { continue };
            let fill = filter.take_fill(&frame(i, 0.0)).unwrap()();
            assert_eq!(fill.points, geometry.cloud.points, "frame {i}");
            assert!(filter.take_fill(&frame(i, 0.0)).is_none(), "frame {i}: handed out once");
            (kept, seen) = (kept + fill.len(), seen + all);
        }
        assert!(filter.region().is_some());
        assert!(kept > 0 && kept < seen, "{kept} of {seen}: the scene has something to cut");
    }

    #[test]
    fn a_dense_front_face_cannot_hide_a_distinct_remote_wall() {
        let mut points = vec![scancraft_core::Point3D::new([0., 240., 0.]); 6000];
        points.extend(vec![scancraft_core::Point3D::new([0., 450., 0.]); 800]);
        assert_eq!(registration_limit(&PointCloud::from_points(points)), Some(435.));
    }

    #[test]
    fn continuous_depth_and_small_foreground_clutter_do_not_cut_the_part() {
        let mut points = vec![scancraft_core::Point3D::new([0., 180., 0.]); 40];
        for i in 0..4000 {
            points.push(scancraft_core::Point3D::new([0., 300. + (i % 230) as f32, 0.]));
        }
        assert_eq!(registration_limit(&PointCloud::from_points(points)), None);
    }

    #[test]
    fn support_can_be_acquired_after_an_uncropped_frame() {
        let config = TurntableConfig { init_frames: 1, ..Default::default() };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), config).require_visible_support();
        let cloud = PointCloud { points: vec![scancraft_core::Point3D::new([0.0, 300.0, 0.0])], ..Default::default() };
        assert_eq!(filter.filter_geometry(FrameGeometry { cloud, ..Default::default() }).unwrap().cloud.len(), 1);
        assert_eq!(filter.turntable_state(), Some(TurntableState::NoSupport));
        for i in 1..5 {
            filter.process(&frame(i, 0.0)).unwrap();
        }
        let visible = frame(5, 0.0);
        let began = std::time::Instant::now();
        filter.process(&visible).unwrap();
        assert!(filter.region().is_some(), "a visible platter after the initial frame gets a crop");
        assert_eq!(filter.turntable_state(), Some(TurntableState::Cropped));
        assert!(filter.selects_volume());
        println!("simulator frame with support retry: {:.2} ms", began.elapsed().as_secs_f64() * 1000.0);
    }

    #[test]
    fn support_retries_stop_after_thirty_degrees() {
        let config = TurntableConfig { init_frames: 1, ..Default::default() };
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), config).require_visible_support();
        filter.set_predicted_pose(Some(scancraft_core::Transform::default()));
        let cloud = PointCloud { points: vec![scancraft_core::Point3D::new([0.0, 300.0, 0.0])], ..Default::default() };
        filter.filter_geometry(FrameGeometry { cloud, ..Default::default() }).unwrap();
        filter.set_predicted_pose(Some(scancraft_core::Transform::from_rotation_translation(
            Quat::from_rotation_z(31.0_f32.to_radians()), Vec3::ZERO,
        )));
        for i in 1..=10 {
            filter.process(&frame(i, 0.0)).unwrap();
        }
        assert!(filter.retry_stopped);
        assert!(filter.region().is_none());
    }

    #[test]
    fn uncropped_turntable_still_ignores_the_scanner_imu() {
        let depth = solid_scene(-22.0, 40.0, |o, d| {
            ray_box(o, d, Vec3::new(-60.0, -40.0, 0.0), Vec3::new(60.0, -39.0, 80.0)).unwrap_or(f32::INFINITY)
        });
        let (filter, _) = initialize_solid_scene(depth);
        assert!(filter.region().is_none());
        assert!(filter.sensor_static());
    }

    #[test]
    fn wide_box_on_thick_platter_keeps_the_platter_plane() {
        let top = 30.0;
        let tilt = 35.0_f32;
        let aim = 60.0;
        let depth = solid_scene(tilt, aim, |o, d| {
            let part = ray_box(o, d, Vec3::new(-65.0, -60.0, top), Vec3::new(65.0, 60.0, top + 70.0));
            let platter = ray_cylinder(o, d, DISC_R, 0.0, top);
            let table = if d.z < 0.0 { -o.z / d.z } else { f32::INFINITY };
            table.min(platter.unwrap_or(f32::INFINITY)).min(part.unwrap_or(f32::INFINITY))
        });
        let points: Vec<_> = depth.to_point_cloud(200.0, 600.0).points.iter().map(|p| Vec3::from_array(p.position)).collect();
        let rotation = Quat::from_rotation_x(tilt.to_radians());
        let sensor_at_platter = Vec3::Y * 300.0 + rotation * (Vec3::Z * (top - aim));
        let normal = rotation * Vec3::Z;
        let plane = Plane { normal, d: -normal.dot(sensor_at_platter) };
        let result = region_on_plane(&points, &points, &TurntableConfig::default(), Search::Support, plane).expect("visible platter and skirt");
        assert!(result.region.height_of(sensor_at_platter).abs() < 1.0);
    }

    #[test]
    fn region_keeps_only_the_object() {
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default()).require_visible_support();
        for i in 0..2 {
            assert!(filter.process(&frame(i, 0.0)).is_none(), "still pooling");
        }
        let geometry = filter.process(&frame(2, 0.0)).expect("region found after three frames");
        let region = *filter.region().unwrap();

        // The plane is the disc top (world z = 15), seen from the sensor.
        let to_sensor = sensor_pose().inverse();
        let world_up = to_sensor.rotation * Vec3::Z;
        assert!(region.normal.dot(world_up) > 0.999, "normal {:?} vs up {world_up:?}", region.normal);
        let disc_top = to_sensor.transform_point3(Vec3::new(0.0, 0.0, DISC_TOP));
        assert!(region.height_of(disc_top).abs() < 1.0, "plane at the disc top: {}", region.height_of(disc_top));
        // The axis estimate is near the turntable centre, and the cylinder holds the object.
        let axis_error = (region.center - disc_top).length();
        assert!(axis_error < 25.0, "centre {axis_error:.1} mm off the axis");
        // The object reaches 49 mm from the axis: it must stay inside while turning.
        assert!(region.radius_mm > 49.0 + axis_error && region.radius_mm < 140.0, "radius {}", region.radius_mm);
        assert!(region.height_mm > 48.0 && region.height_mm < 90.0, "height {}", region.height_mm);

        // Only object points pass: everything left lies on a sphere.
        let full = render(0.0).to_point_cloud(150.0, 600.0).len();
        assert!(geometry.cloud.len() > 500 && geometry.cloud.len() < full / 3, "{} of {full}", geometry.cloud.len());
        let to_world = sensor_pose();
        for p in &geometry.cloud.points {
            let w = to_world.transform_point3(Vec3::from(p.position));
            let off_sphere = object().iter().map(|(c, r)| ((w - *c).length() - r).abs()).fold(f32::MAX, f32::min);
            assert!(off_sphere < 1.5, "point {w:?} is {off_sphere:.2} mm off the object");
        }
        assert!(geometry.depth.is_some(), "the depth image is passed on for visibility checks");
    }

    /// Relative rotation angle between two poses.
    fn angle_between(a: &Transform, b: &Transform) -> f32 {
        a.rotation.angle_between(b.rotation)
    }

    /// Pooled sensor-frame points (camera looking +Y, Z up): a big table at z=0, a filled
    /// disc top of radius 100 at z=15, and a body of radius 40 standing on it. The disc layer
    /// is raised and its rim fitted, so the body extent is 40 mm.
    fn disc_scene_points() -> Vec<Vec3> {
        scene_with_disc(100.0)
    }

    fn scene_with_disc(radius: f32) -> Vec<Vec3> {
        let mut pts = Vec::new();
        for ix in -50..=50 {
            for iy in 0..=80 {
                pts.push(Vec3::new(ix as f32 * 4.0, 100.0 + iy as f32 * 5.0, 0.0));
            }
        }
        for ix in -60..=60 {
            for iy in -60..=60 {
                let (x, y) = (ix as f32 * 3.0, 300.0 + iy as f32 * 3.0);
                if (x * x + (y - 300.0).powi(2)).sqrt() <= radius {
                    pts.push(Vec3::new(x, y, 15.0));
                }
            }
        }
        for ia in 0..144 {
            let a = ia as f32 * std::f32::consts::TAU / 144.0;
            for iz in 0..30 {
                pts.push(Vec3::new(40.0 * a.cos(), 300.0 + 40.0 * a.sin(), 15.0 + iz as f32 * 2.0));
            }
        }
        for ix in -20..=20 {
            for iy in -20..=20 {
                let (x, y) = (ix as f32 * 2.0, 300.0 + iy as f32 * 2.0);
                if (x * x + (y - 300.0).powi(2)).sqrt() <= 40.0 {
                    pts.push(Vec3::new(x, y, 75.0));
                }
            }
        }
        pts
    }

    /// H1/M4: with the disc rim fitted (radius 100), the capture radius must be at least the
    /// disc radius + 15 mm margin, even though the visible body extent is only 40 mm (the
    /// tight 1.15x+10 value would be 56 mm and cut a handle hidden at the start).
    #[test]
    fn disc_fitted_radius_covers_the_disc_plus_margin() {
        let region = estimate_region(&disc_scene_points(), &TurntableConfig::default()).expect("region");
        // The synthetic disc's outermost grid points sit at ~99.5 mm, so the fitted
        // radius + 15 mm margin is ~114.5 mm.
        assert!(region.radius_mm >= 114.0, "radius {} must cover the fitted disc + 15", region.radius_mm);
        assert!(region.radius_mm < 140.0, "radius {} stays tight enough to leave the wall out", region.radius_mm);
        // M4: the laser line volume keeps the pre-merge floor (1.5*extent + 25, then its own
        // auto margin): extent 40 -> at least 110 mm.
        let mut filter = TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default());
        filter.region = Some(region);
        let volume = filter.line_volume(region, false);
        assert!(volume.radius_mm >= 108.0, "line volume radius {} below the old floor", volume.radius_mm);
    }

    /// Column + shoulder scene for L2: a 30 mm column, a flat layer at height `top`
    /// (full disc when `full`, a quarter disc otherwise), and a knob above it.
    fn column_scene_points(top: f32, full: bool) -> Vec<Vec3> {
        let mut pts = Vec::new();
        for ix in -40..=40 {
            for iy in 0..=80 {
                pts.push(Vec3::new(ix as f32 * 5.0, 100.0 + iy as f32 * 5.0, 0.0));
            }
        }
        for ia in 0..60 {
            let a = ia as f32 * std::f32::consts::TAU / 60.0;
            for iz in 0..25 {
                pts.push(Vec3::new(30.0 * a.cos(), 300.0 + 30.0 * a.sin(), 3.0 + (top - 3.0) * iz as f32 / 24.0));
            }
        }
        for ix in -60..=60 {
            for iy in -60..=60 {
                let (x, y) = (ix as f32 * 1.6, 300.0 + iy as f32 * 1.6);
                let r = (x * x + (y - 300.0).powi(2)).sqrt();
                let ang = (y - 300.0).atan2(x).to_degrees();
                if r > 30.0 && r <= 60.0 && (full || (-180.0..-90.0).contains(&ang)) {
                    pts.push(Vec3::new(x, y, top));
                }
            }
        }
        for ia in 0..80 {
            let a = ia as f32 * std::f32::consts::TAU / 80.0;
            for iz in 0..25 {
                pts.push(Vec3::new(15.0 * a.cos(), 300.0 + 15.0 * a.sin(), top + iz as f32 * 1.4));
            }
        }
        pts
    }

    /// L2: a dominant flat layer 50 mm above the table (a part shoulder) must not become
    /// the disc plane, and a layer within 40 mm whose rim fit fails (quarter disc) must
    /// not either. The plane stays on the table and the column body is kept.
    #[test]
    fn a_part_shoulder_must_not_become_the_disc_layer() {
        let region = estimate_region(&column_scene_points(50.0, true), &TurntableConfig::default()).expect("region");
        assert!(region.offset.abs() < 40.0, "plane raised to the shoulder: offset {}", region.offset);
        let column_pt = Vec3::new(0.0, 270.0, 25.0);
        assert!(region.contains(column_pt), "column body below the shoulder must be kept");
        let region = estimate_region(&column_scene_points(30.0, false), &TurntableConfig::default()).expect("region");
        assert!(region.offset.abs() < 10.0, "plane raised on a failed rim fit: offset {}", region.offset);
        assert!(region.contains(Vec3::new(0.0, 270.0, 15.0)), "column body must be kept");
    }

    /// H1 growth: a part surface at radius 80 (outside the initial 50) that stays put in
    /// the object frame while the turntable turns grows the radius; static points at
    /// radius 120 in the sensor frame sweep through the object frame and must not.
    #[test]
    fn confirmed_part_surface_grows_the_radius_but_static_points_do_not() {
        use crate::FrameGeometry;
        let region = simple_region();
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        let axis = region.center;
        let rz_about_axis = |deg: f32| {
            let q = Quat::from_rotation_z(deg.to_radians());
            Transform { rotation: q, translation: axis - q * axis, scale: Vec3::ONE }
        };
        // A local arc of part surface (a feature turning into view), not a full
        // ring: a rotationally symmetric surface would have shown its extent from
        // the first frames and is vetoed by the ring-coverage rule (review M2).
        let part: Vec<Vec3> = [30.0f32, 50.0].iter().flat_map(|&h| {
            (0..=6).map(move |i| {
                let a = i as f32 * 15.0f32.to_radians();
                Vec3::new(axis.x + 80.0 * a.cos(), axis.y + 80.0 * a.sin(), axis.z + h)
            })
        }).collect();
        // Static wall plane behind the object (sensor frame): sweeps through the object
        // frame as the turntable turns, dwelling in any one voxel for a few degrees.
        let wall: Vec<Vec3> = (-25..=25).flat_map(|i| {
            [20.0f32, 40.0, 60.0].map(move |h| Vec3::new(axis.x + i as f32 * 8.0, axis.y + 120.0, axis.z + h))
        }).collect();
        for frame in 0..45u64 {
            let pred = rz_about_axis(frame as f32 * 2.0);
            filter.set_tracker_lost(0);
            filter.set_predicted_pose(Some(pred));
            let mut cloud = PointCloud::new();
            // Part points arrive where the predicted pose puts the object-frame surface;
            // wall points are fixed in the sensor frame.
            for &q in &part {
                cloud.push(scancraft_core::Point3D::new(pred.inverse().transform_point3(q).to_array()));
            }
            for &w in &wall {
                cloud.push(scancraft_core::Point3D::new(w.to_array()));
            }
            let _ = filter.filter_geometry(FrameGeometry { cloud, depth: None, depth_cropped: false }).expect("geometry");
        }
        let grown = filter.object_region.expect("object region").radius_mm;
        assert!(grown >= 83.0 && grown < 100.0, "radius grew to the part (80+margin) but not to the static wall (120): {grown}");
        assert!(filter.region().unwrap().radius_mm >= 83.0, "sensor region radius grows too (Marker zone)");
    }

    /// Review H1 (run 2): the sensor-frame region radius must keep the pre-merge floor
    /// (1.5*extent + 25) even when the disc fit succeeds and the extent is large: at
    /// extent 90 on a 100 mm disc the old radius was 160 mm, the tight disc-centred
    /// value is 115 mm. The floor feeds the Marker split zone and the Marker-pass crop.
    #[test]
    fn sensor_region_keeps_the_pre_merge_floor_for_large_extents() {
        let mut pts = Vec::new();
        for ix in -50..=50 {
            for iy in 0..=80 {
                pts.push(Vec3::new(ix as f32 * 4.0, 100.0 + iy as f32 * 5.0, 0.0));
            }
        }
        for ix in -60..=60 {
            for iy in -60..=60 {
                let (x, y) = (ix as f32 * 3.0, 300.0 + iy as f32 * 3.0);
                if (x * x + (y - 300.0).powi(2)).sqrt() <= 100.0 {
                    pts.push(Vec3::new(x, y, 15.0));
                }
            }
        }
        for ia in 0..144 {
            let a = ia as f32 * std::f32::consts::TAU / 144.0;
            for iz in 0..30 {
                pts.push(Vec3::new(90.0 * a.cos(), 300.0 + 90.0 * a.sin(), 15.0 + iz as f32 * 2.0));
            }
        }
        for ix in -45..=45 {
            for iy in -45..=45 {
                let (x, y) = (ix as f32 * 2.0, 300.0 + iy as f32 * 2.0);
                if (x * x + (y - 300.0).powi(2)).sqrt() <= 90.0 {
                    pts.push(Vec3::new(x, y, 75.0));
                }
            }
        }
        let region = estimate_region(&pts, &TurntableConfig::default()).expect("region");
        assert!(region.radius_mm >= 155.0, "radius {} below the pre-merge floor for extent 90 (1.5*90+25=160)", region.radius_mm);
    }

    #[test]
    fn measured_disc_follows_the_observed_platter_and_rejects_recovery_frames() {
        let region = simple_region();
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        filter.disc_radius_mm = Some(100.0);
        let pose = Transform::default();
        filter.set_predicted_pose(Some(pose));
        filter.set_predicted_pose(Some(pose));
        let center = region.center + Vec3::new(12.0, -6.0, 5.0);
        let mut cloud = PointCloud::new();
        for x in -34..=34 {
            for y in -34..=34 {
                let d = Vec3::new(3.0 * x as f32, 3.0 * y as f32, 0.0);
                if d.length() <= 100.0 {
                    cloud.push(scancraft_core::Point3D::new((center + d).to_array()));
                }
            }
        }
        let disc = filter.measure_disc(&cloud).expect("enough platter plane and rim support");
        assert!(disc.center.distance(center) < 2.0);
        assert!((disc.radius_mm - 100.0).abs() < 3.0);
        assert!(disc.contains(center + Vec3::X * 88.0));
        assert!(!disc.contains(center + Vec3::new(88.0, 0.0, 4.0)));
        assert!(!disc.contains(center + Vec3::X * 110.0));
        filter.gap_uncertain = true;
        assert!(filter.measure_disc(&cloud).is_none());
    }

    /// Review M2 (run 2): a static shelf (surface of revolution) above the disc plane
    /// occupies the same object-frame ring at every azimuth, episode after episode, so
    /// its voxels span the whole turn and would confirm growth. It must not.
    #[test]
    fn a_static_shelf_does_not_grow_the_radius() {
        check_static_shelf(360);
    }

    #[test]
    fn partial_static_shelf_arcs_do_not_grow_the_radius() {
        for arc in [100, 120, 140] {
            check_static_shelf(arc);
        }
    }

    #[test]
    fn narrow_static_shelf_arcs_do_not_grow_the_radius() {
        for arc in (55..=85).step_by(5) {
            check_static_shelf(arc);
        }
    }

    #[test]
    fn opposite_handles_in_one_ring_can_grow_the_radius() {
        check_handle_growth(false);
    }

    #[test]
    fn a_late_handle_can_grow_after_static_clutter_crosses_its_ring() {
        check_handle_growth(true);
    }

    fn check_handle_growth(late: bool) {
        let region = simple_region();
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        let axis = region.center;
        for i in 0..135 {
            let rotation = Quat::from_rotation_z((i as f32 * 2.0).to_radians());
            let pose = Transform::from_rotation_translation(rotation, axis - rotation * axis);
            filter.set_predicted_pose(Some(pose));
            let mut cloud = PointCloud::new();
            if late {
                cloud.push(scancraft_core::Point3D::new((axis + Vec3::new(0.0, 83.0, 34.0)).to_array()));
            }
            if !late || i >= 81 {
                for x in if late { &[-83.0][..] } else { &[-83.0, 83.0][..] } {
                    let handle = axis + Vec3::new(*x, 0.0, 34.0);
                    cloud.push(scancraft_core::Point3D::new(pose.inverse().transform_point3(handle).to_array()));
                }
            }
            filter.observe_growth(&cloud.points);
        }
        let radius = filter.object_region.unwrap().radius_mm;
        assert!((87.0..89.0).contains(&radius), "the handle should grow the radius, got {radius}");
    }

    fn check_static_shelf(arc_deg: usize) {
        use crate::FrameGeometry;
        let region = simple_region();
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        let axis = region.center;
        let rz_about_axis = |deg: f32| {
            let q = Quat::from_rotation_z(deg.to_radians());
            Transform { rotation: q, translation: axis - q * axis, scale: Vec3::ONE }
        };
        // Static shelf in the sensor frame: annulus r 70..190 at height +40 over the plane.
        let shelf: Vec<Vec3> = (70..=190).step_by(10).flat_map(|r| {
            (0..=arc_deg / 5).map(move |i| {
                let a = i as f32 * std::f32::consts::TAU / 72.0;
                Vec3::new(axis.x + r as f32 * a.cos(), axis.y + r as f32 * a.sin(), axis.z + 40.0)
            })
        }).collect();
        for frame in 0..60u64 {
            let pred = rz_about_axis(frame as f32 * 2.0);
            filter.set_tracker_lost(0);
            filter.set_predicted_pose(Some(pred));
            let mut cloud = PointCloud::new();
            for &w in &shelf {
                cloud.push(scancraft_core::Point3D::new(w.to_array()));
            }
            let _ = filter.filter_geometry(FrameGeometry { cloud, depth: None, depth_cropped: false }).expect("geometry");
        }
        let grown = filter.object_region.expect("object region").radius_mm;
        assert!(grown <= region.radius_mm + 5.0, "static shelf ({arc_deg} deg) grew the radius {region} -> {grown}", region = region.radius_mm);
    }

    /// Review M3 (run 2): a frame-index jump alone is not a delivery gap (the driver
    /// numbers packets; dropped duplicates/pairing skips make the index jump with no
    /// lost time). The gap test must use timestamps: normal spacing with a jumping
    /// index is clean; a timestamp jump of several periods is a gap.
    #[test]
    fn delivery_gap_is_read_from_timestamps_not_frame_indices() {
        let mut filter = plain_filter(simple_region());
        let feed = |filter: &mut TurntableFilter, index: u64, ts: u64| {
            let _ = filter.process(&SensorFrame::new(index, ts));
        };
        feed(&mut filter, 10, 1000);
        feed(&mut filter, 12, 1066); // index jump (a dropped duplicate), ts one period later
        assert!(!filter.gap_uncertain, "index jump at normal timestamp spacing is not a gap");
        feed(&mut filter, 13, 1132);
        assert!(!filter.gap_uncertain);
        feed(&mut filter, 14, 1400); // ~4 periods of silence
        assert!(filter.gap_uncertain, "timestamp jump is a delivery gap");
    }

    #[test]
    fn pop4_paired_cadence_keeps_fusion_and_prediction_clean_in_both_phases() {
        for (short, long) in [(56, 110), (56, 255)] {
            for intervals in [[short, long], [long, short]] {
                check_normal_cadence(intervals.into_iter().cycle().take(100));
            }
        }
    }

    #[test]
    fn steady_rate_drop_does_not_latch_recovery() {
        check_normal_cadence([66].into_iter().cycle().take(12).chain([110].into_iter().cycle().take(40)));
    }

    #[test]
    fn cadence_recognises_pairs_that_begin_after_a_short_run() {
        let mut filter = plain_filter(simple_region());
        let mut ts = 1000;
        filter.note_frame_timing(0, ts);
        for (i, dt) in [56, 56, 56, 255, 56, 255, 56, 255].into_iter().enumerate() {
            ts += dt;
            filter.note_frame_timing(i as u64 + 1, ts);
            assert_eq!(filter.gap_uncertain, i == 3, "interval {dt} at {i}");
        }
    }

    fn check_normal_cadence(intervals: impl IntoIterator<Item = u64>) {
        let region = simple_region();
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        let mut ts = 1000;
        filter.note_frame_timing(0, ts);
        filter.set_predicted_pose(Some(Transform::default()));
        for (idx, dt) in intervals.into_iter().enumerate() {
            filter.set_predicted_pose(Some(Transform::from_translation(Vec3::X * (idx + 1) as f32)));
            ts += dt;
            filter.note_frame_timing(idx as u64 + 1, ts);
            assert!(!filter.turntable_recovery_only(), "normal interval {dt} ms at index {idx}");
            if idx >= 1 {
                assert!(!filter.reckon.step_stale, "normal cadence invalidated the step at {idx}");
            }
        }
        filter.note_frame_timing(101, ts + 1500);
        assert!(filter.turntable_recovery_only());
        assert!(filter.reckon.step_stale);
    }

    /// Review M4 (run 2): with a moving scanner the dead-reckoned pose drifts far
    /// beyond +30 mm after 30+ lost frames, so the late widening must grow with the
    /// reckoned per-frame step instead of tightening to a fixed +30 mm.
    #[test]
    fn late_loss_widening_grows_with_the_reckoned_step() {
        let region = simple_region();
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        let step = |i: f32| Transform::from_translation(Vec3::X * 40.0 * i);
        filter.set_tracker_lost(0);
        for i in 0..4 {
            filter.set_predicted_pose(Some(step(i as f32)));
        }
        filter.set_tracker_lost(40);
        filter.set_predicted_pose(Some(step(3.0)));
        let (volume, _) = filter.object_volume().expect("volume while lost");
        assert!(volume.radius_mm >= region.radius_mm + 80.0, "moving-scanner late widening {} (region {})", volume.radius_mm, region.radius_mm);
    }

    /// Review M5 (run 2): the rim guard must not cut part surface overhanging the disc
    /// at low height on a clean (certain) frame — the predicted pose is then accurate
    /// and no disc crescent enters. It still cuts on uncertain frames.
    #[test]
    fn rim_guard_only_cuts_on_uncertain_frames() {
        let mut region = simple_region();
        region.radius_mm = 140.0; // the flange at r=120 is inside the capture cylinder
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        filter.disc_radius_mm = Some(100.0);
        let rz = |deg: f32| Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO);
        filter.set_tracker_lost(0);
        filter.set_predicted_pose(Some(rz(2.0)));
        filter.set_predicted_pose(Some(rz(4.0))); // clean one-frame step learned: certain
        let flange = region.center + Vec3::X * 120.0 + Vec3::Z * 5.0;
        let sensor_pt = rz(4.0).inverse().transform_point3(flange);
        assert!(filter.keeps(&region, sensor_pt), "low flange beyond the rim kept on a certain frame");
        filter.set_tracker_lost(3);
        filter.set_predicted_pose(Some(rz(4.0)));
        assert!(!filter.keeps(&region, sensor_pt), "disc crescent beyond the rim still cut while lost");
    }

    /// Review M5 (run 2): the depth mask carries the same rim guard as the cloud,
    /// so the visibility check does not see the crescent the cloud refused.
    #[test]
    fn depth_mask_carries_the_rim_guard() {
        let mut region = simple_region();
        region.radius_mm = 140.0;
        let k = PinholeIntrinsics { fx: 100.0, fy: 56.7, cx: 1.5, cy: 0.5 };
        let depth = DepthMap::new(40, 10, 0.1, vec![3000; 400]).with_intrinsics(k);
        let out = mask_depth_to_volume_guarded(&depth, &region, &Transform::default(), Some(100.0), 20.0);
        let at = |d: &DepthMap, u: usize, v: usize| d.data[v * 40 + u];
        assert_eq!(at(&out, 39, 9), 0, "beyond the rim at height 5 mm: guarded");
        assert_ne!(at(&out, 1, 9), 0, "inside the rim at the same height: kept");
        assert_ne!(at(&out, 39, 0), 0, "beyond the rim high up: kept");
        let plain = mask_depth_to_volume(&depth, &region, &Transform::default());
        assert_ne!(at(&plain, 39, 9), 0, "unguarded mask keeps the crescent pixel (the old behaviour)");
    }

    /// Review L8 (run 2): probe points held from the first frames of a feature's
    /// visibility are backfilled into the confirming frame, so the surface seen
    /// before confirmation (60 deg of turn) is not lost for the pass.
    #[test]
    fn growth_backfills_points_seen_before_confirmation() {
        assert!(backfills_early_probe(false, false), "early point from a clean frame was dropped");
    }

    #[test]
    fn growth_does_not_backfill_points_from_a_delivery_gap() {
        assert!(!backfills_early_probe(true, false), "early point from a gap frame was backfilled");
    }

    #[test]
    fn early_probe_survives_frames_that_do_not_become_keyframes() {
        assert!(backfills_early_probe(false, true));
    }

    fn backfills_early_probe(gap: bool, skip_first_offer: bool) -> bool {
        use crate::FrameGeometry;
        let region = simple_region();
        let mut filter = plain_filter(region);
        filter.object_region = Some(region);
        let axis = region.center;
        let rz_about_axis = |deg: f32| {
            let q = Quat::from_rotation_z(deg.to_radians());
            Transform { rotation: q, translation: axis - q * axis, scale: Vec3::ONE }
        };
        let arc: Vec<Vec3> = [30.0f32, 50.0].iter().flat_map(|&h| {
            (0..=6).map(move |i| {
                let a = i as f32 * 15.0f32.to_radians();
                Vec3::new(axis.x + 80.0 * a.cos(), axis.y + 80.0 * a.sin(), axis.z + h)
            })
        }).collect();
        // A marker point in the azimuth-0 voxel, present only in the first 10 frames.
        let marker_q = Vec3::new(axis.x + 83.0, axis.y, axis.z + 30.0);
        let mut first_offer = None;
        let mut backfilled = false;
        for frame in 0..45u64 {
            filter.gap_uncertain = gap && (2..10).contains(&frame);
            let pred = rz_about_axis(frame as f32 * 2.0);
            filter.set_tracker_lost(0);
            filter.set_predicted_pose(Some(pred));
            let mut cloud = PointCloud::new();
            for &q in &arc {
                cloud.push(scancraft_core::Point3D::new(pred.inverse().transform_point3(q).to_array()));
            }
            if (2..10).contains(&frame) {
                cloud.push(scancraft_core::Point3D::new(pred.inverse().transform_point3(marker_q).to_array()));
            }
            let mut geometry = filter.filter_geometry(FrameGeometry { cloud, depth: None, depth_cropped: false }).expect("geometry");
            filter.append_turntable_backfill(&mut geometry.cloud);
            let want_sensor = pred.inverse().transform_point3(marker_q);
            if geometry.cloud.points.iter().any(|p| Vec3::from(p.position).distance(want_sensor) < 1.0) {
                let first = *first_offer.get_or_insert(frame);
                if skip_first_offer && frame == first {
                    continue;
                }
                backfilled = true;
                filter.commit_turntable_backfill();
                let mut next = PointCloud::new();
                filter.append_turntable_backfill(&mut next);
                assert!(next.is_empty(), "a consumed keyframe must not receive the points again");
                break;
            }
        }
        assert!(filter.object_region.unwrap().radius_mm >= 84.0, "radius grew past the marker (83 mm)");
        backfilled
    }

    /// Review L7 (run 2): a step learned right after a lost spell spans several
    /// frames; learning it as the one-frame step makes the next dead reckoning
    /// overshoot by that many steps.
    #[test]
    fn a_step_spanning_a_lost_spell_is_not_learned() {
        let mut reckon = DeadReckonedPose::new();
        let rz = |deg: f32| Transform::from_rotation_translation(Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO);
        reckon.set_lost(0);
        reckon.set_predicted(Some(rz(2.0)));
        reckon.set_predicted(Some(rz(4.0))); // learns 2 deg/step
        reckon.set_lost(3);
        reckon.set_predicted(Some(rz(4.0))); // dead-reckoned while lost
        reckon.set_lost(0);
        reckon.set_predicted(Some(rz(18.0))); // recovery frame: step from rz4 spans the loss
        assert!(reckon.step_stale, "recovery step must be marked stale, not learned");
        reckon.set_lost(1);
        let lost_pose = reckon.set_predicted(Some(rz(18.0))).unwrap();
        let angle = lost_pose.rotation.to_axis_angle().1.to_degrees();
        assert!((angle - 20.0).abs() < 0.5, "dead reckoning uses the last sane 2 deg step, got {angle} deg");
    }

    #[test]
    fn dead_reckoning_ignores_the_first_prediction_correction_after_recovery() {
        let region = simple_region();
        for gap in [false, true] {
            let mut filter = plain_filter(region);
            let at = |x| Transform::from_translation(Vec3::X * x);
            for (i, x) in [0.0, 2.0, 4.0].into_iter().enumerate() {
                filter.set_predicted_pose(Some(at(x)));
                filter.note_frame_timing(i as u64, 1000 + 60 * i as u64);
            }
            if gap {
                filter.set_predicted_pose(Some(at(6.0)));
                filter.note_frame_timing(6, 1360);
            } else {
                for i in 3..=6 {
                    filter.set_tracker_lost(i as usize - 2);
                    filter.set_predicted_pose(Some(at(4.0)));
                    filter.note_frame_timing(i, 1000 + 60 * i);
                }
                filter.set_tracker_lost(0);
            }
            filter.set_predicted_pose(Some(at(22.0)));
            filter.note_frame_timing(7, 1420);
            // The recovery pose was offset. The clean frame corrects it and starts
            // extrapolating again, so this backward change is not the next step.
            filter.set_predicted_pose(Some(at(18.0)));
            assert!(filter.reckon.step_stale);
            assert!(filter.reckon.last_step.unwrap().translation.distance(Vec3::X * 2.0) < 0.001);
            filter.set_predicted_pose(Some(at(20.0)));
            assert!(!filter.reckon.step_stale);
            assert!(filter.reckon.last_step.unwrap().translation.distance(Vec3::X * 2.0) < 0.001);
        }
    }

    /// M1: with measured table-marker motion, the depth mask must follow the same decision
    /// as `keeps` (no object-frame mask), so edge pixels are not zeroed by a one-step guess.
    #[test]
    fn measured_motion_also_disables_the_object_frame_depth_mask() {
        use crate::FrameGeometry;
        let region = simple_region();
        let mut filter = plain_filter(region);
        let shifted = Transform::from_rotation_translation(Quat::IDENTITY, Vec3::X * 1000.);
        filter.object_region = Some(region_in_frame(region, &shifted));
        filter.set_tracker_lost(0);
        filter.set_predicted_pose(Some(Transform::default()));
        filter.set_sensor_motion(Some(Transform::default()));
        assert!(filter.object_volume().is_none(), "motion present: no object-frame volume for the depth mask");
        let k = PinholeIntrinsics { fx: 100.0, fy: 100.0, cx: 1.5, cy: 0.5 };
        let depth = DepthMap::new(4, 2, 0.1, vec![3000; 8]).with_intrinsics(k);
        let mut cloud = PointCloud::new();
        cloud.push(scancraft_core::Point3D::new((region.center + Vec3::Z * 40.).to_array()));
        let out = filter.filter_geometry(FrameGeometry { cloud, depth: Some(depth), depth_cropped: false }).expect("geometry");
        assert_eq!(out.depth.unwrap().data, vec![3000; 8], "depth image passes unmasked under measured motion");
    }

    #[test]
    fn turntable_mode_tracks_the_object_not_the_background() {
        let mut pipeline = crate::PassPipeline {
            color_estimate_ms: None,
            depth: Box::new(TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default())),
            pose: None,
            color: None,
            auto: None, exported_rgb_keyframes: 0,
            withhold_pose: false,
            pose_leads: false, places: None, leave_out_still: false,
            timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, deferred_keyframes: Vec::new(),
            distance_samples_mm: None,
            still_background: None,
            still_background_frame_depth: false,
            still_background_discarded: Vec::new(),
            still_background_rgb_voided: false,
            still_background_started_over_while_held: false,
            still_background_pictures: Vec::new(),
            follows: None,
        };
        let mut tracker = Tracker::new();
        let mut first: Option<(usize, Transform)> = None;
        for i in 0..22usize {
            let Some(status) = pipeline.process(&frame(i as u64, i as f32 * STEP), &mut tracker) else { continue };
            assert_ne!(status.state, TrackingState::Lost, "frame {i}");
            let (i0, p0) = *first.get_or_insert((i, status.current_pose));
            let truth = (i - i0) as f32 * STEP;
            let got = angle_between(&status.current_pose, &p0);
            assert!((got - truth).abs() < 0.6f32.to_radians(), "frame {i}: turned {:.2} deg, truth {:.2} deg", got.to_degrees(), truth.to_degrees());
        }
        let (i0, p0) = first.expect("tracking started");
        assert_eq!(i0, 2, "starts once the region is known");
        // The sensor orbits the object about the turntable axis (world up, in sensor coordinates).
        let step = (tracker.current_pose.rotation * p0.rotation.inverse()).normalize();
        let (axis, _) = step.to_axis_angle();
        let up = sensor_pose().inverse().rotation * Vec3::Z;
        assert!(axis.dot(up).abs() > 0.98, "rotation axis {axis:?} vs turntable axis {up:?}");
    }

    #[test]
    fn without_turntable_mode_the_background_wins() {
        let mut pipeline = crate::PassPipeline { color_estimate_ms: None, depth: Box::new(OnDeviceDepth::new(150.0, 600.0)), pose: None, color: None, auto: None, exported_rgb_keyframes: 0, withhold_pose: false, pose_leads: false, places: None, leave_out_still: false, timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, deferred_keyframes: Vec::new(), distance_samples_mm: None, still_background: None, still_background_frame_depth: false, still_background_discarded: Vec::new(), still_background_rgb_voided: false, still_background_started_over_while_held: false, still_background_pictures: Vec::new(), follows: None };
        let mut tracker = Tracker::new();
        let mut poses = Vec::new();
        for i in 0..12usize {
            if let Some(status) = pipeline.process(&frame(i as u64, i as f32 * STEP), &mut tracker) {
                poses.push(status.current_pose);
            }
        }
        // The documented failure: the static scene holds the pose still while the object turns.
        let turned = angle_between(poses.last().unwrap(), &poses[0]);
        assert!(turned < 11.0 * STEP / 4.0, "turned {:.1} deg", turned.to_degrees());
    }

    #[test]
    fn the_first_fused_frame_keeps_a_low_foot_overhanging_the_disc() {
        let to_world = sensor_pose();
        let region = region_in_frame(TurntableRegion {
            normal: Vec3::Z,
            center: Vec3::Z * DISC_TOP,
            offset: DISC_TOP,
            radius_mm: 120.0,
            height_mm: 100.0,
            plane_margin_mm: 3.0,
            base: None,
        }, &to_world.inverse());
        let mut filter = plain_filter(region);
        filter.disc_radius_mm = Some(DISC_R);
        filter.object_region = Some(region);
        let mut pipeline = crate::pipeline_for(&scancraft_driver::ScanConfig::default(), 150.0, 600.0).unwrap();
        pipeline.depth = Box::new(filter);
        let mut tracker = Tracker::new();
        // Rounded foot next to the front edge. Its entire visible surface is lower
        // than the recovery guard and it overhangs the disc by more than the slack.
        let foot = Vec3::new(0.0, -104.0, DISC_TOP + 7.0);
        let mut frame = SensorFrame::new(0, 0);
        frame.depth = Some(render_with_extra(0.0, &[(foot, 6.0)]));
        let status = pipeline.process(&frame, &mut tracker).expect("first frame");
        assert!(status.keyframe.is_some(), "the first frame establishes the model");
        tracker.flush();
        let points = tracker.fused_points().iter().filter(|p| {
            let q = to_world.transform_point3(Vec3::from(p.position));
            q.y < -103.0 && q.distance(foot) < 7.0
        }).count();
        assert!(points > 20, "only {points} low overhanging foot points were fused");
    }

    /// L1/H1 end to end on rendered depth: a tab reaching 85 mm from the axis is on the far
    /// side (hidden behind the body) in the pooling frames and turns into view. Its surface
    /// must be fused, not cut by a radius estimated from the first frames' visible extent.
    #[test]
    fn a_feature_hidden_at_the_start_is_kept_when_it_turns_into_view() {
        let mut pipeline = crate::PassPipeline {
            color_estimate_ms: None,
            depth: Box::new(TurntableFilter::new(Box::new(OnDeviceDepth::new(150.0, 600.0)), TurntableConfig::default())),
            pose: None,
            color: None,
            auto: None, exported_rgb_keyframes: 0,
            withhold_pose: false,
            pose_leads: false, places: None, leave_out_still: false,
            timing: None, dense_marker: None, pending: Vec::new(), last_fixed: None, previous_fixed: None, deferred_keyframes: Vec::new(),
            distance_samples_mm: None,
            still_background: None,
            still_background_frame_depth: false,
            still_background_discarded: Vec::new(),
            still_background_rgb_voided: false,
            still_background_started_over_while_held: false,
            still_background_pictures: Vec::new(),
            follows: None,
        };
        let mut tracker = Tracker::new();
        let mut lost = 0;
        for i in 0..90u64 {
            let mut f = SensorFrame::new(i, i * 66);
            f.depth = Some(render_scene(i as f32 * STEP, true));
            let Some(status) = pipeline.process(&f, &mut tracker) else { continue };
            if status.state == TrackingState::Lost {
                lost += 1;
            }
        }
        assert_eq!(lost, 0, "no lost frames while the tab turns in");
        // Fused points to true object-frame coordinates (tracker world is the sensor frame of
        // the first tracked frame, i=2 at angle 2*STEP).
        let to_object = Quat::from_rotation_z(-2.0 * STEP);
        let handle_c = Vec3::new(0.0, 72.0, DISC_TOP + 24.0);
        let mut handle_pts = 0;
        for p in tracker.fused_points() {
            let w = sensor_pose().transform_point3(Vec3::from(p.position));
            let o = to_object * w;
            if (o - handle_c).length() < 20.0 && o.truncate().length() > 62.0 {
                handle_pts += 1;
            }
        }
        assert!(handle_pts > 200, "tab surface fused: {handle_pts} points beyond 62 mm near the tab");
    }
}
