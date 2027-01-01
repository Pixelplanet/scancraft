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

use crate::{FrameGeometry, PoseEstimator, PosePreparer, PreparedPose};
use scancraft_color::{ColorTracker, ColorTrackerConfig, FrameFeatures};
use glam::Vec3;
use scancraft_core::{SensorFrame, Transform};
use scancraft_slam::{ColourConstraints, HintKind, PoseHint, Tracker, TrackingState, TrackingStatus};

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

/// A placed picture with an anchor-quality colour estimate counts when colour also placed one of
/// this many pictures before it: one alone can come from noise in a dark view (1 of 1037 pictures of
/// a recording without white light), print that comes and goes gives more.
const COLOUR_WINDOW: u8 = 5;

/// This many frames in a row without a picture are a dropout the joint fit bridges; after more the
/// colour camera has stopped.
const MISSING_PICTURES: u32 = 5;

pub struct ColorPoseEstimator {
    pub tracker: ColorTracker,
    pub(crate) pictures: Option<Box<crate::picture_return::PictureReturn>>,
    /// [`Tracker::frames_revision`] the colour tracker last heard of.
    frames_revision: Option<u64>,
    /// Estimates with at least this many inliers ...
    pub fixed_min_inliers: usize,
    /// ... and at most this RMS reprojection error (px) are used as fixed poses. Set
    /// `fixed_min_inliers` to `usize::MAX` to always let ICP refine.
    pub fixed_max_rms_px: f32,
    /// Turntable capture volume in the tracker (object) frame with this frame's predicted
    /// pose, set before every estimate; `None` outside turntable capture.
    volume: Option<(crate::TurntableRegion, Transform)>,
    /// The depth image holds only the object: a feature without depth is not on it.
    object_only: bool,
    /// The config `with_config` was given (the colour-geometry one when its switches are on).
    cg_config: ColorTrackerConfig,
    /// The legacy config (defaults + this pass's depth range). Review finding F4: the
    /// colour-geometry switches normally act on NoSupport passes only. In a fresh volume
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
    /// The picture-only part of the observation (greyscale, corners, descriptors) is found ahead
    /// on the frame pool while the frames wait for the live AI mask ([`PipelineOptions::colour_ahead`]).
    pub colour_ahead: bool,
    /// The detector settings the pool searches with: those the last picture left behind. On a small
    /// object most pictures are short of inliers and need the lowered threshold; searched ahead with
    /// the ordinary one, 85 % of them were searched again on their turn (recorded pass, 2026-12-27).
    ahead_config: std::sync::Arc<std::sync::Mutex<scancraft_color::FeatureConfig>>,
    /// The last estimate's colour matches for the joint fit (stage S3), exported only when the
    /// joint stage is armed and the estimate was handed over (not withheld).
    last_constraints: Option<ColourConstraints>,
    /// Export the matches at all (the pipeline arms this when the joint stage is on).
    joint_export: bool,
    joint_all: bool,
    pub(crate) shape_fallback: bool,
    /// A Feature pass with lit pictures ([`crate::feature_with_pictures`]), not a Color one.
    pub(crate) feature_pass: bool,
    /// Once the pictures have placed a lost Feature pass, require shape on every step.
    feature_returned: bool,
    /// The turntable filter has a platter; its object volume can come later, after a loss.
    platter_found: bool,
    /// Frames in a row without a colour picture.
    without_picture: u32,
    /// The part's shape held its turn when the last picture came (`shape_holds` ends with a loss).
    held_with_pictures: bool,
    /// The shape path ends once colour has led the pass, unless the part's shape holds its turn
    /// (capture version 4).
    pub(crate) shape_until_led: bool,
    /// Two agreeing pictures may bring the joint fit back (capture version 4).
    pub(crate) return_confirm: bool,
    /// Colour has led the pass: a second picture it placed within [`COLOUR_WINDOW`].
    led: bool,
    /// Pictures since the last one colour placed (`u8::MAX`: none, or long ago).
    since_colour: u8,
    /// The part's shape holds its turn without print ([`Tracker::shape_holds`]).
    shape_holds: bool,
    /// The tracker is lost: only colour brings back a pass it has led.
    lost: bool,
    use_shape: bool,
    print_established: bool,
    previous_anchor: bool,
    locating: bool,
    /// Whether the joint fit's evidence decided the pose of the frame about to be observed;
    /// `None` when the joint fit was not armed for it.
    joint_decided: Option<bool>,
    /// The surface of that frame.
    surface: Vec<(Vec3, Vec3)>,
    /// A partial take-back left a colour-led pass with no colour keyframes at all: do not fall
    /// back to pure shape ICP (which would place a round part at the wrong turn and re-found the
    /// map there). Cleared only by a full [`restart`](PoseEstimator::restart).
    map_lost: bool,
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
        let ahead_config = std::sync::Arc::new(std::sync::Mutex::new(scancraft_color::cropped_features_config(&cg_config.features)));
        let legacy_config = ColorTrackerConfig { min_depth_mm: min_mm, max_depth_mm: max_mm, ..ColorTrackerConfig::default() };
        Self {
            tracker: ColorTracker::new(cg_config.clone()),
            pictures: None,
            frames_revision: None,
            fixed_min_inliers: 100,
            fixed_max_rms_px: 1.8,
            volume: None,
            object_only: false,
            cg_config,
            legacy_config,
            stats: ColourEstimatorStats::default(),
            first_step: true,
            last_record: None,
            colour_ahead: false,
            ahead_config,
            last_constraints: None,
            joint_export: false,
            joint_all: false,
            shape_fallback: false,
            feature_pass: false,
            feature_returned: false,
            platter_found: false,
            without_picture: 0,
            held_with_pictures: false,
            shape_until_led: false,
            return_confirm: false,
            led: false,
            since_colour: u8::MAX,
            shape_holds: false,
            lost: false,
            use_shape: false,
            print_established: false,
            previous_anchor: false,
            locating: false,
            joint_decided: None,
            surface: Vec::new(),
            map_lost: false,
        }
    }

    /// Arm the export of the frame's colour matches for the joint fit (stage S3).
    pub fn set_joint_export(&mut self, on: bool, all: bool) {
        self.joint_all = all;
        self.joint_export = on;
    }

    /// Whether two poses put the surface in the same place, as closely as a colour pose must agree
    /// with the final one before it may anchor the map.
    fn agrees(&self, a: &Transform, b: &Transform) -> bool {
        let pivot = self.surface.iter().map(|(p, _)| *p).sum::<Vec3>() / self.surface.len().max(1) as f32;
        let (deg, mm) = scancraft_slam::pivot_diff(a, b, pivot);
        deg <= self.tracker.config.anchor_agree_deg && mm <= self.tracker.config.anchor_agree_mm
    }

    /// A Feature pass where the joint fit does not act (the turntable filter has found the platter and
    /// cuts the part free, the pass is finding its place, only the object is followed) or whose
    /// pictures have stopped: the shape places the frame, as without pictures. A part whose shape
    /// did not hold its turn is lost without pictures instead: it would slide unnoticed.
    fn feature_by_shape(&self) -> bool {
        let stopped = self.without_picture > MISSING_PICTURES && self.held_with_pictures;
        self.feature_pass && (self.volume.is_some() || self.platter_found || self.locating || self.object_only || stopped)
    }

    fn anchor_quality(&self) -> bool {
        self.last_record.is_some_and(|r| {
            r.pose.is_some() && r.inliers as usize >= self.tracker.config.anchor_min_inliers
                && r.rms_px <= self.tracker.config.anchor_max_rms_px
        })
    }

    /// The estimate with the picture-only part of the observation already found (`prepared`, by
    /// the frame pool while the frame waited for the live AI mask); `None` finds it here, exactly
    /// as without the pool. The tracker uses prepared features only when they were found with the
    /// detector settings the frame needs, so the pose is bit-for-bit the in-place one either way.
    fn estimate_with(&mut self, frame: &SensorFrame, geometry: &FrameGeometry, last_pose: &Transform, prepared: Option<FrameFeatures>) -> Option<PoseHint> {
        if frame.color.is_none() {
            self.without_picture = self.without_picture.saturating_add(1);
        } else {
            self.without_picture = 0;
            if !self.lost {
                self.held_with_pictures = self.shape_holds;
            }
        }
        // (Before the lost map: where the shape places the frame, no map is needed.)
        if self.feature_by_shape() {
            (self.use_shape, self.last_record, self.last_constraints) = (true, None, None);
            return None;
        }
        if self.map_lost {
            // A partial take-back emptied the colour map of a colour-led pass: never fall back to
            // unpinned shape tracking or re-seed the map at an arbitrary turn.
            (self.use_shape, self.last_record, self.last_constraints) = (false, None, None);
            return None;
        }
        // Colour that has led the pass has a map to lose: on a part that looks the same from every
        // side a picture placed by shape alone would be a guess, the guess would be fused, and the
        // colour map would be founded anew on it. The joint fit judges it instead. A part whose
        // shape holds its turn goes on by shape, until it is lost.
        let guess = self.shape_must_hold() && (!self.shape_holds || self.lost);
        self.use_shape = self.shape_fallback && !guess && !self.locating && self.volume.is_none() && !self.object_only;
        self.last_record = None;
        self.last_constraints = None;
        // Keep the depth crop and require depth for every match in a volume.
        // Use the joint estimator there only after a v6 continuation.
        let use_cg = self.volume.is_none() || self.joint_in_volume();
        self.tracker.config = if use_cg { self.cg_config.clone() } else { self.legacy_config.clone() };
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
        let pose = self.tracker.estimate_masked_prepared(color, depth, last_pose, self.volume.is_some() || self.object_only, prepared);
        if self.colour_ahead {
            *self.ahead_config.lock().unwrap_or_else(|e| e.into_inner()) = self.tracker.next_cropped_config();
        }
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
        // pose, as long as there are >= 8 of them.
        if self.joint_export && use_cg {
            self.last_constraints = self.tracker.last_constraints();
        }
        if self.feature_returned {
            // Keep measuring print against the old sides, but never let a colour
            // hint substitute for the surface fit after a Feature return.
            self.use_shape = true;
            return None;
        }
        if self.use_shape {
            // A colour reference at the map origin needs no relock. After
            // tracking by shape, require an anchor-quality proposal
            // confirmed by another supported estimate. A lone proposal can come from noise in a dark view.
            let seed = s.features_with_depth >= self.tracker.config.min_inliers;
            let evidence = if self.print_established {
                self.last_constraints.is_some()
            } else {
                // Print that comes and goes never gives two estimates in a row. This picture's own
                // estimate is enough when it could anchor the map and colour placed one of the last
                // few: the joint fit still has to decide the pose.
                self.previous_anchor && pose.is_some()
                    || self.shape_until_led && self.since_colour < COLOUR_WINDOW && self.anchor_quality()
            };
            self.use_shape = !seed || !(self.first_step || evidence);
            if self.use_shape {
                return None;
            }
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
                self.tracker.reject();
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
}

impl PoseEstimator for ColorPoseEstimator {
    fn name(&self) -> &'static str {
        "colour features"
    }

    fn restart_at_picture(&mut self) -> bool {
        self.previous_anchor = false;
        self.print_established = false;
        self.since_colour = u8::MAX;
        self.first_step = true;
        self.last_record = None;
        self.last_constraints = None;
        self.map_lost = false;
        self.use_shape = false;
        // Two independent pictures just established the pose. A dropout
        // must not send a round part back to unpinned shape tracking.
        self.led = true;
        self.feature_returned = self.feature_pass;
        self.tracker.reset_at_observation()
    }

    fn picture_return(&mut self) -> Option<&mut crate::picture_return::PictureReturn> {
        self.pictures.as_deref_mut().filter(|_| !self.feature_pass)
    }

    fn lost_picture_return(&mut self) -> Option<(&mut crate::picture_return::PictureReturn, bool)> {
        self.pictures.as_deref_mut().map(|r| (r, self.feature_pass))
    }

    fn keep_picture(&mut self, frame: &SensorFrame, keyframe: u64, tracker: &mut Tracker) {
        self.tracker.stored_as(keyframe);
        if let (Some(_), Some(c)) = (&self.pictures, &frame.color) {
            let _span = scancraft_core::prof::span("color.store_picture");
            let view = if self.feature_by_shape() {
                // No corners were looked for in this picture: they get their points from the
                // stored frame. (Not from its fill, which is still being worked out.)
                let stored = tracker.keyframes().iter().rev().find(|k| k.id == keyframe);
                stored.zip(c.camera.as_deref()).and_then(|(k, camera)| {
                    scancraft_color::picture_return::view_of_image(keyframe, &c.image, camera, k.measured_points())
                })
            } else {
                scancraft_color::picture_return::measured_view(keyframe, &c.image, self.tracker.pending_corners())
            };
            if let Some(view) = view.and_then(|v| tracker.add_picture_view(v)) {
                // Off the tracking thread: encoding it is more than a tracked frame may cost.
                rayon::spawn(move || scancraft_color::picture_return::finish(&view));
            }
        }
    }

    fn is_colour(&self) -> bool {
        true
    }

    fn set_turntable_region(&mut self, region: Option<&crate::TurntableRegion>) {
        self.platter_found = region.is_some();
    }

    fn set_turntable_volume(&mut self, volume: Option<(crate::TurntableRegion, Transform)>) {
        self.volume = volume;
    }

    fn set_object_only(&mut self, on: bool) {
        self.object_only = on;
        if on {
            self.tracker.keep_print();
        }
    }

    fn known_print(&self) -> Option<scancraft_slam::KnownPrint> {
        let print = self.tracker.known_print().filter(|_| self.object_only && !self.feature_pass)?;
        Some(std::sync::Arc::new(move |pose| print.at(pose)))
    }

    fn estimate(&mut self, frame: &SensorFrame, geometry: &FrameGeometry, last_pose: &Transform) -> Option<PoseHint> {
        self.estimate_with(frame, geometry, last_pose, None)
    }

    fn estimate_prepared(&mut self, frame: &SensorFrame, geometry: &FrameGeometry, last_pose: &Transform, prepared: Option<PreparedPose>) -> Option<PoseHint> {
        match prepared {
            Some(PreparedPose::Colour(features)) => self.estimate_with(frame, geometry, last_pose, Some(features)),
            _ => self.estimate(frame, geometry, last_pose),
        }
    }

    /// The colour feature search on the frame pool, for a pass whose frames wait for the live AI
    /// mask ([`PipelineOptions::colour_ahead`]): the picture-only part of the observation is found
    /// while the frame waits, off the scan worker's thread. A waited frame is tracked on the
    /// object alone, so its features are found with the cropped settings
    /// ([`ColorTracker::next_cropped_config`], as the last picture left them); the tracker uses
    /// them only when they match the settings the frame needs and finds them in place otherwise.
    fn preparer(&self, _split_sides: bool) -> Option<Box<dyn PosePreparer>> {
        self.colour_ahead.then(|| Box::new(ColourPreparer { config: self.ahead_config.clone() }) as Box<dyn PosePreparer>)
    }

    fn set_locating_for_colour(&mut self, locating: bool) { self.locating = locating; }

    fn shape_only(&self) -> bool {
        self.use_shape
    }

    fn locates_by_shape(&self) -> bool {
        self.feature_by_shape()
    }

    fn joint_return(&self) -> bool {
        self.return_confirm
    }

    fn shape_must_hold(&self) -> bool {
        self.feature_returned || self.shape_until_led && self.led && !self.feature_by_shape()
    }

    fn set_outer(&mut self, tracker: &Tracker) {
        self.shape_holds = tracker.shape_holds();
        self.lost = tracker.lost_frames() > 0;
    }

    fn joint_in_volume(&self) -> bool {
        self.joint_export && !self.object_only && self.pictures.as_ref().is_some_and(|r| r.continued)
    }

    fn joint_enabled(&self, turntable: bool) -> bool {
        if self.use_shape || !self.joint_export || !(turntable || self.joint_all) || self.object_only {
            return false;
        }
        if self.map_lost && !self.feature_by_shape() {
            return true;
        }
        // The first pose defines the map. A late camera must still be able to seed
        // colour at a subsequent shape-tracked pose. Once seeded, missing RGB is
        // a dropout and the usual proof of placement still applies.
        self.first_step || !self.tracker.needs_colour_seed(self.last_record.is_some())
    }

    fn colour_constraints(&self) -> Option<ColourConstraints> {
        self.last_constraints.clone()
    }

    fn set_joint_decided(&mut self, decided: Option<bool>) {
        self.joint_decided = decided;
    }

    fn set_decided_surface(&mut self, surface: &[(Vec3, Vec3)]) {
        self.surface = surface.to_vec();
    }

    fn colour_stats(&self) -> Option<ColourEstimatorStats> {
        Some(self.stats)
    }

    fn has_platter(&self) -> bool { self.platter_found }

    fn print_anchor(&self, pose: &Transform) -> bool {
        self.anchor_quality() && self.last_record.is_some_and(|r| {
            !r.withheld && depth_supported(r.depth_inliers as usize, r.inliers as usize, self.tracker.config.min_inliers)
                && r.pose.is_some_and(|p| self.agrees(&p, pose))
        })
    }

    fn weak_turntable_print(&self) -> bool {
        !self.feature_pass && !self.platter_found && self.volume.is_none() && !self.object_only
            && !self.shape_holds && self.last_record.is_none_or(|r| {
                !matches!(r.kind, Some(HintKind::Fixed))
                    && !(self.anchor_quality() && depth_supported(r.depth_inliers as usize, r.inliers as usize, self.tracker.config.min_inliers))
            })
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

    fn observe(&mut self, frame: &SensorFrame, status: &TrackingStatus) {
        if self.map_lost {
            self.tracker.reject();
            return;
        }
        let before = self.since_colour;
        self.since_colour = before.saturating_add(1);
        if matches!(status.state, TrackingState::Tracking | TrackingState::Slow) {
            if self.shape_fallback {
                self.print_established = self.joint_decided.is_some() && !self.use_shape;
                self.previous_anchor = self.anchor_quality();
                if self.print_established || self.previous_anchor {
                    self.led |= self.previous_anchor && before < COLOUR_WINDOW;
                    self.since_colour = 0;
                }
            }
            match self.joint_decided {
                Some(true) => self.tracker.accept_joint_frame(frame.frame_index, &status.current_pose, &self.surface),
                // Followed, but nothing measured pins the pose: it must not anchor colour either.
                Some(false) => self.tracker.reject(),
                // Its shape held the picture: the map grows from there and is never founded anew, so
                // colour can take over from the next picture with print. Where the picture's own
                // colour pose says something else, that decides once it is strong enough.
                None if self.use_shape && self.shape_must_hold() => {
                    if self.last_record.and_then(|r| r.pose).is_none_or(|q| self.agrees(&q, &status.current_pose)) {
                        self.tracker.accept_joint_frame(frame.frame_index, &status.current_pose, &self.surface);
                    } else {
                        self.tracker.reject();
                    }
                }
                None => self.tracker.accept_frame(frame.frame_index, &status.current_pose),
            }
            if let Some(r) = self.last_record.as_mut() {
                r.accept = self.tracker.last_accept;
            }
            // The first accepted step spends the first-step allowance (see the field).
            self.first_step = false;
        } else {
            self.previous_anchor = false;
            self.tracker.reject();
        }
    }

    fn observe_recovery(&mut self, _frame: &SensorFrame, _status: &TrackingStatus) {
        self.tracker.reject();
    }

    fn poses_proven(&mut self) {
        self.map_lost = false;
    }

    fn lost_its_map(&self) -> bool {
        self.map_lost && !self.feature_by_shape()
    }

    fn restart(&mut self) {
        self.previous_anchor = false;
        self.print_established = false;
        self.led = false;
        self.feature_returned = false;
        self.since_colour = u8::MAX;
        self.tracker.reset();
        self.first_step = true;
        self.last_constraints = None;
        self.map_lost = false;
    }

    fn start_over(&mut self) {
        self.restart();
        self.tracker.forget_sides();
    }

    fn follow_frames(&mut self, tracker: &Tracker) {
        if self.tracker.sides().is_some() && self.frames_revision.replace(tracker.frames_revision()) != Some(tracker.frames_revision()) {
            self.tracker.set_discarded_frames(tracker.keyframes().iter().filter(|k| k.discarded).map(|k| k.id).collect());
        }
    }

    fn forget_from(&mut self, first_frame_index: u64) {
        self.previous_anchor = false;
        self.print_established = false;
        self.since_colour = u8::MAX;
        self.tracker.forget_from(first_frame_index);
        self.last_record = None;
        self.last_constraints = None;
        self.joint_decided = None;
        self.surface.clear();
        // A partial take-back is not a new world: unlike restart(), preserve `led` and
        // `first_step`, together with the pass configuration and all diagnostic counters.
        // If no colour view survived in a colour-led pass, refuse to fall back to pure shape ICP
        // or re-seed the map at an arbitrary turn.
        self.map_lost = self.led && self.tracker.keyframe_count() == 0;
    }
}

/// The colour feature search on the frame pool, with the detector settings a waited frame needs.
/// The tracker uses a result only when its settings match the ones the frame needs
/// ([`FrameFeatures::config`]); a frame whose settings differ is measured in place, as without
/// the pool.
struct ColourPreparer {
    config: std::sync::Arc<std::sync::Mutex<scancraft_color::FeatureConfig>>,
}

impl PosePreparer for ColourPreparer {
    fn prepare(&self, frame: &SensorFrame) -> Option<PreparedPose> {
        let color = frame.color.as_ref()?;
        let config = self.config.lock().unwrap_or_else(|e| e.into_inner()).clone();
        Some(PreparedPose::Colour(FrameFeatures::of(color, &config)))
    }
}

fn depth_supported(depth: usize, total: usize, minimum: usize) -> bool {
    depth >= minimum && depth * 2 >= total
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Quat;

    #[test]
    fn fixed_requires_current_depth_consensus() {
        assert!(!depth_supported(49, 100, 20));
        assert!(!depth_supported(19, 20, 20));
        assert!(depth_supported(50, 100, 20));
    }

    fn region() -> crate::TurntableRegion {
        crate::TurntableRegion { normal: Vec3::Z, offset: 0.0, center: Vec3::ZERO, radius_mm: 100.0, height_mm: 100.0, plane_margin_mm: 3.0, base: None }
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

    fn colour_frame(i: u64) -> SensorFrame {
        use scancraft_driver::mock::{MockDevice, MockMotion};
        let config = scancraft_driver::ScanConfig {
            tracking: scancraft_driver::TrackingMode::Color,
            turntable_mode: scancraft_driver::TurntableMode::TurntableContinuous,
            ..scancraft_driver::ScanConfig::default()
        };
        let motion = MockMotion { turntable_step_rad: 1.0f32.to_radians(), ..MockMotion::default() };
        MockDevice::scan_frame(&config, &motion, i)
    }

    fn placed(pose: Transform) -> TrackingStatus {
        let hint = PoseHint { pose, kind: HintKind::Fixed };
        TrackingStatus { state: TrackingState::Tracking, ..scancraft_slam::Tracker::new().follow_pose(Some(hint)) }
    }

    /// A version-4 estimator whose map holds the first picture.
    fn seeded() -> ColorPoseEstimator {
        let mut cg = ColorTrackerConfig::default();
        cg.apply_anchor();
        cg.apply_edge();
        cg.apply_joint();
        let mut e = ColorPoseEstimator::with_config(150.0, 600.0, cg);
        (e.shape_fallback, e.shape_until_led) = (true, true);
        e.estimate(&colour_frame(10), &FrameGeometry::default(), &Transform::default());
        e.observe(&colour_frame(10), &placed(Transform::default()));
        assert_eq!(e.tracker.keyframe_count(), 1, "fixture supplies a usable colour observation");
        e
    }

    /// A stored frame of the fixture's surface.
    fn stored(id: u64) -> Tracker {
        let points = (-30i32..=30).flat_map(|i| (-30i32..=30).map(move |k| ([i as f32, 300.0, k as f32], [0i8, -127, 0]))).collect();
        let frame = scancraft_slam::KeyframeData {
            id,
            pose: Transform::default(),
            rmse_mm: 0.0,
            visibility_conflict: 0.0,
            new_points: 0,
            discarded: false,
            keyframe: true,
            imu: None,
            centroid: Vec3::Y * 300.0,
            points,
            registration: Vec::new(),
            view: None,
            coarse_voxels: None,
            leave_out_still: false,
        };
        Tracker::from_keyframes(Default::default(), vec![scancraft_slam::Keyframe::from_data(frame)])
    }

    #[test]
    fn remembered_sides_go_with_their_frames_and_their_model_not_with_a_loss() {
        let mut tracker = stored(7);
        let mut e = seeded();
        e.tracker.reset();
        e.tracker.remember_sides();
        let picture = |e: &mut ColorPoseEstimator, tracker: &mut Tracker, keep: bool| {
            e.follow_frames(tracker);
            e.estimate(&colour_frame(10), &FrameGeometry::default(), &Transform::default());
            if keep {
                e.keep_picture(&colour_frame(10), 7, tracker);
            }
            e.observe(&colour_frame(10), &placed(Transform::default()));
        };
        picture(&mut e, &mut tracker, false);
        assert_eq!(e.tracker.sides(), Some(0), "not stored in the model");
        e.restart();
        picture(&mut e, &mut tracker, true);
        assert_eq!(e.tracker.sides(), Some(1));
        e.restart();
        assert_eq!(e.tracker.sides(), Some(1), "the pass is lost, not its model");
        // The picture that finds the place again is seen first, then the pass goes on from it.
        e.estimate(&colour_frame(10), &FrameGeometry::default(), &Transform::default());
        assert!(e.restart_at_picture());
        for (discarded, known) in [(false, true), (true, false), (false, true)] {
            tracker.set_discarded(7, discarded);
            e.follow_frames(&tracker);
            e.estimate(&colour_frame(11), &FrameGeometry::default(), &Transform::default());
            assert_eq!(e.tracker.last_stats.inliers > 0, known, "discarded {discarded}");
        }
        e.start_over();
        assert_eq!(e.tracker.sides(), Some(0));
    }

    #[test]
    fn selective_forget_preserves_early_views_led_and_first_step() {
        for first_step in [false, true] {
            let mut e = seeded();
            e.led = true;
            e.first_step = first_step;
            let counters = e.tracker.counters();
            let stats = e.stats;

            // seeded() accepted sensor frame 10 through PoseEstimator::observe. A cutoff after
            // it keeps the view; a cutoff at it removes that view, proving the production tag.
            e.forget_from(11);
            assert_eq!(e.tracker.keyframe_count(), 1);
            e.forget_from(10);
            assert_eq!(e.tracker.keyframe_count(), 0);
            assert!(e.led, "selective forget is not a full restart");
            assert_eq!(e.first_step, first_step, "selective forget must not rearm or spend the first-step allowance");
            assert!(e.map_lost, "emptying a colour-led map must refuse pure-shape fallback and re-seeding");
            assert_eq!(e.tracker.counters(), counters);
            assert_eq!(e.stats, stats);
            // With `map_lost`, `joint_enabled` stays true (so pure shape ICP cannot place an
            // unpinned round part at the wrong turn) and `restart()` clears it.
            e.set_joint_export(true, false);
            assert!(e.joint_enabled(true));
            e.restart();
            assert!(!e.map_lost);
        }
    }

    /// Poses proven again after a take-back emptied the map: the next decided picture founds it.
    #[test]
    fn proven_poses_found_the_map_again() {
        let mut e = seeded();
        e.led = true;
        e.forget_from(10);
        assert!(e.lost_its_map() && e.tracker.keyframe_count() == 0);
        e.poses_proven();
        assert!(!e.lost_its_map());
        e.estimate(&colour_frame(11), &FrameGeometry::default(), &Transform::default());
        e.set_joint_decided(Some(true));
        e.observe(&colour_frame(11), &placed(Transform::default()));
        assert_eq!(e.tracker.keyframe_count(), 1);
    }

    /// A Feature pass whose platter is found goes by shape, with or without a colour map.
    #[test]
    fn a_feature_pass_with_a_platter_goes_by_shape_without_a_colour_map() {
        let mut e = seeded();
        (e.feature_pass, e.led) = (true, true);
        e.set_joint_export(true, false);
        e.forget_from(10);
        assert!(e.lost_its_map());
        e.platter_found = true;
        e.estimate(&colour_frame(11), &FrameGeometry::default(), &Transform::default());
        assert!(e.shape_only(), "the shape places it");
        assert!(!e.joint_enabled(true), "no joint fit without a colour map");
        assert!(!e.lost_its_map(), "nothing to say: shape goes on");
    }

    fn good_record(e: &ColorPoseEstimator, pose: Option<Transform>) -> ColourFrameRecord {
        let inliers = e.tracker.config.anchor_min_inliers as u32;
        ColourFrameRecord { pose, kind: None, withheld: false, matches: inliers, inliers, depth_inliers: inliers, rms_px: 0.5, accept: Default::default() }
    }

    /// One picture colour placed is not yet colour leading the pass.
    #[test]
    fn colour_leads_after_a_second_picture() {
        let mut e = ColorPoseEstimator::new(150.0, 600.0);
        (e.shape_fallback, e.shape_until_led) = (true, true);
        e.last_record = Some(good_record(&e, Some(Transform::default())));
        e.observe(&colour_frame(10), &placed(Transform::default()));
        assert!(!e.shape_must_hold());
        e.last_record = Some(good_record(&e, Some(Transform::default())));
        e.observe(&colour_frame(11), &placed(Transform::default()));
        assert!(e.shape_must_hold());
    }

    /// One anchor-quality estimate goes back to colour only while colour placed one of the last
    /// pictures.
    #[test]
    fn one_estimate_returns_to_colour_only_shortly_after_colour() {
        for (since, by_shape) in [(COLOUR_WINDOW - 1, false), (COLOUR_WINDOW, true)] {
            let mut e = seeded();
            (e.first_step, e.print_established, e.previous_anchor) = (false, false, false);
            (e.led, e.shape_holds, e.since_colour) = (true, true, since);
            e.estimate(&colour_frame(10), &FrameGeometry::default(), &Transform::default());
            assert!(e.anchor_quality(), "the same picture again is a strong estimate");
            assert_eq!(e.use_shape, by_shape, "{since} pictures since colour");
        }
    }

    /// A Feature pass goes on by shape as without pictures where the joint fit does not act, and once
    /// the pictures have stopped, unless the part's shape did not hold its turn before.
    #[test]
    fn a_feature_pass_returns_to_the_shape_where_pictures_do_not_help() {
        let led = |feature_pass, shape_holds| {
            let mut e = seeded();
            (e.feature_pass, e.led, e.shape_holds, e.first_step) = (feature_pass, true, shape_holds, false);
            e.estimate(&colour_frame(10), &FrameGeometry::default(), &Transform::default());
            assert!(e.shape_must_hold(), "colour leads while pictures come");
            e
        };
        for (feature, holds, goes_on) in [(true, true, true), (true, false, false), (false, true, false)] {
            let mut e = led(feature, holds);
            for n in 1..=MISSING_PICTURES + 1 {
                // The loss that follows forgets that the shape held.
                (e.lost, e.shape_holds) = (n > 1, holds && n == 1);
                e.estimate(&SensorFrame { color: None, ..colour_frame(10) }, &FrameGeometry::default(), &Transform::default());
                assert_eq!(e.shape_only() && !e.shape_must_hold(), goes_on && n > MISSING_PICTURES, "feature {feature}, holds {holds}, {n} missing");
            }
            (e.lost, e.shape_holds) = (false, holds);
            e.estimate(&colour_frame(10), &FrameGeometry::default(), &Transform::default());
            assert!(e.shape_must_hold(), "the pictures are back");
        }
        let states: [fn(&mut ColorPoseEstimator); 3] = [|e| e.platter_found = true, |e| e.locating = true, |e| e.object_only = true];
        for state in states {
            for feature in [true, false] {
                let mut e = led(feature, true);
                state(&mut e);
                let hint = e.estimate(&colour_frame(10), &FrameGeometry::default(), &Transform::default());
                assert_eq!(e.locates_by_shape(), feature);
                assert_eq!(hint.is_none() && e.shape_only() && !e.shape_must_hold(), feature);
            }
        }
    }

    /// The colour map grows from a picture the shape placed, also when colour has no estimate of
    /// its own for it: the views would go stale otherwise. Not where its own colour pose disagrees.
    #[test]
    fn the_colour_map_grows_from_pictures_the_shape_placed() {
        for (own, grows) in [(None, true), (Some(Transform::default()), false)] {
            let mut e = seeded();
            (e.led, e.shape_holds, e.first_step) = (true, true, false);
            // Far round: nothing in the map matches.
            e.estimate(&colour_frame(100), &FrameGeometry::default(), &Transform::default());
            assert!(e.use_shape);
            if let Some(r) = e.last_record.as_mut() {
                r.pose = own;
            }
            let pose = Transform::from_translation(Vec3::X * 40.0);
            e.observe(&colour_frame(100), &placed(pose));
            assert_eq!(e.tracker.keyframe_count(), if grows { 2 } else { 1 }, "own colour pose {own:?}");
        }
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
