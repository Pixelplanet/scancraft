//! Colour (RGB-D) tracking: the sensor pose from image features (Revo's "Color" tracking mode).
//!
//! Per frame: ORB-style features on the half-resolution grey colour image, each given a 3D point
//! from the depth map registered into the colour image. Features are matched against a few
//! recent tracking keyframes whose features carry world points. A RANSAC over 3D-3D
//! correspondences (exact triad poses, no Kabsch refit) gives a first pose; Gauss-Newton on the
//! reprojection error of all inlier world points (PnP, including those without current depth)
//! refines it. With `require_depth` set (a cropped capture volume) matches whose feature has no
//! current 3D point are dropped before solving. The result is a prior for the geometric tracker,
//! which refines it with ICP and validates it as usual.
//!
//! Works where geometry alone is ambiguous (planes, revolving bodies) as long as the surface is
//! textured; fails on uniform colour, where geometric tracking still applies.

use crate::features::{detect, hamming, match_features, Feature, FeatureConfig};
use crate::image_ops::{align_patch, blur3, downsample2, to_gray, Gray};
use crate::keyframe::RgbKeyframe;
use crate::registration::DepthInColor;
use glam::{Quat, Vec2, Vec3};
use scancraft_core::{ColorCamera, ColorFrame, DepthMap, Transform};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

/// Where a colour keyframe is anchored ([`ColorTrackerConfig::anchor`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum KeyframeAnchor {
    /// At the final (ICP-refined) pose, as always: the landmarks are stored at the pose geometry
    /// accepted, so every ICP slide below the deviation gate is baked into them and the next
    /// estimate is anchored to them (the confirmed feedback loop of the colour-geometry plan).
    #[default]
    FinalPose,
    /// At the colour proposal (stage S1): colour stays absolute — the final pose's slide is not
    /// written into the landmarks, and forced keyframes below the inlier floor are spaced by
    /// [`ColorTrackerConfig::forced_keyframe_min_step`].
    ColourProposal,
}

#[derive(Debug, Clone)]
pub struct ColorTrackerConfig {
    pub features: FeatureConfig,
    /// Depth range used for feature 3D points, mm.
    pub min_depth_mm: f32,
    pub max_depth_mm: f32,
    pub max_hamming: u32,
    pub ratio: f32,
    /// Tracking keyframes matched against per frame (most recent first).
    pub match_keyframes: usize,
    /// Tracking keyframes kept.
    pub max_keyframes: usize,
    pub ransac_iterations: usize,
    /// 3D-3D inlier distance, mm.
    pub inlier_mm: f32,
    /// Reprojection inlier distance after refinement, full-resolution colour pixels.
    pub inlier_px: f32,
    pub min_inliers: usize,
    pub min_inlier_ratio: f32,
    /// A frame becomes a tracking keyframe once the sensor moved this far from all keyframes ...
    pub keyframe_translation_mm: f32,
    pub keyframe_rotation_rad: f32,
    /// ... or matched fewer than this many inliers.
    pub keyframe_min_inliers: usize,
    /// After this many consecutive frames without a colour pose, the keyframes are replaced by
    /// the next accepted (geometry-tracked) frame.
    pub restart_after_failures: usize,
    /// Where keyframes are anchored; [`KeyframeAnchor::FinalPose`] (the default) reproduces the
    /// legacy behaviour exactly.
    pub anchor: KeyframeAnchor,
    /// [`KeyframeAnchor::ColourProposal`]: the final pose may sit this far (degrees, pivot
    /// distance) from the colour proposal for the frame to become a keyframe. 0.75 deg keeps
    /// the proposal gate no looser in rotation than the legacy world-origin gate it replaces
    /// (4 mm at the live ~300 mm origin distance is ~0.76 deg of turn) — review finding F5.
    pub anchor_agree_deg: f32,
    /// ... and this far (mm, pivot distance).
    pub anchor_agree_mm: f32,
    /// [`KeyframeAnchor::ColourProposal`]: no keyframe from an estimate with fewer inliers than
    /// this.
    pub anchor_min_inliers: usize,
    /// ... or with a reprojection RMS worse (px) than this.
    pub anchor_max_rms_px: f32,
    /// Below `keyframe_min_inliers` a keyframe is forced only once the proposal moved at least
    /// this (degrees, mm; pivot distance) from the newest keyframe. `None`: in
    /// [`KeyframeAnchor::FinalPose`] mode the legacy rule (every such frame is a keyframe); in
    /// [`KeyframeAnchor::ColourProposal`] mode no forced keyframes (they are RefusedClose).
    pub forced_keyframe_min_step: Option<(f32, f32)>,
    /// A feature whose 3x3 depth neighbourhood spans more than this (mm) gets no 3D point: at
    /// the object's silhouette the desk would otherwise take the object's depth through the
    /// foreground-wins z-buffer. `None` off (the default). Only applied when the feature would
    /// stay 2D-only anyway (no `require_depth`): under `require_depth` a point-less feature is
    /// dropped outright, and dropping silhouette features there cost cropped passes most of
    /// their colour (review finding F4) — a cropped pass already depth-masks to the capture
    /// volume, so the desk cannot take the object's depth there.
    pub edge_reject_mm: Option<f32>,
    /// Solve the pose with [`solve_robust`] instead of the legacy RANSAC + shrinking gates
    /// (`false`, the default). The legacy solve ranks poses by how many 3D pairs lie within 4 mm
    /// and starts its refinement at a 16 px gate: matches on the static desk pass both, and on an
    /// object that fills a small depth range a tenth of them is enough to pull the pose several
    /// degrees towards "no motion" although the true pose explains more matches better.
    pub robust_solve: bool,
    /// Give a feature the depth of the surface at its own pixel
    /// ([`DepthInColor::surface_depth_at`]) instead of the nearest sample's (`false`, the default),
    /// which makes the turn of a round part come out 2-3 % short.
    pub surface_depth: bool,
    /// Place every match by aligning its image patch with the keyframe's (`false`, the default:
    /// features sit on the half-resolution grid, so each match is off by up to 1.4 px, and a slow
    /// turn cannot be told from none).
    pub refine_matches: bool,
    /// Of a feature's matches in several keyframes take the oldest one whose descriptor distance
    /// is less than this above the best (0, the default: the best). The pose then hangs on fewer
    /// links of the keyframe chain, and drifts less.
    pub older_match_margin: u32,
}

impl ColorTrackerConfig {
    /// The colour-geometry stage S1 anchor switch: keyframes anchored at the colour proposal
    /// with spaced forced keyframes. Matching widens to the 5 newest keyframes because spaced
    /// keyframes are further apart in pose than the legacy every-frame ones (review findings
    /// F4/F6: matching only 3 of them starved the map — colour estimates fell on the spaced
    /// scenes). The restart streak stays at the legacy 5: measured on SC2, lengthening it to
    /// 15 made things worse (turn ratio 0.520 -> 0.392, fused_wrong 40 -> 48) because the
    /// stale map is kept longer during failure bursts than the restart costs (report Review
    /// section, finding F6).
    pub fn apply_anchor(&mut self) {
        self.anchor = KeyframeAnchor::ColourProposal;
        self.forced_keyframe_min_step = Some((1.0, 3.0));
        self.match_keyframes = 5;
    }

    /// The colour-geometry stage S1 edge switch: silhouette depth-edge rejection (only without
    /// `require_depth`, see [`ColorTrackerConfig::edge_reject_mm`]).
    pub fn apply_edge(&mut self) {
        self.edge_reject_mm = Some(8.0);
    }

    /// The colour-geometry stage S4 switch (the joint fit): the robust solve on surface depths
    /// and sub-pixel matches. The keyframes are then anchored by [`ColorTracker::accept_joint`].
    pub fn apply_joint(&mut self) {
        self.robust_solve = true;
        self.surface_depth = true;
        self.refine_matches = true;
        self.older_match_margin = 16;
        self.match_keyframes = 5;
        self.forced_keyframe_min_step = Some((1.0, 3.0));
    }

    /// The colour-geometry stage S1 settings: both switches on. The depth range and feature
    /// settings stay the caller's.
    pub fn colour_geometry() -> Self {
        let mut c = Self::default();
        c.apply_anchor();
        c.apply_edge();
        c
    }
}

impl Default for ColorTrackerConfig {
    fn default() -> Self {
        Self {
            features: FeatureConfig::default(),
            min_depth_mm: 100.0,
            max_depth_mm: 800.0,
            max_hamming: 64,
            ratio: 0.85,
            match_keyframes: 3,
            max_keyframes: 10,
            ransac_iterations: 300,
            inlier_mm: 4.0,
            inlier_px: 4.0,
            min_inliers: 20,
            min_inlier_ratio: 0.2,
            keyframe_translation_mm: 15.0,
            keyframe_rotation_rad: 8f32.to_radians(),
            keyframe_min_inliers: 80,
            restart_after_failures: 5,
            anchor: KeyframeAnchor::FinalPose,
            anchor_agree_deg: 0.75,
            anchor_agree_mm: 3.0,
            anchor_min_inliers: 25,
            anchor_max_rms_px: 2.5,
            forced_keyframe_min_step: None,
            edge_reject_mm: None,
            robust_solve: false,
            surface_depth: false,
            refine_matches: false,
            older_match_margin: 0,
        }
    }
}

/// Diagnostics of the last [`ColorTracker::estimate`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ColorTrackStats {
    /// Reprojection inliers also supported by current 3D measurements.
    pub depth_inliers: usize,
    pub features: usize,
    /// Features with a 3D point from depth.
    pub features_with_depth: usize,
    pub matches: usize,
    pub inliers: usize,
    /// RMS reprojection error of the inliers, full-resolution pixels.
    pub rms_px: f32,
    pub keyframes: usize,
}

/// Counters of what [`ColorTracker::accept`] did with the frames it was told the final pose
/// of, and how many matches came from static (desk) structure. Diagnostics for the
/// colour-geometry plan (stage S0, `docs/reports/2026-12-21-colour-geometry-s1.md`); read by
/// tests and the replay's colour_diag.csv only, never by the tracking decisions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ColorTrackCounters {
    /// Estimates produced ([`ColorTracker::estimate_masked`] calls that ran a solve).
    pub estimates: u64,
    /// Keyframes added (every push, including forced ones).
    pub added: u64,
    /// Refused: the final pose deviated from the colour proposal.
    pub refused_deviation: u64,
    /// Refused: the frame saw no new ground and had enough inliers.
    pub refused_close: u64,
    /// Refused: too few features with a 3D point to make a keyframe.
    pub refused_weak: u64,
    /// Refused: a geometry-only pose that may not anchor the colour map.
    pub refused_unanchored: u64,
    /// Keyframes added only because the inlier count was below `keyframe_min_inliers` (the
    /// "every frame is a keyframe" rule that turns colour into frame-to-frame odometry).
    pub forced_low_inliers: u64,
    /// Times the keyframes were cleared and restarted from a geometry pose.
    pub restarts: u64,
    /// Inlier correspondences whose pixel sits within 1.5 px of where the matched world point
    /// appeared in its keyframe, while the keyframe's pose differs from the solved pose by at
    /// least 1 deg: features that did not move in the image although the pose did — static
    /// (desk) structure feeding colour.
    pub static_consistent_matches: u64,
}

/// What [`ColorTracker::accept`] did with the last frame it was given the final pose of.
/// The default is `NoPending` with NaN deviations: no accept event for the frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AcceptEvent {
    pub kind: AcceptKind,
    /// Pivot distance between the final pose and the colour proposal (NaN when there was no
    /// proposal or no pending observation): the slide a keyframe anchored at the final pose
    /// bakes into the landmarks.
    pub dev_deg: f32,
    pub dev_mm: f32,
}

impl Default for AcceptEvent {
    fn default() -> Self {
        Self { kind: AcceptKind::NoPending, dev_deg: f32::NAN, dev_mm: f32::NAN }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AcceptKind {
    /// No frame was pending.
    NoPending,
    /// A keyframe was added at the final pose.
    Added,
    /// The final pose deviated from the colour proposal; nothing was stored.
    RefusedDeviation,
    /// The frame saw no new ground; nothing was stored.
    RefusedClose,
    /// Too few features with a 3D point; nothing was stored.
    RefusedWeak,
    /// A geometry-only pose may not anchor the map (only start or restart it).
    RefusedUnanchored,
    /// A keyframe was added only because the inlier count was below `keyframe_min_inliers`.
    Forced,
    /// The map was restarted from a geometry pose (and a keyframe added).
    Restart,
}

/// Features of one frame with their scanner-frame points (where depth exists).
#[derive(Debug, Clone)]
struct Observation {
    features: Vec<Feature>,
    /// Feature positions at full colour resolution.
    pixels: Vec<Vec2>,
    points: Vec<Option<Vec3>>,
    /// The smoothed half-resolution image, with [`ColorTrackerConfig::refine_matches`].
    image: Option<Arc<Gray>>,
}

#[derive(Debug, Clone)]
struct TrackKeyframe {
    /// Stable id (a counter, never reused): correspondence export refers to keyframes by id,
    /// not by their index in the deque (which shifts as old keyframes are dropped).
    id: u32,
    pose: Transform,
    features: Vec<Feature>,
    world: Vec<Vec3>,
    image: Option<Arc<Gray>>,
    /// See [`repeat_distance`].
    repeat_mm: Option<f32>,
}

/// A tracking keyframe without its stable id, as [`ColorTracker::export_keyframes`] gives it
/// out and [`ColorTracker::restore_keyframes`] takes it back (Continue Pass, build point 4 of
/// the colour-s2 frame-time brief). Poses and world points are in the pass's world frame.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TrackKeyframeData {
    pub pose: Transform,
    pub features: Vec<Feature>,
    pub world: Vec<Vec3>,
    pub image: Option<Arc<Gray>>,
    pub repeat_mm: Option<f32>,
}

/// The colour state one live session hands to the next on Continue Pass. One typed value avoids
/// the old opaque payload's wrong-type downcast consuming the other kind of handover. Only the
/// keyframes, their camera, the bounded depth-reference context and the one-frame repeat mark
/// cross the session boundary: led pose, joint motion, axis and turning-rate history are
/// deliberately rebuilt from new measurements.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ColourSessionData {
    pub keyframes: Vec<TrackKeyframeData>,
    pub repeat_seen: Option<f32>,
    /// Provisional (keyframe self-test) repeat evidence, kept apart from the durable one-frame
    /// mark so a continued pass can disprove a false self-test mark (review point 4, run 3).
    /// Old sessions without the field restore no provisional mark.
    pub repeat_provisional: Option<f32>,
    /// The calibrated camera and picture size the references were measured with. The estimator
    /// checks this against the first new colour picture before restoring any reference.
    pub camera: Option<ColorCamera>,
    /// Bounded depth references and quality statistics for the joint locating fit. Filled by the
    /// pipeline from the slam tracker, not by the colour tracker itself.
    pub locating: Option<scancraft_slam::JointLocatingData>,
}

/// The newest tracking references a project may persist for a disk Continue.
pub const STORED_COLOUR_KEYFRAME_LIMIT: usize = 10;

fn bounded_session(mut data: ColourSessionData) -> ColourSessionData {
    // Repeat evidence is session-wide safety state, not something to lose with an old picture.
    // Keyframe self-test marks are PROVISIONAL evidence: they merge into the provisional mark,
    // never into the durable one-frame mark (review point 4, run 3).
    data.repeat_provisional = data
        .keyframes
        .iter()
        .filter_map(|k| k.repeat_mm)
        .chain(data.repeat_provisional)
        .reduce(f32::min);
    if data.keyframes.len() > STORED_COLOUR_KEYFRAME_LIMIT {
        data.keyframes = data
            .keyframes
            .split_off(data.keyframes.len() - STORED_COLOUR_KEYFRAME_LIMIT);
    }
    if let Some(locating) = data.locating.take() {
        data.locating = Some(locating.bounded());
    }
    data
}

/// Versioned project representation of [`ColourSessionData`]. Unknown versions are refused so an
/// older project simply keeps its previous RGB-fallback Continue behaviour.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ColourSessionFile {
    version: u32,
    #[serde(flatten)]
    session: ColourSessionData,
}

impl ColourSessionFile {
    pub const VERSION: u32 = 1;

    pub fn new(session: ColourSessionData) -> Self {
        Self {
            version: Self::VERSION,
            session: bounded_session(session),
        }
    }

    pub fn into_session(self) -> Option<ColourSessionData> {
        (self.version == Self::VERSION).then(|| bounded_session(self.session))
    }
}

/// Two poses this far apart (mm, mean over the features) that the print fits equally well are two of its
/// repeats, not one pose measured twice.
const REPEAT_MM: f32 = 5.0;

/// Build point 2 (colour-s2 frame-time brief): well over half of the moved matches must support
/// the pose that was found for the one-frame two-place test ([`ColorTracker::two_places`]); true
/// repeats measured 0.63-0.82, a false one 0.49.
const REPEAT_FOUND_SHARE: f32 = 0.6;
/// How many moved matches must agree at each of the two measured places.
const REPEAT_LEAST: usize = 20;
const REPEAT_SHARE: f32 = 0.38;

pub struct ColorTracker {
    pub config: ColorTrackerConfig,
    keyframes: VecDeque<TrackKeyframe>,
    next_keyframe_id: u32,
    /// The last estimate's correspondences and camera, for the joint fit's colour rows
    /// (stage S3; kept whether or not the estimate found a pose - brief item 1).
    last_corrs: Vec<Corr>,
    last_camera: Option<ColorCamera>,
    /// Camera of the session's tracking references. Unlike last_camera this survives a frame
    /// without colour, so a project save still records what the next picture must match.
    session_camera: Option<ColorCamera>,
    /// The last observation's feature pixels (full resolution) and sensor points, for the RGB
    /// recorder's optional disk-Continue handover. Cleared by every new estimate.
    last_tracking_points: Vec<(Vec2, Vec3)>,
    /// See [`scancraft_slam::ColourConstraints::moving`].
    moving: Option<Transform>,
    /// See [`set_foreseen`](Self::set_foreseen).
    foreseen: Option<Transform>,
    /// See [`keep_bridge`](Self::keep_bridge).
    bridge: Option<TrackKeyframe>,
    /// See [`set_led`](Self::set_led).
    led: Option<Transform>,
    /// See [`two_places`](Self::two_places); for the rest of the pass. DURABLE evidence: the
    /// one-frame two-place test is direct proof, never disproved by later frames.
    repeat_seen: Option<f32>,
    /// PROVISIONAL session evidence: keyframe self-test marks, live ([`Self::store_spaced`]) or
    /// promoted when references are restored ([`Self::restore_keyframes`]). One picture's
    /// evidence only; independent unique measurements can disprove it (review point 4, run 3).
    repeat_provisional: Option<f32>,
    /// The provisional mark was disproved by independent unique measurements (review point 4,
    /// run 3): it is no longer set, exported, restored or derived from keyframes this session.
    repeat_provisional_disproved: bool,
    pending: Option<Observation>,
    /// Whether the pending frame's pose came from colour (only those may become keyframes).
    proposal: Option<Transform>,
    /// Consecutive frames without a colour pose.
    failures: usize,
    pub last_stats: ColorTrackStats,
    /// Number of stored JPEGs actually decoded for a disk handover (bounded-restore diagnostic).
    stored_builds: AtomicUsize,
    /// What accept() did with every frame so far (S0 diagnostics).
    counters: ColorTrackCounters,
    /// What accept() did with the last frame it was given the final pose of (S0 diagnostics).
    pub last_accept: AcceptEvent,
}

impl Default for ColorTracker {
    fn default() -> Self {
        Self::new(ColorTrackerConfig::default())
    }
}

/// [`ColorTracker::set_foreseen`]: how far (mm) a feature may be from where the foreseen pose puts it, in
/// how many of the newest keyframes it is looked for, and how alike it must be. Few features compete in
/// so small a window, so they may differ more than in the search over the whole picture.
const GUIDED_MM: f32 = 6.0;
const GUIDED_KEYFRAMES: usize = 3;
const GUIDED_HAMMING: u32 = 80;
const GUIDED_RATIO: f32 = 0.9;

/// Correspondence between a current feature and a keyframe world point.
#[derive(Debug, Clone, Copy)]
struct Corr {
    /// Undistorted normalised image coordinates of the current feature.
    norm: Vec2,
    sensor: Option<Vec3>,
    world: Vec3,
    /// Id of the keyframe the world point came from (for [`ColorTrackCounters::static_consistent_matches`]
    /// and the joint fit's colour rows).
    keyframe: u32,
    /// Image distance to the feature it matched in that keyframe, full-resolution pixels.
    moved_px: f32,
    /// See [`scancraft_slam::ColourObservation::searched`].
    searched: bool,
}

// Require angular support in two directions. A single line of print can
// cover a wide bounding box but leave rotation about that line ambiguous.
fn spatial_support(points: &[Vec2]) -> bool {
    if points.len() < 3 {
        return false;
    }
    let count = points.len() as f32;
    let centre = points.iter().copied().sum::<Vec2>() / count;
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for p in points {
        let d = *p - centre;
        xx += d.x * d.x;
        xy += d.x * d.y;
        yy += d.y * d.y;
    }
    // Smaller covariance eigenvalue, in normalized image coordinates.
    let minor = (xx + yy - (xx - yy).hypot(2.0 * xy)) / (2.0 * count);
    minor >= 0.02_f32.powi(2)
}

/// A stored colour keyframe handed over from a pass opened from disk (review finding 7,
/// brief point 5): the JPEG, the pose the stored frame was fused at, and that frame's points
/// as (pixel in the full-resolution picture, point in the sensor frame of that pose), with
/// the camera and picture size they were captured at. The colour estimator builds tracking
/// keyframes from them at the first colour picture whose camera and size still match — a
/// changed camera, calibration or picture size hands over nothing.
#[derive(Debug, Clone)]
pub struct StoredColourKeyframe {
    /// Shared with the project's RGB keyframe; restoring tracking views must not duplicate every
    /// JPEG before the bounded newest set is known.
    pub jpeg: Arc<Vec<u8>>,
    pub sensor_pose: Transform,
    pub points: Vec<(Vec2, Vec3)>,
    pub camera: ColorCamera,
    pub width: u32,
    pub height: u32,
    /// Repeat evidence saved with the RGB keyframe. It is safety evidence, not geometry: camera
    /// mismatches still refuse the keyframe, while the mark may only keep an ambiguous pose lost.
    pub repeat_mm: Option<f32>,
}

impl StoredColourKeyframe {
    /// The disk handover of one saved RGB keyframe. Ordinary recordings and old manifests have
    /// no tracking points and hand over nothing; no geometry is invented from the merged cloud.
    pub fn from_rgb(kf: &RgbKeyframe) -> Option<Self> {
        (!kf.tracking_points.is_empty()).then(|| Self {
            jpeg: kf.jpeg.clone(),
            sensor_pose: kf.sensor_pose,
            points: kf.tracking_points.clone(),
            camera: kf.camera.as_ref().clone(),
            width: kf.width,
            height: kf.height,
            repeat_mm: kf.repeat_mm,
        })
    }
}

impl ColorTracker {
    pub fn new(config: ColorTrackerConfig) -> Self {
        Self {
            config,
            keyframes: VecDeque::new(),
            next_keyframe_id: 0,
            last_corrs: Vec::new(),
            last_camera: None,
            session_camera: None,
            last_tracking_points: Vec::new(),
            moving: None,
            foreseen: None,
            bridge: None,
            led: None,
            repeat_seen: None,
            repeat_provisional: None,
            repeat_provisional_disproved: false,
            pending: None,
            proposal: None,
            failures: 0,
            last_stats: ColorTrackStats::default(),
            stored_builds: AtomicUsize::new(0),
            counters: ColorTrackCounters::default(),
            last_accept: AcceptEvent { kind: AcceptKind::NoPending, dev_deg: f32::NAN, dev_mm: f32::NAN },
        }
    }

    /// Counters of what [`accept`](Self::accept) did with the frames so far (S0 diagnostics).
    pub fn counters(&self) -> ColorTrackCounters {
        self.counters
    }

    pub fn keyframe_count(&self) -> usize {
        self.keyframes.len()
    }

    /// The typed live-session handover (Continue Pass, review findings 6-7). The repeat mark is
    /// part of the session: without it a restored print can lock one repeat off.
    pub fn export_session(&self) -> ColourSessionData {
        ColourSessionData {
            keyframes: self.export_keyframes(),
            repeat_seen: self.repeat_seen,
            repeat_provisional: if self.repeat_provisional_disproved { None } else { self.repeat_provisional },
            camera: self.session_camera.clone(),
            locating: None,
        }
    }

    /// Restores [`Self::export_session`]. No led pose, motion, axis or rate history is restored.
    /// An existing mark is combined by minimum: restoring into a non-empty tracker must never
    /// weaken its repeat protection. The pipeline checks `camera` against the first new picture
    /// before calling this; this low-level method is also used by already-validated live tests.
    pub fn restore_session(&mut self, data: ColourSessionData) {
        let ColourSessionData {
            keyframes,
            repeat_seen,
            repeat_provisional,
            camera,
            locating: _,
        } = data;
        if let Some(mm) = repeat_seen {
            self.repeat_seen = Some(self.repeat_seen.map_or(mm, |old: f32| old.min(mm)));
        }
        if let Some(mm) = repeat_provisional.filter(|_| !self.repeat_provisional_disproved) {
            self.repeat_provisional = Some(self.repeat_provisional.map_or(mm, |old: f32| old.min(mm)));
        }
        if camera.is_some() {
            self.session_camera = camera;
        }
        self.restore_keyframes(keyframes);
    }

    /// Feature pixels and sensor points of the last estimate, for the RGB disk handover.
    pub fn tracking_points(&self) -> Vec<(Vec2, Vec3)> {
        self.last_tracking_points.clone()
    }

    /// The tracking keyframes, for handing them to the next session's tracker (Continue Pass,
    /// build point 4 of the colour-s2 frame-time brief): the worker of a continued session
    /// builds a new pipeline, and without its keyframes colour cannot confirm the lock.
    /// Poses are in the pass's world frame, which the object has not left.
    pub fn export_keyframes(&self) -> Vec<TrackKeyframeData> {
        self.keyframes
            .iter()
            .map(|k| TrackKeyframeData { pose: k.pose, features: k.features.clone(), world: k.world.clone(), image: k.image.clone(), repeat_mm: if self.repeat_provisional_disproved { None } else { k.repeat_mm } })
            .collect()
    }

    /// Puts keyframes a previous session exported ([`Self::export_keyframes`]) back, oldest
    /// first, up to `max_keyframes` of the newest. The stable ids start again at 0: the old
    /// ids are only meaningful inside the session that gave them.
    pub fn restore_keyframes(&mut self, data: Vec<TrackKeyframeData>) {
        let skip = data.len().saturating_sub(self.config.max_keyframes);
        for d in data.into_iter().skip(skip) {
            // The self-test was evidence inside the keyframe's own ONE frame, live or rebuilt
            // from disk; restoring it must not lose that mark (review findings 1-2 and 7). It is
            // PROVISIONAL evidence (review point 4, run 3): unlike the one-frame two-place test
            // it can be disproved by independent unique measurements, so it never merges into
            // the durable `repeat_seen`.
            if let Some(mm) = d.repeat_mm.filter(|_| !self.repeat_provisional_disproved) {
                self.repeat_provisional = Some(self.repeat_provisional.map_or(mm, |old: f32| old.min(mm)));
            }
            self.keyframes.push_back(TrackKeyframe { id: self.next_keyframe_id, pose: d.pose, features: d.features, world: d.world, image: d.image, repeat_mm: d.repeat_mm });
            self.next_keyframe_id += 1;
        }
    }

    /// Stored pictures decoded so far, for the bounded disk-restore regression and diagnostics.
    pub fn stored_builds(&self) -> usize {
        self.stored_builds.load(Ordering::Relaxed)
    }

    /// Builds a tracking keyframe from a stored colour picture and its own feature-point pairs
    /// (a pass opened from disk, review finding 7). The stored camera, calibration and picture
    /// size must equal the incoming `camera` (already scaled to its picture), and the decoded
    /// JPEG's real size must equal the stored size. Features are detected in the picture and
    /// each is given the nearest stored sensor point, carried into the world by the pose the
    /// stored frame was fused at. Returns `None` on any mismatch or when fewer than `min_inliers`
    /// features have points. The one-frame repeat self-test is run again on the rebuilt keyframe.
    pub fn keyframe_from_stored(&self, stored: &StoredColourKeyframe, camera: &ColorCamera, min_inliers: usize) -> Option<TrackKeyframeData> {
        if stored.width != camera.width || stored.height != camera.height || stored.camera != *camera {
            return None;
        }
        let img = crate::image_ops::decode_jpeg(&stored.jpeg)?;
        if img.width != stored.width || img.height != stored.height {
            return None;
        }
        self.stored_builds.fetch_add(1, Ordering::Relaxed);
        let gray = downsample2(&to_gray(&img));
        let features = detect(&gray, &self.config.features);
        // A feature's point: the stored frame's nearest point in the picture (half-resolution
        // pixel x covers full-resolution pixels 2x and 2x + 1), carried into the world by the
        // pose the stored frame was fused at.
        let mut world = Vec::with_capacity(features.len());
        let mut kept = Vec::with_capacity(features.len());
        for f in features {
            let px = f.pos * 2.0 + Vec2::splat(0.5);
            let best = stored
                .points
                .iter()
                .filter(|(p, _)| (p.x - px.x).abs() <= 1.5 && (p.y - px.y).abs() <= 1.5)
                .min_by(|(a, _), (b, _)| {
                    let da = (a.x - px.x).hypot(a.y - px.y);
                    let db = (b.x - px.x).hypot(b.y - px.y);
                    da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                });
            if let Some((_, p)) = best {
                kept.push(f);
                world.push(stored.sensor_pose.transform_point3(*p));
            }
        }
        if kept.len() < min_inliers {
            return None;
        }
        let measured = if self.config.refine_matches { repeat_distance(&kept, &world) } else { None };
        // Recompute the self-test, but never discard stronger evidence saved with the picture.
        let repeat_mm = stored.repeat_mm.into_iter().chain(measured).reduce(f32::min);
        Some(TrackKeyframeData { pose: stored.sensor_pose, features: kept, world, image: Some(Arc::new(gray)), repeat_mm })
    }

    /// The last estimate's colour matches as joint-fit constraints (stage S3, brief item 1):
    /// `Some` when the estimate matched at least 8 features, with or without a pose - without
    /// a pose the joint fit still gets the rows (its J2 start uses them), with
    /// `proposal: None`.
    pub fn last_constraints(&self) -> Option<scancraft_slam::ColourConstraints> {
        if self.last_corrs.len() < 8 {
            return None;
        }
        let camera = self.last_camera.clone()?;
        let obs = self
            .last_corrs
            .iter()
            .map(|c| scancraft_slam::ColourObservation { world: c.world, norm: c.norm, sensor: c.sensor, keyframe: c.keyframe, moved_px: c.moved_px, searched: c.searched })
            .collect();
        let posed = self.proposal.is_some();
        Some(scancraft_slam::ColourConstraints {
            obs,
            camera,
            proposal: self.proposal,
            moving: self.moving,
            proposal_support: if posed { self.last_stats.inliers } else { 0 },
            // Without a pose there is no measured RMS: 2.0 px, the middle of the sigma clamp
            // range [1, 3] the joint terms apply.
            proposal_rms_px: if posed { self.last_stats.rms_px } else { 2.0 },
            repeat_mm: self.repeat_mm(),
            repeat_durable: self.repeat_seen,
            repeat_provisional: self.repeat_provisional_mark(),
        })
    }

    /// How far apart the print of the matched keyframes repeats itself, when most matches of the last
    /// frame come from such keyframes or a frame has shown it ([`Self::two_places`]). Also the mark
    /// saved with RGB keyframes for a disk Continue. The effective mark: durable and provisional
    /// evidence combined by minimum.
    pub fn repeat_mm(&self) -> Option<f32> {
        self.repeat_provisional_mark().into_iter().chain(self.repeat_seen).reduce(f32::min)
    }

    /// The PROVISIONAL part of [`Self::repeat_mm`]: keyframe self-test evidence only (the marks
    /// of the keyframes most of the last frame's matches come from, and the session mark promoted
    /// from restored references). Disprovable by independent unique measurements.
    pub fn repeat_provisional_mark(&self) -> Option<f32> {
        if self.repeat_provisional_disproved {
            return None;
        }
        let of = |c: &Corr| self.keyframes.iter().find(|k| k.id == c.keyframe).and_then(|k| k.repeat_mm);
        let mut mm: Vec<f32> = self.last_corrs.iter().filter_map(of).collect();
        mm.sort_by(f32::total_cmp);
        mm.first().copied().filter(|_| 2 * mm.len() > self.last_corrs.len()).into_iter().chain(self.repeat_provisional).reduce(f32::min)
    }

    /// Disproves the provisional repeat mark for the rest of the session (review point 4, run 3):
    /// the joint fit measured independent unique evidence against it. The mark stops being set,
    /// exported, restored or derived from the keyframes' self-test marks; the durable one-frame
    /// mark (`repeat_seen`) is untouched.
    pub fn clear_repeat_provisional(&mut self) {
        self.repeat_provisional_disproved = true;
        self.repeat_provisional = None;
    }

    /// Where the measured motion puts the next frame, when the frames before it could not be placed. The
    /// object has then turned further from the last keyframe than ordinary matching reaches, and
    /// features that found no partner are looked for again close to where this pose puts them. Only with
    /// [`ColorTrackerConfig::refine_matches`]; used once.
    pub fn set_foreseen(&mut self, pose: Option<Transform>) {
        self.foreseen = pose;
    }

    /// Where the motion before a loss puts the next frame, however long ago that is: when the matches fit there as
    /// well as somewhere else, the print repeats itself. Used once.
    pub fn set_led(&mut self, pose: Option<Transform>) {
        self.led = pose;
    }

    /// A frame whose pose the evidence did not decide is no keyframe, and nothing may be placed by it. But
    /// the next frame has turned less since then than since the last keyframe, so its matches with this one
    /// say where its features are to be looked for in the keyframes (as [`Self::set_foreseen`] does by the
    /// motion so far). `pose` is where the frame was followed to; `None`: where its own matches put it.
    pub fn keep_bridge(&mut self, pose: Option<&Transform>) {
        let Some(obs) = self.pending.take().filter(|_| self.config.refine_matches) else { return };
        let Some(pose) = pose.copied().or(self.moving).or(self.proposal) else { return };
        let (features, world) = Self::keyframe_points(&obs, &pose);
        if features.len() >= self.config.min_inliers {
            self.bridge = Some(TrackKeyframe { id: u32::MAX, pose, features, world, image: obs.image, repeat_mm: None });
        }
    }

    /// Where the matches with the frame of [`Self::keep_bridge`] put this one: a place to search.
    fn over_bridge(&self, obs: &Observation, camera: &ColorCamera) -> Option<Transform> {
        let from = self.bridge.as_ref()?;
        let k = camera.intrinsics;
        let corrs: Vec<Corr> = match_features(&obs.features, &from.features, self.config.max_hamming, self.config.ratio, |_, _| true)
            .into_iter()
            .map(|(qi, ti, _)| {
                let px = obs.pixels[qi];
                let (x, y) = camera.undistort((px.x - k.cx) / k.fx, (px.y - k.cy) / k.fy);
                Corr { norm: Vec2::new(x, y), sensor: obs.points[qi], world: from.world[ti], keyframe: from.id, moved_px: 2.0 * obs.features[qi].pos.distance(from.features[ti].pos), searched: false }
            })
            .collect();
        let pairs: Vec<(Vec3, Vec3)> = corrs.iter().filter_map(|c| c.sensor.map(|s| (s, c.world))).collect();
        let pose = solve_robust(&corrs, &pairs, camera, self.config.ransac_iterations, self.config.inlier_px / k.fx);
        // The still desk around the object may outnumber it.
        let pose = self.moving_pose(&corrs, camera, pose.as_ref()).or(pose)?;
        (self.explained(&corrs, camera, &pose) >= self.config.min_inliers).then_some(pose)
    }

    /// Matches near `foreseen` for the features not `taken`: `(query, distance, train, keyframe)`.
    fn guided(&self, obs: &Observation, camera: &ColorCamera, foreseen: &Transform, taken: &[bool], require_depth: bool) -> Vec<(usize, u32, usize, usize)> {
        let free: Vec<usize> = (0..taken.len()).filter(|&q| !taken[q] && (!require_depth || obs.points[q].is_some())).collect();
        let query: Vec<Feature> = free.iter().map(|&q| obs.features[q]).collect();
        let (k, now) = (camera.intrinsics, foreseen.inverse());
        let first = self.keyframes.len().saturating_sub(GUIDED_KEYFRAMES);
        let mut out: Vec<(usize, u32, usize, usize)> = Vec::new();
        for ki in (first..self.keyframes.len()).rev() {
            let kf = &self.keyframes[ki];
            // Where the keyframe's points should be on the half-resolution grid, and how far off they may be.
            let at: Vec<Option<(Vec2, f32)>> = kf.world.iter().map(|w| {
                let p = camera.sensor_to_color(now.transform_point3(*w));
                let (x, y) = (p.z > 1.0).then(|| camera.distort(p.x / p.z, p.y / p.z))?;
                Some((Vec2::new(k.fx * x + k.cx - 0.5, k.fy * y + k.cy - 0.5) / 2.0, GUIDED_MM / p.z * k.fx / 2.0))
            }).collect();
            let near = |q: usize, t: usize| at[t].is_some_and(|(p, r)| p.distance_squared(query[q].pos) <= r * r);
            for (q, t, d) in match_features(&query, &kf.features, GUIDED_HAMMING, GUIDED_RATIO, near) {
                match out.iter_mut().find(|m| m.0 == free[q]) {
                    Some(m) if d < m.1 => *m = (free[q], d, t, ki),
                    Some(_) => {}
                    None => out.push((free[q], d, t, ki)),
                }
            }
        }
        out
    }

    fn observe(&self, color: &ColorFrame, camera: &ColorCamera, depth: Option<&DepthMap>, cropped: bool, previous_inliers: usize) -> Observation {
        let gray = downsample2(&to_gray(&color.image));
        // Cropping removes background queries. Seek more distinct features
        // on the remaining surface without lowering the vote floor.
        let mut detector = self.config.features.clone();
        if cropped {
            detector.max_features = detector.max_features.saturating_mul(2);
            if previous_inliers < self.config.keyframe_min_inliers && !self.keyframes.is_empty() {
                detector.fast_threshold = (detector.fast_threshold / 2).max(1);
            }
        }
        let features = detect(&gray, &detector);
        // Half-resolution pixel x covers full-resolution pixels 2x and 2x + 1.
        let pixels: Vec<Vec2> = features.iter().map(|f| f.pos * 2.0 + Vec2::splat(0.5)).collect();
        let points = match depth {
            Some(d) if d.intrinsics.is_some() => {
                let half = camera.scaled(gray.width as u32, gray.height as u32);
                let reg = DepthInColor::new(d, &half, self.config.min_depth_mm, self.config.max_depth_mm, 2);
                // The point on the feature's own ray at the registered depth (the nearest depth
                // sample itself can be half a depth pixel to the side). With `edge_reject_mm`, a
                // feature on a depth discontinuity (its 3x3 neighbourhood spans more than that)
                // gets no 3D point: at the object's silhouette the desk would otherwise take the
                // object's depth through the foreground-wins z-buffer. Dropped with
                // `require_depth`, 2D-only otherwise — so the rejection is applied only without
                // `require_depth` (review finding F4: under `require_depth` it dropped silhouette
                // features outright and cost cropped passes most of their colour estimates).
                let edge_mm = if cropped { None } else { self.config.edge_reject_mm };
                features.iter().zip(&pixels).map(|(f, px)| {
                    let z = if self.config.surface_depth { reg.surface_depth_at(f.pos, &half, d) } else { reg.depth_at(f.pos) };
                    z.and_then(|z| {
                        if edge_mm.is_some_and(|mm| reg.depth_range_at(f.pos).is_some_and(|(lo, hi)| hi - lo > mm)) {
                            None
                        } else {
                            Some(camera.color_to_sensor(camera.unproject_color(*px, z)))
                        }
                    })
                }).collect()
            }
            _ => vec![None; features.len()],
        };
        let image = self.config.refine_matches.then(|| Arc::new(blur3(&gray)));
        Observation { features, pixels, points, image }
    }

    /// Estimates the sensor pose (world <- scanner frame) of `color` + `depth` from feature
    /// matches against the tracking keyframes. `predicted` (e.g. the last accepted pose) is only
    /// used to pick the refinement's start if RANSAC has too few 3D-3D matches. The frame is kept
    /// so [`accept`](Self::accept) can turn it into a keyframe.
    pub fn estimate(&mut self, color: &ColorFrame, depth: Option<&DepthMap>, predicted: &Transform) -> Option<Transform> {
        self.estimate_masked(color, depth, predicted, false)
    }

    /// The frame's per-feature match table against the newest keyframes: `(descriptor distance,
    /// train feature, keyframe)` per query feature, `None` unmatched. A feature matched to the
    /// same landmark in three views still gives one observation; the lowest descriptor distance
    /// wins (see `older_match_margin`), newest view on ties.
    fn match_table(&self, obs: &Observation, require_depth: bool) -> Vec<Option<(u32, usize, usize)>> {
        let mut best: Vec<Option<(u32, usize, usize)>> = vec![None; obs.features.len()];
        let first_kf = self.keyframes.len().saturating_sub(self.config.match_keyframes);
        for ki in (first_kf..self.keyframes.len()).rev() {
            let kf = &self.keyframes[ki];
            for (qi, ti, d) in match_features(&obs.features, &kf.features, self.config.max_hamming, self.config.ratio, |_, _| true) {
                if (!require_depth || obs.points[qi].is_some()) && best[qi].is_none_or(|(old, _, _)| d < old + self.config.older_match_margin) {
                    best[qi] = Some((best[qi].map_or(d, |(o, _, _)| o.min(d)), ti, ki));
                }
            }
        }
        best
    }

    /// With a cropped capture volume, a query without depth may belong to the desk.
    pub fn estimate_masked(&mut self, color: &ColorFrame, depth: Option<&DepthMap>, predicted: &Transform, require_depth: bool) -> Option<Transform> {
        // Review finding 3: no output of an earlier picture may survive into this frame. Keep the
        // previous inlier count only for observe's established cropped-detector adjustment.
        let previous_inliers = self.last_stats.inliers;
        self.clear_frame();
        let Some(camera) = color.camera.as_deref() else {
            self.abort_frame();
            return None;
        };
        let camera = if (camera.width, camera.height) == (color.image.width, color.image.height) {
            camera.clone()
        } else {
            camera.scaled(color.image.width, color.image.height)
        };
        self.session_camera = Some(camera.clone());
        let obs = self.observe(color, &camera, depth, require_depth, previous_inliers);
        self.last_tracking_points = obs.pixels.iter().zip(&obs.points).filter_map(|(px, point)| point.map(|point| (*px, point))).collect();
        let mut stats = ColorTrackStats {
            features: obs.features.len(),
            features_with_depth: obs.points.iter().flatten().count(),
            keyframes: self.keyframes.len(),
            ..Default::default()
        };

        // A feature matched to the same landmark in three views still gives one
        // observation. Prefer the lowest descriptor distance (see `older_match_margin`), newest
        // view on ties.
        let mut best = self.match_table(&obs, require_depth);
        let mut searched = vec![false; best.len()];
        let foreseen = self.foreseen.take();
        if let Some(foreseen) = self.over_bridge(&obs, &camera).or(foreseen).filter(|_| self.config.refine_matches) {
            let taken: Vec<bool> = best.iter().map(Option::is_some).collect();
            let found = self.guided(&obs, &camera, &foreseen, &taken, require_depth);
            for (qi, d, ti, ki) in found {
                best[qi] = Some((d, ti, ki));
                searched[qi] = true;
            }
        }
        let hits = best.iter().zip(searched.iter()).enumerate();
        let corrs: Vec<Corr> = hits.filter_map(|(qi, (hit, searched))| hit.map(|(_, ti, ki)| self.corr(&obs, &camera, (qi, ti, ki), *searched))).collect();
        stats.matches = corrs.len();
        // Stage S3: keep the matches for the joint fit's colour rows (with or without a pose).
        self.last_corrs = corrs.clone();
        self.last_camera = Some(camera.clone());
        self.counters.estimates += 1;

        let pose = self.solve(&corrs, &camera, predicted, &mut stats);
        self.last_stats = stats;
        self.proposal = pose;
        self.moving = self.config.robust_solve.then(|| self.moving_pose(&corrs, &camera, pose.as_ref())).flatten();
        if self.config.refine_matches {
            // Review findings 1-2: the mark that a print repeats itself is set ONLY by
            // one-frame evidence — the keyframes' own self-test ([`repeat_distance`], read
            // through [`Self::repeat_mm`]) and this frame's two-place test ([`Self::two_places`]).
            // "Not where the motion before led" is not evidence: a push by hand or a stall
            // looks exactly like that, and a mark set from it never goes away (measured: a
            // quick movement, a 7-frame cover and a 3 s stall each lost the pass to the end
            // under a falsely set mark). The led pose stays a candidate *place* for the
            // one-frame test, never a setter by itself.
            let found = self.moving.or(pose);
            let led = self.led.take();
            // The keyframe self-test sets the lasting mark when the keyframe is stored
            // ([`Self::store_spaced`]); matches in a later frame may use that evidence for this
            // frame, but must not set a session mark across frames. Direct evidence in ONE frame:
            // the moved matches support the found pose and the measured led pose at least
            // REPEAT_MM apart ([`Self::two_places`]). Synthetic turns about an axis are not a
            // second measured place: on ordinary scenes they manufactured false session marks
            // (up to 0.964 support), which lost otherwise good passes. With no led pose there is
            // no two-place test to run. Once set, the mark stays for the session.
            if let Some(found) = found.filter(|_| led.is_some()) {
                match self.two_places(&obs, &camera, &best, &found, led.as_ref(), require_depth) {
                    Some(mm) => {
                        self.repeat_seen = Some(self.repeat_seen.map_or(mm, |old: f32| old.min(mm)));
                    }
                    None => {
                        self.led = led;
                    }
                }
            } else {
                self.led = led;
            }
        }
        self.pending = Some(obs);
        self.failures = if pose.is_some() { 0 } else { self.failures + 1 };
        pose
    }

    /// The match of the frame's feature `qi` with feature `ti` of keyframe `ki`.
    fn corr(&self, obs: &Observation, camera: &ColorCamera, (qi, ti, ki): (usize, usize, usize), searched: bool) -> Corr {
        let (k, kf) = (camera.intrinsics, &self.keyframes[ki]);
        let mut px = obs.pixels[qi];
        // Positions are on the half-resolution grid.
        let (at, was) = (obs.features[qi].pos, kf.features[ti].pos);
        // What the feature surely moved: one placed on the grid alone can be a cell off.
        let mut moved_px = (2.0 * at.distance(was) - 2.0).max(0.0);
        if let (Some(now), Some(then)) = (&obs.image, &kf.image) {
            if let Some(fine) = align_patch(then, was, now, at) {
                px += 2.0 * (fine - at);
                moved_px = 2.0 * fine.distance(was);
            }
        }
        let (x, y) = camera.undistort((px.x - k.cx) / k.fx, (px.y - k.cy) / k.fy);
        Corr { norm: Vec2::new(x, y), sensor: obs.points[qi], world: kf.world[ti], keyframe: kf.id, moved_px, searched }
    }

    /// frame-time brief): the moved matches support two poses at least `REPEAT_MM` apart — well
    /// over half of them at the pose that was found (`REPEAT_FOUND_SHARE`; true repeats measured
    /// 0.63-0.82, a false one 0.49), and at least `REPEAT_LEAST` and `REPEAT_SHARE` of them at
    /// the other place. `best` is the frame's per-feature match table (as `estimate_masked`
    /// builds it). The only other place tried is the led pose (where the motion before a loss
    /// puts the frame) when it is far enough. Both places are measured; a turn manufactured from
    /// an axis is only a start for a pose search, never evidence that the print repeats.
    /// Returns the distance of the two places, mm.
    fn two_places(&self, obs: &Observation, camera: &ColorCamera, best: &[Option<(u32, usize, usize)>], found: &Transform, led: Option<&Transform>, require_depth: bool) -> Option<f32> {
        let points: Vec<Vec3> = obs.points.iter().flatten().copied().collect();
        let mean = |of: &dyn Fn(Vec3) -> f32| points.iter().map(|p| of(*p)).sum::<f32>() / points.len().max(1) as f32;
        let apart = |other: &Transform| mean(&|p| found.transform_point3(p).distance(other.transform_point3(p)));
        let corrs_of = |table: &[Option<(u32, usize, usize)>]| -> Vec<Corr> {
            table.iter().enumerate().filter_map(|(qi, hit)| hit.map(|(_, ti, ki)| self.corr(obs, camera, (qi, ti, ki), false))).collect()
        };
        let corrs = corrs_of(best);
        let moved: Vec<&Corr> = corrs.iter().filter(|c| c.moved_px >= scancraft_slam::STILL_PX && c.sensor.is_some()).collect();
        if moved.len() < REPEAT_LEAST {
            return None;
        }
        let at_found = self.explained(&corrs, camera, found);
        if at_found < REPEAT_LEAST || (at_found as f32) < REPEAT_FOUND_SHARE * moved.len() as f32 {
            return None;
        }
        // The one other measured place. The keyframe self-test ([`repeat_distance`]) is independent
        // evidence and needs no pose manufactured here.
        let starts: Vec<Transform> = led.filter(|led| apart(led) >= REPEAT_MM).copied().into_iter().collect();
        let tol = self.config.inlier_px / camera.intrinsics.fx;
        for start in starts {
            if apart(&start) < REPEAT_MM {
                continue;
            }
            // What fits near the other place: match every feature there (not only the unmatched
            // ones — the ordinary matches say where the frame was found, not whether the print
            // fits here too), and solve the pose the moved ones agree on.
            let taken = vec![false; best.len()];
            let guided: Vec<Corr> = self
                .guided(obs, camera, &start, &taken, require_depth)
                .into_iter()
                .map(|(qi, _, ti, ki)| self.corr(obs, camera, (qi, ti, ki), true))
                .filter(|c| c.moved_px >= scancraft_slam::STILL_PX && c.sensor.is_some())
                .collect();
            if guided.len() < REPEAT_LEAST {
                continue;
            }
            let pairs: Vec<(Vec3, Vec3)> = guided.iter().filter_map(|c| c.sensor.map(|s| (s, c.world))).collect();
            let Some(there) = solve_robust(&guided, &pairs, camera, self.config.ransac_iterations, tol) else { continue };
            let mm = apart(&there);
            if mm < REPEAT_MM {
                continue;
            }
            // Support at the other place over the frame's moved matches (ordinary and guided,
            // one per feature, the closer match kept).
            let mut table = best.to_vec();
            for (qi, d, ti, ki) in self.guided(obs, camera, &there, &vec![false; best.len()], require_depth) {
                if table[qi].is_none_or(|(old, _, _)| d < old) {
                    table[qi] = Some((d, ti, ki));
                }
            }
            let all = corrs_of(&table);
            let moved_all = all.iter().filter(|c| c.moved_px >= scancraft_slam::STILL_PX && c.sensor.is_some()).count();
            let n = self.explained(&all, camera, &there);
            if n >= REPEAT_LEAST && moved_all > 0 && (n as f32) >= REPEAT_SHARE * moved_all as f32 {
                return Some(mm);
            }
        }
        None
    }

    fn solve(&mut self, corrs: &[Corr], camera: &ColorCamera, predicted: &Transform, stats: &mut ColorTrackStats) -> Option<Transform> {
    let _prof = scancraft_core::prof::span("color.solve");
        if corrs.len() < self.config.min_inliers {
            return None;
        }
        let with_depth: Vec<(Vec3, Vec3)> = corrs.iter().filter_map(|c| c.sensor.map(|s| (s, c.world))).collect();
        let f = camera.intrinsics.fx;
        let px_tol = self.config.inlier_px / f;
        let pose = if self.config.robust_solve {
            solve_robust(corrs, &with_depth, camera, self.config.ransac_iterations, px_tol)?
        } else {
            let ransac = ransac_3d(&with_depth, self.config.ransac_iterations, self.config.inlier_mm);
            // Refine on reprojection, re-selecting inliers with a shrinking gate.
            let mut pose = ransac.map(|(p, _)| p).unwrap_or(*predicted);
            for gate in [px_tol * 4.0, px_tol * 2.0, px_tol] {
                let inliers: Vec<&Corr> = corrs.iter().filter(|c| reprojection(camera, &pose, c).is_some_and(|r| r.length() < gate)).collect();
                if inliers.len() < 6 {
                    return None;
                }
                pose = refine_pnp(camera, pose, &inliers, gate * 0.5);
            }
            pose
        };
        let mut locations = Vec::new();
        let mut sum_sq = 0.0;
        for c in corrs {
            if let Some(r) = reprojection(camera, &pose, c).filter(|r| r.length() < px_tol) {
                if c.sensor.is_some_and(|s| (pose.rotation * s + pose.translation).distance(c.world) <= self.config.inlier_mm) {
                    stats.depth_inliers += 1;
                }
                // S0 diagnostics: a feature that sits within 1.5 px of where its matched world
                // point appeared in the keyframe, while the keyframe's pose differs from the
                // solved pose by >= 1 deg, did not move in the image although the pose did —
                // static (desk) structure feeding colour.
                let static_consistent = self.keyframes.iter().find(|kf| kf.id == c.keyframe).is_some_and(|kf| {
                    kf.pose.rotation.angle_between(pose.rotation).to_degrees() >= 1.0 && {
                        let at_kf = kf.pose.rotation.inverse() * (c.world - kf.pose.translation);
                        let p = camera.sensor_to_color(at_kf);
                        p.z > 1.0 && (Vec2::new(p.x / p.z, p.y / p.z) - c.norm).length() * camera.intrinsics.fx <= 1.5
                    }
                });
                if static_consistent {
                    self.counters.static_consistent_matches += 1;
                }
                locations.push(c.norm);
                sum_sq += r.length_squared();
            }
        }
        stats.inliers = locations.len();
        stats.rms_px = (sum_sq / stats.inliers.max(1) as f32).sqrt() * f;
        let ok = stats.inliers >= self.config.min_inliers
            && stats.inliers as f32 >= self.config.min_inlier_ratio * corrs.len() as f32
            && spatial_support(&locations);
        ok.then_some(pose)
    }

    /// The pose the matches that moved in the image agree on, unless `pose` already rests on them.
    fn moving_pose(&self, corrs: &[Corr], camera: &ColorCamera, pose: Option<&Transform>) -> Option<Transform> {
        let moved: Vec<Corr> = corrs.iter().filter(|c| c.moved_px >= scancraft_slam::STILL_PX).cloned().collect();
        if moved.len() < MOVING_MIN || moved.len() == corrs.len() {
            return None;
        }
        if let Some(pose) = pose {
            // (Where features move only a few pixels a frame the still pose is within the gate for them too: one
            // speaks for a pose that is off by less than half of what it moved.)
            let off = |c: &&Corr| reprojection(camera, pose, c).is_some_and(|r| 2.0 * r.length() * camera.intrinsics.fx < c.moved_px);
            let near_moved = moved.iter().filter(off).count();
            if 2 * near_moved >= self.explained(corrs, camera, pose) {
                return None;
            }
        }
        let pairs: Vec<(Vec3, Vec3)> = moved.iter().filter_map(|c| c.sensor.map(|s| (s, c.world))).collect();
        solve_robust(&moved, &pairs, camera, self.config.ransac_iterations, self.config.inlier_px / camera.intrinsics.fx)
    }

    /// Matches within the inlier gate of `pose`.
    fn explained(&self, corrs: &[Corr], camera: &ColorCamera, pose: &Transform) -> usize {
        let tol = self.config.inlier_px / camera.intrinsics.fx;
        corrs.iter().filter(|c| reprojection(camera, pose, c).is_some_and(|r| r.length() < tol)).count()
    }

    /// The pivot of the pending observation: the mean of its feature sensor points that have
    /// depth (S0/S1 pose comparisons measure about this point, not the world origin).
    fn pending_pivot(obs: &Observation) -> Option<Vec3> {
        let mut sum = Vec3::ZERO;
        let mut n = 0usize;
        for p in obs.points.iter().flatten() {
            sum += *p;
            n += 1;
        }
        (n > 0).then(|| sum / n as f32)
    }

    /// Tells the tracker the pose finally accepted for the last estimated frame (after ICP).
    /// The frame becomes a tracking keyframe if it sees new ground.
    pub fn accept(&mut self, pose: &Transform) {
        let Some(obs) = self.pending.take() else {
            self.last_accept = AcceptEvent { kind: AcceptKind::NoPending, dev_deg: f32::NAN, dev_mm: f32::NAN };
            return;
        };
        // S0 diagnostics: how far the final pose sits from the colour proposal, about the
        // pending observation's pivot (NaN without a proposal).
        let dev = match (self.proposal, Self::pending_pivot(&obs)) {
            (Some(q), Some(p)) => {
                let (deg, mm) = scancraft_slam::pivot_diff(pose, &q, p);
                (deg, mm)
            }
            _ => (f32::NAN, f32::NAN),
        };
        let event = |kind: AcceptKind| AcceptEvent { kind, dev_deg: dev.0, dev_mm: dev.1 };
        if self.config.anchor == KeyframeAnchor::ColourProposal && self.proposal.is_some() {
            self.accept_at_proposal(obs, dev, event);
            return;
        }
        if let Some(q) = self.proposal {
            if q.translation.distance(pose.translation) > self.config.inlier_mm
                || q.rotation.angle_between(pose.rotation) > 2f32.to_radians()
            {
                self.counters.refused_deviation += 1;
                self.last_accept = event(AcceptKind::RefusedDeviation);
                return;
            }
        }
        // A frame placed without colour (geometry only) would anchor future colour poses to a
        // pose colour never confirmed: on a plane that is exactly the drift colour should fix.
        // Allowed only to start, or to restart after colour has failed for a while.
        let restart = self.keyframes.is_empty() || self.failures >= self.config.restart_after_failures;
        if self.proposal.is_none() && !restart {
            self.counters.refused_unanchored += 1;
            self.last_accept = event(AcceptKind::RefusedUnanchored);
            return;
        }
        let mut restarted = false;
        if restart && self.proposal.is_none() {
            self.keyframes.clear();
            self.counters.restarts += 1;
            restarted = true;
        }
        let far_from_all = self.keyframes.iter().all(|k| {
            (k.pose.translation - pose.translation).length() > self.config.keyframe_translation_mm
                || k.pose.rotation.angle_between(pose.rotation) > self.config.keyframe_rotation_rad
        });
        if !(self.keyframes.is_empty() || far_from_all || self.last_stats.inliers < self.config.keyframe_min_inliers) {
            self.counters.refused_close += 1;
            self.last_accept = event(AcceptKind::RefusedClose);
            return;
        }
        let (features, world) = Self::keyframe_points(&obs, pose);
        if features.len() < self.config.min_inliers {
            self.counters.refused_weak += 1;
            self.last_accept = event(AcceptKind::RefusedWeak);
            return;
        }
        let forced = self.last_stats.inliers < self.config.keyframe_min_inliers && !self.keyframes.is_empty() && !far_from_all;
        self.keyframes.push_back(TrackKeyframe { id: self.next_keyframe_id, pose: *pose, features, world, image: obs.image, repeat_mm: None });
        self.next_keyframe_id += 1;
        while self.keyframes.len() > self.config.max_keyframes {
            self.keyframes.pop_front();
        }
        self.counters.added += 1;
        if forced {
            self.counters.forced_low_inliers += 1;
        }
        self.last_accept = event(if restarted {
            AcceptKind::Restart
        } else if forced {
            AcceptKind::Forced
        } else {
            AcceptKind::Added
        });
    }

    /// [`KeyframeAnchor::ColourProposal`] accept: the keyframe is anchored at the colour
    /// proposal `self.proposal` (world points are the proposal's), not at the final pose.
    /// `dev` is the pivot distance between the final pose and the proposal, computed by
    /// [`accept`](Self::accept) about the pending observation's pivot; the agreement gate is
    /// that distance.
    fn accept_at_proposal(&mut self, obs: Observation, dev: (f32, f32), event: impl Fn(AcceptKind) -> AcceptEvent) {
        let q = self.proposal.expect("the caller checked the proposal is present");
        // Strength: a weak estimate anchors nothing.
        if self.last_stats.inliers < self.config.anchor_min_inliers || self.last_stats.rms_px > self.config.anchor_max_rms_px {
            self.counters.refused_weak += 1;
            self.last_accept = event(AcceptKind::RefusedWeak);
            return;
        }
        // Agreement: the final pose may not sit far from the proposal (pivot distance; this
        // replaces the legacy world-origin 4 mm / 2 deg test). A NaN deviation (no feature with
        // depth) passes here and is refused by the min-features check below.
        if dev.0 > self.config.anchor_agree_deg || dev.1 > self.config.anchor_agree_mm {
            self.counters.refused_deviation += 1;
            self.last_accept = event(AcceptKind::RefusedDeviation);
            return;
        }
        let inliers = self.last_stats.inliers;
        self.store_spaced(obs, q, inliers, event);
    }

    /// [`accept`](Self::accept) for a pose the joint colour + geometry fit found and the
    /// tracker's evidence decided: the keyframe is anchored at that pose. It rests on this
    /// frame's colour matches as much as the proposal does, and on the surface as well, so the
    /// proposal's own error (a degree or more from 20-30 matches) does not go into the map. No
    /// restart: the map is never replaced, every keyframe in it was placed on evidence.
    pub fn accept_joint(&mut self, pose: &Transform) {
        let Some(obs) = self.pending.take() else {
            self.last_accept = AcceptEvent::default();
            return;
        };
        let dev = match (self.proposal, Self::pending_pivot(&obs)) {
            (Some(q), Some(p)) => scancraft_slam::pivot_diff(pose, &q, p),
            _ => (f32::NAN, f32::NAN),
        };
        // The colour pose's own inliers may be the desk's.
        let inliers = self.last_camera.as_ref().map_or(0, |camera| self.explained(&self.last_corrs, camera, pose));
        self.store_spaced(obs, *pose, inliers, |kind| AcceptEvent { kind, dev_deg: dev.0, dev_mm: dev.1 });
    }

    /// Adds `obs` as a keyframe at `q` (which explains `inliers` matches) when it sees new ground
    /// or, below the inlier floor, moved far enough from the newest keyframe.
    fn store_spaced(&mut self, obs: Observation, q: Transform, inliers: usize, event: impl Fn(AcceptKind) -> AcceptEvent) {
        self.bridge = None;
        let pivot = ColorTracker::pending_pivot(&obs).unwrap_or(Vec3::ZERO);
        // The new-ground test compares the proposal against the keyframes' stored poses.
        let far_from_all = self.keyframes.iter().all(|k| {
            (k.pose.translation - q.translation).length() > self.config.keyframe_translation_mm
                || k.pose.rotation.angle_between(q.rotation) > self.config.keyframe_rotation_rad
        });
        let low_inliers = inliers < self.config.keyframe_min_inliers;
        if !self.keyframes.is_empty() && !far_from_all && (!low_inliers || !self.forced_step_met(&q, pivot)) {
            self.counters.refused_close += 1;
            self.last_accept = event(AcceptKind::RefusedClose);
            return;
        }
        let (features, world) = Self::keyframe_points(&obs, &q);
        if features.len() < self.config.min_inliers {
            self.counters.refused_weak += 1;
            self.last_accept = event(AcceptKind::RefusedWeak);
            return;
        }
        let forced = low_inliers && !self.keyframes.is_empty() && !far_from_all;
        let repeat_mm = if self.config.refine_matches { repeat_distance(&features, &world) } else { None };
        // Review findings 1-2 (brief point 1a): this self-test looks at ONE frame only. Set the
        // session mark here, when that evidence exists, rather than from later frames' matches
        // (which also say where a hand push or a stall led). On the 57-scene repeat regression
        // set the self-test fired only on the genuinely repeating prints; waiting for later
        // matches left H_5 repeat=3 covered=8-9 one frame shown one repeat off. Review point 4
        // (run 3): the self-test is PROVISIONAL evidence — one picture's, disprovable by
        // independent unique measurements — so it never merges into the durable `repeat_seen`,
        // which only the one-frame two-place test ([`Self::two_places`]) sets.
        if let Some(mm) = repeat_mm.filter(|_| !self.repeat_provisional_disproved) {
            self.repeat_provisional = Some(self.repeat_provisional.map_or(mm, |old: f32| old.min(mm)));
        }
        self.keyframes.push_back(TrackKeyframe { id: self.next_keyframe_id, pose: q, features, world, image: obs.image, repeat_mm });
        self.next_keyframe_id += 1;
        while self.keyframes.len() > self.config.max_keyframes {
            self.keyframes.pop_front();
        }
        self.counters.added += 1;
        if forced {
            self.counters.forced_low_inliers += 1;
        }
        self.last_accept = event(if forced { AcceptKind::Forced } else { AcceptKind::Added });
    }

    /// The features of a frame that have depth, and where they lie when it is at `pose`.
    fn keyframe_points(obs: &Observation, pose: &Transform) -> (Vec<Feature>, Vec<Vec3>) {
        obs.features.iter().zip(&obs.points).filter_map(|(f, p)| p.map(|p| (*f, pose.transform_point3(p)))).unzip()
    }

    /// Whether the proposal moved at least `forced_keyframe_min_step` (degrees or mm, pivot
    /// distance) from the newest keyframe — the spacing of forced keyframes below the inlier
    /// floor. `None` means no forced keyframes in this mode.
    fn forced_step_met(&self, q: &Transform, pivot: Vec3) -> bool {
        self.config.forced_keyframe_min_step.is_some_and(|(deg, mm)| {
            self.keyframes.back().is_some_and(|k| {
                let (s_deg, s_mm) = scancraft_slam::pivot_diff(q, &k.pose, pivot);
                s_deg >= deg || s_mm >= mm
            })
        })
    }

    /// Clears every output and pending observation of the previous frame. Keyframes, the durable
    /// repeat evidence, failure streak and cumulative counters are session state and stay.
    pub fn clear_frame(&mut self) {
        self.last_corrs.clear();
        self.last_camera = None;
        self.last_tracking_points.clear();
        self.moving = None;
        self.pending = None;
        self.proposal = None;
        self.last_stats = ColorTrackStats::default();
        self.last_accept = AcceptEvent::default();
    }

    /// Aborts the current frame before a calibrated estimate exists. Guidance meant for this
    /// frame is consumed too; the keyframe map and the cross-gap bridge remain session state.
    pub fn abort_frame(&mut self) {
        self.clear_frame();
        self.foreseen = None;
        self.led = None;
    }

    /// Drops the frame of the last estimate (it was not accepted).
    pub fn reject(&mut self) {
        self.pending = None;
    }

    pub fn reset(&mut self) {
        self.keyframes.clear();
        self.proposal = None;
        self.failures = 0;
        self.last_stats = ColorTrackStats::default();
        self.pending = None;
        self.last_corrs = Vec::new();
        self.last_camera = None;
        self.session_camera = None;
        self.last_tracking_points.clear();
        self.moving = None;
        self.foreseen = None;
        self.bridge = None;
        self.led = None;
        self.repeat_seen = None;
        self.repeat_provisional = None;
        self.repeat_provisional_disproved = false;
    }
}

/// How far (mm) a keyframe's print can be moved over the surface and lie on itself again, if it can: a
/// pattern that repeats. The matches of a frame then fit several poses equally well, one per repeat,
/// and nothing in a single frame tells which is right.
///
/// Looks for the motion that takes the most features onto other, similar ones near by. On an ordinary
/// print a motion of 5-40 mm takes 4-12 of 60-90 features onto a similar one, on repeating ones 27-70.
fn repeat_distance(features: &[Feature], world: &[Vec3]) -> Option<f32> {
    const SIMILAR: u32 = 64;
    const NEAR_MM: f32 = 5.0;
    const FAR_MM: f32 = 40.0;
    const TOL_MM: f32 = 1.5;
    const LEAST: usize = 20;
    const TRIES: usize = 300;
    let mut pairs: Vec<(Vec3, Vec3, usize)> = Vec::new();
    for (i, a) in features.iter().enumerate() {
        for (j, b) in features.iter().enumerate() {
            let d = world[i].distance_squared(world[j]);
            if i != j && d > NEAR_MM * NEAR_MM && d < FAR_MM * FAR_MM && hamming(&a.descriptor, &b.descriptor) <= SIMILAR {
                pairs.push((world[i], world[j], i));
            }
        }
    }
    if pairs.len() < LEAST {
        return None;
    }
    let mut random = 0x9e37_79b9_7f4a_7c15u64 ^ pairs.len() as u64;
    let mut any = || {
        random ^= random << 13;
        random ^= random >> 7;
        random ^= random << 17;
        pairs[(random % pairs.len() as u64) as usize]
    };
    // Two pairs one rigid motion can have made: as far apart before as after.
    let alike = |p: &(Vec3, Vec3, usize), q: &(Vec3, Vec3, usize)| {
        let (before, after) = (p.0.distance(q.0), p.1.distance(q.1));
        before > 8.0 && (before - after).abs() < 1.0
    };
    let mut best = (0, 0.0);
    let mut hit = vec![usize::MAX; features.len()];
    for t in 0..TRIES {
        let a = any();
        let Some(b) = (0..40).map(|_| any()).find(|b| alike(&a, b)) else { continue };
        let wide = |c: &(Vec3, Vec3, usize)| (b.0 - a.0).cross(c.0 - a.0).length() > 50.0;
        let Some(c) = (0..80).map(|_| any()).find(|c| alike(&a, c) && alike(&b, c) && wide(c)) else { continue };
        let Some(motion) = triad_pose([a.0, b.0, c.0], [a.1, b.1, c.1]) else { continue };
        let (mut n, mut mm) = (0, 0.0);
        for (from, to, i) in &pairs {
            if hit[*i] != t && motion.transform_point3(*from).distance_squared(*to) < TOL_MM * TOL_MM {
                hit[*i] = t;
                n += 1;
                mm += from.distance(*to);
            }
        }
        if n > best.0 {
            best = (n, mm / n as f32);
        }
    }
    // (Chance hits grow slowly with the number of features: 6 of 50, 13 of 250.)
    (best.0 >= LEAST.max(features.len() / 14)).then_some(best.1)
}

/// Normalised-coordinate reprojection residual of a correspondence under `pose`.
#[inline]
fn reprojection(camera: &ColorCamera, pose: &Transform, c: &Corr) -> Option<Vec2> {
    let sensor = pose.rotation.inverse() * (c.world - pose.translation);
    let p = camera.sensor_to_color(sensor);
    (p.z > 1.0).then(|| Vec2::new(p.x / p.z, p.y / p.z) - c.norm)
}

/// RANSAC over 3D-3D pairs (sensor point, world point): pose with the most pairs within `tol` mm.
fn ransac_3d(pairs: &[(Vec3, Vec3)], iterations: usize, tol: f32) -> Option<(Transform, usize)> {
    let count = |pose: &Transform| pairs.iter().filter(|(s, w)| (pose.transform_point3(*s) - *w).length() < tol).count();
    let mut best: Option<(Transform, usize)> = None;
    for_each_triad(pairs, iterations, |pose| {
        let n = count(&pose);
        if best.as_ref().is_none_or(|(_, bn)| n > *bn) {
            best = Some((pose, n));
        }
    });
    // The reprojection refinement that follows re-fits on all inliers.
    best
}

/// The exact poses of `iterations` random triples of pairs (deterministic; degenerate triples are
/// skipped).
fn for_each_triad(pairs: &[(Vec3, Vec3)], iterations: usize, mut each: impl FnMut(Transform)) {
    if pairs.len() < 3 {
        return;
    }
    let mut state = 0x9e37_79b9_7f4a_7c15u64 ^ pairs.len() as u64;
    let mut rnd = |n: usize| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state % n as u64) as usize
    };
    for _ in 0..iterations {
        let (a, b, c) = (rnd(pairs.len()), rnd(pairs.len()), rnd(pairs.len()));
        if a == b || b == c || a == c {
            continue;
        }
        // Degenerate (nearly collinear) samples give unstable rotations.
        let (pa, pb, pc) = (pairs[a].0, pairs[b].0, pairs[c].0);
        if (pb - pa).cross(pc - pa).length() < 25.0 {
            continue;
        }
        if let Some(pose) = triad_pose([pa, pb, pc], [pairs[a].1, pairs[b].1, pairs[c].1]) {
            each(pose);
        }
    }
}

/// Moved matches needed to look for their pose ([`ColorTracker::moving_pose`]): it is only a start for
/// the joint fit, which judges it.
const MOVING_MIN: usize = 8;

/// Hypotheses refined by [`solve_robust`].
const ROBUST_REFINED: usize = 5;

/// The pose that explains the matches best by reprojection: triad hypotheses ranked by their
/// truncated squared reprojection error over *all* matches (an outlier costs the same under every
/// pose, so explaining more matches always counts), the best few refined from there without ever
/// widening the gate again, and the best refined one taken at a tight gate. `px_tol` is the
/// tracker's inlier gate in normalised units.
fn solve_robust(corrs: &[Corr], pairs: &[(Vec3, Vec3)], camera: &ColorCamera, iterations: usize, px_tol: f32) -> Option<Transform> {
    let cost = |pose: &Transform, gate: f32| -> f32 {
        corrs.iter().map(|c| reprojection(camera, pose, c).map_or(gate * gate, |r| r.length_squared().min(gate * gate))).sum()
    };
    // A triad pose carries the noise of three points: ranked at twice the inlier gate.
    let mut best: Vec<(f32, Transform)> = Vec::new();
    for_each_triad(pairs, iterations, |pose| {
        let c = cost(&pose, px_tol * 2.0);
        let at = best.partition_point(|b| b.0 <= c);
        if at < ROBUST_REFINED {
            best.insert(at, (c, pose));
            best.truncate(ROBUST_REFINED);
        }
    });
    let fine = px_tol * 0.75;
    best.into_iter()
        .filter_map(|(_, mut pose)| {
            for gate in [px_tol * 2.0, px_tol, fine, fine] {
                let inliers: Vec<&Corr> = corrs.iter().filter(|c| reprojection(camera, &pose, c).is_some_and(|r| r.length() < gate)).collect();
                if inliers.len() < 6 {
                    return None;
                }
                pose = refine_pnp(camera, pose, &inliers, fine * 0.5);
            }
            Some((cost(&pose, fine), pose))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, pose)| pose)
}

/// Exact rigid transform taking triangle `src` onto triangle `dst` (triad method: an orthonormal
/// frame per triangle). Unlike an SVD fit it has no trouble with the rank-deficient
/// cross-covariance of three (or coplanar) points.
fn triad_pose(src: [Vec3; 3], dst: [Vec3; 3]) -> Option<Transform> {
    let frame = |t: [Vec3; 3]| -> Option<glam::Mat3> {
        let e1 = (t[1] - t[0]).try_normalize()?;
        let e3 = e1.cross(t[2] - t[0]).try_normalize()?;
        Some(glam::Mat3::from_cols(e1, e3.cross(e1), e3))
    };
    let r = frame(dst)? * frame(src)?.transpose();
    let cs = (src[0] + src[1] + src[2]) / 3.0;
    let cd = (dst[0] + dst[1] + dst[2]) / 3.0;
    let q = Quat::from_mat3(&r).normalize();
    Some(Transform::from_rotation_translation(q, cd - q * cs))
}

/// Applies a small world-frame update `[rx, ry, rz, tx, ty, tz]` (rad, mm) to a pose.
fn apply(pose: &Transform, d: &[f32; 6]) -> Transform {
    let w = Vec3::new(d[0], d[1], d[2]);
    let dq = if w.length() > 0.0 { Quat::from_scaled_axis(w) } else { Quat::IDENTITY };
    // Rotate about the pose's own position so rotation and translation updates decouple.
    Transform::from_rotation_translation((dq * pose.rotation).normalize(), pose.translation + Vec3::new(d[3], d[4], d[5]))
}

/// Gauss-Newton on the reprojection error (Huber weights with threshold `huber`, normalised
/// units) with a numeric Jacobian.
#[allow(clippy::needless_range_loop)]
fn refine_pnp(camera: &ColorCamera, start: Transform, corrs: &[&Corr], huber: f32) -> Transform {
    let mut pose = start;
    const EPS: [f32; 6] = [1e-4, 1e-4, 1e-4, 1e-2, 1e-2, 1e-2];
    for _ in 0..6 {
        let mut h = [[0f64; 6]; 6];
        let mut g = [0f64; 6];
        for c in corrs {
            let Some(r0) = reprojection(camera, &pose, c) else { continue };
            let mut jac = [[0f32; 6]; 2];
            let mut ok = true;
            for k in 0..6 {
                let mut d = [0f32; 6];
                d[k] = EPS[k];
                let Some(r1) = reprojection(camera, &apply(&pose, &d), c) else {
                    ok = false;
                    break;
                };
                let dr = (r1 - r0) / EPS[k];
                jac[0][k] = dr.x;
                jac[1][k] = dr.y;
            }
            if !ok {
                continue;
            }
            let e = r0.length();
            let w = if e <= huber { 1.0 } else { huber / e } as f64;
            for row in 0..2 {
                let r = if row == 0 { r0.x } else { r0.y } as f64;
                for a in 0..6 {
                    g[a] += w * jac[row][a] as f64 * r;
                    for b in 0..6 {
                        h[a][b] += w * jac[row][a] as f64 * jac[row][b] as f64;
                    }
                }
            }
        }
        for (a, row) in h.iter_mut().enumerate() {
            row[a] *= 1.0 + 1e-6;
            row[a] += 1e-9;
        }
        let Some(step) = solve6(h, g.map(|v| -v)) else { break };
        pose = apply(&pose, &step.map(|v| v as f32));
        if step.iter().take(3).map(|v| v * v).sum::<f64>().sqrt() < 1e-6 && step.iter().skip(3).map(|v| v * v).sum::<f64>().sqrt() < 1e-4 {
            break;
        }
    }
    pose
}

/// Solves a 6x6 linear system by Gaussian elimination with partial pivoting.
#[allow(clippy::needless_range_loop)]
fn solve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let piv = (col..6).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[piv][col].abs() < 1e-18 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for row in col + 1..6 {
            let f = a[row][col] / a[col][col];
            for k in col..6 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0f64; 6];
    for row in (0..6).rev() {
        let s: f64 = (row + 1..6).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - s) / a[row][row];
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Mat3;
    use scancraft_core::PinholeIntrinsics;
    use std::sync::Arc;

    fn camera() -> Arc<ColorCamera> {
        Arc::new(ColorCamera {
            width: 640,
            height: 512,
            intrinsics: PinholeIntrinsics { fx: 780.0, fy: 780.0, cx: 320.0, cy: 256.0 },
            distortion: [0.0; 5],
            rotation: Mat3::IDENTITY,
            translation: Vec3::new(-24.0, 0.0, 0.0),
        })
    }

    fn render_plane(pose: &Transform, texture: &crate::Gray, cam: &ColorCamera) -> (ColorFrame, DepthMap) {
        let plane = crate::synthetic::TexturedPlane { texture: texture.clone(), distance_mm: 300.0, texels_per_mm: 4.0, depth_noise_mm: 0.3 };
        plane.render(pose, cam, PinholeIntrinsics { fx: 371.0, fy: 371.0, cx: 160.0, cy: 128.0 }, (320, 256), 0)
    }

    /// After a loss the matches put the frame somewhere else than the motion before: when they fit there as
    /// well, the print repeats itself, and nothing says which of the two is right. Review findings 1-2:
    /// the mark is set only by the one-frame two-place test ([`ColorTracker::two_places`]) and the
    /// keyframes' self-test — never by where the motion before led (a push by hand or a stall looks
    /// the same, and the mark it set never went away). The led pose is a candidate place for the
    /// one-frame test, not a setter.
    #[test]
    fn a_print_that_also_fits_where_the_motion_leads_repeats_itself() {
        let cam = camera();
        let mut config = ColorTrackerConfig::colour_geometry();
        config.apply_joint();
        let along = |mm: f32| Transform::from_translation(Vec3::new(mm, 0.0, 0.0));
        let ordinary = crate::features::blob_texture(900, 700, 3);
        let mut repeating = ordinary.clone();
        // Every 24 mm.
        for (i, v) in repeating.data.iter_mut().enumerate() {
            *v = ordinary.data[i / 900 * 900 + i % 900 % 96];
        }
        // The one-frame test of build point 2 ([`ColorTracker::two_places`]), with the led pose
        // (where the motion before a loss puts the frame) as the candidate other place.
        let seen = |texture: &crate::Gray, led_off: f32| {
            let mut tracker = ColorTracker::new(config.clone());
            let (c, d) = render_plane(&along(0.0), texture, &cam);
            tracker.estimate(&c, Some(&d), &along(0.0));
            tracker.accept_joint(&along(0.0));
            let (c, d) = render_plane(&along(4.0), texture, &cam);
            // Where the matches put the frame (on a repeating texture the solver may lock one
            // repeat off; the test measures the led offset from there).
            tracker.estimate(&c, Some(&d), &along(4.0));
            let found = tracker.proposal.expect("the frame has a colour pose");
            let obs = tracker.observe(&c, &cam, Some(&d), false, tracker.last_stats.inliers);
            let best = tracker.match_table(&obs, false);
            let led = Transform::from_translation(found.translation + Vec3::new(led_off, 0.0, 0.0));
            tracker.two_places(&obs, &cam, &best, &found, Some(&led), false)
        };
        let mm = seen(&repeating, 49.0).expect("the print fits a repeat further as well");
        assert!(mm >= REPEAT_MM, "{mm} mm");
        assert_eq!(seen(&ordinary, 49.0), None);
        // The same pose, a little off, is no other one.
        assert_eq!(seen(&ordinary, 1.0), None);
        assert_eq!(seen(&repeating, 1.0), None);
    }

    #[test]
    fn continue_session_preserves_the_repeat_mark_but_no_motion_history() {
        let mut config = ColorTrackerConfig::colour_geometry();
        config.apply_joint();
        let mut before = ColorTracker::new(config.clone());
        before.repeat_seen = Some(23.5);
        before.led = Some(Transform::from_translation(Vec3::new(10.0, 0.0, 0.0)));
        before.moving = before.led;
        before.foreseen = before.led;
        let mut after = ColorTracker::new(config.clone());
        after.restore_session(before.export_session());
        assert_eq!(after.repeat_seen, Some(23.5), "the one-frame repeat mark crosses Continue");
        assert!(after.led.is_none() && after.moving.is_none() && after.foreseen.is_none(), "motion history is measured again, not restored");

        // Restoring into a tracker that already has evidence may make the mark stricter, never
        // weaker (the live Continue tracker is empty; this pins the public method's contract).
        let mut existing = ColorTracker::new(config);
        existing.repeat_seen = Some(10.0);
        existing.restore_session(ColourSessionData {
            keyframes: Vec::new(),
            repeat_seen: Some(23.5),
            repeat_provisional: None,
            camera: None,
            locating: None,
        });
        assert_eq!(
            existing.repeat_seen,
            Some(10.0),
            "a later session cannot loosen an existing mark"
        );
        existing.restore_session(ColourSessionData::default());
        assert_eq!(existing.repeat_seen, Some(10.0), "an empty session cannot erase the mark");
    }

    /// Review point 4 (run 3): once the joint fit disproved the provisional (self-test) mark,
    /// the tracker stops setting, exporting, restoring and deriving it; the durable one-frame
    /// mark is untouched.
    #[test]
    fn a_disproved_provisional_mark_is_not_exported_or_restored() {
        let config = ColorTrackerConfig::colour_geometry();
        let mut t = ColorTracker::new(config.clone());
        t.repeat_seen = Some(30.0);
        t.repeat_provisional = Some(24.0);
        assert_eq!(t.repeat_mm(), Some(24.0));
        t.clear_repeat_provisional();
        assert_eq!(t.repeat_provisional_mark(), None);
        assert_eq!(t.repeat_mm(), Some(30.0), "the durable mark survives the disproof");
        // The export carries no provisional mark and strips the keyframes' self-test marks.
        t.keyframes.push_back(TrackKeyframe {
            id: 0,
            pose: Transform::default(),
            features: Vec::new(),
            world: Vec::new(),
            image: None,
            repeat_mm: Some(24.0),
        });
        let session = t.export_session();
        assert_eq!(session.repeat_provisional, None);
        assert_eq!(session.repeat_seen, Some(30.0));
        assert!(session.keyframes.iter().all(|k| k.repeat_mm.is_none()), "a disproved mark does not travel with the references");
        // A tracker that already disproved the mark ignores it on restore, from a session or
        // from restored references.
        let mut u = ColorTracker::new(config);
        u.clear_repeat_provisional();
        u.restore_session(ColourSessionData {
            keyframes: Vec::new(),
            repeat_seen: None,
            repeat_provisional: Some(24.0),
            camera: None,
            locating: None,
        });
        assert_eq!(u.repeat_provisional, None);
        u.restore_keyframes(vec![TrackKeyframeData {
            pose: Transform::default(),
            features: Vec::new(),
            world: Vec::new(),
            image: None,
            repeat_mm: Some(24.0),
        }]);
        assert_eq!(u.repeat_provisional, None);
        assert_eq!(u.repeat_mm(), None);
    }

    #[test]
    fn colour_session_file_is_versioned_bounded_and_keeps_dropped_marks() {
        let keyframes = (0..500)
            .map(|i| TrackKeyframeData {
                pose: Transform::from_translation(Vec3::X * i as f32),
                features: Vec::new(),
                world: Vec::new(),
                image: None,
                repeat_mm: (i == 0).then_some(1.5),
            })
            .collect();
        let file = ColourSessionFile::new(ColourSessionData {
            keyframes,
            repeat_seen: Some(20.0),
            repeat_provisional: None,
            camera: Some(camera().as_ref().clone()),
            locating: None,
        });
        let data = file.into_session().expect("version 1 is supported");
        assert_eq!(
            data.keyframes.len(),
            STORED_COLOUR_KEYFRAME_LIMIT,
            "only the newest ten actual references are stored"
        );
        assert_eq!(data.keyframes.first().unwrap().pose.translation.x, 490.0);
        assert_eq!(data.keyframes.last().unwrap().pose.translation.x, 499.0);
        assert_eq!(
            data.repeat_provisional,
            Some(1.5),
            "trimming pictures must not drop their stronger repeat evidence"
        );
        assert_eq!(data.repeat_seen, Some(20.0), "the durable mark is kept apart");

        let mut future = ColourSessionFile::new(ColourSessionData::default());
        future.version = ColourSessionFile::VERSION + 1;
        assert!(
            future.into_session().is_none(),
            "an unknown version falls back instead of being misread"
        );
    }

    #[test]
    fn stored_keyframes_recompute_the_repeat_self_test_and_check_the_real_jpeg_size() {
        let cam = camera();
        let ordinary = crate::features::blob_texture(900, 700, 3);
        let mut repeating = ordinary.clone();
        for (i, v) in repeating.data.iter_mut().enumerate() {
            *v = ordinary.data[i / 900 * 900 + i % 900 % 96];
        }
        let mut config = ColorTrackerConfig::colour_geometry();
        config.apply_joint();
        for (texture, want_repeat) in [(&ordinary, false), (&repeating, true)] {
            let (color, depth) = render_plane(&Transform::default(), texture, &cam);
            let mut tracker = ColorTracker::new(config.clone());
            tracker.estimate(&color, Some(&depth), &Transform::default());
            let stored = StoredColourKeyframe {
                jpeg: crate::keyframe::encode_rgb_jpeg(&color.image).expect("JPEG"),
                sensor_pose: Transform::default(),
                points: tracker.tracking_points(),
                camera: color.camera.as_ref().expect("calibrated").as_ref().clone(),
                width: color.image.width,
                height: color.image.height,
                repeat_mm: None,
            };
            assert!(!stored.points.is_empty());
            let built = tracker.keyframe_from_stored(&stored, &stored.camera, 0).expect("matching stored keyframe builds");
            assert_eq!(built.repeat_mm.is_some(), want_repeat, "the self-test is recomputed, not hardcoded");
            let mut restored = ColorTracker::new(config.clone());
            restored.restore_keyframes(vec![built]);
            // The rebuilt self-test is PROVISIONAL evidence (review point 4, run 3): it restores
            // the clearable mark, never the durable one-frame mark.
            assert_eq!(restored.repeat_provisional.is_some(), want_repeat, "the rebuilt one-frame evidence restores the provisional mark");
            assert_eq!(restored.repeat_seen.is_none(), true, "a rebuilt self-test never becomes durable evidence");
            if !want_repeat {
                // Evidence learned by the session's two-place test is not reproducible from the
                // JPEG alone; the saved mark survives and is never replaced by a weaker result.
                let marked = StoredColourKeyframe { repeat_mm: Some(12.0), ..stored.clone() };
                let built = tracker.keyframe_from_stored(&marked, &marked.camera, 0).expect("matching marked keyframe builds");
                assert_eq!(built.repeat_mm, Some(12.0), "the disk handover keeps the session mark");
            }
        }

        let tiny = scancraft_core::RgbImage { width: 4, height: 4, channels: 3, data: vec![0; 4 * 4 * 3] };
        let stored = StoredColourKeyframe {
            jpeg: crate::keyframe::encode_rgb_jpeg(&tiny).unwrap(),
            sensor_pose: Transform::default(),
            points: Vec::new(),
            camera: cam.as_ref().clone(),
            width: cam.width,
            height: cam.height,
            repeat_mm: None,
        };
        assert!(ColorTracker::new(config).keyframe_from_stored(&stored, &cam, 0).is_none(), "the decoded JPEG size must match too");
    }

    #[test]
    fn tracks_in_plane_motion_over_a_textured_plane() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let mut tracker = ColorTracker::default();
        let start = Transform::default();
        let (c0, d0) = render_plane(&start, &texture, &cam);
        assert!(tracker.estimate(&c0, Some(&d0), &start).is_none(), "nothing to match yet");
        tracker.accept(&start);
        assert_eq!(tracker.keyframe_count(), 1);

        // Slide along the plane (what ICP on a plane cannot see) and turn a little.
        let truth = Transform::from_rotation_translation(Quat::from_rotation_z(0.03), Vec3::new(9.0, 4.0, -6.0));
        let (c1, d1) = render_plane(&truth, &texture, &cam);
        let est = tracker.estimate(&c1, Some(&d1), &start).expect("tracks");
        let s = tracker.last_stats;
        let err_t = (est.translation - truth.translation).length();
        let err_r = est.rotation.angle_between(truth.rotation).to_degrees();
        assert!(err_t < 0.5 && err_r < 0.2, "error {err_t:.3} mm / {err_r:.3} deg, {s:?}");
        assert!(s.inliers > 100, "{s:?}");
    }

    #[test]
    fn duplicated_references_do_not_multiply_support() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let mut tracker = ColorTracker::default();
        let pose = Transform::default();
        let (image, depth) = render_plane(&pose, &texture, &cam);
        tracker.estimate(&image, Some(&depth), &pose);
        tracker.accept(&pose);
        tracker.estimate(&image, Some(&depth), &pose).unwrap();
        let first = tracker.last_stats;
        for _ in 0..2 {
            tracker.keyframes.push_back(tracker.keyframes[0].clone());
        }
        tracker.estimate(&image, Some(&depth), &pose).unwrap();
        assert_eq!(tracker.last_stats.matches, first.matches);
        assert_eq!(tracker.last_stats.inliers, first.inliers);
        assert!(!spatial_support(&[Vec2::ZERO, Vec2::ONE, Vec2::splat(0.5)]));
        assert!(spatial_support(&[Vec2::ZERO, Vec2::X, Vec2::Y]));
    }

    /// Composes `a` after `b` (world <- a <- b), as the pipeline's `compose`.
    fn compose(a: &Transform, b: &Transform) -> Transform {
        Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
    }

    /// The signed angle of a pose's rotation about the sensor's y axis (the view axis of the
    /// plane scene), degrees.
    fn angle_about_view(pose: &Transform) -> f32 {
        let q = pose.rotation;
        2.0 * q.y.atan2(q.w).to_degrees()
    }

    /// Runs the in-plane rolling scene: the scanner rolls about the view axis by `step_deg` per
    /// frame (the plane's texture turns in the image — a motion geometry on the plane cannot
    /// see), and after each estimate the final pose keeps `slide` of the correction from the
    /// previous final pose to the proposal (the simulated ICP slide). Feature count is capped at
    /// 60 so every estimate stays below `keyframe_min_inliers` — the live regime, where the
    /// legacy rule makes every accepted frame a keyframe. Returns the tracker, the proposals and
    /// the final poses (index 0 = frame 1, whose proposal is the geometry start).
    fn run_rolling_scene(config: ColorTrackerConfig, step_deg: f32, frames: u64, slide: f32) -> (ColorTracker, Vec<Transform>, Vec<Transform>) {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let mut config = config;
        config.features.max_features = 60;
        let mut tracker = ColorTracker::new(config);
        let mut final_pose = Transform::default();
        let mut proposals = Vec::new();
        let mut finals = Vec::new();
        for k in 1..=frames {
            let truth = Transform::from_rotation_translation(Quat::from_rotation_y(((k - 1) as f32 * step_deg).to_radians()), Vec3::ZERO);
            let (c, d) = render_plane(&truth, &texture, &cam);
            match tracker.estimate(&c, Some(&d), &final_pose) {
                Some(p) => {
                    let correction = compose(&p, &final_pose.inverse());
                    let kept = Transform::from_rotation_translation(correction.rotation.slerp(Quat::IDENTITY, 1.0 - slide), correction.translation * (1.0 - slide));
                    final_pose = compose(&final_pose, &kept);
                    tracker.accept(&final_pose);
                    proposals.push(p);
                }
                None => {
                    // No colour proposal yet (the first frame): geometry starts the map.
                    tracker.accept(&final_pose);
                    proposals.push(final_pose);
                }
            }
            finals.push(final_pose);
        }
        (tracker, proposals, finals)
    }

    /// S1's mechanism test: anchoring keyframes at the colour proposal must not inherit the
    /// final pose's slide, while the legacy anchoring does (the confirmed feedback loop).
    #[test]
    fn proposal_anchoring_does_not_inherit_icp_slide() {
        let (step_deg, frames) = (0.5f32, 40u64);
        let truth_at_40 = (frames - 1) as f32 * step_deg;
        // Legacy: the landmarks are baked at the final pose, the proposals inherit the lag and
        // fall further behind every frame.
        let (_, legacy_proposals, _) = run_rolling_scene(ColorTrackerConfig::default(), step_deg, frames, 0.5);
        let legacy_angle = angle_about_view(&legacy_proposals[(frames - 1) as usize]);
        println!("legacy: proposal angle at frame {frames} {legacy_angle:.2} deg (truth {truth_at_40:.2})");
        assert!(
            legacy_angle < 0.8 * truth_at_40,
            "legacy anchoring must show the defect: proposal {legacy_angle:.2} deg against truth {truth_at_40:.2} deg"
        );
        // Colour-geometry: the proposals stay absolute and the final pose's rate recovers.
        let (_, cg_proposals, cg_finals) = run_rolling_scene(ColorTrackerConfig::colour_geometry(), step_deg, frames, 0.5);
        let cg_angle = angle_about_view(&cg_proposals[(frames - 1) as usize]);
        println!("colour_geometry: proposal angle at frame {frames} {cg_angle:.2} deg (truth {truth_at_40:.2})");
        assert!(
            (cg_angle - truth_at_40).abs() < 0.3,
            "the proposal must stay absolute: {cg_angle:.2} deg against truth {truth_at_40:.2} deg"
        );
        let last = (frames - 1) as usize;
        let rate = (angle_about_view(&cg_finals[last]) - angle_about_view(&cg_finals[last - 20])) / 20.0;
        println!("colour_geometry: final-pose rate over the last 20 frames {rate:.3} deg/frame (truth {step_deg})");
        assert!(
            rate > 0.95 * step_deg && rate < 1.05 * step_deg,
            "the final-pose rate must recover: {rate:.3} deg/frame against truth {step_deg}"
        );
    }

    /// S1's agreement gate: in proposal-anchored mode a final pose 2 deg (pivot) off the
    /// proposal adds no keyframe; one 0.3 deg off does (when the frame otherwise earns one).
    #[test]
    fn proposal_anchor_refuses_a_final_pose_off_the_proposal() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let mut config = ColorTrackerConfig::colour_geometry();
        config.features.max_features = 60;
        let mut tracker = ColorTracker::new(config);
        let mut final_pose = Transform::default();
        let mut added = 0usize;
        // Roll 0.6 deg per frame; keyframes are forced every >= 1 deg of proposal step.
        for k in 1..=5u64 {
            let truth = Transform::from_rotation_translation(Quat::from_rotation_y(((k - 1) as f32 * 0.6).to_radians()), Vec3::ZERO);
            let (c, d) = render_plane(&truth, &texture, &cam);
            let Some(p) = tracker.estimate(&c, Some(&d), &final_pose) else {
                tracker.accept(&final_pose);
                added = tracker.keyframe_count();
                continue;
            };
            // Frame 4: a final pose 2 deg off the proposal must be refused. Frame 5: 0.3 deg off
            // must not be (the proposal has stepped >= 1 deg from the newest keyframe).
            let off_deg = if k == 4 { 2.0 } else if k == 5 { 0.3 } else { 0.0 };
            let off = Transform::from_rotation_translation(Quat::from_rotation_y(f32::to_radians(off_deg)), Vec3::ZERO);
            final_pose = compose(&p, &off);
            tracker.accept(&final_pose);
            if k == 4 {
                assert_eq!(tracker.last_accept.kind, AcceptKind::RefusedDeviation, "2 deg off the proposal must be refused");
                assert_eq!(tracker.keyframe_count(), added, "a refused frame adds no keyframe");
            }
            if k == 5 {
                assert!((tracker.last_accept.dev_deg - 0.3).abs() < 0.05, "frame 5 sits 0.3 deg off the proposal (dev {:.3})", tracker.last_accept.dev_deg);
                assert_eq!(tracker.last_accept.kind, AcceptKind::Forced, "0.3 deg off the proposal still earns its forced keyframe");
                assert_eq!(tracker.keyframe_count(), added + 1);
            }
            added = tracker.keyframe_count();
        }
        // And a 0.3 deg offset alone never trips the gate: frame 2/3 accepts sit 0 deg off.
        assert!(added >= 2, "the rolling scene must add keyframes ({added})");
    }

    /// Review finding F5: the proposal itself is never scored against geometry — only its
    /// distance to the final pose gates it — so a deliberately biased proposal just inside the
    /// gate would enter the map anchored at the bias. The gate must refuse a proposal biased
    /// beyond it (1.0 deg: inside the old 1.5 deg gate, outside the tightened 0.75 deg one) and
    /// admit one inside it (0.5 deg), anchoring the keyframe at the proposal.
    #[test]
    fn a_biased_proposal_beyond_the_gate_never_enters_the_map() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let mut config = ColorTrackerConfig::colour_geometry();
        config.features.max_features = 60;
        let mut tracker = ColorTracker::new(config);
        let mut final_pose = Transform::default();
        // Frames 1-3 roll 0.6 deg per frame and build the map (geometry start at 0 deg, a forced
        // keyframe at 1.2 deg), as in the gate test above.
        for k in 1..=3u64 {
            let truth = Transform::from_rotation_translation(Quat::from_rotation_y(((k - 1) as f32 * 0.6).to_radians()), Vec3::ZERO);
            let (c, d) = render_plane(&truth, &texture, &cam);
            match tracker.estimate(&c, Some(&d), &final_pose) {
                Some(p) => final_pose = p,
                None => {}
            }
            tracker.accept(&final_pose);
        }
        assert_eq!(tracker.keyframe_count(), 2, "keyframes at 0 and 1.2 deg");
        let before = tracker.keyframe_count();

        // Frame 4: the estimate is real, but the proposal is biased +1.0 deg about the world
        // image of the observation's pivot (so the pivot-distance deviation is exactly the
        // bias); the final pose is the unbiased proposal (geometry agrees with colour).
        let truth = Transform::from_rotation_translation(Quat::from_rotation_y(1.8f32.to_radians()), Vec3::ZERO);
        let (c, d) = render_plane(&truth, &texture, &cam);
        let p4 = tracker.estimate(&c, Some(&d), &final_pose).expect("tracks");
        let pivot = ColorTracker::pending_pivot(tracker.pending.as_ref().expect("pending observation")).expect("features with depth");
        let bias = |pose: &Transform, deg: f32| {
            let dq = Quat::from_rotation_y(deg.to_radians());
            let w = pose.transform_point3(pivot);
            Transform::from_rotation_translation((dq * pose.rotation).normalize(), dq * (pose.translation - w) + w)
        };
        let biased = bias(&p4, 1.0);
        let (dev_deg, dev_mm) = scancraft_slam::pivot_diff(&p4, &biased, pivot);
        assert!((dev_deg - 1.0).abs() < 0.01 && dev_mm < 0.01, "the bias must read as 1.0 deg / 0 mm at the pivot ({dev_deg:.3} / {dev_mm:.3})");
        tracker.proposal = Some(biased);
        tracker.accept(&p4);
        assert_eq!(tracker.last_accept.kind, AcceptKind::RefusedDeviation, "a proposal 1.0 deg off the final pose is beyond the 0.75 deg gate");
        assert_eq!(tracker.keyframe_count(), before, "a refused proposal adds no keyframe");
        assert!(
            tracker.keyframes.back().is_some_and(|k| k.pose.rotation.angle_between(biased.rotation).to_degrees() > 0.5),
            "the map must not hold the biased pose"
        );

        // Frame 5: a proposal biased +0.5 deg (inside the gate) is accepted and the keyframe is
        // anchored at the proposal, not at the final pose.
        let truth = Transform::from_rotation_translation(Quat::from_rotation_y(2.4f32.to_radians()), Vec3::ZERO);
        let (c, d) = render_plane(&truth, &texture, &cam);
        let p5 = tracker.estimate(&c, Some(&d), &p4).expect("tracks");
        let pivot5 = ColorTracker::pending_pivot(tracker.pending.as_ref().expect("pending observation")).expect("features with depth");
        let biased5 = {
            let dq = Quat::from_rotation_y(0.5f32.to_radians());
            let w = p5.transform_point3(pivot5);
            Transform::from_rotation_translation((dq * p5.rotation).normalize(), dq * (p5.translation - w) + w)
        };
        tracker.proposal = Some(biased5);
        tracker.accept(&p5);
        assert_eq!(tracker.last_accept.kind, AcceptKind::Forced, "a proposal 0.5 deg off the final pose is inside the gate");
        assert_eq!(tracker.keyframe_count(), before + 1);
        let stored = tracker.keyframes.back().expect("the new keyframe").pose;
        assert!(stored.rotation.angle_between(biased5.rotation).to_degrees() < 0.01, "the keyframe is anchored at the proposal");
        assert!(stored.rotation.angle_between(p5.rotation).to_degrees() > 0.4, "and not at the final pose");
    }

    /// S1's spaced forced keyframes: below the inlier floor a proposal 0.3 deg from the newest
    /// keyframe adds none (RefusedClose); one 1.2 deg away adds one.
    #[test]
    fn forced_keyframes_are_spaced_by_the_minimum_step() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let mut config = ColorTrackerConfig::colour_geometry();
        config.features.max_features = 60;
        let mut tracker = ColorTracker::new(config);
        let mut final_pose = Transform::default();
        // Frames at 0, 0.6, 1.2, 1.5, 2.4 deg: keyframes land at 0 (geometry start) and 1.2;
        // the 1.5 deg frame is 0.3 deg from the newest keyframe (refused), the 2.4 deg frame is
        // 1.2 deg away (added).
        for (k, angle) in [(1u64, 0.0f32), (2, 0.6), (3, 1.2), (4, 1.5), (5, 2.4)] {
            let truth = Transform::from_rotation_translation(Quat::from_rotation_y(angle.to_radians()), Vec3::ZERO);
            let (c, d) = render_plane(&truth, &texture, &cam);
            let Some(p) = tracker.estimate(&c, Some(&d), &final_pose) else {
                tracker.accept(&final_pose);
                continue;
            };
            final_pose = p;
            tracker.accept(&final_pose);
            match k {
                2 => assert_eq!(tracker.last_accept.kind, AcceptKind::RefusedClose, "0.6 deg step: too close"),
                3 => assert_eq!(tracker.last_accept.kind, AcceptKind::Forced, "1.2 deg step: forced keyframe"),
                4 => assert_eq!(tracker.last_accept.kind, AcceptKind::RefusedClose, "0.3 deg from the newest keyframe: refused"),
                5 => assert_eq!(tracker.last_accept.kind, AcceptKind::Forced, "1.2 deg from the newest keyframe: forced keyframe"),
                _ => {}
            }
        }
        assert_eq!(tracker.keyframe_count(), 3, "keyframes at 0, 1.2 and 2.4 deg");
        assert!(tracker.last_stats.inliers < 80, "the scene must stay in the low-inlier regime ({})", tracker.last_stats.inliers);
    }

    /// S1's depth-edge rejection: on a 60 mm depth step, features on the edge get no 3D point
    /// with `edge_reject_mm` set and keep one without; features away from the edge are
    /// untouched.
    #[test]
    fn depth_edges_give_no_point_when_edge_reject_is_set() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let (color, _) = render_plane(&Transform::default(), &texture, &cam);
        // A depth map with a 60 mm step across row 128 of the depth camera: the top half at
        // 300 mm, the bottom half at 360 mm. (A column-wise step would open a parallax gap in
        // the colour image — the colour camera sits 24 mm to the side — and no 3x3 neighbourhood
        // would mix the two depths; a row-wise step stays adjacent because the offset is in x.)
        let depth_k = PinholeIntrinsics { fx: 371.0, fy: 371.0, cx: 160.0, cy: 128.0 };
        let (dw, dh) = (320u32, 256u32);
        let mut raw = vec![0u16; (dw * dh) as usize];
        for v in 0..dh {
            for u in 0..dw {
                raw[(v * dw + u) as usize] = (if v < 128 { 300.0 } else { 360.0 } * 100.0) as u16;
            }
        }
        let depth = DepthMap::new(dw, dh, 0.01, raw).with_intrinsics(depth_k);
        let gray = downsample2(&to_gray(&color.image));
        let reg = DepthInColor::new(&depth, &cam.scaled(gray.width as u32, gray.height as u32), 100.0, 800.0, 2);
        let edge_cells = (0..reg.height)
            .flat_map(|y| (0..reg.width).map(move |x| (x, y)))
            .filter(|&(x, y)| reg.depth_range_at(Vec2::new(x as f32, y as f32)).is_some_and(|(lo, hi)| hi - lo > 8.0))
            .count();
        assert!(edge_cells > 50, "the step must show as depth edges ({edge_cells} cells)");

        let mut plain = ColorTrackerConfig::default();
        plain.min_depth_mm = 100.0;
        plain.max_depth_mm = 800.0;
        let obs_keep = ColorTracker::new(plain.clone()).observe(&color, &cam, Some(&depth), false, 0);
        let mut rejecting = plain;
        rejecting.edge_reject_mm = Some(8.0);
        let obs_drop = ColorTracker::new(rejecting).observe(&color, &cam, Some(&depth), false, 0);

        let mut edge_features = 0usize;
        let mut far_kept = 0usize;
        for ((f, keep), drop) in obs_keep.features.iter().zip(&obs_keep.points).zip(&obs_drop.points) {
            let on_edge = reg.depth_range_at(f.pos).is_some_and(|(lo, hi)| hi - lo > 8.0);
            if on_edge {
                edge_features += 1;
                assert!(keep.is_some(), "without edge_reject a feature on the step keeps its point");
                assert!(drop.is_none(), "with edge_reject a feature on the step gets no point");
            } else if drop.is_some() {
                far_kept += 1;
            }
        }
        assert!(edge_features > 0, "the texture must put features on the step");
        assert!(far_kept > 20, "features away from the step keep their points ({far_kept})");
        println!("depth edge: {edge_features} features on the step (dropped with edge_reject), {far_kept} away from it kept");
    }

    #[test]
    fn solves_small_linear_systems() {
        let mut a = [[0f64; 6]; 6];
        for (i, row) in a.iter_mut().enumerate() {
            row[i] = 2.0;
            row[(i + 1) % 6] = 0.5;
        }
        let x = [1.0, -2.0, 3.0, 0.5, 0.0, 4.0];
        let b: [f64; 6] = std::array::from_fn(|i| (0..6).map(|k| a[i][k] * x[k]).sum());
        let s = solve6(a, b).unwrap();
        assert!(s.iter().zip(x).all(|(a, b)| (a - b).abs() < 1e-9));
    }

    fn turned_object(on_object: usize, on_desk: usize) -> (Vec<Corr>, Transform, Vec3) {
        turned_object_by(3.0, on_object, on_desk)
    }

    /// Matches on the front of a 30 mm cylinder that turned by `deg`, and on the platter in front of
    /// it that did not; the true pose and the turn's centre.
    fn turned_object_by(deg: f32, on_object: usize, on_desk: usize) -> (Vec<Corr>, Transform, Vec3) {
        let cam = camera();
        let centre = Vec3::new(0.0, 220.0, 0.0);
        let turn = Quat::from_rotation_z(deg.to_radians());
        let truth = Transform::from_rotation_translation(turn, centre - turn * centre);
        let mut seed = 5u32;
        let mut noise = |amp: f32| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            ((seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 2.0 * amp
        };
        let mut corr = |world: Vec3, pose: &Transform, moved_px: f32| {
            let sensor = pose.rotation.inverse() * (world - pose.translation);
            let c = cam.sensor_to_color(sensor);
            // Features sit on a 2 px grid.
            let norm = Vec2::new(c.x / c.z + noise(1.0) / cam.intrinsics.fx, c.y / c.z + noise(1.0) / cam.intrinsics.fx);
            Corr { norm, sensor: Some(sensor + Vec3::new(noise(0.3), noise(0.3), noise(0.3))), world, keyframe: 0, moved_px, searched: false }
        };
        let mut corrs: Vec<Corr> = (0..on_object)
            .map(|i| {
                let a = -std::f32::consts::FRAC_PI_2 + (i as f32 * 0.618).fract() * 2.0 - 1.0;
                corr(centre + Vec3::new(30.0 * a.cos(), 30.0 * a.sin(), (i as f32 * 0.317).fract() * 60.0 - 30.0), &truth, deg * 5.0 / 3.0)
            })
            .collect();
        corrs.extend((0..on_desk).map(|i| corr(centre + Vec3::new((i % 10) as f32 * 4.0 - 18.0, -36.0 - (i / 10) as f32 * 4.0, -32.0), &Transform::default(), 0.0)));
        (corrs, truth, centre)
    }

    /// Features on a cylinder of 35 mm, standing every 9 degrees and 6 mm, each unlike the others or
    /// like the ones `repeat` columns further.
    fn print_on_a_cylinder(repeat: Option<usize>) -> (Vec<Feature>, Vec<Vec3>) {
        let mut seed = 77u64;
        let mut random = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let looks: Vec<[u64; 4]> = (0..15 * 8).map(|_| [random(), random(), random(), random()]).collect();
        (0..15 * 8)
            .map(|i| {
                let (column, row) = (i % 15, i / 15);
                let look = looks[row * 15 + repeat.map_or(column, |r| column % r)];
                let a = (column as f32 * 9.0).to_radians();
                let feature = Feature { pos: Vec2::new(column as f32, row as f32), angle: 0.0, score: 1.0, descriptor: look };
                (feature, Vec3::new(35.0 * a.cos(), 35.0 * a.sin(), row as f32 * 6.0))
            })
            .unzip()
    }

    #[test]
    fn a_print_that_repeats_is_noticed() {
        let (features, world) = print_on_a_cylinder(None);
        assert_eq!(repeat_distance(&features, &world), None);
        let (features, world) = print_on_a_cylinder(Some(3));
        let mm = repeat_distance(&features, &world).expect("every third column looks the same");
        // Three columns are 27 degrees, a chord of 16 mm.
        assert!((mm - 16.3).abs() < 1.0, "{mm} mm");
    }

    /// After frames that could not be placed the object has turned too far for the ordinary matching;
    /// near the foreseen pose there are enough matches again, and they give the true pose, not the
    /// foreseen one.
    #[test]
    fn matches_are_found_again_near_the_foreseen_pose() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let mut config = ColorTrackerConfig::colour_geometry();
        config.apply_joint();
        config.features.max_features = 150;
        // The plane tips about the image's vertical axis by `deg`, about a point on it.
        let tipped = |deg: f32| {
            let (turn, at) = (Quat::from_rotation_z(deg.to_radians()), Vec3::new(0.0, 300.0, 0.0));
            Transform::from_rotation_translation(turn, at - turn * at)
        };
        let matched = |foreseen: Option<Transform>| {
            let mut tracker = ColorTracker::new(config.clone());
            let start = Transform::default();
            let (c, d) = render_plane(&start, &texture, &cam);
            tracker.estimate(&c, Some(&d), &start);
            tracker.accept_joint(&start);
            let (c, d) = render_plane(&tipped(34.0), &texture, &cam);
            tracker.set_foreseen(foreseen);
            let pose = tracker.estimate(&c, Some(&d), &start);
            let right = tracker.last_corrs.iter().filter(|m| reprojection(&cam, &tipped(34.0), m).is_some_and(|r| r.length() * cam.intrinsics.fx < 4.0)).count();
            (right, pose)
        };
        let (alone, _) = matched(None);
        let (guided, pose) = matched(Some(tipped(33.0)));
        let off = pose.expect("a pose").rotation.angle_between(tipped(34.0).rotation).to_degrees();
        println!("right matches {alone} -> {guided}, {off:.2} deg off");
        assert!(guided >= alone + 15, "right matches {alone} -> {guided}");
        assert!(off < 0.3, "{off} degrees off");
    }

    /// A frame between, whose pose nothing decided, leads the search as the foreseen pose does - also when
    /// it was followed to a wrong place: only the keyframes place anything.
    #[test]
    fn a_frame_between_leads_the_matching_but_places_nothing() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let mut config = ColorTrackerConfig::colour_geometry();
        config.apply_joint();
        config.features.max_features = 150;
        let tipped = |deg: f32| {
            let (turn, at) = (Quat::from_rotation_z(deg.to_radians()), Vec3::new(0.0, 300.0, 0.0));
            Transform::from_rotation_translation(turn, at - turn * at)
        };
        let matched = |followed_to: Option<f32>| {
            let mut tracker = ColorTracker::new(config.clone());
            let start = Transform::default();
            let (c, d) = render_plane(&start, &texture, &cam);
            tracker.estimate(&c, Some(&d), &start);
            tracker.accept_joint(&start);
            let (c, d) = render_plane(&tipped(17.0), &texture, &cam);
            tracker.estimate(&c, Some(&d), &start);
            match followed_to {
                Some(deg) => tracker.keep_bridge(Some(&tipped(deg))),
                None => tracker.reject(),
            }
            let (c, d) = render_plane(&tipped(34.0), &texture, &cam);
            let pose = tracker.estimate(&c, Some(&d), &start);
            assert!(tracker.last_corrs.iter().all(|m| m.keyframe == tracker.keyframes[0].id));
            (tracker.last_corrs.iter().filter(|m| reprojection(&cam, &tipped(34.0), m).is_some_and(|r| r.length() * cam.intrinsics.fx < 4.0)).count(), pose)
        };
        let (alone, _) = matched(None);
        let (led, pose) = matched(Some(17.0));
        let off = pose.expect("a pose").rotation.angle_between(tipped(34.0).rotation).to_degrees();
        println!("right matches {alone} -> {led}, {off:.2} deg off");
        assert!(led >= alone + 15, "right matches {alone} -> {led}");
        assert!(off < 0.3, "{off} degrees off");
        let (misled, pose) = matched(Some(29.0));
        let off = pose.map_or(0.0, |p| p.rotation.angle_between(tipped(34.0).rotation).to_degrees());
        println!("misled: {misled} right matches, {off:.2} deg off");
        assert!(misled + 5 >= alone && off < 1.0, "{misled} right matches, {off} degrees off");
    }

    /// Matches on the static desk behind a turning object (as many as a fifth of the object's own)
    /// drag the legacy solve towards "no motion"; the robust one keeps the pose most matches
    /// agree on.
    #[test]
    fn robust_solve_is_not_dragged_by_static_matches() {
        let cam = camera();
        let (corrs, truth, centre) = turned_object(50, 10);
        let error = |robust_solve: bool| {
            let mut t = ColorTracker::new(ColorTrackerConfig { robust_solve, ..ColorTrackerConfig::default() });
            let pose = t.solve(&corrs, &cam, &Transform::default(), &mut ColorTrackStats::default()).expect("a pose");
            scancraft_slam::pivot_diff(&pose, &truth, centre).0
        };
        let (legacy, robust) = (error(false), error(true));
        println!("legacy {legacy:.2} deg, robust {robust:.2} deg");
        assert!(robust < 0.6, "robust solve {robust:.2} deg off");
        assert!(legacy > 2.0 * robust, "legacy solve {legacy:.2} deg off: this scene shows nothing");
    }

    /// Twice as many matches on the desk as on the object: the pose most agree on is the desk's. The
    /// matches that moved in the image have their own say; when the pose already rests on them,
    /// there is nothing to add.
    #[test]
    fn the_moved_matches_have_their_own_pose_when_the_desk_outvotes_them() {
        let cam = camera();
        let mut t = ColorTracker::new(ColorTrackerConfig { robust_solve: true, ..ColorTrackerConfig::default() });
        let off = |pose: &Transform, truth: &Transform, centre| scancraft_slam::pivot_diff(pose, truth, centre).0;

        let (corrs, truth, centre) = turned_object(30, 60);
        let pose = t.solve(&corrs, &cam, &Transform::default(), &mut ColorTrackStats::default()).expect("a pose");
        assert!(off(&pose, &truth, centre) > 2.0, "the desk does not win here: this scene shows nothing");
        let moving = t.moving_pose(&corrs, &cam, Some(&pose)).expect("the object's pose");
        assert!(off(&moving, &truth, centre) < 1.0, "{:.2} deg off", off(&moving, &truth, centre));

        let (corrs, truth, _) = turned_object(50, 10);
        assert!(t.moving_pose(&corrs, &cam, Some(&truth)).is_none());

        // After a small turn the still pose has the object's matches within the gate as well. It does not
        // rest on them: they are off by all they moved.
        let (corrs, truth, centre) = turned_object_by(1.2, 50, 40);
        let still = Transform::default();
        assert!(t.explained(&corrs, &cam, &still) == corrs.len(), "the turn is not small: this scene shows nothing");
        let moving = t.moving_pose(&corrs, &cam, Some(&still)).expect("the object's pose");
        assert!(off(&moving, &truth, centre) < 0.5, "{:.2} deg off", off(&moving, &truth, centre));
    }

    /// Continue Pass (build point 4 of the colour-s2 frame-time brief): the keyframes a session
    /// exports are the ones the next session's tracker matches against — a frame the old tracker
    /// tracked, the restored tracker tracks too, from the same keyframes.
    #[test]
    fn exported_keyframes_restore_into_a_tracker_that_tracks_the_same() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let mut config = ColorTrackerConfig::colour_geometry();
        config.apply_joint();
        let mut old = ColorTracker::new(config.clone());
        // Three frames of a slow slide, each accepted as the joint fit decided it.
        for mm in [0.0f32, 4.0, 8.0] {
            let pose = Transform::from_translation(Vec3::new(mm, 0.0, 0.0));
            let (c, d) = render_plane(&pose, &texture, &cam);
            old.estimate(&c, Some(&d), &pose);
            old.accept_joint(&pose);
        }
        assert!(old.keyframe_count() >= 1, "the slide left keyframes");
        let exported = old.export_session();
        assert_eq!(exported.keyframes.len(), old.keyframe_count());

        // The next session's tracker starts empty and takes the typed session back.
        let mut new = ColorTracker::new(config.clone());
        assert_eq!(new.keyframe_count(), 0);
        new.restore_session(exported);
        assert_eq!(new.keyframe_count(), old.keyframe_count());

        // A frame both trackers see: the restored one finds the same pose from the handed-over
        // keyframes as the old one does from its own.
        let pose = Transform::from_translation(Vec3::new(12.0, 0.0, 0.0));
        let (c, d) = render_plane(&pose, &texture, &cam);
        let led = Transform::from_translation(Vec3::new(8.0, 0.0, 0.0));
        let a = old.estimate(&c, Some(&d), &led).expect("the old tracker tracks");
        let b = new.estimate(&c, Some(&d), &led).expect("the restored tracker tracks");
        let off = |p: Transform| (p.translation - pose.translation).length();
        assert!(off(a) < 0.5 && off(b) < 0.5, "old {:.3} mm, restored {:.3} mm", off(a), off(b));
        assert!((a.translation - b.translation).length() < 0.05, "the same pose from the same keyframes");
    }
}
