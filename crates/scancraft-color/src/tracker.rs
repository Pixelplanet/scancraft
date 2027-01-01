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

use crate::features::{detect, match_features, Feature, FeatureConfig};
use crate::image_ops::{align_patch, blur3, downsample2, to_gray, Gray};
use crate::landmarks::{Landmark, Landmarks, Seen, View};
use crate::registration::DepthInColor;
use glam::{Quat, Vec2, Vec3};
use scancraft_core::{ColorCamera, ColorFrame, DepthMap, Transform};
use scancraft_slam::point_to_plane::PlaneTarget;
use std::collections::{HashSet, VecDeque};
use std::sync::Arc;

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
    /// Every landmark carries how sure its depth is, and its later sightings correct it
    /// (`false`, the default: all depths count as given). See [`scancraft_slam::landmark_depth`].
    pub landmark_depths: bool,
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
        self.landmark_depths = true;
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
            landmark_depths: false,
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

/// The picture-only part of a frame's colour observation: corners and descriptors found in the
/// half-resolution greyscale of the colour picture. Nothing but the picture and the detector
/// settings goes in, so a frame pool can find them ahead of the frame's turn
/// ([`ColorTracker::estimate_masked_prepared`]). The tracker uses them only when they were found
/// with the settings the frame needs ([`FrameFeatures::config`]); the part that needs depth, mask
/// and poses always happens on the frame's turn.
#[derive(Debug, Clone)]
pub struct FrameFeatures {
    pub features: Vec<Feature>,
    /// Feature positions at full colour resolution.
    pub pixels: Vec<Vec2>,
    /// Size of the half-resolution grey image the features were found in.
    pub gray_size: (usize, usize),
    /// The detector settings the features were found with.
    pub config: FeatureConfig,
}

impl FrameFeatures {
    /// Finds the features of `color`'s picture with `config`: greyscale, half resolution,
    /// corners, descriptors.
    pub fn of(color: &ColorFrame, config: &FeatureConfig) -> Self {
        let gray = downsample2(&to_gray(&color.image));
        let features = detect(&gray, config);
        // Half-resolution pixel x covers full-resolution pixels 2x and 2x + 1.
        let pixels = features.iter().map(|f| f.pos * 2.0 + Vec2::splat(0.5)).collect();
        Self { features, pixels, gray_size: (gray.width, gray.height), config: config.clone() }
    }
}

/// The detector settings a frame whose depth is cropped to the object is found with: twice the
/// features — cropping removes background queries, so more distinct features are sought on the
/// remaining surface without lowering the vote floor. This is before the state-dependent
/// threshold ([`cropped_low_threshold_config`]); the frame pool finds features ahead with these
/// settings ([`FrameFeatures`]), and the tracker uses them only when they match the settings the
/// frame needs ([`ColorTracker::detector_config`]).
pub fn cropped_features_config(base: &FeatureConfig) -> FeatureConfig {
    FeatureConfig { max_features: base.max_features.saturating_mul(2), ..base.clone() }
}

/// [`cropped_features_config`] with the halved threshold a frame short of inliers runs with
/// ([`ColorTracker::detector_config`]): the corners are sought more sensitively while the
/// tracking is weak.
pub fn cropped_low_threshold_config(base: &FeatureConfig) -> FeatureConfig {
    FeatureConfig { fast_threshold: (base.fast_threshold / 2).max(1), ..cropped_features_config(base) }
}

/// Features of one frame with their scanner-frame points (where depth exists).
#[derive(Debug, Clone)]
pub(crate) struct Observation {
    pub(crate) features: Vec<Feature>,
    /// Feature positions at full colour resolution.
    pub(crate) pixels: Vec<Vec2>,
    pub(crate) points: Vec<Option<Vec3>>,
    /// The smoothed half-resolution image, with [`ColorTrackerConfig::refine_matches`].
    image: Option<Arc<Gray>>,
    /// Nothing vouches for the feature's depth (with [`ColorTrackerConfig::landmark_depths`]).
    unsure: Vec<bool>,
}

#[derive(Debug, Clone)]
struct TrackKeyframe {
    /// Stable id (a counter, never reused): correspondence export refers to keyframes by id,
    /// not by their index in the deque (which shifts as old keyframes are dropped).
    id: u32,
    /// The sensor frame whose accepted pose placed this view. Used for partial take-back.
    /// `None` is a legacy, unknown-age view and is never retained by selective forgetting.
    frame_index: Option<u64>,
    pose: Transform,
    features: Vec<Feature>,
    world: Vec<Vec3>,
    image: Option<Arc<Gray>>,
    /// The landmark of every feature; empty without [`ColorTrackerConfig::landmark_depths`].
    landmarks: Vec<Landmark>,
    /// Its surface (world), which the next frames' landmarks are read against.
    surface: Option<Arc<PlaneTarget>>,
}

pub struct ColorTracker {
    pub config: ColorTrackerConfig,
    keyframes: VecDeque<TrackKeyframe>,
    /// See [`keep_print`](Self::keep_print).
    print: Option<Vec<std::sync::Arc<TrackKeyframe>>>,
    /// See [`remember_sides`](Self::remember_sides).
    sides: Option<Vec<Side>>,
    /// See [`stored_as`](Self::stored_as) and [`set_discarded_frames`](Self::set_discarded_frames).
    stored_as: Option<u64>,
    discarded_frames: HashSet<u64>,
    /// The remembered views the last estimate was matched with, after the keyframes.
    beside: Vec<Arc<TrackKeyframe>>,
    camera: Option<ColorCamera>,
    next_keyframe_id: u32,
    landmarks: Landmarks,
    /// The last estimate's correspondences and camera, for the joint fit's colour rows
    /// (stage S3; kept whether or not the estimate found a pose - brief item 1).
    last_corrs: Vec<Corr>,
    last_camera: Option<ColorCamera>,
    /// See [`scancraft_slam::ColourConstraints::moving`].
    moving: Option<Transform>,
    pending: Option<Observation>,
    /// Whether the pending frame's pose came from colour (only those may become keyframes).
    proposal: Option<Transform>,
    /// Consecutive frames without a colour pose.
    failures: usize,
    pub last_stats: ColorTrackStats,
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

/// Correspondence between a current feature and a keyframe world point.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Corr {
    /// Undistorted normalised image coordinates of the current feature.
    pub(crate) norm: Vec2,
    pub(crate) sensor: Option<Vec3>,
    /// Where the landmark lies as far as its sightings tell, and the surface point it was stored at.
    pub(crate) world: Vec3,
    pub(crate) surface: Vec3,
    /// Its viewing ray and depth uncertainty (see [`scancraft_slam::ColourObservation`]).
    ray: Vec3,
    depth_sigma: f32,
    /// The current feature, and the landmark it matched (with `landmark_depths`).
    query: usize,
    landmark: Option<Landmark>,
    /// Where that landmark's point is now, full-resolution px: beside the feature by what its feature
    /// was off when it was handed on.
    at: Vec2,
    /// Id of the keyframe the world point came from (for [`ColorTrackCounters::static_consistent_matches`]
    /// and the joint fit's colour rows).
    keyframe: u32,
    /// Image distance to the feature it matched in that keyframe, full-resolution pixels.
    moved_px: f32,
}

impl Corr {
    /// A match with a stored surface point taken as it is (no landmark, no uncertainty).
    pub(crate) fn plain(norm: Vec2, sensor: Option<Vec3>, world: Vec3) -> Self {
        Self { norm, sensor, world, surface: world, ray: Vec3::ZERO, depth_sigma: 0.0, query: 0, landmark: None, at: Vec2::ZERO, keyframe: 0, moved_px: 0.0 }
    }
}

// Require angular support in two directions. A single line of print can
// cover a wide bounding box but leave rotation about that line ambiguous.
pub(crate) fn spatial_support(points: &[Vec2]) -> bool {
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

impl ColorTracker {
    pub fn new(config: ColorTrackerConfig) -> Self {
        Self {
            config,
            keyframes: VecDeque::new(),
            print: None,
            sides: None,
            stored_as: None,
            discarded_frames: HashSet::new(),
            beside: Vec::new(),
            camera: None,
            next_keyframe_id: 0,
            landmarks: Landmarks::default(),
            last_corrs: Vec::new(),
            last_camera: None,
            moving: None,
            pending: None,
            proposal: None,
            failures: 0,
            last_stats: ColorTrackStats::default(),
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

    /// Can geometry bootstrap the first usable colour view? A blank image
    /// on a round object must still go through the joint ambiguity check.
    pub fn needs_colour_seed(&self, has_picture: bool) -> bool {
        if self.keyframes.is_empty() {
            return !has_picture || self.last_stats.features_with_depth >= self.config.min_inliers;
        }
        // A sparse first view can meet the storage minimum but supply too
        // few matches. Only retry with a better view before a second anchor.
        self.keyframes.len() == 1
            && has_picture
            && self.keyframes[0].features.len() < self.config.keyframe_min_inliers
            && self.last_stats.features_with_depth >= self.config.keyframe_min_inliers
            && self.last_stats.matches < self.config.min_inliers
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
            .map(|c| scancraft_slam::ColourObservation { world: c.world, norm: c.norm, sensor: c.sensor, keyframe: c.keyframe, moved_px: c.moved_px, ray: c.ray, depth_sigma: c.depth_sigma })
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
        })
    }

    /// The detector settings a frame's features are found with: the pass's own, widened when the
    /// depth is cropped to the object ([`cropped_features_config`]), with the lowered threshold
    /// ([`cropped_low_threshold_config`]) while a frame is short of inliers.
    fn detector_config(&self, cropped: bool) -> FeatureConfig {
        if !cropped {
            return self.config.features.clone();
        }
        if self.last_stats.inliers < self.config.keyframe_min_inliers && !self.keyframes.is_empty() {
            cropped_low_threshold_config(&self.config.features)
        } else {
            cropped_features_config(&self.config.features)
        }
    }

    /// The detector settings the next frame cropped to the object is found with, as things stand
    /// now. What a frame pool should search ahead with; a frame that turns out to need others is
    /// searched on its turn.
    pub fn next_cropped_config(&self) -> FeatureConfig {
        self.detector_config(true)
    }

    pub(crate) fn observe(&self, color: &ColorFrame, camera: &ColorCamera, depth: Option<&DepthMap>, cropped: bool, prepared: Option<FrameFeatures>) -> Observation {
        let detector = self.detector_config(cropped);
        // Features found ahead are used only when they were found with the settings this frame
        // needs; otherwise they are found here, exactly as without the pool, so the pose is the
        // in-place one either way.
        let found = match prepared {
            Some(p) if p.config == detector => p,
            // Found here, on the frame's own turn: without the pool, or because the prepared
            // features were found with other settings. The span names the in-place searches, so
            // a profile shows how many frames the pool covered.
            _ => {
                let _in_place = scancraft_core::prof::span("color.detect_in_place");
                FrameFeatures::of(color, &detector)
            }
        };
        let FrameFeatures { features, pixels, gray_size: (gray_w, gray_h), .. } = found;
        let mut unsure = vec![false; features.len()];
        let half = camera.scaled(gray_w as u32, gray_h as u32);
        let points = match depth {
            Some(d) if d.intrinsics.is_some() => {
                let reg = DepthInColor::new(d, &half, self.config.min_depth_mm, self.config.max_depth_mm, 2);
                // The point on the feature's own ray at the registered depth (the nearest depth
                // sample itself can be half a depth pixel to the side). With `edge_reject_mm`, a
                // feature on a depth discontinuity (its 3x3 neighbourhood spans more than that)
                // gets no 3D point: at the object's silhouette the desk would otherwise take the
                // object's depth through the foreground-wins z-buffer. Dropped with
                // `require_depth`, 2D-only otherwise — so the rejection is applied only without
                // `require_depth` (review finding F4: under `require_depth` it dropped silhouette
                // features outright and cost cropped passes most of their colour estimates).
                if self.config.landmark_depths {
                    for (u, f) in unsure.iter_mut().zip(&features) {
                        *u = reg.near_gap(f.pos, GAP_REACH, GAP_STEP_MM);
                    }
                }
                let edge_mm = if cropped { None } else { self.config.edge_reject_mm };
                features.iter().zip(&pixels).map(|(f, px)| {
                    let z = if self.config.surface_depth { reg.surface_depth_at(f.pos, &half) } else { reg.depth_at(f.pos) };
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
        let image = self.config.refine_matches.then(|| Arc::new(blur3(&downsample2(&to_gray(&color.image)))));
        Observation { features, pixels, points, image, unsure }
    }

    /// Estimates the sensor pose (world <- scanner frame) of `color` + `depth` from feature
    /// matches against the tracking keyframes. `predicted` (e.g. the last accepted pose) is only
    /// used to pick the refinement's start if RANSAC has too few 3D-3D matches. The frame is kept
    /// so [`accept`](Self::accept) can turn it into a keyframe.
    pub fn estimate(&mut self, color: &ColorFrame, depth: Option<&DepthMap>, predicted: &Transform) -> Option<Transform> {
        self.estimate_masked(color, depth, predicted, false)
    }

    /// With a cropped capture volume, a query without depth may belong to the desk.
    pub fn estimate_masked(&mut self, color: &ColorFrame, depth: Option<&DepthMap>, predicted: &Transform, require_depth: bool) -> Option<Transform> {
        self.estimate_masked_prepared(color, depth, predicted, require_depth, None)
    }

    /// [`estimate_masked`](Self::estimate_masked) with the picture-only part of the observation
    /// already found (`prepared`, by a frame pool ahead of the frame's turn). It is used only when
    /// it was found with the detector settings this frame needs ([`FrameFeatures::config`]);
    /// otherwise the features are found here, so the pose is bit-for-bit the in-place one.
    pub fn estimate_masked_prepared(&mut self, color: &ColorFrame, depth: Option<&DepthMap>, predicted: &Transform, require_depth: bool, prepared: Option<FrameFeatures>) -> Option<Transform> {
        let camera = color.camera.as_deref()?;
        let camera = if (camera.width, camera.height) == (color.image.width, color.image.height) {
            camera.clone()
        } else {
            camera.scaled(color.image.width, color.image.height)
        };
        let obs = self.observe(color, &camera, depth, require_depth, prepared);
        self.camera = self.print.is_some().then(|| camera.clone());
        let mut stats = ColorTrackStats {
            features: obs.features.len(),
            features_with_depth: obs.points.iter().flatten().count(),
            keyframes: self.keyframes.len(),
            ..Default::default()
        };

        // A feature matched to the same landmark in three views still gives one
        // observation. Prefer the lowest descriptor distance (see `older_match_margin`), newest
        // view on ties.
        let mut best: Vec<Option<(u32, usize, usize)>> = vec![None; obs.features.len()];
        self.stored_as = None;
        self.beside = self.old_sides_near(predicted, Self::pending_pivot(&obs));
        let first_kf = self.keyframes.len().saturating_sub(self.config.match_keyframes);
        for ki in (first_kf..self.keyframes.len()).rev().chain(self.keyframes.len()..self.keyframes.len() + self.beside.len()) {
            let kf = self.view(ki);
            for (qi, ti, d) in match_features(&obs.features, &kf.features, self.config.max_hamming, self.config.ratio, |_, _| true) {
                if (!require_depth || obs.points[qi].is_some()) && best[qi].is_none_or(|(old, _, _)| d < old + self.config.older_match_margin) {
                    best[qi] = Some((best[qi].map_or(d, |(o, _, _)| o.min(d)), ti, ki));
                }
            }
        }
        let k = camera.intrinsics;
        let mut corrs = Vec::new();
        for (qi, hit) in best.into_iter().enumerate() {
            let Some((_, ti, ki)) = hit else { continue };
            let kf = self.view(ki);
            let surface = kf.world[ti];
            let mut landmark = kf.landmarks.get(ti).copied();
            let (offset, depth_sigma) = landmark.map_or((0.0, 0.0), |l| self.landmarks.belief(&l));
            let ray = landmark.map_or(Vec3::ZERO, |l| l.ray);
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
            let point = px + landmark.map_or(Vec2::ZERO, |l| l.beside);
            // As seen from this frame's feature, should it become the landmark's in a new keyframe.
            landmark.iter_mut().for_each(|l| l.beside = point - obs.pixels[qi]);
            corrs.push(Corr {
                norm: Vec2::new(x, y),
                sensor: obs.points[qi],
                world: surface + ray * offset,
                surface,
                ray,
                depth_sigma,
                query: qi,
                landmark,
                keyframe: kf.id,
                moved_px,
                at: point,
            });
        }
        stats.matches = corrs.len();
        // Stage S3: keep the matches for the joint fit's colour rows (with or without a pose).
        self.last_corrs = corrs.clone();
        self.last_camera = Some(camera.clone());
        self.pending = Some(obs);
        self.counters.estimates += 1;

        let pose = self.solve(&corrs, &camera, predicted, &mut stats);
        self.last_stats = stats;
        self.proposal = pose;
        self.moving = self.config.robust_solve.then(|| self.moving_pose(&corrs, &camera, pose.as_ref())).flatten();
        self.failures = if pose.is_some() { 0 } else { self.failures + 1 };
        pose
    }

    fn solve(&mut self, corrs: &[Corr], camera: &ColorCamera, predicted: &Transform, stats: &mut ColorTrackStats) -> Option<Transform> {
    let _prof = scancraft_core::prof::span("color.solve");
        if corrs.len() < self.config.min_inliers {
            return None;
        }
        let f = camera.intrinsics.fx;
        let px_tol = self.config.inlier_px / f;
        let pose = if self.config.robust_solve {
            let with_depth: Vec<(Vec3, Vec3)> = corrs.iter().filter_map(|c| c.sensor.map(|s| (s, c.surface))).collect();
            solve_robust(corrs, &with_depth, camera, self.config.ransac_iterations, px_tol)?
        } else {
            fit_pose(&self.config, corrs, camera, Some(predicted))?
        };
        let mut locations = Vec::new();
        let mut sum_sq = 0.0;
        for c in corrs {
            if let Some(r) = reprojection(camera, &pose, c).filter(|r| r.length() < px_tol) {
                if c.sensor.is_some_and(|s| (pose.rotation * s + pose.translation).distance(c.surface) <= self.config.inlier_mm) {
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
            let (near, near_moved) = (self.explained(corrs, camera, pose), self.explained(&moved, camera, pose));
            if 2 * near_moved >= near {
                return None;
            }
        }
        let pairs: Vec<(Vec3, Vec3)> = moved.iter().filter_map(|c| c.sensor.map(|s| (s, c.surface))).collect();
        solve_robust(&moved, &pairs, camera, self.config.ransac_iterations, self.config.inlier_px / camera.intrinsics.fx)
    }

    /// Matches within the inlier gate of `pose`.
    fn explained(&self, corrs: &[Corr], camera: &ColorCamera, pose: &Transform) -> usize {
        let tol = self.config.inlier_px / camera.intrinsics.fx;
        corrs.iter().filter(|c| reprojection(camera, pose, c).is_some_and(|r| r.length() < tol)).count()
    }

    /// Reuse the measured corners before accept consumes this frame.
    pub fn pending_corners(&self) -> impl Iterator<Item = (Vec2, Vec3)> + '_ {
        self.pending.iter().flat_map(|o| o.pixels.iter().zip(&o.points))
            .filter_map(|(px, p)| Some((*px, (*p)?)))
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
    ///
    /// Compatibility wrapper for callers without a sensor frame index. A selective
    /// [`forget_from`](Self::forget_from) drops these untagged views rather than risk keeping a
    /// view from the forgotten suffix.
    pub fn accept(&mut self, pose: &Transform) {
        self.accept_inner(None, pose);
    }

    /// [`accept`](Self::accept), tagged with the accepted sensor `frame_index` so a partial
    /// take-back can retain exactly the views placed before its first forgotten frame.
    pub fn accept_frame(&mut self, frame_index: u64, pose: &Transform) {
        self.accept_inner(Some(frame_index), pose);
    }

    fn accept_inner(&mut self, frame_index: Option<u64>, pose: &Transform) {
        let Some(obs) = self.pending.take() else {
            self.last_accept = AcceptEvent { kind: AcceptKind::NoPending, dev_deg: f32::NAN, dev_mm: f32::NAN };
            return;
        };
        self.remember_print(&obs, pose, frame_index);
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
            self.accept_at_proposal(frame_index, obs, dev, event);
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
        self.remember_side(&obs, pose, frame_index);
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
        let (features, world): (Vec<Feature>, Vec<Vec3>) =
            obs.features.iter().zip(&obs.points).filter_map(|(f, p)| p.map(|p| (*f, pose.transform_point3(p)))).unzip();
        if features.len() < self.config.min_inliers {
            self.counters.refused_weak += 1;
            self.last_accept = event(AcceptKind::RefusedWeak);
            return;
        }
        let forced = self.last_stats.inliers < self.config.keyframe_min_inliers && !self.keyframes.is_empty() && !far_from_all;
        self.keyframes.push_back(TrackKeyframe { id: self.next_keyframe_id, frame_index, pose: *pose, features, world, image: obs.image, landmarks: Vec::new(), surface: None });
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
    fn accept_at_proposal(&mut self, frame_index: Option<u64>, obs: Observation, dev: (f32, f32), event: impl Fn(AcceptKind) -> AcceptEvent) {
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
        self.store_spaced(frame_index, obs, q, &[], &[], inliers, event);
    }

    /// [`accept`](Self::accept) for a pose the joint colour + geometry fit found and the
    /// tracker's evidence decided: the keyframe is anchored at that pose. It rests on this
    /// frame's colour matches as much as the proposal does, and on the surface as well, so the
    /// proposal's own error (a degree or more from 20-30 matches) does not go into the map. No
    /// restart: the map is never replaced, every keyframe in it was placed on evidence.
    ///
    /// The frame's matches also say how deep their landmarks lie, judged against its `surface` (points
    /// and normals, scanner frame) and each other.
    pub fn accept_joint(&mut self, pose: &Transform, surface: &[(Vec3, Vec3)]) {
        self.accept_joint_inner(None, pose, surface);
    }

    /// [`accept_joint`](Self::accept_joint), tagged with the accepted sensor `frame_index` for
    /// selective partial take-back. The untagged compatibility wrapper above drops its views on
    /// a selective forget because their age is unknown.
    pub fn accept_joint_frame(&mut self, frame_index: u64, pose: &Transform, surface: &[(Vec3, Vec3)]) {
        self.accept_joint_inner(Some(frame_index), pose, surface);
    }

    fn accept_joint_inner(&mut self, frame_index: Option<u64>, pose: &Transform, surface: &[(Vec3, Vec3)]) {
        let Some(obs) = self.pending.take() else {
            self.last_accept = AcceptEvent::default();
            return;
        };
        let known = if self.config.landmark_depths { self.read_landmarks(pose, surface, obs.features.len()) } else { Vec::new() };
        let dev = match (self.proposal, Self::pending_pivot(&obs)) {
            (Some(q), Some(p)) => scancraft_slam::pivot_diff(pose, &q, p),
            _ => (f32::NAN, f32::NAN),
        };
        // The colour pose's own inliers may be the desk's.
        let inliers = self.last_camera.as_ref().map_or(0, |camera| self.explained(&self.last_corrs, camera, pose));
        self.store_spaced(frame_index, obs, *pose, surface, &known, inliers, |kind| AcceptEvent { kind, dev_deg: dev.0, dev_mm: dev.1 });
    }

    /// Notes what the matches of a frame placed at `pose` say about the depth of their landmarks.
    /// Returns, per feature, the landmark it is a sighting of.
    fn read_landmarks(&mut self, pose: &Transform, surface: &[(Vec3, Vec3)], features: usize) -> Vec<Option<Landmark>> {
        let _span = scancraft_core::prof::span("color.landmarks");
        let mut again = vec![None; features];
        let Some(camera) = self.last_camera.as_ref() else { return again };
        let seen: Vec<Seen> = self.last_corrs.iter().filter_map(|c| Some(Seen { query: c.query, landmark: c.landmark?, at: c.at })).collect();
        let tol = self.config.inlier_px / camera.intrinsics.fx;
        for c in self.last_corrs.iter().filter(|c| reprojection(camera, pose, c).is_some_and(|r| r.length() < tol)) {
            again[c.query] = c.landmark;
        }
        let eye = camera.color_to_sensor(Vec3::ZERO);
        let worth = |k: &TrackKeyframe| Landmarks::worth(&k.landmarks, k.pose.transform_point3(eye), &seen, pose.transform_point3(eye));
        let view = self.keyframes.iter().map(|k| (worth(k), k)).filter(|(w, _)| *w > 0.0).max_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((_, k)) = view {
            // Half-resolution pixel x covers full-resolution pixels 2x and 2x + 1.
            let pixels = k.features.iter().map(|f| f.pos * 2.0 + Vec2::splat(0.5)).collect();
            for query in self.landmarks.read(camera, pose, surface, &seen, &View { landmarks: &k.landmarks, world: &k.world, pixels, surface: k.surface.as_deref() }) {
                again[query] = None;
            }
        }
        again
    }

    /// Adds `obs`, with the surface `points` and the landmarks its features are `known` to show, as a
    /// keyframe at `q` (which explains `inliers` matches) when it sees new ground or, below the inlier
    /// floor, moved far enough from the newest keyframe.
    fn store_spaced(&mut self, frame_index: Option<u64>, obs: Observation, q: Transform, points: &[(Vec3, Vec3)], known: &[Option<Landmark>], inliers: usize, event: impl Fn(AcceptKind) -> AcceptEvent) {
        self.remember_side(&obs, &q, frame_index);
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
        let (features, world): (Vec<Feature>, Vec<Vec3>) =
            obs.features.iter().zip(&obs.points).filter_map(|(f, p)| p.map(|p| (*f, q.transform_point3(p)))).unzip();
        if features.len() < self.config.min_inliers {
            self.counters.refused_weak += 1;
            self.last_accept = event(AcceptKind::RefusedWeak);
            return;
        }
        let forced = low_inliers && !self.keyframes.is_empty() && !far_from_all;
        let (mut landmarks, mut surface) = (Vec::new(), None);
        if let Some(camera) = self.last_camera.as_ref().filter(|_| self.config.landmark_depths) {
            let eye = q.transform_point3(camera.color_to_sensor(Vec3::ZERO));
            let axis = q.rotation * (camera.color_to_sensor(Vec3::Z) - camera.color_to_sensor(Vec3::ZERO));
            let of: Vec<usize> = (0..obs.points.len()).filter(|&i| obs.points[i].is_some()).collect();
            let known: Vec<Option<Landmark>> = of.iter().map(|&i| known.get(i).copied().flatten()).collect();
            let unsure: Vec<bool> = of.iter().map(|&i| obs.unsure[i]).collect();
            landmarks = self.landmarks.store(eye, axis, &world, &unsure, &known);
            let (points, normals): (Vec<Vec3>, Vec<Vec3>) = points.iter().map(|(p, n)| (q.transform_point3(*p), q.rotation * *n)).unzip();
            surface = (!points.is_empty()).then(|| Arc::new(PlaneTarget::new(points, normals)));
        }
        self.keyframes.push_back(TrackKeyframe { id: self.next_keyframe_id, frame_index, pose: q, features, world, image: obs.image, landmarks, surface });
        self.next_keyframe_id += 1;
        while self.keyframes.len() > self.config.max_keyframes {
            self.keyframes.pop_front();
        }
        if self.config.landmark_depths {
            self.landmarks.keep_only(self.keyframes.iter().flat_map(|k| k.landmarks.iter()));
        }
        self.counters.added += 1;
        if forced {
            self.counters.forced_low_inliers += 1;
        }
        self.last_accept = event(if forced { AcceptKind::Forced } else { AcceptKind::Added });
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

    /// From now on keeps the printed points of every side of the object that is seen, however long
    /// ago ([`KnownPrint`]). The keyframes above are only the last few, and go after a loss.
    pub fn keep_print(&mut self) {
        self.print.get_or_insert_default();
    }

    fn remember_print(&mut self, obs: &Observation, pose: &Transform, frame_index: Option<u64>) {
        let Some(print) = self.print.as_mut().filter(|p| p.len() < PRINT_VIEWS) else { return };
        if !print.iter().any(|v| same_side(&v.pose, pose)) {
            print.push(view_of(obs, pose, frame_index, None));
        }
    }

    /// From now on remembers a view of every side a stored frame showed ([`stored_as`](Self::stored_as)),
    /// also while the pass is lost. After a return ([`reset_at_observation`](Self::reset_at_observation))
    /// the nearest of them are matched beside the keyframes, which start again from one picture: chained
    /// from that one alone, the poses drifted up to 4.4 degrees on a recorded pass that had come back
    /// right.
    ///
    /// The views outlive [`reset`](Self::reset); [`forget_sides`](Self::forget_sides) ends them with
    /// the model they belong to.
    pub fn remember_sides(&mut self) {
        self.sides.get_or_insert_default();
    }

    /// How many sides are remembered; `None` without [`remember_sides`](Self::remember_sides).
    pub fn sides(&self) -> Option<usize> {
        self.sides.as_ref().map(Vec::len)
    }

    /// The picture of the last estimate is stored in the model as `frame`. The side it shows is
    /// remembered when the map accepts the picture: one it refuses is no evidence of a place.
    pub fn stored_as(&mut self, frame: u64) {
        self.stored_as = Some(frame);
    }

    /// The stored frames that do not count now (discarded ones): the sides they showed do not either.
    pub fn set_discarded_frames(&mut self, frames: HashSet<u64>) {
        self.discarded_frames = frames;
    }

    /// The model the remembered views belong to is gone.
    pub fn forget_sides(&mut self) {
        if let Some(sides) = &mut self.sides {
            sides.clear();
        }
        self.discarded_frames.clear();
        self.beside.clear();
    }

    /// Remembers what the map just accepted at `pose`.
    fn remember_side(&mut self, obs: &Observation, pose: &Transform, frame_index: Option<u64>) {
        let (Some(frame), Some(sides)) = (self.stored_as.take(), self.sides.as_mut()) else { return };
        let counts = |s: &Side| !self.discarded_frames.contains(&s.frame);
        if obs.points.iter().flatten().count() < self.config.min_inliers || sides.iter().any(|s| counts(s) && same_side(&s.view.pose, pose)) {
            return;
        }
        if sides.len() >= SIDE_VIEWS {
            // Full: a side that does not count now makes room.
            let Some(i) = sides.iter().position(|s| !counts(s)) else { return };
            sides.remove(i);
        }
        sides.push(Side { frame, old: false, view: view_of(obs, pose, frame_index, obs.image.clone()) });
    }

    /// The remembered views from before the last return that show what the picture does when it is
    /// taken from `pose`, nearest first. `looks_at` is the middle of what the picture shows, in the
    /// scanner's frame.
    fn old_sides_near(&self, pose: &Transform, looks_at: Option<Vec3>) -> Vec<Arc<TrackKeyframe>> {
        let (Some(sides), Some(looks_at)) = (&self.sides, looks_at) else { return Vec::new() };
        let mut near: Vec<_> = sides
            .iter()
            .filter(|s| s.old && !self.discarded_frames.contains(&s.frame))
            .filter_map(|s| {
                let (deg, mm) = scancraft_slam::pivot_diff(&s.view.pose, pose, looks_at);
                (deg < SIDE_NEAR.0 && mm < SIDE_NEAR.1).then(|| (deg / SIDE_NEAR.0 + mm / SIDE_NEAR.1, &s.view))
            })
            .collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        near.into_iter().take(SIDES_BESIDE).map(|(_, v)| v.clone()).collect()
    }

    /// The `i`-th view of the last estimate: a keyframe or, after those, a remembered side.
    fn view(&self, i: usize) -> &TrackKeyframe {
        self.keyframes.get(i).unwrap_or_else(|| &self.beside[i - self.keyframes.len()])
    }

    /// What was printed where on the sides seen so far, and what the frame of the last estimate
    /// shows.
    pub fn known_print(&self) -> Option<KnownPrint> {
        let _s = scancraft_core::prof::span("color.known_print");
        let (views, obs) = (self.print.as_ref().filter(|v| !v.is_empty())?, self.pending.as_ref()?);
        let camera = self.camera.clone()?;
        let mut cells = std::collections::HashMap::<_, Vec<_>>::new();
        for ((f, px), _) in obs.features.iter().zip(&obs.pixels).zip(&obs.points).filter(|(_, p)| p.is_some()) {
            cells.entry(print_cell(*px)).or_default().push((*px, f.descriptor));
        }
        Some(KnownPrint { views: views.clone(), camera, cells })
    }

    /// Drops the frame of the last estimate (it was not accepted).
    pub fn reject(&mut self) {
        self.pending = None;
    }

    /// Forgets colour views placed at sensor `first_frame_index` and later, retaining the views
    /// before it. Keyframe and landmark ids, diagnostic counters and configuration are conserved;
    /// in particular, a new view never reuses an id exported before the take-back.
    ///
    /// Everything derived from the last estimate or accepted suffix frame is cleared, so no pending
    /// observation, proposal or correspondence can reintroduce a forgotten pose. Landmark depth
    /// readings are aggregates without frame tags: tracks used by retained views keep their ids and
    /// original uncertainty, but their readings are reset rather than letting suffix sightings
    /// contaminate the retained map ([`Landmarks::prune_and_reset_readings`]).
    pub fn forget_from(&mut self, first_frame_index: u64) {
        self.keyframes.retain(|k| k.frame_index.is_some_and(|index| index < first_frame_index));
        if let Some(print) = &mut self.print {
            print.retain(|k| k.frame_index.is_some_and(|index| index < first_frame_index));
        }
        // The window of the last views may have held only forgotten ones: the printed views of
        // earlier sides are older than the cut, so the newest of them stand in.
        if self.keyframes.is_empty() {
            if let Some(print) = &self.print {
                let from = print.len().saturating_sub(self.config.max_keyframes);
                for view in &print[from..] {
                    self.keyframes.push_back(TrackKeyframe { id: self.next_keyframe_id, ..(**view).clone() });
                    self.next_keyframe_id += 1;
                }
            }
        }
        self.landmarks.prune_and_reset_readings(self.keyframes.iter().flat_map(|k| k.landmarks.iter()));
        self.camera = None;
        self.last_corrs.clear();
        self.last_camera = None;
        self.moving = None;
        self.pending = None;
        self.proposal = None;
        self.failures = 0;
        self.last_stats = ColorTrackStats::default();
        self.last_accept = AcceptEvent::default();
    }

    /// The current frame's corners and calibration are independent of the
    /// failed local solve. Reuse them without carrying over any matches. The sides remembered so
    /// far guide the next estimates ([`remember_sides`](Self::remember_sides)).
    pub fn reset_at_observation(&mut self) -> bool {
        let pending = self.pending.take();
        let camera = self.last_camera.take();
        self.reset();
        for side in self.sides.iter_mut().flatten() {
            side.old = true;
        }
        self.pending = pending;
        self.last_camera = camera;
        self.pending.is_some()
    }

    /// Starts the map over in the same model ([`forget_sides`](Self::forget_sides) for a new one).
    pub fn reset(&mut self) {
        self.keyframes.clear();
        if let Some(print) = &mut self.print {
            print.clear();
        }
        self.landmarks = Landmarks::default();
        self.proposal = None;
        self.failures = 0;
        self.last_stats = ColorTrackStats::default();
        self.pending = None;
        self.last_corrs = Vec::new();
        self.last_camera = None;
        self.moving = None;
    }
}

/// A side of the part the pass has seen ([`ColorTracker::remember_sides`]).
#[derive(Clone)]
struct Side {
    /// The stored frame that showed it.
    frame: u64,
    /// From before the last return.
    old: bool,
    view: Arc<TrackKeyframe>,
}

fn same_side(a: &Transform, b: &Transform) -> bool {
    a.translation.distance(b.translation) < PRINT_STEP.1 && a.rotation.angle_between(b.rotation) < PRINT_STEP.0
}

fn view_of(obs: &Observation, pose: &Transform, frame_index: Option<u64>, image: Option<Arc<Gray>>) -> Arc<TrackKeyframe> {
    let (features, world): (Vec<Feature>, Vec<Vec3>) =
        obs.features.iter().zip(&obs.points).filter_map(|(f, p)| p.map(|p| (*f, pose.transform_point3(p)))).unzip();
    Arc::new(TrackKeyframe { pose: *pose, features, world, id: u32::MAX, frame_index, image, landmarks: Vec::new(), surface: None })
}

/// Most views of [`ColorTracker::remember_sides`]: a turn takes about 45, each with its picture of
/// a third of a megabyte.
const SIDE_VIEWS: usize = 120;
/// How many of them guide an estimate, and how far off they may be: degrees, and the millimetres
/// what the picture shows has moved (a colour picture shows about 200 mm).
const SIDES_BESIDE: usize = 2;
const SIDE_NEAR: (f32, f32) = (20.0, 100.0);

/// Views kept by [`ColorTracker::keep_print`], and how far they are apart (radians, mm).
const PRINT_VIEWS: usize = 400;
const PRINT_STEP: (f32, f32) = (0.14, 25.0);
/// How far from its place on the picture a printed point is looked for (full-resolution pixels).
const PRINT_PX: f32 = 12.0;
/// Bits (of 256) by which it may look different there. By chance, 0.2 % of the points find one that near;
/// at 64 bits it was 2.5 %.
const PRINT_HAMMING: u32 = 40;
/// Views that say what is printed on the side in view: at most this many, and at most 12 degrees off
/// (cosine). From further away even the right print was found too seldom.
const PRINT_NEAR: (usize, f32) = (3, 0.978);

fn print_cell(px: Vec2) -> (i32, i32) {
    ((px.x / PRINT_PX).floor() as i32, (px.y / PRINT_PX).floor() as i32)
}

/// Tells a place on the object from one that has the same shape but another print.
#[derive(Clone)]
pub struct KnownPrint {
    views: Vec<std::sync::Arc<TrackKeyframe>>,
    camera: ColorCamera,
    /// The frame's features on the object.
    cells: std::collections::HashMap<(i32, i32), Vec<(Vec2, [u64; 4])>>,
}

impl KnownPrint {
    /// How many printed points of this side would be on the picture if the scanner were at `pose`,
    /// and how many of them are there. None are expected on a side not seen from there yet.
    pub fn at(&self, pose: &Transform) -> (usize, usize) {
        let ahead = pose.rotation * Vec3::Y;
        let mut near: Vec<_> = self.views.iter().map(|v| (ahead.dot(v.pose.rotation * Vec3::Y), v)).filter(|(c, _)| *c > PRINT_NEAR.1).collect();
        near.sort_by(|a, b| b.0.total_cmp(&a.0));
        let to_sensor = pose.inverse();
        let (mut expected, mut found) = (0, 0);
        for (_, view) in near.into_iter().take(PRINT_NEAR.0) {
            for (f, world) in view.features.iter().zip(&view.world) {
                let Some((px, _)) = self.camera.project_sensor(to_sensor.transform_point3(*world)) else { continue };
                if px.x < 0.0 || px.y < 0.0 || px.x >= self.camera.width as f32 || px.y >= self.camera.height as f32 {
                    continue;
                }
                expected += 1;
                let (cx, cy) = print_cell(px);
                found += usize::from(
                    (-1..=1)
                        .flat_map(|dy| (-1..=1).map(move |dx| (cx + dx, cy + dy)))
                        .filter_map(|c| self.cells.get(&c))
                        .flatten()
                        .any(|(p, d)| p.distance(px) <= PRINT_PX && crate::features::hamming(d, &f.descriptor) <= PRINT_HAMMING),
                );
            }
        }
        (expected, found)
    }
}

/// The pose most of `corrs` agree on, from their own depth (else from `predicted`): 3D-3D RANSAC,
/// then refined on the reprojection, re-selecting the inliers with a shrinking gate.
pub(crate) fn fit_pose(config: &ColorTrackerConfig, corrs: &[Corr], camera: &ColorCamera, predicted: Option<&Transform>) -> Option<Transform> {
    let with_depth: Vec<(Vec3, Vec3)> = corrs.iter().filter_map(|c| c.sensor.map(|s| (s, c.surface))).collect();
    let ransac = ransac_3d(&with_depth, config.ransac_iterations, config.inlier_mm);
    let mut pose = ransac.map(|(p, _)| p).or(predicted.copied())?;
    let px_tol = config.inlier_px / camera.intrinsics.fx;
    for gate in [px_tol * 4.0, px_tol * 2.0, px_tol] {
        let inliers: Vec<&Corr> = corrs.iter().filter(|c| reprojection(camera, &pose, c).is_some_and(|r| r.length() < gate)).collect();
        if inliers.len() < 6 {
            return None;
        }
        pose = refine_pnp(camera, pose, &inliers, gate * 0.5);
    }
    Some(pose)
}

/// Normalised-coordinate reprojection residual of a correspondence under `pose`.
#[inline]
pub(crate) fn reprojection(camera: &ColorCamera, pose: &Transform, c: &Corr) -> Option<Vec2> {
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

/// A feature within this many half-resolution pixels of a missing depth or a step of this many mm
/// starts with an unsure depth: a depth pixel covers one to two of them, and the scanner's own
/// smoothing of the depth map a few more.
const GAP_REACH: isize = 4;
const GAP_STEP_MM: f32 = 2.0;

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
pub(crate) fn refine_pnp(camera: &ColorCamera, start: Transform, corrs: &[&Corr], huber: f32) -> Transform {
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

    /// Features found ahead (as the frame pool finds them while a frame waits) must give exactly
    /// the pose found in place: the same picture and detector settings give the same features
    /// (`detect` is deterministic), and the tracker uses prepared features only when their
    /// settings match the ones the frame needs — a mismatched result is ignored and the features
    /// are found in place, so the pose is the in-place one either way.
    #[test]
    fn features_found_ahead_give_the_same_pose_as_found_in_place() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        // A slide-and-turn sequence over the textured plane; frame 4 is forced to need the
        // lowered-threshold settings (few inliers, keyframes exist), as after a loss.
        let poses: Vec<Transform> = (0..8)
            .map(|i| Transform::from_rotation_translation(Quat::from_rotation_z(0.03 * i as f32), Vec3::new(9.0 * i as f32, 4.0, -6.0)))
            .collect();
        let frames: Vec<(ColorFrame, DepthMap)> = poses.iter().map(|p| render_plane(p, &texture, &cam)).collect();
        let base = crate::features::FeatureConfig::default();
        // Settings no frame needs (no threshold a frame runs with), to check a mismatched
        // prepared result is not used.
        let wrong = crate::features::FeatureConfig { fast_threshold: base.fast_threshold + 1, ..base.clone() };
        // The wrong settings must find other features, or the mismatch check below is vacuous.
        let (c0, _) = &frames[0];
        assert_ne!(FrameFeatures::of(c0, &base).features, FrameFeatures::of(c0, &wrong).features);
        assert_ne!(
            FrameFeatures::of(c0, &cropped_features_config(&base)).features,
            FrameFeatures::of(c0, &wrong).features
        );

        for cropped in [false, true] {
            let run = |mode: u8| {
                let mut tracker = ColorTracker::default();
                let mut out = Vec::new();
                let mut last = Transform::default();
                for (i, (c, d)) in frames.iter().enumerate() {
                    if i == 4 {
                        tracker.last_stats.inliers = 0; // force the lowered-threshold settings
                    }
                    let needed = tracker.detector_config(cropped);
                    let prepared = match mode {
                        1 => Some(FrameFeatures::of(c, &needed)),
                        2 => Some(FrameFeatures::of(c, &wrong)),
                        // Right settings, half the features: used only if the tag matches, and
                        // then the frame's feature count is the halved one.
                        3 => {
                            let mut f = FrameFeatures::of(c, &needed);
                            f.features.truncate(f.features.len() / 2);
                            f.pixels.truncate(f.pixels.len() / 2);
                            Some(f)
                        }
                        _ => None,
                    };
                    let pose = tracker.estimate_masked_prepared(c, Some(d), &last, cropped, prepared);
                    out.push((pose, tracker.last_stats));
                    if let Some(p) = pose {
                        tracker.accept(&p);
                        last = p;
                    } else if tracker.keyframe_count() == 0 {
                        // The first frame seeds the first keyframe at its predicted pose, as the
                        // pipeline's first accepted frame does.
                        tracker.accept(&last);
                    } else {
                        tracker.reject();
                    }
                }
                out
            };
            let in_place = run(0);
            assert!(in_place.iter().any(|(p, _)| p.is_some()), "cropped={cropped}: the sequence tracked nothing");
            assert_eq!(in_place, run(1), "cropped={cropped}: features found ahead changed the pose");
            assert_eq!(in_place, run(2), "cropped={cropped}: features with other settings were used");
            // And the prepared features are really used when the settings match: halved, they
            // halve the frame's feature count.
            let halved = run(3);
            assert!(
                halved.iter().zip(&in_place).any(|((_, a), (_, b))| a.features != b.features),
                "cropped={cropped}: prepared features were not used"
            );
        }
    }

    #[test]
    fn the_known_print_tells_a_place_from_another_one() {
        let cam = camera();
        let picture = |pose: &Transform, seed: u64| render_plane(pose, &crate::features::blob_texture(900, 700, seed), &cam);
        let at = |roll: f32, x: f32| Transform::from_rotation_translation(Quat::from_rotation_y(roll), Vec3::new(x, 0.0, 0.0));
        let mut tracker = ColorTracker::default();
        let (c, d) = picture(&at(0.0, 0.0), 3);
        tracker.estimate(&c, Some(&d), &at(0.0, 0.0));
        assert!(tracker.known_print().is_none(), "kept only on request");
        tracker.keep_print();
        assert!(tracker.known_print().is_none(), "nothing known yet");
        tracker.accept(&at(0.0, 0.0));
        // Long after its keyframes are gone.
        tracker.keyframes.clear();
        let share = |tracker: &mut ColorTracker, truth: Transform, seed: u64, pose: Transform| {
            let (c, d) = picture(&truth, seed);
            tracker.estimate(&c, Some(&d), &truth);
            let (expected, found) = tracker.known_print().unwrap().at(&pose);
            (expected, found as f32 / expected.max(1) as f32)
        };
        let (n, right) = share(&mut tracker, at(2.0, 12.0), 3, at(2.0, 12.0));
        assert!(n >= 100 && right > 0.3, "{n} {right}");
        let (n, beside) = share(&mut tracker, at(2.0, 12.0), 3, at(2.0, 32.0));
        assert!(n >= 100 && beside < 0.03, "{n} {beside}");
        let (n, other) = share(&mut tracker, at(2.0, 12.0), 4, at(2.0, 12.0));
        assert!(n >= 100 && other < 0.03, "{n} {other}");
        // From another direction the side counts as unknown.
        let side = Transform::from_rotation_translation(Quat::from_rotation_z(0.4), Vec3::ZERO);
        assert_eq!(tracker.known_print().unwrap().at(&side), (0, 0));
        tracker.reset();
        assert!(tracker.known_print().is_none());
    }

    /// Shows the tracker the printed plane `truth`, which the pass places at `placed` and stores as `frame`.
    fn see(tracker: &mut ColorTracker, frame: u64, truth: &Transform, placed: &Transform, joint: bool) {
        let (c, d) = render_plane(truth, &crate::features::blob_texture(900, 700, 3), &camera());
        tracker.estimate(&c, Some(&d), placed);
        tracker.stored_as(frame);
        if joint {
            tracker.accept_joint_frame(100 + frame, placed, &[]);
        } else {
            tracker.accept_frame(100 + frame, placed);
        }
    }

    fn along(x: f32) -> Transform {
        Transform::from_translation(Vec3::X * x)
    }

    fn with_sides(config: ColorTrackerConfig) -> ColorTracker {
        let mut tracker = ColorTracker::new(config);
        tracker.remember_sides();
        tracker
    }

    fn side_frames(tracker: &ColorTracker) -> Vec<u64> {
        tracker.sides.as_ref().unwrap().iter().map(|s| s.frame).collect()
    }

    /// The frames of the old sides matched for a picture of `truth` that is thought to be there.
    fn beside(tracker: &mut ColorTracker, truth: &Transform) -> Vec<f32> {
        let (c, d) = render_plane(truth, &crate::features::blob_texture(900, 700, 3), &camera());
        tracker.estimate(&c, Some(&d), truth);
        tracker.beside.iter().map(|v| v.pose.translation.x).collect()
    }

    #[test]
    fn after_a_return_pictures_are_matched_with_the_old_sides_too() {
        // Came back 2 degrees off: everything learnt from that picture is off too.
        let returned = Transform::from_rotation_translation(Quat::from_rotation_y(2f32.to_radians()), Vec3::ZERO);
        for joint in [false, true] {
            let old_matches = |mut tracker: ColorTracker| {
                see(&mut tracker, 1, &along(0.0), &along(0.0), joint);
                // Lost: the map starts over more than once before the return.
                tracker.reset();
                tracker.reset();
                let (c, d) = render_plane(&along(1.0), &crate::features::blob_texture(900, 700, 3), &camera());
                assert!(tracker.estimate(&c, Some(&d), &along(1.0)).is_none(), "before the return nothing old is matched");
                assert!(tracker.reset_at_observation());
                tracker.accept_frame(20, &returned);
                let (c, d) = render_plane(&along(3.0), &crate::features::blob_texture(900, 700, 3), &camera());
                tracker.estimate(&c, Some(&d), &returned);
                (tracker.last_corrs.iter().filter(|m| m.keyframe == u32::MAX).count(), tracker.last_corrs.len())
            };
            assert_eq!(old_matches(ColorTracker::default()).0, 0);
            let (old, all) = old_matches(with_sides(Default::default()));
            assert!(old > 0 && all >= 50, "joint {joint}: {old} of {all} matches are with the old side");
        }
    }

    #[test]
    fn a_remembered_side_alone_places_a_picture_after_the_return() {
        let truth = along(3.0);
        let (c, d) = render_plane(&truth, &crate::features::blob_texture(900, 700, 3), &camera());
        let pose = |mut tracker: ColorTracker, predicted: Transform| {
            see(&mut tracker, 1, &along(0.0), &along(0.0), true);
            tracker.reset_at_observation();
            tracker.estimate(&c, Some(&d), &predicted)
        };
        let placed = pose(with_sides(Default::default()), truth).expect("the old side is known");
        assert!(placed.rotation.angle_between(truth.rotation).to_degrees() < 0.3, "{placed:?}");
        assert!(placed.translation.distance(truth.translation) < 1.0, "{placed:?}");
        assert!(pose(ColorTracker::default(), truth).is_none());
        // A side seen from elsewhere says nothing about this picture.
        let elsewhere = Transform::from_rotation_translation(Quat::from_rotation_z(0.5), truth.translation);
        assert!(pose(with_sides(Default::default()), elsewhere).is_none());
    }

    /// A picture the map refuses, or that no stored frame came from, is no evidence of a place: as an
    /// old side it would hold the pictures after a return where it was wrongly put.
    #[test]
    fn a_picture_the_map_refuses_is_no_side() {
        let anchored = ColorTrackerConfig { anchor: KeyframeAnchor::ColourProposal, ..Default::default() };
        for config in [ColorTrackerConfig::default(), anchored] {
            let mut tracker = with_sides(config);
            see(&mut tracker, 1, &along(0.0), &along(0.0), false);
            // The shape slid 30 mm away from what the picture says.
            let (c, d) = render_plane(&along(8.0), &crate::features::blob_texture(900, 700, 3), &camera());
            assert!(tracker.estimate(&c, Some(&d), &along(8.0)).is_some());
            tracker.stored_as(2);
            tracker.accept_frame(102, &along(38.0));
            assert_eq!(tracker.last_accept.kind, AcceptKind::RefusedDeviation);
            // A picture colour knows nothing about, placed by shape alone.
            let (c, d) = render_plane(&along(0.0), &crate::features::blob_texture(900, 700, 9), &camera());
            assert!(tracker.estimate(&c, Some(&d), &along(30.0)).is_none());
            tracker.stored_as(3);
            tracker.accept_frame(103, &along(30.0));
            assert_eq!(tracker.last_accept.kind, AcceptKind::RefusedUnanchored);
            assert_eq!(side_frames(&tracker), [1]);
            // Right, but not stored in the model.
            let (c, d) = render_plane(&along(30.0), &crate::features::blob_texture(900, 700, 3), &camera());
            let pose = tracker.estimate(&c, Some(&d), &along(30.0)).unwrap();
            tracker.accept_frame(104, &pose);
            assert_eq!(side_frames(&tracker), [1]);
        }
    }

    /// With the map anchored at what colour says, so is the side, not at the pose the shape moved to.
    #[test]
    fn a_side_stands_where_its_keyframe_does() {
        let mut tracker = with_sides(ColorTrackerConfig { anchor: KeyframeAnchor::ColourProposal, ..Default::default() });
        see(&mut tracker, 1, &along(0.0), &along(0.0), false);
        let (c, d) = render_plane(&along(30.0), &crate::features::blob_texture(900, 700, 3), &camera());
        let colour = tracker.estimate(&c, Some(&d), &along(30.0)).unwrap();
        tracker.stored_as(2);
        tracker.accept_frame(102, &Transform::from_rotation_translation(colour.rotation, colour.translation + Vec3::X * 2.0));
        let sides = tracker.sides.as_ref().unwrap();
        assert_eq!(sides.len(), 2);
        assert_eq!(sides[1].view.pose.translation, colour.translation);
    }

    /// A long pass can fill all the places. Those of discarded frames go to the sides scanned anew.
    #[test]
    fn sides_of_discarded_frames_make_room() {
        let mut tracker = with_sides(Default::default());
        see(&mut tracker, 1, &along(0.0), &along(0.0), true);
        let side = tracker.sides.as_ref().unwrap()[0].view.clone();
        for frame in 2..=SIDE_VIEWS as u64 {
            let mut view = (*side).clone();
            view.pose = along(1000.0 * frame as f32);
            tracker.sides.as_mut().unwrap().push(Side { frame, old: false, view: Arc::new(view) });
        }
        see(&mut tracker, 500, &along(40.0), &along(40.0), true);
        assert!(!side_frames(&tracker).contains(&500), "full of sides that count");
        tracker.set_discarded_frames([7, 8].into());
        see(&mut tracker, 501, &along(40.0), &along(40.0), true);
        let frames = side_frames(&tracker);
        assert!(frames.contains(&501) && !frames.contains(&7) && frames.contains(&8) && frames.len() == SIDE_VIEWS, "{frames:?}");
    }

    #[test]
    fn the_side_of_a_discarded_frame_does_not_count_until_it_is_restored() {
        let mut tracker = with_sides(Default::default());
        for (frame, x) in [(1, 0.0), (2, 40.0), (3, 80.0)] {
            see(&mut tracker, frame, &along(x), &along(x), false);
        }
        tracker.reset_at_observation();
        assert_eq!(beside(&mut tracker, &along(45.0)), [40.0, 80.0]);
        tracker.set_discarded_frames([2].into());
        assert_eq!(beside(&mut tracker, &along(45.0)), [80.0, 0.0]);
        // Its place is free for a better picture of the same side.
        see(&mut tracker, 9, &along(40.0), &along(40.0), true);
        assert_eq!(side_frames(&tracker), [1, 2, 3, 9]);
        assert_eq!(beside(&mut tracker, &along(45.0)), [80.0, 0.0], "only views from before the return guide");
        tracker.set_discarded_frames(HashSet::new());
        assert_eq!(beside(&mut tracker, &along(45.0)), [40.0, 80.0]);
        tracker.forget_sides();
        assert!(side_frames(&tracker).is_empty());
    }

    /// A scanner moved along a part hardly turns: the old sides that count are those near by.
    #[test]
    fn the_old_sides_matched_show_the_same_place() {
        let mut tracker = with_sides(Default::default());
        for frame in 0..6 {
            let at = along(frame as f32 * 30.0 - 75.0);
            see(&mut tracker, frame, &at, &at, true);
        }
        tracker.reset_at_observation();
        assert_eq!(beside(&mut tracker, &along(70.0)), [75.0, 45.0]);
        assert_eq!(beside(&mut tracker, &along(-60.0)), [-75.0, -45.0]);
        assert!(beside(&mut tracker, &along(200.0)).is_empty());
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

    #[test]
    fn selective_forget_keeps_only_the_tagged_prefix_and_conserves_ids() {
        let view = |id, frame_index| TrackKeyframe {
            id,
            frame_index,
            pose: Transform::default(),
            features: Vec::new(),
            world: Vec::new(),
            image: None,
            landmarks: Vec::new(),
            surface: None,
        };
        let mut tracker = ColorTracker::default();
        tracker.keyframes = VecDeque::from([view(2, Some(10)), view(3, Some(20)), view(4, None)]);
        tracker.print = Some(vec![Arc::new(view(0, Some(10))), Arc::new(view(0, Some(20))), Arc::new(view(0, None))]);
        tracker.next_keyframe_id = 9;
        tracker.counters.added = 7;
        tracker.camera = Some(camera().as_ref().clone());
        tracker.last_camera = Some(camera().as_ref().clone());
        tracker.last_corrs.push(Corr::plain(Vec2::ZERO, None, Vec3::ZERO));
        tracker.moving = Some(Transform::default());
        tracker.pending = Some(Observation { features: Vec::new(), pixels: Vec::new(), points: Vec::new(), image: None, unsure: Vec::new() });
        tracker.proposal = Some(Transform::default());
        tracker.failures = 3;
        tracker.last_stats = ColorTrackStats { features: 99, ..ColorTrackStats::default() };
        tracker.last_accept = AcceptEvent { kind: AcceptKind::Added, dev_deg: 0.0, dev_mm: 0.0 };
        let min_depth_mm = tracker.config.min_depth_mm;

        tracker.forget_from(20);

        assert_eq!(tracker.keyframes.iter().map(|k| (k.id, k.frame_index)).collect::<Vec<_>>(), [(2, Some(10))]);
        let print = tracker.print.as_ref().unwrap();
        assert_eq!(print.iter().map(|k| k.frame_index).collect::<Vec<_>>(), [Some(10)], "unknown-age and suffix print views are dropped");
        assert_eq!(tracker.next_keyframe_id, 9);
        assert_eq!(tracker.counters.added, 7);
        assert_eq!(tracker.config.min_depth_mm, min_depth_mm);
        assert!(tracker.camera.is_none() && tracker.last_camera.is_none());
        assert!(tracker.last_corrs.is_empty() && tracker.pending.is_none() && tracker.proposal.is_none() && tracker.moving.is_none());
        assert_eq!(tracker.failures, 0);
        assert_eq!(tracker.last_stats, ColorTrackStats::default());
        assert_eq!(tracker.last_accept.kind, AcceptKind::NoPending);
    }

    #[test]
    fn a_window_emptied_by_a_selective_forget_is_refilled_from_the_print() {
        let view = |id: u32, frame: u64| TrackKeyframe {
            id,
            frame_index: Some(frame),
            pose: Transform::default(),
            features: Vec::new(),
            world: Vec::new(),
            image: None,
            landmarks: Vec::new(),
            surface: None,
        };
        let mut tracker = ColorTracker::default();
        let max = tracker.config.max_keyframes;
        // The window holds the twelve views from frame 100 on; the good ones are in the print only.
        tracker.keyframes = (100..100 + max as u64).map(|f| view(f as u32, f)).collect();
        tracker.print = Some((0..max as u64 + 4).map(|f| Arc::new(view(0, f * 5))).collect());
        tracker.next_keyframe_id = 900;

        tracker.forget_from(100);

        assert_eq!(tracker.keyframe_count(), max, "the newest print views fill the window");
        assert!(tracker.keyframes.iter().all(|k| k.frame_index.is_some_and(|f| f < 100)), "none of the forgotten ones");
        assert_eq!(tracker.keyframes.iter().map(|k| k.frame_index).collect::<Vec<_>>().last(), Some(&Some((max as u64 + 3) * 5)), "in the order they were seen");
        assert_eq!(tracker.keyframes.iter().map(|k| k.id).collect::<Vec<_>>(), (900..900 + max as u32).collect::<Vec<_>>(), "with ids of their own");
        assert_eq!(tracker.next_keyframe_id, 900 + max as u32);
    }

    #[test]
    fn legacy_accept_is_unknown_age_and_is_dropped_by_selective_forget() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let pose = Transform::default();
        let (image, depth) = render_plane(&pose, &texture, &cam);
        let mut tracker = ColorTracker::default();
        tracker.estimate(&image, Some(&depth), &pose);
        tracker.accept(&pose);
        assert_eq!(tracker.keyframe_count(), 1);
        assert_eq!(tracker.keyframes[0].frame_index, None);

        tracker.forget_from(1);

        assert_eq!(tracker.keyframe_count(), 0, "an unknown-age legacy view must not survive a selective forget");
        assert_eq!(tracker.next_keyframe_id, 1, "forgetting does not rewind the id counter");
        assert_eq!(tracker.counters.added, 1, "forgetting does not rewind diagnostic counters");
    }

    /// A flat print that turns by two degrees a frame, with a patch of it 5 mm deeper under something
    /// clear: the depth map shows one flat surface. Returns the picture, the depth map, the pose and
    /// the surface the depth camera sees.
    fn print_under_glass(frame: u64, texture: &crate::Gray, cam: &ColorCamera) -> (ColorFrame, DepthMap, Transform, Vec<(Vec3, Vec3)>) {
        let pivot = Vec3::new(0.0, 300.0, 0.0);
        let q = Quat::from_rotation_z((2.0 * frame as f32).to_radians());
        let pose = Transform::from_rotation_translation(q, pivot - q * pivot);
        let (mut c, d) = render_plane(&pose, texture, cam);
        let deeper = crate::synthetic::TexturedPlane { texture: texture.clone(), distance_mm: 305.0, texels_per_mm: 4.0, depth_noise_mm: 0.0 };
        let (under, _) = deeper.render(&pose, cam, PinholeIntrinsics { fx: 371.0, fy: 371.0, cx: 160.0, cy: 128.0 }, (2, 2), 0);
        let from_colour = cam.world_from_color(&pose);
        for v in 0..cam.height as usize {
            for u in 0..cam.width as usize {
                let dir = from_colour.rotation * cam.unproject_color(Vec2::new(u as f32, v as f32), 1.0);
                let hit = from_colour.translation + dir * ((300.0 - from_colour.translation.y) / dir.y);
                if in_patch(hit) {
                    let i = (v * cam.width as usize + u) * 3;
                    c.image.data[i..i + 3].copy_from_slice(&under.image.data[i..i + 3]);
                }
            }
        }
        let back = pose.inverse();
        let surface = (-15..=15).flat_map(|i| (-15..=15).map(move |k| Vec3::new(4.0 * i as f32, 300.0, 4.0 * k as f32)));
        (c, d, pose, surface.map(|p| (back.transform_point3(p), back.rotation * Vec3::NEG_Y)).collect())
    }

    fn in_patch(world: Vec3) -> bool {
        (world.x - 10.0).abs() < 25.0 && world.z > 5.0
    }

    /// The whole way through the tracker: matches of a few frames show that the features of a patch
    /// lie deeper than the depth map says, keyframes hand that on, and the joint fit gets those
    /// landmarks moved back and marked as unsure, and all others as they are.
    #[test]
    fn the_joint_fit_gets_the_landmarks_where_their_sightings_put_them() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let run = |landmark_depths: bool| {
            let mut config = ColorTrackerConfig::default();
            config.apply_joint();
            config.landmark_depths &= landmark_depths;
            let mut tracker = ColorTracker::new(config);
            for frame in 0..8 {
                let (c, d, pose, surface) = print_under_glass(frame, &texture, &cam);
                tracker.estimate(&c, Some(&d), &pose);
                tracker.accept_joint(&pose, &surface);
            }
            let (c, d, pose, _) = print_under_glass(8, &texture, &cam);
            tracker.estimate(&c, Some(&d), &pose);
            let obs = tracker.last_constraints().expect("matches").obs;
            assert!(tracker.keyframe_count() > 1);
            (tracker, obs)
        };
        let (mut tracker, obs) = run(true);
        let clear = |o: &&scancraft_slam::ColourObservation| (o.world - Vec3::new(10.0, 0.0, 0.0)).x.abs() < 15.0 && o.world.z > 12.0;
        let plain = |o: &&scancraft_slam::ColourObservation| o.world.z < -5.0;
        let (deep, flat): (Vec<_>, Vec<_>) = (obs.iter().filter(clear).collect(), obs.iter().filter(plain).collect());
        assert!(deep.len() >= 15 && flat.len() >= 30, "{} and {} matches", deep.len(), flat.len());
        let moved = deep.iter().filter(|o| (o.world.y - 305.0).abs() < 1.5 && o.depth_sigma >= 1.0).count();
        assert!(moved * 10 >= deep.len() * 7, "{moved} of {} deep landmarks known: {:?}", deep.len(), deep.iter().map(|o| (o.world.y, o.depth_sigma)).collect::<Vec<_>>());
        let left = flat.iter().filter(|o| (o.world.y - 300.0).abs() < 1.0 && o.depth_sigma <= 0.3).count();
        assert!(left * 10 >= flat.len() * 9, "{left} of {} landmarks on the surface left there", flat.len());
        // Without the rule every landmark stays where the depth map had it.
        assert!(run(false).1.iter().all(|o| (o.world.y - 300.0).abs() < 1.0 && o.depth_sigma == 0.0));
        // Nothing of it outlives a reset.
        tracker.reset();
        assert_eq!(tracker.landmarks.len(), 0);
    }

    /// What one frame's matches were known to show belongs to that frame only: another frame whose pose
    /// colour did not decide starts new landmarks.
    #[test]
    fn known_landmarks_do_not_pass_to_the_next_frame() {
        let cam = camera();
        let texture = crate::features::blob_texture(900, 700, 3);
        let mut config = ColorTrackerConfig::default();
        config.apply_anchor();
        config.apply_joint();
        let mut tracker = ColorTracker::new(config);
        // The second frame is too close to become a keyframe.
        for _ in 0..2 {
            let (c, d, pose, surface) = print_under_glass(0, &texture, &cam);
            tracker.estimate(&c, Some(&d), &pose);
            tracker.accept_joint(&pose, &surface);
        }
        assert_eq!(tracker.keyframe_count(), 1);
        let (c, d, pose, _) = print_under_glass(6, &texture, &cam);
        tracker.estimate(&c, Some(&d), &pose);
        tracker.accept(&pose);
        assert_eq!(tracker.keyframe_count(), 2);
        assert!(!tracker.keyframes[1].landmarks.is_empty());
        let first: std::collections::HashSet<u32> = tracker.keyframes[0].landmarks.iter().map(Landmark::track).collect();
        assert!(tracker.keyframes[1].landmarks.iter().all(|l| !first.contains(&l.track())));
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
        let obs_keep = ColorTracker::new(plain.clone()).observe(&color, &cam, Some(&depth), false, None);
        let mut rejecting = plain;
        rejecting.edge_reject_mm = Some(8.0);
        let obs_drop = ColorTracker::new(rejecting).observe(&color, &cam, Some(&depth), false, None);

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

    /// Matches on the front of a 30 mm cylinder that turned 3 degrees, and on the platter in front of
    /// it that did not; the true pose and the turn's centre.
    fn turned_object(on_object: usize, on_desk: usize) -> (Vec<Corr>, Transform, Vec3) {
        let cam = camera();
        let centre = Vec3::new(0.0, 220.0, 0.0);
        let turn = Quat::from_rotation_z(3f32.to_radians());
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
            Corr { surface: world, ray: Vec3::ZERO, depth_sigma: 0.0, query: 0, landmark: None, at: Vec2::ZERO, norm, sensor: Some(sensor + Vec3::new(noise(0.3), noise(0.3), noise(0.3))), world, keyframe: 0, moved_px }
        };
        let mut corrs: Vec<Corr> = (0..on_object)
            .map(|i| {
                let a = -std::f32::consts::FRAC_PI_2 + (i as f32 * 0.618).fract() * 2.0 - 1.0;
                corr(centre + Vec3::new(30.0 * a.cos(), 30.0 * a.sin(), (i as f32 * 0.317).fract() * 60.0 - 30.0), &truth, 5.0)
            })
            .collect();
        corrs.extend((0..on_desk).map(|i| corr(centre + Vec3::new((i % 10) as f32 * 4.0 - 18.0, -36.0 - (i / 10) as f32 * 4.0, -32.0), &Transform::default(), 0.0)));
        (corrs, truth, centre)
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
    }
}
