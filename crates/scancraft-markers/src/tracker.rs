//! Marker tracking: per frame, detect + triangulate the dots, register them against the pass's
//! marker map, return a pose hint for the geometric tracker and grow the map.

use crate::constellation::{compose, drop_worst_pair, register_global, register_near, register_near_min, rotation_delta, scale_step, MatchConfig, RigidMatch};
use crate::detect::{detect_markers, DetectorConfig, LinePiecesMode};
use crate::map::{MarkerMap, SharedMarkerMap};
use crate::split::{CarrierRegion, Label, SceneSplit, SplitReport, Zone};
use crate::stereo::{match_stereo, offset_from_samples, right_cx_offset_samples, Marker3D, StereoConfig, StereoGeometry};
use glam::Vec3;
use scancraft_core::{SensorFrame, Transform};
use scancraft_slam::{HintKind, PoseHint};
use serde::{Deserialize, Serialize};
use std::sync::{Arc, Mutex};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MarkerTrackerConfig {
    pub detector: DetectorConfig,
    pub stereo: StereoConfig,
    pub matching: MatchConfig,
    /// `cx_right - cx_left` of the rectified pair, px. `None` = estimate it from the first frames
    /// that carry on-device depth (Full-field HD); without depth it falls back to 0.
    pub right_cx_offset: Option<f32>,
    /// A hint is `Fixed` with at least this many inliers and an RMS residual below
    /// `fixed_max_rms_mm`, `Prior` with at least 3 inliers below `prior_max_rms_mm`.
    pub fixed_min_inliers: usize,
    pub fixed_max_rms_mm: f32,
    pub prior_max_rms_mm: f32,
    /// A pose outside the guess gate (`matching.guess_gate_mm`, or turned more than
    /// `reloc_max_turn_deg` from the guess) is a relocalisation. It is `Fixed` only with at least
    /// `reloc_min_inliers` inliers that are also at least `reloc_min_fraction` of the markers
    /// seen; else at most `Prior`, and it never grows the map. A `Fixed` pose is fused without a
    /// geometry check, and a near-symmetric marker layout matched with false markers once gave a
    /// pose 267 mm / 163 deg off that the tracker then kept (2026-12-05). "Far" is measured from
    /// the slam tracker's guess and from this tracker's own last pose on the track (a sparse
    /// laser frame's prior does not move the slam pose); for the latter the gate and the turn
    /// grow by their size per frame since that pose, up to `reloc_max_gap_frames`, so frames
    /// without a pose do not lock a moving scanner out. Markers not yet in the map count in
    /// the fraction too. Against a finished map (Global Marker phase 2) nothing is far until
    /// the first pose on the track: it is wherever the scanner is in the map's frame.
    #[serde(default = "default_reloc_min_inliers")]
    pub reloc_min_inliers: usize,
    #[serde(default = "default_reloc_min_fraction")]
    pub reloc_min_fraction: f32,
    #[serde(default = "default_reloc_max_turn_deg")]
    pub reloc_max_turn_deg: f32,
    #[serde(default = "default_reloc_max_gap_frames")]
    pub reloc_max_gap_frames: u64,
    /// A far pose with a fixed-quality fit that agrees with the far poses of the frames before
    /// it (within one frame's gate) is fixed once it was seen in this many frames in a row: the
    /// way back after a gap longer than the gates cover, with the usual 4-5 markers.
    #[serde(default = "default_reloc_confirm_frames")]
    pub reloc_confirm_frames: u32,
    /// Fixed frames after a confirmation-only pose before the map grows again without other
    /// evidence (see `MarkerTracker::unverified`).
    #[serde(default = "default_reloc_verify_frames")]
    pub reloc_verify_frames: u32,
    /// New markers closer than this to an existing one are treated as the same marker, mm.
    pub merge_mm: f32,
    /// A marker not yet in the map joins it only after it was seen at the same place (within
    /// `merge_mm`) in this many frames that grow the map, with no more than
    /// `new_marker_gap_frames` frames between two sightings. A wrong left/right pairing lands
    /// somewhere else in every frame; added on its first sighting it stayed in the map as a
    /// floating marker (2026-12-09, Cross Lines over a flat table: of 207 map markers the 61
    /// seen 30 times or more were all within 2 mm of the table, the 121 more than 3 mm off,
    /// up to 109 mm, were nearly all seen once or twice; replayed with 3 sightings 17 of 79
    /// markers were off, with 5 sightings 6 of 68, and with 5 sightings that each moved
    /// `NEWCOMER_MIN_SHIFT_MM` in the sensor frame 7 of 69; the same frames fixed). 1 adds on the first
    /// sighting.
    #[serde(default = "default_new_marker_sightings")]
    pub new_marker_sightings: u32,
    #[serde(default = "default_new_marker_gap_frames")]
    pub new_marker_gap_frames: u64,
    /// Also grow the map from `Prior` frames whose residual is below this, mm. With only three
    /// shared markers the pose is still exact enough to place new ones, and without it a pass
    /// that moves on to new markers loses the map (seen on a 90 deg orbit around a turntable).
    pub grow_max_rms_mm: f32,
    /// Keep per-frame observations for Global Marker refinement (`global::refine_map`).
    pub record_observations: bool,
    /// [`DetectorConfig::suppress_lines_px`] for raw (unrectified) pairs, i.e. the laser-line
    /// modes, whose lines cross the markers.
    #[serde(default = "default_raw_line_suppress_px")]
    pub raw_line_suppress_px: usize,
    /// [`DetectorConfig::min_peak`] and [`DetectorConfig::min_contrast`] for raw pairs: the
    /// laser-line modes light the markers only with the dim fill LED (peaks 35-90 of 255 over USB
    /// on 2026-12-05). With the limits for lit images (60 / 35) and no line suppression the
    /// detector found 1-2 of about 15 visible markers per frame; with both, all of them.
    #[serde(default = "default_raw_min_peak")]
    pub raw_min_peak: u8,
    #[serde(default = "default_raw_min_contrast")]
    pub raw_min_contrast: f32,
    /// [`DetectorConfig::max_elongation`] and [`DetectorConfig::max_bright_ring`] for raw pairs:
    /// unrectified, the wider-angled right camera sees markers on a turntable more obliquely
    /// (elongation up to ~4.5 on the filled image), and the line opening leaves faint line remains in the ring.
    #[serde(default = "default_raw_max_elongation")]
    pub raw_max_elongation: f32,
    #[serde(default = "default_raw_max_bright_ring")]
    pub raw_max_bright_ring: f32,
    /// [`StereoConfig::max_area_ratio`] for raw pairs: at ~200 mm the 118 mm baseline is ~33 deg
    /// of parallax, so a marker round in one camera can be a thin ellipse in the other (a true
    /// pair on 2026-12-05: 21x15 vs 17x6 px, ratio 2.98). Raising this to 4 and the elongation
    /// limit to 5 took a Cross Lines recording from 581 to 612 of 700 frames with a fixed pose,
    /// with no pose jump (was 1); no effect on two other recordings.
    #[serde(default = "default_raw_max_area_ratio")]
    pub raw_max_area_ratio: f32,
    /// [`StereoConfig::max_depth_mm`] and [`StereoConfig::max_diameter_mm`] for raw pairs. The
    /// laser modes measure at 150-600 mm and Revo's stickers measure 5-6 mm (3 mm ones less);
    /// with the general limits (900 mm, 14 mm) wrong-row matches of dim dots at 320-870 mm and
    /// 8.5-10 mm entered the map of a live Single Line run and later gave a fixed pose 4.3 mm off
    /// on a static scene (2026-12-06).
    #[serde(default = "default_raw_max_depth_mm")]
    pub raw_max_depth_mm: f32,
    #[serde(default = "default_raw_max_diameter_mm")]
    pub raw_max_diameter_mm: f32,
    /// [`DetectorConfig::smooth_px`] for raw pairs (0 here; 2 in [`MarkerTrackerConfig::single_line`]).
    #[serde(default)]
    pub raw_smooth_px: usize,
    /// [`DetectorConfig::reject_line_pieces`] for raw laser pairs. Off unless a preset turns it
    /// on ([`MarkerTrackerConfig::cross_lines_dark`]): the rules were diagnosed on Cross Lines +
    /// Dark only. All the `raw_*` line-piece fields below are off (0) by default and the detector
    /// then behaves exactly as before them.
    #[serde(default)]
    pub raw_reject_line_pieces: bool,
    /// [`DetectorConfig::suspect_line_pieces`] for raw laser pairs: the rules run, but a candidate
    /// they distrust is kept and flagged instead of rejected (the mode `suspect`; a suspect
    /// detection may not found or confirm a new map marker, see [`MarkerTracker`]).
    #[serde(default)]
    pub raw_suspect_line_pieces: bool,
    /// [`DetectorConfig::on_line_peak_margin`] for raw laser pairs.
    #[serde(default)]
    pub raw_on_line_peak_margin: f32,
    /// [`DetectorConfig::line_peak_margin`] for raw laser pairs.
    #[serde(default)]
    pub raw_line_peak_margin: f32,
    /// [`DetectorConfig::line_peak_ceiling`] for raw laser pairs.
    #[serde(default)]
    pub raw_line_peak_ceiling: f32,
    /// [`DetectorConfig::round_keep_ratio`] for raw laser pairs.
    #[serde(default)]
    pub raw_round_keep_ratio: f32,
    /// [`DetectorConfig::round_keep_min_roundness`] for raw laser pairs.
    #[serde(default = "default_raw_round_keep_min_roundness")]
    pub raw_round_keep_min_roundness: f32,
    /// [`DetectorConfig::round_keep_ring_level`] for raw laser pairs.
    #[serde(default = "default_raw_round_keep_ring_level")]
    pub raw_round_keep_ring_level: f32,
}

fn default_raw_line_suppress_px() -> usize {
    3
}

fn default_raw_min_peak() -> u8 {
    25
}

fn default_raw_min_contrast() -> f32 {
    15.0
}

fn default_raw_max_elongation() -> f32 {
    5.0
}

fn default_raw_max_area_ratio() -> f32 {
    4.0
}

fn default_raw_max_depth_mm() -> f32 {
    600.0
}

fn default_raw_max_diameter_mm() -> f32 {
    8.0
}

fn default_reloc_min_inliers() -> usize {
    6
}

fn default_reloc_min_fraction() -> f32 {
    0.5
}

fn default_reloc_max_turn_deg() -> f32 {
    5.0
}

fn default_reloc_max_gap_frames() -> u64 {
    8
}

fn default_reloc_confirm_frames() -> u32 {
    3
}

fn default_reloc_verify_frames() -> u32 {
    10
}

fn default_new_marker_sightings() -> u32 {
    NEW_MARKER_SIGHTINGS
}

fn default_new_marker_gap_frames() -> u64 {
    10
}

/// Default of [`MarkerTrackerConfig::new_marker_sightings`].
pub const NEW_MARKER_SIGHTINGS: u32 = 5;

/// Observations a seeded marker counts as ([`MarkerTracker::seed_map`]): the weight cap of
/// `MarkerMap::observe`, so the markers the pass already had move only slowly.
pub const SEED_OBSERVATIONS: u32 = 50;

impl MarkerTrackerConfig {
    /// Single Line + Marker: the IR fill LED must stay at 38 (the line goes dark above), so the
    /// markers are dim, and the right camera sees oblique ones at about half the left brightness
    /// (contrast 10-15 on the line-filled image) as a speckle of beads. Lower contrast limit and
    /// the blur after line removal; with only one line there are few line beads to join, and the
    /// stereo diameter check drops what is not marker-sized. A tighter fit limit (0.3 mm) for the
    /// few, small marker clusters this gives. In the app pipeline on two static Single Line
    /// recordings: tracked in every frame after the start, 1 keyframe, poses within 1.1-1.9 mm
    /// (was: 2 markers in 3D, Idle). Not for Cross Lines: there the same limits let in false
    /// markers and wrong poses.
    pub fn single_line() -> Self {
        Self {
            raw_min_contrast: 10.0,
            raw_smooth_px: 2,
            fixed_max_rms_mm: 0.3,
            ..Self::default()
        }
    }

    /// Cross Lines + Marker, Dark preset (gain 3, 1900 µs laser / 1000 µs camera exposure,
    /// fill LED >= 120): retro-reflective stickers measure 162–255 grey while widened laser-line
    /// pieces on steps, glue lumps and curved relief measure 56–111 (`docs/open-issues.md` §3.6).
    /// The rules (all of them are `raw_*` fields with the values below):
    /// - a candidate must sit 50 grey above the image's laser line level, capped at 150 so a
    ///   bright image never asks more than the dimmest real sticker (162) minus 12 (rule B);
    /// - a candidate with a line arm must be 45 grey above the arm (rule A; 162 on a 111 line);
    /// - a round candidate with a dark ring all round that is 1.3x the local line level is kept
    ///   whatever the rules above say, so a small or dim sticker (peak 120–160) over lines of
    ///   85–100 is not lost to the absolute ceiling.
    ///
    /// The numbers come from the diagnosed recordings' summary (false pieces 56–111, stickers
    /// 162–255), not from line levels measured on each recording: the owner tunes them with
    /// `marker_line_pieces_replay` on the private recordings.
    pub fn cross_lines_dark() -> Self {
        Self {
            raw_reject_line_pieces: true,
            raw_on_line_peak_margin: 45.0,
            raw_line_peak_margin: 50.0,
            raw_line_peak_ceiling: 150.0,
            raw_round_keep_ratio: 1.3,
            ..Self::default()
        }
    }

    /// [`cross_lines_dark`](Self::cross_lines_dark) in **suspect mode**: the same rules run, but a
    /// candidate they distrust is kept and flagged [`Marker2D::suspect`](crate::detect::Marker2D::suspect)
    /// instead of rejected, so the detections are bit for bit those of the rules off. A suspect
    /// detection is matched, tracked and used for the pose exactly like today when it fits a
    /// marker already in the map; it must not found or confirm a new map marker (the tracker
    /// enforces that in map growth). Built for the owner to check on his recordings before any
    /// mode becomes the default (`docs/open-issues.md` §3.6).
    pub fn cross_lines_dark_suspect() -> Self {
        Self { raw_suspect_line_pieces: true, ..Self::cross_lines_dark() }
    }

    /// The detector settings this configuration gives an image `width` px wide (`raw`: a raw
    /// laser pair, which gets the `raw_*` limits). The tracker's own detection and the replay
    /// tools (`marker_line_pieces_replay`) use this one function.
    pub fn detector_for(&self, width: u32, raw: bool) -> DetectorConfig {
        // The detector's size limits are for the 640-wide images; scale them with the image.
        let scale = (width as f32 / 640.0).max(1.0);
        let mut detector = if scale > 1.0 {
            let mut d = self.detector.clone();
            d.min_area = (d.min_area as f32 * scale * scale) as usize;
            d.max_area = (d.max_area as f32 * scale * scale) as usize;
            d.background_radius = (d.background_radius as f32 * scale) as usize;
            d
        } else {
            self.detector.clone()
        };
        if raw {
            if detector.suppress_lines_px == 0 {
                detector.suppress_lines_px = self.raw_line_suppress_px;
            }
            detector.min_peak = detector.min_peak.min(self.raw_min_peak);
            detector.min_contrast = detector.min_contrast.min(self.raw_min_contrast);
            detector.max_elongation = detector.max_elongation.max(self.raw_max_elongation);
            detector.max_bright_ring = detector.max_bright_ring.max(self.raw_max_bright_ring);
            detector.smooth_px = detector.smooth_px.max(self.raw_smooth_px);
            detector.reject_line_pieces |= self.raw_reject_line_pieces;
            detector.suspect_line_pieces |= self.raw_suspect_line_pieces;
            if detector.on_line_peak_margin == 0.0 {
                detector.on_line_peak_margin = self.raw_on_line_peak_margin;
            }
            if detector.line_peak_margin == 0.0 {
                detector.line_peak_margin = self.raw_line_peak_margin;
            }
            if detector.line_peak_ceiling == 0.0 {
                detector.line_peak_ceiling = self.raw_line_peak_ceiling;
            }
            if detector.round_keep_ratio == 0.0 && self.raw_round_keep_ratio > 0.0 {
                detector.round_keep_ratio = self.raw_round_keep_ratio;
                detector.round_keep_min_roundness = self.raw_round_keep_min_roundness;
                detector.round_keep_ring_level = self.raw_round_keep_ring_level;
            }
        }
        detector
    }

    /// This configuration with the line-piece rules off (what passes captured before them, and
    /// every preset but Cross Lines + Dark, run with).
    pub fn without_line_pieces(self) -> Self {
        Self {
            raw_reject_line_pieces: false,
            raw_suspect_line_pieces: false,
            raw_on_line_peak_margin: 0.0,
            raw_line_peak_margin: 0.0,
            raw_line_peak_ceiling: 0.0,
            raw_round_keep_ratio: 0.0,
            ..self
        }
    }

    /// Whether any line-piece rule is on.
    pub fn line_pieces_on(&self) -> bool {
        self.raw_reject_line_pieces || self.raw_line_peak_margin > 0.0 || self.raw_round_keep_ratio > 0.0
    }

    /// The line-piece mode this configuration runs: off, reject or suspect.
    pub fn line_pieces_mode(&self) -> LinePiecesMode {
        if !self.line_pieces_on() {
            LinePiecesMode::Off
        } else if self.raw_suspect_line_pieces {
            LinePiecesMode::Suspect
        } else {
            LinePiecesMode::Reject
        }
    }

    /// The line-piece parameters as the capture record keeps them (`capture.json`).
    pub fn line_pieces_json(&self) -> serde_json::Value {
        serde_json::json!({
            "enabled": self.line_pieces_on(),
            "mode": self.line_pieces_mode().name(),
            "reject_line_pieces": self.raw_reject_line_pieces,
            "suspect_line_pieces": self.raw_suspect_line_pieces,
            "on_line_peak_margin": self.raw_on_line_peak_margin,
            "line_peak_margin": self.raw_line_peak_margin,
            "line_peak_ceiling": self.raw_line_peak_ceiling,
            "round_keep_ratio": self.raw_round_keep_ratio,
            "round_keep_min_roundness": self.raw_round_keep_min_roundness,
            "round_keep_ring_level": self.raw_round_keep_ring_level,
        })
    }
}

fn default_raw_round_keep_min_roundness() -> f32 {
    0.7
}

fn default_raw_round_keep_ring_level() -> f32 {
    0.4
}

fn default_raw_max_bright_ring() -> f32 {
    0.1
}

impl Default for MarkerTrackerConfig {
    fn default() -> Self {
        Self {
            detector: DetectorConfig::default(),
            stereo: StereoConfig::default(),
            matching: MatchConfig::default(),
            right_cx_offset: None,
            fixed_min_inliers: 4,
            fixed_max_rms_mm: 0.6,
            prior_max_rms_mm: 2.0,
            reloc_min_inliers: default_reloc_min_inliers(),
            reloc_min_fraction: default_reloc_min_fraction(),
            reloc_max_turn_deg: default_reloc_max_turn_deg(),
            reloc_max_gap_frames: default_reloc_max_gap_frames(),
            reloc_confirm_frames: default_reloc_confirm_frames(),
            reloc_verify_frames: default_reloc_verify_frames(),
            merge_mm: 5.0,
            new_marker_sightings: default_new_marker_sightings(),
            new_marker_gap_frames: default_new_marker_gap_frames(),
            grow_max_rms_mm: 0.3,
            record_observations: false,
            raw_line_suppress_px: default_raw_line_suppress_px(),
            raw_min_peak: default_raw_min_peak(),
            raw_min_contrast: default_raw_min_contrast(),
            raw_max_elongation: default_raw_max_elongation(),
            raw_max_bright_ring: default_raw_max_bright_ring(),
            raw_max_area_ratio: default_raw_max_area_ratio(),
            raw_max_depth_mm: default_raw_max_depth_mm(),
            raw_max_diameter_mm: default_raw_max_diameter_mm(),
            raw_smooth_px: 0,
            raw_reject_line_pieces: false,
            raw_suspect_line_pieces: false,
            raw_on_line_peak_margin: 0.0,
            raw_line_peak_margin: 0.0,
            raw_line_peak_ceiling: 0.0,
            raw_round_keep_ratio: 0.0,
            raw_round_keep_min_roundness: default_raw_round_keep_min_roundness(),
            raw_round_keep_ring_level: default_raw_round_keep_ring_level(),
        }
    }
}

/// Whether the map grows (Marker, Global Marker phase 1) or stays as loaded (phase 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MapMode {
    Build,
    Fixed,
}

/// One frame's markers with the pose they were registered at, for map refinement.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FrameObservation {
    pub frame_index: u64,
    /// World <- sensor at registration time.
    pub pose: Transform,
    /// (map marker id, position in the sensor frame, suspect flag). Suspect observations (the
    /// line-piece rules distrust them) stay in the record but take no part in
    /// [`crate::global::refine_map`].
    pub markers: Vec<(u32, Vec3, bool)>,
}

/// Observations recorded by a tracker, shared with the app.
pub type SharedObservations = Arc<Mutex<Vec<FrameObservation>>>;

/// What happened in the last [`MarkerTracker::estimate`] call (for UI / logs / tests).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FrameReport {
    pub detected_left: usize,
    pub detected_right: usize,
    pub triangulated: usize,
    pub inliers: usize,
    pub rms_mm: f32,
    pub hint: Option<HintKind>,
    pub map_size: usize,
    pub relocalized: bool,
    /// The IR pair was byte-identical to the previous frame's (the POP 4's z16y8y8p stream
    /// repeats the IR planes on every other packet while the depth is new); no hint is given
    /// because the markers belong to an earlier instant than the depth.
    pub stale_ir: bool,
    /// Turntable passes ([`MarkerTracker::enable_turntable_split`]): the static table's markers
    /// and the turntable's in this frame.
    pub split: Option<SplitReport>,
    /// Handheld passes: in several recent frames the markers moved as two rigid groups (a
    /// turntable turning while Motion is Handheld): the app suggests Motion: Turntable.
    pub two_sets: bool,
}

/// One dot detected in the left IR image, and what became of it in this frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DotState {
    /// Centre in the left (rectified) IR image, px.
    pub x: f32,
    pub y: f32,
    /// Semi-major axis of the dot, px.
    pub radius: f32,
    /// Matched with the right image and triangulated.
    pub triangulated: bool,
    /// An inlier of the pose this frame handed to the tracker.
    pub tracking: bool,
    /// A marker of the static scene (on the table under a turntable): recognised, kept out of
    /// the object's pose and map.
    pub fixed: bool,
}

/// The markers of the last frame as the user should see them: every dot of the left IR image,
/// which were triangulated, which carried the pose, and which map markers they matched.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MarkerFrameState {
    /// Size of the left IR image the dots are in, px.
    pub image_size: (u32, u32),
    pub dots: Vec<DotState>,
    /// Ids of the map markers matched by the tracking dots.
    pub matched_map: Vec<u32>,
    /// The IR pair repeated the previous frame's: these are that frame's dots and nothing new
    /// was observed.
    pub stale: bool,
}

impl MarkerFrameState {
    pub fn detected(&self) -> usize {
        self.dots.len()
    }

    pub fn triangulated(&self) -> usize {
        self.dots.iter().filter(|d| d.triangulated).count()
    }

    pub fn tracking(&self) -> usize {
        self.dots.iter().filter(|d| d.tracking).count()
    }
}

pub struct MarkerTracker {
    pub config: MarkerTrackerConfig,
    mode: MapMode,
    map: SharedMarkerMap,
    right_cx_offset: Option<f32>,
    offset_attempts: u32,
    offset_samples: Vec<f32>,
    frames_seen: u64,
    /// Markers of a frame seen before the map existed, placed once its pose is known.
    pending: Option<Vec<Marker3D>>,
    previous_pose: Option<Transform>,
    /// This tracker's own last two poses that were on the track (`Fixed`, or a `Prior` not far),
    /// with the `frames_seen` they belong to. On sparse laser frames a `Prior`
    /// does not move the slam tracker's pose (`last_pose`), so its guess goes stale; these keep
    /// a run of good `Prior` frames counting as continuous tracking. A relocalised pose is one of
    /// them only when it was strong enough to be `Fixed`, so a weak wrong (flipped) solution
    /// cannot become the anchor.
    track: [Option<(u64, Transform)>; 2],
    /// The last far pose with a good fit: its frame, pose, the candidate before it (when they
    /// agreed) and how many frames in a row agreed.
    candidate: Option<(u64, Transform, Option<Transform>, u32)>,
    /// Frames since `track[0]` that gave a far pose that did not go on the track: they
    /// do not count as frames without a pose, so a repeated wrong match does not widen its own
    /// gates until it fits them.
    off_track_frames: u64,
    /// After a far pose fixed only by confirmation: the map ids it matched and the fixed frames
    /// since. The map does not grow until a later fixed pose also matches a map marker outside
    /// this set (a wrong match on a static scene never does; a real pose does when the view
    /// turns to mapped markers), a strong pose comes, or `reloc_verify_frames` fixed frames
    /// followed (a scanner moving on into unmapped markers must be able to add them).
    unverified: Option<(Vec<u32>, u32)>,
    /// Markers seen but not yet in the map (`MarkerTrackerConfig::new_marker_sightings`).
    newcomers: Vec<Newcomer>,
    /// Markers that joined the map during this run, with their trusted / suspect sighting counts
    /// (diagnostics; cleared when the map starts over).
    founded: Vec<FoundedMarker>,
    /// The map was seeded with markers captured earlier in the same set-up (Continue Pass, a
    /// Same Position pass; [`MarkerTracker::seed_map`]): until the first pose on the track the
    /// scanner is located against it ([`MarkerTracker::located`]), never assumed to be where the
    /// slam tracker's last pose says.
    seeded: bool,
    observations: SharedObservations,
    last_markers: Vec<Marker3D>,
    last_ir_fingerprint: Option<u64>,
    report: FrameReport,
    state: MarkerFrameState,
    /// For each marker of `last_markers`, its dot in `state.dots`.
    marker_dots: Vec<Option<usize>>,
    /// Turntable passes: the static table's markers ([`SceneSplit`]).
    split: Option<SceneSplit>,
    /// One bit per recent frame that showed a second rigid marker group (`FrameReport::two_sets`).
    two_set_bits: u32,
    /// Last weak secondary fit, identified by stable map ids and the relative rotation
    /// between the two fits. A brief occlusion need not erase a slow turn.
    weak_turn: Option<WeakTurn>,
    /// Turntable passes: frames the first map waited for enough markers in the zones it may take.
    first_frame_waits: u32,
    /// Frames the first map waited for enough *trusted* markers before building (review
    /// 2026-12-22, M1: with fewer trusted than a fixed pose needs it waits instead of founding
    /// the map on suspects).
    first_map_waits: u32,
    /// Map markers that joined on suspect evidence and must be confirmed by trusted sightings
    /// (review 2026-12-22, H1/M5).
    provisional: Vec<ProvisionalMarker>,
}

/// Angular travel between independent fits of the same weak marker group.
const WEAK_TURN_DEG: f32 = 1.0;

#[derive(Clone, Debug)]
struct WeakTurn {
    frame: u64,
    ids: Vec<u32>,
    first: Vec3,
    last: Vec3,
    samples: u32,
}

// The two poses share their original map frame. For a real turn the relative
// rotations have a common axis, even as the sensor moves. Allow sub-degree noise
// and short gaps, but restart on a different group, reversal or implausible jump.
fn weak_fit(history: &mut Option<WeakTurn>, frame: u64, ids: Vec<u32>, relative: glam::Quat) -> bool {
    let v = relative.to_scaled_axis() * (180.0 / std::f32::consts::PI);
    if let Some(h) = history {
        let gap = frame.saturating_sub(h.frame);
        let axis = h.first.normalize_or_zero();
        let same = ids.iter().filter(|id| h.ids.contains(id)).count() >= 3;
        let aligned = axis.dot(v) > 0. && axis.cross(v).length() <= 0.8 + v.length() * 0.12;
        if same && (1..=30).contains(&gap) && aligned && v.distance(h.last) <= 3. * gap as f32 + 0.8
            && axis.dot(v - h.last) >= -0.5 {
            h.frame = frame;
            h.ids = ids;
            h.last = v;
            h.samples += 1;
            return h.samples >= 3 && axis.dot(v - h.first) >= WEAK_TURN_DEG;
        }
    }
    *history = Some(WeakTurn { frame, ids, first: v, last: v, samples: 1 });
    false
}

/// Frames the first map of a turntable pass waits for `fixed_min_inliers` markers on the
/// turntable (or its rim) before it takes every marker not known to be the table's.
pub const FIRST_FRAME_WAIT: u32 = crate::split::REGION_WAIT_FRAMES;

/// Whether the two-set check ([`second_set`]) runs this frame: every frame of a turntable pass
/// that builds its map (its result moves markers between the maps); every fourth frame of a
/// handheld pass (a hint only). Never in a turntable pass on a stored map (Global Marker step 2):
/// nothing there uses the result, and the search costs a global registration.
fn two_set_check_due(splits: bool, mode: MapMode, frames_seen: u64) -> bool {
    if splits {
        mode == MapMode::Build
    } else {
        frames_seen.is_multiple_of(4)
    }
}

/// A marker seen in frames that grow the map but not yet added to it: mean world position and
/// diameter of its counted sightings, how many, and the `frames_seen` of the last one.
#[derive(Debug, Clone)]
struct Newcomer {
    position: Vec3,
    diameter_mm: f32,
    /// Sightings that counted towards `new_marker_sightings` (all of them outside suspect mode;
    /// in suspect mode only the trusted ones — a suspect sighting never counts).
    sightings: u32,
    /// Suspect sightings seen (suspect mode): they keep the newcomer alive (`last_frame`) and are
    /// recorded in `seen_in` for the observations, but are not counted and not averaged into the
    /// position.
    suspect_sightings: u32,
    last_frame: u64,
    /// Position in the sensor frame at the last counted sighting.
    last_sensor: Vec3,
    /// Frame index and sensor-frame position of every sighting (counted and suspect), for the
    /// observations recorded for Global Marker refinement once the marker joins the map.
    seen_in: Vec<(u64, Vec3)>,
}

/// A marker that joined the map during this run, with how its sightings split between trusted and
/// suspect (diagnostics: `examples/marker_map_replay` prints these and the delay against a run
/// with the rules off).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FoundedMarker {
    /// Map marker id.
    pub id: u32,
    /// `frames_seen` of the frame it joined on.
    pub frame: u64,
    /// Position in the map frame, mm.
    pub position: Vec3,
    /// Sightings that counted towards `new_marker_sightings` (1 for a first-map entry).
    pub trusted_sightings: u32,
    /// Suspect sightings seen up to the join (not counted; 1 for a suspect first-map entry).
    pub suspect_sightings: u32,
    /// Joined on suspect evidence alone: a provisional entry that carries the pose but is
    /// dropped unless trusted sightings confirm it (review 2026-12-22, H1/M5).
    pub provisional: bool,
}

/// A map marker that joined on suspect evidence: it carries the pose like any marker, but it is
/// dropped unless trusted sightings confirm it (review 2026-12-22, H1/M1/M5).
#[derive(Debug, Clone, Copy)]
struct ProvisionalMarker {
    id: u32,
    /// Trusted matched sightings since joining (on frames that grow the map).
    trusted_sightings: u32,
    /// `frames_seen` of the last trusted sighting (of joining, when never trusted yet).
    last_trusted_frame: u64,
}

/// Trusted matched sightings that confirm a provisional map marker (make it permanent).
const PROVISIONAL_CONFIRM_SIGHTINGS: u32 = 3;

/// Spare entries the first map keeps above `fixed_min_inliers` when suspect markers are
/// available: losing one or two trusted markers must not cut the map below a fixed pose
/// (review 2026-12-22, H1).
const FIRST_MAP_MARGIN: usize = 2;

/// The first map's entries from one frame's markers: every trusted marker permanently, and —
/// while the trusted ones alone would leave the map below `min` + [`FIRST_MAP_MARGIN`] — up to
/// that margin's worth of suspect markers (in detection order) as *provisional* entries.
/// Returns the marker indices of (permanent, provisional) entries.
///
/// Review 2026-12-22, H1/M1: the old rule left suspects out as soon as `fixed_min_inliers`
/// trusted markers remained, cutting the map to exactly four entries (losing one or two lost
/// the pass), and with fewer trusted than that founded every suspect for good.
fn first_map_split(markers: &[Marker3D], min: usize) -> (Vec<usize>, Vec<usize>) {
    let permanent: Vec<usize> = markers.iter().enumerate().filter(|(_, m)| !m.suspect).map(|(i, _)| i).collect();
    let mut provisional = Vec::new();
    if permanent.len() < min + FIRST_MAP_MARGIN {
        let needed = min + FIRST_MAP_MARGIN - permanent.len();
        provisional = markers.iter().enumerate().filter(|(_, m)| m.suspect).take(needed).map(|(i, _)| i).collect();
    }
    (permanent, provisional)
}

/// Adds the first map's entries from `markers` (sensor frame) placed at `pose` (see
/// [`first_map_split`]). Returns (marker index, map id, provisional) per added marker.
#[allow(clippy::too_many_arguments)]
fn add_first_map(
    map: &mut MarkerMap,
    markers: &[Marker3D],
    pose: &Transform,
    min: usize,
    frames_seen: u64,
    provisional: &mut Vec<ProvisionalMarker>,
    founded: &mut Vec<FoundedMarker>,
) -> Vec<(usize, u32, bool)> {
    let (permanent, prov) = first_map_split(markers, min);
    let mut added = Vec::with_capacity(permanent.len() + prov.len());
    for (idx, is_prov) in permanent.iter().map(|&i| (i, false)).chain(prov.iter().map(|&i| (i, true))) {
        let m = &markers[idx];
        let pos = pose.transform_point3(m.position);
        let id = map.add(pos, m.diameter_mm);
        if is_prov {
            provisional.push(ProvisionalMarker { id, trusted_sightings: 0, last_trusted_frame: frames_seen });
        }
        founded.push(FoundedMarker {
            id,
            frame: frames_seen,
            position: pos,
            trusted_sightings: u32::from(!m.suspect),
            suspect_sightings: u32::from(m.suspect),
            provisional: is_prov,
        });
        added.push((idx, id, is_prov));
    }
    added
}

/// A newcomer's sighting counts only when it is at least this far, in the sensor frame, from
/// the last counted one: a wrong left/right pairing repeats at the same place while the scanner
/// is held still, and would otherwise join the map after half a second; once the scanner moves
/// it lands somewhere else in the world.
const NEWCOMER_MIN_SHIFT_MM: f32 = 1.0;

/// A fingerprint of an IR pair, to tell a repeated pair from a new one: every third byte of both
/// images, hashed in eight independent lanes (one dependent multiply per byte, as a single FNV
/// chain, took ~1 ms on a 1280x1024 pair, twice per frame; the lanes run at the multiplier's
/// throughput instead of its latency). Only compared with other fingerprints of the same run.
pub fn ir_fingerprint(ir: &scancraft_core::IrImages) -> u64 {
    const PRIME: u64 = 0x100000001b3;
    const LANES: usize = 8;
    let mut lanes = [0xcbf29ce484222325u64; LANES];
    let mut tail = 0u64;
    for data in std::iter::once(&ir.left.data).chain(ir.right.iter().map(|r| &r.data)) {
        // 24 bytes per step: bytes 0, 3, 6, ... 21 go to lanes 0..8.
        let mut blocks = data.chunks_exact(3 * LANES);
        for block in &mut blocks {
            for (i, lane) in lanes.iter_mut().enumerate() {
                *lane = (*lane ^ block[3 * i] as u64).wrapping_mul(PRIME);
            }
        }
        for &v in blocks.remainder().iter().step_by(3) {
            tail = (tail ^ v as u64).wrapping_mul(PRIME);
        }
        // The two images stay distinguishable from each other (swapping them changes the hash).
        tail = (tail ^ 0x9e3779b97f4a7c15).wrapping_mul(PRIME);
    }
    let mut h = tail;
    for lane in lanes {
        h = (h ^ lane).wrapping_mul(PRIME);
        h ^= h >> 29;
    }
    h
}

/// What marker detection found in one frame, before the tracker's pose logic sees it.
#[derive(Debug, Clone)]
pub struct FrameDetection {
    /// Markers triangulated in this frame (sensor frame).
    pub markers: Vec<Marker3D>,
    /// Dots found in the left image as delivered (raw coordinates for raw pairs).
    pub dots: Vec<DotState>,
    /// For each marker in `markers`, its dot in `dots`.
    pub marker_dots: Vec<Option<usize>>,
    pub detected_left: usize,
    pub detected_right: usize,
    pub image_size: (u32, u32),
    /// The right principal-point correction the geometry used, px.
    pub right_cx_offset: f32,
    /// [`ir_fingerprint`] of the frame's IR pair, so the sequential stage need not hash the images
    /// again (it asks whether the pair repeats the previous one).
    pub fingerprint: u64,
}

/// Finds one frame's markers without the tracker's state, so a worker thread can do it while
/// the tracker's pose logic stays sequential (`MarkerTracker::estimate_detected`). Holds a
/// copy of the tracker's configuration and its principal-point correction, if already known;
/// otherwise the correction is derived from the rig, and `detect` returns `None` while it would
/// have to be estimated from on-device depth (that estimate is stateful).
#[derive(Debug, Clone)]
pub struct MarkerDetection {
    config: MarkerTrackerConfig,
    right_cx_offset: Option<f32>,
}

impl MarkerDetection {
    pub fn new(config: MarkerTrackerConfig, right_cx_offset: Option<f32>) -> Self {
        Self { config, right_cx_offset }
    }

    /// `None` without a usable IR pair, or while the right principal point offset is unknown.
    pub fn detect(&self, frame: &SensorFrame) -> Option<FrameDetection> {
        self.detect_with(frame, false)
    }

    /// [`detect`](Self::detect); `split_sides` runs the two images on two threads (the tracker
    /// does; a frame pool preparing several frames at once should not, the pool fills the cores).
    pub fn detect_with(&self, frame: &SensorFrame, split_sides: bool) -> Option<FrameDetection> {
        let ir = frame.ir.as_ref()?;
        ir.right.as_ref()?;
        let rig = ir.rig.as_ref()?;
        let raw_cameras = match (ir.rectified, rig.rectification.as_ref()) {
            (true, _) => None,
            (false, Some(r)) => Some(r),
            (false, None) => return None,
        };
        let offset = self
            .right_cx_offset
            .or_else(|| raw_cameras.map(|r| r.right_cx as f32 - rig.intrinsics.cx))
            .or((rig.disparity_offset_px != 0.0).then_some(rig.disparity_offset_px))?;
        run_detection(frame, ir, rig, raw_cameras, offset, &self.config, split_sides)
    }
}

/// Detection and stereo for one frame with explicit settings (no tracker state).
fn run_detection(
    frame: &SensorFrame,
    ir: &scancraft_core::IrImages,
    rig: &scancraft_core::StereoRig,
    raw_cameras: Option<&scancraft_core::stereo::StereoRectification>,
    right_cx_offset: f32,
    config: &MarkerTrackerConfig,
    split_sides: bool,
) -> Option<FrameDetection> {
    let right = ir.right.as_ref()?;
    let geo = StereoGeometry::from_rig(rig, right_cx_offset);
    let detector = config.detector_for(ir.left.width, raw_cameras.is_some());
    // Left and right in parallel by default: on the 1280x1024 laser pairs each takes ~10 ms.
    let detect_both = |detector: &DetectorConfig| -> (Vec<crate::detect::Marker2D>, Vec<crate::detect::Marker2D>) {
        if split_sides {
            std::thread::scope(|scope| {
                let other = scope.spawn(|| detect_markers(right, detector));
                let left = detect_markers(&ir.left, detector);
                (left, other.join().expect("marker detection thread"))
            })
        } else {
            (detect_markers(&ir.left, detector), detect_markers(right, detector))
        }
    };
    let _s = scancraft_core::prof::span("prep.markers.detect");
    let (raw_left, mut right_dots) = detect_both(&detector);
    drop(_s);
    let mut left = raw_left.clone();
    if let Some(r) = raw_cameras {
        for (dots, camera) in [(&mut left, &r.left), (&mut right_dots, &r.right)] {
            for d in dots.iter_mut() {
                let (u, v) = camera.rectify(d.x as f64, d.y as f64);
                (d.x, d.y) = (u as f32, v as f32);
            }
        }
    }
    let stereo = match raw_cameras {
        Some(_) => StereoConfig {
            max_area_ratio: config.stereo.max_area_ratio.max(config.raw_max_area_ratio),
            max_depth_mm: config.stereo.max_depth_mm.min(config.raw_max_depth_mm),
            max_diameter_mm: config.stereo.max_diameter_mm.min(config.raw_max_diameter_mm),
            ..config.stereo.clone()
        },
        None => config.stereo.clone(),
    };
    let markers = match_stereo(&left, &right_dots, &geo, &stereo, frame.depth.as_ref());
    let mut dots: Vec<DotState> =
        raw_left.iter().map(|d| DotState { x: d.x, y: d.y, radius: d.major.max(d.minor), triangulated: false, tracking: false, fixed: false }).collect();
    let marker_dots = markers
        .iter()
        .map(|m| {
            let i = left.iter().position(|d| (d.x - m.left.x).abs() < 1e-3 && (d.y - m.left.y).abs() < 1e-3);
            if let Some(i) = i {
                dots[i].triangulated = true;
            }
            i
        })
        .collect();
    Some(FrameDetection {
        markers,
        dots,
        marker_dots,
        detected_left: left.len(),
        detected_right: right_dots.len(),
        image_size: (ir.left.width, ir.left.height),
        right_cx_offset,
        fingerprint: {
            let _s = scancraft_core::prof::span("prep.markers.fingerprint");
            ir_fingerprint(ir)
        },
    })
}

impl MarkerTracker {
    /// Marker tracking / Global Marker phase 1: starts with an empty map that grows.
    pub fn new(config: MarkerTrackerConfig) -> Self {
        Self::with_map(config, MarkerMap::new(), MapMode::Build)
    }

    /// Global Marker phase 2: track against a finished map without changing it. The map's frame
    /// becomes the pass frame (the first frame's pose comes from the map).
    pub fn with_fixed_map(config: MarkerTrackerConfig, map: MarkerMap) -> Self {
        Self::with_map(config, map, MapMode::Fixed)
    }

    pub fn with_map(config: MarkerTrackerConfig, map: MarkerMap, mode: MapMode) -> Self {
        Self {
            right_cx_offset: config.right_cx_offset,
            config,
            mode,
            map: Arc::new(Mutex::new(map)),
            offset_attempts: 0,
            offset_samples: Vec::new(),
            frames_seen: 0,
            pending: None,
            previous_pose: None,
            track: [None, None],
            candidate: None,
            off_track_frames: 0,
            unverified: None,
            newcomers: Vec::new(),
            founded: Vec::new(),
            seeded: false,
            observations: Arc::new(Mutex::new(Vec::new())),
            last_markers: Vec::new(),
            last_ir_fingerprint: None,
            report: FrameReport::default(),
            state: MarkerFrameState::default(),
            marker_dots: Vec::new(),
            split: None,
            two_set_bits: 0,
            weak_turn: None,
            first_frame_waits: 0,
            first_map_waits: 0,
            provisional: Vec::new(),
        }
    }

    /// Turntable passes: markers on the static table around the turntable are told apart from the
    /// turntable's and kept out of the object's pose and map ([`crate::split`]).
    pub fn enable_turntable_split(&mut self) {
        if self.split.is_none() {
            self.split = Some(SceneSplit::new());
        }
    }

    /// Discard this session's provisional map while retaining the handles held by
    /// the Global Marker recorder, the stereo offset and any original map.
    pub fn restart_on_turntable(&mut self, seed: Option<MarkerMap>) {
        let mut next = Self::with_map(self.config.clone(), MarkerMap::new(), self.mode);
        next.right_cx_offset = self.right_cx_offset;
        next.map = self.map.clone();
        next.observations = self.observations.clone();
        next.observations.lock().unwrap().clear();
        if self.mode == MapMode::Build {
            *next.map.lock().unwrap() = MarkerMap::new();
            if let Some(map) = seed.filter(|m| !m.is_empty()) {
                next.seed_map(map);
            }
        }
        next.enable_turntable_split();
        *self = next;
    }

    /// True in a turntable pass ([`enable_turntable_split`](Self::enable_turntable_split)).
    pub fn splits_scene(&self) -> bool {
        self.split.is_some()
    }

    /// The turntable region the depth found (sensor frame of the depth source); labels markers by
    /// where they lie until their motion says more. Ignored outside turntable passes.
    pub fn set_turntable_region(&mut self, region: Option<CarrierRegion>) {
        if let Some(split) = self.split.as_mut() {
            split.set_region(region);
        }
    }

    /// Turntable passes: sensor_start <- sensor_now, measured by the static table's markers
    /// (about identity on a tripod), from the first frame it was measured on; `None` before.
    pub fn scene_motion(&self) -> Option<Transform> {
        self.split.as_ref().and_then(|s| s.scene_motion())
    }

    /// The static scene's markers (table frame = the sensor frame of the pass's first frame).
    pub fn scene_markers(&self) -> Vec<Vec3> {
        self.split.as_ref().map(|s| s.scene_positions()).unwrap_or_default()
    }

    /// Starts a growing map (Marker tracking, Global Marker without a stored map) from markers
    /// the same set-up was captured with: the pass's own map when a pass is continued, the
    /// placed passes' markers in the project frame for a Same Position pass. `map` is in the frame
    /// the slam tracker works in (pass frame, or project frame for a seeded tracker).
    ///
    /// The scanner has been put down and picked up since: until the first pose on the track the
    /// last slam pose is no guess at all. The first frames are matched against the whole map
    /// (`register_global`) and a pose is `Fixed` only when it is strong (at least
    /// `reloc_min_inliers` markers, `reloc_min_fraction` of those seen) or was confirmed over
    /// `reloc_confirm_frames` frames in a row, as any relocalisation; nothing is anchored at the
    /// last pose. A fresh map's first frame used to define the map at that last pose, so a
    /// continued pass fused its first frames where the previous session had ended (2026-12-10,
    /// Cross Lines + Marker over USB, ten minutes and a moved scanner later). Once located the
    /// map grows as usual; the seeded markers carry [`SEED_OBSERVATIONS`] observations so new
    /// sightings refine them only slowly. A fixed map (Global Marker step 2) is left alone.
    pub fn seed_map(&mut self, mut map: MarkerMap) {
        if self.mode != MapMode::Build {
            return;
        }
        for m in &mut map.markers {
            m.observations = m.observations.max(SEED_OBSERVATIONS);
        }
        map.continue_ids();
        *self.map.lock().unwrap_or_else(|e| e.into_inner()) = map;
        self.seeded = true;
        self.pending = None;
        self.track = [None, None];
        self.candidate = None;
    }

    /// True if the map was seeded ([`seed_map`](Self::seed_map)).
    pub fn is_seeded(&self) -> bool {
        self.seeded
    }

    /// False while a seeded map has not given a pose on the track yet: its poses are then
    /// relocalisations that must be strong or confirmed to be `Fixed`.
    pub fn located(&self) -> bool {
        !self.seeded || self.track[0].is_some()
    }

    /// Starts an unseeded growing map over once the slam tracker has located itself without
    /// this tracker (Continue Pass or Same Position with too few markers to seed a map, dense
    /// depth): whatever was anchored at a stale pose is dropped, and the next frame's markers are
    /// placed only once that frame's pose is known (as on the second frame of a pass), never at
    /// the previous frame's pose.
    pub fn restart_map(&mut self) {
        if self.mode != MapMode::Build || self.seeded {
            return;
        }
        *self.map.lock().unwrap_or_else(|e| e.into_inner()) = MarkerMap::new();
        self.frames_seen = 1;
        self.pending = None;
        self.previous_pose = None;
        self.track = [None, None];
        self.candidate = None;
        self.off_track_frames = 0;
        self.unverified = None;
        self.newcomers.clear();
        self.founded.clear();
        self.first_map_waits = 0;
        self.provisional.clear();
    }

    /// Handle to the live map (keep it before boxing the tracker into a pipeline).
    pub fn map(&self) -> SharedMarkerMap {
        self.map.clone()
    }

    pub fn mode(&self) -> MapMode {
        self.mode
    }

    /// Handle to the recorded observations (Global Marker phase 1), shared like [`Self::map`].
    pub fn observations(&self) -> SharedObservations {
        self.observations.clone()
    }

    /// The markers that joined the map during this run, with their trusted / suspect sighting
    /// counts and the frame each joined on (diagnostics, `examples/marker_map_replay`).
    pub fn founded_markers(&self) -> &[FoundedMarker] {
        &self.founded
    }

    /// Markers triangulated in the last frame (sensor frame).
    pub fn last_markers(&self) -> &[Marker3D] {
        &self.last_markers
    }

    pub fn report(&self) -> &FrameReport {
        &self.report
    }

    /// The last frame's dots and their fate (for the camera view).
    /// True if this frame's IR pair is a repeat of the last one passed to `estimate` (the POP 4
    /// repeats the IR planes on every other packet): it carries no new marker information.
    pub fn is_repeated_ir(&self, frame: &SensorFrame) -> bool {
        frame.ir.as_ref().is_some_and(|ir| self.last_ir_fingerprint == Some(ir_fingerprint(ir)))
    }

    /// [`is_repeated_ir`](Self::is_repeated_ir) for a frame whose pair was fingerprinted already
    /// ([`FrameDetection::fingerprint`]).
    pub fn is_repeated_fingerprint(&self, fingerprint: u64) -> bool {
        self.last_ir_fingerprint == Some(fingerprint)
    }

    pub fn frame_state(&self) -> &MarkerFrameState {
        &self.state
    }

    /// Marks the dots of the markers that carried the pose (`pairs`: (marker index, map index)).
    fn mark_tracking(&mut self, pairs: &[(usize, usize)], map_ids: &[u32]) {
        for &(s, t) in pairs {
            if let Some(d) = self.marker_dots.get(s).copied().flatten() {
                self.state.dots[d].tracking = true;
            }
            if let Some(&id) = map_ids.get(t) {
                self.state.matched_map.push(id);
            }
        }
    }

    /// The right principal-point offset in use (estimated or configured).
    pub fn right_cx_offset(&self) -> Option<f32> {
        self.right_cx_offset
    }

    /// Detection + stereo for one frame, in the sensor frame. `None` if the frame has no IR pair.
    pub fn detect(&mut self, frame: &SensorFrame) -> Option<Vec<Marker3D>> {
        let ir = frame.ir.as_ref()?;
        ir.right.as_ref()?;
        let rig = ir.rig.as_ref()?;
        // Raw (unrectified) pairs, as the laser-line modes deliver them, need the raw camera
        // models: dots are found in the raw images and only their centres are rectified.
        let raw_cameras = match (ir.rectified, rig.rectification.as_ref()) {
            (true, _) => None,
            (false, Some(r)) => Some(r),
            (false, None) => {
                log::warn!("marker tracking needs a rectified IR pair or the raw camera models");
                return None;
            }
        };
        if self.right_cx_offset.is_none() {
            if let Some(r) = raw_cameras {
                self.right_cx_offset = Some(r.right_cx as f32 - rig.intrinsics.cx);
            }
        }
        // The rig's calibrated offset (cx_right - cx_left) when the driver provides one; the
        // depth-based estimate is only a fallback (it fails when markers sit outside the depth
        // window or on black surfaces without depth).
        if self.right_cx_offset.is_none() && rig.disparity_offset_px != 0.0 {
            self.right_cx_offset = Some(rig.disparity_offset_px);
        }
        if self.right_cx_offset.is_none() && self.offset_attempts < 20 {
            if let Some(depth) = frame.depth.as_ref().filter(|d| d.width == rig.width && d.height == rig.height) {
                self.offset_attempts += 1;
                self.offset_samples.extend(right_cx_offset_samples(ir, depth, rig.intrinsics.fx, rig.baseline_mm));
                self.right_cx_offset = offset_from_samples(&mut self.offset_samples);
                if let Some(o) = self.right_cx_offset {
                    log::info!("marker stereo: right principal point offset {o:.2} px (from on-device depth)");
                }
            } else {
                self.offset_attempts = u32::MAX;
            }
        }
        let detection = run_detection(frame, ir, rig, raw_cameras, self.right_cx_offset.unwrap_or(0.0), &self.config, true)?;
        Some(self.apply_detection(detection))
    }

    /// Applies a [`FrameDetection`] (made here, or by a [`MarkerDetection`] snapshot on a worker
    /// thread): sets the report and the overlay state and returns the markers.
    fn apply_detection(&mut self, detection: FrameDetection) -> Vec<Marker3D> {
        self.report = FrameReport {
            detected_left: detection.detected_left,
            detected_right: detection.detected_right,
            triangulated: detection.markers.len(),
            ..Default::default()
        };
        self.marker_dots = detection.marker_dots;
        self.state = MarkerFrameState { image_size: detection.image_size, dots: detection.dots, matched_map: Vec::new(), stale: false };
        self.last_markers = detection.markers.clone();
        detection.markers
    }

    /// Pose hint for this frame. `last_pose` is the tracker's latest accepted pose
    /// (world <- sensor).
    pub fn estimate(&mut self, frame: &SensorFrame, last_pose: &Transform) -> Option<PoseHint> {
        let fp = ir_fingerprint(frame.ir.as_ref()?);
        if self.last_ir_fingerprint.replace(fp) == Some(fp) {
            self.report = FrameReport {
                stale_ir: true,
                map_size: self.map.lock().unwrap().len(),
                split: self.split.as_ref().map(|s| *s.report()),
                two_sets: self.report.two_sets,
                ..Default::default()
            };
            // The same image as last frame: same dots, but they observe nothing new.
            self.state.stale = true;
            self.last_markers.clear();
            return None;
        }
        let markers = self.detect(frame)?;
        self.estimate_markers(frame, markers, last_pose)
    }

    /// [`estimate`](Self::estimate) with the frame's dots already found ([`MarkerDetection`] on
    /// a worker thread). The result is identical: the detection reads the tracker's
    /// configuration and the rig, never its pose state.
    pub fn estimate_detected(&mut self, frame: &SensorFrame, detection: FrameDetection, last_pose: &Transform) -> Option<PoseHint> {
        frame.ir.as_ref()?;
        let fp = detection.fingerprint;
        if self.last_ir_fingerprint.replace(fp) == Some(fp) {
            self.report = FrameReport {
                stale_ir: true,
                map_size: self.map.lock().unwrap().len(),
                split: self.split.as_ref().map(|s| *s.report()),
                two_sets: self.report.two_sets,
                ..Default::default()
            };
            self.state.stale = true;
            self.last_markers.clear();
            return None;
        }
        let _s = scancraft_core::prof::span("markers.apply_detection");
        let markers = self.apply_detection(detection);
        drop(_s);
        let _s = scancraft_core::prof::span("markers.estimate_markers");
        self.estimate_markers(frame, markers, last_pose)
    }

    /// The pose logic after a frame's markers are known.
    fn estimate_markers(&mut self, frame: &SensorFrame, markers: Vec<Marker3D>, last_pose: &Transform) -> Option<PoseHint> {
        // Turntable passes: the static table's markers come out first; what is left is the
        // object's (and markers not decided yet), each with where it lies (`zones`).
        let (markers, mut zones) = match self.split.as_mut() {
            Some(split) => {
                let positions: Vec<Vec3> = markers.iter().map(|m| m.position).collect();
                let flags: Vec<bool> = markers.iter().map(|m| m.suspect).collect();
                if split.wait_for_region(&positions) {
                    self.report.split = Some(*split.report());
                    return None;
                }
                // The object's last pose places the markers in its world, where the turntable's
                // top stays put; not before a seeded or stored map has located the scanner.
                let located = self.track[0].is_some() || (self.mode == MapMode::Build && !self.seeded);
                let all_zones = split.separate(&positions, &flags, &self.config.matching, self.frames_seen + 1, located.then_some(last_pose));
                self.report.split = Some(*split.report());
                let (mut kept, mut kept_dots, mut kept_zones) = (Vec::new(), Vec::new(), Vec::new());
                for (i, (m, z)) in markers.into_iter().zip(all_zones).enumerate() {
                    let dot = self.marker_dots.get(i).copied().flatten();
                    if z == Zone::Static {
                        if let Some(d) = dot {
                            self.state.dots[d].fixed = true;
                        }
                    } else {
                        kept.push(m);
                        kept_dots.push(dot);
                        kept_zones.push(z);
                    }
                }
                self.marker_dots = kept_dots;
                (kept, Some(kept_zones))
            }
            None => (markers, None),
        };
        // The first frame of a turntable pass maps only what lies on the turntable: the markers
        // inside the object's cylinder (or with no region, all but the table's), and the rim's
        // too when those are fewer than a pose needs (the cylinder is the object's, a small
        // object on a big turntable leaves most of its stickers outside). With fewer still it
        // waits for a better frame (nothing is defined yet), at most `FIRST_FRAME_WAIT` frames,
        // then takes every marker not known to be the table's: motion and the two-set guard
        // sort them out later. (Before the 2026-12-12 review it waited for good: a pass with
        // exactly three stickers inside the cylinder never started.)
        let mut markers = markers;
        let fresh = self.frames_seen == 0 && self.mode == MapMode::Build && !self.seeded && self.map.lock().unwrap_or_else(|e| e.into_inner()).is_empty();
        let mut first_keep: Option<Vec<bool>> = None;
        if let (Some(z), true) = (zones.as_ref(), fresh) {
            let min = self.config.fixed_min_inliers;
            let tiers: [fn(&Zone) -> bool; 3] = [
                |z| matches!(z, Zone::Object | Zone::Unknown),
                |z| matches!(z, Zone::Object | Zone::Unknown | Zone::Rim),
                |z| *z != Zone::Static,
            ];
            let usable = |tier: fn(&Zone) -> bool| z.iter().filter(|z| tier(z)).count();
            // Review 2026-12-22, L2: the tiers a pose can be built from count *trusted* markers,
            // so a suspect cannot pick a tier (and found the map) while trusted markers wait in
            // a wider one. The post-wait fallback still counts every marker so a pass can start.
            let usable_trusted = |tier: fn(&Zone) -> bool| z.iter().zip(markers.iter()).filter(|(z, m)| tier(z) && !m.suspect).count();
            let tier = if usable_trusted(tiers[0]) >= min {
                tiers[0]
            } else if usable_trusted(tiers[1]) >= min {
                tiers[1]
            } else if self.first_frame_waits >= FIRST_FRAME_WAIT && usable(tiers[2]) >= min {
                log::info!("marker tracking: too few markers on the turntable for the first map; taking all but the table's");
                tiers[2]
            } else {
                self.first_frame_waits += 1;
                return None;
            };
            first_keep = Some(z.iter().map(tier).collect());
        }
        self.frames_seen += 1;
        let mut map = self.map.lock().unwrap();
        self.report.map_size = map.len();

        // Markers from a frame before the map existed: that frame's pose is now `last_pose`.
        if let Some(p) = self.pending.take() {
            if map.is_empty() && self.mode == MapMode::Build {
                let min = self.config.fixed_min_inliers;
                let trusted = p.iter().filter(|m| !m.suspect).count();
                let cur_trusted = markers.iter().filter(|m| !m.suspect).count();
                // Review 2026-12-22, M1: with fewer trusted markers than a fixed pose needs,
                // wait for a better frame (up to FIRST_FRAME_WAIT) instead of founding the map
                // on suspects. The current frame wins whenever it can found a map at all: it is
                // the freshest, and `last_pose` is its pose (the pending frame's markers placed
                // at it would carry a frame of motion into the map). A turntable pass keeps its
                // zone-filtered pending markers, and the pending frame wins when it has more
                // trusted markers than the current one.
                let use_current = self.split.is_none() && markers.len() >= min && cur_trusted >= trusted;
                let build_from: &[Marker3D] = if use_current { &markers } else { &p };
                let enough = build_from.iter().filter(|m| !m.suspect).count() >= min;
                if !enough && build_from.len() >= min && self.first_map_waits < FIRST_FRAME_WAIT {
                    self.first_map_waits += 1;
                    self.pending = Some(if self.split.is_some() { p } else { markers.clone() });
                    return None;
                }
                add_first_map(&mut map, build_from, last_pose, min, self.frames_seen, &mut self.provisional, &mut self.founded);
                // That frame is the first pose on the track.
                self.track = [Some((if use_current { self.frames_seen } else { self.frames_seen - 1 }, *last_pose)), None];
            }
        }
        if markers.len() < 3 {
            return None;
        }
        // A seeded map before its first pose on the track: the slam tracker's pose is stale.
        let seeking = self.seeded && self.track[0].is_none();
        if map.is_empty() {
            if self.mode == MapMode::Fixed || self.seeded {
                return None;
            }
            // A map seeded from fewer markers than a fixed pose needs can never give one, and in
            // the laser modes the slam tracker starts only on a fixed pose: a live Single Line
            // run stayed Idle for all 297 frames after a start-up frame seeded 3 markers
            // (2026-12-06). Wait for a frame with enough.
            if markers.len() < self.config.fixed_min_inliers {
                return None;
            }
            if self.frames_seen == 1 {
                // First frame of the pass: it defines the world frame together with the tracker.
                // (A turntable pass maps only the markers on the turntable; the undecided ones
                // join once their motion says so.)
                if let Some(keep) = first_keep.as_ref() {
                    let mut k = keep.iter();
                    markers.retain(|_| *k.next().unwrap());
                    let mut k = keep.iter();
                    self.marker_dots.retain(|_| *k.next().unwrap());
                    if let Some(split) = self.split.as_mut() {
                        split.note_object_pose(last_pose);
                    }
                }
                // Review 2026-12-22, M1: with fewer trusted markers than a fixed pose needs,
                // wait for a better frame instead of founding the map on suspects (a laser mode
                // needs a fixed pose to start at all, so the wait is bounded by
                // FIRST_FRAME_WAIT and then builds with provisional suspects).
                let trusted = markers.iter().filter(|m| !m.suspect).count();
                if trusted < self.config.fixed_min_inliers && self.first_map_waits < FIRST_FRAME_WAIT {
                    self.first_map_waits += 1;
                    self.pending = Some(markers);
                    return None;
                }
                let added = add_first_map(&mut map, &markers, last_pose, self.config.fixed_min_inliers, self.frames_seen, &mut self.provisional, &mut self.founded);
                let mut obs: Vec<(u32, Vec3, bool)> = Vec::with_capacity(added.len());
                for &(i, id, _) in &added {
                    obs.push((id, markers[i].position, markers[i].suspect));
                }
                if self.config.record_observations {
                    self.observations.lock().unwrap().push(FrameObservation { frame_index: frame.frame_index, pose: *last_pose, markers: obs.clone() });
                }
                self.report.map_size = map.len();
                self.report.hint = Some(HintKind::Fixed);
                self.report.inliers = added.len();
                // Every added marker defines the map, so every one carries the (identity) pose.
                let ids: Vec<u32> = added.iter().map(|&(_, id, _)| id).collect();
                let pairs: Vec<(usize, usize)> = added.iter().enumerate().map(|(k, &(i, _, _))| (i, k)).collect();
                drop(map);
                self.mark_tracking(&pairs, &ids);
                self.previous_pose = Some(*last_pose);
                self.track = [Some((self.frames_seen, *last_pose)), None];
                return Some(PoseHint { pose: *last_pose, kind: HintKind::Fixed });
            }
            self.pending = Some(markers);
            return None;
        }

        // Constant-velocity guess from the last two accepted poses.
        let guess = match self.previous_pose {
            Some(prev) => compose(&compose(last_pose, &prev.inverse()), last_pose),
            None => *last_pose,
        };
        // Against a finished map the first frame's pose is wherever the scanner is in the map's
        // frame, far from any guess; a fixed map never grows, so it keeps the plain rule.
        let locating = self.track[0].is_none() && self.mode == MapMode::Fixed;
        self.previous_pose = Some(*last_pose);
        // The same prediction from this tracker's own poses on the track: the last one moved on
        // by the velocity between the last two (over any frames without a pose), with the number
        // of frames it has to cover (the gates grow with it, up to `reloc_max_gap_frames`).
        let max_gap = self.config.reloc_max_gap_frames.max(1);
        let own = self.track[0].map(|(n1, p1)| {
            let frames = self.frames_seen.saturating_sub(n1).saturating_sub(self.off_track_frames).clamp(1, max_gap);
            let p = match self.track[1] {
                // Translation and turn per frame between the last two, carried over `frames`.
                Some((n2, p2)) if n1 > n2 => compose(&scale_step(&compose(&p1, &p2.inverse()), frames as f32 / (n1 - n2) as f32), &p1),
                _ => p1,
            };
            (p, frames)
        });
        let positions: Vec<Vec3> = markers.iter().map(|m| m.position).collect();
        let world = map.positions();
        // Nearby solutions first (the slam guess, this tracker's own prediction, the last slam
        // pose), the global search only when none fits: a stale slam guess must not hand the
        // choice to the global search while the right pose is next to the own prediction.
        // A seeded map that has not located the scanner yet searches the whole map only.
        let near = |g: &Transform| if seeking { None } else { register_near(&positions, &world, &self.config.matching, g) };
        let nearby = near(&guess).or_else(|| own.as_ref().and_then(|(p, _)| near(p))).or_else(|| near(last_pose));
        let found_nearby = nearby.is_some();
        let m: RigidMatch = nearby.or_else(|| register_global(&positions, &world, &self.config.matching))?;
        // One marker off its place spoils a fit that the others agree on: try once without the
        // worst pair while enough markers stay for a fixed pose. Only for a nearby fit: on a
        // global match a trimmed pair would let a wrong solution pass the fit limit.
        let m = match drop_worst_pair(&positions, &world, &m) {
            Some(trim) if found_nearby && m.rms_mm > self.config.fixed_max_rms_mm && trim.inliers() >= self.config.fixed_min_inliers && trim.rms_mm <= self.config.fixed_max_rms_mm => trim,
            _ => m,
        };
        // Two rigid marker groups in the map: in a turntable pass the one whose pose keeps the
        // object still on the table is the table's (mapped by a wrong seed, or without a turntable
        // region); its markers move to the scene map and the other group carries the pose. In a
        // handheld pass it is only noted (`FrameReport::two_sets`).
        let good = |r: &RigidMatch| r.inliers() >= self.config.fixed_min_inliers && r.rms_mm <= self.config.fixed_max_rms_mm;
        let check_two_sets = good(&m) && !seeking && two_set_check_due(self.split.is_some(), self.mode, self.frames_seen);
        let second = if check_two_sets {
            // A turntable pass's map is the turntable's stickers (tens): searched whole. A
            // handheld map can hold hundreds, and there the check is only a hint for a turntable
            // left on Handheld (a small map): bounded, see `TwoSetLimits`.
            let limits = if self.split.is_some() { TwoSetLimits::TURNTABLE } else { TwoSetLimits::HINT };
            second_set(&positions, &world, &m, &self.config, limits)
        } else {
            None
        };
        let mut m = m;
        let mut positions = positions;
        match (self.split.as_mut(), second.clone()) {
            (Some(split), Some(b)) if self.mode == MapMode::Build => {
                let (a_still, b_still) = (split.keeps_table_still(&m.transform, 2.0, 0.7), split.keeps_table_still(&b.transform, 2.0, 0.7));
                // (static group, its pose, the other group's pose)
                // Compare rotations in the two maps. Sensor rotation cancels, including
                // for a handheld scanner. A single chance fit cannot confirm a weak group.
                let carrying_is_table = matches!((a_still, b_still), (Some(true), Some(false)));
                let mut turned = false;
                if carrying_is_table && b.inliers() < self.config.reloc_min_inliers {
                    let ids: Vec<u32> = b.pairs.iter().map(|&(_, t)| map.markers[t].id).collect();
                    let relative = (b.transform.rotation * m.transform.rotation.conjugate()).normalize();
                    turned = weak_fit(&mut self.weak_turn, self.frames_seen, ids, relative);
                } else {
                    self.weak_turn = None;
                }
                let static_group = match (a_still, b_still) {
                    (Some(true), Some(false)) if b.inliers() >= self.config.reloc_min_inliers || turned => {
                        self.weak_turn = None;
                        Some((m.clone(), b.transform))
                    }
                    (Some(false), Some(true)) => Some((b.clone(), m.transform)),
                    _ => None,
                };
                if let Some((group, other_pose)) = static_group {
                    let to_table = compose(&split.pose(), &group.transform.inverse());
                    // Review 2026-12-22, M2: a provisional entry (joined on suspect evidence) is
                    // not moved to the scene map — suspects must not create scene markers.
                    let pairs: Vec<(usize, usize)> = group
                        .pairs
                        .iter()
                        .copied()
                        .filter(|&(_, t)| !self.provisional.iter().any(|p| p.id == map.markers[t].id))
                        .collect();
                    let ids: Vec<u32> = pairs.iter().map(|&(_, t)| map.markers[t].id).collect();
                    let scene: Vec<Vec3> = pairs.iter().map(|&(_, t)| to_table.transform_point3(map.markers[t].pos())).collect();
                    split.add_scene(&scene, self.config.merge_mm);
                    split.count_relabelled(ids.len());
                    map.markers.retain(|mm| !ids.contains(&mm.id));
                    log::info!("marker tracking: {} map markers moved with the table, not the turntable: now table markers", ids.len());
                    // This frame's markers of that group are the table's too.
                    let drop: Vec<bool> = (0..markers.len()).map(|s| pairs.iter().any(|&(gs, _)| gs == s)).collect();
                    for (s, d) in drop.iter().enumerate() {
                        if let (true, Some(dot)) = (*d, self.marker_dots.get(s).copied().flatten()) {
                            self.state.dots[dot].fixed = true;
                        }
                    }
                    let mut k = drop.iter();
                    markers.retain(|_| !*k.next().unwrap());
                    let mut k = drop.iter();
                    self.marker_dots.retain(|_| !*k.next().unwrap());
                    if let Some(z) = zones.as_mut() {
                        let mut k = drop.iter();
                        z.retain(|_| !*k.next().unwrap());
                    }
                    positions = markers.iter().map(|mk| mk.position).collect();
                    let world = map.positions();
                    m = register_near_min(&positions, &world, &self.config.matching, &other_pose, 3, self.config.matching.guess_gate_mm)?;
                }
            }
            _ => {}
        }
        if self.split.is_none() {
            if check_two_sets {
                self.two_set_bits = (self.two_set_bits << 1) | second.is_some() as u32;
            }
            // Three of the last eight checks (one every fourth frame).
            self.report.two_sets = (self.two_set_bits & 0xff).count_ones() >= 3;
        }
        let world = map.positions();
        self.report.inliers = m.inliers();
        self.report.rms_mm = m.rms_mm;
        let off = |g: &Transform, frames: u64| {
            m.transform.translation.distance(g.translation) > self.config.matching.guess_gate_mm * frames as f32
                || rotation_delta(&m.transform, g).to_degrees() > self.config.reloc_max_turn_deg * frames as f32
        };
        // Seeking: every pose is a relocalisation (strong or confirmed to be fixed).
        let beyond = seeking || (!locating && off(&guess, 1) && own.as_ref().is_none_or(|(p, frames)| off(p, *frames)));
        let one_frame_near = !seeking && (!off(&guess, 1) || own.as_ref().is_some_and(|(p, frames)| *frames == 1 && !off(p, 1)));
        // Within the gates only because frames without a pose widened them.
        let widened = !locating && !beyond && !one_frame_near;
        // Close to the one-frame prediction: only such a prior may anchor the track or grow the map.
        let close = !locating && m.rms_mm <= self.config.fixed_max_rms_mm && one_frame_near;
        let strong = m.inliers() >= self.config.reloc_min_inliers && m.inliers() as f32 >= self.config.reloc_min_fraction * markers.len() as f32;
        let good_fit = m.inliers() >= self.config.fixed_min_inliers && m.rms_mm <= self.config.fixed_max_rms_mm;
        // A far pose seen again and again is where the scanner went while nothing was tracked:
        // good fits on consecutive frames that follow one constant velocity (the first step may
        // be up to three frames' gate), with no good fit of three markers near any prediction
        // competing with them, are fixed after `reloc_confirm_frames`. A far pose in a static
        // scene that a near fit contradicts (a false or new dot completing a wrong four-marker
        // match while the true markers still fit where they were) never confirms.
        // (An alternative counts only if it is a different pose: refine can reach the far pose
        // itself from a stale prediction, when the markers move less than the scanner.)
        // A pose accepted only through widened gates is checked the same way, and if contradicted
        // it is far (a short dropout on a static scanner must not let a wrong match in).
        // (Not while seeking: the guesses are stale, a fit next to them says nothing.)
        let contested = !seeking
            && (beyond || widened)
            && [Some(guess), own.map(|(p, _)| p), Some(*last_pose)].iter().flatten().any(|g| {
                // Half the guess gate: with the full one a false dot can pair with a map marker
                // next to it and spoil the three-marker fit.
                register_near_min(&positions, &world, &self.config.matching, g, 3, 0.5 * self.config.matching.guess_gate_mm)
                    .is_some_and(|alt| alt.rms_mm <= self.config.fixed_max_rms_mm && off(&alt.transform, 1))
            });
        let far = beyond || (widened && contested);
        self.report.relocalized = far;
        let confirmed = far && good_fit && !contested && {
            let count = match self.candidate {
                Some((n, p, prev, c)) if n + 1 == self.frames_seen => {
                    let (predicted, gate) = match prev {
                        Some(q) => (compose(&compose(&p, &q.inverse()), &p), 1),
                        None => (p, 3),
                    };
                    if off(&predicted, gate) { 1 } else { c + 1 }
                }
                _ => 1,
            };
            let prev = if count > 1 { self.candidate.map(|(_, p, _, _)| p) } else { None };
            self.candidate = Some((self.frames_seen, m.transform, prev, count));
            count >= self.config.reloc_confirm_frames.max(1)
        };
        if !far {
            self.candidate = None;
        }
        let kind = if good_fit && (!far || strong || confirmed) {
            HintKind::Fixed
        } else if m.inliers() >= 3 && m.rms_mm <= self.config.prior_max_rms_mm {
            HintKind::Prior
        } else {
            return None;
        };
        self.report.hint = Some(kind);
        if kind == HintKind::Fixed || close {
            self.track = [Some((self.frames_seen, m.transform)), self.track[0]];
            self.off_track_frames = 0;
        } else if far {
            self.off_track_frames += 1;
        }
        let map_ids: Vec<u32> = map.markers.iter().map(|mm| mm.id).collect();
        let matched_ids: Vec<u32> = m.pairs.iter().map(|&(_, t)| map_ids[t]).collect();
        if far && kind == HintKind::Fixed {
            if strong {
                self.unverified = None;
            } else {
                // Fixed only by confirmation: fused, but the map waits (see `unverified`).
                self.unverified = Some((matched_ids.clone(), 0));
            }
        } else if kind == HintKind::Fixed {
            if let Some((set, fixed)) = &mut self.unverified {
                *fixed += 1;
                if strong || matched_ids.iter().any(|id| !set.contains(id)) || *fixed >= self.config.reloc_verify_frames {
                    self.unverified = None;
                }
            }
        }
        // Turntable passes: which unmapped markers may join the object's map. A fixed pose lets the
        // split follow them in both frames (object, table); motion decides, the turntable's
        // geometry decides while motion has not (`crate::split`). Markers found to stand still
        // on the table are dropped from the map where they had been mapped by mistake.
        let mut purge: Vec<Vec3> = Vec::new();
        let allowed: Vec<bool> = match (self.split.as_mut(), zones.as_ref()) {
            (Some(split), Some(z)) => {
                let seeded_zone = |z: Zone| matches!(z, Zone::Object | Zone::Unknown);
                let mut allowed: Vec<bool> = z.iter().map(|z| seeded_zone(*z)).collect();
                if kind == HintKind::Fixed && !far {
                    split.note_object_pose(&m.transform);
                    let unmatched: Vec<usize> = (0..markers.len()).filter(|s| !m.pairs.iter().any(|&(ps, _)| ps == *s)).collect();
                    let sensor: Vec<Vec3> = unmatched.iter().map(|&s| markers[s].position).collect();
                    let sensor_flags: Vec<bool> = unmatched.iter().map(|&s| markers[s].suspect).collect();
                    let (labels, statics) = split.classify(&sensor, &sensor_flags, &m.transform, self.frames_seen);
                    purge = statics;
                    for (k, &s) in unmatched.iter().enumerate() {
                        allowed[s] = match labels[k] {
                            Some(Label::Object) => true,
                            Some(Label::Static) => false,
                            None => seeded_zone(z[s]),
                        };
                    }
                }
                allowed
            }
            _ => vec![true; markers.len()],
        };
        let grows = self.unverified.is_none()
            && ((kind == HintKind::Fixed && (!far || strong)) || (m.rms_mm <= self.config.grow_max_rms_mm && close));
        if grows {
            let ids = map_ids.clone();
            let mut obs: Vec<(u32, Vec3, bool)> = Vec::with_capacity(markers.len());
            let mut matched = vec![false; markers.len()];
            let mut confirmed: Vec<u32> = Vec::new();
            for &(s, t) in &m.pairs {
                matched[s] = true;
                obs.push((ids[t], markers[s].position, markers[s].suspect));
                // A mixed map must retain a baseline for slow motion. Averaging the
                // turning stickers into a still table fit erases part of their travel.
                let ambiguous = self.split.as_ref().is_some_and(|split| !split.report().region && split.report().relabelled == 0);
                if self.mode == MapMode::Build && ambiguous {
                    // Preserve the baseline, but phase-one pruning still needs the sightings.
                    map.hold_position(t);
                } else if self.mode == MapMode::Build {
                    map.observe(t, m.transform.transform_point3(markers[s].position), markers[s].diameter_mm);
                }
                // Review 2026-12-22, H1/M5: a provisional entry is confirmed by trusted
                // sightings; suspect ones refine it like any known marker but never confirm it.
                if self.mode == MapMode::Build && !markers[s].suspect {
                    if let Some(p) = self.provisional.iter_mut().find(|p| p.id == ids[t]) {
                        p.trusted_sightings += 1;
                        p.last_trusted_frame = self.frames_seen;
                        if p.trusted_sightings >= PROVISIONAL_CONFIRM_SIGHTINGS {
                            confirmed.push(p.id);
                        }
                    }
                }
            }
            if !confirmed.is_empty() {
                self.provisional.retain(|p| !confirmed.contains(&p.id));
                log::info!("marker tracking: {} provisional map markers confirmed by trusted sightings", confirmed.len());
            }
            if self.mode == MapMode::Build {
                let frame_no = self.frames_seen;
                let gap = self.config.new_marker_gap_frames.max(1);
                self.newcomers.retain(|n| frame_no - n.last_frame <= gap);
                let need = self.config.new_marker_sightings.max(1);
                // Review 2026-12-22, M5: when the map markers carrying the pose have no spare
                // left above what a fixed pose needs (the same margin the first map keeps,
                // [`FIRST_MAP_MARGIN`]), a suspect detection may join at once as a provisional
                // entry — it carries the pose but is dropped unless trusted sightings confirm
                // it. Waiting for the fit to collapse first is too late: with few markers in
                // view and a moving scanner the next frames have no fit at all.
                let few_carrying = m.inliers() < self.config.fixed_min_inliers + FIRST_MAP_MARGIN;
                for (s, mk) in markers.iter().enumerate().filter(|(s, _)| !matched[*s] && allowed[*s]) {
                    let w = m.transform.transform_point3(mk.position);
                    if map.markers.iter().any(|e| e.pos().distance(w) <= self.config.merge_mm) {
                        continue;
                    }
                    // The nearest newcomer within merge_mm not seen yet in this frame.
                    let near = self
                        .newcomers
                        .iter()
                        .enumerate()
                        .filter(|(_, n)| n.last_frame != frame_no && n.position.distance(w) <= self.config.merge_mm)
                        .min_by(|a, b| a.1.position.distance(w).total_cmp(&b.1.position.distance(w)))
                        .map(|(i, _)| i);
                    if mk.suspect {
                        // Review 2026-12-22, M4: a suspect sighting never founds or confirms a
                        // new map marker — it creates no newcomer, keeps none alive past the
                        // trusted gap and is not averaged into its position. It only counts in
                        // the diagnostics of a newcomer it lands on, and joins provisionally
                        // when few map markers carry the pose (M5).
                        if let Some(i) = near {
                            self.newcomers[i].suspect_sightings += 1;
                            continue;
                        }
                        if few_carrying {
                            let id = map.add(w, mk.diameter_mm);
                            self.provisional.push(ProvisionalMarker { id, trusted_sightings: 0, last_trusted_frame: frame_no });
                            self.founded.push(FoundedMarker { id, frame: frame_no, position: w, trusted_sightings: 0, suspect_sightings: 1, provisional: true });
                            obs.push((id, mk.position, true));
                            // The provisional entry supersedes any newcomer at the same place.
                            self.newcomers.retain(|n| n.position.distance(w) > self.config.merge_mm);
                        }
                        continue;
                    }
                    let i = match near {
                        Some(i) => {
                            let n = &mut self.newcomers[i];
                            n.last_frame = frame_no;
                            if n.sightings > 0 && n.last_sensor.distance(mk.position) < NEWCOMER_MIN_SHIFT_MM {
                                // Seen again from (nearly) the same place: kept alive, not counted.
                                continue;
                            }
                            let k = n.sightings as f32;
                            n.position = (n.position * k + w) / (k + 1.0);
                            n.diameter_mm = (n.diameter_mm * k + mk.diameter_mm) / (k + 1.0);
                            n.sightings += 1;
                            n.last_sensor = mk.position;
                            n.seen_in.push((frame.frame_index, mk.position));
                            i
                        }
                        None => {
                            self.newcomers.push(Newcomer {
                                position: w,
                                diameter_mm: mk.diameter_mm,
                                sightings: 1,
                                suspect_sightings: 0,
                                last_frame: frame_no,
                                last_sensor: mk.position,
                                seen_in: vec![(frame.frame_index, mk.position)],
                            });
                            self.newcomers.len() - 1
                        }
                    };
                    if self.newcomers[i].sightings >= need {
                        let n = self.newcomers.swap_remove(i);
                        let id = map.add(n.position, n.diameter_mm);
                        // It was seen that often: the count weights later observations, and the
                        // refinement prunes markers with few.
                        if let Some(last) = map.markers.last_mut() {
                            last.observations = n.sightings;
                        }
                        self.founded.push(FoundedMarker {
                            id,
                            frame: frame_no,
                            position: n.position,
                            trusted_sightings: n.sightings,
                            suspect_sightings: n.suspect_sightings,
                            provisional: false,
                        });
                        obs.push((id, markers[s].position, false));
                        if self.config.record_observations {
                            // The earlier sightings' frames were recorded already; add the marker
                            // to them (the current frame is recorded below). Only trusted
                            // sightings are in seen_in (review 2026-12-22, M3).
                            let mut recorded = self.observations.lock().unwrap();
                            for &(fi, p) in n.seen_in.iter().filter(|(fi, _)| *fi != frame.frame_index) {
                                if let Some(o) = recorded.iter_mut().rev().find(|o| o.frame_index == fi) {
                                    o.markers.push((id, p, false));
                                }
                            }
                        }
                    }
                }
                // Review 2026-12-22, H1: drop provisional entries that trusted sightings did not
                // confirm within the newcomer gap. Done here, after the match loop, because
                // m.pairs indexes the map; markers are removed by id.
                let expired: Vec<u32> = self.provisional.iter().filter(|p| frame_no.saturating_sub(p.last_trusted_frame) > gap).map(|p| p.id).collect();
                if !expired.is_empty() {
                    self.provisional.retain(|p| !expired.contains(&p.id));
                    map.markers.retain(|mm| !expired.contains(&mm.id));
                    log::info!("marker tracking: {} provisional map markers dropped (no trusted sighting within {gap} frames)", expired.len());
                }
            }
            if self.config.record_observations {
                self.observations.lock().unwrap().push(FrameObservation { frame_index: frame.frame_index, pose: m.transform, markers: obs });
            }
            self.report.map_size = map.len();
        }
        if self.mode == MapMode::Build && !purge.is_empty() {
            let matched: Vec<u32> = m.pairs.iter().map(|&(_, t)| map_ids[t]).collect();
            let before = map.len();
            map.markers.retain(|mm| matched.contains(&mm.id) || !purge.iter().any(|w| w.distance(mm.pos()) <= self.config.merge_mm));
            let dropped = before - map.len();
            if dropped > 0 {
                log::info!("marker tracking: {dropped} map markers stand still on the table: dropped from the turntable's map");
                if let Some(split) = self.split.as_mut() {
                    split.count_relabelled(dropped);
                }
            }
            self.report.map_size = map.len();
        }
        if let Some(split) = self.split.as_ref() {
            self.report.split = Some(*split.report());
        }
        drop(map);
        self.mark_tracking(&m.pairs, &map_ids);
        Some(PoseHint { pose: m.transform, kind })
    }
}

/// Bounds of the two-set search ([`second_set`]): it registers the unmatched markers globally
/// against the unmatched map markers, which costs about sources² x targets. Measured (release,
/// 2026-12-12, `two_set_search_cost`) with sources that have no partner: 299 targets with 6 / 10
/// / 20 sources 2.6 / 8.5 / 50 ms (the unbounded search before the review, every fourth handheld
/// frame); 120 targets with 12 / 20 sources 1.6 / 3.8 ms; 60 targets with 6 sources 0.1 ms.
#[derive(Debug, Clone, Copy)]
struct TwoSetLimits {
    max_targets: usize,
    max_sources: usize,
}

impl TwoSetLimits {
    /// Turntable passes building their map, every frame: the map is the turntable's stickers
    /// (15-30 in the simulator, 0.1 ms).
    const TURNTABLE: Self = Self { max_targets: 150, max_sources: 16 };
    /// Handheld passes (a hint every fourth frame): a turntable left on Handheld has a small map;
    /// a large handheld map is not searched, and a frame with many new markers uses 12 of them.
    const HINT: Self = Self { max_targets: 120, max_sources: 12 };
}

/// A second rigid group among the markers the fit `m` left unmatched, against the map markers it
/// did not use: at least `fixed_min_inliers` (4) of them, fitting as well as a fixed pose, at a
/// pose clearly apart from `m`'s. Pairs index `positions` and `world`.
fn second_set(positions: &[Vec3], world: &[Vec3], m: &RigidMatch, config: &MarkerTrackerConfig, limits: TwoSetLimits) -> Option<RigidMatch> {
    let min = config.fixed_min_inliers.max(4);
    let src_idx: Vec<usize> = (0..positions.len()).filter(|s| !m.pairs.iter().any(|&(ps, _)| ps == *s)).take(limits.max_sources).collect();
    if src_idx.len() < min {
        return None;
    }
    let tgt_idx: Vec<usize> = (0..world.len()).filter(|t| !m.pairs.iter().any(|&(_, pt)| pt == *t)).collect();
    if tgt_idx.len() < min || tgt_idx.len() > limits.max_targets {
        return None;
    }
    let src: Vec<Vec3> = src_idx.iter().map(|&i| positions[i]).collect();
    let tgt: Vec<Vec3> = tgt_idx.iter().map(|&i| world[i]).collect();
    let b = register_global(&src, &tgt, &config.matching)?;
    if b.inliers() < min || b.rms_mm > config.fixed_max_rms_mm {
        return None;
    }
    if b.transform.translation.distance(m.transform.translation) < 3.0 && rotation_delta(&b.transform, &m.transform).to_degrees() < 1.0 {
        return None;
    }
    Some(RigidMatch { transform: b.transform, pairs: b.pairs.iter().map(|&(s, t)| (src_idx[s], tgt_idx[t])).collect(), rms_mm: b.rms_mm })
}

/// Auto motion compares raw observations against fixed references, independent of
/// the growing (or stored) marker map. A reference never averages away a slow turn.
#[derive(Default)]
pub struct MotionProbe {
    frames: u64,
    references: Vec<MotionReference>,
}

struct MotionReference {
    points: Vec<Vec3>,
    groups: [Vec<usize>; 2],
    last: u64,
    aligned: u64,
    votes: u8,
}

impl MotionProbe {
    /// Called once per fresh IR pair. Bound both the search and history. Keep two
    /// overlapping baselines so a moving scanner can acquire a different view.
    pub fn observe(&mut self, tracker: &MarkerTracker) -> bool {
        if tracker.report.stale_ir {
            return false;
        }
        self.frames += 1;
        if tracker.last_markers.len() < 8 || (self.frames % 4 != 1 && !self.references.is_empty()) {
            return false;
        }
        let points: Vec<_> = tracker.last_markers.iter().take(24).map(|p| p.position).collect();
        for r in &mut self.references {
            if r.confirm(&points, &tracker.config, self.frames) {
                return true;
            }
        }
        if self.references.is_empty() || self.frames % 80 == 1 || self.references.last().is_some_and(|r| points.len() >= r.points.len() + 4) {
            if self.references.len() == 2 {
                // Keep a long baseline as long as it still matches. A slow platter
                // can take longer than either refresh interval to travel 3 mm.
                let keep_first = self.frames - self.references[0].aligned <= 24;
                self.references.remove(usize::from(keep_first));
            }
            self.references.push(MotionReference { points, groups: Default::default(), last: 0, aligned: self.frames, votes: 0 });
        }
        false
    }
}

impl MotionReference {
    fn confirm(&mut self, points: &[Vec3], config: &MarkerTrackerConfig, frame: u64) -> bool {
        let Some(a) = register_global(points, &self.points, &config.matching) else { return false };
        if a.inliers() < config.fixed_min_inliers.max(4) {
            return false;
        }
        // A mixed fit gets noisy before the groups separate. Keep its baseline
        // while correspondences exist, but never count that fit as evidence.
        self.aligned = frame;
        if a.rms_mm > config.fixed_max_rms_mm {
            return false;
        }
        let Some(b) = second_set(points, &self.points, &a, config, TwoSetLimits::TURNTABLE) else { return false };
        // Require motion at the stickers themselves. Rotation noise about a distant
        // origin can give a large translation even in a completely rigid scene.
        let angle = rotation_delta(&a.transform, &b.transform).to_degrees();
        if !(1.0..=120.0).contains(&angle) {
            return false;
        }
        let ids = |fit: &RigidMatch| fit.pairs.iter().filter_map(|&(s, t)| {
            let p = points[s];
            (a.transform.transform_point3(p).distance(b.transform.transform_point3(p)) >= crate::split::DECIDE_BASELINE_MM).then_some(t)
        }).collect::<Vec<_>>();
        let groups = [ids(&a), ids(&b)];
        if groups.iter().any(|g| g.len() < 3) {
            return false;
        }
        // Either group can win the larger fit as the scanner moves.
        let same = (0..2).any(|swap| (0..2).all(|i| groups[i].iter().filter(|id| self.groups[i ^ swap].contains(id)).count() >= 3));
        self.votes = if same && frame - self.last <= 24 { self.votes.saturating_add(1) } else { 1 };
        self.groups = groups;
        self.last = frame;
        self.votes >= 3
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::constellation::rotation_delta;
    use crate::constellation::tests::{constellation, pose};
    use crate::detect::tests::{blank, draw_ellipse};
    use scancraft_core::{IrImages, PinholeIntrinsics, StereoRig};

    pub fn rig() -> Arc<StereoRig> {
        Arc::new(StereoRig {
            width: 640,
            height: 512,
            intrinsics: PinholeIntrinsics { fx: 742.278, fy: 742.278, cx: 170.603, cy: 242.566 },
            baseline_mm: 118.58,
            disparity_offset_px: OFFSET,
            calibration_set: "red".into(),
            rectification: None,
        })
    }

    pub const OFFSET: f32 = 304.916;

    /// Renders world markers seen from `pose` (world <- sensor) into a rectified IR pair.
    pub fn render(world: &[Vec3], pose: &Transform, index: u64) -> SensorFrame {
        let rig = rig();
        let geo = StereoGeometry::from_rig(&rig, OFFSET);
        let (mut l, mut r) = (blank(640, 512, 20), blank(640, 512, 20));
        let inv = pose.inverse();
        for p in world {
            let s = inv.transform_point3(*p);
            if let Some((pl, pr)) = geo.project(s) {
                let radius = 3.0 * geo.fx / s.y;
                draw_ellipse(&mut l, pl.x, pl.y, radius, radius, 0.0, 250.0);
                draw_ellipse(&mut r, pr.x, pr.y, radius, radius, 0.0, 250.0);
            }
        }
        let mut f = SensorFrame::new(index, index * 150);
        f.ir = Some(IrImages { left: l, right: Some(r), rectified: true, rig: Some(rig) });
        f
    }

    #[test]
    fn the_ir_fingerprint_tells_a_repeated_pair_from_a_new_one() {
        let world: Vec<Vec3> = constellation(7, 20);
        let a = render(&world, &pose(0.0, 0.0, 0.0, Vec3::ZERO), 0);
        let same = render(&world, &pose(0.0, 0.0, 0.0, Vec3::ZERO), 1);
        let moved = render(&world, &pose(0.0, 0.0, 0.05, Vec3::new(4.0, 0.0, 0.0)), 2);
        let (fa, fs, fm) = (ir_fingerprint(a.ir.as_ref().unwrap()), ir_fingerprint(same.ir.as_ref().unwrap()), ir_fingerprint(moved.ir.as_ref().unwrap()));
        assert_eq!(fa, fs, "the same pair, whatever the frame index");
        assert_ne!(fa, fm, "a pair that moved");
        // One sampled byte (every third) in the right image only; and the two images swapped.
        let mut changed = a.clone();
        changed.ir.as_mut().unwrap().right.as_mut().unwrap().data[3 * 1000] ^= 0x40;
        assert_ne!(fa, ir_fingerprint(changed.ir.as_ref().unwrap()));
        let mut swapped = a.clone();
        let ir = swapped.ir.as_mut().unwrap();
        let right = ir.right.take().unwrap();
        ir.right = Some(std::mem::replace(&mut ir.left, right));
        assert_ne!(fa, ir_fingerprint(swapped.ir.as_ref().unwrap()), "left and right are not interchangeable");
        // Images whose length is no multiple of the lane block still hash every third byte.
        let mut odd = a.clone();
        let ir = odd.ir.as_mut().unwrap();
        ir.left.data.truncate(ir.left.data.len() - 5);
        let n = ir.left.data.len();
        let before = ir_fingerprint(ir);
        ir.left.data[n - 1 - (n - 1) % 3] ^= 1;
        assert_ne!(before, ir_fingerprint(ir), "the tail is hashed");
    }

    #[test]
    fn a_repeated_pair_is_skipped_the_same_way_with_the_detection_made_ahead() {
        let world: Vec<Vec3> = constellation(11, 24);
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let mut ahead = MarkerTracker::new(cfg.clone());
        let mut alone = MarkerTracker::new(cfg.clone());
        let detect = MarkerDetection::new(cfg, Some(OFFSET));
        let mut last = Transform::default();
        // The view a frame shows: its own step, or (a repeat) the previous frame's.
        let view = |step: u64| pose(0.0, 0.0, 0.02 * step as f32, Vec3::new(2.0 * step as f32, 0.0, 0.0));
        let mut shown = 0u64;
        for (i, repeat) in [(0u64, false), (1, false), (2, true), (3, false), (4, true), (5, true)] {
            if !repeat {
                shown = i;
            }
            let frame = render(&world, &view(shown), i);
            let detection = detect.detect(&frame).expect("a detection");
            assert_eq!(detection.fingerprint, ir_fingerprint(frame.ir.as_ref().unwrap()));
            assert_eq!(ahead.is_repeated_fingerprint(detection.fingerprint), alone.is_repeated_ir(&frame), "frame {i}: asked before the frame is estimated");
            let a = ahead.estimate_detected(&frame, detection, &last);
            let b = alone.estimate(&frame, &last);
            assert_eq!(a.map(|h| (h.pose, h.kind)), b.map(|h| (h.pose, h.kind)), "frame {i}");
            assert_eq!(ahead.report().stale_ir, alone.report().stale_ir, "frame {i}");
            assert_eq!(ahead.report().stale_ir, repeat && i > 0, "frame {i}: a repeat is stale");
            if let Some(h) = a {
                last = h.pose;
            }
        }
    }

    #[test]
    fn tracks_a_moving_sensor_and_grows_the_map() {
        // Markers spread over a large area; each view sees a subset.
        let world: Vec<Vec3> = constellation(42, 40).into_iter().map(|p| Vec3::new(p.x * 1.5, p.y, p.z)).collect();
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), record_observations: true, ..Default::default() };
        let mut tracker = MarkerTracker::new(cfg);
        let mut last = Transform::default();
        let mut max_err = 0.0f32;
        for i in 0..25u64 {
            let t = i as f32 * 0.04;
            let truth = pose(0.05 * t.sin(), 0.0, 0.25 * t, Vec3::new(30.0 * t, 8.0 * t, 3.0 * t.sin()));
            let frame = render(&world, &truth, i);
            let hint = tracker.estimate(&frame, &last);
            let r = tracker.report().clone();
            let hint = hint.unwrap_or_else(|| panic!("frame {i}: no hint, {r:?}"));
            assert_eq!(hint.kind, HintKind::Fixed, "frame {i}: {r:?}");
            // The first frame defines the world: compare relative to frame 0's truth (identity).
            let err = hint.pose.translation.distance(truth.translation);
            max_err = max_err.max(err);
            assert!(rotation_delta(&hint.pose, &truth) < 0.004, "frame {i}");
            last = hint.pose;
        }
        assert!(max_err < 0.6, "max translation error {max_err} mm");
        assert!(tracker.map().lock().unwrap().len() > 12);
        assert_eq!(tracker.observations().lock().unwrap().len(), 25);
    }

    #[test]
    fn frame_state_tells_detected_triangulated_and_tracking_dots_apart() {
        let world = constellation(42, 12);
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let mut tracker = MarkerTracker::new(cfg);
        let mut last = Transform::default();
        for i in 0..3u64 {
            let truth = pose(0.0, 0.0, 0.03 * i as f32, Vec3::new(4.0 * i as f32, 0.0, 0.0));
            let mut frame = render(&world, &truth, i);
            if i == 2 {
                // A dot only the left camera sees: detected, never triangulated.
                if let Some(ir) = frame.ir.as_mut() {
                    draw_ellipse(&mut ir.left, 40.0, 40.0, 6.0, 6.0, 0.0, 250.0);
                }
            }
            last = tracker.estimate(&frame, &last).expect("hint").pose;
        }
        let r = tracker.report().clone();
        let s = tracker.frame_state().clone();
        assert_eq!(s.image_size, (640, 512));
        assert_eq!(s.detected(), r.detected_left);
        assert_eq!(s.triangulated(), r.triangulated);
        assert_eq!(s.tracking(), r.inliers);
        assert_eq!(s.matched_map.len(), r.inliers);
        assert!(s.detected() > s.triangulated(), "the extra left-only dot is detected but not triangulated");
        assert!(s.dots.iter().all(|d| !d.tracking || d.triangulated), "tracking dots are triangulated");
        let lone = s.dots.iter().find(|d| (d.x - 40.0).abs() < 1.0 && (d.y - 40.0).abs() < 1.0).expect("lone dot detected");
        assert!(!lone.triangulated && !lone.tracking);
        assert!(!s.stale);

        // The same IR pair again (the POP 4 repeats it on every other packet): same dots, stale.
        let truth = pose(0.0, 0.0, 0.06, Vec3::new(8.0, 0.0, 0.0));
        let frame = render(&world, &truth, 3);
        tracker.estimate(&frame, &last);
        let fresh = tracker.frame_state().clone();
        assert!(tracker.estimate(&frame, &last).is_none());
        let repeated = tracker.frame_state();
        assert!(repeated.stale);
        assert_eq!(repeated.dots, fresh.dots);
    }

    #[test]
    fn too_few_markers_give_no_hint() {
        let world = constellation(5, 2);
        let mut tracker = MarkerTracker::new(MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() });
        assert!(tracker.estimate(&render(&world, &Transform::default(), 0), &Transform::default()).is_none());
        assert!(tracker.estimate(&SensorFrame::new(1, 0), &Transform::default()).is_none(), "frames without IR");
    }

    #[test]
    fn a_far_pose_from_few_markers_is_only_a_prior_and_does_not_grow_the_map() {
        let world = constellation(8, 20);
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };

        // Fixed map: five markers near the guess give a fixed pose; the same five on the next
        // frame 20 mm away (a relocalisation) only a prior.
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let few = &world[..5];
        let near = pose(0.0, 0.0, 0.0, Vec3::new(2.0, 0.0, 0.0));
        let far = pose(0.0, 0.0, 0.05, Vec3::new(20.0, 0.0, 0.0));
        let mut tracker = MarkerTracker::with_fixed_map(cfg.clone(), map.clone());
        let first = tracker.estimate(&render(few, &near, 0), &Transform::default()).expect("near");
        assert_eq!(first.kind, HintKind::Fixed);
        let hint = tracker.estimate(&render(few, &far, 1), &first.pose).expect("far");
        assert_eq!(hint.kind, HintKind::Prior, "{:?}", tracker.report());
        assert!(tracker.report().relocalized);
        assert!(hint.pose.translation.distance(far.translation) < 0.5, "the prior is still the right pose");

        // A turn alone (2 mm, 8.6 deg) is a relocalisation too; with all 20 markers it is fixed.
        let turned = pose(0.0, 0.0, 0.15, Vec3::new(2.0, 0.0, 0.0));
        let mut tracker = MarkerTracker::with_fixed_map(cfg.clone(), map.clone());
        let first = tracker.estimate(&render(few, &near, 0), &Transform::default()).expect("near");
        let hint = tracker.estimate(&render(few, &turned, 1), &first.pose).expect("turned");
        assert_eq!((hint.kind, tracker.report().relocalized), (HintKind::Prior, true), "{:?}", tracker.report());
        let mut tracker = MarkerTracker::with_fixed_map(cfg.clone(), map.clone());
        let first = tracker.estimate(&render(few, &near, 0), &Transform::default()).expect("near");
        let hint = tracker.estimate(&render(&world, &turned, 1), &first.pose).expect("turned, all markers");
        assert_eq!(hint.kind, HintKind::Fixed, "{:?}", tracker.report());

        // Locating against a finished map: the first frame may be anywhere in the map's frame.
        let mut tracker = MarkerTracker::with_fixed_map(cfg.clone(), map);
        let hint = tracker.estimate(&render(few, &far, 0), &Transform::default()).expect("located");
        assert_eq!(hint.kind, HintKind::Fixed, "{:?}", tracker.report());

        // Building map: a far frame that matches five map markers and sees three new ones keeps
        // the new ones out of the map.
        let mut tracker = MarkerTracker::new(cfg);
        let start = tracker.estimate(&render(&world[..12], &Transform::default(), 0), &Transform::default()).expect("start");
        assert_eq!(start.kind, HintKind::Fixed);
        let started = tracker.map().lock().unwrap().len();
        let seen: Vec<Vec3> = world[..5].iter().chain(&world[12..15]).copied().collect();
        let hint = tracker.estimate(&render(&seen, &far, 1), &start.pose).expect("far frame");
        assert_eq!(hint.kind, HintKind::Prior, "{:?}", tracker.report());
        assert_eq!(tracker.map().lock().unwrap().len(), started, "a relocalised prior grew the map");
    }

    #[test]
    fn own_poses_keep_tracking_continuous_when_the_slam_pose_goes_stale() {
        // Laser frames are too sparse for the slam tracker to apply a prior, so `last_pose`
        // stays where the last fixed pose left it (here: never moves). Five markers, 5 mm per
        // frame: the tracker's own poses carry the prediction and every frame stays fixed.
        let world = constellation(8, 20);
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let mut tracker = MarkerTracker::with_fixed_map(MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() }, map);
        for i in 0..5u64 {
            let truth = pose(0.0, 0.0, 0.0, Vec3::new(5.0 * i as f32, 0.0, 0.0));
            let hint = tracker.estimate(&render(&world[..5], &truth, i), &Transform::default()).expect("hint");
            assert_eq!(hint.kind, HintKind::Fixed, "frame {i}: {:?}", tracker.report());
            assert!(hint.pose.translation.distance(truth.translation) < 0.5, "frame {i}");
        }
    }

    #[test]
    fn frames_without_a_pose_do_not_lock_a_moving_scanner_out() {
        // The slam tracker of the laser modes moves only on a fixed pose. Three frames without
        // markers while the scanner moves on 5 mm per frame leave it 20 mm from the last fixed
        // pose: beyond the 8 mm gate, but within what four frames of motion allow. Before the
        // gate grew with the gap, every later frame was "far" (5 inliers < 6) and only a prior,
        // so the slam pose never moved again.
        let world = constellation(8, 20);
        // Out of reach, as with the usual 4-5 markers: only the far rule decides.
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), reloc_min_inliers: 100, ..Default::default() };
        let mut tracker = MarkerTracker::new(cfg);
        let mut slam = Transform::default();
        for i in 0..12u64 {
            let truth = pose(0.0, 0.0, 0.0, Vec3::new(5.0 * i as f32, 0.0, 0.0));
            let gap = (3..6).contains(&i);
            let seen = if gap { &world[..2] } else { &world[..10] };
            let hint = tracker.estimate(&render(seen, &truth, i), &slam);
            if gap {
                assert!(hint.is_none(), "frame {i}");
                continue;
            }
            let hint = hint.expect("hint");
            assert_eq!(hint.kind, HintKind::Fixed, "frame {i}: {:?}", tracker.report());
            assert!(hint.pose.translation.distance(truth.translation) < 0.5, "frame {i}: {:?}", hint.pose);
            slam = hint.pose;
        }
    }

    /// Feeds frames like the laser-mode pipeline: the slam pose moves only on a fixed hint.
    /// `seen` gives the markers per frame (`None`: a frame with two markers, no pose).
    fn run_laser_slam(tracker: &mut MarkerTracker, world: &[Vec3], frames: &[(Transform, Option<usize>)]) -> Vec<Option<PoseHint>> {
        let mut slam = Transform::default();
        frames
            .iter()
            .enumerate()
            .map(|(i, (truth, seen))| {
                let markers = match seen {
                    Some(n) => &world[..*n],
                    None => &world[..2],
                };
                let hint = tracker.estimate(&render(markers, truth, i as u64), &slam);
                if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                    slam = h.pose;
                }
                hint
            })
            .collect()
    }

    #[test]
    fn a_fast_scanner_keeps_its_velocity_over_a_frame_without_a_pose() {
        // 10 mm per frame (more than the 8 mm gate) and one frame without markers: the own
        // prediction carries the velocity over the gap.
        let world = constellation(8, 20);
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), reloc_min_inliers: 100, ..Default::default() };
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        let frames: Vec<(Transform, Option<usize>)> =
            // The first step (7 mm) is within the gate; then 10 mm per frame.
            (0..10).map(|i| (pose(0.0, 0.0, 0.0, Vec3::new(if i == 0 { 0.0 } else { 10.0 * i as f32 - 3.0 }, 0.0, 0.0)), if i == 4 { None } else { Some(10) })).collect();
        for (i, hint) in run_laser_slam(&mut tracker, &world, &frames).iter().enumerate() {
            if i == 4 {
                continue;
            }
            let hint = hint.expect("hint");
            assert_eq!(hint.kind, HintKind::Fixed, "frame {i}: {:?}", tracker.report());
            assert!(hint.pose.translation.distance(frames[i].0.translation) < 0.5, "frame {i}");
        }
    }

    #[test]
    fn a_far_pose_seen_three_frames_in_a_row_is_fixed() {
        // Fifteen frames without markers while the scanner moves 105 mm: beyond the capped
        // gates. The first two frames back are far priors; the third, agreeing, is fixed.
        let world = constellation(8, 20);
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), reloc_min_inliers: 100, ..Default::default() };
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        let frames: Vec<(Transform, Option<usize>)> = (0..22)
            .map(|i| (pose(0.0, 0.0, 0.0, Vec3::new(7.0 * i as f32 - 70.0, 0.0, 0.0)), if (1..16).contains(&i) { None } else { Some(10) }))
            .collect();
        let hints = run_laser_slam(&mut tracker, &world, &frames);
        let kinds: Vec<Option<HintKind>> = hints.iter().map(|h| h.map(|h| h.kind)).collect();
        assert_eq!(kinds[0], Some(HintKind::Fixed));
        assert_eq!(&kinds[16..], &[Some(HintKind::Prior), Some(HintKind::Prior), Some(HintKind::Fixed), Some(HintKind::Fixed), Some(HintKind::Fixed), Some(HintKind::Fixed)], "{kinds:?}");
        assert!(hints[18].unwrap().pose.translation.distance(frames[18].0.translation) < 0.5);
    }

    #[test]
    fn a_fast_scanner_confirms_after_a_gap_longer_than_the_gates() {
        // 10 mm per frame (beyond the one-frame gate), twelve frames without markers (beyond the
        // 8-frame cap): the confirmation follows the candidates' own velocity.
        let world = constellation(8, 20);
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), reloc_min_inliers: 100, ..Default::default() };
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        // Before the gap 7 mm per frame along x; after it the scanner comes back moving up
        // (z) at 10 mm per frame, 75 mm from where the own prediction expects it.
        let at = |i: usize| if i < 3 { Vec3::new(-60.0 + 7.0 * i as f32, 0.0, 0.0) } else { Vec3::new(-46.0, 0.0, 50.0 + 10.0 * (i as f32 - 15.0)) };
        let frames: Vec<(Transform, Option<usize>)> =
            (0..21).map(|i| (pose(0.0, 0.0, 0.0, at(i)), if (3..15).contains(&i) { None } else { Some(10) })).collect();
        let hints = run_laser_slam(&mut tracker, &world, &frames);
        let kinds: Vec<Option<HintKind>> = hints.iter().map(|h| h.map(|h| h.kind)).collect();
        assert_eq!(&kinds[..3], &[Some(HintKind::Fixed); 3], "{kinds:?}");
        assert_eq!(kinds[15..], [Some(HintKind::Prior), Some(HintKind::Prior), Some(HintKind::Fixed), Some(HintKind::Fixed), Some(HintKind::Fixed), Some(HintKind::Fixed)], "{kinds:?}");
        for i in 17..21 {
            assert!(hints[i].unwrap().pose.translation.distance(frames[i].0.translation) < 0.5, "frame {i}");
        }
    }

    #[test]
    fn a_fast_turn_keeps_its_rate_over_a_frame_without_a_pose() {
        // 6 deg per frame about the viewing axis (more than the 5 deg gate) and one frame
        // without markers: the own prediction carries the turn over the gap.
        let world = constellation(8, 20);
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), reloc_min_inliers: 100, ..Default::default() };
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        let angle = |i: usize| if i == 0 { 0.0 } else { (6.0 * i as f32 - 2.0).to_radians() };
        let frames: Vec<(Transform, Option<usize>)> = (0..8).map(|i| (pose(0.0, angle(i), 0.0, Vec3::ZERO), if i == 3 { None } else { Some(10) })).collect();
        for (i, hint) in run_laser_slam(&mut tracker, &world, &frames).iter().enumerate() {
            if i == 3 {
                continue;
            }
            let hint = hint.expect("hint");
            assert_eq!(hint.kind, HintKind::Fixed, "frame {i}: {:?}", tracker.report());
            assert!(rotation_delta(&hint.pose, &frames[i].0).to_degrees() < 0.3, "frame {i}");
        }
    }

    #[test]
    fn a_wrong_match_that_a_near_fit_contradicts_never_confirms() {
        // Static scanner. The map holds, 45 mm away (within the capped gates), a copy of four markers whose fourth sits
        // where a false dot now shows: three true markers plus that dot match the copy with four
        // inliers (a far pose, the same every frame), while the true markers still fit at the
        // scanner's place with three. Before the check, the far pose was fixed after 3 frames.
        let world = constellation(8, 20);
        let shift = Vec3::new(45.0, 0.0, 0.0);
        let false_dot = world[3] + Vec3::new(0.0, 0.0, 20.0);
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        for p in [world[0], world[1], world[2], false_dot] {
            map.add(p + shift, 6.0);
        }
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), reloc_min_inliers: 100, ..Default::default() };
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        // A few hundredths of a millimetre apart, so that no frame is the same image as the last.
        let at = |i: usize| pose(0.0, 0.0, 0.0, Vec3::new(0.03 * (i % 2) as f32, 0.0, 0.0));
        // Twenty frames of the wrong match: long enough that gates widened by the far priors
        // themselves (8 mm per frame) would reach it.
        let frames: Vec<(Transform, Option<usize>)> = (0..23).map(|i| (at(i), if i < 3 { Some(10) } else { None })).collect();
        let mut slam = Transform::default();
        let mut kinds = Vec::new();
        for (i, (truth, seen)) in frames.iter().enumerate() {
            let markers: Vec<Vec3> = match seen {
                Some(n) => world[..*n].to_vec(),
                None => vec![world[0], world[1], world[2], false_dot],
            };
            let hint = tracker.estimate(&render(&markers, truth, i as u64), &slam);
            if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                slam = h.pose;
            }
            kinds.push((hint.map(|h| (h.kind, h.pose.translation.length() > 30.0)), tracker.report().relocalized));
        }
        assert!(kinds[..3].iter().all(|k| k.0 == Some((HintKind::Fixed, false))), "{kinds:?}");
        assert!(kinds[3..].iter().all(|k| k.0.is_none_or(|(kind, far)| kind != HintKind::Fixed || !far)), "{kinds:?}");
        assert!(kinds[3..].iter().any(|k| k.1), "the wrong match is found and judged far: {kinds:?}");
        assert!(slam.translation.length() < 0.5);
    }

    #[test]
    fn an_orbit_from_rest_is_fixed_after_two_priors() {
        // Markers in a cluster about the orbit centre 300 mm in front of the scanner; the scanner
        // starts orbiting at 1.7 deg per frame (8.9 mm per frame) from rest. The markers move
        // only a few mm per frame, so refine from the stale guess reaches the far pose itself;
        // that must not count as a contradicting fit (it did: ten priors before a fixed pose).
        let centre = Vec3::new(0.0, 300.0, 0.0);
        let world: Vec<Vec3> = constellation(8, 6).into_iter().map(|p| centre + (p - Vec3::new(0.0, 310.0, 0.0)) * 0.8).collect();
        // Strong out of reach, as with the usual 4-5 markers.
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), reloc_min_inliers: 100, ..Default::default() };
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        let orbit = |deg: f32| {
            let r = Transform::from_rotation_translation(glam::Quat::from_rotation_z(deg.to_radians()), Vec3::ZERO);
            compose(&compose(&Transform::from_rotation_translation(glam::Quat::IDENTITY, centre), &r), &Transform::from_rotation_translation(glam::Quat::IDENTITY, -centre))
        };
        let frames: Vec<(Transform, Option<usize>)> = (0..10).map(|i| (orbit(1.7 * i as f32), Some(6))).collect();
        let hints = run_laser_slam(&mut tracker, &world, &frames);
        let kinds: Vec<Option<HintKind>> = hints.iter().map(|h| h.map(|h| h.kind)).collect();
        let priors = kinds[1..].iter().take_while(|k| **k != Some(HintKind::Fixed)).count();
        assert!(kinds[0] == Some(HintKind::Fixed) && kinds[3..].iter().all(|k| *k == Some(HintKind::Fixed)), "{kinds:?} ({priors} priors)");
    }

    #[test]
    fn a_confirmed_pose_grows_the_map_only_after_it_matches_another_mapped_marker() {
        // Build mode: ten markers mapped, then twelve frames without markers, and the scanner
        // comes back about 70 mm from the own prediction, moving at 10 mm per frame, seeing six
        // of the mapped markers and two new ones. Fixed by confirmation, but the new ones are not added until a frame
        // also matches a mapped marker outside the six (then they are, once seen in
        // `new_marker_sightings` such frames).
        let world = constellation(8, 20);
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), reloc_min_inliers: 100, ..Default::default() };
        let mut tracker = MarkerTracker::new(cfg);
        let mut slam = Transform::default();
        let at = |i: usize| if i < 3 { Vec3::new(-6.0 + 3.0 * i as f32, 0.0, 0.0) } else { Vec3::new(-50.0, 0.0, -30.0 + 10.0 * (i as f32 - 15.0)) };
        let mut sizes = Vec::new();
        let mut kinds = Vec::new();
        let frames = 21 + NEW_MARKER_SIGHTINGS as usize + 1;
        for i in 0..frames {
            let markers: Vec<Vec3> = if i < 3 {
                world[..10].to_vec()
            } else if i < 15 {
                world[..2].to_vec()
            } else if i < 21 {
                [&world[..6], &world[10..12]].concat()
            } else {
                world[..12].to_vec()
            };
            let hint = tracker.estimate(&render(&markers, &pose(0.0, 0.0, 0.0, at(i)), i as u64), &slam);
            if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                slam = h.pose;
            }
            kinds.push(hint.map(|h| h.kind));
            sizes.push(tracker.report().map_size);
        }
        let mapped = sizes[2];
        assert!(kinds[17..].iter().all(|k| *k == Some(HintKind::Fixed)), "{kinds:?}");
        assert!(sizes[15..21].iter().all(|s| *s == mapped), "no growth while unverified: {sizes:?}");
        let first = 21 + NEW_MARKER_SIGHTINGS as usize - 1;
        assert!(sizes[first - 1] == mapped && sizes[first] > mapped, "growth once a mapped marker outside the set matched, after the sightings: {sizes:?}");
    }

    /// A false marker (a wrong left/right pairing) lands somewhere else in every frame and never
    /// joins the map; a real new marker joins once seen `new_marker_sightings` times, and one
    /// seen with too long a gap between sightings starts counting again.
    #[test]
    fn a_new_marker_joins_the_map_only_after_repeated_sightings() {
        let world = constellation(8, 20);
        // In view, clear of the ten mapped markers.
        let real = [Vec3::new(0.0, 300.0, 0.0), Vec3::new(30.0, 320.0, -20.0), Vec3::new(-30.0, 280.0, 20.0)]
            .into_iter()
            .find(|p| world[..10].iter().all(|q| q.distance(*p) > 15.0))
            .expect("a free place");
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let mut tracker = MarkerTracker::new(cfg.clone());
        let mut slam = Transform::default();
        let mut sizes = Vec::new();
        for i in 0..12usize {
            // Frames 0-1 map the markers in view; from frame 2 a new real marker is in view, and
            // a false one at a new place each frame.
            let mut markers = world[..10].to_vec();
            if i >= 2 {
                markers.push(real);
                markers.push(Vec3::new(-40.0 + 8.0 * i as f32, 330.0 - 4.0 * i as f32, 30.0 - 5.0 * i as f32));
            }
            let at = Vec3::new(1.5 * i as f32, 0.0, 0.0);
            let hint = tracker.estimate(&render(&markers, &pose(0.0, 0.0, 0.0, at), i as u64), &slam);
            if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                slam = h.pose;
            }
            sizes.push(tracker.report().map_size);
        }
        let mapped = sizes[1];
        let joined = 2 + cfg.new_marker_sightings as usize - 1;
        assert!(sizes[..joined].iter().all(|s| *s == mapped), "{sizes:?}");
        // Not every frame grows the map (the first frames with the new markers are matched as
        // priors), so the real one joins at the earliest after `joined` frames.
        assert!(sizes.iter().all(|s| *s <= mapped + 1) && sizes[11] == mapped + 1, "the real marker joins, the false ones never: {sizes:?}");
        let map = tracker.map();
        let map = map.lock().unwrap();
        assert!(map.markers.iter().any(|m| m.pos().distance(real) < 1.0), "the joined marker is the real one");

        // Seen every other frame with a gap allowed of one frame: it never joins.
        let mut tracker = MarkerTracker::new(MarkerTrackerConfig { new_marker_gap_frames: 1, ..cfg.clone() });
        let mut slam = Transform::default();
        for i in 0..12usize {
            let mut markers = world[..10].to_vec();
            if i >= 2 && i % 3 == 0 {
                markers.push(real);
            }
            let hint = tracker.estimate(&render(&markers, &pose(0.0, 0.0, 0.0, Vec3::new(1.5 * i as f32, 0.0, 0.0)), i as u64), &slam);
            if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                slam = h.pose;
            }
        }
        assert_eq!(tracker.report().map_size, mapped, "sightings further apart than the gap do not add up");

        // A scanner held still: the same marker at the same place in every frame (as a wrong
        // pairing that repeats) never joins; once the scanner moves, the real one does, with all
        // its counted sightings in the count and in the observations for the refinement.
        let mut tracker = MarkerTracker::new(MarkerTrackerConfig { record_observations: true, ..cfg.clone() });
        let mut slam = Transform::default();
        let mut sizes = Vec::new();
        for i in 0..24usize {
            let mut markers = world[..10].to_vec();
            if i >= 2 {
                markers.push(real);
            }
            let at = if i < 14 { Vec3::ZERO } else { Vec3::new(1.5 * (i - 13) as f32, 0.0, 0.0) };
            let hint = tracker.estimate(&render(&markers, &pose(0.0, 0.0, 0.0, at), i as u64), &slam);
            if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                slam = h.pose;
            }
            sizes.push(tracker.report().map_size);
        }
        assert!(sizes[..14].iter().all(|s| *s == mapped), "no join while the scanner is still: {sizes:?}");
        assert_eq!(sizes[23], mapped + 1, "joins once the scanner moves: {sizes:?}");
        let map = tracker.map();
        let map = map.lock().unwrap();
        let joined = map.markers.iter().find(|m| m.pos().distance(real) < 1.0).expect("the real marker joined");
        assert!(joined.observations >= cfg.new_marker_sightings, "count {} carries the sightings", joined.observations);
        let obs = tracker.observations();
        let frames_with_it = obs.lock().unwrap().iter().filter(|o| o.markers.iter().any(|(id, ..)| *id == joined.id)).count();
        assert!(frames_with_it as u32 >= cfg.new_marker_sightings, "the earlier sightings are in the observations: {frames_with_it}");
    }

    #[test]
    fn a_noisy_near_frame_does_not_hold_the_prediction_back() {
        // 10 mm per frame; one frame's markers fit only with ~1 mm rms (four of them off their
        // places by 1.2 mm: a prior near the prediction). It must not stop the own prediction moving on: before, the next three
        // good frames were far priors.
        let world = constellation(8, 20);
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), reloc_min_inliers: 100, ..Default::default() };
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        let mut slam = Transform::default();
        let mut kinds = Vec::new();
        for i in 0..9usize {
            let truth = pose(0.0, 0.0, 0.0, Vec3::new(if i == 0 { 0.0 } else { 10.0 * i as f32 - 3.0 }, 0.0, 0.0));
            let mut markers = world[..10].to_vec();
            if i == 4 {
                for (k, d) in [(0, Vec3::new(1.2, 0.0, 0.0)), (2, Vec3::new(-1.2, 0.0, 0.0)), (4, Vec3::new(0.0, 0.0, 1.2)), (6, Vec3::new(0.0, 0.0, -1.2))] {
                    markers[k] += d;
                }
            }
            let hint = tracker.estimate(&render(&markers, &truth, i as u64), &slam);
            if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                slam = h.pose;
            }
            kinds.push(hint.map(|h| h.kind));
        }
        assert_eq!(kinds[4], Some(HintKind::Prior), "the noisy frame is a prior: {kinds:?}");
        assert!(kinds.iter().enumerate().all(|(i, k)| i == 4 || *k == Some(HintKind::Fixed)), "{kinds:?}");
    }

    #[test]
    fn a_short_dropout_does_not_let_a_contradicted_wrong_match_in() {
        // The scene of `a_wrong_match_that_a_near_fit_contradicts_never_confirms`, with six
        // frames without markers first: the widened gates (56 mm) cover the wrong pose 45 mm away.
        let world = constellation(8, 20);
        let shift = Vec3::new(45.0, 0.0, 0.0);
        let false_dot = world[3] + Vec3::new(0.0, 0.0, 20.0);
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        for p in [world[0], world[1], world[2], false_dot] {
            map.add(p + shift, 6.0);
        }
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), reloc_min_inliers: 100, ..Default::default() };
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        let mut slam = Transform::default();
        for i in 0..24usize {
            let markers: Vec<Vec3> = match i {
                0..3 => world[..10].to_vec(),
                3..9 => world[..2].to_vec(),
                _ => vec![world[0], world[1], world[2], false_dot],
            };
            let at = pose(0.0, 0.0, 0.0, Vec3::new(0.03 * (i % 2) as f32, 0.0, 0.0));
            if let Some(h) = tracker.estimate(&render(&markers, &at, i as u64), &slam) {
                assert!(h.kind != HintKind::Fixed || h.pose.translation.length() < 30.0, "frame {i}: {:?}", tracker.report());
                if h.kind == HintKind::Fixed {
                    slam = h.pose;
                }
            }
        }
    }

    #[test]
    fn scale_step_repeats_a_step() {
        let step = pose(0.0, 0.0, 0.1, Vec3::new(2.0, 0.0, 0.0));
        let three = scale_step(&step, 3.0);
        assert!((rotation_delta(&three, &Transform::default()) - 0.3).abs() < 1e-4);
        assert!(three.translation.distance(Vec3::new(6.0, 0.0, 0.0)) < 1e-4);
        assert!(rotation_delta(&scale_step(&Transform::default(), 5.0), &Transform::default()) < 1e-6);
    }

    #[test]
    fn a_prior_while_locating_does_not_end_locating() {
        // Global Marker phase 2: three markers give only a prior; the scanner then moves 60 mm
        // and sees five. Still the first fixed pose in the map, so not far.
        let world = constellation(8, 20);
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        let first = tracker.estimate(&render(&world[..3], &pose(0.0, 0.0, 0.0, Vec3::new(-30.0, 0.0, 0.0)), 0), &Transform::default());
        assert_eq!(first.map(|h| h.kind), Some(HintKind::Prior), "{:?}", tracker.report());
        let at = pose(0.0, 0.0, 0.0, Vec3::new(30.0, 0.0, 0.0));
        let hint = tracker.estimate(&render(&world[..5], &at, 1), &Transform::default()).expect("located");
        assert_eq!(hint.kind, HintKind::Fixed, "{:?}", tracker.report());
    }

    #[test]
    fn a_failed_first_frame_against_a_finished_map_keeps_the_scanner_locating() {
        // Global Marker phase 2: the scanner is 40 mm from the map origin. The first frame's
        // three markers do not fit (one 3 mm off), so it gives no pose; the next frame with five
        // markers is still the first pose in the map and must be fixed, not "far".
        let world = constellation(8, 20);
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let at = pose(0.0, 0.0, 0.02, Vec3::new(40.0, 0.0, 0.0));
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        let mut bad = world[..3].to_vec();
        bad[1] += Vec3::new(3.0, 0.0, 0.0);
        assert!(tracker.estimate(&render(&bad, &at, 0), &Transform::default()).is_none(), "{:?}", tracker.report());
        let hint = tracker.estimate(&render(&world[..5], &at, 1), &Transform::default()).expect("located");
        assert_eq!(hint.kind, HintKind::Fixed, "{:?}", tracker.report());
        assert!(hint.pose.translation.distance(at.translation) < 0.5);
    }

    #[test]
    fn only_cross_lines_dark_gives_a_raw_pair_the_line_piece_rules() {
        // The detector settings a 1280-wide raw pair gets: no rule for the default (General,
        // Reflective, Outdoor, Parallel Lines) and Single Line configurations, all of them for
        // Cross Lines + Dark; the rectified images never.
        let off = |d: &crate::detect::DetectorConfig| {
            !d.reject_line_pieces && (d.on_line_peak_margin, d.line_peak_margin, d.line_peak_ceiling, d.round_keep_ratio) == (0.0, 0.0, 0.0, 0.0)
        };
        for (name, cfg) in [("default", MarkerTrackerConfig::default()), ("single_line", MarkerTrackerConfig::single_line())] {
            assert!(off(&cfg.detector_for(1280, true)), "{name}");
            assert!(off(&cfg.detector_for(640, true)), "{name}");
        }
        let dark = MarkerTrackerConfig::cross_lines_dark();
        let d = dark.detector_for(1280, true);
        assert!(d.reject_line_pieces && d.on_line_peak_margin == 45.0 && d.line_peak_margin == 50.0 && d.line_peak_ceiling == 150.0 && d.round_keep_ratio == 1.3);
        assert!(off(&dark.detector_for(1280, false)), "rectified images are untouched");
        // Everything but the rule fields is the same as for the default configuration.
        let plain = MarkerTrackerConfig::default().detector_for(1280, true);
        assert_eq!(crate::detect::DetectorConfig { reject_line_pieces: false, on_line_peak_margin: 0.0, line_peak_margin: 0.0, line_peak_ceiling: 0.0, round_keep_ratio: 0.0, ..d }, plain);
        // A configuration saved before the rules existed reads with them off.
        let mut json = serde_json::to_value(MarkerTrackerConfig::default()).unwrap();
        for k in ["raw_reject_line_pieces", "raw_on_line_peak_margin", "raw_line_peak_margin", "raw_line_peak_ceiling", "raw_round_keep_ratio", "raw_round_keep_min_roundness", "raw_round_keep_ring_level"] {
            json.as_object_mut().unwrap().remove(k);
        }
        let old: MarkerTrackerConfig = serde_json::from_value(json).unwrap();
        assert_eq!(old, MarkerTrackerConfig::default());
        assert!(!old.line_pieces_on());
        // The record keeps every parameter.
        let rec = dark.line_pieces_json();
        assert_eq!(rec["enabled"], true);
        assert_eq!((rec["line_peak_margin"].as_f64(), rec["round_keep_ratio"].as_f64()), (Some(50.0), Some(1.3f32 as f64)));
        assert_eq!(MarkerTrackerConfig::default().line_pieces_json()["enabled"], false);
    }

    #[test]
    fn single_line_config_lowers_the_contrast_and_blurs_raw_pairs_only() {
        let c = MarkerTrackerConfig::single_line();
        assert!(c.raw_min_contrast < MarkerTrackerConfig::default().raw_min_contrast);
        assert_eq!((c.raw_smooth_px, MarkerTrackerConfig::default().raw_smooth_px), (2, 0));
        assert_eq!((c.raw_line_peak_margin, c.raw_line_peak_ceiling), (0.0, 0.0), "dim Single Line markers must not require peak > laser line");
        assert_eq!(c.detector, MarkerTrackerConfig::default().detector, "lit (rectified) images unchanged");
        assert!(!c.line_pieces_on(), "Single Line keeps the old detector");
        assert!(!MarkerTrackerConfig::default().line_pieces_on(), "General / Reflective / Outdoor / Parallel Lines keep the old detector");
        let dark = MarkerTrackerConfig::cross_lines_dark();
        assert!(dark.raw_reject_line_pieces && dark.raw_line_peak_margin > 0.0 && dark.raw_line_peak_ceiling > 0.0 && dark.raw_round_keep_ratio > 0.0);
        assert_eq!(dark.clone().without_line_pieces(), MarkerTrackerConfig::default());
        assert_eq!(dark.detector, MarkerTrackerConfig::default().detector, "non-laser rectified images unchanged");
    }

    #[test]
    fn one_marker_off_its_place_is_left_out_of_a_fixed_pose() {
        // Live Single Line, 2026-12-06: from one frame on, one of six markers measured ~1 mm off
        // its map place; the fit of all six moved the pose 4 mm on a static scene.
        let world = constellation(8, 20)[..8].to_vec(); // not all of them triangulate in this rig
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..MarkerTrackerConfig::single_line() };
        let at = pose(0.0, 0.0, 0.0, Vec3::new(1.0, 0.0, 0.0));
        let mut tracker = MarkerTracker::with_fixed_map(cfg, map);
        let first = tracker.estimate(&render(&world, &at, 0), &Transform::default()).expect("first");
        let seen = tracker.report().inliers;
        assert!(first.kind == HintKind::Fixed && seen >= 5, "{:?}", tracker.report());
        let mut moved = world.clone();
        moved[0] += Vec3::new(1.2, 0.0, 0.0);
        let hint = tracker.estimate(&render(&moved, &at, 1), &first.pose).expect("second");
        assert_eq!((hint.kind, tracker.report().inliers), (HintKind::Fixed, seen - 1), "{:?}", tracker.report());
        assert!(hint.pose.translation.distance(at.translation) < 0.2, "{:?}", hint.pose);
    }

    #[test]
    fn raw_pairs_keep_to_the_laser_range_and_sticker_size() {
        let c = MarkerTrackerConfig::default();
        assert!(c.raw_max_depth_mm < c.stereo.max_depth_mm && c.raw_max_diameter_mm < c.stereo.max_diameter_mm);
        assert!(c.raw_max_depth_mm >= 450.0 && c.raw_max_diameter_mm >= 7.0, "the laser range and Revo's 6 mm stickers stay in");
    }

    #[test]
    fn fixed_map_relocates_without_guess() {
        let world = constellation(8, 20);
        let mut map = MarkerMap::new();
        for p in &world {
            map.add(*p, 6.0);
        }
        let mut tracker = MarkerTracker::with_fixed_map(MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() }, map);
        let truth = pose(0.1, -0.05, 0.3, Vec3::new(15.0, -10.0, 5.0));
        let hint = tracker.estimate(&render(&world, &truth, 0), &Transform::default()).expect("located");
        assert_eq!(hint.kind, HintKind::Fixed);
        assert!(hint.pose.translation.distance(truth.translation) < 0.5);
        assert_eq!(tracker.map().lock().unwrap().len(), 20, "fixed map does not grow");
    }

    /// A continued pass: the map of the first session, the scanner put down and picked up again
    /// 100 mm and 30 deg away from where that session ended.
    #[test]
    fn a_seeded_map_locates_a_moved_scanner_and_never_anchors_at_the_last_pose() {
        let world: Vec<Vec3> = constellation(42, 40).into_iter().map(|p| Vec3::new(p.x * 1.5, p.y, p.z)).collect();
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let mut seed = MarkerMap::new();
        for p in world.iter().filter(|p| p.x < 30.0) {
            seed.add(*p, 6.0);
        }
        let seeded = seed.len();
        let mut tracker = MarkerTracker::new(cfg);
        tracker.seed_map(seed);
        assert!(tracker.is_seeded() && !tracker.located());
        // Where the first session ended: the slam tracker's pose when the continued one starts.
        let stale = pose(0.0, 0.0, -0.52, Vec3::new(-70.0, -60.0, 10.0));
        let mut last = stale;
        let mut fixed_at = None;
        for i in 0..30u64 {
            let t = i as f32 * 0.04;
            let truth = pose(0.05 * t.sin(), 0.0, 0.25 * t, Vec3::new(30.0 * t, 8.0 * t, 3.0 * t.sin()));
            let hint = tracker.estimate(&render(&world, &truth, i), &last);
            if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                fixed_at.get_or_insert(i);
                assert!(h.pose.translation.distance(truth.translation) < 0.8, "frame {i}: a fixed pose off the truth: {:?}", h.pose);
                assert!(rotation_delta(&h.pose, &truth) < 0.006, "frame {i}");
                last = h.pose;
            }
            assert_ne!(hint.map(|h| h.pose), Some(stale), "frame {i}: nothing is anchored at the stale pose");
        }
        let fixed_at = fixed_at.expect("located");
        assert!(fixed_at < reloc_frames(&tracker.config), "located within the confirmation frames: {fixed_at}");
        assert!(tracker.located());
        let map = tracker.map();
        let map = map.lock().unwrap();
        assert!(map.len() > seeded, "markers first seen in this session join the map once located: {} of {seeded}", map.len());
        // The seeded markers stay where they were.
        for m in map.markers.iter().take(seeded) {
            let truth = world.iter().map(|w| w.distance(m.pos())).fold(f32::INFINITY, f32::min);
            assert!(truth < 0.5, "seeded marker {} moved {truth:.2} mm", m.id);
        }
    }

    fn reloc_frames(c: &MarkerTrackerConfig) -> u64 {
        c.reloc_confirm_frames as u64 + 1
    }

    #[test]
    fn a_seeded_map_that_does_not_match_gives_no_fixed_pose() {
        // The markers of another set-up: nothing in view fits the seed.
        let world = constellation(8, 20);
        let other: Vec<Vec3> = constellation(99, 20).into_iter().map(|p| p + Vec3::new(400.0, 0.0, 0.0)).collect();
        let mut seed = MarkerMap::new();
        for p in &other {
            seed.add(*p, 6.0);
        }
        let mut tracker = MarkerTracker::new(MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() });
        tracker.seed_map(seed);
        let mut last = Transform::default();
        for i in 0..10u64 {
            let truth = pose(0.0, 0.0, 0.02 * i as f32, Vec3::new(2.0 * i as f32, 0.0, 0.0));
            let hint = tracker.estimate(&render(&world, &truth, i), &last);
            assert!(hint.is_none_or(|h| h.kind != HintKind::Fixed), "frame {i}: {:?}", tracker.report());
            last = truth;
        }
        assert!(!tracker.located());
        assert_eq!(tracker.map().lock().unwrap().len(), 20, "an unlocated seeded map does not grow");
    }

    #[test]
    fn a_restarted_map_places_the_next_markers_at_their_own_frame_pose() {
        let world = constellation(8, 20);
        let mut tracker = MarkerTracker::new(MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() });
        // Anchored at a stale pose first.
        let stale = pose(0.0, 0.0, 0.4, Vec3::new(50.0, 0.0, 0.0));
        assert!(tracker.estimate(&render(&world, &Transform::default(), 0), &stale).is_some());
        tracker.restart_map();
        assert!(tracker.map().lock().unwrap().is_empty());
        let at = pose(0.0, 0.0, 0.05, Vec3::new(5.0, 0.0, 0.0));
        assert!(tracker.estimate(&render(&world, &at, 1), &stale).is_none(), "waits for the frame's own pose");
        // The slam tracker placed frame 1 at `at`; frame 2 is a little further.
        let next = pose(0.0, 0.0, 0.06, Vec3::new(6.0, 0.0, 0.0));
        let hint = tracker.estimate(&render(&world, &next, 2), &at).expect("pose");
        assert_eq!(hint.kind, HintKind::Fixed);
        assert!(hint.pose.translation.distance(next.translation) < 0.5, "{:?}", hint.pose);
    }

    // --- Turntable passes with two marker sets (review of 2026-12-12) ---

    /// The turntable axis in the sensor frame: the scene faces the sensor (planes y = const),
    /// the axis runs along Y through x = 60, z = 0.
    const AXIS: Vec3 = Vec3::new(60.0, 0.0, 0.0);

    /// `n` points on the plane `y` between `r_min` and `r_max` from the axis, inside the IR view
    /// and at least 15 mm from each other and from `others`.
    fn ring(seed: u64, n: usize, y: f32, r_min: f32, r_max: f32, others: &[Vec3]) -> Vec<Vec3> {
        let mut state = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
        let mut next = || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (state >> 40) as f32 / (1u64 << 24) as f32
        };
        let mut pts: Vec<Vec3> = Vec::new();
        let mut tries = 0;
        while pts.len() < n {
            tries += 1;
            assert!(tries < 100_000, "no room for {n} points");
            let (a, r) = (next() * std::f32::consts::TAU, r_min + next() * (r_max - r_min));
            let p = Vec3::new(AXIS.x + r * a.cos(), y, r * a.sin());
            let visible = p.x / y > -0.2 && p.x / y < 0.58 && -p.z / y > -0.3 && -p.z / y < 0.32;
            if visible && pts.iter().chain(others).all(|q| q.distance(p) > 15.0) {
                pts.push(p);
            }
        }
        pts
    }

    /// The turntable turned by `deg` about the axis: sensor <- turntable (world at frame 0).
    fn turned(deg: f32) -> Transform {
        let r = glam::Quat::from_rotation_y(deg.to_radians());
        Transform::from_rotation_translation(r, AXIS - r * AXIS)
    }

    struct TurntableStep {
        hint: Option<PoseHint>,
        /// The true object pose (world <- sensor).
        truth: Transform,
    }

    /// Runs a still sensor over a turntable turning `deg_per_frame`: `turning` (turntable frame =
    /// sensor frame of frame 0) and `fixed` markers (the table). `region`: the depth's turntable
    /// region and the frame from which on it is known.
    fn turntable_run(tracker: &mut MarkerTracker, turning: &[Vec3], fixed: &[Vec3], frames: u64, deg_per_frame: f32, region: Option<(CarrierRegion, u64)>) -> Vec<TurntableStep> {
        let mut last = Transform::default();
        (0..frames)
            .map(|k| {
                let t = turned(deg_per_frame * k as f32);
                let sensor: Vec<Vec3> = turning.iter().map(|p| t.transform_point3(*p)).chain(fixed.iter().copied()).collect();
                let frame = render(&sensor, &Transform::default(), k);
                tracker.set_turntable_region(region.filter(|(_, from)| k >= *from).map(|(r, _)| r));
                let hint = tracker.estimate(&frame, &last);
                if let Some(h) = hint {
                    last = h.pose;
                }
                // `TRACE=1 cargo test ... -- --nocapture` prints every frame.
                if std::env::var("TRACE").is_ok() {
                    let r = tracker.report();
                    let e = hint.map(|h| (rotation_delta(&h.pose, &t.inverse()).to_degrees(), h.pose.translation.distance(t.inverse().translation)));
                    eprintln!("{k}: {:?} err {e:?} inl {} map {} split {:?}", hint.map(|h| h.kind), r.inliers, r.map_size, r.split);
                }
                TurntableStep { hint, truth: t.inverse() }
            })
            .collect()
    }

    fn split_tracker() -> MarkerTracker {
        let mut tracker = MarkerTracker::new(MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() });
        tracker.enable_turntable_split();
        tracker
    }

    /// Largest error of the fixed poses of `steps` against the truth (degrees, mm) and how many.
    /// The world is the sensor frame of the frame that started the map (`origin`, the truth's
    /// pose there).
    fn fixed_errors(steps: &[TurntableStep], origin: &Transform) -> (f32, f32, usize) {
        let mut out = (0.0f32, 0.0f32, 0);
        for s in steps {
            if let Some(h) = s.hint.filter(|h| h.kind == HintKind::Fixed) {
                let want = compose(&origin.inverse(), &s.truth);
                out.0 = out.0.max(rotation_delta(&h.pose, &want).to_degrees());
                out.1 = out.1.max(h.pose.translation.distance(want.translation));
                out.2 += 1;
            }
        }
        out
    }

    /// The truth at the first frame with a hint (where the map started).
    fn origin(steps: &[TurntableStep]) -> Transform {
        steps.iter().find(|s| s.hint.is_some()).expect("a hint").truth
    }

    #[test]
    fn stickers_on_a_box_top_do_not_turn_the_turntables_markers_into_table_markers() {
        // A box top with 5 stickers 50 mm above a turntable with 6 (no table stickers): the
        // markers' two layers take the box top for the turntable top in the first frames, the
        // depth's region (the real top, y = 300) comes from frame 3 on, as the turntable filter
        // gives it. Before the review the 6 turntable stickers stayed table markers for good
        // (scene map, never the object's) and the scene pose followed the turntable.
        let turntable = ring(3, 6, 300.0, 35.0, 85.0, &[]);
        let box_top = ring(4, 5, 250.0, 0.0, 40.0, &turntable);
        let turning: Vec<Vec3> = box_top.iter().chain(&turntable).copied().collect();
        let depth = CarrierRegion { normal: -Vec3::Y, offset: -300.0, center: Vec3::new(AXIS.x, 300.0, 0.0), radius_mm: 110.0, height_mm: 90.0, plane_tol_mm: 3.0 };
        let mut tracker = split_tracker();
        let steps = turntable_run(&mut tracker, &turning, &[], 45, 2.0, Some((depth, 3)));
        assert!(steps[0].hint.is_some(), "the box top's stickers start the map at once");
        let (deg, mm, fixed) = fixed_errors(&steps, &origin(&steps));
        assert!(fixed >= 40 && deg < 0.5 && mm < 2.0, "{fixed} fixed, {deg:.2} deg / {mm:.2} mm");
        assert!(tracker.scene_markers().is_empty(), "no turntable sticker in the table's map: {:?}", tracker.scene_markers());
        assert!(tracker.scene_motion().is_none(), "no scene pose following the turntable");
        let map = tracker.map().lock().unwrap().positions();
        let on_turntable = turntable.iter().filter(|p| map.iter().any(|q| q.distance(**p) < 2.0)).count();
        assert!(on_turntable >= 5, "the turntable's stickers joined the object's map ({on_turntable} of 6, map {})", map.len());
    }

    #[test]
    fn a_small_object_with_three_stickers_in_its_cylinder_starts_on_the_rim_markers() {
        // The depth's capture cylinder (the object's, radius 40 mm) holds 3 turntable stickers,
        // 4 more sit near the rim, 6 on the table 10 mm lower. Before the review every frame
        // waited for a fourth marker in the cylinder and the pass never started.
        let inside = ring(7, 3, 300.0, 5.0, 35.0, &[]);
        let rim = ring(8, 4, 300.0, 60.0, 90.0, &inside);
        let table = ring(9, 6, 310.0, 100.0, 125.0, &[inside.clone(), rim.clone()].concat());
        let region = CarrierRegion { normal: -Vec3::Y, offset: -300.0, center: Vec3::new(AXIS.x, 300.0, 0.0), radius_mm: 40.0, height_mm: 80.0, plane_tol_mm: 3.0 };
        let turning: Vec<Vec3> = inside.iter().chain(&rim).copied().collect();
        let mut tracker = split_tracker();
        let steps = turntable_run(&mut tracker, &turning, &table, 30, 2.0, Some((region, 0)));
        assert!(steps[0].hint.is_some_and(|h| h.kind == HintKind::Fixed), "the first frame starts the map");
        let (deg, mm, fixed) = fixed_errors(&steps, &origin(&steps));
        assert!(fixed >= 28 && deg < 0.5 && mm < 2.0, "{fixed} fixed, {deg:.2} deg / {mm:.2} mm");
        let map = tracker.map().lock().unwrap().positions();
        assert!(map.iter().all(|q| turning.iter().any(|p| p.distance(*q) < 2.0)), "only turntable stickers in the map: {map:?}");
        assert!(tracker.scene_markers().len() >= 5, "the table's stickers are the scene: {}", tracker.scene_markers().len());
    }

    #[test]
    fn without_a_region_a_weak_turntable_group_takes_the_pose_back_from_more_table_markers() {
        // A turntable as thin as a sticker (one marker layer: no region), 5 stickers on it and 8
        // on the table around it. The first map holds both; the near fit follows the table (no
        // motion). Before the review only a turntable group of 6 or more moved the table's
        // markers out, so this pass stayed at "no motion".
        let turntable = ring(11, 5, 300.0, 35.0, 85.0, &[]);
        let table = ring(12, 8, 300.0, 100.0, 130.0, &turntable);
        let mut tracker = split_tracker();
        let steps = turntable_run(&mut tracker, &turntable, &table, 50, 2.0, None);
        // From frame 25 on (after the streak and the relabelling) the pose follows the turn.
        let (deg, mm, fixed) = fixed_errors(&steps[25..], &origin(&steps));
        assert!(fixed >= 20 && deg < 0.5 && mm < 2.0, "{fixed} fixed from frame 25, {deg:.2} deg / {mm:.2} mm");
        assert!(tracker.report().split.is_some_and(|r| r.relabelled >= 6), "{:?}", tracker.report().split);
        let map = tracker.map().lock().unwrap().positions();
        assert!(map.iter().all(|q| turntable.iter().any(|p| p.distance(*q) < 2.0)), "only turntable stickers left in the map: {} markers", map.len());
    }

    #[test]
    fn review_weak_matches_need_consistent_rotation() {
        let mut history = None;
        for (i, axis) in [Vec3::Y, Vec3::X, Vec3::Z, Vec3::X].into_iter().enumerate() {
            let q = glam::Quat::from_axis_angle(axis, (4.0 + i as f32).to_radians());
            assert!(!weak_fit(&mut history, i as u64, vec![1,2,3,4], q), "chance fit {i}");
        }
    }

    #[test]
    fn review_one_marker_layer_survives_global_phase_one() {
        let mut t = crate::GlobalMarkerSession::phase1(MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() });
        t.enable_turntable_split();
        let dots = ring(11, 9, 300.0, 35.0, 85.0, &[]);
        turntable_run(&mut t, &dots, &[], 20, 0.3, None);
        let map = t.map();
        let ids: Vec<_> = map.lock().unwrap().markers.iter().map(|m| m.id).collect();
        assert!(ids.len() >= 6);
        let (stored, _) = crate::StoredMarkerMap::captured("single layer", &map, &t.observations());
        assert!(ids.iter().all(|id| stored.map.markers.iter().any(|m| m.id == *id && m.observations >= 2)));
    }

    #[test]
    fn a_slow_turn_separates_even_with_only_five_turning_stickers() {
        let moving = ring(11, 5, 300.0, 35.0, 85.0, &[]);
        let fixed = ring(12, 8, 300.0, 100.0, 130.0, &moving);
        let mut tracker = split_tracker();
        let steps = turntable_run(&mut tracker, &moving, &fixed, 200, 0.06, None);
        let (deg, _, n) = fixed_errors(&steps[150..], &origin(&steps));
        assert!(n >= 40 && deg < 1., "{n} fixed, {deg} degrees");
    }

    #[test]
    fn auto_detects_a_late_slow_turn_without_a_rate_threshold() {
        let moving = ring(11, 5, 300.0, 35.0, 85.0, &[]);
        let fixed = ring(12, 8, 300.0, 100.0, 130.0, &moving);
        let mut tracker = MarkerTracker::new(MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() });
        let mut probe = MotionProbe::default();
        for k in 0..800u64 {
            let turn = turned(k.saturating_sub(180) as f32 * 0.01);
            let world: Vec<_> = moving.iter().map(|p| turn.transform_point3(*p)).chain(fixed.iter().copied()).collect();
            let frame = render(&world, &turned(k as f32 * 0.018), k);
            tracker.estimate(&frame, &Transform::default());
            if probe.observe(&tracker) {
                assert!(k > 180);
                return;
            }
        }
        panic!("no switch after six degrees");
    }

    #[test]
    fn a_handheld_orbit_of_static_stickers_never_suggests_a_turntable() {
        let scene = ring(12, 16, 300.0, 35.0, 125.0, &[]);
        let mut tracker = MarkerTracker::new(MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() });
        let mut last = Transform::default();
        let mut probe = MotionProbe::default();
        for k in 0..180 {
            let frame = render(&scene, &turned(k as f32 * 0.2), k);
            if let Some(h) = tracker.estimate(&frame, &last) {
                last = h.pose;
            }
            assert!(!tracker.report().two_sets, "false motion at {k}");
            assert!(!probe.observe(&tracker), "false Auto switch at {k}");
        }
    }

    #[test]
    fn the_two_set_search_runs_only_where_its_result_is_used() {
        assert!(two_set_check_due(true, MapMode::Build, 7), "turntable pass building its map: every frame");
        assert!(!two_set_check_due(true, MapMode::Fixed, 8), "turntable pass on a stored map (GM step 2): never");
        assert!(two_set_check_due(false, MapMode::Build, 8) && !two_set_check_due(false, MapMode::Build, 9), "handheld: every fourth frame");
        assert!(two_set_check_due(false, MapMode::Fixed, 8), "handheld GM step 2: the hint, every fourth frame");
    }

    #[test]
    fn cross_lines_dark_rejects_rim_comb_and_glue_lump_while_tracking_real_markers() {
        use crate::detect::tests::{draw_ellipse_max, draw_gaussian_arc, draw_gaussian_line};
        use scancraft_core::{RawCamera, StereoRectification};

        // POP 4 blue calibration geometry at 1280x1024 (raw pair triggers the laser-mode rules).
        const W: u32 = 1280;
        const H: u32 = 1024;
        const FX: f64 = 1482.669;
        const CX_L: f64 = 340.440;
        const CX_R: f64 = 950.008;
        const CY: f64 = 485.670;
        const BASELINE: f32 = 118.63;
        let raw_cam = |cx: f64| RawCamera {
            fx: FX,
            fy: FX,
            cx,
            cy: CY,
            distortion: [0.0; 5],
            raw_to_rectified: [FX, 0.0, cx, 0.0, FX, CY, 0.0, 0.0, 1.0],
        };
        let rig = Arc::new(StereoRig {
            width: W,
            height: H,
            intrinsics: PinholeIntrinsics { fx: FX as f32, fy: FX as f32, cx: CX_L as f32, cy: CY as f32 },
            baseline_mm: BASELINE,
            disparity_offset_px: 0.0,
            calibration_set: "blue".into(),
            rectification: Some(StereoRectification { left: raw_cam(CX_L), right: raw_cam(CX_R), right_cx: CX_R }),
        });
        let geo = StereoGeometry::from_rig(&rig, (CX_R - CX_L) as f32);

        // 7 real stickers on marker blocks around the sprayed part (4×6 mm + 3×3 mm, peaks 175-250).
        let real_stickers: [(Vec3, f32, f32); 7] = [
            (Vec3::new(5.0, 290.0, 58.0), 3.0, 250.0),
            (Vec3::new(65.0, 295.0, 62.0), 3.0, 225.0),
            (Vec3::new(125.0, 305.0, 50.0), 3.0, 190.0),
            (Vec3::new(10.0, 300.0, -52.0), 3.0, 240.0),
            (Vec3::new(72.0, 292.0, -56.0), 1.5, 210.0),
            (Vec3::new(130.0, 310.0, -44.0), 1.5, 175.0),
            (Vec3::new(145.0, 298.0, 6.0), 1.5, 235.0),
        ];

        // False 3D laser-line sites on the marker-free part:
        // - two widened rim-step pieces (2.8 mm, 3.2 mm; peaks 82, 104),
        // - one offset glue-lump segment (5.5 mm; peak 96),
        // - one curved relief arc apex (3.0 mm; peak 88).
        let false_sites: [(Vec3, f32, f32, f32, bool); 4] = [
            (Vec3::new(36.0, 285.0, 14.0), 1.5, 1.1, 82.0, true),   // rim step 1 (on line)
            (Vec3::new(74.0, 286.0, 18.0), 1.7, 1.2, 104.0, true),  // rim step 2 (on line)
            (Vec3::new(98.0, 282.0, -10.0), 2.8, 1.3, 96.0, false), // disconnected glue lump
            (Vec3::new(50.0, 288.0, -18.0), 1.6, 1.1, 88.0, true),  // curved relief arc apex
        ];

        let mut frames = Vec::new();
        let mut truths = Vec::new();
        for i in 0..16u64 {
            let t = i as f32;
            let truth = pose(0.0, 0.0, 0.008 * t, Vec3::new(2.2 * t, 0.5 * (t * 0.4).sin(), 1.1 * (t * 0.3).sin()));
            let inv = truth.inverse();
            let (mut l, mut r) = (blank(W, H, 16), blank(W, H, 16));
            let line_angle = if i % 2 == 0 { 1.18f32 } else { std::f32::consts::PI - 1.18 };
            // Background fan of parallel laser lines of the active Cross Lines family.
            for img in [&mut l, &mut r] {
                for k in 0..11 {
                    draw_gaussian_line(img, 90.0 + k as f32 * 115.0 + (i as f32 * 3.0) % 40.0, 512.0, line_angle, 1.4, 88.0);
                }
            }
            // Project false laser-line pieces onto the sprayed part.
            for &(p, ra_mm, rb_mm, peak, on_line) in &false_sites {
                let s = inv.transform_point3(p);
                let Some((pl, pr)) = geo.project(s) else { continue };
                let (ra, rb) = (ra_mm * geo.fx / s.y, rb_mm * geo.fx / s.y);
                for (img, pt) in [(&mut l, pl), (&mut r, pr)] {
                    if on_line {
                        if (peak - 88.0).abs() < 1.0 {
                            draw_gaussian_arc(img, pt.x - 40.0, pt.y, 40.0, -1.0, 1.0, 1.5, 86.0);
                        } else {
                            draw_gaussian_line(img, pt.x, pt.y, line_angle, 1.4, 88.0);
                        }
                    }
                    draw_ellipse_max(img, pt.x, pt.y, ra, rb, 0.2, peak);
                }
            }
            // Project real retro-reflective stickers (clear a dark ring around uncrossed stickers,
            // leave sticker 2 crossed by a laser line to verify crossed real stickers stay tracked).
            for (idx, &(p, rad_mm, peak)) in real_stickers.iter().enumerate() {
                let s = inv.transform_point3(p);
                let Some((pl, pr)) = geo.project(s) else { continue };
                let rad = rad_mm * geo.fx / s.y;
                for (img, pt) in [(&mut l, pl), (&mut r, pr)] {
                    draw_ellipse(img, pt.x, pt.y, rad + 9.0, rad + 9.0, 0.0, 16.0);
                    draw_ellipse(img, pt.x, pt.y, rad, rad, 0.0, peak);
                    if idx == 2 {
                        draw_gaussian_line(img, pt.x, pt.y, line_angle, 1.4, 92.0);
                    }
                }
            }
            let mut f = SensorFrame::new(i, i * 33);
            f.ir = Some(IrImages { left: l, right: Some(r), rectified: false, rig: Some(rig.clone()) });
            frames.push(f);
            truths.push(truth);
        }

        let run = |cfg: MarkerTrackerConfig| {
            let mut tracker = MarkerTracker::new(cfg);
            let mut last = Transform::default();
            let (mut det_l, mut det_r, mut tri, mut fixed) = (0usize, 0usize, 0usize, 0usize);
            let mut max_err = 0.0f32;
            for (f, truth) in frames.iter().zip(&truths) {
                let hint = tracker.estimate(f, &last);
                let r = tracker.report();
                det_l += r.detected_left;
                det_r += r.detected_right;
                tri += r.triangulated;
                if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                    fixed += 1;
                    max_err = max_err.max(h.pose.translation.distance(truth.translation));
                    last = h.pose;
                }
            }
            let map = tracker.map().lock().unwrap().clone();
            (det_l, det_r, tri, fixed, max_err, map)
        };

        let old_cfg = MarkerTrackerConfig::cross_lines_dark().without_line_pieces();
        let (bl, br, bt, bf, _berr, bmap) = run(old_cfg);
        let (al, ar, at, af, aerr, amap) = run(MarkerTrackerConfig::cross_lines_dark());

        eprintln!(
            "cross_lines_dark synthetic 16f: BEFORE det L={bl} R={br} tri={bt} map={} fixed={bf} | AFTER det L={al} R={ar} tri={at} map={} fixed={af} max_err={aerr:.3} mm",
            bmap.len(),
            amap.len()
        );

        // Pre-change baseline fails: false rim/lump/arc blobs are detected, triangulated and added to the map.
        assert!(bmap.len() > real_stickers.len(), "expected false map entries before the fix, got {}", bmap.len());
        assert!(bt > at, "expected fewer triangulations after dropping false pieces: before {bt} vs after {at}");

        // After fix: zero false map entries, all 7 real stickers mapped, every frame tracked cleanly.
        assert_eq!(amap.len(), real_stickers.len(), "map must contain only the {} real stickers: {:?}", real_stickers.len(), amap.markers);
        for m in &amap.markers {
            let best = real_stickers.iter().map(|(p, _, _)| p.distance(m.pos())).fold(f32::MAX, f32::min);
            assert!(best < 0.8, "map marker {:?} is {best:.2} mm from any real sticker", m);
        }
        assert_eq!(af, frames.len(), "every frame should track with a fixed pose without delay");
        assert_eq!(al, real_stickers.len() * frames.len(), "exact real-sticker left detections");
        assert_eq!(ar, real_stickers.len() * frames.len(), "exact real-sticker right detections");
        assert_eq!(at, real_stickers.len() * frames.len(), "exact real-sticker triangulations");
        assert!(aerr < 0.5, "pose error {aerr:.3} mm");
    }

    /// The open-issues 3.6 scenario, rendered: 8 real stickers (two of them crossed by a laser
    /// line in most frames), a comb of laser-line pieces that slides 1.4-2.8 mm per frame along
    /// an edge into view, a new real sticker suspect in half of its frames and one suspect in
    /// every frame. Rules off: the comb founds map entries (the defect). Suspect mode: no comb
    /// entry, every real sticker tracked, the half-suspect one joins late, the always-suspect
    /// one never joins.
    #[test]
    fn suspect_mode_tracks_real_stickers_while_a_sliding_line_comb_never_founds_the_map() {
        use crate::detect::tests::{draw_ellipse_max, draw_gaussian_line};
        use scancraft_core::{RawCamera, StereoRectification};

        // POP 4 blue calibration geometry at 1280x1024 (raw pair triggers the laser-mode rules).
        const W: u32 = 1280;
        const H: u32 = 1024;
        const FX: f64 = 1482.669;
        const CX_L: f64 = 340.440;
        const CX_R: f64 = 950.008;
        const CY: f64 = 485.670;
        const BASELINE: f32 = 118.63;
        let raw_cam = |cx: f64| RawCamera {
            fx: FX,
            fy: FX,
            cx,
            cy: CY,
            distortion: [0.0; 5],
            raw_to_rectified: [FX, 0.0, cx, 0.0, FX, CY, 0.0, 0.0, 1.0],
        };
        let rig = Arc::new(StereoRig {
            width: W,
            height: H,
            intrinsics: PinholeIntrinsics { fx: FX as f32, fy: FX as f32, cx: CX_L as f32, cy: CY as f32 },
            baseline_mm: BASELINE,
            disparity_offset_px: 0.0,
            calibration_set: "blue".into(),
            rectification: Some(StereoRectification { left: raw_cam(CX_L), right: raw_cam(CX_R), right_cx: CX_R }),
        });
        let geo = StereoGeometry::from_rig(&rig, (CX_R - CX_L) as f32);

        // 8 real stickers on marker blocks around the sprayed part; stickers 1 and 5 are crossed
        // by a laser line in most frames (not frame 0, so all 8 enter the first map in both
        // modes). Peaks 162-255 as on the owner's recordings.
        let real_stickers: [(Vec3, f32, f32); 8] = [
            (Vec3::new(5.0, 290.0, 58.0), 3.0, 250.0),
            (Vec3::new(65.0, 295.0, 62.0), 3.0, 165.0),
            (Vec3::new(125.0, 305.0, 50.0), 3.0, 190.0),
            (Vec3::new(10.0, 300.0, -52.0), 3.0, 240.0),
            (Vec3::new(72.0, 292.0, -56.0), 1.5, 210.0),
            (Vec3::new(130.0, 310.0, -44.0), 1.5, 165.0),
            (Vec3::new(145.0, 298.0, 6.0), 1.5, 235.0),
            (Vec3::new(40.0, 296.0, 20.0), 1.5, 175.0),
        ];
        // Two more real stickers that slide into view later: `half` crossed (suspect) on odd
        // frames only, `always` crossed on every frame. They sit on different image rows (z 80
        // vs 30): two markers on one row compete for the same right-image detections in the
        // stereo matching and both stop triangulating.
        let half = (Vec3::new(210.0, 292.0, 80.0), 3.0, 165.0);
        let always = (Vec3::new(225.0, 292.0, 30.0), 3.0, 165.0);

        // The comb: 5 laser-line pieces fixed on the part along an edge below the stickers,
        // staggered so no two share a stereo row and none is within the newcomer merge distance
        // of another. They slide into view from the right as the scanner moves +X.
        let comb: [(Vec3, f32); 5] = [
            (Vec3::new(190.0, 288.0, -70.0), 92.0),
            (Vec3::new(194.5, 288.0, -74.0), 96.0),
            (Vec3::new(199.0, 288.0, -78.0), 100.0),
            (Vec3::new(203.5, 288.0, -82.0), 104.0),
            (Vec3::new(208.0, 288.0, -86.0), 108.0),
        ];

        // Scanner motion: 1.4-2.8 mm per frame along +X (the comb slides that much per frame in
        // the sensor frame, over the newcomer's 1 mm shift limit).
        let speeds = [1.4f32, 1.75, 2.1, 2.45, 2.8];
        let xs: Vec<f32> = (0..28u64).scan(0.0f32, |x, i| {
            let x0 = *x;
            *x += speeds[(i as usize) % speeds.len()];
            Some(x0)
        }).collect();

        let mut frames = Vec::new();
        let mut truths = Vec::new();
        for (i, &x) in xs.iter().enumerate() {
            let i = i as u64;
            let truth = pose(0.0, 0.0, 0.0, Vec3::new(x, 0.0, 0.0));
            let inv = truth.inverse();
            let (mut l, mut r) = (blank(W, H, 16), blank(W, H, 16));
            let line_angle = if i % 2 == 0 { 1.18f32 } else { std::f32::consts::PI - 1.18 };
            // Background fan of parallel laser lines of the active Cross Lines family.
            for img in [&mut l, &mut r] {
                for k in 0..11 {
                    draw_gaussian_line(img, 90.0 + k as f32 * 115.0 + (i as f32 * 3.0) % 40.0, 512.0, line_angle, 1.4, 88.0);
                }
            }
            // The comb pieces, each on its laser line.
            for &(p, peak) in &comb {
                let s = inv.transform_point3(p);
                let Some((pl, pr)) = geo.project(s) else { continue };
                let (ra, rb) = (1.6 * geo.fx / s.y, 1.2 * geo.fx / s.y);
                for (img, pt) in [(&mut l, pl), (&mut r, pr)] {
                    draw_gaussian_line(img, pt.x, pt.y, line_angle, 1.4, 88.0);
                    draw_ellipse_max(img, pt.x, pt.y, ra, rb, 0.2, peak);
                }
            }
            // Real stickers: clear a dark ring, draw the sticker, and the crossing line where
            // the frame has one (135 peak: a 165 sticker over it is not clearly brighter, has no
            // dark ring all round and is under 1.3x the line, so the rules distrust it).
            for (idx, &(p, rad_mm, peak)) in real_stickers.iter().chain([half, always].iter()).enumerate() {
                let s = inv.transform_point3(p);
                let Some((pl, pr)) = geo.project(s) else { continue };
                let rad = rad_mm * geo.fx / s.y;
                let crossed = match idx {
                    1 | 5 => i % 3 != 0,
                    8 => i % 2 == 1,
                    9 => true,
                    _ => false,
                };
                for (img, pt) in [(&mut l, pl), (&mut r, pr)] {
                    draw_ellipse(img, pt.x, pt.y, rad + 9.0, rad + 9.0, 0.0, 16.0);
                    draw_ellipse(img, pt.x, pt.y, rad, rad, 0.0, peak);
                    if crossed {
                        draw_gaussian_line(img, pt.x, pt.y, line_angle, 1.4, 135.0);
                    }
                }
            }
            let mut f = SensorFrame::new(i, i * 33);
            f.ir = Some(IrImages { left: l, right: Some(r), rectified: false, rig: Some(rig.clone()) });
            frames.push(f);
            truths.push(truth);
        }

        let run = |cfg: MarkerTrackerConfig| {
            let mut tracker = MarkerTracker::new(cfg);
            let mut last = Transform::default();
            let mut kinds = Vec::new();
            let mut max_err = 0.0f32;
            for (f, truth) in frames.iter().zip(&truths) {
                let hint = tracker.estimate(f, &last);
                kinds.push(hint.map(|h| h.kind));
                if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                    max_err = max_err.max(h.pose.translation.distance(truth.translation));
                    last = h.pose;
                }
            }
            (tracker, kinds, max_err)
        };

        let off_cfg = MarkerTrackerConfig { record_observations: true, ..MarkerTrackerConfig::cross_lines_dark().without_line_pieces() };
        let suspect_cfg = MarkerTrackerConfig { record_observations: true, ..MarkerTrackerConfig::cross_lines_dark_suspect() };
        let (off_tracker, off_kinds, off_err) = run(off_cfg);
        let (sus_tracker, sus_kinds, sus_err) = run(suspect_cfg);
        assert!(off_kinds.iter().all(|k| *k == Some(HintKind::Fixed)), "rules off tracks every frame: {off_kinds:?}");
        assert!(sus_kinds.iter().all(|k| *k == Some(HintKind::Fixed)), "suspect mode tracks every frame: {sus_kinds:?}");

        let map_of = |t: &MarkerTracker| t.map().lock().unwrap().clone();
        let (off_map, sus_map) = (map_of(&off_tracker), map_of(&sus_tracker));
        let near_any = |map: &MarkerMap, points: &[Vec3], dist: f32| map.markers.iter().filter(|m| points.iter().any(|p| p.distance(m.pos()) < dist)).count();
        let comb_points: Vec<Vec3> = comb.iter().map(|(p, _)| *p).collect();
        let base_points: Vec<Vec3> = real_stickers.iter().map(|(p, _, _)| *p).collect();

        // The defect, with the rules off: comb pieces found map entries after their 5 sightings.
        let off_comb = near_any(&off_map, &comb_points, 2.0);
        assert!(off_comb >= 3, "rules off: the comb enters the map (the defect), got {off_comb} of 5: {:?}", off_map.markers.iter().map(|m| m.pos()).collect::<Vec<_>>());
        // Suspect mode: no comb entry at all, and every real sticker that is not suspect in
        // every frame is in the map.
        assert_eq!(near_any(&sus_map, &comb_points, 2.0), 0, "suspect mode: no comb entry: {:?}", sus_map.markers.iter().map(|m| m.pos()).collect::<Vec<_>>());
        assert_eq!(near_any(&sus_map, &base_points, 1.0), 8, "all 8 first-map stickers are in the map: {:?}", sus_map.markers.iter().map(|m| m.pos()).collect::<Vec<_>>());
        assert_eq!(near_any(&sus_map, &[half.0], 2.0), 1, "the half-suspect sticker joins: {:?}", sus_map.markers.iter().map(|m| m.pos()).collect::<Vec<_>>());
        assert_eq!(near_any(&sus_map, &[always.0], 2.0), 0, "the always-suspect sticker never joins");
        // Rules off, for comparison: the always-suspect sticker joins like any real one.
        assert_eq!(near_any(&off_map, &[always.0], 2.0), 1, "rules off: the always-crossed sticker joins");

        // Join frames and the delay of the half-suspect sticker (founded entries).
        let joined_near = |t: &MarkerTracker, p: Vec3| t.founded_markers().iter().find(|f| f.position.distance(p) < 2.0).copied();
        let off_half = joined_near(&off_tracker, half.0).expect("rules off: half joins");
        let sus_half = joined_near(&sus_tracker, half.0).expect("suspect mode: half joins");
        assert!(sus_half.frame > off_half.frame, "the half-suspect sticker joins later in suspect mode: {sus_half:?} vs {off_half:?}");
        assert_eq!(sus_half.trusted_sightings, 5);
        assert!(sus_half.suspect_sightings >= 3, "its suspect frames are recorded: {sus_half:?}");
        let off_comb_joins: Vec<u64> = comb_points.iter().filter_map(|p| joined_near(&off_tracker, *p).map(|f| f.frame)).collect();
        assert!(off_comb_joins.len() >= 3, "rules off: comb join frames {off_comb_joins:?}");
        assert!(comb_points.iter().all(|p| joined_near(&sus_tracker, *p).is_none()), "suspect mode: no comb join frames");

        // Poses use at least as many inliers per frame on the known markers as rules off. Counted
        // from the observations over the 8 first-map stickers (in both maps from frame 0; the
        // always-suspect sticker is deliberately not in the suspect map, so it is not compared).
        let base_ids = |t: &MarkerTracker| -> std::collections::HashSet<u32> {
            let map = t.map();
            let map = map.lock().unwrap();
            map.markers.iter().filter(|m| base_points.iter().any(|p| p.distance(m.pos()) < 1.5)).map(|m| m.id).collect()
        };
        let per_frame_real = |t: &MarkerTracker| -> Vec<usize> {
            let ids = base_ids(t);
            let obs = t.observations();
            let obs = obs.lock().unwrap();
            obs.iter().map(|o| o.markers.iter().filter(|(id, ..)| ids.contains(id)).count()).collect()
        };
        let (off_real, sus_real) = (per_frame_real(&off_tracker), per_frame_real(&sus_tracker));
        for (i, (&a, &b)) in off_real.iter().zip(&sus_real).enumerate() {
            assert!(b >= a, "frame {i}: suspect mode matches {b} real markers, rules off {a} (off {off_real:?}, sus {sus_real:?})");
        }

        // Point 4 of the brief, measured: suspect-matched detections refine known markers at full
        // weight - the final map positions of the 8 first-map stickers against their true places.
        let err_of = |map: &MarkerMap| -> (f32, f32) {
            let errs: Vec<f32> = base_points.iter().map(|p| map.markers.iter().map(|m| m.pos().distance(*p)).fold(f32::MAX, f32::min)).collect();
            (errs.iter().sum::<f32>() / errs.len() as f32, errs.iter().copied().fold(0.0f32, f32::max))
        };
        let (off_mean, off_max) = err_of(&off_map);
        let (sus_mean, sus_max) = err_of(&sus_map);
        eprintln!(
            "rendered 28f: rules off map {} (comb {off_comb}, joins {off_comb_joins:?}) max pose err {off_err:.3} mm, sticker position err mean {off_mean:.3} max {off_max:.3} mm | suspect map {} max pose err {sus_err:.3} mm, sticker err mean {sus_mean:.3} max {sus_max:.3} mm | half joins frame {} (rules off {}) with {}/{} trusted/suspect sightings | real matches per frame off {off_real:?} sus {sus_real:?}",
            off_map.len(),
            sus_map.len(),
            sus_half.frame,
            off_half.frame,
            sus_half.trusted_sightings,
            sus_half.suspect_sightings
        );
        assert!(sus_err < 0.5, "suspect mode pose error {sus_err:.3} mm");
        assert!(sus_max < 1.0, "suspect mode sticker position error {sus_max:.3} mm (refinement at full weight)");
    }

    /// A frame's detection built by hand (no rendering): the world points seen from `truth`,
    /// each with its suspect flag. `estimate_detected` only needs `frame.ir` to exist; the
    /// fingerprint comes from the detection, so every frame gets its own.
    fn hand_detection(world: &[Vec3], truth: &Transform, index: u64, suspect: &[bool]) -> (SensorFrame, FrameDetection) {
        let inv = truth.inverse();
        let markers: Vec<Marker3D> = world
            .iter()
            .zip(suspect.iter())
            .map(|(p, &s)| {
                let sp = inv.transform_point3(*p);
                Marker3D {
                    position: sp,
                    left: glam::Vec2::new(sp.x, sp.z),
                    right: glam::Vec2::new(sp.x, sp.z),
                    epipolar_error: 0.0,
                    diameter_mm: 3.0,
                    suspect: s,
                }
            })
            .collect();
        let mut f = SensorFrame::new(index, index * 33);
        f.ir = Some(IrImages { left: blank(640, 512, 20), right: Some(blank(640, 512, 20)), rectified: true, rig: Some(rig()) });
        let n = markers.len();
        let detection = FrameDetection {
            markers,
            dots: Vec::new(),
            marker_dots: vec![None; n],
            detected_left: n,
            detected_right: n,
            image_size: (640, 512),
            right_cx_offset: OFFSET,
            fingerprint: index.wrapping_mul(0x9e37_79b9) ^ 0x5bd1_e995,
        };
        (f, detection)
    }

    /// Six trusted base markers, well apart, at a fixed depth: the first map and the pose fit.
    fn hand_base() -> Vec<Vec3> {
        (0..6).map(|k| Vec3::new(60.0 * k as f32, 300.0, if k % 2 == 0 { 40.0 } else { -40.0 })).collect()
    }

    #[test]
    fn the_first_map_takes_trusted_markers_permanent_and_suspects_provisional() {
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let base = hand_base();

        // Four trusted of six: enough for a fixed pose. The two suspects join as provisional
        // entries (the margin over fixed_min_inliers) — not permanent ones, and not left out
        // (the old rule cut the map to exactly the four trusted markers, H1).
        let mut tracker = MarkerTracker::new(cfg);
        let (f, d) = hand_detection(&base, &Transform::default(), 0, &[false, true, false, true, false, false]);
        let hint = tracker.estimate_detected(&f, d, &Transform::default());
        assert_eq!(hint.map(|h| h.kind), Some(HintKind::Fixed), "{:?}", tracker.report());
        assert_eq!(tracker.report().inliers, 6);
        let map = tracker.map();
        let map = map.lock().unwrap();
        assert_eq!(map.len(), 6, "4 trusted + 2 provisional suspects: {:?}", map.markers);
        for m in &map.markers {
            assert!(base.iter().any(|p| p.distance(m.pos()) < 1e-3), "map marker {:?} is one of the six", m.pos());
        }
        drop(map);
        let founded = tracker.founded_markers();
        assert_eq!(founded.len(), 6);
        let permanent: Vec<_> = founded.iter().filter(|f| !f.provisional).collect();
        let provisional: Vec<_> = founded.iter().filter(|f| f.provisional).collect();
        assert_eq!((permanent.len(), provisional.len()), (4, 2), "{founded:?}");
        assert!(permanent.iter().all(|f| f.trusted_sightings == 1 && f.suspect_sightings == 0), "{founded:?}");
        assert!(provisional.iter().all(|f| f.trusted_sightings == 0 && f.suspect_sightings == 1), "{founded:?}");
        for f in provisional {
            assert!(
                base[1].distance(f.position) < 1e-3 || base[3].distance(f.position) < 1e-3,
                "the provisional entries are the suspect markers: {:?}",
                f.position
            );
        }
    }

    #[test]
    fn a_suspect_sighting_neither_founds_nor_confirms_a_new_map_marker() {
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), record_observations: true, ..Default::default() };
        let base = hand_base();
        let half = Vec3::new(150.0, 300.0, 130.0);
        let always = Vec3::new(260.0, 300.0, 130.0);
        let gap = Vec3::new(-100.0, 300.0, 130.0);
        let frames = 21u64;

        // One run over the sequence. `suspect_mode` false gives every sighting the rules off
        // (nothing flagged); true flags them as described. The gap candidate's suspect sightings
        // sit 4 mm off its true place (a wrong pairing), to show they are not averaged in.
        let run = |suspect_mode: bool| {
            let mut tracker = MarkerTracker::new(cfg.clone());
            let mut last = Transform::default();
            let mut kinds = Vec::new();
            for i in 0..frames {
                let truth = pose(0.0, 0.0, 0.0, Vec3::new(2.0 * i as f32, 0.0, 0.0));
                let mut world = base.clone();
                let mut flags = vec![false; base.len()];
                if i >= 1 {
                    world.push(half);
                    flags.push(suspect_mode && i % 2 == 1);
                    world.push(always);
                    flags.push(suspect_mode);
                    world.push(gap);
                    flags.push(suspect_mode && !(i == 1 || i >= 13));
                }
                // The gap candidate's suspect sightings are 4 mm off (wrong pairings).
                let mut positions: Vec<Vec3> = world.clone();
                if suspect_mode && i >= 2 && i <= 12 {
                    *positions.last_mut().unwrap() += Vec3::new(4.0, 0.0, 0.0);
                }
                let (f, d) = hand_detection(&positions, &truth, i, &flags);
                let hint = tracker.estimate_detected(&f, d, &last);
                kinds.push(hint.map(|h| h.kind));
                if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                    last = h.pose;
                }
            }
            (tracker, kinds)
        };

        let (suspect_tracker, suspect_kinds) = run(true);
        let (off_tracker, off_kinds) = run(false);
        assert!(suspect_kinds.iter().all(|k| *k == Some(HintKind::Fixed)), "suspect mode tracks every frame: {suspect_kinds:?}");
        assert!(off_kinds.iter().all(|k| *k == Some(HintKind::Fixed)), "rules off tracks every frame: {off_kinds:?}");

        let near = |tracker: &MarkerTracker, p: Vec3| tracker.founded_markers().iter().find(|f| f.position.distance(p) < 3.0).copied();
        let map_has = |tracker: &MarkerTracker, p: Vec3| tracker.map().lock().unwrap().markers.iter().any(|m| m.pos().distance(p) < 3.0);

        // Rules off: all three candidates join after `new_marker_sightings` sightings (frame 5,
        // the 6th frame seen).
        let need = cfg.new_marker_sightings;
        for (name, p) in [("half", half), ("always", always), ("gap", gap)] {
            let f = near(&off_tracker, p).unwrap_or_else(|| panic!("rules off: {name} joined the map"));
            assert_eq!(f.trusted_sightings, need, "rules off: {name} {f:?}");
            assert_eq!(f.suspect_sightings, 0);
            assert_eq!(f.frame, 1 + need as u64, "rules off: {name} joins on the {need}th sighting: {f:?}");
        }

        // Suspect mode (review 2026-12-22, M4): `half` (suspect on odd frames) still joins on
        // its trusted sightings, one every two frames -> twice as late; `always` (suspect every
        // frame) never joins; `gap` loses its newcomer during the 11-frame suspect stretch (the
        // suspect sightings no longer keep it alive past the trusted gap) and rejoins on its
        // later trusted sightings, with none of the suspect sightings averaged in.
        let f_half = near(&suspect_tracker, half).expect("suspect in half of its frames still joins");
        assert_eq!(f_half.trusted_sightings, need);
        assert_eq!(f_half.suspect_sightings, 4, "the odd frames 3-9 landed on the newcomer (frame 1 had none yet): {f_half:?}");
        let off_half = near(&off_tracker, half).unwrap();
        assert_eq!(f_half.frame, off_half.frame + need as u64, "joins twice as late as with the rules off: {f_half:?} vs {off_half:?}");

        assert!(!map_has(&suspect_tracker, always), "suspect in every frame never founds a map marker");
        assert!(near(&suspect_tracker, always).is_none(), "no founded entry for it: {:?}", suspect_tracker.founded_markers());

        let f_gap = near(&suspect_tracker, gap).expect("the gap candidate joins on its trusted sightings");
        assert_eq!(f_gap.trusted_sightings, need);
        assert_eq!(f_gap.suspect_sightings, 0, "the rejoined newcomer saw trusted sightings only: {f_gap:?}");
        assert_eq!(f_gap.frame, 18, "newcomer from frame 1 expired in the stretch, re-created at 13, joins at 17: {f_gap:?}");
        assert!(f_gap.position.distance(gap) < 1.0, "suspect sightings are not averaged into the position: {:?} vs {gap:?}", f_gap.position);
        assert!(map_has(&suspect_tracker, gap));

        // Review 2026-12-22, M3: only trusted sightings are recorded (seen_in is trusted-only).
        // The gap candidate appears in its trusted frames (1, then 13 on) and never in the
        // suspect stretch 2..=12; the half candidate in its trusted frames and from its join
        // on, never in the odd pre-join frames.
        let obs = suspect_tracker.observations();
        let obs = obs.lock().unwrap();
        let gap_id = suspect_tracker.map().lock().unwrap().markers.iter().find(|m| m.pos().distance(gap) < 3.0).map(|m| m.id);
        let half_id = suspect_tracker.map().lock().unwrap().markers.iter().find(|m| m.pos().distance(half) < 3.0).map(|m| m.id);
        let frames_with = |id: u32| -> Vec<u64> {
            obs.iter().filter(|o| o.markers.iter().any(|(mid, ..)| *mid == id)).map(|o| o.frame_index).collect()
        };
        let gap_id = gap_id.unwrap_or_else(|| panic!("gap is in the map"));
        let half_id = half_id.unwrap_or_else(|| panic!("half is in the map"));
        let gap_frames = frames_with(gap_id);
        assert!(!gap_frames.iter().any(|fi| (1..=12).contains(fi)), "no pre-join frame records the gap candidate (its first newcomer expired in the stretch): {gap_frames:?}");
        assert_eq!(gap_frames, (13..=20).collect::<Vec<u64>>(), "the rejoined newcomer's trusted frames, the join and the matched frames: {gap_frames:?}");
        let half_frames = frames_with(half_id);
        assert!(!half_frames.iter().any(|fi| [1u64, 3, 5, 7, 9].contains(fi)), "no odd pre-join frame records the half candidate: {half_frames:?}");
        assert_eq!(half_frames.len(), 15, "trusted frames 2,4,6,8 and 10..=20: {half_frames:?}");
        eprintln!(
            "suspect mode: half joins frame {} (rules off {}), gap joins frame {} after its newcomer expired in the suspect stretch, always never joins",
            f_half.frame,
            off_half.frame,
            f_gap.frame
        );
    }

    /// Cost of the two-set search on large maps (`TwoSetLimits`).
    /// `cargo test --release -p scancraft-markers two_set_search_cost -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn two_set_search_cost() {
        use std::time::Instant;
        let cfg = MarkerTrackerConfig::default();
        for limits in [TwoSetLimits::TURNTABLE, TwoSetLimits::HINT] {
            for &(n_map, n_src) in &[(60usize, 6usize), (120, 12), (120, 20), (299, 6), (299, 10), (299, 20)] {
                let world: Vec<Vec3> = constellation(5, n_map).into_iter().map(|p| Vec3::new(p.x * 4.0, p.y, p.z * 4.0)).collect();
                // The fit used one map marker; the other markers of the frame are new dots with no
                // partner (no early exit).
                let m = RigidMatch { transform: Transform::default(), pairs: vec![(0, 0)], rms_mm: 0.1 };
                let mut positions = vec![world[0]];
                positions.extend(constellation(77, n_src).into_iter().map(|p| p + Vec3::new(900.0, 0.0, 0.0)));
                let t0 = Instant::now();
                for _ in 0..5 {
                    let _ = second_set(&positions, &world, &m, &cfg, limits);
                }
                eprintln!("{limits:?}: map {n_map}, {n_src} unmatched: {:.2} ms", t0.elapsed().as_secs_f64() * 200.0);
            }
        }
    }

    /// Review 2026-12-22, H1: the first map must not be cut to exactly `fixed_min_inliers`
    /// trusted markers, or losing one or two of them loses the pass. Four trusted + four
    /// suspect stickers in frame 0, one trusted hidden from frame 2: the suspects carry the
    /// pose as provisional entries until trusted sightings confirm them.
    #[test]
    fn the_first_map_keeps_spare_markers_so_losing_trusted_ones_does_not_lose_the_pass() {
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        // 8 stickers: indices 0-3 trusted, 4-7 suspect in frame 0.
        let world: Vec<Vec3> = (0..8).map(|k| Vec3::new(40.0 * k as f32, 300.0, if k % 2 == 0 { 40.0 } else { -40.0 })).collect();
        let run = |flag_always: bool| {
            let mut tracker = MarkerTracker::new(cfg.clone());
            let mut last = Transform::default();
            let (mut fixed, mut first_map_len) = (0usize, 0usize);
            for i in 0..40u64 {
                let truth = pose(0.0, 0.0, 0.0, Vec3::new(2.0 * i as f32, 0.0, 0.0));
                let mut pts = Vec::new();
                let mut flags = Vec::new();
                for (k, p) in world.iter().enumerate() {
                    if k == 0 && i >= 2 {
                        continue; // one trusted sticker hidden from frame 2
                    }
                    pts.push(*p);
                    // Stickers 4-7 are suspect in frame 0 and on even frames (trusted on odd
                    // ones), or in every frame when `flag_always`.
                    flags.push(k >= 4 && (flag_always || i % 2 == 0));
                }
                let (f, d) = hand_detection(&pts, &truth, i, &flags);
                let hint = tracker.estimate_detected(&f, d, &last);
                if i == 0 {
                    first_map_len = tracker.map().lock().unwrap().len();
                }
                if let Some(h) = &hint {
                    last = h.pose;
                    if h.kind == HintKind::Fixed {
                        fixed += 1;
                    }
                }
            }
            (first_map_len, fixed)
        };
        // Flagged every other frame: trusted sightings confirm the provisional entries.
        let (len0, fixed) = run(false);
        assert_eq!(len0, 6, "frame 0: 4 trusted + 2 suspect provisional entries (a margin over fixed_min_inliers)");
        assert_eq!(fixed, 40, "every frame keeps a fixed pose with a trusted sticker hidden");
        // Flagged in every frame: never confirmed, but provisional while few map markers are in view.
        let (len0, fixed) = run(true);
        assert_eq!(len0, 6);
        assert!(fixed >= 30, "always-suspect stickers still carry the pose provisionally: {fixed}/40 fixed frames");
    }

    /// Review 2026-12-22, M1: with fewer trusted markers than a fixed pose needs, the first map
    /// waits for a better frame instead of founding every suspect for good.
    #[test]
    fn the_first_map_waits_for_trusted_markers_instead_of_founding_suspects() {
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let trusted: Vec<Vec3> = (0..8).map(|k| Vec3::new(40.0 * k as f32, 300.0, if k % 2 == 0 { 40.0 } else { -40.0 })).collect();
        let suspects: Vec<Vec3> = (0..5).map(|k| Vec3::new(20.0 + 40.0 * k as f32, 320.0, 100.0)).collect();

        // Frame 0: 3 trusted + 5 suspects. It must wait, not found the map on the suspects.
        let mut tracker = MarkerTracker::new(cfg);
        let last = Transform::default();
        let mut pts = trusted[..3].to_vec();
        pts.extend(suspects.iter().copied());
        let flags: Vec<bool> = vec![false, false, false, true, true, true, true, true];
        let (f, d) = hand_detection(&pts, &Transform::default(), 0, &flags);
        let hint = tracker.estimate_detected(&f, d, &last);
        assert_eq!(hint.map(|h| h.kind), None, "frame 0 with only 3 trusted markers waits for a better frame");
        assert_eq!(tracker.map().lock().unwrap().len(), 0, "no map is founded on the suspects");

        // Frame 1: 8 trusted -> the map is built from them, with no suspect entry.
        let (f, d) = hand_detection(&trusted, &Transform::default(), 1, &vec![false; 8]);
        let hint = tracker.estimate_detected(&f, d, &last);
        assert_eq!(hint.map(|h| h.kind), Some(HintKind::Fixed));
        let map = tracker.map();
        let map = map.lock().unwrap();
        assert_eq!(map.len(), 8, "the map comes from the trusted frame: {:?}", map.markers);
        for m in &map.markers {
            assert!(suspects.iter().all(|p| p.distance(m.pos()) > 3.0), "no suspect founded the map: {:?}", m.pos());
        }
    }

    /// Review 2026-12-22, M1, wait expiry: when no frame brings enough trusted markers, the
    /// first map takes the trusted ones plus only as many suspects as the margin needs, as
    /// provisional entries (dropped unless trusted sightings confirm them).
    #[test]
    fn the_first_map_wait_expires_into_trusted_plus_provisional_suspects() {
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let mut tracker = MarkerTracker::new(cfg);
        let base: Vec<Vec3> = (0..3).map(|k| Vec3::new(60.0 * k as f32, 300.0, 40.0)).collect();
        let suspects: Vec<Vec3> = (0..5).map(|k| Vec3::new(20.0 + 40.0 * k as f32, 320.0, 100.0)).collect();
        let mut hints = Vec::new();
        for i in 0..20u64 {
            let truth = pose(0.0, 0.0, 0.0, Vec3::new(2.0 * i as f32, 0.0, 0.0));
            let mut pts = base.clone();
            pts.extend(suspects.iter().copied());
            let flags: Vec<bool> = vec![false, false, false, true, true, true, true, true];
            let (f, d) = hand_detection(&pts, &truth, i, &flags);
            // The slam tracker follows the scene geometry on its own, so `last_pose` tracks the
            // truth even while the marker tracker waits and returns no hint (a hand-built run
            // has no geometry; feeding the hint-driven pose instead would freeze it and shift
            // the whole map by the motion of the wait).
            let hint = tracker.estimate_detected(&f, d, &truth);
            hints.push(hint.map(|h| h.kind));
        }
        assert!(hints[..FIRST_FRAME_WAIT as usize].iter().all(|h| h.is_none()), "waits up to FIRST_FRAME_WAIT frames for trusted markers: {hints:?}");
        let map = tracker.map();
        let map = map.lock().unwrap();
        assert_eq!(map.len(), 6, "3 trusted + 3 provisional suspects (the margin over fixed_min_inliers): {:?}", map.markers);
        assert!(base.iter().all(|p| map.markers.iter().any(|m| m.pos().distance(*p) < 3.0)), "the trusted markers are in: {:?}", map.markers);
        let suspect_entries = map.markers.iter().filter(|m| suspects.iter().any(|p| p.distance(m.pos()) < 3.0)).count();
        assert_eq!(suspect_entries, 3, "only as many suspects as the margin needs: {:?}", map.markers);
    }

    /// Review 2026-12-22, M4: suspect sightings must not keep a newcomer alive past the
    /// trusted-sighting gap. A piece trusted one frame in twelve never joins (reject mode
    /// never adds it either).
    #[test]
    fn suspect_sightings_do_not_keep_a_newcomer_alive_past_the_trusted_gap() {
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        let base = hand_base();
        let piece = Vec3::new(150.0, 300.0, 130.0);
        let mut tracker = MarkerTracker::new(cfg);
        let mut last = Transform::default();
        for i in 0..60u64 {
            let truth = pose(0.0, 0.0, 0.0, Vec3::new(2.0 * i as f32, 0.0, 0.0));
            let mut pts = base.clone();
            pts.push(piece);
            // Trusted on frames 1, 13, 25, 37, 49; suspect in every other frame (frame 0 too).
            let trusted_sighting = i >= 1 && (i - 1) % 12 == 0;
            let mut flags = vec![false; base.len()];
            flags.push(!trusted_sighting);
            let (f, d) = hand_detection(&pts, &truth, i, &flags);
            let hint = tracker.estimate_detected(&f, d, &last);
            if let Some(h) = &hint {
                last = h.pose;
            }
        }
        let map = tracker.map();
        let map = map.lock().unwrap();
        assert!(!map.markers.iter().any(|m| m.pos().distance(piece) < 3.0), "a piece trusted 1 frame in 12 never joins: {:?}", map.markers);
        assert!(!tracker.founded_markers().iter().any(|f| f.position.distance(piece) < 3.0), "no founded entry: {:?}", tracker.founded_markers());
    }

    /// Review 2026-12-22, M5: with few markers in view and a moving scanner, late joins must
    /// not cost fixed frames. A long strip of real stickers, the scanner moving along it at
    /// 5 mm/frame, each sticker suspect at random in 75 % of its frames: suspect mode loses
    /// only a small fraction of frames (rules off: none).
    #[test]
    fn a_moving_scanner_with_mostly_suspect_stickers_keeps_its_fixed_poses() {
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() };
        // A long strip of stickers along +X (about 25 mm apart, irregular so no shifted or
        // flipped copy of the layout matches itself); the scanner travels along it.
        let mut layout = crate::detect::tests::Lcg(11);
        let strip: Vec<Vec3> = (0..60)
            .map(|k| {
                Vec3::new(
                    25.0 * k as f32 + layout.next_f32() * 9.0,
                    300.0 + layout.next_f32() * 7.0,
                    (if k % 2 == 0 { 30.0 } else { -30.0 }) + layout.next_f32() * 9.0,
                )
            })
            .collect();
        let run = |suspect_share: f32| {
            let mut tracker = MarkerTracker::new(cfg.clone());
            let mut last = Transform::default();
            let mut rng = crate::detect::tests::Lcg(7);
            let (mut lost, frames) = (0usize, 240u64);
            for i in 0..frames {
                let x = 200.0 + 5.0 * i as f32;
                let truth = pose(0.0, 0.0, 0.0, Vec3::new(x, 0.0, 0.0));
                let mut pts = Vec::new();
                let mut flags = Vec::new();
                for p in &strip {
                    if (p.x - x).abs() > 75.0 {
                        continue; // in view
                    }
                    pts.push(*p);
                    // Frame 0 stays trusted so the first map starts (M1 is tested separately).
                    flags.push(i > 0 && suspect_share > 0.0 && rng.next_f32() < suspect_share);
                }
                let (f, d) = hand_detection(&pts, &truth, i, &flags);
                let hint = tracker.estimate_detected(&f, d, &last);
                match &hint {
                    Some(h) => {
                        last = h.pose;
                        if h.kind != HintKind::Fixed {
                            lost += 1;
                        }
                    }
                    None => lost += 1,
                }
            }
            (lost, frames, tracker)
        };
        let (lost_off, _, _) = run(0.0);
        assert_eq!(lost_off, 0, "rules off loses no frame");
        let (lost_sus, frames, tracker) = run(0.75);
        eprintln!(
            "moving strip: rules off {lost_off}/{frames} frames without a fixed pose, 75% suspect {lost_sus}/{frames}, map {} entries",
            tracker.map().lock().unwrap().len()
        );
        assert!(lost_sus * 20 <= frames as usize, "75% suspect loses at most 5% of the frames: {lost_sus}/{frames}");
    }

    /// Review 2026-12-22, M3: suspect sightings of a newcomer must not be written into the
    /// recorded observations (back-filled at full weight, they moved Global Marker entries in
    /// refinement). Only trusted sightings are recorded; matched suspect sightings carry their
    /// flag instead.
    #[test]
    fn suspect_sightings_are_not_backfilled_into_the_recorded_observations() {
        let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), record_observations: true, ..Default::default() };
        let base = hand_base();
        let piece = Vec3::new(150.0, 300.0, 130.0);
        let mut tracker = MarkerTracker::new(cfg);
        let mut last = Transform::default();
        for i in 0..50u64 {
            let truth = pose(0.0, 0.0, 0.0, Vec3::new(2.0 * i as f32, 0.0, 0.0));
            let mut pts = base.clone();
            let mut flags = vec![false; base.len()];
            // Frame 0 and frames 1-30: suspect (1-30 at +2 mm, a wrong pairing). Frames 31-45:
            // trusted on the spot. Frames 46-49: suspect on the spot (matched once mapped).
            let (pos, suspect) = match i {
                1..=30 => (piece + Vec3::new(2.0, 0.0, 0.0), true),
                46..=49 => (piece, true),
                _ => (piece, i == 0),
            };
            pts.push(pos);
            flags.push(suspect);
            let (f, d) = hand_detection(&pts, &truth, i, &flags);
            let hint = tracker.estimate_detected(&f, d, &last);
            if let Some(h) = &hint {
                last = h.pose;
            }
        }
        let map = tracker.map();
        let piece_id = map.lock().unwrap().markers.iter().find(|m| m.pos().distance(piece) < 3.0).map(|m| m.id);
        let piece_id = piece_id.expect("the piece joins on its trusted sightings");
        let obs = tracker.observations();
        let obs = obs.lock().unwrap();
        let recorded: Vec<u64> = obs.iter().filter(|o| o.markers.iter().any(|(id, ..)| *id == piece_id)).map(|o| o.frame_index).collect();
        // Trusted sightings: frames 31-45 (15). The 30 suspect sightings at +2 mm (frames 1-30)
        // and the suspect frame 0 are not back-filled; the matched suspect frames 46-49 are
        // recorded with their flag (checked in the flag-carrying form of this test).
        assert_eq!(recorded.len(), 15 + 4, "only trusted sightings plus matched ones are recorded: {recorded:?}");
        assert!(recorded.iter().all(|fi| *fi >= 31), "no suspect sighting is back-filled: {recorded:?}");
    }
}
