//! Blue laser line geometry for the POP 4 Cross Lines / Single Line modes: sub-pixel line
//! centres in both IR images (Steger), linking into chains, left/right pairing disambiguated by
//! the laser light planes, stereo triangulation, normals from neighbouring lines.
//! See `docs/protocol/laser.md`.
//!
//! Output is in the scanner frame (+X right, +Y forward, +Z up), mm, like
//! `DepthMap::to_point_cloud`.

pub mod check;
pub mod chains;
pub mod metro;
pub mod normals;
pub mod pairings;
pub mod planes;
pub mod reference;
pub mod steger;
pub mod stereo;

use glam::Vec3;
use planes::{CalibrationParams, FrameCandidates, LaserPlaneSet};
use std::collections::BTreeMap;
use scancraft_core::{ColorRgba, Point3D, PointCloud, SensorFrame};
use std::path::PathBuf;
use stereo::Rectified;

/// Environment variable naming a JSON file with calibrated laser planes ([`LaserPlaneSet`]).
/// Loaded at start if it exists; written after online calibration if it does not. Without it the
/// planes are kept per scanner in the user's data directory ([`planes_cache_file`]).
pub const PLANES_ENV: &str = "SCANCRAFT_LASER_PLANES";

/// Environment variable choosing how a left line gets its right partner in Cross Lines:
/// `planes` (ScanCraft's calibrated light planes), `metro` (the factory model `metroExtra.bin`
/// only, the default when the scanner gives the model) or `metro+planes` (the model first,
/// calibrated planes that are not near a model plane for the lines the model does not explain).
/// Read when a [`LaserLineDepth`] is made; [`LaserParams::pairing`] can also be set directly.
pub const PAIRING_ENV: &str = "SCANCRAFT_LASER_PAIRING";

/// How a left line gets its right partner (Cross Lines; the single-line pattern always uses its
/// one light plane).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PairingMode {
    /// ScanCraft's calibrated light planes (used when the scanner gives no factory model).
    Planes,
    /// The scanner's own UV-to-UV model (`metroExtra.bin`): a candidate fits if its right samples
    /// land on the column the model predicts for one of the 15 lines. Lines the model does not
    /// explain are dropped. The default since 2026-12-09: on two real Cross Lines + Marker passes
    /// (replayed with the per-surfel view-spread filter) it gave one consistent surface where the
    /// best calibrated plane set gave a second, shifted copy in part of the pass, with 3-21 % more
    /// points, and it needs no calibration from markers.
    #[default]
    Metro,
    /// The model first; a candidate no model line explains is tested against the calibrated planes
    /// that are not within [`METRO_PLANE_TOL_DEG`] / [`METRO_PLANE_TOL_MM`] of a model plane.
    MetroPlusPlanes,
}

impl PairingMode {
    /// Parses [`PAIRING_ENV`]'s value (`planes`, `metro`, `metro+planes`; case-insensitive).
    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().replace(' ', "").as_str() {
            "planes" | "plane" => Some(Self::Planes),
            "metro" => Some(Self::Metro),
            "metro+planes" | "metroplanes" | "metroplusplanes" => Some(Self::MetroPlusPlanes),
            _ => None,
        }
    }

    /// The mode named in [`PAIRING_ENV`], or the default ([`Metro`](Self::Metro) since
    /// 2026-12-09) when the variable is unset or names no mode.
    pub fn from_env() -> Self {
        std::env::var(PAIRING_ENV).ok().and_then(|v| Self::parse(&v)).unwrap_or_default()
    }
}

/// Largest median |predicted - detected| right column for a candidate to fit a model line, px.
/// The decode measured 0.35-0.61 px medians on Revo's calibration images (90 % of chains within
/// 1.26 px); the neighbouring line is ~25-80 px away over the working range, so there is ample
/// room. Generous on purpose: the model is extrapolated past the rows Revo checked, and a wrong
/// pairing misses by tens of pixels.
pub const METRO_TOLERANCE_PX: f32 = 1.5;

/// Share of a candidate's samples that must be within [`METRO_TOLERANCE_PX`] of a model line's
/// prediction (a ragged chain whose median passes can still be two lines' fragments).
pub const METRO_MIN_FRACTION: f32 = 0.75;

/// Smallest share of a candidate's points that must lie within the plane band for a *partial*
/// pairing. A line crossing a relief edge loses a stretch to a wrong right match; keeping the
/// in-plane part beats dropping the whole chain. A wrong pairing scatters points over several
/// millimetres of depth, so its share on one 0.6 mm band stays far below this.
pub const PARTIAL_PLANE_MIN_FRACTION: f32 = 0.35;

/// [`PARTIAL_PLANE_MIN_FRACTION`], or `SCANCRAFT_LASER_PARTIAL` (diagnostic; 0.85 = the old
/// whole-candidate rule).
fn partial_plane_min_fraction() -> f32 {
    static F: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *F.get_or_init(|| std::env::var("SCANCRAFT_LASER_PARTIAL").ok().and_then(|v| v.parse().ok()).unwrap_or(PARTIAL_PLANE_MIN_FRACTION))
}

/// A right chain split by a break of at most this many rows is joined to its continuation when
/// the continuation starts within [`RIGHT_JOIN_MAX_OFFSET_PX`] of the first part's direction and
/// the slopes agree within [`RIGHT_JOIN_MAX_SLOPE_DIFF`] (a relief edge cuts the line; without
/// this the left chain gets two partners and is dropped as ambiguous). A shadow at a 0.25 mm
/// step blanks ~6 rows (measured on the synthetic pair), and `Chain::u_at` used to bridge only
/// 3 rows, which is what ramped the depth across the edge.
pub const RIGHT_JOIN_MAX_GAP_ROWS: f32 = 8.0;
pub const RIGHT_JOIN_MAX_OFFSET_PX: f32 = 2.0;
pub const RIGHT_JOIN_MAX_SLOPE_DIFF: f32 = 0.2;

/// Fewest samples a model-line test needs.
pub const METRO_MIN_SAMPLES: usize = 8;

/// A chosen model pairing keeps its samples up to this multiple of [`METRO_TOLERANCE_PX`] (like
/// the plane path's `2 * plane_tolerance_mm` band, it drops samples whose right match is off).
pub const METRO_KEEP_FACTOR: f32 = 2.0;

/// A calibrated plane within this angle of a model plane (and [`METRO_PLANE_TOL_MM`]) is that
/// model line, and is not used again by [`PairingMode::MetroPlusPlanes`], degrees.
pub const METRO_PLANE_TOL_DEG: f32 = 1.0;

/// Offset difference within which a calibrated plane is a model plane, mm.
pub const METRO_PLANE_TOL_MM: f32 = 1.0;

/// Most planes per family a cross-line calibration may find. The POP 4 shows ~30 parallel lines
/// per family (`docs/protocol/laser.md`), about 15 of them in the working range; over 40 means
/// lines were split into duplicates (seen with over-bright frames).
pub const MAX_PLANES_PER_FAMILY: usize = 40;

/// Fewest planes per family a cross-line set needs to be used or kept (after
/// [`LaserPlaneSet::prune_to_fans`]). The set cached over USB on 2026-12-04 had 3 and 2: almost
/// every line then took a wrong partner and a wrong depth (2026-12-08, "random points").
pub const MIN_PLANES_PER_FAMILY: usize = 6;

/// Marker-verified line pairings per family collected before the cross-line planes are first
/// calibrated from markers (a marker scene gives ~1.5 per family and frame).
pub const MARKER_CALIBRATION_PAIRINGS: usize = 80;

/// The set is refined from all marker-verified pairings (kept between scans, [`pairings`]) every
/// [`MARKER_REFINE_STEP`] more per family, also in later passes, until each family has
/// [`MARKER_FINAL_PAIRINGS`]; that set is final and is only loaded from then on. A first set knows
/// only the lines that crossed markers often (2026-12-09: 9 + 8 planes from 181 + 272 pairings,
/// stored for good by the one refinement of that time; the scraper scan's 4 300 pairings gave
/// 23 + 25), and a line without its plane may take a wrong partner that fits another plane.
pub const MARKER_FINAL_PAIRINGS: usize = 800;
pub const MARKER_REFINE_STEP: usize = 100;

/// Share of the shown calibration progress the first attempt fills; lines needed after an attempt
/// whose set was refused fill the rest up to 99 % (the shown value never goes back).
const FIRST_ATTEMPT_SHARE: f32 = 0.9;

/// A marker centre within this share of the image width of a line sample counts as on the line
/// (10 px at 1280).
const MARKER_NEAR_FRACTION: f32 = 0.008;

/// Calibration from markers counts as stalled when, over this many frames with markers, a family
/// that still needs lines gained fewer than [`STALL_MIN_GAIN`] marker-verified pairings
/// ([`LaserLineDepth::lines_too_faint`]). Measured 2026-12-09 on a recording of Cross Lines over
/// a dark table with the General preset: 0 gained per family from frame 300 to 800, and the
/// calibration never finished in 3 900 frames, while the scraper (sprayed part, same settings)
/// gains ~1.5 per family and frame. Lines rarely reached a marker on that table (1 400
/// line/marker crossings in 3 900 frames, against 24 000 in 1 800 on the scraper): mostly too
/// faint, so the faint message applies.
const STALL_WINDOW_FRAMES: usize = 300;
const STALL_MIN_GAIN: usize = 5;

/// A pairing gives a marker's depth if it is within this distance there, mm (marker centres:
/// ~0.1-0.2 mm, laser samples ~0.1 mm).
const MARKER_DEPTH_TOL_MM: f32 = 1.0;

/// Runtime check of the planes against markers: after this many line/marker crossings, fewer
/// than [`MARKER_CHECK_MIN_RATE`] of them at the marker depth means the planes do not fit the
/// scanner (or the calibration went wrong): they are dropped and calibrated again from markers.
/// Good planes give ~85 % (wrong lines near a marker are rare but not impossible).
const MARKER_CHECK_WINDOW: usize = 150;
const MARKER_CHECK_MIN_RATE: f32 = 0.5;

/// Most marker-verified pairings kept per family while the first calibration keeps failing: the
/// older half is dropped beyond this (bounds memory and the cost of each attempt).
const MARKER_MAX_PAIRINGS: usize = 2 * MARKER_FINAL_PAIRINGS;

/// Stored pairings are written again after this many new ones (both families together), so a long
/// pass that ends between refinements keeps what it verified; the pass end writes whatever is left
/// ([`LaserLineDepth::finish`], at most [`PAIRINGS_SAVE_EVERY`] - 1 pairings).
const PAIRINGS_SAVE_EVERY: usize = 40;

/// How long [`LaserLineDepth::finish`] waits for a refinement still running on its worker thread
/// (a few seconds at most). If it is not done in time the set stays "not final" and the next pass
/// refines it again.
const FINISH_REFINEMENT_WAIT: std::time::Duration = std::time::Duration::from_secs(10);

/// Pairings per family the next refinement waits for: [`MARKER_REFINE_STEP`] more than the
/// smaller family has, never beyond [`MARKER_FINAL_PAIRINGS`] (a family stops taking pairings
/// there, so a higher need would never be met).
fn next_refinement(have: [usize; 2]) -> usize {
    (have[0].min(have[1]) + MARKER_REFINE_STEP).min(MARKER_FINAL_PAIRINGS)
}

/// Calibrates and prunes a cross-line set from marker-verified pairings (`counts` per family,
/// for the log).
fn calibrate_from_markers(verified: &[FrameCandidates], params: &CalibrationParams, counts: [usize; 2]) -> LaserPlaneSet {
    let started = std::time::Instant::now();
    let raw = LaserPlaneSet::calibrate_pairs(verified, params, 20_000, 2 * MAX_PLANES_PER_FAMILY);
    let set = raw.prune_to_fans(planes::FAN_MAX_OFFSET_MM, planes::FAN_MAX_TILT_DEG);
    log::info!(
        "laser planes calibrated from markers: {} + {} planes per family ({} before the fan check) from {} + {} pairings in {:.1} s",
        set.family_count(-1),
        set.family_count(1),
        raw.planes.len(),
        counts[0],
        counts[1],
        started.elapsed().as_secs_f32()
    );
    set
}

/// A marker seen in the current frame: centre in the rectified left image (px, rig resolution)
/// and depth (optical z = sensor +Y, mm). The marker tracker detects them after the laser lines
/// of the same frame were processed; [`LaserLineDepth::observe_markers`] takes them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MarkerHint {
    pub u: f32,
    pub v: f32,
    pub depth_mm: f32,
}

/// Marker-based calibration and checking of the cross-line planes.
#[derive(Default)]
struct MarkerCalibration {
    /// Marker hints arrived at least once: this is a marker pass, the planes are calibrated from
    /// marker-verified pairings instead of from all pairings.
    seen: bool,
    /// Lines of the last processed frame while calibrating (all pairings) ...
    last_frame: Option<(Vec<stereo::Candidate>, Vec<i8>, f32)>,
    /// ... or, with planes, the chosen pairings (rectified pixels, optical z per sample).
    last_chosen: Vec<(Vec<(f32, f32)>, Vec<f32>)>,
    last_width: f32,
    verified: Vec<FrameCandidates>,
    per_family: [usize; 2],
    /// Pairings per family needed before the next calibration attempt.
    next_attempt: usize,
    /// The planes in use are not final yet ([`MARKER_FINAL_PAIRINGS`]): marker frames keep adding
    /// verified pairings and the set is calibrated again every [`MARKER_REFINE_STEP`] per family.
    refine: bool,
    /// Calibration progress shown so far (never goes back, [`LaserLineDepth::marker_calibration_progress`]).
    shown: f32,
    /// A refinement running on a worker thread (live only), with the pairing counts it started from.
    job: Option<(std::thread::JoinHandle<LaserPlaneSet>, [usize; 2])>,
    checks: usize,
    matches: usize,
    /// Frames with markers while calibrating, and the pairings per family at the start of the
    /// current stall window ([`STALL_WINDOW_FRAMES`]).
    frames_observed: usize,
    window_start: [usize; 2],
    /// The last full window gained too few pairings.
    stalled: bool,
}

/// Most line pairings per frame (average over the calibration frames) a cross-line calibration is
/// attempted with; the Normal preset gives ~150, an over-exposed Dark preset ~550.
pub const MAX_CALIBRATION_CANDIDATES: usize = 300;

/// Where the laser planes of the scanner behind `rig` are kept between scans. The planes are
/// fixed device geometry, and calibrating them takes seconds to minutes, so it is done once per
/// scanner: `<data dir>/ScanCraft/laser_planes_<pattern>_<rig key>.json`, where the key is
/// derived from the rig's calibration (different scanners have different values).
pub fn planes_cache_file(pattern: Pattern, rig: &scancraft_core::StereoRig) -> Option<PathBuf> {
    let base = std::env::var_os("LOCALAPPDATA")
        .or_else(|| std::env::var_os("XDG_DATA_HOME"))
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/share")))?;
    let k = rig.intrinsics;
    let mut key = 0xcbf29ce484222325u64; // FNV-1a over the calibration values
    for v in [k.fx, k.fy, k.cx, k.cy, rig.baseline_mm, rig.width as f32, rig.height as f32] {
        for b in v.to_bits().to_le_bytes() {
            key = (key ^ b as u64).wrapping_mul(0x100000001b3);
        }
    }
    let name = match pattern {
        Pattern::Cross => "cross",
        Pattern::Single => "single",
    };
    Some(base.join("ScanCraft").join(format!("laser_planes_{name}_{key:016x}.json")))
}

#[derive(Debug, Clone, Copy)]
pub struct LaserParams {
    pub steger: steger::StegerParams,
    /// Working depth window, mm (Revo: zmin/zmax 200..350, bar 170..370 for the line modes).
    pub z_min: f32,
    pub z_max: f32,
    /// Samples closer than this are linked into one line (bridges rows Steger rejects on
    /// saturated line centres), px.
    pub link_px: f32,
    /// Shortest line stretch used, samples.
    pub min_chain: usize,
    /// A pairing must put this fraction of its points within `plane_tolerance_mm` of a plane.
    pub min_plane_fraction: f32,
    pub plane_tolerance_mm: f32,
    /// Neighbourhood radius for normals, mm (adjacent lines are ~8 mm apart at 250 mm).
    pub normal_radius_mm: f32,
    /// Frames collected before the planes are calibrated online.
    pub calibration_frames: usize,
    /// How a left line gets its right partner (cross lines). Set from [`PAIRING_ENV`] by the
    /// constructors unless a caller overrides it; a mode that needs the factory model falls back
    /// to [`PairingMode::Planes`] when no model was given ([`LaserLineDepth::set_metro`]).
    pub pairing: PairingMode,
}

impl Default for LaserParams {
    fn default() -> Self {
        Self {
            steger: steger::StegerParams::default(),
            z_min: 150.0,
            z_max: 450.0,
            link_px: 3.0,
            min_chain: 20,
            min_plane_fraction: 0.85,
            plane_tolerance_mm: 0.6,
            normal_radius_mm: 12.0,
            calibration_frames: 40,
            pairing: PairingMode::default(),
        }
    }
}

/// [`LaserParams::default`] with [`PAIRING_ENV`] applied (the constructors of
/// [`LaserLineDepth`] use this; the environment is read once per depth source).
fn params_from_env() -> LaserParams {
    let mut params = LaserParams::default();
    if let Ok(value) = std::env::var(PAIRING_ENV) {
        match PairingMode::parse(&value) {
            Some(mode) => params.pairing = mode,
            None => log::warn!("{PAIRING_ENV}={value:?} ignored (expected planes, metro or metro+planes)"),
        }
    }
    params
}

/// Per-frame statistics, for logging and the verification tools.
#[derive(Debug, Clone, Default)]
pub struct FrameStats {
    pub left_samples: usize,
    pub right_samples: usize,
    pub left_chains: usize,
    pub right_chains: usize,
    pub candidates: usize,
    pub matched_chains: usize,
    pub ambiguous_chains: usize,
    /// Candidates dropped because they fit two model lines (cross lines, metro modes).
    pub ambiguous_candidates: usize,
    /// Chosen pairings that only part of their points lie on their light plane with (a line
    /// crossing a relief edge, kept instead of dropping the whole chain).
    pub partial_chains: usize,
    /// Left chains that had two equally good partners on the same light plane (a split right
    /// line): the better half was kept.
    pub same_plane_alternatives: usize,
    /// Collinear right-chain stretches joined before pairing (a line split at a relief edge).
    pub right_chains_joined: usize,
    pub points: usize,
    /// Left chains with a positive / negative image slope (the two cross-line families).
    pub left_chains_by_family: [usize; 2],
    /// Left chains with at least one pairing (`candidates` counts the pairings).
    pub left_chains_paired: usize,
    /// Paired left chains none of whose pairings fits a calibrated plane (of the chain's family)
    /// closely enough: the "not matched to a plane" loss.
    pub no_plane_chains: usize,
    /// Left chains per family (as `left_chains_by_family`) matched to a plane.
    pub matched_by_family: [usize; 2],
    /// Matched chains per calibrated plane (index into the plane set).
    pub plane_hits: Vec<u32>,
    /// Chosen pairings the factory model (`metroExtra.bin`) made (cross lines, metro modes).
    pub metro_chains: usize,
    /// Chain pairs dropped by the pairing checks.
    pub rejects: stereo::CandidateRejects,
}

/// One frame's laser geometry.
#[derive(Debug, Clone, Default)]
pub struct LaserFrame {
    pub cloud: PointCloud,
    pub stats: FrameStats,
}

/// What [`MetroPairer::pair`] made of a frame's lines on a worker thread: the frame's points and
/// statistics, ready for [`LaserLineDepth::process_paired`].
pub struct PairedFrame {
    pub frame: LaserFrame,
    /// The rectified pair's baseline, mm (the sequential stage records it).
    pub baseline_mm: f32,
}

/// [`PairingMode::Metro`] for one frame without the depth source's state: pairing the lines with
/// the factory model, the points and their normals. The model pairs every line itself, so nothing
/// here depends on earlier frames (no plane calibration, no marker pairings); a frame pool can run
/// it ahead of the sequential stage ([`LaserLineDepth::metro_pairer`]). Pairing and point
/// building are the same functions the sequential stage uses, so the result is the same.
#[derive(Clone)]
pub struct MetroPairer {
    model: std::sync::Arc<metro::MetroModel>,
    params: LaserParams,
}

impl MetroPairer {
    /// Whether this frame is in the model's own 1280x1024 rectified frame (else the depth source
    /// pairs with its planes and the frame is not ours to pair).
    pub fn applies_to(&self, frame: &SensorFrame) -> bool {
        frame.ir.as_ref().is_some_and(|ir| ir.left.width as usize == metro::MODEL_WIDTH && ir.left.height as usize == metro::MODEL_HEIGHT)
    }

    /// Pairs `lines` (extracted from a frame [`applies_to`](Self::applies_to)).
    pub fn pair(&self, lines: FrameLines) -> PairedFrame {
        let FrameLines { left: lc, right: rc, candidates: cands, mut stats, geometry, .. } = lines;
        let families: Vec<i8> = cands.iter().map(|c| if lc[c.left].slope > 0.0 { 1 } else { -1 }).collect();
        let _s = scancraft_core::prof::span("laser.pairing");
        let pairing = pair_with(PairingMode::Metro, Some(&self.model), None, &[], &self.params, &lc, &rc, &cands, &families);
        drop(_s);
        pairing_stats(&mut stats, &pairing, &lc, &cands);
        let cloud = cloud_from_pairing(Some(&self.model), None, &self.params, &lc, &rc, &cands, &pairing, &geometry);
        stats.points = cloud.len();
        PairedFrame { frame: LaserFrame { cloud, stats }, baseline_mm: geometry.baseline_mm }
    }
}

/// Linked lines of one frame and their possible pairings.
pub struct FrameLines {
    pub left: Vec<chains::Chain>,
    pub right: Vec<chains::Chain>,
    pub candidates: Vec<stereo::Candidate>,
    pub geometry: Rectified,
    pub stats: FrameStats,
}

/// One left chain's chosen right partner in a frame, and what chose it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChosenPairing {
    /// Index into the frame's candidate list.
    pub candidate: usize,
    /// The factory model line (0..15) that matched, when the model chose this pairing.
    pub model_line: Option<usize>,
    /// Index into the laser-plane set, when a light plane chose this pairing.
    pub plane: Option<usize>,
    /// Only part of the candidate lies within the plane band (a line crossing a relief edge):
    /// keep just the in-plane part, not the wider 2x band a full fit uses.
    pub partial: bool,
}

/// What explains one candidate: a calibrated light plane or a factory-model line.
#[derive(Debug, Clone, Copy)]
enum Fit {
    Plane { plane: usize, frac: f32, rms: f32 },
    Model { line: usize, median_px: f32 },
}

impl Fit {
    fn frac(&self) -> f32 {
        match self {
            Self::Plane { frac, .. } => *frac,
            Self::Model { median_px, .. } => 1.0 - median_px / METRO_TOLERANCE_PX,
        }
    }
    fn rms(&self) -> f32 {
        match self {
            Self::Plane { rms, .. } => *rms,
            Self::Model { median_px, .. } => *median_px,
        }
    }
    fn plane(&self) -> Option<usize> {
        match self {
            Self::Plane { plane, .. } => Some(*plane),
            Self::Model { .. } => None,
        }
    }
}

/// The factory model's verdict on one candidate.
enum ModelFit {
    None,
    One { line: usize, median_px: f32 },
    Ambiguous,
}

/// Whether two planes are the same light line: normal within [`METRO_PLANE_TOL_DEG`] and offset
/// within [`METRO_PLANE_TOL_MM`] (offsets compared with the normals aligned).
fn planes_near(a: &planes::LaserPlane, b: &planes::LaserPlane) -> bool {
    let (na, nb) = (Vec3::from(a.normal), Vec3::from(b.normal));
    let dot = na.dot(nb);
    let angle = dot.abs().clamp(0.0, 1.0).acos().to_degrees();
    let b_offset = if dot < 0.0 { -b.offset } else { b.offset };
    angle <= METRO_PLANE_TOL_DEG && (a.offset - b_offset).abs() <= METRO_PLANE_TOL_MM
}

/// The pairing of one frame's candidate chains (`LaserLineDepth::pair_candidates`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FramePairing {
    /// One entry per left chain that got a partner.
    pub chosen: Vec<ChosenPairing>,
    /// Left chains with more than one accepted partner: dropped, as before.
    pub ambiguous_chains: usize,
    /// Candidates that fit more than one model line: dropped.
    pub ambiguous_candidates: usize,
    /// Left chains that had candidates but none fit a model line or a plane.
    pub unmatched_chains: usize,
    /// Chosen pairings made by the factory model.
    pub model_chains: usize,
    /// Chosen pairings that only part of their points lie on the plane with (a line crossing a
    /// relief edge; the off-plane stretch is dropped by the plane band, the chain is kept).
    pub partial_chains: usize,
    /// Left chains with two equally good partners on the same light plane (a split right line
    /// the joining did not catch): the better half was kept instead of dropping the chain.
    pub same_plane_alternatives: usize,
    /// Matched chains per plane (index into the plane set; empty without planes).
    pub plane_hits: Vec<u32>,
}

/// Which line pattern the frames show.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pattern {
    /// Two families of parallel lines in alternating frames (POP 4 `0x3001 7`).
    Cross,
    /// One line (POP 4 `0x3001 9`).
    Single,
}

/// Where the laser planes a [`LaserLineDepth`] started with came from: what a replay needs to
/// process the same frames the same way (the per-scanner cache can change or be missing on
/// another computer).
#[derive(Debug, Clone, PartialEq)]
pub enum PlanesOrigin {
    /// No frame processed yet.
    Unknown,
    /// Given when made ([`LaserLineDepth::with_planes`]).
    Given,
    /// Read from the file in [`PLANES_ENV`].
    Env(PathBuf),
    /// Read from the per-scanner cache ([`planes_cache_file`]) at the first frame.
    Cache(PathBuf),
    /// None at the start: calibrated online from the first frames.
    Online,
    /// The scanner's factory model (`metroExtra.bin`) decides the pairing (cross lines,
    /// [`PairingMode::Metro`]) or supplies the single line's plane; no planes were calibrated and
    /// none are read from or written to the cache.
    Model,
}

/// How far (mm) the single line's plane may pass from the middle of the stereo baseline: the
/// projector sits between the two cameras (POP 4: measured 0.3 mm from the middle).
pub const SINGLE_PLANE_MAX_OFFSET_MM: f32 = 25.0;

/// Whether a single-line plane passes near the projector, i.e. the baseline's middle point
/// (`baseline/2, 0, 0` in the left camera's rectified frame). A plane calibrated from wrong
/// pairings (markers, start-up frames) lies far to the side.
pub fn single_plane_plausible(set: &LaserPlaneSet, baseline_mm: f32) -> bool {
    set.planes.len() == 1 && set.planes[0].distance(Vec3::new(baseline_mm * 0.5, 0.0, 0.0)).abs() <= SINGLE_PLANE_MAX_OFFSET_MM
}

/// Whether a freshly calibrated cross-line plane set may be written to the per-scanner cache.
///
/// A set made from a still scene can consist of ghost planes (planes of a wrong left/right
/// pairing, which are self-consistent). It is judged on the frames it was made from against a
/// flat surface in view ([`reference::judge`]): `false` only when there is such a surface, found
/// **clearly** ([`reference::CLEAR_MARGIN`]), and the set pairs the chains on it wrongly
/// ([`reference::Agreement::is_wrong`]). With no verdict (too few frames, no flat surface, a
/// moving scanner, two about equally supported surfaces) the set is saved as it always was.
/// A set judged wrong is still used for the scan; it is only not saved.
pub fn should_save(set: &LaserPlaneSet, frames: &[FrameCandidates], params: &LaserParams) -> bool {
    match reference::judge(set, frames, params.plane_tolerance_mm, params.min_plane_fraction) {
        Some((_, a)) if a.is_wrong() => {
            log::warn!(
                "laser planes calibrated online pair {} of {} line stretches on the flat surface in view differently from a plane both line families lie on; using them for this scan but not saving them to the plane cache",
                a.contradict,
                a.contradict + a.agree
            );
            false
        }
        _ => true,
    }
}

/// Frames over which [`LaserLineDepth::lines_too_faint`] judges the line pairings.
pub const FAINT_WINDOW_FRAMES: usize = 60;
/// Median line pairings per frame below which the lines count as too faint to calibrate.
pub const FAINT_PAIRINGS: usize = 40;

/// Line pairings per frame of the newest calibration frames ([`LaserLineDepth::lines_too_faint`]).
#[derive(Debug, Clone, Default)]
struct FaintLines {
    recent: std::collections::VecDeque<usize>,
    warned: bool,
}

impl FaintLines {
    fn observe(&mut self, pairings: usize) {
        if self.recent.len() == FAINT_WINDOW_FRAMES {
            self.recent.pop_front();
        }
        self.recent.push_back(pairings);
        if !self.warned && self.too_faint() {
            self.warned = true;
            log::warn!(
                "laser planes: the laser lines are too faint to calibrate (median {} line pairings per frame over {FAINT_WINDOW_FRAMES} frames, at least {FAINT_PAIRINGS} needed); a dark surface needs the Dark preset",
                self.median()
            );
        }
    }

    fn median(&self) -> usize {
        let mut v: Vec<usize> = self.recent.iter().copied().collect();
        v.sort_unstable();
        v.get(v.len() / 2).copied().unwrap_or(0)
    }

    fn too_faint(&self) -> bool {
        self.recent.len() == FAINT_WINDOW_FRAMES && self.median() < FAINT_PAIRINGS
    }
}

/// Lines in both images of a frame, linked and rectified, plus all geometrically possible
/// pairings. Stateless: only `params` and `pattern` are read, so several frames can be extracted
/// on worker threads at once (`scancraft-pipeline`'s `FramePreparer`).
pub fn extract_lines(frame: &SensorFrame, params: &LaserParams, pattern: Pattern) -> Option<FrameLines> {
    extract_lines_with(frame, params, pattern, false)
}

/// [`extract_lines`], with the left and right images extracted on two threads. Worth it when
/// this is the only extraction thread; with several frames in flight the frame pool already
/// fills the cores, and the extra threads only fight over them.
pub fn extract_lines_split(frame: &SensorFrame, params: &LaserParams, pattern: Pattern) -> Option<FrameLines> {
    extract_lines_with(frame, params, pattern, true)
}

fn extract_lines_with(frame: &SensorFrame, params: &LaserParams, pattern: Pattern, split_sides: bool) -> Option<FrameLines> {
    let ir = frame.ir.as_ref()?;
    let right = ir.right.as_ref()?;
    let rig = ir.rig.as_ref()?;
    let (w, h) = (ir.left.width as usize, ir.left.height as usize);
    if ir.left.channels != 1 || right.channels != 1 || ir.left.data.len() != w * h || right.data.len() != w * h {
        return None;
    }
    let (cam_l, cam_r) = match (&rig.rectification, ir.rectified) {
        (Some(r), false) => (Some(&r.left), Some(&r.right)),
        (_, true) => (None, None),
        (None, false) => return None,
    };
    let p = params;
    let t0 = std::time::Instant::now();
    let _prep = scancraft_core::prof::span("prep.laser");
    let _s = scancraft_core::prof::span("prep.laser.steger");
    let (lp, rp) = if split_sides {
        std::thread::scope(|scope| {
            let r = scope.spawn(|| steger::extract(&right.data, w, h, &p.steger, 0));
            let l = steger::extract(&ir.left.data, w, h, &p.steger, 0);
            (l, r.join().expect("laser line extraction thread"))
        })
    } else {
        (steger::extract(&ir.left.data, w, h, &p.steger, 0), steger::extract(&right.data, w, h, &p.steger, 0))
    };
    let t1 = std::time::Instant::now();
    drop(_s);
    let _s = scancraft_core::prof::span("prep.laser.link");
    let lc = chains::link(&lp, w, h, cam_l, p.link_px, p.min_chain);
    let rc = chains::link(&rp, w, h, cam_r, p.link_px, p.min_chain);
    // A relief edge or a shadow breaks a line for a few rows; pair each left chain with the whole
    // right line, not with its halves (which the pairing would drop as two equal partners).
    // `SCANCRAFT_LASER_JOIN=0` (diagnostic) leaves split right chains apart.
    let (rc, right_chains_joined) = if std::env::var("SCANCRAFT_LASER_JOIN").is_ok_and(|v| v == "0") { (rc, 0) } else { chains::join_collinear(rc, RIGHT_JOIN_MAX_GAP_ROWS, RIGHT_JOIN_MAX_OFFSET_PX, RIGHT_JOIN_MAX_SLOPE_DIFF) };
    let t2 = std::time::Instant::now();
    drop(_s);
    let _s = scancraft_core::prof::span("prep.laser.candidates");
    let geo = Rectified::from_rig(rig);
    let (cands, rejects) = stereo::candidates_with_rejects(&lc, &rc, &geo, p.z_min, p.z_max, p.min_chain / 2, pattern == Pattern::Cross);
    let ms = |a: std::time::Instant, b: std::time::Instant| (b - a).as_secs_f64() * 1e3;
    log::debug!(
        "laser lines: {} + {} samples, {} + {} chains, {} candidates; extract {:.0} ms, link {:.0}, pair {:.0}",
        lp.len(),
        rp.len(),
        lc.len(),
        rc.len(),
        cands.len(),
        ms(t0, t1),
        ms(t1, t2),
        ms(t2, std::time::Instant::now())
    );
    let stats = FrameStats {
        left_samples: lp.len(),
        right_samples: rp.len(),
        left_chains: lc.len(),
        right_chains: rc.len(),
        candidates: cands.len(),
        right_chains_joined,
        left_chains_by_family: [lc.iter().filter(|c| c.slope > 0.0).count(), lc.iter().filter(|c| c.slope <= 0.0).count()],
        left_chains_paired: cands.iter().map(|c| c.left).collect::<std::collections::BTreeSet<_>>().len(),
        rejects,
        ..Default::default()
    };
    Some(FrameLines { left: lc, right: rc, candidates: cands, geometry: geo, stats })
}

/// Turns IR pairs with laser lines into sparse point clouds.
pub struct LaserLineDepth {
    pub params: LaserParams,
    /// How the planes are calibrated online (`planes.rs`).
    pub calibration: CalibrationParams,
    /// Check stored planes against a flat surface in view and warn if they disagree, and judge a
    /// fresh online calibration before it is written to the per-scanner cache ([`reference`],
    /// [`should_save`]). **Off by default**: on the one real Cross Lines recording (`usb-pop4-v1`)
    /// the flat surface cannot be told from its ghost pairings (the runner-up carries 98 to 99 %
    /// of the best plane's support in all three windows the live check uses, 96 % in the
    /// all-frames search), so the check has no
    /// verdict there; it is kept for scenes where it has one and for experiments. Turning it on
    /// never changes which planes are used or what geometry comes out: it can only log a warning
    /// and skip the cache write. See `docs/reports/2026-12-08-cross-lines-fixes.md`.
    pub validate_stored_planes: bool,
    /// Candidates of the first laser frames, kept while the stored planes are checked.
    validation: Vec<FrameCandidates>,
    /// Checks done (a check without a reference plane in view is repeated a few times).
    validation_attempts: u8,
    pattern: Pattern,
    planes: Option<LaserPlaneSet>,
    pending: Vec<FrameCandidates>,
    planes_file: Option<PathBuf>,
    /// Look the planes up in (and save calibrated ones to) the per-scanner cache.
    use_cache: bool,
    origin: PlanesOrigin,
    /// The planes at the first frame (`None`: calibrated online).
    start_planes: Option<LaserPlaneSet>,
    /// The stored single plane was checked against the scanner geometry.
    single_checked: bool,
    /// The stored planes were rejected: a good online calibration replaces the file.
    overwrite_cache: bool,
    /// The stored cross-line planes were checked ([`LaserPlaneSet::plausible_cross`]).
    cross_checked: bool,
    /// Stored planes only ([`Self::require_stored_planes`]): never calibrate from all pairings
    /// and never write the cache; without stored planes the frames give no line points.
    stored_only: bool,
    markers: MarkerCalibration,
    /// Stereo baseline of the last frame's rig, mm (0 before the first frame).
    baseline_mm: f32,
    /// [`PLANES_ENV`] named a file that existed at the start: the user's file is never rewritten.
    keep_env_file: bool,
    /// Line pairings of the newest frames while calibrating ([`Self::lines_too_faint`]).
    faint: FaintLines,
    /// The marker-verified pairings kept beside the per-scanner cache ([`pairings`]); `None` off
    /// the cache (replays, a file named in [`PLANES_ENV`]).
    pairings_file: Option<PathBuf>,
    /// Pairings may be kept: a live run on the per-scanner cache, no [`PLANES_ENV`] file.
    keep_pairings: bool,
    /// Pairings (both families) in the file as last written.
    pairings_saved: usize,
    /// The stored pairings were read (first frame).
    pairings_loaded: bool,
    /// The factory laser model `metroExtra.bin`, when the caller has it (a recording keeps it):
    /// used by [`PairingMode::Metro`] and [`PairingMode::MetroPlusPlanes`].
    metro: Option<metro::MetroModel>,
    /// [`metro::MetroModel::planes`] at the frame's rig (cached: the model planes are scanner
    /// geometry, the frame does not change them).
    metro_planes: Option<(Rectified, Vec<planes::LaserPlane>)>,
    /// Whether the frame's rectified images are the model's own 1280x1024 frame (checked at the
    /// first frame; `None` before it and for a directly-paired test frame).
    metro_rig_ok: Option<bool>,
    /// A mode that needs the model was chosen but no model is loaded (warned once).
    warned_no_model: bool,
}

impl Default for LaserLineDepth {
    fn default() -> Self {
        Self::new(Pattern::Cross)
    }
}

impl LaserLineDepth {
    /// Loads planes from [`PLANES_ENV`] (with `_single` appended to the file stem for the single
    /// line) if set and present; otherwise calibrates them online from the first frames.
    pub fn new(pattern: Pattern) -> Self {
        let from_env = std::env::var_os(PLANES_ENV).is_some();
        let planes_file = std::env::var_os(PLANES_ENV).map(PathBuf::from).map(|p| match pattern {
            Pattern::Cross => p,
            Pattern::Single => p.with_file_name(format!("{}_single.json", p.file_stem().and_then(|s| s.to_str()).unwrap_or("laser_planes"))),
        });
        let planes: Option<LaserPlaneSet> = planes_file.as_ref().and_then(|p| std::fs::read_to_string(p).ok()).and_then(|s| serde_json::from_str(&s).ok());
        let origin = match (&planes, &planes_file) {
            (Some(_), Some(f)) => PlanesOrigin::Env(f.clone()),
            _ => PlanesOrigin::Unknown,
        };
        let keep_env_file = planes_file.as_ref().is_some_and(|p| p.exists());
        Self { params: params_from_env(), calibration: CalibrationParams::default(), validate_stored_planes: false, validation: Vec::new(), validation_attempts: 0, pattern, start_planes: planes.clone(), planes, pending: Vec::new(), planes_file, use_cache: true, origin, single_checked: false, overwrite_cache: false, cross_checked: false, stored_only: false, markers: MarkerCalibration::default(), baseline_mm: 0.0, keep_env_file, faint: FaintLines::default(), keep_pairings: !from_env, pairings_file: None, pairings_saved: 0, pairings_loaded: false, metro: None, metro_planes: None, metro_rig_ok: None, warned_no_model: false }
    }

    pub fn with_planes(pattern: Pattern, planes: LaserPlaneSet) -> Self {
        Self { params: params_from_env(), calibration: CalibrationParams::default(), validate_stored_planes: false, validation: Vec::new(), validation_attempts: 0, pattern, start_planes: Some(planes.clone()), planes: Some(planes), pending: Vec::new(), planes_file: None, use_cache: false, origin: PlanesOrigin::Given, single_checked: false, overwrite_cache: false, cross_checked: false, stored_only: false, markers: MarkerCalibration::default(), baseline_mm: 0.0, keep_env_file: false, faint: FaintLines::default(), keep_pairings: false, pairings_file: None, pairings_saved: 0, pairings_loaded: false, metro: None, metro_planes: None, metro_rig_ok: None, warned_no_model: false }
    }

    /// Calibrates the planes online from the first frames and never reads or writes the
    /// per-scanner cache or [`PLANES_ENV`]: a replay of a session that calibrated online.
    pub fn without_cache(pattern: Pattern) -> Self {
        Self { params: params_from_env(), calibration: CalibrationParams::default(), validate_stored_planes: false, validation: Vec::new(), validation_attempts: 0, pattern, planes: None, pending: Vec::new(), planes_file: None, use_cache: false, origin: PlanesOrigin::Unknown, start_planes: None, single_checked: false, overwrite_cache: false, cross_checked: false, stored_only: false, markers: MarkerCalibration::default(), baseline_mm: 0.0, keep_env_file: false, faint: FaintLines::default(), keep_pairings: false, pairings_file: None, pairings_saved: 0, pairings_loaded: false, metro: None, metro_planes: None, metro_rig_ok: None, warned_no_model: false }
    }

    /// Where the planes this started with came from.
    pub fn origin(&self) -> &PlanesOrigin {
        &self.origin
    }

    /// The planes at the first frame (`None` before it, and when they were calibrated online).
    pub fn start_planes(&self) -> Option<&LaserPlaneSet> {
        self.start_planes.as_ref()
    }

    pub fn pattern(&self) -> Pattern {
        self.pattern
    }

    pub fn planes(&self) -> Option<&LaserPlaneSet> {
        self.planes.as_ref()
    }

    /// Gives the depth source the scanner's factory laser model (`metroExtra.bin`, parsed):
    /// [`PairingMode::Metro`] / [`PairingMode::MetroPlusPlanes`] use it; the default
    /// [`PairingMode::Planes`] ignores it.
    pub fn set_metro(&mut self, model: metro::MetroModel) {
        self.metro = Some(model);
        self.metro_planes = None;
        self.metro_rig_ok = None;
        self.warned_no_model = false;
    }

    /// The factory model in use, if one was given.
    pub fn metro(&self) -> Option<&metro::MetroModel> {
        self.metro.as_ref()
    }

    /// The pairing mode in effect: [`LaserParams::pairing`] for cross lines, [`PairingMode::Planes`]
    /// for the single line and for a metro mode without the factory model (the rig's resolution is
    /// checked at the first frame, [`metro_rig_ok`]).
    pub fn pairing_mode(&self) -> PairingMode {
        if self.pattern != Pattern::Cross || self.metro.is_none() || self.metro_rig_ok == Some(false) {
            PairingMode::Planes
        } else {
            self.params.pairing
        }
    }

    /// The model alone decides the pairing: no plane calibration (and no marker calibration of
    /// planes) is needed.
    fn metro_only(&self) -> bool {
        self.pairing_mode() == PairingMode::Metro
    }

    /// The factory model supplies the single line's light plane (its record is present and the
    /// rectified frame is the model's own): the single line then needs no calibration either.
    /// The calibrated plane stays the fallback when the record is missing.
    fn single_from_model(&self) -> bool {
        self.pattern == Pattern::Single
            && self.params.pairing != PairingMode::Planes
            && self.metro_rig_ok != Some(false)
            && self.metro.as_ref().is_some_and(|m| m.single_plane().is_some())
    }

    /// No planes yet: frames give no points until planes exist (calibrated online, from markers
    /// in a marker pass, or stored — a [`Self::require_stored_planes`] pass never calibrates on
    /// its own). False in [`PairingMode::Metro`] and for a single line whose plane the factory
    /// model supplies, which need no planes.
    pub fn calibrating(&self) -> bool {
        self.planes.is_none() && !self.metro_only() && !self.single_from_model()
    }

    /// Still calibrating, and the lines are too faint for it: over the last
    /// [`FAINT_WINDOW_FRAMES`] frames the median line pairings per frame stayed below
    /// [`FAINT_PAIRINGS`]. A calibration then never finishes (2026-12-09: Cross Lines with the
    /// General preset over a dark table, median 5 pairings per frame and 3 marker sightings with a
    /// line near them in 1 700 frames; the same settings on a sprayed part gave 749).
    /// Cross lines only.
    pub fn lines_too_faint(&self) -> bool {
        self.planes.is_none() && !self.metro_only() && !self.single_from_model() && !self.stored_only && self.pattern == Pattern::Cross && (self.faint.too_faint() || self.markers.stalled)
    }

    /// How far the calibration from markers is, 0..=1: lines that crossed a marker at its depth
    /// so far, of the number the next attempt needs, both families together (each counts up to
    /// its share; 1 when both have enough). Falls back after an attempt whose planes failed the
    /// checks (that attempt needs more lines). `None` without planes to calibrate from markers.
    /// The first attempt fills [`FIRST_ATTEMPT_SHARE`]; after an attempt whose set was refused (it
    /// then needs more lines) the rest up to 99 %, and the value never goes back (2026-12-09: it
    /// fell from over 90 % to about 80 % at every refused attempt).
    pub fn marker_calibration_progress(&self) -> Option<f32> {
        if self.planes.is_some() || !self.markers.seen || self.metro_only() || self.single_from_model() {
            return None;
        }
        Some(self.markers.shown)
    }

    /// The progress of the current attempt, before the never-back rule.
    fn raw_calibration_progress(&self) -> f32 {
        let need = self.markers.next_attempt.max(MARKER_CALIBRATION_PAIRINGS);
        let have: usize = self.markers.per_family.iter().map(|&n| n.min(need)).sum();
        let share = have as f32 / (2 * need) as f32;
        if self.markers.next_attempt == 0 {
            FIRST_ATTEMPT_SHARE * share
        } else {
            FIRST_ATTEMPT_SHARE + (0.99 - FIRST_ATTEMPT_SHARE) * share
        }
    }

    /// Reads the stored marker-verified pairings beside the per-scanner cache (first frame of a
    /// cross-line pass) and decides whether a stored set is still refined.
    fn load_pairings(&mut self) {
        self.pairings_loaded = true;
        if self.pattern != Pattern::Cross || !self.use_cache || !self.keep_pairings {
            return;
        }
        let Some(file) = self.planes_file.as_ref().filter(|p| p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("laser_planes_"))).map(|p| pairings::pairings_file(p)) else { return };
        let mut stored_complete = false;
        if self.overwrite_cache {
            // The stored set was refused: the pairings it came from are not used again (they
            // would give the same set); the next save replaces them.
            log::info!("laser planes: the stored pairings are not used (their set was refused)");
        } else if let Some((frames, complete)) = pairings::load(&file) {
            stored_complete = complete;
            let n = pairings::count(&frames);
            log::info!("laser planes: {} + {} marker-verified pairings loaded from {}", n[0], n[1], file.display());
            self.markers.verified = frames;
            self.markers.per_family = n;
            self.pairings_saved = n[0] + n[1];
        }
        self.pairings_file = Some(file);
        let have = self.markers.per_family;
        if self.planes.is_some() && !stored_complete {
            // A stored set that is not final yet is used at once and refined in marker passes
            // (at once when its pairings are all there but the set from them never came).
            self.markers.refine = true;
            self.markers.next_attempt = next_refinement(have);
            log::info!("laser planes: the stored set is refined while scanning over markers ({} + {} of {MARKER_FINAL_PAIRINGS} pairings per family)", have[0], have[1]);
        }
    }

    /// Writes the stored pairings (per-scanner cache only).
    /// Written on a worker thread (the file reaches ~1 MB); a failure is logged there.
    fn save_pairings(&mut self) {
        let Some(file) = &self.pairings_file else { return };
        pairings::save_in_background(file.clone(), &self.markers.verified, false);
        self.pairings_saved = self.markers.per_family.iter().sum();
    }

    /// Writes the planes in use and the pairings they came from to the per-scanner cache.
    fn save_planes_and_pairings(&mut self) {
        if let Some(set) = self.planes.clone() {
            self.overwrite_cache = true;
            self.save_to_cache(&set);
        }
        self.save_pairings();
    }

    /// Writes the stored pairings synchronously (the pass is ending; the process may too).
    fn save_pairings_now(&mut self) {
        let Some(file) = &self.pairings_file else { return };
        match pairings::save(file, &self.markers.verified, false) {
            Ok(()) => self.pairings_saved = self.markers.per_family.iter().sum(),
            Err(e) => log::warn!("laser planes: pairings not saved to {}: {e}", file.display()),
        }
    }

    /// Ends a pass: writes the marker-verified pairings collected since the last save, and waits
    /// (bounded, [`FINISH_REFINEMENT_WAIT`]) for a refinement still running on its worker thread,
    /// applying and storing its set. Without this a pass that ends before
    /// [`PAIRINGS_SAVE_EVERY`] more pairings were collected lost them (2026-12-09: the first of
    /// two 55 s passes). Nothing is written by a replay
    /// ([`with_planes`](Self::with_planes), [`without_cache`](Self::without_cache)) or a
    /// [`PLANES_ENV`] file: they never keep pairings.
    pub fn finish(&mut self) {
        if !self.keep_pairings {
            return;
        }
        if let Some((handle, counts)) = self.markers.job.take() {
            let started = std::time::Instant::now();
            while !handle.is_finished() && started.elapsed() < FINISH_REFINEMENT_WAIT {
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
            if handle.is_finished() {
                if let Ok(set) = handle.join() {
                    self.apply_refined(set, counts);
                }
            } else {
                // Dropping the handle detaches the thread. The stored set stays "not final" (it
                // is written with `complete: false`), so the next pass refines it again.
                log::info!("laser planes: the refinement still running when the pass ended was not applied; the stored set stays not final and is refined next pass");
            }
        }
        if self.markers.per_family.iter().sum::<usize>() > self.pairings_saved {
            self.save_pairings_now();
        }
        // Saves issued above (`apply_refined`, marking the set final) run on worker threads; a
        // quit right after the pass must not lose them.
        pairings::wait_for_writes();
    }

    /// Counts a frame with markers while calibrating; at the end of each stall window, whether a
    /// family that still needs lines gained too few.
    fn observe_calibration_frame(&mut self) {
        let m = &mut self.markers;
        m.frames_observed += 1;
        if m.frames_observed % STALL_WINDOW_FRAMES != 0 {
            return;
        }
        let need = m.next_attempt.max(MARKER_CALIBRATION_PAIRINGS);
        let gained = [m.per_family[0].saturating_sub(m.window_start[0]), m.per_family[1].saturating_sub(m.window_start[1])];
        m.stalled = (0..2).any(|f| m.per_family[f] < need && gained[f] < STALL_MIN_GAIN);
        if m.stalled {
            log::warn!("laser planes: calibration from markers stalled ({} + {} of {need} pairings per family, {} + {} in the last {STALL_WINDOW_FRAMES} frames with markers)", m.per_family[0], m.per_family[1], gained[0], gained[1]);
        }
        m.window_start = m.per_family;
    }

    /// Lines in both images, linked and rectified, plus all geometrically possible pairings.
    pub fn candidates(&self, frame: &SensorFrame) -> Option<FrameLines> {
        extract_lines(frame, &self.params, self.pattern)
    }

    /// Collects the candidates of the first laser frames and, with enough of them, looks for a
    /// flat surface both cross-line families lie on (a desk under a scanner that stands still).
    /// If there is one and the stored planes pair the lines on it wrongly, says so: they are not
    /// the planes of this scanner, and the points of the lines they match may be misplaced (on
    /// the USB recording the crossing check of the two families' lines gives a median depth
    /// difference of 14.6 mm over 40 crossings, `laser_cross_classify`). Only a warning; the
    /// planes stay in use. Off unless `validate_stored_planes` is set; the flat surface must be
    /// found clearly ([`reference::CLEAR_MARGIN`]), else there is no verdict and the check is
    /// repeated with the next frames, at most three times.
    fn check_stored_planes(&mut self, cands: &[stereo::Candidate], families: &[i8]) {
        if cands.len() >= 5 {
            self.validation.push(FrameCandidates { candidates: cands.to_vec(), families: families.to_vec() });
        }
        if self.validation.len() < self.params.calibration_frames {
            return;
        }
        self.validation_attempts += 1;
        let frames = std::mem::take(&mut self.validation);
        let tol = self.params.plane_tolerance_mm;
        let Some(planes) = self.planes.as_ref() else { return };
        let started = std::time::Instant::now();
        let verdict = reference::judge(planes, &frames, tol, self.params.min_plane_fraction);
        log::debug!("laser planes: stored-plane check took {:.0} ms (attempt {})", started.elapsed().as_secs_f64() * 1e3, self.validation_attempts);
        let Some((_, a)) = verdict else {
            log::debug!("laser planes: no clear flat surface in view to check the stored planes against (attempt {})", self.validation_attempts);
            return;
        };
        self.validation_attempts = 3; // answered
        if a.is_wrong() {
            // Only a Cache file is ours to delete; a file named in PLANES_ENV is the user's own.
            let hint = match &self.origin {
                PlanesOrigin::Cache(p) => format!("; if they are wrong, deleting the plane cache file {} makes the next scan calibrate again (an online calibration from a still scene is no better: see the report)", p.display()),
                _ => String::new(),
            };
            log::warn!(
                "laser planes: the stored planes pair {} of {} line stretches on the flat surface in view differently from a plane both line families lie on; they may not be this scanner's light planes and the points of the lines they match may be misplaced (check with the laser_cross_classify example, docs/reports/2026-12-07-cross-lines-coverage.md){hint}",
                a.contradict,
                a.contradict + a.agree,
            );
        } else {
            log::info!("laser planes: checked against a flat surface in view: {} line stretches right, {} wrong", a.agree, a.contradict);
        }
    }

    /// The right chain's column at every sample row of a candidate (`None` across a gap).
    fn observed_columns(cand: &stereo::Candidate, right: &chains::Chain) -> Vec<Option<f32>> {
        cand.pixels.iter().map(|&(_, v)| right.u_at(v, 3.0)).collect()
    }

    /// |predicted - detected| right column for every sample of a candidate against one model
    /// line; `INFINITY` where the right chain has no sample at that row.
    fn column_errors(block: &metro::MetroBlock, cand: &stereo::Candidate, observed: &[Option<f32>]) -> Vec<f32> {
        cand.pixels
            .iter()
            .zip(observed)
            .map(|(&(u, v), observed)| match observed {
                Some(u_right) => {
                    let predicted = block
                        .right_from_left_refined(u as f64, v as f64)
                        .unwrap_or_else(|| block.right_from_left(u as f64, v as f64)) as f32;
                    if predicted.is_finite() {
                        (predicted - u_right).abs()
                    } else {
                        f32::INFINITY
                    }
                }
                None => f32::INFINITY,
            })
            .collect()
    }

    /// Whether a candidate's right samples land on one of the 15 model lines of its direction:
    /// the line whose predicted columns have a small median error and enough samples within
    /// [`METRO_TOLERANCE_PX`]. `Ambiguous` when two lines fit (the candidate is dropped).
    fn model_fit(model: &metro::MetroModel, family: i8, cand: &stereo::Candidate, right: &chains::Chain) -> ModelFit {
        let Some(direction) = metro::MetroModel::direction_for_family(family) else {
            return ModelFit::None;
        };
        let observed = Self::observed_columns(cand, right);
        let mut fits: Vec<(usize, f32)> = Vec::new();
        for line in 0..metro::LINES_PER_DIRECTION {
            let Some(block) = model.line(direction, line) else { continue };
            let errors = Self::column_errors(block, cand, &observed);
            let mut finite: Vec<f32> = errors.iter().copied().filter(|e| e.is_finite()).collect();
            if finite.len() < METRO_MIN_SAMPLES {
                continue;
            }
            let within = finite.iter().filter(|&&e| e <= METRO_TOLERANCE_PX).count();
            if within as f32 / (finite.len() as f32) < METRO_MIN_FRACTION {
                continue;
            }
            finite.sort_by(f32::total_cmp);
            let median = finite[finite.len() / 2];
            if median <= METRO_TOLERANCE_PX {
                fits.push((line, median));
            }
        }
        match fits.len() {
            0 => ModelFit::None,
            1 => ModelFit::One { line: fits[0].0, median_px: fits[0].1 },
            _ => ModelFit::Ambiguous,
        }
    }

    fn model_planes(&mut self, geo: &Rectified) -> Vec<planes::LaserPlane> {
        if let Some((cached, model_planes)) = &self.metro_planes {
            if cached == geo {
                return model_planes.clone();
            }
        }
        let model_planes = self.metro.as_ref().map(|m| m.planes(geo)).unwrap_or_default();
        self.metro_planes = Some((*geo, model_planes.clone()));
        model_planes
    }

    /// Pairs one frame's candidate chains: by the calibrated planes (the default and the old
    /// behaviour), by the factory model, or by the model first and the remaining planes
    /// ([`PairingMode`]). One partner per left chain; a chain with two accepted partners and a
    /// candidate that fits two model lines are dropped.
    pub fn pair_candidates(&mut self, left: &[chains::Chain], right: &[chains::Chain], cands: &[stereo::Candidate], families: &[i8], geo: &Rectified) -> FramePairing {
        let mode = self.pairing_mode();
        // Model planes at this rig, for MetroPlusPlanes only (cached: scanner geometry).
        let model_planes = if mode == PairingMode::MetroPlusPlanes { self.model_planes(geo) } else { Vec::new() };
        let model = self.metro.as_ref().filter(|_| mode != PairingMode::Planes);
        pair_with(mode, model, self.planes.as_ref(), &model_planes, &self.params, left, right, cands, families)
    }
    /// The worker-thread half of [`PairingMode::Metro`] (see [`MetroPairer`]), or `None` when this
    /// depth source does not pair by the factory model alone: another pairing mode, the single
    /// line, or no model loaded. A frame the pairer does not apply to ([`MetroPairer::applies_to`])
    /// is processed by [`process_prepared`](Self::process_prepared) as usual.
    pub fn metro_pairer(&self) -> Option<MetroPairer> {
        let model = self.metro.as_ref().filter(|_| self.pattern == Pattern::Cross && self.params.pairing == PairingMode::Metro)?;
        Some(MetroPairer { model: std::sync::Arc::new(model.clone()), params: self.params })
    }

    /// [`process`](Self::process) for a frame the [`MetroPairer`] has paired already. Identical
    /// to [`process_prepared`](Self::process_prepared) on the same lines; should the depth source
    /// not pair by the model alone after all (it was changed after the pairer was made), the
    /// frame is processed from scratch.
    pub fn process_paired(&mut self, frame: &SensorFrame, paired: PairedFrame) -> Option<LaserFrame> {
        let _span = scancraft_core::prof::span("laser.process_paired");
        self.prepare_frame(frame);
        if !self.metro_only() {
            return self.process(frame);
        }
        self.baseline_mm = paired.baseline_mm;
        Some(paired.frame)
    }

    /// Full processing of one frame. `None` if the frame has no IR pair or no rig; an empty cloud
    /// while the planes are still being calibrated.
    pub fn process(&mut self, frame: &SensorFrame) -> Option<LaserFrame> {
        let lines = self.candidates(frame)?;
        self.process_prepared(frame, lines)
    }

    /// Everything [`process`](Self::process) does before the frame's images are used: loads the
    /// plane cache and the stored pairings, and checks the stored planes against this rig. The
    /// frame's lines may already have been extracted on a worker thread; none of this state
    /// affects the extraction (it only reads [`LaserParams`] and the pattern).
    fn prepare_frame(&mut self, frame: &SensorFrame) {
        // Whether the factory model applies is scanner geometry, known at the first frame: its
        // quadratics are in the pixels of Revo's 1280x1024 rectified blue frame.
        if self.metro_rig_ok.is_none() {
            if let Some(ir) = frame.ir.as_ref() {
                let ok = ir.left.width as usize == metro::MODEL_WIDTH && ir.left.height as usize == metro::MODEL_HEIGHT;
                self.metro_rig_ok = Some(ok);
                if !ok && self.metro.is_some() && self.params.pairing != PairingMode::Planes {
                    log::warn!(
                        "laser pairing: the factory model is defined at {}x{}, this stream is {}x{}; using the calibrated planes",
                        metro::MODEL_WIDTH,
                        metro::MODEL_HEIGHT,
                        ir.left.width,
                        ir.left.height
                    );
                }
            }
        }
        let metro_only = self.metro_only();
        // The factory model carries the single line's plane too: with it there is no calibration
        // and the plane cache is neither read nor written.
        let single_from_model = self.single_from_model();
        if single_from_model && self.planes.is_none() {
            if let Some(plane) = self.metro.as_ref().and_then(|m| m.single_plane()) {
                let set = LaserPlaneSet { planes: vec![plane] };
                self.planes = Some(set.clone());
                self.start_planes = Some(set);
                self.origin = PlanesOrigin::Model;
            }
        }
        // Pure Metro pairs every line from the model and needs no planes at all: it must not even
        // look at a stored set (that is the path that used to check it, refuse it and calibrate).
        let needs_planes = !metro_only && !single_from_model;
        if needs_planes && self.use_cache && self.planes.is_none() && self.planes_file.is_none() {
            // First frame: the planes calibrated earlier for this scanner, if any.
            self.planes_file = frame.ir.as_ref().and_then(|ir| ir.rig.as_ref()).and_then(|rig| planes_cache_file(self.pattern, rig));
            self.planes = self.planes_file.as_ref().and_then(|p| std::fs::read_to_string(p).ok()).and_then(|s| serde_json::from_str(&s).ok());
            if let (Some(set), Some(path)) = (&self.planes, &self.planes_file) {
                log::info!("laser planes: {} loaded from {}", set.planes.len(), path.display());
                self.origin = PlanesOrigin::Cache(path.clone());
                self.start_planes = Some(set.clone());
            }
        }
        if self.pattern == Pattern::Single && matches!(self.origin, PlanesOrigin::Cache(_) | PlanesOrigin::Env(_)) && self.planes.is_some() && !self.single_checked {
            // A single plane calibrated from frames before the laser was really on (start-up
            // frames, markers only) can be far off; such a plane misses the scanner entirely.
            let baseline = frame.ir.as_ref().and_then(|ir| ir.rig.as_ref()).map(|r| r.baseline_mm);
            if let (Some(b), Some(set)) = (baseline, &self.planes) {
                self.single_checked = true;
                if !single_plane_plausible(set, b) {
                    log::warn!("laser planes: the stored single-line plane misses the scanner ({:?}); calibrating it again", set.planes.first());
                    // Only the per-scanner cache is replaced; a file the user named in
                    // PLANES_ENV exists and is therefore left as it is.
                    self.overwrite_cache = matches!(self.origin, PlanesOrigin::Cache(_));
                    self.planes = None;
                    self.start_planes = None;
                    self.origin = PlanesOrigin::Online;
                }
            }
        }
        if self.pattern == Pattern::Cross && matches!(self.origin, PlanesOrigin::Cache(_) | PlanesOrigin::Env(_)) && self.planes.is_some() && !self.cross_checked {
            // A stored cross set with too few planes or planes off the projector's fans pairs
            // most lines wrongly (2026-12-08: the 5-plane set cached on 2026-12-04).
            self.cross_checked = true;
            if let Some(set) = self.planes.as_ref().filter(|s| !s.plausible_cross(MIN_PLANES_PER_FAMILY)) {
                if self.stored_only {
                    // No calibration of its own: refuse the set and give no points until a Marker
                    // pass replaces it. The origin stays Unknown so the session records no planes
                    // and a replay gives no points too (review F1, 2026-12-27).
                    log::warn!(
                        "laser planes: the stored cross-line set is not usable ({} + {} planes per family); scan once with Marker tracking to calibrate it",
                        set.family_count(-1),
                        set.family_count(1)
                    );
                    self.planes = None;
                    self.start_planes = None;
                    self.origin = PlanesOrigin::Unknown;
                } else {
                    log::warn!(
                        "laser planes: the stored cross-line set is not usable ({} + {} planes per family); calibrating it again",
                        set.family_count(-1),
                        set.family_count(1)
                    );
                    self.overwrite_cache = matches!(self.origin, PlanesOrigin::Cache(_));
                    self.planes = None;
                    self.start_planes = None;
                    self.origin = PlanesOrigin::Online;
                }
            }
        }
        if self.pattern == Pattern::Cross && self.params.pairing != PairingMode::Planes && self.metro.is_none() && !self.warned_no_model {
            self.warned_no_model = true;
            log::warn!(
                "laser pairing {:?} needs the factory model metroExtra.bin, which was not loaded; using the calibrated planes instead",
                self.params.pairing
            );
        }
        if needs_planes && !self.pairings_loaded && (self.planes_file.is_some() || !self.use_cache) {
            self.load_pairings();
        }
        if self.origin == PlanesOrigin::Unknown {
            if metro_only || single_from_model {
                self.origin = PlanesOrigin::Model;
            } else if !(self.stored_only && self.planes.is_none()) {
                // A stored-only pass without planes keeps Unknown: the session records no planes,
                // so a replay gives no line points like the live run instead of calibrating online.
                self.origin = PlanesOrigin::Online;
            }
        }
    }

    /// [`process`](Self::process) for a frame whose lines were extracted already
    /// ([`extract_lines`], e.g. on a worker thread ahead of this sequential stage). The result
    /// is identical to [`process`](Self::process): extraction only reads `params` and the
    /// pattern, which the frame-by-frame state here never changes.
    pub fn process_prepared(&mut self, frame: &SensorFrame, lines: FrameLines) -> Option<LaserFrame> {
        let _span = scancraft_core::prof::span("laser.process_prepared");
        let _s = scancraft_core::prof::span("laser.prepare_frame");
        self.prepare_frame(frame);
        drop(_s);
        let FrameLines { left: lc, right: rc, candidates: cands, mut stats, geometry, .. } = lines;
        let metro_only = self.metro_only();
        self.baseline_mm = geometry.baseline_mm;
        // Cross lines only: one single line gives a few pairings per frame however bright it is.
        if !metro_only && self.planes.is_none() && self.pattern == Pattern::Cross && !self.stored_only {
            self.faint.observe(cands.len());
        }
        let families: Vec<i8> = cands.iter().map(|c| if lc[c.left].slope > 0.0 { 1 } else { -1 }).collect();

        if !metro_only && self.pattern == Pattern::Cross && self.markers.seen && (self.planes.is_none() || self.markers.refine) {
            // Marker pass: the frame's pairings wait for its markers (`observe_markers`).
            let width = frame.ir.as_ref().map_or(0.0, |ir| ir.left.width as f32);
            self.markers.last_frame = Some((cands.clone(), families.clone(), width));
            if self.planes.is_none() {
                return Some(LaserFrame { cloud: PointCloud::new(), stats });
            }
        }
        if !metro_only && self.planes.is_none() && self.stored_only {
            // Stored planes only, and none: no points, no calibration from all pairings, no cache
            // write. The pass waits for a Marker pass to calibrate the planes (review F1,
            // 2026-12-27).
            return Some(LaserFrame { cloud: PointCloud::new(), stats });
        }
        if !metro_only && self.planes.is_none() {
            self.pending.push(FrameCandidates { candidates: cands, families });
            if self.pending.len() >= self.params.calibration_frames {
                // Over-bright frames (Dark preset on a light scene) give several times the
                // pairings; calibrating on them took minutes and split lines into duplicate planes.
                let per_frame = self.pending.iter().map(|f| f.candidates.len()).sum::<usize>() / self.pending.len().max(1);
                if self.pattern == Pattern::Cross && per_frame > MAX_CALIBRATION_CANDIDATES {
                    log::warn!(
                        "laser planes not calibrated: {per_frame} line pairings per frame is too many (over-exposed?). Run one scan with the Normal preset first; the planes are then kept for this scanner."
                    );
                    self.pending.drain(..self.pending.len() / 2);
                    return Some(LaserFrame { cloud: PointCloud::new(), stats });
                }
                let started = std::time::Instant::now();
                let baseline_mm = frame.ir.as_ref().and_then(|ir| ir.rig.as_ref()).map_or(0.0, |r| r.baseline_mm);
                let params = CalibrationParams { baseline_mm, ..self.calibration };
                let set = match self.pattern {
                    Pattern::Cross => LaserPlaneSet::calibrate(&self.pending, &params),
                    Pattern::Single => LaserPlaneSet::calibrate_single(&self.pending, &params),
                };
                log::debug!("laser plane calibration took {:.1} s", started.elapsed().as_secs_f32());
                let set = match self.pattern {
                    Pattern::Cross => set.prune_to_fans(planes::FAN_MAX_OFFSET_MM, planes::FAN_MAX_TILT_DEG),
                    Pattern::Single => set,
                };
                let enough = match self.pattern {
                    Pattern::Cross => [-1i8, 1].iter().all(|&f| (MIN_PLANES_PER_FAMILY..=MAX_PLANES_PER_FAMILY).contains(&set.family_count(f))),
                    Pattern::Single => {
                        let baseline = frame.ir.as_ref().and_then(|ir| ir.rig.as_ref()).map(|r| r.baseline_mm);
                        set.planes.len() == 1 && baseline.is_none_or(|b| single_plane_plausible(&set, b))
                    }
                };
                log::info!("laser planes calibrated online: {} planes from {} frames", set.planes.len(), self.pending.len());
                // A set made from a still scene can consist of ghost planes. Judge it on the very
                // frames it was made from; one judged wrong is used for this scan (as before) but
                // not written to the per-scanner cache, so it does not outlive the scene.
                let doubtful = enough && self.validate_stored_planes && self.pattern == Pattern::Cross && !should_save(&set, &self.pending, &self.params);
                if enough {
                    if !doubtful {
                        self.save_to_cache(&set);
                    }
                    self.planes = Some(set);
                    self.pending.clear();
                } else {
                    // Keep the newest frames and try again later.
                    self.pending.drain(..self.pending.len() / 2);
                }
            }
            return Some(LaserFrame { cloud: PointCloud::new(), stats });
        }
        if !metro_only && self.validate_stored_planes && self.pattern == Pattern::Cross && self.validation_attempts < 3 && !matches!(self.origin, PlanesOrigin::Online) {
            self.check_stored_planes(&cands, &families);
        }

        let _s = scancraft_core::prof::span("laser.pairing");
        let pairing = self.pair_candidates(&lc, &rc, &cands, &families, &geometry);
        drop(_s);
        pairing_stats(&mut stats, &pairing, &lc, &cands);
        if self.markers.seen && !metro_only {
            self.markers.last_width = frame.ir.as_ref().map_or(0.0, |ir| ir.left.width as f32);
            self.markers.last_chosen = pairing
                .chosen
                .iter()
                .map(|ch| {
                    let c = &cands[ch.candidate];
                    (c.pixels.clone(), c.points.iter().map(|p| p.z).collect())
                })
                .collect();
        }

        let cloud = cloud_from_pairing(self.metro.as_ref(), self.planes.as_ref(), &self.params, &lc, &rc, &cands, &pairing, &geometry);
        stats.points = cloud.len();
        Some(LaserFrame { cloud, stats })
    }

    /// The markers the marker tracker found in the frame last given to [`process`](Self::process)
    /// (cross lines only; ignored otherwise). In a marker pass the cross-line planes are
    /// calibrated from pairings that give a marker's depth where their line passes over it (a
    /// pose-free ground truth: all other pairings of a line triangulate elsewhere), and the planes
    /// in use are checked the same way.
    /// The pass tracks markers: the cross-line planes, if needed, are calibrated from markers
    /// only (also while the first frames show none), never from all pairings.
    pub fn expect_markers(&mut self) {
        if self.pattern == Pattern::Cross && !self.metro_only() {
            self.markers.seen = true;
            self.pending.clear();
        }
    }

    /// A dot-tracked pass (Feature / Color on the lines + dots stream): no markers are ever
    /// observed, so the planes must come from storage ([`PLANES_ENV`] or the per-scanner cache,
    /// read at the first frame as usual). Without them the frames give **no line points**, nothing
    /// is calibrated from all pairings and nothing is written to the cache — a still scene can
    /// calibrate ghost planes that would poison the cache for every later pass. The app tells the
    /// user to scan once with Marker tracking first, which calibrates the planes from markers.
    /// Marker passes keep [`Self::expect_markers`]; a replay of a session that had no planes uses
    /// [`Self::without_cache`] with this, so the cache of the computer replaying is not read.
    pub fn require_stored_planes(&mut self) {
        self.stored_only = true;
        self.pending.clear();
    }

    pub fn observe_markers(&mut self, hints: &[MarkerHint]) {
        if self.pattern != Pattern::Cross || self.metro_only() {
            return;
        }
        if !self.markers.seen {
            self.markers.seen = true;
            // Calibration from all pairings is not needed in a marker pass.
            self.pending.clear();
        }
        if self.planes.is_none() {
            let Some((cands, families, width)) = self.markers.last_frame.take() else { return };
            if !hints.is_empty() {
                self.observe_calibration_frame();
            }
            self.collect_verified(hints, cands, families, width);
            self.try_marker_calibration();
            if self.planes.is_none() {
                self.markers.shown = self.markers.shown.max(self.raw_calibration_progress());
            }
        } else {
            self.check_planes(hints);
            if self.markers.refine && self.planes.is_some() {
                if let Some((cands, families, width)) = self.markers.last_frame.take() {
                    self.collect_verified(hints, cands, families, width);
                    self.try_marker_calibration();
                }
            }
        }
    }

    /// Keeps, per (marker, left chain), the one pairing at the marker's depth.
    fn collect_verified(&mut self, hints: &[MarkerHint], cands: Vec<stereo::Candidate>, families: Vec<i8>, width: f32) {
        let r2 = (MARKER_NEAR_FRACTION * width).powi(2);
        // left chain -> verified candidate; a chain verified as two different pairings is dropped.
        let mut by_chain: BTreeMap<usize, Option<usize>> = BTreeMap::new();
        for h in hints {
            let mut hits: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
            for (i, c) in cands.iter().enumerate() {
                let nearest = c.pixels.iter().enumerate().map(|(k, (u, v))| (k, (u - h.u).powi(2) + (v - h.v).powi(2))).min_by(|a, b| a.1.total_cmp(&b.1));
                if let Some((k, d2)) = nearest {
                    if d2 <= r2 && (c.points[k].z - h.depth_mm).abs() < MARKER_DEPTH_TOL_MM {
                        hits.entry(c.left).or_default().push(i);
                    }
                }
            }
            for (left, h) in hits {
                let entry = by_chain.entry(left).or_insert(Some(h[0]));
                if h.len() != 1 || *entry != Some(h[0]) {
                    *entry = None;
                }
            }
        }
        let mut keep: Vec<usize> = by_chain.into_values().flatten().collect();
        if self.planes.is_some() {
            // Refining: a family that has its final count takes no more (bounds the file and the
            // cost of each refinement while the other family catches up).
            keep.retain(|&i| self.markers.per_family[usize::from(families[i] > 0)] < MARKER_FINAL_PAIRINGS);
        }
        if keep.is_empty() {
            return;
        }
        for &i in &keep {
            self.markers.per_family[usize::from(families[i] > 0)] += 1;
        }
        let mut taken: Vec<Option<stereo::Candidate>> = cands.into_iter().map(Some).collect();
        self.markers.verified.push(FrameCandidates {
            candidates: keep.iter().map(|&i| taken[i].take().expect("each pairing kept once")).collect(),
            families: keep.iter().map(|&i| families[i]).collect(),
        });
        if self.markers.per_family.iter().sum::<usize>() >= self.pairings_saved + PAIRINGS_SAVE_EVERY {
            self.save_pairings();
        }
    }

    fn try_marker_calibration(&mut self) {
        let refining = self.planes.is_some();
        let params = CalibrationParams { baseline_mm: self.baseline_mm, ..CalibrationParams::default() };
        let (set, counts) = if refining && self.use_cache {
            // Live refinement runs on a worker thread (up to 1 600 pairings, seconds): the scan
            // goes on with the set in use. Replays stay on this thread, so they end the same way.
            match self.markers.job.take() {
                Some((handle, counts)) if handle.is_finished() => match handle.join() {
                    Ok(set) => (set, counts),
                    Err(_) => return,
                },
                Some(job) => {
                    self.markers.job = Some(job);
                    return;
                }
                None => {
                    if self.markers.per_family.iter().any(|&n| n < self.markers.next_attempt) {
                        return;
                    }
                    let verified = self.markers.verified.clone();
                    let counts = self.markers.per_family;
                    self.markers.job = Some((std::thread::spawn(move || calibrate_from_markers(&verified, &params, counts)), counts));
                    return;
                }
            }
        } else {
            let need = if refining { self.markers.next_attempt } else { self.markers.next_attempt.max(MARKER_CALIBRATION_PAIRINGS) };
            if self.markers.per_family.iter().any(|&n| n < need) {
                return;
            }
            (calibrate_from_markers(&self.markers.verified, &params, self.markers.per_family), self.markers.per_family)
        };
        // The pruned set is judged by its counts (pruning it again in `plausible_cross` would
        // judge the pruning, which is for stored sets).
        let usable = [-1i8, 1].iter().all(|&f| (MIN_PLANES_PER_FAMILY..=MAX_PLANES_PER_FAMILY).contains(&set.family_count(f)));
        if refining {
            self.apply_refined(set, counts);
            return;
        }
        if !usable {
            // More lines must cross markers first. Bounded: beyond MARKER_MAX_PAIRINGS per family
            // the older half of the pairings is dropped.
            if self.markers.per_family.iter().any(|&n| n > MARKER_MAX_PAIRINGS) {
                let half = self.markers.verified.len() / 2;
                self.markers.verified.drain(..half);
                let before = self.markers.per_family;
                self.markers.per_family = pairings::count(&self.markers.verified);
                // The stall window counts gains: its start drops with the pairings dropped.
                for f in 0..2 {
                    let dropped = before[f] - self.markers.per_family[f];
                    self.markers.window_start[f] = self.markers.window_start[f].saturating_sub(dropped);
                }
            }
            self.markers.next_attempt = self.markers.per_family.iter().copied().min().unwrap_or(0) + MARKER_CALIBRATION_PAIRINGS / 2;
            return;
        }
        // Used and stored at once; refined from more pairings in this and later passes.
        self.planes = Some(set);
        self.save_planes_and_pairings();
        self.after_marker_calibration(counts);
    }

    /// Applies a set refined from marker pairings: kept if it knows at least as many lines as the
    /// set in use (more pairings fit the same planes better); the pairings it came from are
    /// stored, and the next refinement is scheduled (or the set marked final).
    fn apply_refined(&mut self, set: LaserPlaneSet, counts: [usize; 2]) {
        let usable = [-1i8, 1].iter().all(|&f| (MIN_PLANES_PER_FAMILY..=MAX_PLANES_PER_FAMILY).contains(&set.family_count(f)));
        let current = self.planes.as_ref().map_or(0, |p| p.planes.len());
        if usable && set.planes.len() >= current {
            self.planes = Some(set);
        }
        self.save_planes_and_pairings();
        self.after_marker_calibration(counts);
    }

    /// After a set from markers is in use: refined again after [`MARKER_REFINE_STEP`] more
    /// pairings per family, or final once each family has [`MARKER_FINAL_PAIRINGS`].
    /// `have`: the pairing counts the set was calibrated from.
    fn after_marker_calibration(&mut self, have: [usize; 2]) {
        if have.iter().all(|&n| n >= MARKER_FINAL_PAIRINGS) {
            log::info!("laser planes: final set ({} planes from {} + {} pairings)", self.planes.as_ref().map_or(0, |p| p.planes.len()), have[0], have[1]);
            // Marked final only now that the set from them is in use and stored.
            if let Some(file) = self.pairings_file.clone() {
                pairings::save_in_background(file, &self.markers.verified, true);
            }
            // The pairings stay on disk; `pairings_saved` follows the emptied list.
            self.markers = MarkerCalibration { seen: true, ..MarkerCalibration::default() };
            self.pairings_file = None;
            self.pairings_saved = 0;
        } else {
            self.markers.refine = true;
            self.markers.next_attempt = next_refinement([self.markers.per_family[0].max(have[0]), self.markers.per_family[1].max(have[1])]);
        }
    }

    /// Counts line/marker crossings of the chosen pairings; too few at the marker depth drops the
    /// planes for a new calibration from markers.
    fn check_planes(&mut self, hints: &[MarkerHint]) {
        let r2 = (MARKER_NEAR_FRACTION * self.markers.last_width).powi(2);
        for (pixels, zs) in std::mem::take(&mut self.markers.last_chosen) {
            for h in hints {
                let nearest = pixels.iter().enumerate().map(|(k, (u, v))| (k, (u - h.u).powi(2) + (v - h.v).powi(2))).min_by(|a, b| a.1.total_cmp(&b.1));
                if let Some((k, _)) = nearest.filter(|n| n.1 <= r2) {
                    self.markers.checks += 1;
                    if (zs[k] - h.depth_mm).abs() < MARKER_DEPTH_TOL_MM {
                        self.markers.matches += 1;
                    }
                }
            }
        }
        if self.markers.checks < MARKER_CHECK_WINDOW {
            return;
        }
        let rate = self.markers.matches as f32 / self.markers.checks as f32;
        if rate < MARKER_CHECK_MIN_RATE {
            log::warn!("laser planes: only {:.0} % of line/marker crossings at the marker depth; calibrating the planes again from markers", 100.0 * rate);
            self.overwrite_cache = self.planes_file.is_some();
            self.planes = None;
            self.start_planes = None;
            self.origin = PlanesOrigin::Online;
            // The pairings that gave these planes would give them again: the calibration starts
            // from new ones, and the stored ones are removed.
            self.markers = MarkerCalibration { seen: true, ..MarkerCalibration::default() };
            self.pairings_saved = 0;
            if let Some(file) = self.planes_file.as_ref().filter(|_| self.keep_pairings).map(|p| pairings::pairings_file(p)) {
                // An empty list, in order after any write still running.
                pairings::save_in_background(file.clone(), &[], false);
                self.pairings_file = Some(file);
            }
        } else {
            self.markers.checks = 0;
            self.markers.matches = 0;
        }
    }

    /// Writes calibrated planes to the per-scanner cache (or [`PLANES_ENV`]'s file) if there is
    /// none yet or the stored ones were rejected. Never for a [`Self::require_stored_planes`]
    /// pass: it calibrates nothing of its own.
    fn save_to_cache(&mut self, set: &LaserPlaneSet) {
        if self.stored_only {
            return;
        }
        let Some(path) = &self.planes_file else { return };
        if path.exists() && (!self.overwrite_cache || self.keep_env_file) {
            return;
        }
        match serde_json::to_string_pretty(set) {
            Ok(json) => {
                if let Some(dir) = path.parent() {
                    let _ = std::fs::create_dir_all(dir);
                }
                match std::fs::write(path, json) {
                    Ok(()) => log::info!("laser planes saved to {}", path.display()),
                    Err(e) => log::warn!("laser planes not saved to {}: {e}", path.display()),
                }
            }
            Err(e) => log::warn!("laser planes not saved: {e}"),
        }
        self.overwrite_cache = false;
    }
}

/// [`LaserLineDepth::pair_candidates`] without the depth source: everything it reads is passed in
/// (`model` is `None` for [`PairingMode::Planes`]; `model_planes` only for
/// [`PairingMode::MetroPlusPlanes`]). One implementation for the sequential stage and for
/// [`MetroPairer`] on a frame-pool thread.
#[allow(clippy::too_many_arguments)]
fn pair_with(
    mode: PairingMode,
    model: Option<&metro::MetroModel>,
    planes: Option<&LaserPlaneSet>,
    model_planes: &[planes::LaserPlane],
    params: &LaserParams,
    left: &[chains::Chain],
    right: &[chains::Chain],
    cands: &[stereo::Candidate],
    families: &[i8],
) -> FramePairing {
    debug_assert_eq!(cands.len(), families.len());
    let tolerance = params.plane_tolerance_mm;
    let min_fraction = params.min_plane_fraction;
    let plane_fit = |set: &LaserPlaneSet, family: i8, c: &stereo::Candidate| -> Option<Fit> {
        // MetroPlusPlanes: a model line's own plane is not used for the lines the model did
        // not explain (it would re-test the pairing the model just rejected).
        let keep = |_: usize, p: &planes::LaserPlane| !model_planes.iter().any(|m| m.family == p.family && planes_near(p, m));
        let (plane, frac, rms) = set.best_fit_where(family, &c.points, tolerance, keep)?;
        // A chain crossing a relief edge keeps its in-plane part: the whole chain is only
        // dropped when too little of it lies on any plane (a wrong pairing).
        let floor = min_fraction.min(partial_plane_min_fraction());
        (frac >= floor).then_some(Fit::Plane { plane, frac, rms })
    };
    let mut per_left: Vec<Vec<(usize, Fit)>> = vec![Vec::new(); left.len()];
    let mut out = FramePairing { plane_hits: planes.map_or(Vec::new(), |p| vec![0; p.planes.len()]), ..Default::default() };
    let mut paired = std::collections::BTreeSet::new();
    for (ci, c) in cands.iter().enumerate() {
        paired.insert(c.left);
        let family = families[ci];
        let fit = match mode {
            PairingMode::Planes => planes.and_then(|set| plane_fit(set, family, c)),
            PairingMode::Metro | PairingMode::MetroPlusPlanes => match model.map(|m| LaserLineDepth::model_fit(m, family, c, &right[c.right])) {
                Some(ModelFit::One { line, median_px }) => Some(Fit::Model { line, median_px }),
                Some(ModelFit::Ambiguous) => {
                    out.ambiguous_candidates += 1;
                    None
                }
                Some(ModelFit::None) | None if mode == PairingMode::MetroPlusPlanes => planes.and_then(|set| plane_fit(set, family, c)),
                _ => None,
            },
        };
        if let Some(fit) = fit {
            per_left[c.left].push((ci, fit));
        }
    }
    for (li, options) in per_left.iter_mut().enumerate() {
        if options.is_empty() {
            if paired.contains(&li) {
                out.unmatched_chains += 1;
            }
            continue;
        }
        if mode == PairingMode::Planes {
            // The best-fitting plane, unless the runner-up fits almost as much and about as
            // well. Two partners on *different* planes are a real ambiguity (which light
            // line?): the chain is dropped. Two partners on the *same* plane are one split
            // right line; the better half is kept rather than the whole chain lost.
            options.sort_by(|a, b| b.1.frac().total_cmp(&a.1.frac()).then(a.1.rms().total_cmp(&b.1.rms())));
            if options.len() > 1 && options[1].1.frac() >= options[0].1.frac() - 0.05 && options[1].1.rms() < options[0].1.rms() * 2.0 {
                if options[0].1.plane() != options[1].1.plane() {
                    out.ambiguous_chains += 1;
                    continue;
                }
                out.same_plane_alternatives += 1;
            }
            let (ci, fit) = options[0];
            let partial = fit.frac() < min_fraction;
            if partial {
                out.partial_chains += 1;
            }
            out.plane_hits[fit.plane().expect("plane fit")] += 1;
            out.chosen.push(ChosenPairing { candidate: ci, model_line: None, plane: fit.plane(), partial });
        } else if options.len() > 1 {
            // A left chain two partners fit: dropped (as with planes).
            out.ambiguous_chains += 1;
        } else {
            let (ci, fit) = options[0];
            match fit {
                Fit::Model { line, .. } => {
                    out.model_chains += 1;
                    out.chosen.push(ChosenPairing { candidate: ci, model_line: Some(line), plane: None, partial: false });
                }
                Fit::Plane { plane, frac, .. } => {
                    let partial = frac < min_fraction;
                    if partial {
                        out.partial_chains += 1;
                    }
                    out.plane_hits[plane] += 1;
                    out.chosen.push(ChosenPairing { candidate: ci, model_line: None, plane: Some(plane), partial });
                }
            }
        }
    }
    out
}

/// The shared "points of one frame" work after pairing: the lines' samples within tolerance,
/// normals across neighbouring lines, converted to the scanner frame.
#[allow(clippy::too_many_arguments)]
fn cloud_from_pairing(
    model: Option<&metro::MetroModel>,
    planes: Option<&LaserPlaneSet>,
    params: &LaserParams,
    lc: &[chains::Chain],
    rc: &[chains::Chain],
    cands: &[stereo::Candidate],
    pairing: &FramePairing,
    geometry: &Rectified,
) -> PointCloud {
    // Normals are estimated across *neighbouring lines*, so the id given to each point is the
    // light line it lies on (plane index, or model line + direction), not the candidate: a
    // line split into two candidates is still one line, and the single line is one line for
    // every point (its normals come from the sensor direction, never from a sheet of samples
    // that only split pairings made).
    let _s = scancraft_core::prof::span("laser.points");
    let mut pts: Vec<(Vec3, usize)> = Vec::new();
    let plane_count = planes.map_or(0, |p| p.planes.len());
    // Light-sheet normals per line id, for the veto in the normal estimate.
    let mut line_normals: Vec<(usize, Vec3)> = planes
        .map(|p| p.planes.iter().enumerate().map(|(i, pl)| (i, Vec3::from(pl.normal).normalize_or_zero())).collect())
        .unwrap_or_default();
    for ch in &pairing.chosen {
        let cand = &cands[ch.candidate];
        if let Some(line) = ch.model_line {
            let direction = metro::MetroModel::direction_for_family(if lc[cand.left].slope > 0.0 { 1 } else { -1 });
            let Some(block) = model.and_then(|m| direction.and_then(|d| m.line(d, line))) else { continue };
            let observed = LaserLineDepth::observed_columns(cand, &rc[cand.right]);
            let errors = LaserLineDepth::column_errors(block, cand, &observed);
            let limit = METRO_TOLERANCE_PX * METRO_KEEP_FACTOR;
            let id = plane_count + direction.unwrap_or(0) * metro::LINES_PER_DIRECTION + line;
            if !line_normals.iter().any(|(i, _)| *i == id) {
                if let Some(pl) = direction.and_then(|d| model.and_then(|m| m.line_plane(geometry, d, line))) {
                    line_normals.push((id, Vec3::from(pl.normal).normalize_or_zero()));
                }
            }
            for (k, p) in cand.points.iter().enumerate() {
                if errors.get(k).is_some_and(|e| *e <= limit) {
                    pts.push((*p, id));
                }
            }
        } else if let Some(plane) = ch.plane {
            let pl = &planes.expect("a plane pairing without the plane set").planes[plane];
            // A partial pairing keeps only the part within the band the pairing was judged
            // on; a full one keeps the wider 2x band as before.
            let band = if ch.partial { params.plane_tolerance_mm } else { params.plane_tolerance_mm * 2.0 };
            for p in &cand.points {
                if pl.distance(*p).abs() < band {
                    pts.push((*p, plane));
                }
            }
        }
    }
    // Veto the light sheet's own normal: when only one line's samples are pooled (a split
    // pairing, a single line) PCA can return it, up to ~90 deg off the surface.
    drop(_s);
    let _s = scancraft_core::prof::span("laser.normals");
    let normals = normals::estimate_with_planes(&pts, params.normal_radius_mm, &line_normals);
    drop(_s);
    let _s = scancraft_core::prof::span("laser.cloud");
    let mut cloud = PointCloud::new();
    for ((p, _), n) in pts.iter().zip(normals) {
        // Optical frame (x right, y down, z forward) -> scanner frame (x right, y forward, z up).
        let pos = Vec3::new(p.x, p.z, -p.y);
        let nrm = Vec3::new(n.x, n.z, -n.y);
        cloud.push(Point3D::new(pos.to_array()).with_normal(nrm.to_array()).with_color(ColorRgba::new(90, 160, 255, 255)));
    }
    cloud
}

/// The pairing's counts into a frame's statistics.
fn pairing_stats(stats: &mut FrameStats, pairing: &FramePairing, lc: &[chains::Chain], cands: &[stereo::Candidate]) {
    stats.ambiguous_chains = pairing.ambiguous_chains;
    stats.ambiguous_candidates = pairing.ambiguous_candidates;
    stats.partial_chains = pairing.partial_chains;
    stats.same_plane_alternatives = pairing.same_plane_alternatives;
    stats.no_plane_chains = pairing.unmatched_chains;
    stats.plane_hits = pairing.plane_hits.clone();
    stats.metro_chains = pairing.model_chains;
    stats.matched_chains = pairing.chosen.len();
    for ch in &pairing.chosen {
        stats.matched_by_family[usize::from(lc[cands[ch.candidate].left].slope <= 0.0)] += 1;
    }
}

#[cfg(test)]
mod metro_plane_tests {
    use super::*;

    fn plane_at(normal: Vec3, offset: f32) -> planes::LaserPlane {
        planes::LaserPlane { normal: normal.to_array(), offset, family: 1, support: 20 }
    }

    /// The MetroPlusPlanes duplicate test: same line within 1 deg and 1 mm, not beyond, and the
    /// same plane with the opposite normal sign counts once.
    #[test]
    fn a_plane_counts_as_a_model_plane_within_one_degree_and_one_millimetre() {
        let n = Vec3::new(1.0, -0.5, 0.1).normalize();
        let base = plane_at(n, 52.0);
        assert!(planes_near(&base, &base));
        let (e, _) = n.any_orthonormal_pair();
        let turned = |deg: f32| (n + e * deg.to_radians().tan()).normalize();
        assert!(planes_near(&base, &plane_at(turned(0.5), 52.0)), "0.5 deg");
        assert!(!planes_near(&base, &plane_at(turned(2.0), 52.0)), "2 deg");
        assert!(planes_near(&base, &plane_at(n, 52.8)), "0.8 mm");
        assert!(!planes_near(&base, &plane_at(n, 54.0)), "2 mm");
        let flipped = planes::LaserPlane { normal: (-n).to_array(), offset: -52.0, ..base };
        assert!(planes_near(&base, &flipped), "the other normal sign is the same plane");
    }
}

#[cfg(test)]
mod faint_tests {
    use super::*;

    /// Faint only after a full window with a low median; frames with many pairings end it.
    #[test]
    fn lines_count_as_too_faint_only_over_a_full_window_with_few_pairings() {
        let mut f = FaintLines::default();
        for _ in 0..FAINT_WINDOW_FRAMES - 1 {
            f.observe(5);
        }
        assert!(!f.too_faint(), "not judged before the window is full");
        f.observe(5);
        assert!(f.too_faint());
        for _ in 0..FAINT_WINDOW_FRAMES / 2 + 1 {
            f.observe(700);
        }
        assert!(!f.too_faint(), "bright frames in the majority end it");
        let mut depth = LaserLineDepth::without_cache(Pattern::Cross);
        depth.faint = f.clone();
        assert!(!depth.lines_too_faint());
        for _ in 0..FAINT_WINDOW_FRAMES {
            depth.faint.observe(0);
        }
        assert!(depth.lines_too_faint());
        depth.planes = Some(LaserPlaneSet::default());
        assert!(!depth.lines_too_faint(), "calibrated: nothing to wait for");
        let mut single = LaserLineDepth::without_cache(Pattern::Single);
        single.faint = depth.faint.clone();
        assert!(!single.lines_too_faint(), "a single line always gives few pairings");
    }
}

#[cfg(test)]
mod marker_progress_tests {
    use super::*;

    /// Progress counts each family up to the attempt's need and is `None` once planes exist or
    /// without markers.
    #[test]
    fn calibration_progress_never_goes_back_after_a_refused_attempt() {
        let mut depth = LaserLineDepth::without_cache(Pattern::Cross);
        assert_eq!(depth.marker_calibration_progress(), None, "no markers seen");
        let frame = |d: &mut LaserLineDepth| {
            d.markers.last_frame = Some((Vec::new(), Vec::new(), 1280.0));
            d.observe_markers(&[]);
        };
        frame(&mut depth);
        assert_eq!(depth.marker_calibration_progress(), Some(0.0));
        depth.markers.per_family = [MARKER_CALIBRATION_PAIRINGS * 3, MARKER_CALIBRATION_PAIRINGS / 2];
        frame(&mut depth);
        let first = depth.marker_calibration_progress().unwrap();
        assert!((first - FIRST_ATTEMPT_SHARE * 0.75).abs() < 1e-6, "the full family counts only its share: {first}");
        // An attempt was refused: more lines are needed, and the shown value does not fall.
        depth.markers.per_family = [MARKER_CALIBRATION_PAIRINGS, MARKER_CALIBRATION_PAIRINGS];
        depth.markers.next_attempt = MARKER_CALIBRATION_PAIRINGS * 2;
        frame(&mut depth);
        let after = depth.marker_calibration_progress().unwrap();
        assert!(after >= first && after > FIRST_ATTEMPT_SHARE && after < 0.99, "{first} -> {after}");
        depth.markers.per_family = [MARKER_CALIBRATION_PAIRINGS * 2 - 1, MARKER_CALIBRATION_PAIRINGS * 2 - 1];
        frame(&mut depth);
        assert!(depth.marker_calibration_progress().unwrap() < 0.99, "never 100 % while calibrating");
        depth.planes = Some(LaserPlaneSet::default());
        assert_eq!(depth.marker_calibration_progress(), None);
    }

    fn stored(n: [usize; 2]) -> Vec<FrameCandidates> {
        let line = |z: f32| stereo::Candidate { left: 0, right: 0, points: (0..30).map(|i| glam::Vec3::new(i as f32, 0.0, z)).collect(), pixels: vec![(0.0, 0.0); 30] };
        let mut frames = Vec::new();
        for (f, fam) in [(0usize, -1i8), (1, 1)] {
            for _ in 0..n[f] {
                frames.push(FrameCandidates { candidates: vec![line(200.0)], families: vec![fam] });
            }
        }
        frames
    }

    /// Live, a refinement runs on a worker thread and the set in use stays until it is done.
    #[test]
    fn a_live_refinement_runs_beside_the_scan() {
        let mut d = LaserLineDepth::without_cache(Pattern::Cross);
        d.use_cache = true;
        let current = LaserPlaneSet::default();
        d.planes = Some(current);
        d.markers.seen = true;
        d.markers.refine = true;
        d.markers.next_attempt = 10;
        d.markers.verified = stored([20, 20]);
        d.markers.per_family = [20, 20];
        d.try_marker_calibration();
        assert!(d.markers.job.is_some(), "started on a worker thread");
        assert!(d.planes.is_some());
        while !d.markers.job.as_ref().unwrap().0.is_finished() {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        d.try_marker_calibration();
        assert!(d.markers.job.is_none() && d.planes.is_some());
        assert_eq!(d.markers.next_attempt, 20 + MARKER_REFINE_STEP, "next one after 100 more per family");
    }

    /// A stored set that is not final is used at once and refined in marker passes, from the
    /// pairings kept beside it; a final one only loaded. Pairings are written back.
    #[test]
    fn a_stored_set_is_refined_from_kept_pairings_until_final() {
        let dir = std::env::temp_dir().join(format!("scancraft-keep-{}", std::process::id()));
        let planes_file = dir.join("laser_planes_cross_0123.json");
        let setup = |n: [usize; 2]| {
            pairings::save(&pairings::pairings_file(&planes_file), &stored(n), n.iter().all(|&c| c >= MARKER_FINAL_PAIRINGS)).unwrap();
            let mut d = LaserLineDepth::without_cache(Pattern::Cross);
            d.use_cache = true;
            d.keep_pairings = true;
            d.planes_file = Some(planes_file.clone());
            d.planes = Some(LaserPlaneSet::default());
            d.origin = PlanesOrigin::Cache(planes_file.clone());
            d.load_pairings();
            d
        };
        let d = setup([300, 250]);
        assert_eq!(d.markers.per_family, [300, 250]);
        assert!(d.markers.refine, "not final: refined");
        assert_eq!(d.markers.next_attempt, 250 + MARKER_REFINE_STEP);
        let d = setup([MARKER_FINAL_PAIRINGS, MARKER_FINAL_PAIRINGS + 5]);
        assert!(!d.markers.refine, "final: only loaded");
        // No pairings file (sets stored before 2026-12-09): refined from nothing.
        let _ = std::fs::remove_file(pairings::pairings_file(&planes_file));
        let mut d = LaserLineDepth::without_cache(Pattern::Cross);
        d.use_cache = true;
        d.keep_pairings = true;
        d.planes_file = Some(planes_file.clone());
        d.planes = Some(LaserPlaneSet::default());
        d.origin = PlanesOrigin::Cache(planes_file.clone());
        d.load_pairings();
        assert!(d.markers.refine && d.markers.next_attempt == MARKER_REFINE_STEP);
        // New verified pairings are written back.
        d.markers.verified = stored([30, 20]);
        d.markers.per_family = [30, 20];
        d.save_pairings();
        pairings::wait_for_writes();
        assert_eq!(pairings::count(&pairings::load(&pairings::pairings_file(&planes_file)).unwrap().0), [30, 20]);
        // All pairings there but the set from them never came (the pass ended first): refined
        // at once, and the need stops at the final count.
        pairings::save(&pairings::pairings_file(&planes_file), &stored([MARKER_FINAL_PAIRINGS, MARKER_FINAL_PAIRINGS - 50]), false).unwrap();
        let mut d = LaserLineDepth::without_cache(Pattern::Cross);
        d.use_cache = true;
        d.keep_pairings = true;
        d.planes_file = Some(planes_file.clone());
        d.planes = Some(LaserPlaneSet::default());
        d.origin = PlanesOrigin::Cache(planes_file.clone());
        d.load_pairings();
        assert!(d.markers.refine);
        assert_eq!(d.markers.next_attempt, MARKER_FINAL_PAIRINGS);
        assert_eq!(next_refinement([MARKER_FINAL_PAIRINGS, MARKER_FINAL_PAIRINGS - 77]), MARKER_FINAL_PAIRINGS);
        // A refused stored set does not use its pairings again.
        let mut d = setup([300, 250]);
        assert!(d.markers.verified.len() == 550);
        d.overwrite_cache = true;
        d.markers = MarkerCalibration::default();
        d.load_pairings();
        assert!(d.markers.verified.is_empty() && d.pairings_file.is_some());
        // A planes file named in the environment never gets pairings.
        let mut e = setup([10, 10]);
        e.keep_pairings = false;
        e.markers = MarkerCalibration::default();
        e.pairings_file = None;
        e.load_pairings();
        assert!(e.pairings_file.is_none() && e.markers.verified.is_empty());
        // A replay off the cache never reads or writes them.
        let mut r = LaserLineDepth::without_cache(Pattern::Cross);
        r.load_pairings();
        assert!(r.pairings_file.is_none() && r.markers.verified.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A window of marker frames in which a family that still needs lines gains almost none
    /// counts as too faint; gaining again, or that family having enough, ends it.
    #[test]
    fn a_calibration_that_stops_gaining_counts_as_too_faint() {
        let mut depth = LaserLineDepth::without_cache(Pattern::Cross);
        depth.markers.seen = true;
        let window = |d: &mut LaserLineDepth, gain: [usize; 2]| {
            for k in 0..STALL_WINDOW_FRAMES {
                if k == 0 {
                    d.markers.per_family[0] += gain[0];
                    d.markers.per_family[1] += gain[1];
                }
                d.observe_calibration_frame();
            }
        };
        window(&mut depth, [30, 40]);
        assert!(!depth.lines_too_faint());
        window(&mut depth, [STALL_MIN_GAIN - 1, 30]);
        assert!(depth.lines_too_faint(), "one family stalled");
        window(&mut depth, [STALL_MIN_GAIN, STALL_MIN_GAIN]);
        assert!(!depth.lines_too_faint(), "gaining again");
        depth.markers.per_family = [MARKER_CALIBRATION_PAIRINGS, depth.markers.per_family[1]];
        depth.markers.window_start = depth.markers.per_family;
        window(&mut depth, [0, STALL_MIN_GAIN]);
        assert!(!depth.lines_too_faint(), "the family without gain has enough");
        // Dropping old pairings (repeated failed attempts) is no stall: the window start drops
        // with them.
        let mut busy = LaserLineDepth::without_cache(Pattern::Cross);
        busy.markers.seen = true;
        busy.markers.verified = (0..2 * MARKER_MAX_PAIRINGS + 2).map(|i| FrameCandidates { candidates: Vec::new(), families: vec![if i % 2 == 0 { 1 } else { -1 }] }).collect();
        busy.markers.per_family = [MARKER_MAX_PAIRINGS + 1, MARKER_MAX_PAIRINGS + 1];
        let start = [MARKER_MAX_PAIRINGS - 100, MARKER_MAX_PAIRINGS - 120];
        busy.markers.window_start = start;
        busy.try_marker_calibration();
        let after = busy.markers.per_family;
        assert!(after.iter().all(|&n| n <= MARKER_MAX_PAIRINGS / 2 + 1), "trimmed: {after:?}");
        for f in 0..2 {
            assert_eq!(busy.markers.window_start[f], start[f] - (MARKER_MAX_PAIRINGS + 1 - after[f]));
        }
        depth.planes = Some(LaserPlaneSet::default());
        depth.markers.stalled = true;
        assert!(!depth.lines_too_faint(), "calibrated");
    }
}

#[cfg(test)]
mod finish_tests {
    use super::*;
    use crate::planes::LaserPlane;
    use crate::stereo::Candidate;
    use std::time::{Duration, Instant};

    fn dir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("scancraft-laser-finish-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    fn line(z: f32) -> Candidate {
        Candidate { left: 0, right: 0, points: vec![Vec3::new(0.0, 0.0, z)], pixels: vec![(1.0, 1.0)] }
    }

    fn verified(lines: usize) -> Vec<FrameCandidates> {
        // Families alternate (+1 on even lines), so the counts match `per_family`.
        vec![FrameCandidates {
            candidates: (0..lines).map(|k| line(200.0 + k as f32)).collect(),
            families: (0..lines).map(|k| if k % 2 == 0 { 1 } else { -1 }).collect(),
        }]
    }

    /// Six planes per family: a set `apply_refined` accepts.
    fn six_and_six() -> LaserPlaneSet {
        let n = Vec3::new(0.0, -1.0, 0.0);
        let planes = [-1i8, 1]
            .into_iter()
            .flat_map(|family| (0..6).map(move |k| LaserPlane { normal: n.to_array(), offset: 250.0 + k as f32, family, support: 20 }))
            .collect();
        LaserPlaneSet { planes }
    }

    #[test]
    fn ending_a_pass_writes_the_pairings_it_collected_since_the_last_save() {
        let dir = dir("leftover");
        let path = dir.join("laser_pairings_cross_test.json");
        let mut depth = LaserLineDepth::new(Pattern::Cross);
        depth.pairings_file = Some(path.clone());
        depth.markers.verified = verified(39);
        depth.markers.per_family = [19, 20];
        depth.pairings_saved = 0;
        depth.finish();
        let (frames, complete) = pairings::load(&path).expect("pairings written at the pass end");
        assert_eq!(pairings::count(&frames), [19, 20]);
        assert!(!complete, "a set from these pairings is not final yet");
        assert_eq!(depth.pairings_saved, 39, "a second finish writes nothing new");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_replay_never_writes_pairings_at_the_pass_end() {
        let dir = dir("replay");
        let path = dir.join("laser_pairings_cross_test.json");
        for mut depth in [
            LaserLineDepth::with_planes(Pattern::Cross, LaserPlaneSet::default()),
            LaserLineDepth::without_cache(Pattern::Cross),
        ] {
            // Even if a caller had handed a file to it, a replay must not write.
            depth.pairings_file = Some(path.clone());
            depth.markers.verified = verified(3);
            depth.markers.per_family = [1, 2];
            depth.finish();
            assert!(!path.exists(), "a replay wrote pairings");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn ending_a_pass_waits_for_a_running_refinement_and_stores_its_set() {
        let dir = dir("refine");
        let path = dir.join("laser_pairings_cross_test.json");
        let mut depth = LaserLineDepth::new(Pattern::Cross);
        depth.pairings_file = Some(path.clone());
        depth.markers.verified = verified(14);
        depth.markers.per_family = [7, 7];
        depth.pairings_saved = 14;
        depth.planes = Some(LaserPlaneSet { planes: Vec::new() });
        // A refinement that is still running when the pass ends: it takes 100 ms and knows 6 + 6
        // lines, more than the empty set in use. The clock starts before the spawn, so a slow
        // test thread cannot eat into the 100 ms the helper sleeps.
        let started = Instant::now();
        let handle = std::thread::spawn(|| {
            std::thread::sleep(Duration::from_millis(100));
            six_and_six()
        });
        depth.markers.job = Some((handle, [7, 7]));
        depth.finish();
        assert!(started.elapsed() >= Duration::from_millis(80), "the pass end waited for the refinement");
        let set = depth.planes.as_ref().expect("planes");
        assert_eq!((set.family_count(-1), set.family_count(1)), (6, 6), "the refined set is in use");
        let (frames, complete) = pairings::load(&path).expect("pairings stored with the set");
        assert_eq!(pairings::count(&frames), [7, 7]);
        assert!(!complete);
        assert!(depth.markers.refine, "not final: the next pass refines it again");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
