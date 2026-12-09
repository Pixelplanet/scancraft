//! Blue laser line geometry for the POP 4 Cross Lines / Single Line modes: sub-pixel line
//! centres in both IR images (Steger), linking into chains, left/right pairing disambiguated by
//! the laser light planes, stereo triangulation, normals from neighbouring lines.
//! See `docs/protocol/laser.md`.
//!
//! Output is in the scanner frame (+X right, +Y forward, +Z up), mm, like
//! `DepthMap::to_point_cloud`.

pub mod check;
pub mod chains;
pub mod normals;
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

/// Most planes per family a cross-line calibration may find. The POP 4 shows ~30 parallel lines
/// per family (`docs/protocol/laser.md`), about 15 of them in the working range; over 40 means
/// lines were split into duplicates (seen with over-bright frames).
pub const MAX_PLANES_PER_FAMILY: usize = 40;

/// Fewest planes per family a cross-line set needs to be used or kept (after
/// [`LaserPlaneSet::prune_to_fans`]). The set cached over USB on 2026-12-04 had 3 and 2: almost
/// every line then took a wrong partner and a wrong depth (2026-12-08, "random points").
pub const MIN_PLANES_PER_FAMILY: usize = 6;

/// Marker-verified line pairings per family collected before the cross-line planes are first
/// calibrated from markers (a marker scene gives ~1.5 per family and frame), and before the one
/// refinement that adds the lines that had not crossed a marker yet.
pub const MARKER_CALIBRATION_PAIRINGS: usize = 80;
pub const MARKER_REFINE_PAIRINGS: usize = 400;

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

/// Frames the refinement waits for its pairings; after that it runs with what it has, or is
/// skipped (counted in frames with markers, so a replay ends the same way).
const MARKER_REFINE_MAX_FRAMES: usize = 1500;

/// Most marker-verified pairings kept per family while the first calibration keeps failing: the
/// older half is dropped beyond this (bounds memory and the cost of each attempt).
const MARKER_MAX_PAIRINGS: usize = 2 * MARKER_REFINE_PAIRINGS;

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
    /// The planes in use were calibrated from markers in this pass and may be refined once.
    refine: bool,
    /// Frames with markers seen while waiting for the refinement.
    refine_frames: usize,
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
        }
    }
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
    /// Chain pairs dropped by the pairing checks.
    pub rejects: stereo::CandidateRejects,
}

/// One frame's laser geometry.
#[derive(Debug, Clone, Default)]
pub struct LaserFrame {
    pub cloud: PointCloud,
    pub stats: FrameStats,
}

/// Linked lines of one frame and their possible pairings.
pub struct FrameLines {
    pub left: Vec<chains::Chain>,
    pub right: Vec<chains::Chain>,
    pub candidates: Vec<stereo::Candidate>,
    pub geometry: Rectified,
    pub stats: FrameStats,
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
    markers: MarkerCalibration,
    /// Stereo baseline of the last frame's rig, mm (0 before the first frame).
    baseline_mm: f32,
    /// [`PLANES_ENV`] named a file that existed at the start: the user's file is never rewritten.
    keep_env_file: bool,
    /// Line pairings of the newest frames while calibrating ([`Self::lines_too_faint`]).
    faint: FaintLines,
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
        Self { params: LaserParams::default(), calibration: CalibrationParams::default(), validate_stored_planes: false, validation: Vec::new(), validation_attempts: 0, pattern, start_planes: planes.clone(), planes, pending: Vec::new(), planes_file, use_cache: true, origin, single_checked: false, overwrite_cache: false, cross_checked: false, markers: MarkerCalibration::default(), baseline_mm: 0.0, keep_env_file, faint: FaintLines::default() }
    }

    pub fn with_planes(pattern: Pattern, planes: LaserPlaneSet) -> Self {
        Self { params: LaserParams::default(), calibration: CalibrationParams::default(), validate_stored_planes: false, validation: Vec::new(), validation_attempts: 0, pattern, start_planes: Some(planes.clone()), planes: Some(planes), pending: Vec::new(), planes_file: None, use_cache: false, origin: PlanesOrigin::Given, single_checked: false, overwrite_cache: false, cross_checked: false, markers: MarkerCalibration::default(), baseline_mm: 0.0, keep_env_file: false, faint: FaintLines::default() }
    }

    /// Calibrates the planes online from the first frames and never reads or writes the
    /// per-scanner cache or [`PLANES_ENV`]: a replay of a session that calibrated online.
    pub fn without_cache(pattern: Pattern) -> Self {
        Self { params: LaserParams::default(), calibration: CalibrationParams::default(), validate_stored_planes: false, validation: Vec::new(), validation_attempts: 0, pattern, planes: None, pending: Vec::new(), planes_file: None, use_cache: false, origin: PlanesOrigin::Unknown, start_planes: None, single_checked: false, overwrite_cache: false, cross_checked: false, markers: MarkerCalibration::default(), baseline_mm: 0.0, keep_env_file: false, faint: FaintLines::default() }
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

    /// No planes yet: frames give no points until the calibration (online, or from markers in a
    /// marker pass) is done.
    pub fn calibrating(&self) -> bool {
        self.planes.is_none()
    }

    /// Still calibrating, and the lines are too faint for it: over the last
    /// [`FAINT_WINDOW_FRAMES`] frames the median line pairings per frame stayed below
    /// [`FAINT_PAIRINGS`]. A calibration then never finishes (2026-12-09: Cross Lines with the
    /// General preset over a dark table, median 5 pairings per frame and 3 marker sightings with a
    /// line near them in 1 700 frames; the same settings on a sprayed part gave 749).
    /// Cross lines only.
    pub fn lines_too_faint(&self) -> bool {
        self.planes.is_none() && self.pattern == Pattern::Cross && (self.faint.too_faint() || self.markers.stalled)
    }

    /// How far the calibration from markers is, 0..=1: lines that crossed a marker at its depth
    /// so far, of the number the next attempt needs, both families together (each counts up to
    /// its share; 1 when both have enough). Falls back after an attempt whose planes failed the
    /// checks (that attempt needs more lines). `None` without planes to calibrate from markers.
    pub fn marker_calibration_progress(&self) -> Option<f32> {
        if self.planes.is_some() || !self.markers.seen {
            return None;
        }
        let need = self.markers.next_attempt.max(MARKER_CALIBRATION_PAIRINGS);
        let have: usize = self.markers.per_family.iter().map(|&n| n.min(need)).sum();
        Some(have as f32 / (2 * need) as f32)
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
        let p = &self.params;
        let t0 = std::time::Instant::now();
        let lp = steger::extract(&ir.left.data, w, h, &p.steger, 0);
        let rp = steger::extract(&right.data, w, h, &p.steger, 0);
        let t1 = std::time::Instant::now();
        let lc = chains::link(&lp, w, h, cam_l, p.link_px, p.min_chain);
        let rc = chains::link(&rp, w, h, cam_r, p.link_px, p.min_chain);
        let t2 = std::time::Instant::now();
        let geo = Rectified::from_rig(rig);
        let (cands, rejects) = stereo::candidates_with_rejects(&lc, &rc, &geo, p.z_min, p.z_max, p.min_chain / 2, self.pattern == Pattern::Cross);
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
            left_chains_by_family: [lc.iter().filter(|c| c.slope > 0.0).count(), lc.iter().filter(|c| c.slope <= 0.0).count()],
            left_chains_paired: cands.iter().map(|c| c.left).collect::<std::collections::BTreeSet<_>>().len(),
            rejects,
            ..Default::default()
        };
        Some(FrameLines { left: lc, right: rc, candidates: cands, geometry: geo, stats })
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

    /// Full processing of one frame. `None` if the frame has no IR pair or no rig; an empty cloud
    /// while the planes are still being calibrated.
    pub fn process(&mut self, frame: &SensorFrame) -> Option<LaserFrame> {
        if self.use_cache && self.planes.is_none() && self.planes_file.is_none() {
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
        if self.origin == PlanesOrigin::Unknown {
            self.origin = PlanesOrigin::Online;
        }
        let FrameLines { left: lc, candidates: cands, mut stats, geometry, .. } = self.candidates(frame)?;
        self.baseline_mm = geometry.baseline_mm;
        // Cross lines only: one single line gives a few pairings per frame however bright it is.
        if self.planes.is_none() && self.pattern == Pattern::Cross {
            self.faint.observe(cands.len());
        }
        let families: Vec<i8> = cands.iter().map(|c| if lc[c.left].slope > 0.0 { 1 } else { -1 }).collect();

        if self.pattern == Pattern::Cross && self.markers.seen && (self.planes.is_none() || self.markers.refine) {
            // Marker pass: the frame's pairings wait for its markers (`observe_markers`).
            let width = frame.ir.as_ref().map_or(0.0, |ir| ir.left.width as f32);
            self.markers.last_frame = Some((cands.clone(), families.clone(), width));
            if self.planes.is_none() {
                return Some(LaserFrame { cloud: PointCloud::new(), stats });
            }
        }
        if self.planes.is_none() {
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
        if self.validate_stored_planes && self.pattern == Pattern::Cross && self.validation_attempts < 3 && !matches!(self.origin, PlanesOrigin::Online) {
            self.check_stored_planes(&cands, &families);
        }
        let planes = self.planes.as_ref().unwrap();

        // Best pairing per left chain; a chain whose best two pairings both fit a plane is ambiguous.
        let mut per_left: Vec<Vec<(usize, f32, f32, usize)>> = vec![Vec::new(); lc.len()];
        for (ci, (c, fam)) in cands.iter().zip(&families).enumerate() {
            if let Some((plane, frac, rms)) = planes.best_fit(*fam, &c.points, self.params.plane_tolerance_mm) {
                if frac >= self.params.min_plane_fraction {
                    per_left[c.left].push((ci, frac, rms, plane));
                }
            }
        }
        let mut chosen = Vec::new();
        stats.plane_hits = vec![0; planes.planes.len()];
        let paired: std::collections::BTreeSet<usize> = cands.iter().map(|c| c.left).collect();
        for (li, options) in per_left.iter_mut().enumerate() {
            if options.is_empty() {
                if paired.contains(&li) {
                    stats.no_plane_chains += 1;
                }
                continue;
            }
            options.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.2.total_cmp(&b.2)));
            if options.len() > 1 && options[1].1 >= options[0].1 - 0.05 && options[1].2 < options[0].2 * 2.0 {
                stats.ambiguous_chains += 1;
                continue;
            }
            stats.plane_hits[options[0].3] += 1;
            stats.matched_by_family[usize::from(lc[li].slope <= 0.0)] += 1;
            chosen.push(options[0]);
        }
        stats.matched_chains = chosen.len();
        if self.markers.seen {
            self.markers.last_width = frame.ir.as_ref().map_or(0.0, |ir| ir.left.width as f32);
            self.markers.last_chosen = chosen.iter().map(|(ci, ..)| (cands[*ci].pixels.clone(), cands[*ci].points.iter().map(|p| p.z).collect())).collect();
        }

        let mut pts: Vec<(Vec3, usize)> = Vec::new();
        for (ci, _, _, plane) in &chosen {
            let pl = &planes.planes[*plane];
            for p in &cands[*ci].points {
                if pl.distance(*p).abs() < self.params.plane_tolerance_mm * 2.0 {
                    pts.push((*p, *ci));
                }
            }
        }
        let normals = normals::estimate(&pts, self.params.normal_radius_mm);
        let mut cloud = PointCloud::new();
        for ((p, _), n) in pts.iter().zip(normals) {
            // Optical frame (x right, y down, z forward) -> scanner frame (x right, y forward, z up).
            let pos = Vec3::new(p.x, p.z, -p.y);
            let nrm = Vec3::new(n.x, n.z, -n.y);
            cloud.push(Point3D::new(pos.to_array()).with_normal(nrm.to_array()).with_color(ColorRgba::new(90, 160, 255, 255)));
        }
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
        if self.pattern == Pattern::Cross {
            self.markers.seen = true;
            self.pending.clear();
        }
    }

    pub fn observe_markers(&mut self, hints: &[MarkerHint]) {
        if self.pattern != Pattern::Cross {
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
        } else {
            self.check_planes(hints);
            if self.markers.refine && self.planes.is_some() {
                if let Some((cands, families, width)) = self.markers.last_frame.take() {
                    self.markers.refine_frames += 1;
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
        let keep: Vec<usize> = by_chain.into_values().flatten().collect();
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
    }

    fn try_marker_calibration(&mut self) {
        let refining = self.planes.is_some();
        let need = self.markers.next_attempt.max(if refining { MARKER_REFINE_PAIRINGS } else { MARKER_CALIBRATION_PAIRINGS });
        let waited_out = refining && self.markers.refine_frames >= MARKER_REFINE_MAX_FRAMES;
        if self.markers.per_family.iter().any(|&n| n < need) && !waited_out {
            return;
        }
        if waited_out && self.markers.per_family.iter().any(|&n| n < 2 * MARKER_CALIBRATION_PAIRINGS) {
            // Too few new lines crossed markers to refine: keep the first set.
            self.finish_refinement();
            return;
        }
        let params = CalibrationParams { baseline_mm: self.baseline_mm, ..CalibrationParams::default() };
        let started = std::time::Instant::now();
        let raw = LaserPlaneSet::calibrate_pairs(&self.markers.verified, &params, 20_000, 2 * MAX_PLANES_PER_FAMILY);
        let set = raw.prune_to_fans(planes::FAN_MAX_OFFSET_MM, planes::FAN_MAX_TILT_DEG);
        log::info!(
            "laser planes calibrated from markers: {} + {} planes per family ({} before the fan check) from {} + {} pairings in {:.1} s",
            set.family_count(-1),
            set.family_count(1),
            raw.planes.len(),
            self.markers.per_family[0],
            self.markers.per_family[1],
            started.elapsed().as_secs_f32()
        );
        // The pruned set is judged by its counts (pruning it again in `plausible_cross` would
        // judge the pruning, which is for stored sets).
        let usable = [-1i8, 1].iter().all(|&f| (MIN_PLANES_PER_FAMILY..=MAX_PLANES_PER_FAMILY).contains(&set.family_count(f)));
        if refining {
            // One refinement: kept if it knows more lines than the first set.
            let current = self.planes.as_ref().map_or(0, |p| p.planes.len());
            if usable && set.planes.len() > current {
                self.planes = Some(set);
            }
            self.finish_refinement();
            return;
        }
        if !usable {
            // More lines must cross markers first. Bounded: beyond MARKER_MAX_PAIRINGS per family
            // the older half of the pairings is dropped.
            if self.markers.per_family.iter().any(|&n| n > MARKER_MAX_PAIRINGS) {
                let half = self.markers.verified.len() / 2;
                self.markers.verified.drain(..half);
                let before = self.markers.per_family;
                self.markers.per_family = [0, 0];
                for f in &self.markers.verified {
                    for &fam in &f.families {
                        self.markers.per_family[usize::from(fam > 0)] += 1;
                    }
                }
                // The stall window counts gains: its start drops with the pairings dropped.
                for f in 0..2 {
                    let dropped = before[f] - self.markers.per_family[f];
                    self.markers.window_start[f] = self.markers.window_start[f].saturating_sub(dropped);
                }
            }
            self.markers.next_attempt = self.markers.per_family.iter().copied().min().unwrap_or(0) + MARKER_CALIBRATION_PAIRINGS / 2;
            return;
        }
        // Used at once; stored only after the refinement (a pass that ends before it calibrates
        // again next time rather than keeping a coarse set for good).
        self.planes = Some(set);
        self.markers.refine = true;
        self.markers.next_attempt = 0;
    }

    /// Ends the one refinement: the planes in use (first or refined set) go to the cache.
    fn finish_refinement(&mut self) {
        if let Some(set) = self.planes.clone() {
            // The cache was missing or rejected, else no marker calibration would have run.
            self.overwrite_cache = true;
            self.save_to_cache(&set);
        }
        self.markers = MarkerCalibration { seen: true, ..MarkerCalibration::default() };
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
            // Marker-verified pairings do not depend on the planes: the next calibration starts
            // with the ones collected so far.
            let verified = std::mem::take(&mut self.markers.verified);
            let per_family = self.markers.per_family;
            self.markers = MarkerCalibration { seen: true, verified, per_family, ..MarkerCalibration::default() };
        } else {
            self.markers.checks = 0;
            self.markers.matches = 0;
        }
    }

    /// Writes calibrated planes to the per-scanner cache (or [`PLANES_ENV`]'s file) if there is
    /// none yet or the stored ones were rejected.
    fn save_to_cache(&mut self, set: &LaserPlaneSet) {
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
    fn calibration_progress_counts_both_families_up_to_the_need() {
        let mut depth = LaserLineDepth::without_cache(Pattern::Cross);
        assert_eq!(depth.marker_calibration_progress(), None, "no markers seen");
        depth.markers.seen = true;
        assert_eq!(depth.marker_calibration_progress(), Some(0.0));
        depth.markers.per_family = [MARKER_CALIBRATION_PAIRINGS * 3, MARKER_CALIBRATION_PAIRINGS / 2];
        assert_eq!(depth.marker_calibration_progress(), Some(0.75), "the full family counts only its share");
        depth.markers.next_attempt = MARKER_CALIBRATION_PAIRINGS * 2;
        assert_eq!(depth.marker_calibration_progress(), Some((MARKER_CALIBRATION_PAIRINGS * 2 + MARKER_CALIBRATION_PAIRINGS / 2) as f32 / (4 * MARKER_CALIBRATION_PAIRINGS) as f32));
        depth.planes = Some(LaserPlaneSet::default());
        assert_eq!(depth.marker_calibration_progress(), None);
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
