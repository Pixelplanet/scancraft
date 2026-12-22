//! Retro-reflective dot detection in one 8-bit IR image.
//!
//! A marker is a compact bright disc (an ellipse under perspective) on a darker surround. The
//! detector works on local contrast rather than an absolute level, so it handles saturated dots
//! under the IR fill LED as well as unsaturated ones in the Full-field HD texture image:
//!
//! 1. candidates: pixels brighter than a large-window local mean by `min_contrast`;
//! 2. connected components (8-neighbourhood) of the candidates;
//! 3. per component: background from a ring around it, the component re-grown at half height
//!    between background and peak, then shape tests (area, elongation, fill ratio, a dark ring);
//! 4. sub-pixel centre = background-subtracted intensity centroid.
//!
//! Projector speckle (1–4 px dots), structured-light stripes and laser lines (elongated) and
//! specular glints (irregular, low fill) fail the shape tests.

use scancraft_core::RgbImage;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DetectorConfig {
    /// Minimum peak grey level of a marker.
    pub min_peak: u8,
    /// Minimum peak height above the local background, grey levels.
    pub min_contrast: f32,
    /// Half size of the local-mean window used to find candidates, px.
    pub background_radius: usize,
    /// Marker region = pixels above `background + level * (peak - background)`.
    pub level: f32,
    /// Area limits of the region at `level`, px.
    pub min_area: usize,
    pub max_area: usize,
    /// Largest major/minor axis ratio (perspective foreshortening; 3 = 70° from frontal).
    pub max_elongation: f32,
    /// Smallest region area / area of its moment ellipse (a disc is 1, a ragged glint is lower).
    pub min_fill: f32,
    /// Width of the ring outside the region used for the background estimate, px.
    pub ring_px: usize,
    /// Largest fraction of ring pixels allowed above the region threshold (rejects regions that
    /// continue outside, e.g. stripes and edges).
    pub max_bright_ring: f32,
    /// Line removal before detection, 0 = none: bright lines narrower than `2 * r + 1` px (laser
    /// lines) are found with a grey-level opening of this half size and filled from the pixels
    /// beside them (see [`remove_thin_lines`]). A line across a marker otherwise sets its peak,
    /// the region becomes the line and the marker is rejected.
    #[serde(default)]
    pub suppress_lines_px: usize,
    /// Box blur of this half size after the line removal, 0 = none. Retro-reflective markers lit
    /// weakly (POP 4 Single Line, IR fill LED at 38) are a speckle of glass beads: a threshold at
    /// half the brightest bead cuts them into ragged pieces; blurred they are solid ellipses. It
    /// also joins the beads of a broken laser line into small blobs, so it is used only where the
    /// markers need it (`MarkerTrackerConfig::single_line`).
    #[serde(default)]
    pub smooth_px: usize,
    /// Reject short laser-line pieces (only active when `suppress_lines_px > 0` and
    /// `SCANCRAFT_MARKER_LINE_PIECES` is not `keep`): drops candidates whose bright region
    /// continues outward as a narrow laser line on one or both sides, or that lie on a line found
    /// by [`remove_thin_lines`], unless the candidate is brighter than that line by
    /// [`on_line_peak_margin`](Self::on_line_peak_margin) (or saturated and clearly wider than a
    /// single crossing line). Catches widened pieces on rim steps, curved laser arcs and line
    /// crossings below `CROSSING_MIN_PEAK`.
    #[serde(default)]
    pub reject_line_pieces: bool,
    /// Suspect mode beside rejecting: the line-piece rules run as above, but a candidate they
    /// would reject is **kept** and flagged [`Marker2D::suspect`] instead of dropped (with the
    /// rule in [`DetectionTrace::suspect`]). The detections are then bit for bit those of the
    /// rules off; a suspect detection is matched, tracked and used for the pose like any other
    /// when it fits a marker already in the map, but it must not found or confirm a new map
    /// marker (the tracker enforces that). Only meaningful when the rules run (the fields above);
    /// `SCANCRAFT_MARKER_LINE_PIECES=suspect` forces it on wherever the rules run.
    #[serde(default)]
    pub suspect_line_pieces: bool,
    /// Grey levels by which a candidate attached to a laser line must exceed that line's local
    /// brightness to be kept as a real marker crossed by a line (when
    /// [`reject_line_pieces`](Self::reject_line_pieces) is true).
    #[serde(default)]
    pub on_line_peak_margin: f32,
    /// Minimum grey-level margin by which a candidate's peak must exceed the laser line level
    /// measured in the same image (`0.0` = off; only active when `suppress_lines_px > 0` and
    /// `SCANCRAFT_MARKER_LINE_PIECES` is not `keep`). Rejects disconnected laser-lit blobs such as
    /// offset segments on glue lumps and standalone curved arcs when real stickers are brighter
    /// than the diffuse laser lines (e.g. Cross Lines + Dark: stickers 162–255 vs rim/lump pieces
    /// 56–111). Capped by [`line_peak_ceiling`](Self::line_peak_ceiling).
    #[serde(default)]
    pub line_peak_margin: f32,
    /// Upper cap on the image-wide peak requirement `(laser_line_level + line_peak_margin).min(cap)`
    /// (`0.0` = uncapped). Keeps real stickers when bright reflections push the image's laser line
    /// level towards saturation.
    #[serde(default)]
    pub line_peak_ceiling: f32,
    /// Keep a round candidate with a dark ring all round that is at least this many times the
    /// local laser line level (largest of the continuing line arms' peak, the lines under the
    /// candidate and the image's line level, all measured in the original; the candidate's peak is
    /// the larger of its own and the brightest line-filled pixel inside it, see `rule_peak`), whatever the other line-piece rules say (`0.0` = off; only active
    /// with the other rules). The rules above are blind to shape and take a dim or small sticker
    /// for a line piece when its peak is under `line level + margin`; a round blob well above the
    /// lines is not a piece of a line. 1.3 is the number the owner's brief gave, not one measured
    /// against line levels (the diagnosis gives false pieces of 56-111 and stickers of 162-255,
    /// not the lines beside them); the owner tunes it on private recordings with
    /// `examples/marker_line_pieces_replay`.
    #[serde(default)]
    pub round_keep_ratio: f32,
    /// Smallest minor/major semi-axis ratio of a candidate kept by
    /// [`round_keep_ratio`](Self::round_keep_ratio). A widened line piece is stretched along its
    /// line (rim steps 1.5 x 1.1 mm = 0.73 in the synthetic sets); a sticker seen at less than
    /// ~45 degrees is rounder than this. More oblique stickers are not rescued by this rule (they
    /// go through the ordinary rules).
    #[serde(default = "default_round_keep_min_roundness")]
    pub round_keep_min_roundness: f32,
    /// A sample on the ring round a [`round_keep_ratio`](Self::round_keep_ratio) candidate
    /// counts as dark when it is under `background + level * contrast` of the candidate (the
    /// region's own threshold is 0.5). Samples sit 2.5 px (+ half the blur) outside the moment
    /// ellipse, 72 round it; one bright sample fails the ring (another blob, a line piece
    /// continuing); samples outside the image are skipped (at least 3/4 must be inside).
    #[serde(default = "default_round_keep_ring_level")]
    pub round_keep_ring_level: f32,
    /// Peak above which a sticker crossed by a bright laser line cannot exceed that line by
    /// [`on_line_peak_margin`](Self::on_line_peak_margin) (both clip near 255): such a candidate
    /// with at most two arms is still kept when wide enough
    /// ([`saturated_width_ratio`](Self::saturated_width_ratio)). 220: the image sensor's clip is 255
    /// and a line of 220+ is saturated across its middle.
    #[serde(default = "default_saturated_min_peak")]
    pub saturated_min_peak: f32,
    /// Smallest ratio of a saturated crossed candidate's minor diameter to the crossing line's
    /// width to count as a sticker and not a widened line piece (1.9: a sticker is about twice a
    /// line's 3-5 px FWHM across).
    #[serde(default = "default_saturated_width_ratio")]
    pub saturated_width_ratio: f32,
}

fn default_round_keep_min_roundness() -> f32 {
    0.7
}

fn default_round_keep_ring_level() -> f32 {
    0.4
}

fn default_saturated_min_peak() -> f32 {
    220.0
}

fn default_saturated_width_ratio() -> f32 {
    1.9
}

impl Default for DetectorConfig {
    fn default() -> Self {
        Self {
            min_peak: 60,
            min_contrast: 35.0,
            background_radius: 20,
            level: 0.5,
            min_area: 6,
            max_area: 3000,
            max_elongation: 3.0,
            min_fill: 0.7,
            ring_px: 3,
            max_bright_ring: 0.04,
            suppress_lines_px: 0,
            smooth_px: 0,
            reject_line_pieces: false,
            suspect_line_pieces: false,
            on_line_peak_margin: 0.0,
            line_peak_margin: 0.0,
            line_peak_ceiling: 0.0,
            round_keep_ratio: 0.0,
            round_keep_min_roundness: default_round_keep_min_roundness(),
            round_keep_ring_level: default_round_keep_ring_level(),
            saturated_min_peak: default_saturated_min_peak(),
            saturated_width_ratio: default_saturated_width_ratio(),
        }
    }
}

/// Environment variable for A/B checks of the short laser-line-piece rules on recorded passes
/// (read once per process): `keep` turns the rules off wherever they would run (also for passes
/// captured with them), `on` turns them on (rejecting) for passes captured without them (old
/// recordings; a pass's own setting decides otherwise, see
/// `scancraft_pipeline::marker_line_pieces_effective`), `suspect` runs them in suspect mode
/// (keep and flag instead of reject) wherever they run.
pub const LINE_PIECES_ENV: &str = "SCANCRAFT_MARKER_LINE_PIECES";

/// How the short laser-line-piece rules treat a candidate they distrust.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LinePiecesMode {
    /// Rules off: the detector as it was before them.
    #[default]
    Off,
    /// Rules on: a distrusted candidate is rejected.
    Reject,
    /// Rules on: a distrusted candidate is kept and flagged [`Marker2D::suspect`]; it is matched,
    /// tracked and used for the pose like any detection that fits a known map marker, but it must
    /// not found or confirm a new map marker.
    Suspect,
}

impl LinePiecesMode {
    /// Short name for records and tables (`off` / `reject` / `suspect`).
    pub fn name(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Reject => "reject",
            Self::Suspect => "suspect",
        }
    }

    /// Parses a mode name (case-insensitive, trimmed).
    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "off" => Some(Self::Off),
            "reject" => Some(Self::Reject),
            "suspect" => Some(Self::Suspect),
            _ => None,
        }
    }

    /// The mode a file holds (project file field and capture record): the mode name, or a boolean
    /// from before the modes (`true` = reject). Anything else was written by a newer version:
    /// off, with a warning.
    pub fn from_file(value: &serde_json::Value) -> Self {
        match value {
            serde_json::Value::Null | serde_json::Value::Bool(false) => Self::Off,
            serde_json::Value::Bool(true) => Self::Reject,
            other => other.as_str().and_then(Self::parse).unwrap_or_else(|| {
                log::warn!("unknown mode of the marker line-piece rules {other}: the rules are off for this pass");
                Self::Off
            }),
        }
    }

    /// What [`from_file`](Self::from_file) reads. The reject mode is written as `true`, which
    /// versions from before the modes understand too; they take the name `suspect` for off.
    pub fn to_file(self) -> serde_json::Value {
        match self {
            Self::Off => false.into(),
            Self::Reject => true.into(),
            Self::Suspect => self.name().into(),
        }
    }
}

/// What `SCANCRAFT_MARKER_LINE_PIECES` asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinePiecesEnv {
    /// Not set (or an unknown value): the pass's own setting decides.
    Unset,
    /// `keep`: the rules are off.
    Keep,
    /// `on`: the rules are on (rejecting) where a preset has them.
    On,
    /// `suspect`: the rules run in suspect mode (keep and flag) where a preset has them.
    Suspect,
}

impl LinePiecesEnv {
    /// Parses a value of the variable (case-insensitive, trimmed).
    pub fn parse(value: Option<&str>) -> Self {
        match value.map(|v| v.trim().to_ascii_lowercase()).as_deref() {
            Some("keep") => Self::Keep,
            Some("on") => Self::On,
            Some("suspect") => Self::Suspect,
            _ => Self::Unset,
        }
    }
    /// The override this asks for: `Some(mode)` forces that mode, `None` none.
    pub fn forced(self) -> Option<LinePiecesMode> {
        match self {
            Self::Unset => None,
            Self::Keep => Some(LinePiecesMode::Off),
            Self::On => Some(LinePiecesMode::Reject),
            Self::Suspect => Some(LinePiecesMode::Suspect),
        }
    }
}

/// The environment's setting, read once per process (the detector asks twice per frame).
pub fn line_pieces_env() -> LinePiecesEnv {
    static ENV: std::sync::OnceLock<LinePiecesEnv> = std::sync::OnceLock::new();
    *ENV.get_or_init(|| LinePiecesEnv::parse(std::env::var(LINE_PIECES_ENV).ok().as_deref()))
}

/// The raw value of the variable as read at the first use (for the capture record), if set.
pub fn line_pieces_env_value() -> Option<String> {
    static VALUE: std::sync::OnceLock<Option<String>> = std::sync::OnceLock::new();
    VALUE.get_or_init(|| std::env::var(LINE_PIECES_ENV).ok()).clone()
}

/// True when `SCANCRAFT_MARKER_LINE_PIECES=keep` is set in the environment.
pub fn keep_line_pieces_switch() -> bool {
    line_pieces_env() == LinePiecesEnv::Keep
}

/// The rule that rejected a candidate (for [`DetectionTrace`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RejectRule {
    /// The old rule: a saturated region where three or more line arms meet (a line crossing).
    OldCrossing,
    /// New rule B: the peak is under the image's laser line level + `line_peak_margin` (capped).
    LineLevel,
    /// New rule A, one or two line arms continue from the candidate and it is not clearly
    /// brighter than them.
    LineArms,
    /// New rule A, three or more arms (a crossing of lines) and not clearly brighter and wider.
    LineCrossing,
    /// New rule A, the candidate lies on a found line (no arm traced, e.g. at the image border)
    /// and is not clearly brighter than it.
    OnLine,
}

impl RejectRule {
    /// Short name for tables.
    pub fn name(self) -> &'static str {
        match self {
            Self::OldCrossing => "old-crossing",
            Self::LineLevel => "line-level",
            Self::LineArms => "line-arms",
            Self::LineCrossing => "line-crossing",
            Self::OnLine => "on-line",
        }
    }
}

/// A candidate the detector measured and did not keep.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RejectedCandidate {
    pub marker: Marker2D,
    pub rule: RejectRule,
    /// Found on the line-filled image (markers too small or oblique for the opening) and not on
    /// the opened one.
    pub filled_pass: bool,
}

/// What [`detect_markers_traced`] saw besides the markers it returns.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DetectionTrace {
    /// The image's laser line level (75th percentile of the line ridges), when measured.
    pub line_level: Option<f32>,
    /// Number of line ridge pixels the level came from is not kept; the lines found are counted:
    pub line_pixels: usize,
    /// Candidates a rule rejected (including the old crossing rule).
    pub rejected: Vec<RejectedCandidate>,
    /// Candidates a rule would have rejected and the round-with-dark-ring rule kept, with the
    /// rule (they are in the returned markers too).
    pub rescued: Vec<RejectedCandidate>,
    /// Suspect mode only: candidates a rule distrusts and that were **kept** and flagged
    /// [`Marker2D::suspect`], with the rule (they are in the returned markers too). In reject
    /// mode these are in `rejected` instead.
    #[serde(default)]
    pub suspect: Vec<RejectedCandidate>,
    /// Ring darkness check result for every returned marker, in the order returned.
    pub ring_dark: Vec<bool>,
}

/// One detected dot, in pixel coordinates of the image it was found in (pixel centres at
/// integer coordinates).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Marker2D {
    pub x: f32,
    pub y: f32,
    /// Region area at half height, px.
    pub area: f32,
    /// Semi-axes of the moment ellipse, px.
    pub major: f32,
    pub minor: f32,
    /// Peak grey level and its height above the background.
    pub peak: f32,
    pub contrast: f32,
    /// Suspect mode only: a line-piece rule distrusts this candidate (it would have been
    /// rejected; the rule is in [`DetectionTrace::suspect`]). The detection is otherwise exactly
    /// as with the rules off: matched, tracked and used for the pose like any other when it fits
    /// a marker already in the map, but it must not found or confirm a new map marker.
    #[serde(default)]
    pub suspect: bool,
}

/// Brightness, grey levels, by which a pixel must exceed the opened image to count as a line pixel.
const LINE_MIN_EXCESS: u8 = 30;
/// A piece of the line mask whose minor semi-axis is at most `r + 1.5` px is a line when its major
/// semi-axis is at least this many times that: longer than any marker the tracker accepts
/// (elongation up to 4), so the core of an oblique marker, which the opening also removes, is
/// never filled as a line.
const LINE_MIN_LENGTH_FACTOR: f64 = 4.5;

/// Minimum (`MIN`) or maximum over windows of `2r + 1` along rows (`horizontal`) or columns, by
/// doubling: windows of 2, 4, ... values, then two overlapping ones give `2r + 1` (three
/// operations per value for r = 3). Every step runs over whole rows, so it vectorises in both
/// directions. Outside the image counts as neutral (never selected).
fn running_extreme<const MIN: bool>(src: &[u8], dst: &mut [u8], w: usize, h: usize, r: usize, horizontal: bool) {
    #[inline(always)]
    fn op<const MIN: bool>(a: u8, b: u8) -> u8 {
        if MIN {
            a.min(b)
        } else {
            a.max(b)
        }
    }
    let k = 2 * r + 1;
    let neutral = if MIN { 255u8 } else { 0u8 };
    if horizontal {
        let n = w + 2 * r;
        let (mut cur, mut next) = (vec![neutral; n], vec![neutral; n]);
        for y in 0..h {
            cur.fill(neutral);
            cur[r..r + w].copy_from_slice(&src[y * w..(y + 1) * w]);
            // cur[x] = extreme of the `span` values from x.
            let mut span = 1;
            while 2 * span <= k {
                for ((o, &a), &b) in next[..n - span].iter_mut().zip(&cur[..n - span]).zip(&cur[span..]) {
                    *o = op::<MIN>(a, b);
                }
                std::mem::swap(&mut cur, &mut next);
                span *= 2;
            }
            let out = &mut dst[y * w..(y + 1) * w];
            for ((o, &a), &b) in out.iter_mut().zip(&cur[..w]).zip(&cur[k - span..k - span + w]) {
                *o = op::<MIN>(a, b);
            }
        }
    } else {
        // Padded row j holds image row j - r.
        let n = h + 2 * r;
        let mut cur = vec![neutral; n * w];
        cur[r * w..(r + h) * w].copy_from_slice(&src[..w * h]);
        let mut span = 1;
        while 2 * span <= k {
            for j in 0..n - span {
                let (head, tail) = cur.split_at_mut((j + span) * w);
                for (a, &b) in head[j * w..(j + 1) * w].iter_mut().zip(&tail[..w]) {
                    *a = op::<MIN>(*a, b);
                }
            }
            span *= 2;
        }
        for i in 0..h {
            let out = &mut dst[i * w..(i + 1) * w];
            let (a, b) = (&cur[i * w..(i + 1) * w], &cur[(i + k - span) * w..(i + k - span + 1) * w]);
            for ((o, &x), &y) in out.iter_mut().zip(a).zip(b) {
                *o = op::<MIN>(x, y);
            }
        }
    }
}

/// Grey-level opening with a `(2r+1)` square (separable minimum, then maximum). Bright
/// structures narrower than the square vanish; wider ones keep their level.
pub fn grey_opening(img: &[u8], w: usize, h: usize, r: usize) -> Vec<u8> {
    let mut a = vec![0u8; w * h];
    let mut b = vec![0u8; w * h];
    running_extreme::<true>(&img[..w * h], &mut a, w, h, r, true);
    running_extreme::<true>(&a, &mut b, w, h, r, false);
    running_extreme::<false>(&b, &mut a, w, h, r, true);
    running_extreme::<false>(&a, &mut b, w, h, r, false);
    b
}

/// The laser-line image prepared for marker detection by [`remove_thin_lines`].
pub struct LineRemoval {
    /// The opening with the lines filled: lines gone, each marker's beaded surface a flat plateau.
    pub cleaned: Vec<u8>,
    /// The original image with the lines filled: every marker keeps its own shape.
    pub filled: Vec<u8>,
    /// The line pixels that were filled.
    pub lines: Vec<bool>,
}

/// Prepares a laser-line image for marker detection: removes bright lines narrower than `2r + 1`
/// px and flattens the speckled surface of the markers.
///
/// 1. the [`grey_opening`] removes the lines and turns each marker's beaded surface into a flat
///    plateau (without it the half-height region follows single beads and the centre is noisy);
/// 2. pixels more than [`LINE_MIN_EXCESS`] above the opening form the mask. Its connected pieces
///    that are thin (minor semi-axis at most `r + 1.5` px) and longer than any accepted marker
///    ([`LINE_MIN_LENGTH_FACTOR`]), or larger than any marker the opening can
///    remove (`4 (2r+1)²` px: line grids of the cross modes), are lines;
/// 3. line pixels are filled across the line: the value is interpolated between the nearest
///    unmasked pixels along the row or the column, whichever gap is shorter, from the opening for
///    `cleaned` and from the original for `filled`. The plain opening keeps the disc's level on
///    the line just outside the rim ("ears"), which pulls the centre of a marker crossed
///    off-centre towards the line;
///
/// [`detect_markers`] finds the markers on `cleaned`, then the ones the opening removed (small or
/// oblique) on `filled`.
pub fn remove_thin_lines(img: &[u8], w: usize, h: usize, r: usize) -> LineRemoval {
    let img = &img[..w * h];
    let _s = scancraft_core::prof::span("det.opening");
    let opened = grey_opening(img, w, h, r);
    drop(_s);
    let _s = scancraft_core::prof::span("det.mask_pieces");
    let mask: Vec<bool> = img.iter().zip(&opened).map(|(&v, &o)| v.saturating_sub(o) > LINE_MIN_EXCESS).collect();
    let mut cleaned = opened.clone();
    let mut filled = img.to_vec();
    if !mask.iter().any(|&m| m) {
        return LineRemoval { cleaned, filled, lines: vec![false; w * h] };
    }

    // Sort the pieces (8-connected) into lines and the rest (marker parts, beads).
    let mut line = vec![false; w * h];
    let mut seen = vec![false; w * h];
    let mut stack: Vec<u32> = Vec::new();
    let mut piece: Vec<u32> = Vec::new();
    let max_minor = r as f64 + 1.5;
    let min_line_major = LINE_MIN_LENGTH_FACTOR * max_minor;
    let max_marker_area = 4 * (2 * r + 1) * (2 * r + 1);
    for start in 0..w * h {
        if !mask[start] || seen[start] {
            continue;
        }
        seen[start] = true;
        stack.push(start as u32);
        piece.clear();
        let (mut sx, mut sy, mut sxx, mut syy, mut sxy) = (0f64, 0f64, 0f64, 0f64, 0f64);
        while let Some(i) = stack.pop() {
            piece.push(i);
            let (xi, yi) = (i as usize % w, i as usize / w);
            // Moments only while the piece could still be a marker; past that it is a line.
            if piece.len() <= max_marker_area {
                let (x, y) = (xi as f64, yi as f64);
                sx += x;
                sy += y;
                sxx += x * x;
                syy += y * y;
                sxy += x * y;
            }
            for ny in yi.saturating_sub(1)..=(yi + 1).min(h - 1) {
                for nx in xi.saturating_sub(1)..=(xi + 1).min(w - 1) {
                    let j = ny * w + nx;
                    if mask[j] && !seen[j] {
                        seen[j] = true;
                        stack.push(j as u32);
                    }
                }
            }
        }
        let is_line = piece.len() > max_marker_area || {
            let n = piece.len() as f64;
            let (mx, my) = (sx / n, sy / n);
            let cxx = sxx / n - mx * mx + 1.0 / 12.0;
            let cyy = syy / n - my * my + 1.0 / 12.0;
            let cxy = sxy / n - mx * my;
            let (tr, det) = (cxx + cyy, cxx * cyy - cxy * cxy);
            let disc = (tr * tr / 4.0 - det).max(0.0).sqrt();
            let (l1, l2) = (tr / 2.0 + disc, (tr / 2.0 - disc).max(1e-12));
            let (major, minor) = (2.0 * l1.sqrt(), 2.0 * l2.sqrt());
            minor <= max_minor && major >= min_line_major
        };
        if is_line {
            for &i in &piece {
                line[i as usize] = true;
            }
        }
    }

    // Fill each line pixel across the line: find the gap of masked pixels around it along the
    // row and the column (each side scanned up to `MAX_GAP`, longer counts as no end), take the
    // shorter one and interpolate between its ends.
    drop(_s);
    let _s = scancraft_core::prof::span("det.fill_lines");
    const MAX_GAP: usize = 32;
    let side = |i: usize, step: isize, count: usize| -> Option<usize> {
        // Distance to the first unmasked pixel in direction `step`, at most `count` steps away.
        let mut j = i as isize;
        for d in 1..=count.min(MAX_GAP) {
            j += step;
            if !mask[j as usize] {
                return Some(d);
            }
        }
        None
    };
    for i in 0..w * h {
        if !line[i] {
            continue;
        }
        let (x, y) = (i % w, i / w);
        // (distance back, distance forward, stride) of the row and of the column.
        let row = (side(i, -1, x), side(i, 1, w - 1 - x), 1usize);
        let col = (side(i, -(w as isize), y), side(i, w as isize, h - 1 - y), w);
        let gap = |g: &(Option<usize>, Option<usize>, usize)| match g {
            (Some(a), Some(b), _) => a + b,
            (Some(a), None, _) | (None, Some(a), _) => MAX_GAP + a,
            (None, None, _) => usize::MAX,
        };
        let pick = if gap(&row) <= gap(&col) { row } else { col };
        let fill = |src: &[u8]| -> u8 {
            match pick {
                (Some(a), Some(b), stride) => {
                    let (va, vb) = (src[i - a * stride] as f32, src[i + b * stride] as f32);
                    (va + a as f32 / (a + b) as f32 * (vb - va)).round() as u8
                }
                (Some(a), None, stride) => src[i - a * stride],
                (None, Some(b), stride) => src[i + b * stride],
                (None, None, _) => opened[i],
            }
        };
        cleaned[i] = fill(&opened);
        filled[i] = fill(img);
    }
    LineRemoval { cleaned, filled, lines: line }
}

/// Two detector settings on one image (for measurements on recordings,
/// `examples/marker_line_pieces_replay`): what the old (rules off) and the new settings find, the
/// new settings' trace, and the old detections the new settings lost (no new detection within
/// 2 px). Does not look at the environment switch.
#[derive(Debug, Clone, PartialEq)]
pub struct RuleComparison {
    pub old: Vec<Marker2D>,
    pub new: Vec<Marker2D>,
    pub trace: DetectionTrace,
    pub lost: Vec<Marker2D>,
}

/// [`RuleComparison`] of `old` and `new` on `image`.
pub fn compare_rules(image: &RgbImage, old: &DetectorConfig, new: &DetectorConfig) -> RuleComparison {
    let old_found = detect_markers_inner(image, old, EnvOverride::Config, None);
    let mut trace = DetectionTrace::default();
    let new_found = detect_markers_inner(image, new, EnvOverride::Config, Some(&mut trace));
    let lost = old_found.iter().filter(|o| !new_found.iter().any(|n| (n.x - o.x).hypot(n.y - o.y) < 2.0)).copied().collect();
    RuleComparison { old: old_found, new: new_found, trace, lost }
}

/// What the environment asks of the line-piece rules on top of the config's own setting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EnvOverride {
    /// The config decides (rules off, rejecting, or suspect per its fields).
    Config,
    /// `SCANCRAFT_MARKER_LINE_PIECES=keep`: rules off whatever the config says.
    Off,
    /// `SCANCRAFT_MARKER_LINE_PIECES=suspect`: rules run in suspect mode whatever the config says.
    Suspect,
}

/// The environment's override for [`detect_markers`] and [`detect_markers_traced`].
fn env_override() -> EnvOverride {
    match line_pieces_env() {
        LinePiecesEnv::Keep => EnvOverride::Off,
        LinePiecesEnv::Suspect => EnvOverride::Suspect,
        _ => EnvOverride::Config,
    }
}

/// Detects marker dots in an 8-bit single-channel image.
pub fn detect_markers(image: &RgbImage, config: &DetectorConfig) -> Vec<Marker2D> {
    detect_markers_inner(image, config, env_override(), None)
}

/// [`detect_markers`] that also reports what the line-piece rules did (for measurements on
/// recorded passes; `marker_line_pieces_replay`). Honours `SCANCRAFT_MARKER_LINE_PIECES`
/// (`keep` off, `suspect` suspect mode).
pub fn detect_markers_traced(image: &RgbImage, config: &DetectorConfig) -> (Vec<Marker2D>, DetectionTrace) {
    let mut trace = DetectionTrace::default();
    let found = detect_markers_inner(image, config, env_override(), Some(&mut trace));
    (found, trace)
}

fn detect_markers_inner(image: &RgbImage, config: &DetectorConfig, env: EnvOverride, mut trace: Option<&mut DetectionTrace>) -> Vec<Marker2D> {
    if image.channels != 1 || image.data.len() < (image.width * image.height) as usize {
        return Vec::new();
    }
    let (w, h) = (image.width as usize, image.height as usize);
    let orig = &image.data[..w * h];
    // The blur comes after the line removal: blurred, a laser line is too wide for the opening.
    let smooth = |img: &[u8]| box_blur(img, w, h, config.smooth_px);
    if config.suppress_lines_px == 0 {
        let found = if config.smooth_px > 0 {
            let img = smooth(orig);
            detect_in(&img, &box_mean(&img, w, h, config.background_radius), w, h, config)
        } else {
            detect_in(orig, &box_mean(orig, w, h, config.background_radius), w, h, config)
        };
        if let Some(t) = trace {
            t.ring_dark = vec![true; found.len()];
        }
        return found;
    }
    let _s = scancraft_core::prof::span("det.remove_thin_lines");
    let mut removal = remove_thin_lines(orig, w, h, config.suppress_lines_px);
    drop(_s);
    let _s = scancraft_core::prof::span("det.smooth");
    if config.smooth_px > 0 {
        removal.cleaned = smooth(&removal.cleaned);
        removal.filled = smooth(&removal.filled);
    }
    drop(_s);
    let _s = scancraft_core::prof::span("det.box_mean");
    // One local mean for both passes: the two images differ only by beads and small markers,
    // which hardly move a mean over a (2 * background_radius + 1)² window.
    let mean = box_mean(&removal.cleaned, w, h, config.background_radius);
    drop(_s);
    let lines = &removal.lines;
    // The rules run when the config has them (rule A or B on) unless the environment forces them
    // off; the environment can also force suspect mode. Suspect mode runs the same rules but
    // keeps what they would reject, flagged.
    let rules_configured = config.reject_line_pieces || config.line_peak_margin > 0.0;
    let (apply_line_rules, suspect_mode) = match env {
        EnvOverride::Off => (false, false),
        EnvOverride::Suspect => (rules_configured, true),
        EnvOverride::Config => (rules_configured, config.suspect_line_pieces),
    };
    let measured_level = if trace.is_some() || (apply_line_rules && (config.line_peak_margin > 0.0 || config.round_keep_ratio > 0.0)) {
        laser_line_level(orig, lines, w, h)
    } else {
        None
    };
    let line_level = if apply_line_rules { measured_level } else { None };
    if let Some(t) = trace.as_deref_mut() {
        t.line_level = measured_level;
        t.line_pixels = lines.iter().filter(|&&l| l).count();
    }
    let verdict = |c: &Measured, img: &[u8]| -> Verdict {
        if apply_line_rules {
            laser_verdict(c, img, &removal.filled, orig, lines, w, h, config, line_level)
        } else {
            Verdict::Keep
        }
    };
    let _s = scancraft_core::prof::span("det.detect_in_cleaned");
    // A saturated region the opening kept where three or more line arms meet is a crossing of
    // lines (their union holds the opening's square), not a marker; a marker crossed by one line
    // has two arms. (Lines crossing at a shallow angle overlap over a strip with two arms and
    // are not caught; the POP 4 shows one fan of parallel lines per camera image.)
    let mut kept: Vec<Marker2D> = Vec::new();
    let mut kept_ring: Vec<bool> = Vec::new();
    for c in detect_in_measured(&removal.cleaned, &mean, w, h, config) {
        if c.marker.peak >= CROSSING_MIN_PEAK && line_arms(lines, w, h, &c.marker) >= 3 {
            if let Some(t) = trace.as_deref_mut() {
                t.rejected.push(RejectedCandidate { marker: c.marker, rule: RejectRule::OldCrossing, filled_pass: false });
            }
            continue;
        }
        // Suspect mode keeps what a rule would reject, flagged; reject mode drops it. (The old
        // crossing filter above is part of the rules-off detector and drops in every mode, so the
        // suspect list is bit for bit the rules-off list.)
        let mut suspect = false;
        match verdict(&c, &removal.cleaned) {
            Verdict::Keep => {}
            Verdict::Rescued(rule) => {
                if let Some(t) = trace.as_deref_mut() {
                    t.rescued.push(RejectedCandidate { marker: c.marker, rule, filled_pass: false });
                }
            }
            Verdict::Reject(rule) => {
                if suspect_mode {
                    suspect = true;
                    if let Some(t) = trace.as_deref_mut() {
                        t.suspect.push(RejectedCandidate { marker: c.marker, rule, filled_pass: false });
                    }
                } else {
                    if let Some(t) = trace.as_deref_mut() {
                        t.rejected.push(RejectedCandidate { marker: c.marker, rule, filled_pass: false });
                    }
                    continue;
                }
            }
        }
        if trace.is_some() {
            kept_ring.push(dark_ring_all_round(&removal.cleaned, w, h, &c, config));
        }
        kept.push(Marker2D { suspect, ..c.marker });
    }
    // Markers too small or too oblique for the opening, found on the line-filled original: ones
    // it removed are added, ones it cut down to a small piece of their middle (the original shows
    // a clearly larger region at the same place) replace that piece. Smaller regions inside a
    // marker found above are its beads and are skipped. An added one must not touch a filled line
    // (the remains of a marker that joined the line and was filled with it) and must not sit on
    // a plateau of the opening (a bead cluster of a marker the first pass missed: the markers
    // this pass is for were removed by the opening and left none).
    let primary = kept.len();
    drop(_s);
    let _s = scancraft_core::prof::span("det.detect_in_filled");
    for c in detect_in_measured(&removal.filled, &mean, w, h, config) {
        let m = c.marker;
        let near = (0..primary).find(|&i| (kept[i].x - m.x).hypot(kept[i].y - m.y) <= kept[i].major.max(m.major).max(1.5));
        let judge = |trace: &mut Option<&mut DetectionTrace>| -> Option<bool> {
            match verdict(&c, &removal.filled) {
                Verdict::Keep => Some(false),
                Verdict::Rescued(rule) => {
                    if let Some(t) = trace.as_deref_mut() {
                        t.rescued.push(RejectedCandidate { marker: m, rule, filled_pass: true });
                    }
                    Some(false)
                }
                Verdict::Reject(rule) => {
                    if suspect_mode {
                        if let Some(t) = trace.as_deref_mut() {
                            t.suspect.push(RejectedCandidate { marker: m, rule, filled_pass: true });
                        }
                        Some(true)
                    } else {
                        if let Some(t) = trace.as_deref_mut() {
                            t.rejected.push(RejectedCandidate { marker: m, rule, filled_pass: true });
                        }
                        None
                    }
                }
            }
        };
        match near {
            Some(i) if m.area > 1.2 * kept[i].area => {
                // A larger "filled" region at the place of a smaller piece found above replaces
                // it without being judged again: the piece passed the rules, so the object is a
                // marker, and the larger region only gives its true extent, peak and centre (the
                // rules would judge it on its own shape: an oblique sticker the opening cut down
                // to a round piece is not round, and keeping the cut-down piece reports a peak
                // of 45 for a sticker of 130). A suspect piece stays suspect: same object, same
                // distrust.
                kept[i] = Marker2D { suspect: kept[i].suspect, ..m };
                if trace.is_some() {
                    kept_ring[i] = dark_ring_all_round(&removal.filled, w, h, &c, config);
                }
            }
            Some(_) => {}
            None => {
                let (cx, cy) = ((m.x.round() as usize).min(w - 1), (m.y.round() as usize).min(h - 1));
                let on_plateau = removal.cleaned[cy * w + cx] as f32 - mean[cy * w + cx] >= config.min_contrast;
                if !on_plateau && !touches(lines, &removal.filled, w, h, &m) {
                    if let Some(suspect) = judge(&mut trace) {
                        kept.push(Marker2D { suspect, ..m });
                        if trace.is_some() {
                            kept_ring.push(dark_ring_all_round(&removal.filled, w, h, &c, config));
                        }
                    }
                }
            }
        }
    }
    if let Some(t) = trace {
        t.ring_dark = kept_ring;
    }
    kept
}

/// Peak (in the opened image) from which a marker with three or more line arms around it is taken
/// for a crossing of lines.
const CROSSING_MIN_PEAK: f32 = 200.0;

/// One measured candidate together with its moment-ellipse orientation (used internally by the
/// laser-line continuation check without changing [`Marker2D`]).
struct Measured {
    marker: Marker2D,
    /// Orientation of the major axis, radians from +x towards +y.
    angle: f32,
}

/// 75th percentile intensity of the centreline (ridge) pixels of the laser lines found by
/// [`remove_thin_lines`]. A line pixel counts as a ridge pixel when it is a local maximum across
/// the row or column (`>=` both neighbours and strictly `>` at least one), so the estimate tracks
/// the lines' peak brightness independently of their width (flat or Gaussian) and stays
/// insensitive to specular tails. Returns `None` when fewer than 30 ridge pixels exist (e.g.
/// lasers off).
fn laser_line_level(orig: &[u8], lines: &[bool], w: usize, h: usize) -> Option<f32> {
    const MIN_RIDGE_PIXELS: u32 = 30;
    if w < 3 || h < 3 {
        return None;
    }
    let mut hist = [0u32; 256];
    let mut count = 0u32;
    for y in 1..h - 1 {
        let row = y * w;
        for x in 1..w - 1 {
            let i = row + x;
            if !lines[i] {
                continue;
            }
            let v = orig[i];
            let (l, r) = (orig[i - 1], orig[i + 1]);
            let h_peak = v >= l && v >= r && (v > l || v > r);
            let (u, d) = (orig[i - w], orig[i + w]);
            let v_peak = v >= u && v >= d && (v > u || v > d);
            if h_peak || v_peak {
                hist[v as usize] += 1;
                count += 1;
            }
        }
    }
    if count < MIN_RIDGE_PIXELS {
        return None;
    }
    let target = (count * 3).div_ceil(4);
    let mut acc = 0u32;
    for (v, &c) in hist.iter().enumerate() {
        acc += c;
        if acc >= target {
            return Some(v as f32);
        }
    }
    Some(255.0)
}

#[derive(Clone, Copy)]
struct ContinuingArm {
    peak: f32,
    width: f32,
}

/// Finds distinct laser-line arms continuing outward from a candidate's rim in the original image.
///
/// Steps outward for 12 px beyond the candidate's ellipse boundary along 72 evenly spaced angles,
/// steering gently along the local bright ridge (so curved laser arcs are followed too) and
/// checking that the bright ridge is narrow across its tangent (laser-line width, not a bright
/// surface or neighbouring marker). A dark gap between the rim and a parallel laser line beside
/// the sticker fails at the rim check and yields no arm.
fn continuing_line_arms(orig: &[u8], lines: &[bool], w: usize, h: usize, cand: &Measured, config: &DetectorConfig) -> Vec<ContinuingArm> {
    const SAMPLES: usize = 72;
    const TRACE_STEPS: usize = 12;
    const MIN_VALID_STEPS: usize = 8;
    const MAX_GAP_STEPS: usize = 1;

    let m = &cand.marker;
    let bg = (m.peak - m.contrast).max(0.0);
    let arm_min_contrast = (0.30 * m.contrast).max(config.min_contrast);
    let max_half_width = (config.suppress_lines_px + 2).max(4);
    let a = m.major.max(1.0);
    let b = m.minor.max(1.0);
    let (sin_a, cos_a) = cand.angle.sin_cos();
    let pad = 0.5 + 0.5 * config.smooth_px as f32;
    let (ea, eb) = (a + pad, b + pad);
    let inside_ellipse = |x: f32, y: f32| -> bool {
        let (dx, dy) = (x - m.x, y - m.y);
        let (u, v) = (cos_a * dx + sin_a * dy, -sin_a * dx + cos_a * dy);
        (u / ea).powi(2) + (v / eb).powi(2) <= 1.0
    };
    let (wi, hi) = (w as i32, h as i32);

    let sample_at = |x: f32, y: f32| -> Option<(usize, u8)> {
        let (xi, yi) = (x.round() as i32, y.round() as i32);
        if xi < 0 || yi < 0 || xi >= wi || yi >= hi {
            return None;
        }
        let idx = yi as usize * w + xi as usize;
        Some((idx, orig[idx]))
    };

    let near_line_mask = |idx: usize| -> bool {
        if lines[idx] {
            return true;
        }
        let (x, y) = (idx % w, idx / w);
        (x > 0 && lines[idx - 1]) || (x + 1 < w && lines[idx + 1]) || (y > 0 && lines[idx - w]) || (y + 1 < h && lines[idx + w])
    };

    let mut rays: [Option<(usize, ContinuingArm)>; SAMPLES] = [None; SAMPLES];
    for (k, slot) in rays.iter_mut().enumerate() {
        let theta = k as f32 / SAMPLES as f32 * std::f32::consts::TAU;
        let (ds, dc) = (theta - cand.angle).sin_cos();
        let r0 = (a * b) / (b * dc).hypot(a * ds).max(1e-6);
        let dir = (theta.cos(), theta.sin());

        // Quick rim check: the continuing line must attach immediately outside the rim so an
        // unrelated parallel laser line several pixels beside a real sticker never triggers.
        let r_start = r0 + 1.0 + 0.5 * config.smooth_px as f32;
        let mut attached = false;
        for dr in [0.0f32, 1.0] {
            let (rx, ry) = (m.x + (r_start + dr) * dir.0, m.y + (r_start + dr) * dir.1);
            if inside_ellipse(rx, ry) {
                continue;
            }
            if let Some((idx, v)) = sample_at(rx, ry) {
                let on_mask = near_line_mask(idx);
                let thresh = if on_mask { config.min_contrast } else { arm_min_contrast };
                if (v as f32 - bg) >= thresh {
                    attached = true;
                    break;
                }
            }
        }
        if !attached {
            continue;
        }

        let (mut px, mut py) = (m.x + r_start * dir.0, m.y + r_start * dir.1);
        let (mut tx, mut ty) = dir;
        let mut valid = 0usize;
        let mut consec_miss = 0usize;
        let mut peaks = [0f32; TRACE_STEPS];
        let mut widths = [0f32; TRACE_STEPS];

        for step in 0..TRACE_STEPS {
            let (qx, qy) = if step == 0 { (px, py) } else { (px + tx, py + ty) };
            let (nx, ny) = (-ty, tx);
            let mut best: Option<(f32, f32, usize, u8, f32)> = None;
            for d in [-1.5f32, -0.75, 0.0, 0.75, 1.5] {
                let (cx, cy) = (qx + d * nx, qy + d * ny);
                if inside_ellipse(cx, cy) {
                    continue;
                }
                let Some((idx, v)) = sample_at(cx, cy) else { continue };
                let better = match best {
                    None => true,
                    Some((_, _, _, bv, bd)) => v > bv || (v == bv && d.abs() < bd),
                };
                if better {
                    best = Some((cx, cy, idx, v, d.abs()));
                }
            }
            let Some((bx, by, bidx, bv, _)) = best else { break };
            let on_mask = near_line_mask(bidx);
            let thresh = if on_mask { config.min_contrast } else { arm_min_contrast };
            if (bv as f32 - bg) < thresh {
                consec_miss += 1;
                if consec_miss > MAX_GAP_STEPS {
                    break;
                }
                (px, py) = (qx, qy);
                continue;
            }

            // Transverse width across the ridge: a laser line drops below half height within
            // `max_half_width` pixels on both sides (unlike a bright background or nearby marker).
            let half = bg + 0.5 * (bv as f32 - bg);
            let scan_side = |sign: f32| -> (usize, bool) {
                for s in 1..=(max_half_width + 1) {
                    match sample_at(bx + sign * s as f32 * nx, by + sign * s as f32 * ny) {
                        None => return (s - 1, false),
                        Some((_, v)) if (v as f32) < half => return (s - 1, true),
                        Some(_) => {}
                    }
                }
                (max_half_width + 1, false)
            };
            let (hw_pos, drop_pos) = scan_side(1.0);
            let (hw_neg, drop_neg) = scan_side(-1.0);
            let narrow = (drop_pos && drop_neg && hw_pos <= max_half_width && hw_neg <= max_half_width)
                || (on_mask && ((drop_pos && hw_pos <= max_half_width) || (drop_neg && hw_neg <= max_half_width)));
            if !narrow {
                consec_miss += 1;
                if consec_miss > MAX_GAP_STEPS {
                    break;
                }
                (px, py) = (qx, qy);
                continue;
            }

            consec_miss = 0;
            peaks[valid] = bv as f32;
            widths[valid] = (1 + hw_pos.min(max_half_width) + hw_neg.min(max_half_width)) as f32;
            valid += 1;

            if step > 0 {
                let (dx, dy) = (bx - px, by - py);
                let len = dx.hypot(dy);
                if len > 0.25 {
                    let (ntx, nty) = (0.7 * tx + 0.3 * (dx / len), 0.7 * ty + 0.3 * (dy / len));
                    let nlen = ntx.hypot(nty);
                    if nlen > 1e-6 {
                        let (ux, uy) = (ntx / nlen, nty / nlen);
                        // Stay within 60° of the initial outward direction so we follow smooth
                        // laser arcs without curling back around the candidate's rim.
                        if ux * dir.0 + uy * dir.1 > 0.5 {
                            (tx, ty) = (ux, uy);
                        }
                    }
                }
            }
            (px, py) = (bx, by);
        }

        if valid >= MIN_VALID_STEPS {
            peaks[..valid].sort_by(|x, y| x.total_cmp(y));
            widths[..valid].sort_by(|x, y| x.total_cmp(y));
            *slot = Some((valid, ContinuingArm { peak: peaks[valid / 2], width: widths[valid / 2] }));
        }
    }

    // Cluster contiguous qualifying angles around the circle into distinct arms.
    let mut arms = Vec::new();
    let mut visited = [false; SAMPLES];
    for start in 0..SAMPLES {
        if rays[start].is_none() || visited[start] {
            continue;
        }
        // Only start a cluster at a rising edge (or at 0 if every angle qualified).
        if rays[(start + SAMPLES - 1) % SAMPLES].is_some() && start > 0 {
            continue;
        }
        let mut best: Option<(usize, ContinuingArm)> = None;
        let mut idx = start;
        while !visited[idx] {
            let Some((steps, arm)) = rays[idx] else { break };
            visited[idx] = true;
            if best.is_none_or(|(bs, ba)| steps > bs || (steps == bs && arm.peak > ba.peak)) {
                best = Some((steps, arm));
            }
            idx = (idx + 1) % SAMPLES;
        }
        if let Some((_, arm)) = best {
            arms.push(arm);
        }
    }
    arms
}

/// Checks whether a candidate overlaps or immediately borders a line found by [`remove_thin_lines`]
/// (fallback for candidates right at the image border where an arm is truncated before 8 px).
/// Returns the 75th-percentile original intensity of the local line pixels when at least 3 line
/// pixels fall inside the candidate's ellipse expanded by 2.5 px.
fn local_masked_line_peak(orig: &[u8], lines: &[bool], w: usize, h: usize, cand: &Measured) -> Option<f32> {
    let m = &cand.marker;
    let a = m.major.max(1.0) + 2.5;
    let b = m.minor.max(1.0) + 2.5;
    let r = a.ceil() as i32;
    let (cx, cy) = (m.x.round() as i32, m.y.round() as i32);
    let (s, c) = cand.angle.sin_cos();
    let mut hits = 0usize;
    for y in (cy - r).max(0)..=(cy + r).min(h as i32 - 1) {
        for x in (cx - r).max(0)..=(cx + r).min(w as i32 - 1) {
            if !lines[y as usize * w + x as usize] {
                continue;
            }
            let (dx, dy) = (x as f32 - m.x, y as f32 - m.y);
            let (u, v) = (c * dx + s * dy, -s * dx + c * dy);
            if (u / a).powi(2) + (v / b).powi(2) <= 1.0 {
                hits += 1;
            }
        }
    }
    if hits < 3 {
        return None;
    }
    let sample_r = (m.major + 8.0).ceil() as i32;
    let mut vals = Vec::new();
    for y in (cy - sample_r).max(0)..=(cy + sample_r).min(h as i32 - 1) {
        for x in (cx - sample_r).max(0)..=(cx + sample_r).min(w as i32 - 1) {
            let idx = y as usize * w + x as usize;
            if lines[idx] && (x as f32 - m.x).hypot(y as f32 - m.y) <= m.major + 8.0 {
                vals.push(orig[idx]);
            }
        }
    }
    if vals.is_empty() {
        return None;
    }
    vals.sort_unstable();
    Some(vals[(vals.len() * 3) / 4] as f32)
}

/// What the line-piece rules say about one candidate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Verdict {
    Keep,
    /// A rule would reject it, but it is round with a dark ring all round and far above the
    /// local line level ([`DetectorConfig::round_keep_ratio`]).
    Rescued(RejectRule),
    Reject(RejectRule),
}

/// Applies the laser-mode plausibility rules to one detected candidate (`img`: the image it was
/// measured on, the opened one or the line-filled one).
///
/// 1. **Image-wide brightness plausibility** (`line_peak_margin > 0`): when laser lines are present
///    in the frame, the candidate's peak must exceed `laser_line_level + line_peak_margin` (capped
///    by `line_peak_ceiling`). Rejects disconnected laser-lit blobs (offset segments on glue lumps,
///    standalone curved arcs) without touching real retro-reflective stickers.
/// 2. **Short line-piece continuation / on-line rule** (`reject_line_pieces`): rejects candidates
///    whose bright region continues outward as a narrow laser line (or that overlap `lines` near
///    the image border) unless they are at least `on_line_peak_margin` brighter than that line (or
///    saturated and clearly wider than a single crossing line, with at most two arms).
/// 3. **Round with a dark ring** (`round_keep_ratio > 0`): a candidate the rules above reject is
///    kept when it is round, has a dark ring all round and its peak is at least `round_keep_ratio`
///    times the local line level. This never rejects anything.
#[allow(clippy::too_many_arguments)]
fn laser_verdict(cand: &Measured, img: &[u8], filled: &[u8], orig: &[u8], lines: &[bool], w: usize, h: usize, config: &DetectorConfig, line_level: Option<f32>) -> Verdict {
    let m = &Marker2D { peak: rule_peak(cand, filled, w, h), ..cand.marker };
    let mut reference: Option<f32> = line_level;
    let mut rejected: Option<RejectRule> = None;
    if config.line_peak_margin > 0.0 {
        if let Some(level) = line_level {
            let mut required = level + config.line_peak_margin;
            if config.line_peak_ceiling > 0.0 {
                required = required.min(config.line_peak_ceiling);
            }
            if m.peak < required {
                rejected = Some(RejectRule::LineLevel);
            }
        }
    }
    if config.reject_line_pieces && (rejected.is_none() || config.round_keep_ratio > 0.0) {
        let arms = continuing_line_arms(orig, lines, w, h, cand, config);
        if !arms.is_empty() {
            let arm_peak = arms.iter().map(|a| a.peak).fold(0.0f32, f32::max);
            reference = Some(reference.map_or(arm_peak, |r| r.max(arm_peak)));
            if rejected.is_none() {
                let arm_width = arms.iter().map(|a| a.width).sum::<f32>() / arms.len() as f32;
                let clearly_brighter = m.peak >= arm_peak + config.on_line_peak_margin;
                let wide_enough = 2.0 * m.minor >= config.saturated_width_ratio * arm_width;
                if arms.len() >= 3 {
                    // Line crossing (3+ arms): reject unless it is both far brighter and clearly
                    // wider than the crossing lines (a real sticker that happens to sit on a
                    // crossing of two diffuse lines).
                    if !(clearly_brighter && wide_enough) {
                        rejected = Some(RejectRule::LineCrossing);
                    }
                } else {
                    let saturated_wide = m.peak >= config.saturated_min_peak && wide_enough;
                    if !(clearly_brighter || saturated_wide) {
                        rejected = Some(RejectRule::LineArms);
                    }
                }
            }
        } else if let Some(local_peak) = local_masked_line_peak(orig, lines, w, h, cand) {
            reference = Some(reference.map_or(local_peak, |r| r.max(local_peak)));
            if rejected.is_none() {
                let clearly_brighter = m.peak >= local_peak + config.on_line_peak_margin;
                let nominal_width = (config.suppress_lines_px as f32 + 1.5).max(3.5);
                let saturated_wide = m.peak >= config.saturated_min_peak
                    && line_arms(lines, w, h, m) < 3
                    && 2.0 * m.minor >= config.saturated_width_ratio * nominal_width;
                if !(clearly_brighter || saturated_wide) {
                    rejected = Some(RejectRule::OnLine);
                }
            }
        }
    }
    let Some(rule) = rejected else { return Verdict::Keep };
    if config.round_keep_ratio > 0.0 {
        if let Some(level) = reference {
            if m.peak >= config.round_keep_ratio * level
                && m.minor >= config.round_keep_min_roundness * m.major
                && dark_ring_all_round(img, w, h, cand, config)
            {
                return Verdict::Rescued(rule);
            }
        }
    }
    Verdict::Reject(rule)
}

/// The peak the line-piece rules compare with the laser line levels: the larger of the
/// candidate's own peak and the brightest pixel of the line-filled image inside its moment
/// ellipse. The candidate's own peak is measured on the opened image, which understates a small
/// sticker: one about as wide as the opening (1.5-1.6 mm at 300 mm = 8 px against the 7 px
/// square) is eroded (a disc of grey 220 and 8 px diameter measured ~100 and was rejected by the
/// line level); the line-filled image keeps it whole and has the laser lines removed. (The
/// original image is not used: a line piece on a bright line would take the line's peak.) A
/// sticker with a line through its middle still loses the core under the line in both images:
/// 1.5-2 mm stickers crossed by a line stay at the grey the old detector measured.
fn rule_peak(cand: &Measured, orig: &[u8], w: usize, h: usize) -> f32 {
    let m = &cand.marker;
    let (a, b) = (m.major.max(1.0), m.minor.max(1.0));
    let (sin_a, cos_a) = cand.angle.sin_cos();
    let r = a.ceil() as i32 + 1;
    let (cx, cy) = (m.x.round() as i32, m.y.round() as i32);
    let mut peak = m.peak;
    for y in (cy - r).max(0)..=(cy + r).min(h as i32 - 1) {
        for x in (cx - r).max(0)..=(cx + r).min(w as i32 - 1) {
            let (dx, dy) = (x as f32 - m.x, y as f32 - m.y);
            let (u, v) = (cos_a * dx + sin_a * dy, -sin_a * dx + cos_a * dy);
            if (u / a).powi(2) + (v / b).powi(2) <= 1.0 {
                peak = peak.max(orig[y as usize * w + x as usize] as f32);
            }
        }
    }
    peak
}

/// Whether the ring just outside the candidate's moment ellipse is dark all round: 72 samples
/// 2.5 px (+ half the blur) beyond the ellipse, each under
/// `background + round_keep_ring_level * contrast`. Samples outside the image are skipped (a
/// marker at the image border keeps its ring if at least 3/4 of it is inside).
fn dark_ring_all_round(img: &[u8], w: usize, h: usize, cand: &Measured, config: &DetectorConfig) -> bool {
    const SAMPLES: usize = 72;
    let m = &cand.marker;
    let limit = (m.peak - m.contrast) + config.round_keep_ring_level * m.contrast;
    let gap = 2.5 + 0.5 * config.smooth_px as f32;
    let (a, b) = (m.major.max(1.0) + gap, m.minor.max(1.0) + gap);
    let (sin_a, cos_a) = cand.angle.sin_cos();
    let (mut inside, mut dark) = (0usize, 0usize);
    for k in 0..SAMPLES {
        let t = k as f32 / SAMPLES as f32 * std::f32::consts::TAU;
        let (u, v) = (a * t.cos(), b * t.sin());
        let (x, y) = ((m.x + cos_a * u - sin_a * v).round(), (m.y + sin_a * u + cos_a * v).round());
        if x < 0.0 || y < 0.0 || x as usize >= w || y as usize >= h {
            continue;
        }
        inside += 1;
        if (img[y as usize * w + x as usize] as f32) < limit {
            dark += 1;
        }
    }
    inside * 4 >= SAMPLES * 3 && dark == inside
}

/// Number of separate runs of line pixels on a circle just outside the marker.
fn line_arms(lines: &[bool], w: usize, h: usize, m: &Marker2D) -> usize {
    const SAMPLES: usize = 72;
    let radius = m.major + 3.0;
    let on: Vec<bool> = (0..SAMPLES)
        .map(|k| {
            let t = k as f32 / SAMPLES as f32 * std::f32::consts::TAU;
            let (x, y) = ((m.x + radius * t.cos()).round(), (m.y + radius * t.sin()).round());
            x >= 0.0 && y >= 0.0 && (x as usize) < w && (y as usize) < h && lines[y as usize * w + x as usize]
        })
        .collect();
    (0..SAMPLES).filter(|&k| on[k] && !on[(k + SAMPLES - 1) % SAMPLES]).count()
}

/// Whether a filled line pixel borders the marker's region: within its major semi-axis + 1.5 px
/// of the centre, with a non-line neighbour at half height or above in `img`.
fn touches(lines: &[bool], img: &[u8], w: usize, h: usize, m: &Marker2D) -> bool {
    let r = m.major + 1.5;
    let half = m.peak - 0.5 * m.contrast;
    let (x0, x1) = ((m.x - r).floor().max(0.0) as usize, ((m.x + r).ceil() as usize).min(w - 1));
    let (y0, y1) = ((m.y - r).floor().max(0.0) as usize, ((m.y + r).ceil() as usize).min(h - 1));
    (y0..=y1).any(|y| {
        (x0..=x1).any(|x| {
            lines[y * w + x]
                && (x as f32 - m.x).hypot(y as f32 - m.y) <= r
                && (y.saturating_sub(1)..=(y + 1).min(h - 1))
                    .any(|ny| (x.saturating_sub(1)..=(x + 1).min(w - 1)).any(|nx| !lines[ny * w + nx] && img[ny * w + nx] as f32 >= half))
        })
    })
}

/// [`detect_markers`] on one prepared image with its local mean ([`box_mean`]).
fn detect_in(img: &[u8], mean: &[f32], w: usize, h: usize, config: &DetectorConfig) -> Vec<Marker2D> {
    detect_in_measured(img, mean, w, h, config).into_iter().map(|c| c.marker).collect()
}

fn detect_in_measured(img: &[u8], mean: &[f32], w: usize, h: usize, config: &DetectorConfig) -> Vec<Measured> {
    let candidate: Vec<bool> = img
        .iter()
        .zip(mean)
        .map(|(&v, &m)| v >= config.min_peak && v as f32 - m >= config.min_contrast)
        .collect();

    let mut label = vec![u32::MAX; w * h];
    let mut stack = Vec::new();
    let mut markers = Vec::new();
    let mut next = 0u32;
    for start in 0..w * h {
        if !candidate[start] || label[start] != u32::MAX {
            continue;
        }
        // Flood fill one candidate component, keeping its bounding box.
        let id = next;
        next += 1;
        label[start] = id;
        stack.push(start);
        let (mut x0, mut y0, mut x1, mut y1) = (w, h, 0, 0);
        let mut count = 0usize;
        while let Some(i) = stack.pop() {
            let (x, y) = (i % w, i / w);
            count += 1;
            x0 = x0.min(x);
            x1 = x1.max(x);
            y0 = y0.min(y);
            y1 = y1.max(y);
            for (dx, dy) in [(-1i32, -1i32), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)] {
                let (nx, ny) = (x as i32 + dx, y as i32 + dy);
                if nx < 0 || ny < 0 || nx >= w as i32 || ny >= h as i32 {
                    continue;
                }
                let j = ny as usize * w + nx as usize;
                if candidate[j] && label[j] == u32::MAX {
                    label[j] = id;
                    stack.push(j);
                }
            }
        }
        if count > config.max_area * 2 {
            continue;
        }
        if let Some(m) = measure(img, w, h, (x0, y0, x1, y1), config) {
            markers.push(m);
        }
    }
    // Two candidate components can describe the same dot (e.g. a saturated core split by noise).
    markers.sort_by(|a, b| b.marker.area.total_cmp(&a.marker.area));
    let mut kept: Vec<Measured> = Vec::with_capacity(markers.len());
    for m in markers {
        if kept.iter().all(|k| (k.marker.x - m.marker.x).hypot(k.marker.y - m.marker.y) > k.marker.major.max(1.5)) {
            kept.push(m);
        }
    }
    kept
}

/// Re-segments a candidate component at half height and applies the shape tests.
fn measure(img: &[u8], w: usize, h: usize, bbox: (usize, usize, usize, usize), c: &DetectorConfig) -> Option<Measured> {
    let (bx0, by0, bx1, by1) = bbox;
    // Search window: the candidate box plus a margin for the half-height region and the ring.
    let margin = c.ring_px + 3 + (bx1 - bx0).max(by1 - by0) / 2;
    let x0 = bx0.saturating_sub(margin);
    let y0 = by0.saturating_sub(margin);
    let x1 = (bx1 + margin).min(w - 1);
    let y1 = (by1 + margin).min(h - 1);

    // Peak inside the candidate box.
    let (mut peak, mut px, mut py) = (0u8, bx0, by0);
    for y in by0..=by1 {
        for x in bx0..=bx1 {
            if img[y * w + x] > peak {
                (peak, px, py) = (img[y * w + x], x, y);
            }
        }
    }

    // Background: ring just outside the candidate box (robust lower half mean).
    let ring_inner = 2;
    let mut ring = Vec::new();
    for y in y0..=y1 {
        for x in x0..=x1 {
            let dx = (x as i64 - (bx0 as i64 - ring_inner)).min((bx1 as i64 + ring_inner) - x as i64);
            let dy = (y as i64 - (by0 as i64 - ring_inner)).min((by1 as i64 + ring_inner) - y as i64);
            let inside = dx >= 0 && dy >= 0;
            let outer = (x as i64) >= bx0 as i64 - ring_inner - c.ring_px as i64
                && (x as i64) <= bx1 as i64 + ring_inner + c.ring_px as i64
                && (y as i64) >= by0 as i64 - ring_inner - c.ring_px as i64
                && (y as i64) <= by1 as i64 + ring_inner + c.ring_px as i64;
            if !inside && outer {
                ring.push(img[y * w + x]);
            }
        }
    }
    if ring.len() < 8 {
        return None;
    }
    ring.sort_unstable();
    let low = &ring[..ring.len().div_ceil(2)];
    let bg = low.iter().map(|&v| v as f32).sum::<f32>() / low.len() as f32;
    let contrast = peak as f32 - bg;
    if contrast < c.min_contrast {
        return None;
    }
    let thresh = bg + c.level * contrast;
    let bright_ring = ring.iter().filter(|&&v| v as f32 >= thresh).count() as f32 / ring.len() as f32;
    if bright_ring > c.max_bright_ring {
        return None;
    }

    // Region at half height connected to the peak, within the window.
    let ww = x1 - x0 + 1;
    let wh = y1 - y0 + 1;
    let mut inside = vec![false; ww * wh];
    let mut stack = vec![(px, py)];
    inside[(py - y0) * ww + (px - x0)] = true;
    let mut touches_border = false;
    let (mut n, mut sx, mut sy) = (0f64, 0f64, 0f64);
    let (mut sxx, mut syy, mut sxy) = (0f64, 0f64, 0f64);
    while let Some((x, y)) = stack.pop() {
        n += 1.0;
        sx += x as f64;
        sy += y as f64;
        sxx += (x * x) as f64;
        syy += (y * y) as f64;
        sxy += (x * y) as f64;
        if x == x0 || y == y0 || x == x1 || y == y1 {
            touches_border = true;
        }
        for (dx, dy) in [(-1i32, 0i32), (1, 0), (0, -1), (0, 1)] {
            let (nx, ny) = (x as i32 + dx, y as i32 + dy);
            if nx < x0 as i32 || ny < y0 as i32 || nx > x1 as i32 || ny > y1 as i32 {
                continue;
            }
            let (nx, ny) = (nx as usize, ny as usize);
            let k = (ny - y0) * ww + (nx - x0);
            if !inside[k] && img[ny * w + nx] as f32 >= thresh {
                inside[k] = true;
                stack.push((nx, ny));
            }
        }
    }
    if touches_border || (n as usize) < c.min_area || (n as usize) > c.max_area {
        return None;
    }
    let (mx, my) = (sx / n, sy / n);
    // Binary second moments (+1/12 for the pixel extent) -> ellipse semi-axes a = 2 sqrt(lambda).
    let cxx = sxx / n - mx * mx + 1.0 / 12.0;
    let cyy = syy / n - my * my + 1.0 / 12.0;
    let cxy = sxy / n - mx * my;
    let tr = cxx + cyy;
    let det = cxx * cyy - cxy * cxy;
    let disc = (tr * tr / 4.0 - det).max(0.0).sqrt();
    let (l1, l2) = (tr / 2.0 + disc, (tr / 2.0 - disc).max(1e-9));
    let (major, minor) = (2.0 * l1.sqrt(), 2.0 * l2.sqrt());
    if major / minor > c.max_elongation as f64 {
        return None;
    }
    let fill = n / (std::f64::consts::PI * major * minor);
    if fill < c.min_fill as f64 {
        return None;
    }

    // Sub-pixel centre: background-subtracted intensity centroid over the region grown by one
    // pixel (captures the anti-aliased rim).
    let (mut sw, mut swx, mut swy) = (0f64, 0f64, 0f64);
    for y in y0..=y1 {
        for x in x0..=x1 {
            let near = (-1i32..=1).any(|dy| {
                (-1i32..=1).any(|dx| {
                    let (nx, ny) = (x as i32 + dx, y as i32 + dy);
                    nx >= x0 as i32
                        && ny >= y0 as i32
                        && nx <= x1 as i32
                        && ny <= y1 as i32
                        && inside[(ny as usize - y0) * ww + (nx as usize - x0)]
                })
            });
            if !near {
                continue;
            }
            let v = (img[y * w + x] as f64 - bg as f64).max(0.0);
            sw += v;
            swx += v * x as f64;
            swy += v * y as f64;
        }
    }
    if sw <= 0.0 {
        return None;
    }
    let _ = wh;
    let angle = (0.5 * (2.0 * cxy).atan2(cxx - cyy)) as f32;
    Some(Measured {
        marker: Marker2D {
            x: (swx / sw) as f32,
            y: (swy / sw) as f32,
            area: n as f32,
            major: major as f32,
            minor: minor as f32,
            peak: peak as f32,
            contrast,
            suspect: false,
        },
        angle,
    })
}

/// Mean over a (2r+1)^2 window, clamped at the borders, via an integral image.
/// Box blur of half size `r` (window clipped at the borders), rounded: [`box_mean`] as `u8`,
/// with running row and column sums instead of an integral image (about 4x less memory traffic
/// on the 1280x1024 raw pairs, where it runs twice per image).
fn box_blur(img: &[u8], w: usize, h: usize, r: usize) -> Vec<u8> {
    let span = |i: usize, n: usize| ((i + r).min(n - 1) - i.saturating_sub(r) + 1) as u32;
    // Horizontal sums per row.
    let mut rows = vec![0u32; w * h];
    for y in 0..h {
        let (src, dst) = (&img[y * w..(y + 1) * w], &mut rows[y * w..(y + 1) * w]);
        let mut sum: u32 = src[..(r + 1).min(w)].iter().map(|&v| v as u32).sum();
        for x in 0..w {
            dst[x] = sum;
            if x + r + 1 < w {
                sum += src[x + r + 1] as u32;
            }
            if x >= r {
                sum -= src[x - r] as u32;
            }
        }
    }
    // Vertical running sums of the row sums.
    let mut out = vec![0u8; w * h];
    let mut cols = vec![0u32; w];
    for y in 0..(r + 1).min(h) {
        for (c, v) in cols.iter_mut().zip(&rows[y * w..(y + 1) * w]) {
            *c += v;
        }
    }
    let wx: Vec<u32> = (0..w).map(|x| span(x, w)).collect();
    for y in 0..h {
        let n = span(y, h);
        for x in 0..w {
            let count = wx[x] * n;
            out[y * w + x] = ((cols[x] + count / 2) / count) as u8;
        }
        if y + r + 1 < h {
            for (c, v) in cols.iter_mut().zip(&rows[(y + r + 1) * w..(y + r + 2) * w]) {
                *c += v;
            }
        }
        if y >= r {
            for (c, v) in cols.iter_mut().zip(&rows[(y - r) * w..(y - r + 1) * w]) {
                *c -= v;
            }
        }
    }
    out
}

fn box_mean(img: &[u8], w: usize, h: usize, r: usize) -> Vec<f32> {
    let stride = w + 1;
    let mut integral = vec![0u32; stride * (h + 1)];
    for y in 0..h {
        let mut row = 0u32;
        let (above, this) = integral.split_at_mut((y + 1) * stride);
        let above = &above[y * stride + 1..];
        for ((cell, &up), &v) in this[1..stride].iter_mut().zip(above).zip(&img[y * w..(y + 1) * w]) {
            row += v as u32;
            *cell = up + row;
        }
    }
    let mut out = vec![0f32; w * h];
    // The columns whose whole window lies inside the image have one area: there the four corner
    // sums are plain contiguous slices, and a loop over them vectorises (the same integer sum and
    // the same f32 division as the edge columns below, so the result is bit for bit the same).
    let (inner_a, inner_b) = (r.min(w), w.saturating_sub(r).max(r.min(w)));
    for y in 0..h {
        let (ya, yb) = (y.saturating_sub(r), (y + r + 1).min(h));
        let (top, bottom) = (&integral[ya * stride..(ya + 1) * stride], &integral[yb * stride..(yb + 1) * stride]);
        let row = &mut out[y * w..(y + 1) * w];
        let mean_at = |x: usize| -> f32 {
            let (xa, xb) = (x.saturating_sub(r), (x + r + 1).min(w));
            let s = bottom[xb] + top[xa] - top[xb] - bottom[xa];
            s as f32 / ((yb - ya) * (xb - xa)) as f32
        };
        for x in (0..inner_a).chain(inner_b..w) {
            row[x] = mean_at(x);
        }
        if inner_b > inner_a {
            let area = ((yb - ya) * (2 * r + 1)) as f32;
            let n = inner_b - inner_a;
            let (x0, x1) = (inner_a - r, inner_a + r + 1);
            let (b_lo, b_hi) = (&bottom[x0..x0 + n], &bottom[x1..x1 + n]);
            let (t_lo, t_hi) = (&top[x0..x0 + n], &top[x1..x1 + n]);
            for ((o, (bl, bh)), (tl, th)) in row[inner_a..inner_b].iter_mut().zip(b_lo.iter().zip(b_hi)).zip(t_lo.iter().zip(t_hi)) {
                *o = (bh + tl - th - bl) as f32 / area;
            }
        }
    }
    out
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// Renders an anti-aliased bright ellipse (semi-axes a, b, rotated by `angle`) into `img`,
    /// with 4x4 supersampling.
    pub fn draw_ellipse(img: &mut RgbImage, cx: f32, cy: f32, a: f32, b: f32, angle: f32, level: f32) {
        let (w, h) = (img.width as i32, img.height as i32);
        let r = a.max(b).ceil() as i32 + 2;
        let (s, c) = angle.sin_cos();
        for y in (cy as i32 - r)..=(cy as i32 + r) {
            for x in (cx as i32 - r)..=(cx as i32 + r) {
                if x < 0 || y < 0 || x >= w || y >= h {
                    continue;
                }
                let mut cover = 0.0;
                for sy in 0..4 {
                    for sx in 0..4 {
                        let px = x as f32 + (sx as f32 + 0.5) / 4.0 - 0.5 - cx;
                        let py = y as f32 + (sy as f32 + 0.5) / 4.0 - 0.5 - cy;
                        let u = c * px + s * py;
                        let v = -s * px + c * py;
                        if (u / a).powi(2) + (v / b).powi(2) <= 1.0 {
                            cover += 1.0 / 16.0;
                        }
                    }
                }
                let i = (y * w + x) as usize;
                let base = img.data[i] as f32;
                img.data[i] = (base + cover * (level - base)).round().clamp(0.0, 255.0) as u8;
            }
        }
    }

    pub fn blank(w: u32, h: u32, value: u8) -> RgbImage {
        RgbImage { width: w, height: h, channels: 1, data: vec![value; (w * h) as usize] }
    }

    /// Deterministic pseudo-random generator for tests.
    pub struct Lcg(pub u64);
    impl Lcg {
        pub fn next_f32(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((self.0 >> 33) as f32) / (1u64 << 31) as f32
        }
    }

    #[test]
    fn finds_discs_with_subpixel_centres() {
        let mut img = blank(200, 120, 30);
        let truth = [(40.3f32, 30.7f32, 6.0f32, 6.0f32, 0.0f32), (120.6, 60.2, 9.0, 4.5, 0.6), (170.1, 95.9, 3.0, 3.0, 0.0)];
        for &(x, y, a, b, t) in &truth {
            draw_ellipse(&mut img, x, y, a, b, t, 255.0);
        }
        let found = detect_markers(&img, &DetectorConfig::default());
        assert_eq!(found.len(), 3, "{found:?}");
        for &(x, y, a, b, _) in &truth {
            let m = found.iter().min_by(|p, q| (p.x - x).hypot(p.y - y).total_cmp(&(q.x - x).hypot(q.y - y))).unwrap();
            assert!((m.x - x).hypot(m.y - y) < 0.05, "centre {m:?} vs ({x}, {y})");
            assert!((m.major - a.max(b)).abs() < 0.6 && (m.minor - a.min(b)).abs() < 0.6, "axes {m:?}");
        }
    }

    /// The detector limits the tracker uses for raw laser-line pairs.
    fn raw_pair_limits() -> DetectorConfig {
        DetectorConfig { suppress_lines_px: 3, min_peak: 25, min_contrast: 15.0, max_bright_ring: 0.1, max_elongation: 4.0, ..DetectorConfig::default() }
    }

    /// Draws a saturated laser line `width` px wide through (x, y) with the given slope (x per row).
    fn draw_line(img: &mut RgbImage, x: f32, y: f32, slope: f32, width: usize) {
        let w = img.width as usize;
        for row in 0..img.height as usize {
            let cx = x + slope * (row as f32 - y);
            let x0 = (cx - width as f32 / 2.0).round() as i64;
            for dx in 0..width as i64 {
                if (0..w as i64).contains(&(x0 + dx)) {
                    img.data[row * w + (x0 + dx) as usize] = 255;
                }
            }
        }
    }

    /// Draws a saturated laser line `width` px high through (x, y) with the given slope (y per
    /// column): a line along the rows.
    fn draw_hline(img: &mut RgbImage, x: f32, y: f32, slope: f32, width: usize) {
        let (w, h) = (img.width as usize, img.height as usize);
        for col in 0..w {
            let cy = y + slope * (col as f32 - x);
            let y0 = (cy - width as f32 / 2.0).round() as i64;
            for dy in 0..width as i64 {
                if (0..h as i64).contains(&(y0 + dy)) {
                    img.data[(y0 + dy) as usize * w + col] = 255;
                }
            }
        }
    }

    /// Draws a saturated line `width` px wide through (x, y) at `angle` rad, over the whole image.
    fn draw_line_at(img: &mut RgbImage, x: f32, y: f32, angle: f32, width: f32) {
        let (w, h) = (img.width as usize, img.height as usize);
        let (nx, ny) = (-angle.sin(), angle.cos());
        for py in 0..h {
            for px in 0..w {
                if ((px as f32 - x) * nx + (py as f32 - y) * ny).abs() <= width / 2.0 {
                    img.data[py * w + px] = 255;
                }
            }
        }
    }

    fn nearest(found: &[Marker2D], x: f32, y: f32) -> Option<&Marker2D> {
        found.iter().min_by(|p, q| (p.x - x).hypot(p.y - y).total_cmp(&(q.x - x).hypot(q.y - y)))
    }

    #[test]
    fn fast_opening_equals_the_plain_square_opening() {
        let mut rng = Lcg(11);
        for &(w, h, r) in &[(37usize, 23usize, 1usize), (64, 50, 3), (13, 41, 5), (9, 9, 6)] {
            let img: Vec<u8> = (0..w * h).map(|_| (rng.next_f32() * 255.0) as u8).collect();
            let plain = |src: &[u8], take_min: bool| -> Vec<u8> {
                let mut out = vec![0u8; w * h];
                for y in 0..h {
                    for x in 0..w {
                        let mut v = if take_min { 255u8 } else { 0u8 };
                        for yy in y.saturating_sub(r)..=(y + r).min(h - 1) {
                            for xx in x.saturating_sub(r)..=(x + r).min(w - 1) {
                                v = if take_min { v.min(src[yy * w + xx]) } else { v.max(src[yy * w + xx]) };
                            }
                        }
                        out[y * w + x] = v;
                    }
                }
                out
            };
            assert_eq!(grey_opening(&img, w, h, r), plain(&plain(&img, true), false), "{w}x{h} r {r}");
        }
    }

    /// The window mean as it was written before the vectorised interior: every pixel by the
    /// general formula.
    fn box_mean_reference(img: &[u8], w: usize, h: usize, r: usize) -> Vec<f32> {
        let mut integral = vec![0u32; (w + 1) * (h + 1)];
        for y in 0..h {
            let mut row = 0u32;
            for x in 0..w {
                row += img[y * w + x] as u32;
                integral[(y + 1) * (w + 1) + x + 1] = integral[y * (w + 1) + x + 1] + row;
            }
        }
        let mut out = vec![0f32; w * h];
        for y in 0..h {
            let (ya, yb) = (y.saturating_sub(r), (y + r + 1).min(h));
            for x in 0..w {
                let (xa, xb) = (x.saturating_sub(r), (x + r + 1).min(w));
                let s = integral[yb * (w + 1) + xb] + integral[ya * (w + 1) + xa] - integral[ya * (w + 1) + xb] - integral[yb * (w + 1) + xa];
                out[y * w + x] = s as f32 / ((yb - ya) * (xb - xa)) as f32;
            }
        }
        out
    }

    #[test]
    fn box_mean_is_bit_for_bit_the_general_window_mean_at_every_size() {
        let mut state = 0x9e3779b97f4a7c15u64;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 24) as u8
        };
        // Images narrower and shorter than the window, exactly as wide as it, and ordinary ones.
        for (w, h) in [(1usize, 1usize), (2, 9), (9, 2), (7, 7), (15, 15), (16, 3), (31, 40), (64, 33), (130, 71)] {
            let img: Vec<u8> = (0..w * h).map(|_| next()).collect();
            for r in [0usize, 1, 2, 3, 7, 8, 40, 100] {
                let (got, want) = (box_mean(&img, w, h, r), box_mean_reference(&img, w, h, r));
                assert!(got.iter().zip(&want).all(|(a, b)| a.to_bits() == b.to_bits()), "{w}x{h}, r {r}");
            }
        }
    }

    #[test]
    fn box_blur_matches_the_rounded_box_mean() {
        let (w, h) = (37usize, 23usize);
        let img: Vec<u8> = (0..w * h).map(|i| ((i * 7919) % 251) as u8).collect();
        for r in [1, 2, 3] {
            let mean = box_mean(&img, w, h, r);
            let blur = box_blur(&img, w, h, r);
            for (b, m) in blur.iter().zip(&mean) {
                assert!((*b as f32 - m).abs() <= 0.5 + 1e-3, "r {r}: {b} vs {m}");
            }
        }
    }

    #[test]
    fn speckled_dim_markers_need_the_blur() {
        // POP 4 Single Line, fill LED 38: oblique markers (40 x 14 px) are a speckle of beads at
        // 16-61 on a background of 16; the single laser line runs between them. (A dim marker the
        // line crosses is not found: the opening flattens its beads, and on the line-filled image
        // it touches the filled line, which the remains of a marker joined to a line also do.)
        let (w, h) = (480u32, 160u32);
        let mut mask = blank(w, h, 0);
        let centres = [(60.3f32, 80.4f32), (180.6, 70.2), (300.2, 90.7), (410.8, 75.5)];
        for &(x, y) in &centres {
            draw_ellipse(&mut mask, x, y, 20.0, 7.0, 0.1, 255.0);
        }
        let mut img = blank(w, h, 16);
        let mut seed = 12345u32;
        for (v, m) in img.data.iter_mut().zip(&mask.data) {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            let bead = ((seed >> 24) % 46) as f32;
            *v = (16.0 + *m as f32 / 255.0 * bead).round() as u8;
        }
        draw_line(&mut img, 240.0, 80.0, 0.02, 3);
        let raw = raw_pair_limits();
        let plain = detect_markers(&img, &raw);
        assert!(plain.len() < centres.len(), "found without the blur: {plain:?}");
        let found = detect_markers(&img, &DetectorConfig { smooth_px: 2, reject_line_pieces: true, on_line_peak_margin: 35.0, ..raw });
        assert_eq!(found.len(), centres.len(), "{found:?}");
        for &(x, y) in &centres {
            let m = nearest(&found, x, y).unwrap();
            assert!((m.x - x).hypot(m.y - y) < 0.5, "centre {m:?} vs ({x}, {y})");
        }
    }

    #[test]
    fn dim_discs_under_laser_lines_need_line_removal_and_the_raw_pair_limits() {
        // Laser-line mode: markers lit only by the dim fill LED (peak ~55 on ~20), each crossed by
        // a saturated 3 px laser line that also runs over the background.
        let mut img = blank(400, 200, 20);
        let centres = [(60.4f32, 100.2f32), (160.7, 90.6), (260.2, 110.9), (340.5, 70.3)];
        for &(x, y) in &centres {
            draw_ellipse(&mut img, x, y, 10.0, 7.0, 0.3, 55.0);
            draw_line(&mut img, x, y, 0.05, 3);
        }
        let raw = raw_pair_limits();
        // The lines spoil the discs for every other combination.
        assert_eq!(detect_markers(&img, &DetectorConfig { suppress_lines_px: 0, ..raw.clone() }).len(), 0, "raw limits without line removal");
        assert!(detect_markers(&img, &DetectorConfig { min_peak: 60, min_contrast: 35.0, ..raw.clone() }).is_empty(), "lit limits with line removal");
        let found = detect_markers(&img, &raw);
        assert_eq!(found.len(), centres.len(), "{found:?}");
        for &(x, y) in &centres {
            let m = nearest(&found, x, y).unwrap();
            assert!((m.x - x).hypot(m.y - y) < 0.3, "centre {m:?} vs ({x}, {y})");
        }
    }

    #[test]
    fn a_line_crossing_a_marker_off_centre_does_not_move_its_centre() {
        // Lines whose edge stays at least ~3 px inside the rim (x half-extent of the disc ~10.5 px). The plain
        // opening keeps the disc's level on the line just outside the rim and pulls the centre
        // towards the line; the fill across the line does not. (A line lying on the rim hides
        // where the rim is: both are off by 0.3-0.9 px there, not tested.)
        let (x, y) = (60.3f32, 59.6f32);
        let (mut sum_fill, mut sum_plain, mut cases) = (0f32, 0f32, 0f32);
        for &width in &[3usize, 5, 6] {
            for &offset in &[0.0f32, 2.0, 4.0, 5.0, 6.0, 7.0, -5.0] {
                if offset.abs() + width as f32 / 2.0 > 7.5 {
                    continue;
                }
                for &(slope, along_rows) in &[(0.0f32, false), (0.3, false), (-0.15, false), (0.1, true)] {
                    let mut img = blank(120, 120, 20);
                    draw_ellipse(&mut img, x, y, 11.0, 9.0, 0.4, 60.0);
                    if along_rows {
                        // y half-extent ~9.5 px: keep the same margin from the rim.
                        if offset.abs() + width as f32 / 2.0 > 6.5 {
                            continue;
                        }
                        draw_hline(&mut img, x, y + offset, slope, width);
                    } else {
                        draw_line(&mut img, x + offset, y, slope, width);
                    }
                    let cfg = raw_pair_limits();
                    let err = |found: &[Marker2D]| nearest(found, x, y).map_or(f32::INFINITY, |m| (m.x - x).hypot(m.y - y));
                    let fill = err(&detect_markers(&img, &cfg));
                    let opened = grey_opening(&img.data, 120, 120, 3);
                    let plain = err(&detect_in(&opened, &box_mean(&opened, 120, 120, cfg.background_radius), 120, 120, &cfg));
                    assert!(fill < 0.25, "offset {offset} slope {slope} width {width}: centre error {fill:.2} px");
                    (sum_fill, sum_plain, cases) = (sum_fill + fill, sum_plain + plain, cases + 1.0);
                }
            }
        }
        let (fill, plain) = (sum_fill / cases, sum_plain / cases);
        assert!(plain > 2.0 * fill, "the fill should beat the plain opening: mean {fill:.3} vs {plain:.3} px");
    }

    #[test]
    fn line_removal_keeps_small_and_oblique_markers() {
        // Markers the 7 px opening itself erases, dim to saturated, each with a laser line 5 px
        // beside it (not touching). Reference: the detector without line removal on the image
        // without the line.
        let shapes = [(4.0f32, 4.0f32, 0.0f32), (10.0, 3.5, 0.2), (9.0, 3.0, 1.2), (14.0, 4.0, 0.785)];
        let (x, y) = (50.4f32, 60.3f32);
        for &(a, b, t) in &shapes {
            for &peak in &[45.0f32, 100.0, 255.0] {
                let mut clean = blank(120, 120, 20);
                draw_ellipse(&mut clean, x, y, a, b, t, peak);
                let mut img = clean.clone();
                let reach = (a * t.cos()).hypot(b * t.sin());
                draw_line(&mut img, x + reach + 6.5, y, 0.0, 3);
                for (name, image, cfg) in
                    [("without", &clean, DetectorConfig { suppress_lines_px: 0, ..raw_pair_limits() }), ("with", &img, raw_pair_limits())]
                {
                    let found = detect_markers(image, &cfg);
                    let m = nearest(&found, x, y).unwrap_or_else(|| panic!("{a}x{b} at {t} rad, peak {peak}, {name} line removal: nothing found"));
                    assert!((m.x - x).hypot(m.y - y) < 0.1, "{a}x{b} at {t} rad, peak {peak}, {name} line removal: {m:?}");
                }
                assert_eq!(detect_markers(&img, &raw_pair_limits()).len(), 1, "{a}x{b} at {t} rad, peak {peak}");
            }
        }
    }

    #[test]
    fn short_laser_segments_on_a_marker() {
        let (x, y) = (60.3f32, 59.6f32);
        // A 40 px segment across a dim disc (a line broken by dark surfaces): smaller than a line
        // grid, so only the length rule makes it a line.
        let mut img = blank(120, 120, 20);
        draw_ellipse(&mut img, x, y, 10.0, 8.0, 0.3, 55.0);
        for row in 40..80usize {
            for dx in 0..3usize {
                img.data[row * 120 + (x as usize - 3 + dx + (row - 40) / 10)] = 255;
            }
        }
        let found = detect_markers(&img, &raw_pair_limits());
        assert_eq!(found.len(), 1, "{found:?}");
        assert!((found[0].x - x).hypot(found[0].y - y) < 0.15, "{found:?}");
        // A short saturated segment only inside the disc stays on the plateau: one marker.
        let mut img = blank(120, 120, 20);
        draw_ellipse(&mut img, x, y, 10.0, 8.0, 0.3, 55.0);
        for row in 54..66usize {
            for dx in 0..3usize {
                img.data[row * 120 + 61 + dx] = 255;
            }
        }
        let found = detect_markers(&img, &raw_pair_limits());
        assert_eq!(found.len(), 1, "{found:?}");
        assert!((found[0].x - x).hypot(found[0].y - y) < 0.3, "{found:?}");
    }

    #[test]
    fn a_bright_beaded_marker_is_found_once() {
        // Retro-reflective surface: bright glass beads (up to 220) on a plateau of ~80. The
        // opening flattens them; the beads must not come back as extra or shifted markers.
        let (x, y) = (60.3f32, 59.6f32);
        let mut img = blank(120, 120, 17);
        draw_ellipse(&mut img, x, y, 24.0, 11.0, 0.15, 80.0);
        let mut rng = Lcg(5);
        for i in 0..img.data.len() {
            let (px, py) = ((i % 120) as f32 - x, (i / 120) as f32 - y);
            let (u, v) = (px * 0.15f32.cos() + py * 0.15f32.sin(), -px * 0.15f32.sin() + py * 0.15f32.cos());
            if (u / 23.0).powi(2) + (v / 10.0).powi(2) < 1.0 && rng.next_f32() < 0.25 {
                img.data[i] = (120.0 + rng.next_f32() * 100.0) as u8;
            }
        }
        let found = detect_markers(&img, &raw_pair_limits());
        assert_eq!(found.len(), 1, "{found:?}");
        assert!((found[0].x - x).hypot(found[0].y - y) < 0.3, "{found:?}");
    }

    #[test]
    fn crossing_laser_lines_make_no_marker() {
        // Where two lines cross, their union holds the opening's square: the opening keeps a
        // saturated blob there, which must not become a marker. Known limit, not tested: 5-6 px
        // lines crossing at <= 0.5 rad overlap over a strip wider than the square, which looks
        // like a saturated marker crossed by one line (two arms). In the POP 4's cross modes each
        // camera image shows one fan of parallel lines, so lines do not cross within an image.
        for &width in &[4.0f32, 5.0, 6.0, 7.0] {
            for &da in &[0.15f32, 0.3, 0.5, 0.8, 1.2, 1.57] {
                if (5.0..=6.0).contains(&width) && da <= 0.5 {
                    continue;
                }
                let mut img = blank(200, 200, 20);
                draw_line_at(&mut img, 100.0, 100.0, 1.2, width);
                draw_line_at(&mut img, 100.0, 100.0, 1.2 + da, width);
                let found = detect_markers(&img, &raw_pair_limits());
                assert!(found.is_empty(), "width {width}, angle {da}: {found:?}");
            }
        }
        // A saturated marker crossed by one line (two arms) is still found.
        let mut img = blank(200, 200, 20);
        draw_ellipse(&mut img, 100.3, 99.6, 14.0, 11.0, 0.3, 255.0);
        draw_line_at(&mut img, 102.0, 100.0, 1.3, 5.0);
        let found = detect_markers(&img, &raw_pair_limits());
        assert_eq!(found.len(), 1, "{found:?}");
        assert!((found[0].x - 100.3).hypot(found[0].y - 99.6) < 0.3, "{found:?}");
    }

    #[test]
    fn a_line_through_a_thin_oblique_marker_leaves_no_false_marker() {
        // The opening removes the whole marker, so it joins the line's mask piece and is filled
        // with it; its dim rim must not come back as a marker beside the true centre.
        let (x, y) = (80.3f32, 79.6f32);
        for &width in &[2usize, 3, 5] {
            let mut img = blank(160, 160, 20);
            draw_ellipse(&mut img, x, y, 12.0, 3.2, 0.3, 80.0);
            draw_line(&mut img, x, y, 0.05, width);
            let found = detect_markers(&img, &raw_pair_limits());
            assert!(found.iter().all(|m| (m.x - x).hypot(m.y - y) < 1.0), "width {width}: {found:?}");
        }
    }

    #[test]
    fn beads_of_a_missed_marker_are_no_markers() {
        // A dim beaded marker at the contrast limit, crossed by a line: the first pass may miss
        // it, and the second pass must not report one bead cluster as the marker.
        let (x, y) = (80.3f32, 79.6f32);
        let mut img = blank(160, 160, 20);
        draw_ellipse(&mut img, x, y, 16.0, 12.0, 0.0, 35.0);
        let mut rng = Lcg(3);
        for i in 0..img.data.len() {
            let (px, py) = ((i % 160) as f32 - x, (i / 160) as f32 - y);
            let (r, q) = (rng.next_f32(), rng.next_f32());
            if (px / 15.0).powi(2) + (py / 11.0).powi(2) < 1.0 && r < 0.25 {
                img.data[i] = (60.0 + q * 160.0) as u8;
            }
        }
        draw_line(&mut img, 82.0, y, 0.1, 3);
        let found = detect_markers(&img, &raw_pair_limits());
        assert!(found.iter().all(|m| (m.x - x).hypot(m.y - y) < 2.0), "{found:?}");
    }

    #[test]
    fn a_bright_spot_on_a_marker_does_not_replace_it() {
        // A small bright patch on a marker's plateau is a region of its own on the original; the
        // marker found on the opening must stay.
        let (x, y) = (60.3f32, 59.6f32);
        let mut img = blank(120, 120, 20);
        draw_ellipse(&mut img, x, y, 16.0, 12.0, 0.2, 80.0);
        for py in 57..61usize {
            for px in 67..71usize {
                img.data[py * 120 + px] = 220;
            }
        }
        let found = detect_markers(&img, &raw_pair_limits());
        assert_eq!(found.len(), 1, "{found:?}");
        assert!((found[0].x - x).hypot(found[0].y - y) < 0.5, "{found:?}");
    }

    #[test]
    fn rejects_stripes_speckle_and_glints() {
        let mut img = blank(320, 200, 40);
        let mut rng = Lcg(7);
        // Projector speckle: many 1-2 px bright dots.
        for _ in 0..800 {
            let (x, y) = ((rng.next_f32() * 319.0) as usize, (rng.next_f32() * 199.0) as usize);
            img.data[y * 320 + x] = 200;
            if rng.next_f32() > 0.5 && x + 1 < 320 {
                img.data[y * 320 + x + 1] = 180;
            }
        }
        // Structured-light stripes / laser line: long thin bright lines.
        for y in 0..200 {
            for x in [60usize, 61, 62] {
                img.data[y * 320 + x + y / 8] = 230;
            }
        }
        // A glint: thin curved arc.
        for t in 0..40 {
            let a = t as f32 * 0.06;
            let (x, y) = (250.0 + 12.0 * a.cos(), 150.0 + 12.0 * a.sin());
            img.data[y as usize * 320 + x as usize] = 255;
        }
        // One real marker among all this.
        draw_ellipse(&mut img, 150.4, 100.6, 5.0, 4.0, 0.3, 250.0);
        let found = detect_markers(&img, &DetectorConfig::default());
        assert_eq!(found.len(), 1, "{found:?}");
        assert!((found[0].x - 150.4).abs() < 0.15 && (found[0].y - 100.6).abs() < 0.15);
    }

    #[test]
    fn handles_unsaturated_markers_on_textured_background() {
        // Full-field HD texture image: mid-grey speckled surface, marker only ~60 levels brighter.
        let mut rng = Lcg(3);
        let mut img = blank(160, 120, 0);
        for v in img.data.iter_mut() {
            *v = (90.0 + 25.0 * (rng.next_f32() - 0.5)) as u8;
        }
        draw_ellipse(&mut img, 80.25, 60.75, 7.0, 6.0, 0.0, 160.0);
        let found = detect_markers(&img, &DetectorConfig::default());
        assert_eq!(found.len(), 1, "{found:?}");
        assert!((found[0].x - 80.25).abs() < 0.2 && (found[0].y - 60.75).abs() < 0.2, "{found:?}");
    }

    /// Detector config matching `MarkerTrackerConfig::cross_lines_dark()` at 1280×1024 POP 4 blue
    /// resolution (`scale = 2.0`, 1 mm ≈ 4.94 px at 300 mm).
    fn cross_lines_dark_1280() -> DetectorConfig {
        DetectorConfig {
            min_peak: 25,
            min_contrast: 15.0,
            background_radius: 40,
            min_area: 24,
            max_area: 12000,
            max_elongation: 5.0,
            max_bright_ring: 0.1,
            suppress_lines_px: 3,
            smooth_px: 0,
            reject_line_pieces: true,
            on_line_peak_margin: 45.0,
            line_peak_margin: 50.0,
            line_peak_ceiling: 150.0,
            round_keep_ratio: 1.3,
            ..DetectorConfig::default()
        }
    }

    /// The same detector with every line-piece rule off (what the code did before them, and what
    /// General / Reflective / Outdoor / Single Line / Parallel Lines still do).
    fn rules_off(cfg: &DetectorConfig) -> DetectorConfig {
        DetectorConfig {
            reject_line_pieces: false,
            suspect_line_pieces: false,
            on_line_peak_margin: 0.0,
            line_peak_margin: 0.0,
            line_peak_ceiling: 0.0,
            round_keep_ratio: 0.0,
            ..cfg.clone()
        }
    }

    /// Draws a Gaussian-profile laser line (`peak` grey on the existing background, `sigma` px)
    /// between `(x0, y0)` and `(x1, y1)`, taking the max with existing pixels so crossing lines
    /// reflect a realistic diffuse surface without unphysical double-bright spots.
    pub fn draw_gaussian_segment(img: &mut RgbImage, x0: f32, y0: f32, x1: f32, y1: f32, sigma: f32, peak: f32) {
        let (w, h) = (img.width as i32, img.height as i32);
        let (dx, dy) = (x1 - x0, y1 - y0);
        let len2 = dx * dx + dy * dy;
        if len2 < 1e-6 {
            return;
        }
        let pad = (sigma * 3.5).ceil() as i32 + 1;
        let min_x = (x0.min(x1).floor() as i32 - pad).max(0);
        let max_x = (x0.max(x1).ceil() as i32 + pad).min(w - 1);
        let min_y = (y0.min(y1).floor() as i32 - pad).max(0);
        let max_y = (y0.max(y1).ceil() as i32 + pad).min(h - 1);
        let inv2s2 = 1.0 / (2.0 * sigma * sigma);
        for y in min_y..=max_y {
            for x in min_x..=max_x {
                let t = (((x as f32 - x0) * dx + (y as f32 - y0) * dy) / len2).clamp(0.0, 1.0);
                let (px, py) = (x0 + t * dx, y0 + t * dy);
                let d2 = (x as f32 - px).powi(2) + (y as f32 - py).powi(2);
                let i = (y * w + x) as usize;
                let bg = img.data[i] as f32;
                let val = 16.0 + (peak - 16.0) * (-d2 * inv2s2).exp();
                img.data[i] = bg.max(val).round().clamp(0.0, 255.0) as u8;
            }
        }
    }

    /// Draws a Gaussian laser line spanning the image through `(x, y)` at `angle` rad.
    pub fn draw_gaussian_line(img: &mut RgbImage, x: f32, y: f32, angle: f32, sigma: f32, peak: f32) {
        let diag = (img.width as f32).hypot(img.height as f32);
        let (s, c) = angle.sin_cos();
        draw_gaussian_segment(img, x - diag * c, y - diag * s, x + diag * c, y + diag * s, sigma, peak);
    }

    /// Draws a bright ellipse blended with `max` (used for laser-lit widened pieces on steps/lumps
    /// so the piece merges naturally with the laser line at `level` grey).
    pub fn draw_ellipse_max(img: &mut RgbImage, cx: f32, cy: f32, a: f32, b: f32, angle: f32, level: f32) {
        let mut tmp = blank(img.width, img.height, 16);
        draw_ellipse(&mut tmp, cx, cy, a, b, angle, level);
        for (dst, &src) in img.data.iter_mut().zip(&tmp.data) {
            *dst = (*dst).max(src);
        }
    }

    /// Draws a Gaussian-profile curved laser arc (centre `(cx, cy)`, radius `r`, angles `a0..a1`).
    pub fn draw_gaussian_arc(img: &mut RgbImage, cx: f32, cy: f32, radius: f32, a0: f32, a1: f32, sigma: f32, peak: f32) {
        let steps = ((radius * (a1 - a0).abs()) as usize).max(16);
        for k in 0..steps {
            let t0 = a0 + (a1 - a0) * (k as f32 / steps as f32);
            let t1 = a0 + (a1 - a0) * ((k + 1) as f32 / steps as f32);
            draw_gaussian_segment(
                img,
                cx + radius * t0.cos(),
                cy + radius * t0.sin(),
                cx + radius * t1.cos(),
                cy + radius * t1.sin(),
                sigma,
                peak,
            );
        }
    }

    /// Draws two crossing families of realistic Gaussian laser lines across `img`.
    fn draw_crossing_families(img: &mut RgbImage, peak_a: f32, peak_b: f32, sigma: f32) {
        let h = img.height as f32;
        for k in 0..10 {
            let x = 80.0 + k as f32 * 125.0;
            draw_gaussian_line(img, x, h * 0.5, 1.15, sigma, peak_a);
            draw_gaussian_line(img, x + 45.0, h * 0.5, std::f32::consts::PI - 1.15, sigma, peak_b);
        }
    }

    #[test]
    fn rejects_widened_laser_line_pieces_at_rim_steps() {
        // Two crossing laser line families (peak 85/92 on bg 16, sigma 1.4 -> ~3.3 px FWHM) plus
        // a comb of widened pieces along a ~1 mm rolled rim step (2.0-3.6 mm = 10-18 px across at
        // 300 mm, peaks 60-110). Both two-sided continuations and one-sided shell-edge pieces, plus
        // a dimmer line below LINE_MIN_EXCESS so `lines` does not contain it.
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 85.0, 92.0, 1.4);

        // Two-sided widened pieces sitting right on laser lines (peaks 60, 82, 98, 110; 2-3.6 mm).
        let steps = [
            (220.0f32, 300.0f32, 5.5f32, 4.8f32, 60.0f32),
            (460.0, 315.0, 7.0, 5.5, 82.0),
            (710.0, 330.0, 8.5, 6.0, 98.0),
            (960.0, 345.0, 9.0, 7.0, 110.0),
        ];
        for &(x, y, a, b, peak) in &steps {
            draw_gaussian_line(&mut img, x, y, 1.15, 1.4, peak.min(95.0));
            draw_ellipse_max(&mut img, x, y, a, b, 0.1, peak);
        }

        // One-sided rim edge piece: laser line enters from above and stops at the shell rim.
        draw_gaussian_segment(&mut img, 350.0, 520.0, 390.0, 680.0, 1.4, 88.0);
        draw_ellipse_max(&mut img, 390.0, 680.0, 7.5, 5.5, 0.3, 96.0);

        // Dim laser line (peak 44 on bg 16 -> excess 28 <= LINE_MIN_EXCESS 30, so not in `lines`)
        // with a widened piece at a step (peak 72): caught by the raw-image profile continuation.
        draw_gaussian_segment(&mut img, 820.0, 620.0, 860.0, 780.0, 1.4, 44.0);
        draw_ellipse_max(&mut img, 840.0, 700.0, 7.0, 5.5, 0.2, 72.0);

        let cfg = cross_lines_dark_1280();
        let before = detect_markers_inner(&img, &cfg, EnvOverride::Off, None);
        assert!(before.len() >= steps.len(), "pre-change detector should emit false rim blobs: {before:?}");

        // Rule A alone (line continuation, with image-wide margin disabled) rejects every piece.
        let rule_a_only = DetectorConfig { line_peak_margin: 0.0, line_peak_ceiling: 0.0, ..cfg.clone() };
        let after_a = detect_markers_inner(&img, &rule_a_only, EnvOverride::Config, None);
        assert!(after_a.is_empty(), "Rule A alone should reject all rim step pieces: {after_a:?}");

        // Full Dark preset rejects every piece.
        let after = detect_markers_inner(&img, &cfg, EnvOverride::Config, None);
        assert!(after.is_empty(), "full rule should reject all rim step pieces: {after:?}");
    }

    #[test]
    fn rejects_offset_line_segment_on_glue_lump() {
        // Two crossing laser line families (peak 88/94 on bg 16). One line breaks at a 3-4 mm glue
        // lump and leaves a completely disconnected parallax-offset segment (5-6.5 mm = 24-32 px
        // across at 300 mm, peak 80-110).
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 88.0, 94.0, 1.4);

        // Base line broken around y = 500, with an offset bright lump segment 14 px to the right.
        draw_gaussian_segment(&mut img, 540.0, 200.0, 540.0, 465.0, 1.4, 92.0);
        draw_gaussian_segment(&mut img, 540.0, 535.0, 540.0, 820.0, 1.4, 92.0);
        draw_ellipse_max(&mut img, 554.0, 500.0, 14.0, 6.5, 1.5, 96.0);
        // Second smaller lump (5 mm, peak 108) offset beside another line.
        draw_ellipse_max(&mut img, 820.0, 440.0, 12.0, 6.0, 1.2, 108.0);

        let cfg = cross_lines_dark_1280();
        let before = detect_markers_inner(&img, &cfg, EnvOverride::Off, None);
        assert!(before.len() >= 2, "pre-change detector should detect the glue-lump segments: {before:?}");

        let after = detect_markers_inner(&img, &cfg, EnvOverride::Config, None);
        assert!(after.is_empty(), "glue-lump segments must be rejected: {after:?}");
    }

    #[test]
    fn rejects_curved_laser_arcs_on_relief() {
        // Two crossing laser line families + curved laser arcs on curved relief (peaks 68-105):
        // one wide curved apex continuing along the arc on both sides, and one detached relief arc.
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 84.0, 90.0, 1.4);

        // Curved laser line bending around a boss with a widened apex (peak 98).
        draw_gaussian_arc(&mut img, 420.0, 480.0, 45.0, -1.2, 1.2, 1.6, 86.0);
        draw_ellipse_max(&mut img, 465.0, 480.0, 8.0, 5.5, 1.57, 98.0);

        // Standalone thick curved laser arc (peak 92) on a curved rib.
        draw_gaussian_arc(&mut img, 850.0, 600.0, 28.0, -0.45, 0.45, 3.2, 92.0);

        let cfg = cross_lines_dark_1280();
        let before = detect_markers_inner(&img, &cfg, EnvOverride::Off, None);
        assert!(!before.is_empty(), "pre-change detector should emit false curved-arc blobs: {before:?}");

        let after = detect_markers_inner(&img, &cfg, EnvOverride::Config, None);
        assert!(after.is_empty(), "curved laser arcs must be rejected: {after:?}");
    }

    #[test]
    fn keeps_all_real_stickers_with_unchanged_centres_among_crossing_lines_and_false_pieces() {
        // Realistic 1280x1024 Cross Lines + Dark scene at ~300 mm (1 mm ≈ 4.94 px):
        // - two crossing laser line families (peaks 82 / 94, sigma 1.4);
        // - false rim step pieces (peaks 68, 95, 110; 2-3.6 mm), a glue-lump segment (peak 102),
        //   and a curved relief arc (peak 92);
        // - real stickers (peaks 162-255, 3-6 mm): frontal, crossed by a laser line (on-centre and
        //   off-centre), near the image edge, and foreshortened 60° (aspect 2:1).
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 82.0, 94.0, 1.4);

        // False pieces (must all be rejected).
        draw_gaussian_line(&mut img, 300.0, 240.0, 1.15, 1.4, 86.0);
        draw_ellipse_max(&mut img, 300.0, 240.0, 6.0, 5.0, 0.0, 68.0);
        draw_gaussian_line(&mut img, 600.0, 260.0, 1.15, 1.4, 92.0);
        draw_ellipse_max(&mut img, 600.0, 260.0, 8.5, 6.0, 0.2, 110.0);
        draw_ellipse_max(&mut img, 450.0, 720.0, 13.0, 6.5, 1.3, 102.0); // glue lump
        draw_gaussian_arc(&mut img, 760.0, 740.0, 42.0, -1.1, 1.1, 1.5, 86.0);
        draw_ellipse_max(&mut img, 802.0, 740.0, 7.5, 5.5, 1.57, 92.0); // curved arc apex

        // Real stickers: (cx, cy, a, b, angle, peak, crossed_by_line).
        let stickers: [(f32, f32, f32, f32, f32, f32, Option<(f32, f32)>); 10] = [
            // 6 mm frontal, saturated
            (180.4, 180.6, 15.0, 15.0, 0.0, 255.0, None),
            // 3 mm frontal, lower end of Dark sticker brightness
            (380.3, 160.7, 7.5, 7.5, 0.0, 165.0, None),
            // 6 mm crossed on-centre by a diffuse laser line (peak 185 vs line 98)
            (540.6, 420.2, 15.0, 14.0, 0.2, 185.0, Some((0.0, 98.0))),
            // 3 mm crossed on-centre by a diffuse laser line (peak 162 vs line 105)
            (720.2, 460.8, 7.5, 7.5, 0.0, 162.0, Some((0.0, 105.0))),
            // 6 mm crossed off-centre by a laser line (peak 240 vs line 100)
            (920.5, 480.4, 15.0, 13.5, -0.3, 240.0, Some((4.0, 100.0))),
            // 6 mm near the left image edge
            (24.3, 520.6, 14.0, 14.0, 0.0, 195.0, None),
            // 3 mm near the bottom image edge
            (640.7, 1004.2, 7.5, 7.5, 0.0, 175.0, None),
            // 6 mm foreshortened 60° (aspect 2:1)
            (1080.4, 240.3, 15.0, 7.5, 0.4, 180.0, None),
            // 3 mm foreshortened 60° (aspect 2:1)
            (1140.6, 820.2, 7.5, 3.75, 0.9, 170.0, None),
            // Very oblique ~75° sticker (aspect 4:1, 20x5 px): verifies rays stay outside the ellipse
            (220.4, 840.7, 20.0, 5.0, 0.25, 185.0, None),
        ];
        for &(x, y, a, b, ang, peak, cross) in &stickers {
            // Clear a local dark surround before placing each sticker (and its single crossing
            // line, when tested) so random grid intersections from the two background families do
            // not accidentally put a 4-arm line crossing directly on a saturated sticker.
            draw_ellipse(&mut img, x, y, a + 10.0, b + 10.0, ang, 16.0);
            draw_ellipse(&mut img, x, y, a, b, ang, peak);
            if let Some((off, lpeak)) = cross {
                draw_gaussian_line(&mut img, x + off, y, 1.15, 1.4, lpeak);
            }
        }

        let cfg = cross_lines_dark_1280();
        let before = detect_markers_inner(&img, &cfg, EnvOverride::Off, None);
        let after = detect_markers_inner(&img, &cfg, EnvOverride::Config, None);

        assert!(before.len() > stickers.len(), "pre-change detector should include false pieces: {} vs {}", before.len(), stickers.len());
        assert_eq!(after.len(), stickers.len(), "expected only the {} real stickers, got {after:?}", stickers.len());

        for &(x, y, _, _, _, peak, _) in &stickers {
            let b = nearest(&before, x, y).unwrap_or_else(|| panic!("before missed sticker ({x}, {y}) peak {peak}"));
            let a = nearest(&after, x, y).unwrap_or_else(|| panic!("after missed sticker ({x}, {y}) peak {peak}"));
            assert!((a.x - x).hypot(a.y - y) < 0.6, "sticker ({x}, {y}) off truth: {a:?}");
            let shift = (a.x - b.x).hypot(a.y - b.y);
            assert!(shift <= 0.05, "sticker ({x}, {y}) centre shifted by {shift:.4} px (before {b:?}, after {a:?})");
        }
    }

    #[test]
    fn keeps_real_stickers_when_laser_lines_saturate_on_bright_surfaces() {
        // Saturated 250 laser lines on a bright surface: the ceiling (150) keeps a 162 Dark
        // sticker, and the saturated-wide check keeps a 250 sticker crossed by a 250 line, while
        // still rejecting a dim 95 rim piece.
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 250.0, 245.0, 1.4);

        // Dim widened rim piece on a saturated line: rejected.
        draw_gaussian_line(&mut img, 300.0, 400.0, 1.15, 1.4, 250.0);
        draw_ellipse_max(&mut img, 300.0, 400.0, 8.0, 6.0, 0.2, 95.0);

        // Uncrossed Dark sticker at lower brightness limit (162).
        draw_ellipse(&mut img, 640.0, 300.0, 26.0, 26.0, 0.0, 16.0);
        draw_ellipse(&mut img, 640.3, 300.4, 12.0, 12.0, 0.0, 162.0);

        // Saturated 6 mm sticker (250) crossed by a saturated 250 laser line.
        draw_ellipse(&mut img, 900.0, 600.0, 28.0, 28.0, 0.0, 16.0);
        draw_ellipse(&mut img, 900.5, 600.2, 15.0, 14.0, 0.1, 250.0);
        draw_gaussian_line(&mut img, 902.0, 600.0, 1.15, 1.4, 250.0);

        let cfg = cross_lines_dark_1280();
        let before = detect_markers_inner(&img, &cfg, EnvOverride::Off, None);
        let after = detect_markers_inner(&img, &cfg, EnvOverride::Config, None);
        assert!(before.len() >= 3, "pre-change should include the 95 rim piece: {before:?}");
        assert_eq!(after.len(), 2, "must keep both real stickers and drop the rim piece: {after:?}");
        for &(x, y) in &[(640.3f32, 300.4f32), (900.5, 600.2)] {
            let a = nearest(&after, x, y).unwrap();
            let b = nearest(&before, x, y).unwrap();
            assert!((a.x - b.x).hypot(a.y - b.y) <= 0.05);
        }
    }

    #[test]
    fn runtime_switch_values_parse_and_serde_defaults_stay_off() {
        assert_eq!(LinePiecesEnv::parse(Some("keep")), LinePiecesEnv::Keep);
        assert_eq!(LinePiecesEnv::parse(Some(" KEEP ")), LinePiecesEnv::Keep);
        assert_eq!(LinePiecesEnv::parse(Some("On")), LinePiecesEnv::On);
        assert_eq!(LinePiecesEnv::parse(Some("suspect")), LinePiecesEnv::Suspect);
        assert_eq!(LinePiecesEnv::parse(Some(" Suspect ")), LinePiecesEnv::Suspect);
        for other in [None, Some(""), Some("reject"), Some("0"), Some("off")] {
            assert_eq!(LinePiecesEnv::parse(other), LinePiecesEnv::Unset, "{other:?}");
        }
        assert_eq!(
            (LinePiecesEnv::Keep.forced(), LinePiecesEnv::On.forced(), LinePiecesEnv::Suspect.forced(), LinePiecesEnv::Unset.forced()),
            (Some(LinePiecesMode::Off), Some(LinePiecesMode::Reject), Some(LinePiecesMode::Suspect), None)
        );
        assert_eq!(LinePiecesMode::parse("off"), Some(LinePiecesMode::Off));
        assert_eq!(LinePiecesMode::parse("Reject"), Some(LinePiecesMode::Reject));
        assert_eq!(LinePiecesMode::parse(" suspect "), Some(LinePiecesMode::Suspect));
        assert_eq!(LinePiecesMode::parse("on"), None);
        assert_eq!(LinePiecesMode::Off.name(), "off");
        assert_eq!(LinePiecesMode::Reject.name(), "reject");
        assert_eq!(LinePiecesMode::Suspect.name(), "suspect");

        // Legacy JSON without the new fields deserializes cleanly with all line-piece rules off.
        let legacy = r#"{
            "min_peak": 60,
            "min_contrast": 35.0,
            "background_radius": 20,
            "level": 0.5,
            "min_area": 6,
            "max_area": 3000,
            "max_elongation": 3.0,
            "min_fill": 0.7,
            "ring_px": 3,
            "max_bright_ring": 0.04
        }"#;
        let parsed: DetectorConfig = serde_json::from_str(legacy).expect("legacy DetectorConfig JSON");
        assert_eq!(parsed, DetectorConfig::default());
        assert!(!parsed.reject_line_pieces);
        assert!(!parsed.suspect_line_pieces);
        assert_eq!((parsed.on_line_peak_margin, parsed.line_peak_margin, parsed.line_peak_ceiling, parsed.round_keep_ratio), (0.0, 0.0, 0.0, 0.0));
    }

    #[test]
    fn keep_switch_restores_the_rules_off_detections() {
        // The switch argument of `detect_markers_inner` (what `keep` sets) gives exactly the
        // detections of a config with the rules off, which keeps the false piece.
        let mut img = blank(640, 512, 16);
        draw_gaussian_line(&mut img, 200.0, 256.0, 1.15, 1.4, 88.0);
        draw_ellipse_max(&mut img, 200.0, 256.0, 7.0, 5.5, 0.1, 92.0);
        let cfg = DetectorConfig { min_peak: 25, min_contrast: 15.0, max_bright_ring: 0.1, max_elongation: 5.0, suppress_lines_px: 3, ..cross_lines_dark_1280() };
        let kept_switch = detect_markers_inner(&img, &cfg, EnvOverride::Off, None);
        assert_eq!(kept_switch, detect_markers_inner(&img, &rules_off(&cfg), EnvOverride::Config, None));
        assert!(!kept_switch.is_empty(), "keep switch should leave the false piece");
        assert!(detect_markers_inner(&img, &cfg, EnvOverride::Config, None).is_empty(), "rules on should drop it");
    }

    /// A sticker of radius `r` px and drawn grey `peak` on a dark surround, softened by a box
    /// blur of half size 1 (a small or far sticker is blurred: its measured peak is lower than
    /// the grey it was drawn with) and an optional soft halo (`halo`: grey of a skirt 2.5 px
    /// wide at the rim and a fainter one 5 px wide), composed with `max`.
    fn draw_soft_sticker(img: &mut RgbImage, x: f32, y: f32, r: f32, peak: f32, blur: bool, halo: Option<f32>) {
        let mut tmp = blank(img.width, img.height, 16);
        if let Some(level) = halo {
            draw_ellipse(&mut tmp, x, y, r + 5.0, r + 5.0, 0.0, 16.0 + 0.5 * (level - 16.0));
            draw_ellipse(&mut tmp, x, y, r + 2.5, r + 2.5, 0.0, level);
        }
        draw_ellipse(&mut tmp, x, y, r, r, 0.0, peak);
        if blur {
            tmp.data = box_blur(&tmp.data, tmp.width as usize, tmp.height as usize, 1);
        }
        // Clear the surround first (the stickers sit on a dark metal patch), then add.
        draw_ellipse(img, x, y, r + 9.0, r + 9.0, 0.0, 16.0);
        for (dst, &src) in img.data.iter_mut().zip(&tmp.data) {
            *dst = (*dst).max(src);
        }
    }

    /// Detections of `cfg` with the rules on and the rules off, and what the rules on did.
    fn on_off(img: &RgbImage, cfg: &DetectorConfig) -> (Vec<Marker2D>, Vec<Marker2D>, DetectionTrace) {
        let mut trace = DetectionTrace::default();
        let on = detect_markers_inner(img, cfg, EnvOverride::Config, Some(&mut trace));
        let off = detect_markers_inner(img, &rules_off(cfg), EnvOverride::Config, None);
        (on, off, trace)
    }

    #[test]
    fn small_dim_round_stickers_are_kept_next_to_lines_crossed_or_not() {
        // 1.5 mm, 2 mm and 3 mm stickers (r = 3.7 / 4.9 / 7.4 px at 4.94 px/mm), sharp and blurred,
        // drawn at 120-255, next to laser lines of 85-160: whatever the old detector found and the
        // sticker is at least 1.35x the lines (the round-with-dark-ring rule's 1.3 with a margin),
        // the new rules keep, at the same centre.
        let cfg = cross_lines_dark_1280();
        let (mut cases, mut needed_the_rule, mut lost_without, mut limit_cases) = (0, 0, 0, Vec::new());
        for &r in &[3.7f32, 4.9, 7.4] {
            for &blur in &[false, true] {
                for &peak in &[120.0f32, 165.0, 255.0] {
                    for &line in &[85.0f32, 100.0, 130.0, 160.0] {
                        for &crossed in &[false, true] {
                            let mut img = blank(1280, 1024, 16);
                            draw_crossing_families(&mut img, line, line, 1.4);
                            draw_soft_sticker(&mut img, 640.3, 512.4, r, peak, blur, None);
                            if crossed {
                                draw_gaussian_line(&mut img, 640.3, 512.4, 1.15, 1.4, line);
                            }
                            let (on, off, trace) = on_off(&img, &cfg);
                            let found = nearest(&off, 640.3, 512.4);
                            let Some(old) = found else { continue };
                            let new = nearest(&on, 640.3, 512.4);
                            // The grey the sticker really has after the blur.
                            let mut solo = blank(1280, 1024, 16);
                            draw_soft_sticker(&mut solo, 640.3, 512.4, r, peak, blur, None);
                            let true_peak = *solo.data.iter().max().unwrap() as f32;
                            let ratio = true_peak / line;
                            cases += 1;
                            // A 1.5-2 mm sticker with a line through it loses the core under the
                            // line (old detector: a piece of grey 40-70): no guarantee for it.
                            if ratio >= 1.35 && !(crossed && r < 6.0) {
                                let new = new.unwrap_or_else(|| panic!("lost: r={r} blur={blur} peak={peak} line={line} crossed={crossed} (old {old:?}, rejected {:?})", trace.rejected));
                                assert!((new.x - old.x).hypot(new.y - old.y) <= 0.05, "centre moved: r={r} blur={blur} peak={peak} line={line} {old:?} -> {new:?}");
                                assert_eq!(on.len(), off.len(), "extra detections: {on:?}");
                                needed_the_rule += trace.rescued.len();
                                // Without the round-with-dark-ring rule the same scene loses it
                                // (the test bites).
                                if !trace.rescued.is_empty() {
                                    let no_rescue = DetectorConfig { round_keep_ratio: 0.0, ..cfg.clone() };
                                    lost_without += usize::from(nearest(&detect_markers_inner(&img, &no_rescue, EnvOverride::Config, None), 640.3, 512.4).is_none_or(|m| (m.x - old.x).hypot(m.y - old.y) > 0.5));
                                }
                            } else if new.is_none() {
                                limit_cases.push((r, blur, peak, line, crossed, ratio));
                            }
                        }
                    }
                }
            }
        }
        eprintln!("{cases} cases, {needed_the_rule} kept by the round rule, {lost_without} lost without it, {} dim cases outside the guarantee (peak under ~1.35x the lines)", limit_cases.len());
        assert!(cases > 100 && needed_the_rule >= 6, "{cases} cases, {needed_the_rule} rescues");
        assert!(lost_without >= 6, "without the round rule only {lost_without} stickers were lost");
    }

    #[test]
    fn a_soft_halo_round_a_sticker_does_not_make_it_a_line_piece() {
        // Uncrossed and crossed stickers with a soft halo (rim skirt at 35 % of the contrast, and
        // a fainter one beyond): kept at the old centre.
        let cfg = cross_lines_dark_1280();
        for &(r, peak, line, crossed) in &[(7.4f32, 200.0f32, 90.0f32, false), (7.4, 200.0, 90.0, true), (4.9, 150.0, 85.0, false), (7.4, 255.0, 120.0, true)] {
            let mut img = blank(1280, 1024, 16);
            draw_crossing_families(&mut img, line, line, 1.4);
            draw_soft_sticker(&mut img, 640.3, 512.4, r, peak, false, Some(16.0 + 0.3 * (peak - 16.0)));
            if crossed {
                draw_gaussian_line(&mut img, 640.3, 512.4, 1.15, 1.4, line);
            }
            let (on, off, trace) = on_off(&img, &cfg);
            let old = nearest(&off, 640.3, 512.4).unwrap_or_else(|| panic!("old detector misses r={r} peak={peak}"));
            let new = nearest(&on, 640.3, 512.4).unwrap_or_else(|| panic!("halo sticker lost: r={r} peak={peak} line={line} crossed={crossed}: {:?}", trace.rejected));
            assert!((new.x - old.x).hypot(new.y - old.y) <= 0.05, "{old:?} -> {new:?}");
            assert_eq!(on.len(), off.len());
        }
    }

    #[test]
    fn rule_b_alone_drops_an_isolated_lump_and_keeps_a_bright_sticker() {
        // Only the image-wide brightness rule (no line-piece continuation rule, no round rule):
        // a disconnected lump of 96 over lines of 88 goes, stickers of 200 stay.
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 88.0, 94.0, 1.4);
        draw_ellipse_max(&mut img, 554.0, 500.0, 14.0, 6.5, 1.5, 96.0);
        draw_soft_sticker(&mut img, 900.3, 300.2, 7.4, 200.0, false, None);
        let rule_b = DetectorConfig { reject_line_pieces: false, on_line_peak_margin: 0.0, round_keep_ratio: 0.0, ..cross_lines_dark_1280() };
        let off = detect_markers_inner(&img, &rules_off(&rule_b), EnvOverride::Config, None);
        let on = detect_markers_inner(&img, &rule_b, EnvOverride::Config, None);
        let at = |found: &[Marker2D], x: f32, y: f32| found.iter().any(|m| (m.x - x).hypot(m.y - y) < 25.0);
        assert!(at(&off, 554.0, 500.0), "the old detector sees the lump: {off:?}");
        assert!(!at(&on, 554.0, 500.0), "rule B alone drops the lump: {on:?}");
        let (a, b) = (nearest(&on, 900.3, 300.2).unwrap(), nearest(&off, 900.3, 300.2).unwrap());
        assert!((a.x - b.x).hypot(a.y - b.y) <= 0.05);
        // The same rule B with the round rule: the lump is not round enough (14 x 6.5) and stays out.
        let with_round = DetectorConfig { round_keep_ratio: 1.3, ..rule_b };
        assert!(!at(&detect_markers_inner(&img, &with_round, EnvOverride::Config, None), 554.0, 500.0));
    }

    #[test]
    fn a_small_round_sticker_found_only_on_the_filled_image_is_kept_by_the_round_rule() {
        // A 1.2 mm sticker (r = 3 px) is smaller than the opening: only the line-filled pass sees
        // it ("added" branch). Grey 120 over lines of 85 is under rule B's 135; the round rule
        // keeps it; over lines of 140 (ratio 0.86) nothing can.
        let cfg = cross_lines_dark_1280();
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 85.0, 85.0, 1.4);
        draw_soft_sticker(&mut img, 640.3, 512.4, 3.0, 120.0, false, None);
        let (on, off, trace) = on_off(&img, &cfg);
        assert_eq!(off.len(), 1, "{off:?}");
        assert_eq!(on, off);
        assert!(trace.rescued.iter().any(|r| r.filled_pass), "found on the filled image: {trace:?}");
        let no_round = DetectorConfig { round_keep_ratio: 0.0, ..cfg };
        assert!(detect_markers_inner(&img, &no_round, EnvOverride::Config, None).is_empty(), "without the round rule it is dropped");
    }

    #[test]
    fn an_oblique_sticker_cut_down_by_the_opening_is_replaced_by_its_full_region() {
        // An oblique sticker (14 x 3.9 px semi-axes at 28 degrees, grey 130) the opening cuts
        // down to a round piece. The piece is kept (round, ring dark, 1.4x the lines); the larger
        // region of the filled image replaces it although it is not round: same detection as the
        // old detector (area 83, peak 130), not the piece (area 49, peak 45).
        let cfg = cross_lines_dark_1280();
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 90.0, 90.0, 1.4);
        draw_ellipse(&mut img, 640.0, 512.0, 24.0, 14.0, 0.5, 16.0);
        draw_ellipse(&mut img, 640.0, 512.0, 7.0, 3.9, 0.5, 130.0);
        let (on, off, trace) = on_off(&img, &cfg);
        assert_eq!(off.len(), 1, "{off:?}");
        assert_eq!(on, off, "replacement is not judged again; trace {trace:?}");
        assert!(on[0].peak >= 120.0 && on[0].area > 70.0, "{:?}", on[0]);
    }

    #[test]
    fn the_rule_comparison_names_the_old_detections_the_new_rules_lost() {
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 88.0, 94.0, 1.4);
        draw_ellipse_max(&mut img, 554.0, 500.0, 14.0, 6.5, 1.5, 96.0);
        draw_soft_sticker(&mut img, 900.3, 300.2, 7.4, 200.0, false, None);
        draw_soft_sticker(&mut img, 300.3, 700.2, 4.9, 125.0, true, None);
        let cmp = compare_rules(&img, &rules_off(&cross_lines_dark_1280()), &cross_lines_dark_1280());
        assert_eq!(cmp.old.len(), 3, "{:?}", cmp.old);
        assert_eq!(cmp.new.len(), 2, "{:?}", cmp.new);
        assert_eq!(cmp.lost.len(), 1);
        assert!((cmp.lost[0].x - 554.0).abs() < 20.0, "the lump is what is lost: {:?}", cmp.lost);
        assert!(cmp.trace.rejected.iter().any(|r| r.rule == RejectRule::LineLevel));
        assert_eq!(cmp.trace.ring_dark, vec![true, true]);
    }

    #[test]
    fn the_trace_lists_rejected_candidates_with_their_rule() {
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 88.0, 94.0, 1.4);
        draw_ellipse_max(&mut img, 554.0, 500.0, 14.0, 6.5, 1.5, 96.0);
        draw_soft_sticker(&mut img, 900.3, 300.2, 7.4, 200.0, false, None);
        let (on, _, trace) = on_off(&img, &cfg_dark());
        assert_eq!(on.len(), 1);
        assert_eq!(trace.ring_dark, vec![true]);
        assert!(trace.line_level.is_some_and(|l| (80.0..=100.0).contains(&l)), "{:?}", trace.line_level);
        assert!(trace.rejected.iter().any(|r| (r.marker.x - 554.0).abs() < 20.0 && r.rule == RejectRule::LineLevel), "{:?}", trace.rejected);
    }

    fn cfg_dark() -> DetectorConfig {
        cross_lines_dark_1280()
    }

    /// The environment path: `detect_markers` reads `SCANCRAFT_MARKER_LINE_PIECES` once per
    /// process, so it cannot be flipped in a test; this one runs in a child process of the test
    /// binary (see `environment_keep_switches_the_rules_off_in_detect_markers` and
    /// `environment_suspect_switches_the_rules_to_flagging_in_detect_markers`).
    #[test]
    #[ignore = "run by the environment tests in a child process"]
    fn env_switch_child() {
        let mut img = blank(640, 512, 16);
        draw_gaussian_line(&mut img, 200.0, 256.0, 1.15, 1.4, 88.0);
        draw_ellipse_max(&mut img, 200.0, 256.0, 7.0, 5.5, 0.1, 92.0);
        let cfg = DetectorConfig { min_peak: 25, min_contrast: 15.0, max_bright_ring: 0.1, max_elongation: 5.0, suppress_lines_px: 3, ..cross_lines_dark_1280() };
        let value = std::env::var(LINE_PIECES_ENV).ok();
        let env = LinePiecesEnv::parse(value.as_deref());
        let expect_keep = env == LinePiecesEnv::Keep;
        let expect_suspect = env == LinePiecesEnv::Suspect;
        assert_eq!(keep_line_pieces_switch(), expect_keep);
        let found = detect_markers(&img, &cfg);
        let (traced, trace) = detect_markers_traced(&img, &cfg);
        assert_eq!(traced, found);
        if expect_keep {
            // Rules off: the piece is found, not flagged.
            assert_eq!(found.len(), 1, "detect_markers with the variable {value:?}: {found:?}");
            assert!(!found[0].suspect, "rules off flags nothing: {found:?}");
            assert!(trace.suspect.is_empty(), "{trace:?}");
        } else if expect_suspect {
            // Suspect mode: the same list as with the rules off, the piece flagged with its rule.
            assert_eq!(found.len(), 1, "detect_markers with the variable {value:?}: {found:?}");
            assert!(found[0].suspect, "the piece the rules distrust is kept and flagged: {found:?}");
            assert_eq!(trace.suspect.len(), 1, "{trace:?}");
            assert_ne!(trace.suspect[0].rule, RejectRule::OldCrossing, "{trace:?}");
            assert!(trace.rejected.iter().all(|r| r.rule == RejectRule::OldCrossing), "only the old pre-filter rejects in suspect mode: {trace:?}");
        } else {
            // Unset (the config rejects) or "on": the rules reject the piece.
            assert!(found.is_empty(), "detect_markers with the variable {value:?}: {found:?}");
            assert!(trace.suspect.is_empty(), "{trace:?}");
            assert!(trace.rejected.iter().any(|r| r.rule != RejectRule::OldCrossing), "{trace:?}");
        }
    }

    #[test]
    fn environment_keep_switches_the_rules_off_in_detect_markers() {
        let exe = std::env::current_exe().unwrap();
        let run = |value: Option<&str>| {
            let mut cmd = std::process::Command::new(&exe);
            cmd.args(["--exact", "detect::tests::env_switch_child", "--ignored", "--test-threads=1"]).env_remove(LINE_PIECES_ENV);
            if let Some(v) = value {
                cmd.env(LINE_PIECES_ENV, v);
            }
            let out = cmd.output().expect("run the test binary");
            let text = String::from_utf8_lossy(&out.stdout).to_string() + &String::from_utf8_lossy(&out.stderr);
            assert!(out.status.success() && text.contains("1 passed"), "child with {value:?} failed:\n{text}");
        };
        run(None);
        run(Some("keep"));
        run(Some("KEEP"));
        run(Some("on"));
    }

    /// The same child process with `SCANCRAFT_MARKER_LINE_PIECES=suspect`: the rules run, but
    /// what they distrust is kept and flagged instead of dropped.
    #[test]
    fn environment_suspect_switches_the_rules_to_flagging_in_detect_markers() {
        let exe = std::env::current_exe().unwrap();
        let run = |value: &str| {
            let out = std::process::Command::new(&exe)
                .args(["--exact", "detect::tests::env_switch_child", "--ignored", "--test-threads=1"])
                .env_remove(LINE_PIECES_ENV)
                .env(LINE_PIECES_ENV, value)
                .output()
                .expect("run the test binary");
            let text = String::from_utf8_lossy(&out.stdout).to_string() + &String::from_utf8_lossy(&out.stderr);
            assert!(out.status.success() && text.contains("1 passed"), "child with {value:?} failed:\n{text}");
        };
        run("suspect");
        run("SUSPECT");
        run(" Suspect ");
    }

    /// Suspect mode against the rules off, scene by scene: the same list, bit for bit, apart
    /// from the `suspect` flag, and the flag exactly on what a rule distrusts (with the rule in
    /// the trace). The old crossing pre-filter is part of the rules-off detector, so it drops in
    /// every mode and never shows up as a suspect.
    #[test]
    fn suspect_mode_returns_the_rules_off_list_bit_for_bit_apart_from_the_flag() {
        let cfg = cross_lines_dark_1280();
        let mut scenes: Vec<(&str, RgbImage)> = Vec::new();

        // Rim comb: widened pieces on the lines and a one-sided rim piece, next to real stickers.
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 85.0, 92.0, 1.4);
        for &(x, y, a, b, peak) in &[
            (220.0f32, 300.0f32, 5.5f32, 4.8f32, 60.0f32),
            (460.0, 315.0, 7.0, 5.5, 82.0),
            (710.0, 330.0, 8.5, 6.0, 98.0),
            (960.0, 345.0, 9.0, 7.0, 110.0),
        ] {
            draw_gaussian_line(&mut img, x, y, 1.15, 1.4, peak.min(95.0));
            draw_ellipse_max(&mut img, x, y, a, b, 0.1, peak);
        }
        draw_gaussian_segment(&mut img, 350.0, 520.0, 390.0, 680.0, 1.4, 88.0);
        draw_soft_sticker(&mut img, 900.3, 700.2, 7.4, 200.0, false, None);
        draw_soft_sticker(&mut img, 300.3, 800.2, 4.9, 165.0, false, None);
        scenes.push(("rim comb", img));

        // Glue lump and dim stickers (the comparison scene of the reject-mode tests).
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 88.0, 94.0, 1.4);
        draw_ellipse_max(&mut img, 554.0, 500.0, 14.0, 6.5, 1.5, 96.0);
        draw_soft_sticker(&mut img, 900.3, 300.2, 7.4, 200.0, false, None);
        draw_soft_sticker(&mut img, 300.3, 700.2, 4.9, 125.0, true, None);
        scenes.push(("glue lump", img));

        // Crossed stickers: a 165 sticker over a 135 line is distrusted (not clearly brighter,
        // no dark ring all round, under 1.3x the line), a 255 one is clearly brighter and stays
        // trusted, an uncrossed one too.
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 135.0, 135.0, 1.4);
        draw_soft_sticker(&mut img, 640.3, 512.4, 7.4, 165.0, false, None);
        draw_gaussian_line(&mut img, 640.3, 512.4, 1.15, 1.4, 135.0);
        draw_soft_sticker(&mut img, 300.3, 300.2, 7.4, 255.0, false, None);
        draw_gaussian_line(&mut img, 300.3, 300.2, 1.15, 1.4, 135.0);
        draw_soft_sticker(&mut img, 900.3, 700.2, 7.4, 200.0, false, None);
        scenes.push(("crossed stickers", img));

        // Saturated line crossings: the old crossing filter drops them in every mode.
        let mut img = blank(1280, 1024, 16);
        for x in [400.0f32, 800.0] {
            draw_line_at(&mut img, x, 512.0, 1.15, 3.0);
            draw_line_at(&mut img, x, 512.0, std::f32::consts::PI - 1.15, 3.0);
        }
        draw_soft_sticker(&mut img, 640.3, 512.4, 7.4, 200.0, false, None);
        scenes.push(("saturated crossings", img));

        // Curved relief arcs over the lines.
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 88.0, 88.0, 1.4);
        draw_gaussian_arc(&mut img, 500.0, 512.0, 40.0, -1.0, 1.0, 1.5, 86.0);
        draw_gaussian_arc(&mut img, 800.0, 400.0, 55.0, 0.5, 2.0, 1.5, 92.0);
        draw_soft_sticker(&mut img, 640.3, 700.4, 7.4, 210.0, false, None);
        scenes.push(("relief arcs", img));

        // The small scene of the environment test.
        let mut img = blank(640, 512, 16);
        draw_gaussian_line(&mut img, 200.0, 256.0, 1.15, 1.4, 88.0);
        draw_ellipse_max(&mut img, 200.0, 256.0, 7.0, 5.5, 0.1, 92.0);
        scenes.push(("small piece", img));

        let mut total_suspect = 0;
        for (name, img) in &scenes {
            let off = detect_markers_inner(img, &cfg, EnvOverride::Off, None);
            let mut trace = DetectionTrace::default();
            let suspect = detect_markers_inner(img, &cfg, EnvOverride::Suspect, Some(&mut trace));
            assert_eq!(suspect.len(), off.len(), "{name}: rules off {off:?} vs suspect {suspect:?}");
            let mut flagged = 0;
            for (o, s) in off.iter().zip(&suspect) {
                for (field, a, b) in [
                    ("x", o.x.to_bits(), s.x.to_bits()),
                    ("y", o.y.to_bits(), s.y.to_bits()),
                    ("area", o.area.to_bits(), s.area.to_bits()),
                    ("major", o.major.to_bits(), s.major.to_bits()),
                    ("minor", o.minor.to_bits(), s.minor.to_bits()),
                    ("peak", o.peak.to_bits(), s.peak.to_bits()),
                    ("contrast", o.contrast.to_bits(), s.contrast.to_bits()),
                ] {
                    assert_eq!(a, b, "{name}: {field} differs: {o:?} vs {s:?}");
                }
                flagged += usize::from(s.suspect);
            }
            assert_eq!(flagged, trace.suspect.len(), "{name}: flags vs trace {trace:?}");
            assert!(trace.suspect.iter().all(|r| r.rule != RejectRule::OldCrossing), "{name}: the old pre-filter is not a suspect rule: {trace:?}");
            total_suspect += flagged;
            eprintln!("{name}: {} detections, {flagged} suspect ({:?})", off.len(), trace.suspect.iter().map(|r| r.rule).collect::<Vec<_>>());
        }
        assert!(total_suspect >= 6, "the scenes distrust enough candidates: {total_suspect}");

        // A config without the rules (General-like) gains nothing from the suspect override.
        let mut img = blank(1280, 1024, 16);
        draw_crossing_families(&mut img, 88.0, 94.0, 1.4);
        draw_ellipse_max(&mut img, 554.0, 500.0, 14.0, 6.5, 1.5, 96.0);
        let general = rules_off(&cfg);
        let off = detect_markers_inner(&img, &general, EnvOverride::Off, None);
        let suspect = detect_markers_inner(&img, &general, EnvOverride::Suspect, None);
        assert_eq!(off, suspect, "no rules configured, nothing is distrusted");
        assert!(suspect.iter().all(|m| !m.suspect));
    }
}
