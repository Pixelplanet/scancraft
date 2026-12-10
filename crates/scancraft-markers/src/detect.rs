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
        }
    }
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

/// Detects marker dots in an 8-bit single-channel image.
pub fn detect_markers(image: &RgbImage, config: &DetectorConfig) -> Vec<Marker2D> {
    if image.channels != 1 || image.data.len() < (image.width * image.height) as usize {
        return Vec::new();
    }
    let (w, h) = (image.width as usize, image.height as usize);
    // The blur comes after the line removal: blurred, a laser line is too wide for the opening.
    let smooth = |img: &[u8]| box_blur(img, w, h, config.smooth_px);
    if config.suppress_lines_px == 0 {
        let img = &image.data[..w * h];
        if config.smooth_px > 0 {
            let img = smooth(img);
            return detect_in(&img, &box_mean(&img, w, h, config.background_radius), w, h, config);
        }
        return detect_in(img, &box_mean(img, w, h, config.background_radius), w, h, config);
    }
    let _s = scancraft_core::prof::span("det.remove_thin_lines");
    let mut removal = remove_thin_lines(&image.data[..w * h], w, h, config.suppress_lines_px);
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
    let _s = scancraft_core::prof::span("det.detect_in_cleaned");
    // A saturated region the opening kept where three or more line arms meet is a crossing of
    // lines (their union holds the opening's square), not a marker; a marker crossed by one line
    // has two arms. (Lines crossing at a shallow angle overlap over a strip with two arms and
    // are not caught; the POP 4 shows one fan of parallel lines per camera image.)
    let mut kept: Vec<Marker2D> =
        detect_in(&removal.cleaned, &mean, w, h, config).into_iter().filter(|m| m.peak < CROSSING_MIN_PEAK || line_arms(lines, w, h, m) < 3).collect();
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
    for m in detect_in(&removal.filled, &mean, w, h, config) {
        let near = (0..primary).find(|&i| (kept[i].x - m.x).hypot(kept[i].y - m.y) <= kept[i].major.max(m.major).max(1.5));
        match near {
            Some(i) if m.area > 1.2 * kept[i].area => kept[i] = m,
            Some(_) => {}
            None => {
                let (cx, cy) = ((m.x.round() as usize).min(w - 1), (m.y.round() as usize).min(h - 1));
                let on_plateau = removal.cleaned[cy * w + cx] as f32 - mean[cy * w + cx] >= config.min_contrast;
                if !on_plateau && !touches(lines, &removal.filled, w, h, &m) {
                    kept.push(m);
                }
            }
        }
    }
    kept
}

/// Peak (in the opened image) from which a marker with three or more line arms around it is taken
/// for a crossing of lines.
const CROSSING_MIN_PEAK: f32 = 200.0;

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
    markers.sort_by(|a, b| b.area.total_cmp(&a.area));
    let mut kept: Vec<Marker2D> = Vec::with_capacity(markers.len());
    for m in markers {
        if kept.iter().all(|k| (k.x - m.x).hypot(k.y - m.y) > k.major.max(1.5)) {
            kept.push(m);
        }
    }
    kept
}

/// Re-segments a candidate component at half height and applies the shape tests.
fn measure(img: &[u8], w: usize, h: usize, bbox: (usize, usize, usize, usize), c: &DetectorConfig) -> Option<Marker2D> {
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
    Some(Marker2D {
        x: (swx / sw) as f32,
        y: (swy / sw) as f32,
        area: n as f32,
        major: major as f32,
        minor: minor as f32,
        peak: peak as f32,
        contrast,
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
        let found = detect_markers(&img, &DetectorConfig { smooth_px: 2, ..raw });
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
}
