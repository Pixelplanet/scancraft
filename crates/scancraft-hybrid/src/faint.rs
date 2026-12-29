//! Depth where the fringes are too faint for one pixel to read, such as dark paint
//! ([`DotFill::FaintFringes`](crate::DotFill::FaintFringes)).
//!
//! A pixel whose fringe amplitude is a grey level or two has no usable phase of its own, but the
//! fringe images still hold the pattern: over a small window the pattern adds up and the noise does
//! not. The window lies on a plane through the disparities around the pixel. Multiplying the fringe
//! signals of the two cameras along that plane and adding up leaves one complex number, whose angle
//! says how far the plane is off ([`Pair::settle`]). The speckle match only has to say which fringe
//! it is, so its own scatter (a third of a pixel and more on dark paint) does not reach the result.
//!
//! Where the speckle match gave nothing either, the surface is continued from its neighbours a
//! pixel or two at a time, each step settled on the fringes and checked on the speckle: a step onto
//! the wrong fringe agrees with the fringes just as well, but not with the speckle.
//!
//! The work is done on every second pixel ([`STEP`]) and read off the planes in between.

use crate::{solve3, FRINGE_WEIGHT};
use rayon::prelude::*;
use scancraft_core::{FringeImages, RgbImage};
use std::f32::consts::TAU;

/// Pixels between two nodes, along x and y.
const STEP: usize = 2;
/// Half width (pixels) of the window whose fringe signals are added up, and of the one a plane is fitted in.
const RADIUS: usize = 4;
/// Contrast (grey-level standard deviation) of the speckle a pixel needs for the match this rule
/// starts from: half of what a pixel needs that tracking may use.
pub(crate) const MIN_TEXTURE: f32 = 1.0;

/// How many times what the same signals with random phases give the sum of a window must be to tell
/// anything, however few pixels of it count (a small dark spot, a thin line). At this value its angle is
/// good to about 0.2 radians, a third of a pixel: with less, the dots know better.
const NOISE: f32 = 4.0;
/// How far they may move it, in fringes: a good part of the half after which the next one would be nearer.
const REACH_FRINGES: f32 = 0.4;
/// Fringe amplitude, times what a pixel needs to read its phase, from which on one has no say in a window of
/// faint ones. Where bright meets dark, the value between two pixels has the phase of the bright one.
const BRIGHT: f32 = 1.5;
/// A pixel whose own disparity lies farther than this from the plane is another surface, and has no say either:
/// more than the speckle match errs.
const OTHER_PX: f32 = 2.0;
/// Fringe phase (radians) the second correction may still find.
const SETTLED: f32 = 0.5;

/// Change of disparity from one pixel to the next up to which it is a slope and not a step.
const STEEP: f32 = 1.5;

/// Rounds of continuing the surface, [`STEP`] pixels each.
const ROUNDS: usize = 12;
/// Nodes with a value a node needs around it (of 25) to be continued to.
const LEAST_NODES: usize = 9;
/// How far (pixels) the fringes may move the plane where the speckle match found nothing.
const CONTINUED_REACH_PX: f32 = 1.0;
/// Half width of the window the speckle is compared in there, the correlation it must reach, and
/// by how much it must beat the one a fringe further on either side.
const SPECKLE_RADIUS: usize = 6;
/// Pixels that comparison needs. In a gap with fewer (a hole, a slit) the known surface around it answers in
/// its place: what is found there stays out of the result.
const SPECKLE_LEAST: usize = 50;
const SPECKLE_MATCH: f32 = 0.2;
const SPECKLE_MARGIN: f32 = 0.2;

/// The fringe signal of each pixel as a complex number: its angle is the phase, its length grows
/// with the amplitude. Unlike a phase map it can be added up.
struct Signal(Vec<[f32; 2]>);

impl Signal {
    /// `None` unless the images are four steps of a quarter period.
    fn new(images: &[RgbImage]) -> Option<Self> {
        let [a, b, c, d] = images else { return None };
        let n = a.data.len();
        if [b, c, d].iter().any(|m| m.data.len() != n) {
            return None;
        }
        let of = |i: usize| [a.data[i] as f32 - c.data[i] as f32, d.data[i] as f32 - b.data[i] as f32];
        Some(Self((0..n).into_par_iter().with_min_len(16384).map(of).collect()))
    }

    /// Without the pixels whose signal is longer than `limit`: they have no say (NaN).
    fn without_bright(mut self, limit: f32) -> Self {
        let limit = limit * limit;
        self.0.par_iter_mut().with_min_len(16384).filter(|s| s[0] * s[0] + s[1] * s[1] > limit).for_each(|s| *s = [f32::NAN; 2]);
        self
    }
}

/// `x` (0 or more, and not beyond a picture) as a whole pixel and the rest.
#[inline]
fn split(x: f32) -> (usize, f32) {
    let i = x as i32;
    (i as usize, x - i as f32)
}

/// How much the fringe phase of the right picture grows from one pixel to the next, by tile of
/// that picture.
struct Pitch {
    cols: usize,
    per_px: Vec<f32>,
}

impl Pitch {
    const TILE: usize = 32;
    /// Pixels between the two samples compared: a good part of a fringe, but less than half of one.
    const LAG: usize = 3;

    fn new(s: &Signal, w: usize, h: usize) -> Self {
        let (cols, rows) = (w.div_ceil(Self::TILE), h.div_ceil(Self::TILE));
        let mut sums = vec![[0.0f32; 3]; cols * rows];
        sums.par_chunks_mut(cols).enumerate().for_each(|(r, sums)| {
            for y in r * Self::TILE..((r + 1) * Self::TILE).min(h) {
                let row = &s.0[y * w..(y + 1) * w];
                for (x, (a, b)) in row.iter().zip(&row[Self::LAG.min(w)..]).enumerate() {
                    let sum = &mut sums[x / Self::TILE];
                    let (re, im) = (b[0] * a[0] + b[1] * a[1], b[1] * a[0] - b[0] * a[1]);
                    sum[0] += re;
                    sum[1] += im;
                    sum[2] += (re * re + im * im).sqrt();
                }
            }
        });
        // Together with the tiles around it. Each counts by how evenly its fringes run, not by how
        // bright they are: one marker sticker is brighter than all the dark paint around it.
        let around = |i: usize, n: usize| i.saturating_sub(1)..(i + 2).min(n);
        let of = |t: usize| {
            let mut sum = [0.0f32; 2];
            for r in around(t / cols, rows) {
                for c in around(t % cols, cols) {
                    let s = sums[r * cols + c];
                    if s[2] > 0.0 {
                        sum = [sum[0] + s[0] / s[2], sum[1] + s[1] / s[2]];
                    }
                }
            }
            sum[1].atan2(sum[0]) / Self::LAG as f32
        };
        Self { cols, per_px: (0..cols * rows).map(of).collect() }
    }

    /// `x`, `y`: a place in the right picture (`x` beyond its sides counts as at the side).
    fn at(&self, x: f32, y: usize) -> f32 {
        self.per_px[y / Self::TILE * self.cols + (x.max(0.0) as usize / Self::TILE).min(self.cols - 1)]
    }
}

/// Disparity around a pixel: at the pixel, and its change per pixel along x and y.
type Plane = [f32; 3];
const NONE: Plane = [f32::NAN; 3];

/// Where a pixel `dx`, `dy` from the middle of `plane` lands in the right picture.
fn lands(plane: &Plane, x: usize, dx: f32, dy: f32) -> f32 {
    x as f32 + dx - (plane[0] + plane[1] * dx + plane[2] * dy)
}

struct Pair<'a> {
    left: &'a Signal,
    right: &'a Signal,
    pitch: &'a Pitch,
    /// [`Known::disparity`]
    disparity: &'a [f32],
    speckle: (&'a RgbImage, &'a RgbImage),
    w: usize,
    h: usize,
}

impl Pair<'_> {
    /// Pixels from one fringe to the next where `plane` lands in the right picture; `None` without fringes
    /// (more than 30 pixels: only a slow change of brightness).
    fn period(&self, x: usize, y: usize, plane: &Plane) -> Option<f32> {
        let per_px = self.pitch.at(lands(plane, x, 0.0, 0.0), y).abs();
        (per_px >= 0.2).then(|| TAU / per_px)
    }

    /// Moves `plane` to where the fringes of the two pictures agree. Returns how far (pixels); `None`
    /// without fringes, or where they hardly say more than noise.
    fn settle(&self, x: usize, y: usize, plane: &mut Plane) -> Option<f32> {
        let per_px = self.pitch.at(lands(plane, x, 0.0, 0.0), y);
        self.period(x, y, plane)?;
        let (start, last) = (plane[0], (self.w - 1) as f32);
        let (mut clear, mut off) = (0.0, 0.0f32);
        for _ in 0..2 {
            let (mut re, mut im, mut noise) = (0.0f32, 0.0f32, 0.0f32);
            for yy in y.saturating_sub(RADIUS)..(y + RADIUS + 1).min(self.h) {
                let (row, dy) = (yy * self.w..(yy + 1) * self.w, yy as f32 - y as f32);
                let (left, right, own) = (&self.left.0[row.clone()], &self.right.0[row.clone()], &self.disparity[row]);
                for xx in x.saturating_sub(RADIUS)..(x + RADIUS + 1).min(self.w) {
                    let xr = lands(plane, x, xx as f32 - x as f32, dy);
                    if xr < 0.0 || xr >= last {
                        continue;
                    }
                    let (i, f) = split(xr);
                    let (l, a, b) = (left[xx], right[i], right[i + 1]);
                    let r = [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f];
                    let size = (l[0] * l[0] + l[1] * l[1]) * (r[0] * r[0] + r[1] * r[1]);
                    // One of them too bright, or another surface. (A pixel without a disparity counts.)
                    if size.is_nan() || (own[xx] - (xx as f32 - xr) + (plane[0] - start)).abs() > OTHER_PX {
                        continue;
                    }
                    re += l[0] * r[0] + l[1] * r[1];
                    im += l[1] * r[0] - l[0] * r[1];
                    noise += size;
                }
            }
            if noise <= 0.0 {
                return None;
            }
            clear = ((re * re + im * im) / noise).sqrt();
            off = im.atan2(re);
            plane[0] -= off / per_px;
        }
        // Still far off after the first correction: that is not the pitch here.
        if off.abs() > SETTLED || clear < NOISE {
            return None;
        }
        Some(plane[0] - start)
    }

    /// The plane `dots` of the speckle match, moved to where the fringes agree; as it is where they do not
    /// tell, and [`NONE`] where they lie too far off for one of the two to be right.
    fn corrected(&self, x: usize, y: usize, dots: Plane) -> Plane {
        let mut plane = dots;
        match self.settle(x, y, &mut plane) {
            None => dots,
            Some(moved) if self.period(x, y, &plane).is_some_and(|p| moved.abs() <= REACH_FRINGES * p) => plane,
            Some(_) => NONE,
        }
    }

    /// `plane`, continued from known surface to a place the speckle match left empty, if the fringes agree there
    /// and the speckle clearly says that it is not the next fringe (at the pixels `new`, by column and row).
    /// `back` is how far the speckle was from the fringes when it was taken.
    fn continued(&self, x: usize, y: usize, mut plane: Plane, back: f32, new: impl Fn(usize, usize) -> bool) -> Option<Plane> {
        self.settle(x, y, &mut plane).filter(|moved| moved.abs() <= CONTINUED_REACH_PX)?;
        let period = self.period(x, y, &plane)?;
        // (No answer for one of the three is no.)
        let at = |by: f32| self.speckle_match(x, y, &plane, back + by, &new);
        let own = at(0.0)?;
        (own >= SPECKLE_MATCH && own >= at(period)? + SPECKLE_MARGIN && own >= at(-period)? + SPECKLE_MARGIN).then_some(plane)
    }

    /// How well the speckle pictures match on `plane` moved by `by` pixels, at the pixels `of` (column, row) around `x`, `y`:
    /// their correlation, -1 to 1. `None` where that cannot be told (the side of the picture, no speckle).
    fn speckle_match(&self, x: usize, y: usize, plane: &Plane, by: f32, of: impl Fn(usize, usize) -> bool) -> Option<f32> {
        const R: usize = SPECKLE_RADIUS;
        let (plane, last) = ([plane[0] + by, plane[1], plane[2]], (self.w - 1) as f32);
        let (left, right) = (&self.speckle.0.data, &self.speckle.1.data);
        // Counted from the grey level in the middle: a bright picture with faint speckle would lose it in rounding.
        let middle = left[y * self.w + x] as f32;
        let (mut n, mut l1, mut r1, mut l2, mut r2, mut lr) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
        for yy in y.saturating_sub(R)..(y + R + 1).min(self.h) {
            let (row, dy) = (yy * self.w..(yy + 1) * self.w, yy as f32 - y as f32);
            let (left, right) = (&left[row.clone()], &right[row]);
            for xx in x.saturating_sub(R)..(x + R + 1).min(self.w) {
                let xr = lands(&plane, x, xx as f32 - x as f32, dy);
                if !(xr >= 0.0 && xr < last) || !of(xx, yy) {
                    continue;
                }
                let (i, f) = split(xr);
                let (l, a, b) = (left[xx] as f32 - middle, right[i] as f32 - middle, right[i + 1] as f32 - middle);
                let r = a + (b - a) * f;
                n += 1.0;
                l1 += l;
                r1 += r;
                l2 += l * l;
                r2 += r * r;
                lr += l * r;
            }
        }
        let (vl, vr) = (n * l2 - l1 * l1, n * r2 - r1 * r1);
        (n >= SPECKLE_LEAST as f32 && vl > 0.0 && vr > 0.0).then(|| (n * lr - l1 * r1) / (vl * vr).sqrt())
    }
}

/// Least squares for a plane through samples `(dx, dy, disparity, weight)` near `start`: first those
/// within `gates[0].0` of it, then those near the first plane. `None` with fewer than the number beside the gate.
fn fit(samples: &[(f32, f32, f32, f32)], start: f32, gates: [(f32, usize); 2]) -> Option<Plane> {
    let mut p = [0.0f32; 3];
    for (gate, least) in gates {
        let (mut n, mut m, mut v) = (0, [0.0f32; 6], [0.0f32; 3]);
        for &(dx, dy, d, k) in samples {
            let d = d - start;
            // (False for a missing value.)
            if (d - (p[0] + p[1] * dx + p[2] * dy)).abs() <= gate {
                n += 1;
                for (s, t) in m.iter_mut().zip([1.0, dx, dy, dx * dx, dx * dy, dy * dy]) {
                    *s += k * t;
                }
                for (s, t) in v.iter_mut().zip([1.0, dx, dy]) {
                    *s += k * t * d;
                }
            }
        }
        if n < least {
            return None;
        }
        p = solve3(m, v)?;
    }
    Some([p[0] + start, p[1], p[2]])
}

/// What [`fill`] goes by.
pub(crate) struct Known<'a> {
    /// Disparity by the fringes where a pixel can read them, else by the speckle match (NaN: neither).
    pub disparity: &'a [f32],
    /// The part of it the fringes placed.
    pub placed: &'a [f32],
    /// Fringe amplitude of the left picture, and what a pixel needs to read its phase.
    pub modulation: &'a [f32],
    pub min_modulation: f32,
    pub width: usize,
    pub height: usize,
}

/// `placed` with the pixels added whose fringes are too faint to read alone. `shift` is how far the
/// movement took the fringes from the speckle at a pixel. `None` if the fringes are not four
/// quarter-period steps.
pub(crate) fn fill(known: &Known, speckle: (&RgbImage, &RgbImage), fringes: &FringeImages, shift: impl Fn(usize, usize) -> f32 + Sync) -> Option<Vec<f32>> {
    let _prof = scancraft_core::prof::span("hybrid.faint");
    let (w, h) = (known.width, known.height);
    let (left, right) = (Signal::new(&fringes.left)?, Signal::new(&fringes.right)?);
    if w <= 2 * RADIUS || h <= 2 * RADIUS || left.0.len() != w * h || right.0.len() != w * h {
        return None;
    }
    let pitch = Pitch::new(&right, w, h);
    // (A signal is twice as long as the amplitude.)
    let limit = 2.0 * BRIGHT * known.min_modulation;
    let (left, right) = (left.without_bright(limit), right.without_bright(limit));
    let pair = Pair { left: &left, right: &right, pitch: &pitch, disparity: known.disparity, speckle, w, h };
    let faint = |i: usize| known.modulation[i] < known.min_modulation;

    // The planes at every STEP-th pixel.
    let (nw, nh) = (w.div_ceil(STEP), h.div_ceil(STEP));
    let mut nodes: Vec<Plane> = (0..nw * nh).into_par_iter().with_min_len(256).map(|n| {
        let (x, y) = (n % nw * STEP, n / nw * STEP);
        let i = y * w + x;
        if !known.placed[i].is_nan() {
            // The slope from the pixels to either side, or the one there is.
            let slope = |before: bool, after: bool, by: usize| {
                let mut sides = [(before, i.wrapping_sub(by), i), (after, i, i + by)].into_iter()
                    .filter(|s| s.0).map(|(_, a, b)| known.placed[b] - known.placed[a]).filter(|d| d.abs() <= STEEP);
                match (sides.next(), sides.next()) {
                    (Some(a), Some(b)) => (a + b) / 2.0,
                    (a, _) => a.unwrap_or(0.0),
                }
            };
            return [known.placed[i], slope(x > 0, x + 1 < w, 1), slope(y > 0, y + 1 < h, w)];
        }
        if known.disparity[i].is_nan() {
            return NONE;
        }
        let (mut samples, mut n) = ([(0.0, 0.0, f32::NAN, 0.0); (2 * RADIUS + 1).pow(2)], 0);
        for yy in y.saturating_sub(RADIUS)..(y + RADIUS + 1).min(h) {
            for xx in x.saturating_sub(RADIUS)..(x + RADIUS + 1).min(w) {
                let i = yy * w + xx;
                let weight = if known.placed[i].is_nan() { 1.0 } else { FRINGE_WEIGHT };
                samples[n] = (xx as f32 - x as f32, yy as f32 - y as f32, known.disparity[i], weight);
                n += 1;
            }
        }
        let Some(dots) = fit(&samples[..n], known.disparity[i], [(1.5, 16), (0.75, 24)]) else { return NONE };
        pair.corrected(x, y, dots)
    }).collect();

    // Continued into what the speckle match left empty.
    let near = |n: usize| {
        let (c, r) = ((n % nw) as isize, (n / nw) as isize);
        (-1..=1).flat_map(move |dr| (-1..=1).map(move |dc| (c + dc, r + dr)))
            .filter(move |&(c, r)| c >= 0 && r >= 0 && c < nw as isize && r < nh as isize)
            .map(move |(c, r)| r as usize * nw + c as usize)
    };
    let empty = |nodes: &[Plane], n: usize| nodes[n][0].is_nan() && {
        let i = n / nw * STEP * w + n % nw * STEP;
        faint(i) && known.disparity[i].is_nan()
    };
    let mut edge: Vec<usize> = (0..nw * nh).into_par_iter().with_min_len(4096).filter(|&n| empty(&nodes, n) && near(n).any(|m| !nodes[m][0].is_nan())).collect();
    // (Kept all the same: left empty, the gap would count as new ground for the nodes beside it.)
    let mut unsure = vec![false; nodes.len()];
    for _ in 0..ROUNDS {
        let added: Vec<(usize, Plane, bool)> = edge.par_iter().with_min_len(32).filter_map(|&n| {
            let (c, r) = (n % nw, n / nw);
            let (x, y) = (c * STEP, r * STEP);
            const R: usize = RADIUS / STEP;
            let (mut samples, mut k) = ([(0.0, 0.0, f32::NAN, 0.0); (2 * R + 1).pow(2)], 0);
            for rr in r.saturating_sub(R)..(r + R + 1).min(nh) {
                for cc in c.saturating_sub(R)..(c + R + 1).min(nw) {
                    samples[k] = ((cc as f32 - c as f32) * STEP as f32, (rr as f32 - r as f32) * STEP as f32, nodes[rr * nw + cc][0], 1.0);
                    k += 1;
                }
            }
            let start = near(n).map(|m| nodes[m][0]).find(|d| !d.is_nan())?;
            let plane = fit(&samples[..k], start, [(2.0, LEAST_NODES), (1.0, LEAST_NODES)])?;
            // The new ground has to show the speckle itself: at an edge, the known side matches only too well.
            const S: usize = SPECKLE_RADIUS;
            let (mut new, mut dark, mut count) = ([false; (2 * S + 1).pow(2)], [false; (2 * S + 1).pow(2)], 0);
            let place = |xx: usize, yy: usize| (yy + S - y) * (2 * S + 1) + xx + S - x;
            for yy in y.saturating_sub(S)..(y + S + 1).min(h) {
                for xx in x.saturating_sub(S)..(x + S + 1).min(w) {
                    let k = place(xx, yy);
                    dark[k] = faint(yy * w + xx);
                    new[k] = dark[k] && nodes[yy / STEP * nw + xx / STEP][0].is_nan();
                    count += new[k] as usize;
                }
            }
            let enough = count >= SPECKLE_LEAST;
            let of = if enough { &new } else { &dark };
            Some((n, pair.continued(x, y, plane, -shift(x, y), |xx, yy| of[place(xx, yy)])?, !enough))
        }).collect();
        if added.is_empty() {
            break;
        }
        for &(n, plane, gap) in &added {
            (nodes[n], unsure[n]) = (plane, gap);
        }
        edge = added.iter().flat_map(|&(n, ..)| near(n)).filter(|&n| empty(&nodes, n)).collect();
        edge.sort_unstable();
        edge.dedup();
    }

    // Each pixel from the nodes around it whose planes agree there. One without a speckle match of its own
    // needs all of them: outside the last one nothing was looked at.
    let mut out = known.placed.to_vec();
    out.par_chunks_mut(w).with_min_len(16).enumerate().for_each(|(y, row)| {
        for (x, out) in row.iter_mut().enumerate() {
            if !out.is_nan() || !faint(y * w + x) && known.disparity[y * w + x].is_nan() {
                continue;
            }
            let (mut first, mut sum, mut n, mut all) = (f32::NAN, 0.0, 0.0, true);
            for r in y / STEP..=y.div_ceil(STEP).min(nh - 1) {
                for c in x / STEP..=x.div_ceil(STEP).min(nw - 1) {
                    let p = nodes[r * nw + c];
                    if p[0].is_nan() || unsure[r * nw + c] {
                        all = false;
                        continue;
                    }
                    let d = p[0] + p[1] * (x as f32 - (c * STEP) as f32) + p[2] * (y as f32 - (r * STEP) as f32);
                    if first.is_nan() {
                        first = d;
                    }
                    if (d - first).abs() <= 1.0 {
                        sum += d;
                        n += 1.0;
                    }
                }
            }
            if n > 0.0 && (all || !known.disparity[y * w + x].is_nan()) {
                *out = sum / n;
            }
        }
    });
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::{render, rig};
    use crate::{hybrid_depth_filled, hybrid_depth_moving, DotFill, HybridParams};
    use scancraft_core::{DepthMap, PinholeIntrinsics, StereoRig};

    const W: usize = 640;
    const H: usize = 160;

    fn wide() -> StereoRig {
        StereoRig { width: W as u32, height: H as u32, intrinsics: PinholeIntrinsics { cx: 170.0, cy: 80.0, ..rig().intrinsics }, ..rig() }
    }

    type Scene = (RgbImage, RgbImage, FringeImages);

    /// The scene as dark paint shows it: brightness swings of `dots` and `stripes` times the full ones
    /// for the left columns `dark` and where the right camera sees them (`disparity`), and a camera
    /// that adds up to `noise` grey levels either way.
    fn painted(scene: &Scene, rig: &StereoRig, z: f32, dark: std::ops::Range<i32>, dots: f32, stripes: f32, noise: f32) -> Scene {
        let d = rig.disparity_from_depth(z).round() as i32;
        let mut seed = 11u32;
        let mut paint = |image: &RgbImage, by: f32, shift: i32| {
            let data = image.data.iter().enumerate().map(|(i, v)| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                let n = ((seed >> 8) as f32 / (1u32 << 24) as f32 * 2.0 - 1.0) * noise;
                let by = if dark.contains(&((i % W) as i32 + shift)) { by } else { 1.0 };
                (100.0 + (*v as f32 - 100.0) * by + n).round().clamp(0.0, 255.0) as u8
            }).collect();
            RgbImage { data, ..image.clone() }
        };
        let (l, r) = (paint(&scene.0, dots, 0), paint(&scene.1, dots, d));
        let left = scene.2.left.iter().map(|m| paint(m, stripes, 0)).collect();
        let right = scene.2.right.iter().map(|m| paint(m, stripes, d)).collect();
        (l, r, FringeImages { left, right })
    }

    fn params(dot_fill: DotFill) -> HybridParams {
        HybridParams { min_mm: 250.0, max_mm: 450.0, dot_fill, follow_movement: true, ..HybridParams::default() }
    }

    /// Share of the pixels of columns `xs` and rows `ys` that have depth, their median error, and the
    /// share that is about half a fringe off or more.
    fn quality(depth: &DepthMap, xs: std::ops::Range<u32>, ys: std::ops::Range<u32>, z: impl Fn(u32) -> f32) -> (f32, f32, f32) {
        let all = xs.len() as f32 * ys.len() as f32;
        let mut e: Vec<f32> = ys.flat_map(|y| xs.clone().map(move |x| (x, y))).filter_map(|(x, y)| Some((depth.get_depth_mm(x, y)? - z(x)).abs())).collect();
        e.sort_by(f32::total_cmp);
        let wrong = e.iter().filter(|e| **e > 4.0).count() as f32;
        (e.len() as f32 / all, e.get(e.len() / 2).copied().unwrap_or(f32::NAN), wrong / all)
    }

    #[test]
    fn faint_fringes_read_together_place_dark_paint_better_than_the_speckle() {
        let rig = wide();
        // Turned away: 300 mm at the axis, 0.3 mm nearer or farther per mm.
        let scene = render(&rig, |s| 300.0 + 0.3 * s);
        let z = |x: u32| 300.0 / (1.0 - 0.3 * (x as f32 - 170.0) / 742.28);
        let (l, r, f) = painted(&scene, &rig, 325.0, -400..1000, 0.06, 0.025, 1.0);
        let run = |fill: DotFill| {
            let (placed, filled) = hybrid_depth_filled(&l, &r, Some(&f), &rig, &params(fill));
            assert!(quality(&placed, 300..560, 12..148, z).0 < 0.01, "no pixel can read its own phase");
            quality(&filled.unwrap(), 300..560, 12..148, z)
        };
        let (speckle, together) = (run(DotFill::WeakFringes), run(DotFill::FaintFringes));
        println!("speckle {speckle:?}, together {together:?}");
        assert!(speckle.0 > 0.6 && together.0 > 0.9 && together.2 == 0.0, "{together:?}");
        assert!(together.1 < 0.6 * speckle.1, "{together:?} against {speckle:?}");
    }

    /// `above` for the rows up to 80, `below` from there on.
    fn stacked(above: &Scene, below: &Scene) -> Scene {
        let join = |a: &RgbImage, b: &RgbImage| RgbImage { data: [&a.data[..80 * W], &b.data[80 * W..]].concat(), ..a.clone() };
        let all = |a: &[RgbImage], b: &[RgbImage]| a.iter().zip(b).map(|(a, b)| join(a, b)).collect();
        (join(&above.0, &below.0), join(&above.1, &below.1), FringeImages { left: all(&above.2.left, &below.2.left), right: all(&above.2.right, &below.2.right) })
    }

    #[test]
    fn a_dark_spot_the_speckle_match_leaves_empty_is_continued_from_its_rim_but_never_over_an_edge() {
        let rig = wide();
        let near = render(&rig, |_| 300.0);
        // A fringe (about 10 pixels) further back or nearer: to the fringes alone it looks the same.
        let period = TAU / Pitch::new(&Signal::new(&near.2.right).unwrap(), W, H).at(300.0, 80).abs();
        let at = |fringes: f32| rig.depth_from_disparity(rig.disparity_from_depth(300.0) - fringes * period).unwrap();
        // Dark from row 80 on, where the surface goes on or lies elsewhere. (Side by side the strip only one
        // camera sees would keep the two apart; one above the other nothing does.)
        let run = |above: &Scene, z: f32, dots: f32, stripes: f32, noise: f32, fill| {
            let scene = stacked(above, &painted(&render(&rig, |_| z), &rig, z, -400..1000, dots, stripes, noise));
            hybrid_depth_moving(&scene.0, &scene.1, Some(&scene.2), &rig, &params(fill)).1.unwrap()
        };
        let goes_on = |fill| quality(&run(&near, 300.0, 0.008, 0.03, 0.4, fill), 300..560, 82..98, |_| 300.0);
        let (before, now) = (goes_on(DotFill::WeakFringes), goes_on(DotFill::FaintFringes));
        println!("goes on {before:?} {now:?}");
        assert!(before.0 < 0.4, "the speckle match leaves it empty: {before:?}");
        assert!(now.0 > 0.7 && now.1 < 0.1, "{now:?}");
        // From the first row behind the edge.
        let dark = painted(&near, &rig, 300.0, -400..1000, 0.05, 0.03, 0.4);
        for (name, above, fringes) in [("a fringe back", &near, 1.0), ("a fringe nearer", &near, -1.0), ("two back", &near, 2.0), ("three back", &near, 3.0), ("two nearer", &near, -2.0), ("half a fringe back", &near, 0.5), ("dark over darker", &dark, 1.0)] {
            let z = at(fringes);
            let d = run(above, z, 0.008, 0.03, 0.4, DotFill::FaintFringes);
            let (beside, beyond) = (quality(&d, 300..560, 80..83, |_| z), quality(&d, 300..560, 83..98, |_| z));
            println!("{name} ({z:.1} mm): first rows {beside:?}, then {beyond:?}");
            // (The windows of the speckle match reach over the edge by three rows themselves.)
            assert!(beside.2 < 0.65 && beyond.2 < 0.001, "{name}: carried on over the edge: {beside:?} {beyond:?}");
        }
        // Half a fringe further on the stripes themselves say no, once the bright side has no say in them.
        let z = at(0.5);
        let q = quality(&run(&near, z, 0.008, 0.03, 0.4, DotFill::FaintFringes), 300..560, 80..83, |_| z);
        assert!(q.2 < 0.05, "{q:?}");
        // Behind the edge nothing at all: no light comes back.
        let nothing = run(&near, 300.0, 0.0, 0.0, 0.0, DotFill::FaintFringes);
        let q = quality(&nothing, 300..560, 83..98, |_| 300.0);
        assert!(q.0 == 0.0, "surface in empty air: {q:?}");
    }

    #[test]
    fn a_hole_or_a_slit_in_dark_paint_is_not_bridged() {
        let rig = wide();
        let near = rig.disparity_from_depth(300.0).round();
        let period = TAU / Pitch::new(&Signal::new(&render(&rig, |_| 300.0).2.right).unwrap(), W, H).at(300.0, 80).abs();
        // Paint with dots good enough to start from, and a fringe behind it (it looks the same to the fringes)
        // darker paint whose dots are not.
        let dark = |d: f32, dots: f32| {
            let z = rig.depth_from_disparity(d).unwrap();
            (z, painted(&render(&rig, |_| z), &rig, z, -400..1000, dots, 0.03, 0.4))
        };
        let ((z, paint), (_, behind)) = (dark(near, 0.06), dark(near - period.round(), 0.008));
        for (name, w, h) in [("hole", 12, 12), ("slit", 1000, 10)] {
            let on = |x: i32, y: i32, in_by: i32| {
                let (x, y) = ((x - 300).rem_euclid(40), (y - 20).rem_euclid(40));
                (w > 40 || (in_by..w - in_by).contains(&x)) && (in_by..h - in_by).contains(&y)
            };
            let scene = with_spots(&paint, &behind, near, |x, y| on(x, y, 0));
            let map = hybrid_depth_filled(&scene.0, &scene.1, Some(&scene.2), &rig, &params(DotFill::FaintFringes)).1.unwrap();
            let share = |inside: bool| {
                let of: Vec<_> = (20..140).flat_map(|y| (300..540).map(move |x| (x, y))).filter(|&(x, y)| if inside { on(x, y, 4) } else { !on(x, y, -3) }).collect();
                of.iter().filter(|&&(x, y)| map.get_depth_mm(x as u32, y as u32).is_some_and(|v| (v - z).abs() < 2.0)).count() as f32 / of.len() as f32
            };
            // (The outermost 4 pixels do get some of the paint's surface: the windows reach over the edge.)
            println!("{name}: {} of the middle closed, {} of the paint around it there", share(true), share(false));
            assert!(share(true) < 0.12 && share(false) > 0.9, "{name}: {} closed, {} around", share(true), share(false));
        }
    }

    #[test]
    fn dots_too_faint_for_tracking_are_enough_where_a_pixel_can_read_its_stripes() {
        let rig = wide();
        let scene = render(&rig, |_| 300.0);
        for stripes in [0.09, 0.3, 1.0] {
            let scene = painted(&scene, &rig, 300.0, -400..1000, 0.03, stripes, 0.4);
            let of = |fill| quality(&hybrid_depth_filled(&scene.0, &scene.1, Some(&scene.2), &rig, &params(fill)).1.unwrap(), 300..560, 12..148, |_| 300.0);
            let (before, now) = (of(DotFill::WeakFringes), of(DotFill::FaintFringes));
            assert!(before.0 < 0.1 && now.0 > 0.85 && now.1 < 0.1 && now.2 < 0.001, "stripes {stripes}: {before:?} -> {now:?}");
        }
    }

    #[test]
    fn a_steep_surface_stays_smooth_around_a_dark_pixel() {
        // 1.2 pixels of disparity from one column to the next, all but some single pixels placed by the fringes.
        let (w, h) = (64usize, 32usize);
        let truth: Vec<f32> = (0..w * h).map(|i| 50.0 + 1.2 * (i % w) as f32).collect();
        let dark = |i: usize| i % w % 6 == 3 && i / w % 6 == 2;
        let placed: Vec<f32> = truth.iter().enumerate().map(|(i, d)| if dark(i) { f32::NAN } else { *d }).collect();
        let modulation: Vec<f32> = (0..w * h).map(|i| if dark(i) { 0.0 } else { 40.0 }).collect();
        let grey = RgbImage { width: w as u32, height: h as u32, channels: 1, data: vec![100; w * h] };
        let known = Known { disparity: &truth, placed: &placed, modulation: &modulation, min_modulation: 4.0, width: w, height: h };
        let out = fill(&known, (&grey, &grey), &FringeImages { left: vec![grey.clone(); 4], right: vec![grey.clone(); 4] }, |_, _| 0.0).unwrap();
        for i in (0..w * h).filter(|&i| dark(i)) {
            assert!((out[i] - truth[i]).abs() < 0.05, "{}, {}: {} for {}", i % w, i / w, out[i], truth[i]);
        }
    }

    #[test]
    fn nothing_hangs_between_two_dark_surfaces() {
        between_steps(6.0, 0.03, 0.03);
        // The brighter one's fringes reach into the windows of the other.
        between_steps(7.0, 0.06, 0.02);
        between_steps(7.0, 0.02, 0.06);
    }

    fn between_steps(step_px: f32, near_stripes: f32, far_stripes: f32) {
        let rig = wide();
        let dark = |z: f32, stripes| painted(&render(&rig, |_| z), &rig, z, -400..1000, 0.06, stripes, 0.4);
        let (near, far) = (300.0, rig.depth_from_disparity(rig.disparity_from_depth(300.0) - step_px).unwrap());
        // Steps every 20 rows.
        let (a, b) = (dark(near, near_stripes), dark(far, far_stripes));
        let rows = |a: &RgbImage, b: &RgbImage| RgbImage { data: (0..W * H).map(|i| if i / W / 20 % 2 == 0 { a.data[i] } else { b.data[i] }).collect(), ..a.clone() };
        let all = |a: &[RgbImage], b: &[RgbImage]| a.iter().zip(b).map(|(a, b)| rows(a, b)).collect();
        let f = FringeImages { left: all(&a.2.left, &b.2.left), right: all(&a.2.right, &b.2.right) };
        let (l, r) = (rows(&a.0, &b.0), rows(&a.1, &b.1));
        let between = |fill| {
            let d = hybrid_depth_filled(&l, &r, Some(&f), &rig, &params(fill)).1.unwrap();
            let z: Vec<f32> = (12..148).flat_map(|y| (300..560).map(move |x| (x, y))).filter_map(|(x, y)| d.get_depth_mm(x, y)).collect();
            (z.iter().filter(|z| **z > near + 1.0 && **z < far - 1.0).count(), z.len())
        };
        let (before, now) = (between(DotFill::WeakFringes), between(DotFill::FaintFringes));
        println!("between {near} and {far}, stripes {near_stripes} and {far_stripes}: {before:?} -> {now:?}");
        assert!(now.1 > 25_000 && now.0 * 200 < now.1, "{now:?}");
    }

    #[test]
    fn what_tracking_uses_does_not_change_by_the_fill() {
        let rig = wide();
        // Full stripes, and dots that fade from clear to under what the match for tracking needs.
        let scene = render(&rig, |s| 300.0 + 0.2 * s);
        for dots in [0.06, 0.035, 0.025] {
            let faded = painted(&scene, &rig, 310.0, -400..1000, dots, 1.0, 1.0);
            let clear = painted(&render(&rig, |_| 320.0), &rig, 320.0, -400..1000, 0.5, 1.0, 1.0);
            let (l, r, f) = stacked(&clear, &faded);
            let run = |fill| hybrid_depth_moving(&l, &r, Some(&f), &rig, &params(fill));
            let (before, now) = (run(DotFill::WeakFringes), run(DotFill::FaintFringes));
            assert!(before.0.data.iter().filter(|d| **d > 0).count() > 10_000);
            assert!(before.0.data == now.0.data, "dots {dots}: other pixels for tracking");
            assert_eq!(before.2.unwrap().shift_px(), now.2.unwrap().shift_px(), "dots {dots}: another movement");
        }
    }

    #[test]
    fn a_dark_spot_is_continued_too_where_the_scene_moved_between_the_dots_and_the_stripes() {
        let rig = wide();
        // The stripes were taken where everything had come 1.5 pixels nearer.
        let z = rig.depth_from_disparity(rig.disparity_from_depth(300.0) + 1.5).unwrap();
        let (dots, stripes) = (render(&rig, |_| 300.0), render(&rig, |_| z));
        let moved: Scene = (dots.0, dots.1, stripes.2);
        let scene = stacked(&moved, &painted(&moved, &rig, 300.0, -400..1000, 0.008, 0.03, 0.4));
        let (_, d, movement) = hybrid_depth_moving(&scene.0, &scene.1, Some(&scene.2), &rig, &params(DotFill::FaintFringes));
        assert!((movement.unwrap().shift_px().unwrap() - 1.5).abs() < 0.2);
        let q = quality(&d.unwrap(), 300..560, 82..98, |_| z);
        assert!(q.0 > 0.7 && q.1 < 0.1, "{q:?}");
    }

    #[test]
    fn dots_too_faint_for_tracking_start_the_fill_and_what_the_stripes_place_alone_stays() {
        let rig = wide();
        let scene = render(&rig, |_| 300.0);
        let run = |scene: &Scene, fill| hybrid_depth_filled(&scene.0, &scene.1, Some(&scene.2), &rig, &params(fill));
        // Dark all over: no rim to continue from.
        let dark = painted(&scene, &rig, 300.0, -400..1000, 0.03, 0.03, 0.4);
        let of = |fill| quality(&run(&dark, fill).1.unwrap(), 300..560, 12..148, |_| 300.0);
        let (before, now) = (of(DotFill::WeakFringes), of(DotFill::FaintFringes));
        assert!(before.0 < 0.1 && now.0 > 0.9 && now.1 < 0.1, "{before:?} {now:?}");
        // Narrow bright strips on dark ground two pixels of disparity behind them.
        let back = rig.depth_from_disparity(rig.disparity_from_depth(300.0) - 2.5).unwrap();
        let behind = painted(&render(&rig, |_| back), &rig, back, -400..1000, 0.06, 0.03, 0.4);
        let strips = |a: &RgbImage, b: &RgbImage| RgbImage { data: (0..W * H).map(|i| if i / W % 16 < 3 { a.data[i] } else { b.data[i] }).collect(), ..a.clone() };
        let all = |a: &[RgbImage], b: &[RgbImage]| a.iter().zip(b).map(|(a, b)| strips(a, b)).collect();
        let f = FringeImages { left: all(&scene.2.left, &behind.2.left), right: all(&scene.2.right, &behind.2.right) };
        let (placed, filled) = run(&(strips(&scene.0, &behind.0), strips(&scene.1, &behind.1), f), DotFill::FaintFringes);
        let filled = filled.unwrap();
        let (of, same) = placed.data.iter().zip(&filled.data).filter(|(p, _)| **p > 0).fold((0, 0), |(n, k), (p, f)| (n + 1, k + (p == f) as usize));
        assert!(of > 1000 && same == of, "{same} of {of}");
    }

    #[test]
    fn dark_paint_without_stripes_goes_by_the_dots_alone() {
        let rig = wide();
        let scene = render(&rig, |_| 300.0);
        // Dots as in dark paint, but stripes that are nothing but noise, under bright rows with good ones: how wide
        // the stripes are is known, not where they are.
        let hole = stacked(&scene, &painted(&scene, &rig, 300.0, -400..1000, 0.06, 0.0, 1.0));
        let d = hybrid_depth_filled(&hole.0, &hole.1, Some(&hole.2), &rig, &params(DotFill::FaintFringes)).1.unwrap();
        let mut off: Vec<f32> = (86..120).flat_map(|y| (300..560).map(move |x| (x, y))).filter_map(|(x, y)| Some((d.get_depth_mm(x, y)? - 300.0).abs())).collect();
        off.sort_by(f32::total_cmp);
        println!("without stripes: {} filled, 95 % within {} mm", off.len(), off[off.len() * 95 / 100]);
        assert!(off.len() > 6_000 && off[off.len() * 95 / 100] < 0.8);
    }

    #[test]
    fn a_correction_that_does_not_settle_is_not_used() {
        // Fringes of another pitch than the one measured for the place: every correction misses.
        let a = speckle(5, 100, 40);
        let fringes = |per_px: f32| signal(W, H, |_, _| 3.0, move |x, _| per_px * x as f32);
        let (right, left) = (fringes(-0.9), signal(W, H, |_, _| 3.0, |x, _| -0.9 * (x as f32 - 100.0)));
        let settled = |measured: f32| {
            let pitch = Pitch::new(&fringes(measured), W, H);
            let pair = Pair { left: &left, right: &right, pitch: &pitch, disparity: &vec![f32::NAN; W * H], speckle: (&a, &a), w: W, h: H };
            pair.settle(300, 80, &mut [101.0, 0.0, 0.0])
        };
        assert!(settled(-0.9).is_some_and(|moved| (moved + 1.0).abs() < 0.05));
        assert!(settled(-0.35).is_none());
    }

    /// Speckle of `grey` and a level or two more or less, by a seed.
    fn speckle(seed: u32, grey: u8, by: u8) -> RgbImage {
        let mut s = seed;
        let data = (0..W * H).map(|_| {
            s = s.wrapping_mul(1664525).wrapping_add(1013904223);
            grey - by + ((s >> 16) % (2 * by as u32 + 1)) as u8
        }).collect();
        RgbImage { width: W as u32, height: H as u32, channels: 1, data }
    }

    fn with_pair<T>(speckle: (&RgbImage, &RgbImage), per_px: f32, disparity: f32, run: impl Fn(&Pair) -> T) -> T {
        let right = signal(W, H, |_, _| 3.0, |x, _| per_px * x as f32);
        let left = signal(W, H, |_, _| 3.0, |x, _| per_px * (x as f32 - disparity));
        let pitch = Pitch::new(&right, W, H);
        run(&Pair { left: &left, right: &right, pitch: &pitch, disparity: &vec![f32::NAN; W * H], speckle, w: W, h: H })
    }

    #[test]
    fn faint_speckle_in_a_bright_picture_is_compared_without_rounding_it_away() {
        // One pixel in 16 a grey level brighter, in two pictures that have nothing to do with each other.
        let rare = |seed| {
            let s = speckle(seed, 128, 127);
            RgbImage { data: s.data.iter().map(|v| 245 + (*v < 16) as u8).collect(), ..s }
        };
        let (a, b) = (rare(5), rare(77));
        let exact = |x: usize| {
            let window = || (74..87).flat_map(|y| (x - 6..x + 7).map(move |x| y * W + x));
            let mean = |of: &dyn Fn(usize) -> f64| window().map(of).sum::<f64>() / 169.0;
            let (l, r) = (|i: usize| a.data[i] as f64, |i: usize| b.data[i] as f64);
            let (ml, mr) = (mean(&l), mean(&r));
            mean(&|i| (l(i) - ml) * (r(i) - mr)) / (mean(&|i| (l(i) - ml).powi(2)) * mean(&|i| (r(i) - mr).powi(2))).sqrt()
        };
        for x in (40..600).step_by(3) {
            let c = with_pair((&a, &b), -0.6, 0.0, |p| p.speckle_match(x, 80, &[0.0; 3], 0.0, |_, _| true)).unwrap();
            assert!((c as f64 - exact(x)).abs() < 0.001, "{c}, exactly {}", exact(x));
        }
    }

    #[test]
    fn where_the_next_fringe_cannot_be_compared_nothing_is_said() {
        let a = speckle(5, 100, 40);
        let flat = RgbImage { data: vec![100; W * H], ..a.clone() };
        // Lands 7 pixels from the side: there it can be compared, a fringe further on it cannot.
        with_pair((&a, &a), -0.6, 100.0, |p| {
            let plane = [100.0, 0.0, 0.0];
            let period = p.period(107, 80, &plane).unwrap();
            assert!((period - TAU / 0.6).abs() < 0.3, "{period}");
            assert!(p.speckle_match(107, 80, &plane, 0.0, |_, _| true).is_some());
            assert!(p.speckle_match(107, 80, &plane, period, |_, _| true).is_none());
        });
        assert!(with_pair((&a, &flat), -0.6, 0.0, |p| p.speckle_match(300, 80, &[0.0; 3], 0.0, |_, _| true)).is_none());
        // No fringes: no period.
        assert!(with_pair((&a, &a), -0.05, 0.0, |p| p.period(300, 80, &[0.0; 3])).is_none());
    }

    #[test]
    fn the_fringes_move_the_plane_of_the_dots_only_where_they_can_be_right() {
        let a = speckle(5, 100, 40);
        // The dots are 3.6 pixels off: nearer to the right fringe where one is 10.5 pixels wide, to the next where it is 7.
        let corrected = |per_px: f32, dots: f32| with_pair((&a, &a), per_px, 100.0, |p| p.corrected(300, 80, [dots, 0.0, 0.0])[0]);
        assert!((corrected(-0.6, 103.6) - 100.0).abs() < 0.05);
        assert!(corrected(-0.9, 103.6).is_nan(), "moved to the wrong fringe: {}", corrected(-0.9, 103.6));
        // Noise moves nothing, however few pixels of the window count: few agree with anything.
        let mut seed = 3u32;
        let mut random = || { seed = seed.wrapping_mul(1664525).wrapping_add(1013904223); (seed >> 16) as f32 / 32768.0 - 1.0 };
        let pitch = Pitch::new(&signal(W, H, |_, _| 3.0, |x, _| -0.6 * x as f32), W, H);
        for size in [1, 2, 4, 9] {
            // One window beside the other, noise in a corner of each.
            let mut noise = || Signal((0..W * H).map(|i| { let v = [random(), random()]; if (i % W) % 9 < size && (i / W) % 9 < size { v } else { [0.0; 2] } }).collect());
            let (left, right) = (noise(), noise());
            let pair = Pair { left: &left, right: &right, pitch: &pitch, disparity: &vec![f32::NAN; W * H], speckle: (&a, &a), w: W, h: H };
            let moved = (0..700).filter(|i| pair.corrected(148 + i % 50 * 9, 13 + i / 50 * 9, [99.0, 0.0, 0.0])[0] != 99.0).count();
            assert!(moved < 3, "{moved} of 700 windows with {size} x {size} pixels of noise moved");
        }
    }

    #[test]
    fn the_surface_is_continued_only_where_the_dots_say_which_fringe_it_is() {
        let (a, b) = (speckle(5, 100, 40), speckle(77, 100, 40));
        let on = |s: (&RgbImage, &RgbImage), x: usize, plane: f32, back: f32| with_pair(s, -0.6, 100.0, |p| p.continued(x, 80, [plane, 0.0, 0.0], back, |_, _| true).map(|p| p[0]));
        // The dots of the right picture are those of the left, 100 pixels on.
        let right = RgbImage { data: (0..W * H).map(|i| a.data[i - i % W + (i % W + 100).min(W - 1)]).collect(), ..a.clone() };
        assert!((on((&a, &right), 300, 100.4, 0.0).unwrap() - 100.0).abs() < 0.05);
        assert!(on((&a, &b), 300, 100.4, 0.0).is_none(), "other dots");
        assert!(on((&a, &right), 300, 100.0 + TAU / 0.6, 0.0).is_none(), "the next fringe");
        assert!(on((&a, &right), 300, 101.5, 0.0).is_none(), "further than a step may go");
        assert!(on((&a, &right), 300, 100.0, 3.0).is_none(), "dots from elsewhere");
        // At the side of the right picture the next fringe cannot be compared.
        assert!(on((&a, &right), 107, 100.0, 0.0).is_none());
        let left = RgbImage { data: (0..W * H).map(|i| a.data[i - i % W + (i % W).saturating_sub(100)]).collect(), ..a.clone() };
        let on_other_side = |x: usize| with_pair((&a, &left), -0.6, -100.0, |p| p.continued(x, 80, [-100.0, 0.0, 0.0], 0.0, |_, _| true).is_some());
        assert!(on_other_side(500) && !on_other_side(W - 1 - 107));
        // Dots that match a fringe further on as well, on either side.
        const FRINGE: usize = 12;
        let again = |from: usize| RgbImage { data: (0..W * H).map(|i| right.data[if (from..from + FRINGE).contains(&(i % W)) { i + 200 - from - FRINGE / 2 } else { i }]).collect(), ..a.clone() };
        let sure = |right: &RgbImage| with_pair((&a, right), -TAU / FRINGE as f32, 100.0, |p| p.continued(300, 80, [100.0, 0.0, 0.0], 0.0, |_, _| true).is_some());
        assert!(sure(&right) && !sure(&again(200 - FRINGE / 2 - FRINGE)) && !sure(&again(200 + FRINGE / 2)));
    }

    /// `ground` with the pixels `on` of the left picture (and what the right camera sees there, `disparity` on) from `spots`.
    fn with_spots(ground: &Scene, spots: &Scene, disparity: f32, on: impl Fn(i32, i32) -> bool) -> Scene {
        let d = disparity.round() as i32;
        let mix = |a: &RgbImage, b: &RgbImage, shift: i32| RgbImage { data: (0..W * H).map(|i| if on((i % W) as i32 + shift, (i / W) as i32) { b.data[i] } else { a.data[i] }).collect(), ..a.clone() };
        let all = |a: &[RgbImage], b: &[RgbImage], shift| a.iter().zip(b).map(|(a, b)| mix(a, b, shift)).collect();
        (mix(&ground.0, &spots.0, 0), mix(&ground.1, &spots.1, d), FringeImages { left: all(&ground.2.left, &spots.2.left, 0), right: all(&ground.2.right, &spots.2.right, d) })
    }

    #[test]
    fn small_dark_spots_and_thin_lines_lie_in_the_surface_around_them() {
        let rig = wide();
        let bright = render(&rig, |_| 300.0);
        let d = rig.disparity_from_depth(300.0);
        for (name, stripes) in [("no stripes", 0.0), ("weak stripes", 0.02)] {
            let dark = painted(&bright, &rig, 300.0, -400..1000, 0.5, stripes, 1.0);
            for (w, h) in [(1, 1), (4, 4), (6, 6), (3, 1000)] {
                let on = |x: i32, y: i32| x.rem_euclid(24) < w && y.rem_euclid(24) < h.min(24);
                let scene = with_spots(&bright, &dark, d, on);
                let off = |fill| {
                    let map = hybrid_depth_filled(&scene.0, &scene.1, Some(&scene.2), &rig, &params(fill)).1.unwrap();
                    let mut e: Vec<f32> = (12..148).flat_map(|y| (300..560).map(move |x| (x, y))).filter(|&(x, y)| on(x, y)).map(|(x, y)| map.get_depth_mm(x as u32, y as u32).map_or(f32::INFINITY, |z| (z - 300.0).abs())).collect();
                    e.sort_by(f32::total_cmp);
                    (e[e.len() * 95 / 100], e[e.len() * 995 / 1000])
                };
                let (before, now) = (off(DotFill::WeakFringes), off(DotFill::FaintFringes));
                println!("{name}, {w} x {h}: 95 % and 99.5 % within {before:?} -> {now:?} mm");
                // (A third of a pixel is what weak stripes may be off by, see NOISE.)
                let weak = if stripes > 0.0 { 0.3 } else { 0.0 };
                assert!(now.0 < before.0 + 0.05 + weak && now.1 < before.1 + 0.05 + 1.5 * weak, "{name}, {w} x {h}: {before:?} -> {now:?}");
            }
        }
    }

    #[test]
    fn what_the_dots_alone_filled_before_is_filled_still() {
        let rig = wide();
        // (A whole number of pixels apart, so that a line is as wide in both pictures.)
        let z = rig.depth_from_disparity(rig.disparity_from_depth(300.0).round()).unwrap();
        let scene = render(&rig, |_| z);
        let share = |scene: &Scene, fill, on: &dyn Fn(i32, i32) -> bool| {
            let map = hybrid_depth_filled(&scene.0, &scene.1, Some(&scene.2), &rig, &params(fill)).1.unwrap();
            let of: Vec<bool> = (12..148).flat_map(|y| (300..560).map(move |x| (x, y))).filter(|&(x, y)| on(x, y)).map(|(x, y)| map.get_depth_mm(x as u32, y as u32).is_some_and(|v| (v - z).abs() < 1.0)).collect();
            of.iter().filter(|b| **b).count() as f32 / of.len() as f32
        };
        // Paint at the limit: many pixels can read their phase, but so badly that they are at odds with each other.
        let limit = painted(&scene, &rig, z, -400..1000, 0.07, 0.07, 1.0);
        // And lines that can, too thin to hold their own against the paint around them, which cannot.
        let dark = painted(&scene, &rig, z, -400..1000, 0.07, 0.03, 0.4);
        let line = |x: i32, _: i32| x.rem_euclid(24) < 2;
        let lines = with_spots(&dark, &scene, rig.disparity_from_depth(z), line);
        for (name, scene, on) in [("at the limit", &limit, &(|_: i32, _: i32| true) as &dyn Fn(i32, i32) -> bool), ("lines", &lines, &line)] {
            let (before, now) = (share(scene, DotFill::WeakFringes, on), share(scene, DotFill::FaintFringes, on));
            println!("{name}: within 1 mm {before} -> {now}");
            assert!(before > 0.3 && now > 0.9 * before, "{name}: {before} -> {now}");
        }
    }

    #[test]
    fn other_fringe_steps_and_tiny_pictures_go_without() {
        let image = |w: u32, h: u32| RgbImage { width: w, height: h, channels: 1, data: vec![90; (w * h) as usize] };
        assert!(Signal::new(&[image(8, 8), image(8, 8), image(8, 8)]).is_none());
        assert!(Signal::new(&[image(8, 8), image(8, 8), image(8, 8), image(8, 7)]).is_none());
        for (w, h) in [(4, 4), (8, 8), (9, 9), (33, 17)] {
            let f = FringeImages { left: vec![image(w, h); 4], right: vec![image(w, h); 4] };
            let rig = StereoRig { width: w, height: h, ..rig() };
            let (placed, filled) = hybrid_depth_filled(&image(w, h), &image(w, h), Some(&f), &rig, &params(DotFill::FaintFringes));
            assert!(placed.data.iter().chain(&filled.unwrap().data).all(|d| *d == 0), "{w} x {h}");
        }
    }

    /// Fringes of amplitude `amp(x, y)` whose phase at `x` is `phase(x)`.
    fn signal(w: usize, h: usize, amp: impl Fn(usize, usize) -> f32, phase: impl Fn(usize, usize) -> f32) -> Signal {
        Signal((0..w * h).map(|i| (i % w, i / w)).map(|(x, y)| [amp(x, y) * phase(x, y).cos(), amp(x, y) * phase(x, y).sin()]).collect())
    }

    #[test]
    fn a_bright_marker_sticker_does_not_set_the_fringe_pitch_of_the_dark_paint_around_it() {
        // One sticker of 14 pixels, 40 times as bright as the paint, over which the scanner moved: its phase runs anyhow.
        let on = |x: usize, y: usize| (105..119).contains(&x) && (105..119).contains(&y);
        let s = signal(320, 224, |x, y| if on(x, y) { 60.0 } else { 1.5 }, |x, y| if on(x, y) { (x * x * 7 + y * 3) as f32 } else { -0.55 * x as f32 });
        let pitch = Pitch::new(&s, 320, 224);
        for y in (0..224).step_by(32) {
            for x in (0..320).step_by(32) {
                assert!((pitch.at(x as f32, y) + 0.55).abs() < 0.03, "{} at {x}, {y}", pitch.at(x as f32, y));
            }
        }
    }

    #[test]
    fn the_fringe_pitch_is_the_one_where_the_plane_lands_in_the_right_picture() {
        // Fringes twice as fine in the right half of the right picture; everything 200 pixels further left there.
        const D: f32 = 200.0;
        let (w, h) = (640, 64);
        let phase = |x: f32| -0.45 * x - 0.45 * (x - 320.0).max(0.0);
        let right = signal(w, h, |_, _| 3.0, |x, _| phase(x as f32));
        let left = signal(w, h, |_, _| 3.0, |x, _| phase(x as f32 - D));
        let (pitch, empty) = (Pitch::new(&right, w, h), RgbImage { width: w as u32, height: h as u32, channels: 1, data: vec![0; w * h] });
        let pair = Pair { left: &left, right: &right, pitch: &pitch, disparity: &vec![f32::NAN; w * h], speckle: (&empty, &empty), w, h };
        let mut plane = [D + 1.5, 0.0, 0.0];
        let moved = pair.settle(430, 32, &mut plane).expect("even fringes settle");
        assert!((plane[0] - D).abs() < 0.05, "moved {moved}, now {}", plane[0]);
    }
}
