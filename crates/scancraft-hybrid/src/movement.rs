//! What the scanner's movement does to a picture.
//!
//! The fringe images of a Hybrid HD picture are taken [`GAP_MS`] before its speckle pair. When the
//! scanner or the object moves in between, the distance at a pixel changes, and the two disagree
//! by the same number of pixels all around: up to 6 px in ordinary hand-held scanning, where the
//! phase match looks only 1.5 px to either side of the speckle match. The fringes themselves are
//! as good as ever, so the disagreement is measured here, tile by tile, and the search starts from
//! there.
//!
//! The phase repeats every ~13 px, so a picture alone cannot tell a disagreement of 9 px from one
//! of -4 px. The picture before can: the speckle's change since then says which way the surface
//! goes ([`Movement::doubtful`]).

use crate::phase::{wrap, PhaseMap};
use scancraft_core::DepthMap;
use std::f32::consts::TAU;

/// The fringe images (their middle) are about this much older than the speckle pair. Measured on the
/// POP 4 by the movement itself (`docs/reports/2026-12-27-hybrid-time-gap.md`).
pub const GAP_MS: f32 = 30.0;
/// A picture this much later says nothing about how the scanner moves now.
const LONGEST_STEP_MS: u64 = 300;
/// The fringes are 10 to 15 px wide; a longer period comes from a picture with few of them.
const LONGEST_PERIOD_PX: f32 = 15.0;
/// The phase is looked for this far to either side of where it is expected, px.
pub(crate) const PHASE_REACH_PX: f32 = 1.5;

/// Side of the tiles the disagreement is measured in, px: small enough for an object in front of
/// its background, large enough to hold fringes on a patchy surface.
const TILE: usize = 64;
/// Every how many pixels a picture's speckle disparity is kept for the next one.
const KEPT: usize = 4;
/// A tile needs this many measured pixels (every second one in x and y is looked at).
const MIN_PIXELS: u32 = 40;
/// How well a tile's pixels must agree (the length of their mean direction, 1 = all the same).
const MIN_AGREEMENT: f32 = 0.6;

/// How far a picture's fringes and speckle disagree, and what tells whether that is so.
#[derive(Debug, Clone)]
pub struct Movement {
    width: usize,
    height: usize,
    /// `fringe disparity - speckle disparity` per tile, px; NaN where the tile says nothing.
    measured: Vec<f32>,
    /// The same with the gaps filled from the neighbours; empty if no tile says anything.
    filled: Vec<f32>,
    /// Fringe period, px.
    period: f32,
    /// The speckle disparity of every [`KEPT`]th pixel.
    speckle: Vec<f32>,
}

fn tiles(n: usize) -> usize {
    n.div_ceil(TILE).max(1)
}

fn median(v: &mut [f32]) -> Option<f32> {
    let mid = v.len() / 2;
    (!v.is_empty()).then(|| *v.select_nth_unstable_by(mid, f32::total_cmp).1)
}

impl Movement {
    /// `speckle` is the speckle match's disparity per left pixel (NaN = none).
    pub(crate) fn measure(speckle: &[f32], left: &PhaseMap, right: &PhaseMap, min_modulation: f32) -> Self {
        use rayon::prelude::*;
        let _prof = scancraft_core::prof::span("hybrid.movement");
        let (w, h) = (left.width, left.height);
        let (cols, rows) = (tiles(w), tiles(h));
        // Per tile: the summed directions of the phase differences, their number, and the fringes' slope.
        let sums: Vec<([f32; 2], u32, Vec<f32>)> = (0..cols * rows).into_par_iter().map(|t| {
            let (x0, y0) = (t % cols * TILE, t / cols * TILE);
            let (mut sum, mut n, mut slope) = ([0.0f32; 2], 0, Vec::new());
            for y in (y0..(y0 + TILE).min(h)).step_by(2) {
                for x in (x0..(x0 + TILE).min(w)).step_by(2) {
                    let i = y * w + x;
                    let xr = x as f32 - speckle[i];
                    // (False for a pixel without a disparity.)
                    if !(xr >= 0.0 && xr + 1.0 < w as f32) || left.modulation[i] < min_modulation {
                        continue;
                    }
                    let k = y * w + xr as usize;
                    if right.modulation[k] < min_modulation || right.modulation[k + 1] < min_modulation {
                        continue;
                    }
                    let along = wrap(right.phase[k + 1] - right.phase[k]);
                    let e = right.phase[k] + along * xr.fract() - left.phase[i];
                    sum[0] += e.cos();
                    sum[1] += e.sin();
                    n += 1;
                    slope.push(along);
                }
            }
            (sum, n, slope)
        }).collect();
        let slope = median(&mut sums.iter().flat_map(|(_, _, s)| s.iter().copied()).collect::<Vec<_>>()).filter(|s| s.abs() > 0.1);
        let mut measured = vec![f32::NAN; cols * rows];
        let mut filled = Vec::new();
        if let Some(slope) = slope {
            let direction: Vec<Option<(f32, f32)>> = sums.iter().map(|(s, n, _)| {
                let length = s[0].hypot(s[1]);
                (*n >= MIN_PIXELS && length >= MIN_AGREEMENT * *n as f32).then(|| (s[1].atan2(s[0]), length))
            }).collect();
            // The tile that most of the others agree with; every tile then takes the turn nearest to it.
            let support = |a: f32| direction.iter().flatten().map(|(b, n)| n * (a - b).cos()).sum::<f32>();
            let anchor = direction.iter().flatten().map(|d| d.0).max_by(|a, b| support(*a).total_cmp(&support(*b)));
            if let Some(anchor) = anchor {
                for (m, d) in measured.iter_mut().zip(&direction) {
                    if let Some((a, _)) = d {
                        *m = (anchor + wrap(a - anchor)) / slope;
                    }
                }
                filled = fill(&measured, cols, rows);
            }
        }
        let speckle = (0..h).step_by(KEPT).flat_map(|y| (0..w).step_by(KEPT).map(move |x| speckle[y * w + x])).collect();
        Self { width: w, height: h, measured, filled, period: slope.map_or(0.0, |s| (TAU / s).abs()), speckle }
    }

    /// `fringe disparity - speckle disparity` to expect at a pixel, px (0 if nothing was measured).
    pub(crate) fn at(&self, x: usize, y: usize) -> f32 {
        if self.filled.is_empty() {
            return 0.0;
        }
        let (cols, rows) = (tiles(self.width), tiles(self.height));
        let place = |v: usize, n: usize| {
            let t = ((v as f32 + 0.5) / TILE as f32 - 0.5).clamp(0.0, (n - 1) as f32);
            (t as usize, (t as usize + 1).min(n - 1), t.fract())
        };
        let ((x0, x1, fx), (y0, y1, fy)) = (place(x, cols), place(y, rows));
        let v = |x: usize, y: usize| self.filled[y * cols + x];
        // (A part of 0 counts for nothing, also of an infinite value.)
        let mix = |a: f32, b: f32, part: f32| if part == 0.0 { a } else { a * (1.0 - part) + b * part };
        mix(mix(v(x0, y0), v(x1, y0), fx), mix(v(x0, y1), v(x1, y1), fx), fy)
    }

    /// The picture's disagreement as a whole, px; `None` if no part of it could be measured.
    pub fn shift_px(&self) -> Option<f32> {
        median(&mut self.measured.iter().copied().filter(|v| v.is_finite()).collect::<Vec<_>>())
    }

    /// Per tile: how far the measured disagreement is from the one that the speckle's change since
    /// `before`, `ms` earlier, lets expect, px; NaN where one of the two is not known.
    pub fn misfit(&self, before: &Self, ms: u64) -> Vec<f32> {
        let (w, h) = (self.width.div_ceil(KEPT), self.height.div_ceil(KEPT));
        let (cols, side) = (tiles(self.width), TILE / KEPT);
        self.measured.iter().enumerate().map(|(t, m)| {
            if m.is_nan() {
                return f32::NAN;
            }
            let (x0, y0) = (t % cols * side, t / cols * side);
            let mut change: Vec<f32> = (y0..(y0 + side).min(h))
                .flat_map(|y| (x0..(x0 + side).min(w)).map(move |x| y * w + x))
                .map(|i| self.speckle[i] - before.speckle[i])
                .filter(|v| v.is_finite())
                .collect();
            let change = (change.len() >= side).then(|| median(&mut change)).flatten();
            change.map_or(f32::NAN, |c| m + c * GAP_MS / ms as f32)
        }).collect()
    }

    /// Which tiles' disagreement can be trusted not to be a whole fringe period away from the measured
    /// one, given the picture `before` (and how many ms ago that was). A tile counts when it fits the way its
    /// surface moved since then. One that cannot tell, or nearly fits, counts when it agrees with
    /// a trusted neighbour; one that contradicts its own movement never does. With nothing to go by,
    /// only what the phase search would find anyway counts.
    fn trusted(&self, before: Option<(&Self, u64)>) -> Vec<bool> {
        let alone = |m: f32| m.abs() <= PHASE_REACH_PX;
        let Some((before, ms)) = before.filter(|(b, ms)| (1..=LONGEST_STEP_MS).contains(ms) && (b.width, b.height) == (self.width, self.height)) else {
            return self.measured.iter().map(|m| alone(*m)).collect();
        };
        let period = self.period.min(LONGEST_PERIOD_PX);
        let misfit = self.misfit(before, ms);
        let mut trusted: Vec<bool> = self.measured.iter().zip(&misfit).map(|(m, off)| if off.is_nan() { alone(*m) } else { off.abs() <= period / 4.0 }).collect();
        let (cols, rows) = (tiles(self.width), tiles(self.height));
        loop {
            let more: Vec<usize> = (0..trusted.len())
                .filter(|&t| !trusted[t] && self.measured[t].is_finite() && !(misfit[t].abs() > period / 2.0))
                .filter(|&t| around(t, cols, rows).any(|n| trusted[n] && (self.measured[n] - self.measured[t]).abs() <= period / 4.0))
                .collect();
            if more.is_empty() {
                return trusted;
            }
            more.into_iter().for_each(|t| trusted[t] = true);
        }
    }

    /// Where the disagreement may be a whole fringe period away from the measured one, judged tile by
    /// tile, so an object that moves before a still wall stands for itself. `before` is the picture before
    /// and how many ms ago it was. `None`: nowhere.
    pub fn doubtful(&self, before: Option<(&Self, u64)>) -> Option<Doubtful> {
        let trusted = self.trusted(before);
        let mut kept = self.measured.clone();
        for (m, _) in kept.iter_mut().zip(trusted).filter(|(m, trusted)| m.is_finite() && !trusted) {
            *m = f32::INFINITY;
        }
        // Infinite wherever a doubtful tile has a say, also through a filled one.
        kept.iter().any(|m| m.is_infinite()).then(|| {
            Doubtful(Self { filled: fill(&kept, tiles(self.width), tiles(self.height)), measured: Vec::new(), speckle: Vec::new(), ..*self })
        })
    }
}

/// The parts of a picture whose movement is not known well enough ([`Movement::doubtful`]).
#[derive(Debug, Clone)]
pub struct Doubtful(Movement);

impl Doubtful {
    /// Empties `map`, one of that picture, there.
    pub fn drop_from(&self, map: &mut DepthMap) {
        for (i, v) in map.data.iter_mut().enumerate().filter(|(_, v)| **v != 0) {
            if !self.0.at(i % self.0.width, i / self.0.width).is_finite() {
                *v = 0;
            }
        }
    }
}

/// A tile and the up to eight around it.
fn around(t: usize, cols: usize, rows: usize) -> impl Iterator<Item = usize> {
    let (x, y) = (t % cols, t / cols);
    (y.saturating_sub(1)..(y + 2).min(rows)).flat_map(move |y| (x.saturating_sub(1)..(x + 2).min(cols)).map(move |x| y * cols + x))
}

/// Gives every tile without a value (NaN) the mean of its neighbours that have one, from the measured
/// tiles outwards.
fn fill(measured: &[f32], cols: usize, rows: usize) -> Vec<f32> {
    let mut v = measured.to_vec();
    while v.iter().any(|v| v.is_nan()) {
        let known = v.clone();
        for t in (0..v.len()).filter(|&t| known[t].is_nan()) {
            let (sum, n) = around(t, cols, rows).map(|i| known[i]).filter(|v| !v.is_nan()).fold((0.0, 0), |(s, n), v| (s + v, n + 1));
            if n > 0 {
                v[t] = sum / n as f32;
            }
        }
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tile_that_cannot_tell_goes_by_its_neighbours_and_a_contradicted_one_never() {
        // Five tiles in a row, 47 ms after the picture before. Per tile: its reading, and the reading that
        // its own surface's movement lets expect (`None`: no dots there in the picture before).
        let cases = [
            (2.0, Some(2.0), true),
            (2.2, None, true),
            (2.5, Some(-2.0), true),
            // A whole period (13 px) off, although it looks like its neighbours.
            (2.4, Some(15.4), false),
            (-4.0, None, false),
        ];
        let picture = |speckle: &dyn Fn(usize) -> f32| Movement {
            width: TILE * cases.len(),
            height: TILE,
            measured: cases.iter().map(|c| c.0).collect(),
            filled: cases.iter().map(|c| c.0).collect(),
            period: 13.0,
            speckle: (0..(TILE / KEPT).pow(2) * cases.len()).map(|i| speckle(i / (TILE / KEPT) % cases.len())).collect(),
        };
        let now = picture(&|_| 100.0);
        let before = picture(&|t| cases[t].1.map_or(f32::NAN, |px: f32| 100.0 + px * 47.0 / GAP_MS));
        assert_eq!(now.trusted(Some((&before, 47))), cases.map(|c| c.2));
        // Without a picture before, or with one from long ago, only what needs no shift counts.
        assert_eq!(now.trusted(None), [false; 5]);
        assert_eq!(now.trusted(Some((&before, 1000))), [false; 5]);
    }
}
