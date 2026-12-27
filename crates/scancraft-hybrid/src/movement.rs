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
//! of -4 px. The picture before can: the speckle's change since then says which way the scanner
//! goes ([`Movement::believable`]).

use crate::phase::{wrap, PhaseMap};
use std::f32::consts::TAU;

/// The fringe images (their middle) are about this much older than the speckle pair. Measured on the
/// POP 4 by the movement itself (`docs/reports/2026-12-27-hybrid-time-gap.md`).
pub const GAP_MS: f32 = 30.0;
/// A picture this much later says nothing about how the scanner moves now.
const LONGEST_STEP_MS: u64 = 300;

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
        (v(x0, y0) * (1.0 - fx) + v(x1, y0) * fx) * (1.0 - fy) + (v(x0, y1) * (1.0 - fx) + v(x1, y1) * fx) * fy
    }

    /// The picture's disagreement as a whole, px; `None` if no part of it could be measured.
    pub fn shift_px(&self) -> Option<f32> {
        median(&mut self.measured.iter().copied().filter(|v| v.is_finite()).collect::<Vec<_>>())
    }

    /// The disagreement the speckle's change since `before`, `ms` earlier, lets expect, against the
    /// measured one: the median over the tiles, px, and how many tiles say so.
    fn against(&self, before: &Self, ms: u64) -> Option<f32> {
        if (before.width, before.height) != (self.width, self.height) || ms == 0 {
            return None;
        }
        let (w, h) = (self.width.div_ceil(KEPT), self.height.div_ceil(KEPT));
        let (cols, side) = (tiles(self.width), TILE / KEPT);
        let mut off: Vec<f32> = self.measured.iter().enumerate().filter(|(_, m)| m.is_finite()).filter_map(|(t, m)| {
            let (x0, y0) = (t % cols * side, t / cols * side);
            let mut change: Vec<f32> = (y0..(y0 + side).min(h))
                .flat_map(|y| (x0..(x0 + side).min(w)).map(move |x| y * w + x))
                .map(|i| self.speckle[i] - before.speckle[i])
                .filter(|v| v.is_finite())
                .collect();
            let change = (change.len() >= side).then(|| median(&mut change)).flatten()?;
            Some(m + change * GAP_MS / ms as f32)
        }).collect();
        median(&mut off)
    }

    /// Whether the measured disagreement is the real one and not a whole fringe period away from it.
    /// `before` is the picture processed before and how many ms ago that was.
    pub fn believable(&self, before: Option<(&Self, u64)>) -> bool {
        let Some(shift) = self.shift_px() else { return true };
        match before.filter(|(_, ms)| *ms <= LONGEST_STEP_MS).and_then(|(b, ms)| self.against(b, ms)) {
            Some(off) => off.abs() <= self.period / 2.0,
            // Nothing says how the scanner moves: only what a slow movement gives.
            None => shift.abs() <= self.period / 4.0,
        }
    }
}

/// Gives every tile without a value the mean of its neighbours that have one, from the measured
/// tiles outwards.
fn fill(measured: &[f32], cols: usize, rows: usize) -> Vec<f32> {
    let mut v = measured.to_vec();
    while v.iter().any(|v| v.is_nan()) {
        let known = v.clone();
        for t in (0..v.len()).filter(|&t| known[t].is_nan()) {
            let (x, y) = (t % cols, t / cols);
            let near = (y.saturating_sub(1)..(y + 2).min(rows)).flat_map(|y| (x.saturating_sub(1)..(x + 2).min(cols)).map(move |x| y * cols + x));
            let (sum, n) = near.map(|i| known[i]).filter(|v| v.is_finite()).fold((0.0, 0), |(s, n), v| (s + v, n + 1));
            if n > 0 {
                v[t] = sum / n as f32;
            }
        }
    }
    v
}
