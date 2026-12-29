//! Host depth for structured light that combines a random speckle pattern with phase-shifted
//! fringes (Revopoint "Hybrid HD"). See `docs/protocol/hybrid.md`.
//!
//! 1. **Coarse**: windowed ZNCC on the rectified speckle pair, joined with a fringe-phase
//!    agreement term, over the disparity range of the working distance. The speckle resolves the
//!    fringe period ambiguity (~14 px on the POP 4); the phase term sharpens the winner.
//! 2. **Fine**: sub-pixel disparity where the right image's wrapped phase equals the left
//!    pixel's phase, within ±1.5 px of the coarse winner. The fringes are taken before the speckle
//!    pair, so a moving scanner shifts the two against each other: [`movement`].
//! 3. **Filter**: uniqueness, then agreement with the 5x5 median of the disparity map.
//!
//! [`match_pair`] (speckle only) is the generic "rectified pair + rig -> depth" boundary; it is
//! meant to be replaced by the shared matcher (`scancraft-stereo`) once that lands. The phase
//! refinement in [`hybrid_depth`] only needs a coarse disparity within ±1.5 px.

mod faint;
pub mod movement;
pub mod phase;
pub mod stereo;

use movement::Movement;
use phase::{find_equal_phase, PhaseMap};
use scancraft_core::{DepthMap, FringeImages, RgbImage, StereoRig};
use stereo::{score_at, sweep, Normalized, PhaseTerms, SweepInput};

/// Raw unit of the produced depth maps (same as the POP 4's on-device z16).
pub const DEPTH_SCALE_MM: f32 = 0.01;

/// What a pixel without a usable fringe phase gives [`hybrid_depth_filled`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum DotFill {
    /// Nothing: depth only where the fringe phase places the pixel.
    #[default]
    Off,
    /// The depth of the speckle match alone where the fringes are too weak to read (dark paint, far
    /// or slanted surface). A pixel with readable fringes that disagree still gives nothing.
    WeakFringes,
    /// As [`WeakFringes`](Self::WeakFringes), but there the fringes of a small window are read
    /// together, and the surface is continued into dark spots the speckle match left empty
    /// (`faint.rs`, `docs/reports/2026-12-29-faint-stripes.md`).
    FaintFringes,
}

#[derive(Debug, Clone)]
pub struct HybridParams {
    /// Working range; sets the disparity search window.
    pub min_mm: f32,
    pub max_mm: f32,
    /// Matching window radius (window = 2r+1 square).
    pub radius: usize,
    /// Weight of the fringe-phase term in the coarse score (0 = speckle only).
    pub phase_weight: f32,
    /// Minimum fringe amplitude (grey levels) for a pixel's phase to count.
    pub min_modulation: f32,
    /// Minimum local speckle contrast (grey-level standard deviation).
    pub min_texture: f32,
    /// Minimum coarse score of the winner.
    pub min_score: f32,
    /// Minimum margin between winner and the best non-adjacent disparity.
    pub min_margin: f32,
    /// Maximum deviation from the 5x5 median disparity, px.
    pub median_tolerance_px: f32,
    /// Take the coarse disparity from the coarse-to-fine census matcher of `scancraft-stereo`
    /// (~25 ms) instead of the full disparity sweep (~180 ms); the fringe phase refines it
    /// either way.
    pub fast_coarse: bool,
    /// Pixels the fringe phase does not place ([`hybrid_depth_filled`] with `fast_coarse` only).
    pub dot_fill: DotFill,
    /// Look for the phase where the scanner's movement has taken it ([`movement`];
    /// [`hybrid_depth_moving`] with `fast_coarse` only).
    pub follow_movement: bool,
}

impl Default for HybridParams {
    fn default() -> Self {
        Self {
            min_mm: 200.0,
            max_mm: 600.0,
            radius: 4,
            phase_weight: 0.5,
            min_modulation: 4.0,
            min_texture: 2.0,
            min_score: 0.4,
            min_margin: 0.04,
            median_tolerance_px: 1.0,
            fast_coarse: true,
            dot_fill: DotFill::Off,
            follow_movement: false,
        }
    }
}

/// Speckle + fringe depth. `left`/`right` are the rectified speckle images, `fringes` the
/// rectified phase-shifted images, all on `rig`. Falls back to speckle-only matching with
/// parabolic sub-pixel fit where the fringe phase is unusable.
pub fn hybrid_depth(left: &RgbImage, right: &RgbImage, fringes: Option<&FringeImages>, rig: &StereoRig, params: &HybridParams) -> DepthMap {
    let disparity = hybrid_disparity(left, right, fringes, rig, params);
    disparity_to_depth(&disparity, left.width, left.height, rig, params)
}

/// [`hybrid_depth`] and, if [`HybridParams::dot_fill`] asks for it, the same map with the pixels
/// filled in that only the speckle match places. The first map does not depend on the fill.
///
/// The two are apart because the fill is surface, not a reference: it is several times noisier,
/// and it adds mostly what is dark and flat (a desk), on which a frame can be laid anywhere.
pub fn hybrid_depth_filled(left: &RgbImage, right: &RgbImage, fringes: Option<&FringeImages>, rig: &StereoRig, params: &HybridParams) -> (DepthMap, Option<DepthMap>) {
    let (placed, filled, _) = hybrid_depth_moving(left, right, fringes, rig, params);
    (placed, filled)
}

/// [`hybrid_depth_filled`] and, with [`HybridParams::follow_movement`], how far the movement took the
/// fringes from the speckle. Whoever sees the pictures in order asks [`Movement::doubtful`] what to
/// drop from both maps.
///
/// Both maps then show the scene at the time of the fringes.
pub fn hybrid_depth_moving(left: &RgbImage, right: &RgbImage, fringes: Option<&FringeImages>, rig: &StereoRig, params: &HybridParams) -> (DepthMap, Option<DepthMap>, Option<Movement>) {
    let (placed, pending, movement) = hybrid_depth_pending(left, right, fringes, rig, params);
    (placed, pending.map(|f| f.depth(left, right, fringes, rig, params)), movement)
}

/// [`hybrid_depth_moving`] with the second map still to be worked out: that takes half as long again
/// as all the rest, and a scan needs it for few of its pictures.
pub fn hybrid_depth_pending(left: &RgbImage, right: &RgbImage, fringes: Option<&FringeImages>, rig: &StereoRig, params: &HybridParams) -> (DepthMap, Option<PendingFill>, Option<Movement>) {
    if !params.fast_coarse {
        return (hybrid_depth(left, right, fringes, rig, params), None, None);
    }
    let (placed, pending, movement) = fast_disparity(left, right, fringes, rig, params);
    let depth = disparity_to_depth(pending.as_ref().map_or(&placed, |f| &f.placed), left.width, left.height, rig, params);
    (depth, pending, movement)
}

/// The second map of [`hybrid_depth_pending`], before the work.
pub struct PendingFill {
    /// Disparity by the fringes where a pixel can read them, else by the speckle match, not checked yet.
    disparity: Vec<f32>,
    /// The first map's.
    placed: Vec<f32>,
    /// Fringe amplitude of the left picture.
    modulation: Vec<f32>,
    movement: Option<Movement>,
}

impl PendingFill {
    /// The map, given what [`hybrid_depth_pending`] was given.
    pub fn depth(&self, left: &RgbImage, right: &RgbImage, fringes: Option<&FringeImages>, rig: &StereoRig, params: &HybridParams) -> DepthMap {
        disparity_to_depth(&self.disparity((left, right), fringes, params), left.width, left.height, rig, params)
    }

    /// Whether a pixel of that map is one the first map lacks.
    pub fn adds(&self, i: usize) -> bool {
        self.placed[i].is_nan()
    }

    fn disparity(&self, speckle: (&RgbImage, &RgbImage), fringes: Option<&FringeImages>, p: &HybridParams) -> Vec<f32> {
        use rayon::prelude::*;
        let (w, h) = (speckle.0.width as usize, speckle.0.height as usize);
        let checked = median_filter_check(&self.disparity, w, h, p.median_tolerance_px);
        let faint = fringes.filter(|_| p.dot_fill == DotFill::FaintFringes).and_then(|f| {
            let known = faint::Known { disparity: &checked, placed: &self.placed, modulation: &self.modulation, min_modulation: p.min_modulation, width: w, height: h };
            faint::fill(&known, speckle, f, |x, y| self.movement.as_ref().map_or(0.0, |m| m.at(x, y)))
        });
        match faint {
            Some(d) => {
                let mut kept = median_filter_check(&d, w, h, p.median_tolerance_px);
                kept.par_iter_mut().zip(&self.placed).with_min_len(8192).filter(|(_, p)| !p.is_nan()).for_each(|(k, p)| *k = *p);
                kept
            }
            None => fit_dots(&checked, &self.placed, w, h),
        }
    }
}

/// Speckle-only stereo: rectified pair + rig -> depth. The swap point for `scancraft-stereo`.
pub fn match_pair(left: &RgbImage, right: &RgbImage, rig: &StereoRig, params: &HybridParams) -> DepthMap {
    hybrid_depth(left, right, None, rig, params)
}

/// Sub-pixel disparity `x_left - x_right` per left pixel, NaN where invalid.
pub fn hybrid_disparity(left: &RgbImage, right: &RgbImage, fringes: Option<&FringeImages>, rig: &StereoRig, p: &HybridParams) -> Vec<f32> {
    if p.fast_coarse {
        let p = HybridParams { dot_fill: DotFill::Off, follow_movement: false, ..p.clone() };
        return fast_disparity(left, right, fringes, rig, &p).0;
    }
    let (w, h) = (left.width as usize, left.height as usize);
    let ln = Normalized::new(left, p.radius);
    let rn = Normalized::new(right, p.radius);
    let phases = fringes.and_then(|f| Some((PhaseMap::from_images(&f.left)?, PhaseMap::from_images(&f.right)?)));
    let phases = phases.filter(|(pl, _)| pl.width == w && pl.height == h);
    let terms = phases.as_ref().map(|(pl, pr)| (PhaseTerms::new(pl, p.min_modulation), PhaseTerms::new(pr, p.min_modulation)));

    let d_min = rig.disparity_from_depth(p.max_mm).floor() as i32;
    let d_max = rig.disparity_from_depth(p.min_mm).ceil() as i32;
    let input = SweepInput {
        left: &ln,
        right: &rn,
        phase: terms.as_ref().map(|(a, b)| (a, b)),
        phase_weight: p.phase_weight,
        radius: p.radius,
        d_min,
        d_max,
    };
    let coarse = sweep(&input);

    let mut disparity = vec![f32::NAN; w * h];
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            let d = coarse.disparity[i];
            if d == i32::MIN || ln.std[i] < p.min_texture || coarse.score[i] < p.min_score || coarse.score[i] - coarse.second[i] < p.min_margin {
                continue;
            }
            let refined = match &phases {
                Some((pl, pr)) if pl.modulation[i] >= p.min_modulation => {
                    let guess = x as f32 - d as f32;
                    find_equal_phase(pr, y, pl.phase[i], guess, (guess - 2.0).floor() as isize, (guess + 1.0).ceil() as isize, p.min_modulation)
                        .filter(|xr| (xr - guess).abs() <= 1.5)
                        .map(|xr| x as f32 - xr)
                }
                _ => None,
            };
            disparity[i] = match refined {
                Some(v) => v,
                None if phases.is_some() => continue, // fringe area without a phase match: unreliable
                None => parabola(&input, x, y, d).unwrap_or(d as f32),
            };
        }
    }
    median_filter_check(&disparity, w, h, p.median_tolerance_px)
}

thread_local! {
    /// Keeps the matcher's buffers between frames.
    static MATCHER: std::cell::RefCell<scancraft_stereo::HierarchicalMatcher> = std::cell::RefCell::new(scancraft_stereo::HierarchicalMatcher::new());
}

/// [`hybrid_disparity`] with the coarse disparity from the coarse-to-fine census matcher on the
/// speckle pair. Where fringes are present, each pixel is then placed by its fringe phase, found
/// within 1.5 px of the speckle match (the fringe period is several pixels, so the speckle match
/// selects the right fringe); pixels without a usable phase are dropped, as in the sweep path.
/// They are left for the fill ([`HybridParams::dot_fill`]), which then holds the first map as well.
fn fast_disparity(left: &RgbImage, right: &RgbImage, fringes: Option<&FringeImages>, rig: &StereoRig, p: &HybridParams) -> (Vec<f32>, Option<PendingFill>, Option<Movement>) {
    let _prof = scancraft_core::prof::span("hybrid.fast");
    let (w, h) = (left.width as usize, left.height as usize);
    let faint = p.dot_fill == DotFill::FaintFringes && fringes.is_some();
    let d_min = rig.disparity_from_depth(p.max_mm).floor() as i32 - 1;
    let d_max = rig.disparity_from_depth(p.min_mm).ceil() as i32 + 1;
    let params = scancraft_stereo::SgmParams {
        min_disparity: d_min,
        num_disparities: ((d_max - d_min + 1).max(16) as usize).div_ceil(16) * 16,
        min_texture: p.min_texture,
        ..Default::default()
    };
    let matching = scancraft_core::prof::span("hybrid.coarse");
    // The fainter speckle is for the fill alone: what tracking uses does not change by it.
    let fainter = faint.then(|| p.min_texture.min(faint::MIN_TEXTURE));
    let (prior, fainter) = MATCHER.with(|m| m.borrow_mut().compute_both(&left.data, &right.data, w, h, &params, fainter));
    drop(matching);
    let phase = scancraft_core::prof::span("hybrid.phase");
    let phases = fringes.and_then(|f| Some((PhaseMap::from_images(&f.left)?, PhaseMap::from_images(&f.right)?)));
    let phases = phases.filter(|(pl, _)| pl.width == w && pl.height == h);
    drop(phase);
    let Some((pl, pr)) = phases else {
        return (median_filter_check(&prior.data, w, h, p.median_tolerance_px), None, None);
    };
    let movement = p.follow_movement.then(|| Movement::measure(&prior.data, &pl, &pr, p.min_modulation));
    let shift = |x: usize, y: usize| movement.as_ref().map_or(0.0, |m| m.at(x, y));
    // Where the fringes put a pixel whose speckle match is `d`, if it can read them.
    let by_phase = |x: usize, y: usize, d: f32| {
        let i = y * w + x;
        if d.is_nan() || pl.modulation[i] < p.min_modulation {
            return None;
        }
        let guess = x as f32 - (d + shift(x, y));
        find_equal_phase(&pr, y, pl.phase[i], guess, (guess - 2.0).floor() as isize, (guess + 2.0).ceil() as isize, p.min_modulation)
            .filter(|xr| (xr - guess).abs() <= movement::PHASE_REACH_PX)
            .map(|xr| x as f32 - xr)
    };
    let mut disparity = vec![f32::NAN; w * h];
    use rayon::prelude::*;
    disparity.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
        for (x, out) in row.iter_mut().enumerate() {
            *out = by_phase(x, y, prior.data[y * w + x]).unwrap_or(f32::NAN);
        }
    });
    let placed = median_filter_check(&disparity, w, h, p.median_tolerance_px);
    if p.dot_fill == DotFill::Off {
        return (placed, None, movement);
    }
    // For the fill, also what the fainter speckle found: placed by the fringes where they can be read.
    let more = &fainter.as_ref().unwrap_or(&prior).data;
    disparity.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
        for (x, out) in row.iter_mut().enumerate() {
            let i = y * w + x;
            if pl.modulation[i] < p.min_modulation {
                *out = more[i] + shift(x, y);
            } else if prior.data[i].is_nan() {
                *out = by_phase(x, y, more[i]).unwrap_or(f32::NAN);
            }
        }
    });
    let pending = PendingFill { disparity, placed, modulation: pl.modulation, movement: movement.clone() };
    (Vec::new(), Some(pending), movement)
}

/// Half width (pixels) of the window a pixel placed by the dots is fitted in: at the working
/// distance the window is about as wide as the ones the speckle match itself compares.
const DOT_FIT_RADIUS: usize = 4;
/// What a neighbour placed by the fringes counts in that fit; one placed by the dots counts 1.
const FRINGE_WEIGHT: f32 = 8.0;

/// Gives each pixel of `filled` that `placed` lacks the value of a plane fitted to its
/// neighbourhood. The speckle match scatters from pixel to pixel by far more than the fringes do;
/// the plane averages that out, and leans on fringe-placed neighbours where there are any. The
/// first round takes neighbours near the pixel's own value, the second those near the first
/// round's plane, so that a step in the scene is not smoothed over. A pixel with too few of them
/// (a scrap, the rim of a hole) is dropped.
fn fit_dots(filled: &[f32], placed: &[f32], w: usize, h: usize) -> Vec<f32> {
    use rayon::prelude::*;
    let _prof = scancraft_core::prof::span("hybrid.dots");
    const R: usize = DOT_FIT_RADIUS;
    let mut out = placed.to_vec();
    out.par_chunks_mut(w.max(1)).with_min_len(8).enumerate().for_each(|(y, row)| {
        for (x, out) in row.iter_mut().enumerate() {
            let own = filled[y * w + x];
            if !out.is_nan() || own.is_nan() {
                continue;
            }
            // value = own + a + b * dx + c * dy
            let mut plane = Some([0.0f32; 3]);
            for (gate, least) in [(1.5, 16), (0.75, 24)] {
                let Some([a, b, c]) = plane else { break };
                let (mut n, mut m, mut v) = (0, [0.0f32; 6], [0.0f32; 3]);
                for yy in y.saturating_sub(R)..(y + R + 1).min(h) {
                    let dy = yy as f32 - y as f32;
                    for xx in x.saturating_sub(R)..(x + R + 1).min(w) {
                        let (i, dx) = (yy * w + xx, xx as f32 - x as f32);
                        let d = filled[i] - own;
                        // (False for a pixel without a value.)
                        if (d - (a + b * dx + c * dy)).abs() <= gate {
                            let k = if placed[i].is_nan() { 1.0 } else { FRINGE_WEIGHT };
                            n += 1;
                            for (s, t) in m.iter_mut().zip([1.0, dx, dy, dx * dx, dx * dy, dy * dy]) {
                                *s += k * t;
                            }
                            for (s, t) in v.iter_mut().zip([1.0, dx, dy]) {
                                *s += k * t * d;
                            }
                        }
                    }
                }
                plane = if n >= least { solve3(m, v) } else { None };
            }
            *out = plane.map_or(f32::NAN, |p| own + p[0]);
        }
    });
    out
}

/// Solves the symmetric system `[[m0, m1, m2], [m1, m3, m4], [m2, m4, m5]] x = v`; `None` if the
/// samples lie in a line.
fn solve3(m: [f32; 6], v: [f32; 3]) -> Option<[f32; 3]> {
    let [a, b, c, d, e, f] = m;
    let (c0, c1, c2) = (d * f - e * e, c * e - b * f, b * e - c * d);
    let det = a * c0 + b * c1 + c * c2;
    if det <= 1e-3 * a * d * f {
        return None;
    }
    let (c3, c4, c5) = (a * f - c * c, b * c - a * e, a * d - b * b);
    Some([(c0 * v[0] + c1 * v[1] + c2 * v[2]) / det, (c1 * v[0] + c3 * v[1] + c4 * v[2]) / det, (c2 * v[0] + c4 * v[1] + c5 * v[2]) / det])
}

fn parabola(input: &SweepInput, x: usize, y: usize, d: i32) -> Option<f32> {
    let (a, b, c) = (score_at(input, x, y, d - 1)?, score_at(input, x, y, d)?, score_at(input, x, y, d + 1)?);
    let denom = a - 2.0 * b + c;
    (denom < 0.0).then(|| d as f32 + (0.5 * (a - c) / denom).clamp(-0.5, 0.5))
}

// Disparities are finite or missing (NaN). Among n valid values the upper
// median (index n/2) is in tolerance iff at most n/2 are below the band and
// fewer than n - n/2 are above. Subtract first as in the original test.
// Rounding the band endpoints instead can change a decision.
#[inline]
fn median_block<const N: usize>(d: &[f32], w: usize, x: usize, y: usize, tol: f32, out: &mut [f32]) {
    let centres = &d[y * w + x..y * w + x + N];
    if centres.iter().all(|v| v.is_nan()) { return; }
    let mut valid = [0u32; N];
    let mut below = [0u32; N];
    let mut above = [0u32; N];
    for yy in y - 2..=y + 2 {
        let strip = &d[yy * w + x - 2..yy * w + x + N + 2];
        for dx in 0..5 {
            for i in 0..N {
                let v = strip[dx + i];
                let delta = centres[i] - v;
                valid[i] += (!v.is_nan()) as u32;
                below[i] += (delta > tol) as u32;
                above[i] += (delta < -tol) as u32;
            }
        }
    }
    for i in 0..N {
        let n = valid[i];
        if !centres[i].is_nan() && n >= 9 && below[i] <= n / 2 && above[i] < n - n / 2 {
            out[i] = centres[i];
        }
    }
}

/// Keeps pixels within `tol` of the median of their valid 5x5 neighbourhood (at least 8 valid
/// neighbours): removes isolated mismatches and flying pixels.
fn median_filter_check(d: &[f32], w: usize, h: usize, tol: f32) -> Vec<f32> {
    use rayon::prelude::*;
    let _prof = scancraft_core::prof::span("hybrid.median");
    let mut out = vec![f32::NAN; d.len()];
    if w < 5 || h < 5 || tol.is_nan() || tol < 0.0 { return out; }
    out.par_chunks_mut(w).with_min_len(16).enumerate().for_each(|(y, row)| {
        if y < 2 || y >= h - 2 { return; }
        let mut x = 2;
        while x + 8 <= w - 2 {
            median_block::<8>(d, w, x, y, tol, &mut row[x..x + 8]);
            x += 8;
        }
        while x < w - 2 {
            median_block::<1>(d, w, x, y, tol, &mut row[x..x + 1]);
            x += 1;
        }
    });
    out
}

#[cfg(test)]
fn median_reference(d: &[f32], w: usize, h: usize, tol: f32) -> Vec<f32> {
    let mut out = vec![f32::NAN; d.len()];
    let mut window = Vec::with_capacity(25);
    for y in 2..h.saturating_sub(2) {
        for x in 2..w.saturating_sub(2) {
            let v = d[y * w + x];
            if v.is_nan() {
                continue;
            }
            window.clear();
            for yy in y - 2..=y + 2 {
                window.extend(d[yy * w + x - 2..=yy * w + x + 2].iter().copied().filter(|v| !v.is_nan()));
            }
            if window.len() < 9 {
                continue;
            }
            let mid = window.len() / 2;
            let median = *window.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1;
            if (v - median).abs() <= tol {
                out[y * w + x] = v;
            }
        }
    }
    out
}

#[test]
fn median_rows_match_scalar_with_holes_and_ties() {
    for threads in [1, 4] {
        rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap().install(|| {
            for (w, h) in [(0, 0), (1, 3), (5, 5), (83, 91)] {
                let mut seed = 42u32;
                let data: Vec<_> = (0..w*h).map(|_| {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    match seed % 9 { 0 | 1 => f32::NAN, n => n as f32 * 0.125 }
                }).collect();
                let bits = |v: Vec<f32>| v.into_iter().map(f32::to_bits).collect::<Vec<_>>();
                for tol in [0., 0.25, 0.25 - f32::EPSILON, 0.3, f32::INFINITY, f32::NAN, -1.] {
                    assert_eq!(bits(median_reference(&data, w, h, tol)), bits(median_filter_check(&data, w, h, tol)));
                }
            }
        });
    }
}

fn disparity_to_depth(disparity: &[f32], width: u32, height: u32, rig: &StereoRig, p: &HybridParams) -> DepthMap {
    let _prof = scancraft_core::prof::span("hybrid.depth");
    let data = disparity
        .iter()
        .map(|&d| match rig.depth_from_disparity(d) {
            Some(z) if !d.is_nan() && z >= p.min_mm && z <= p.max_mm => (z / DEPTH_SCALE_MM).round() as u16,
            _ => 0,
        })
        .collect();
    DepthMap::new(width, height, DEPTH_SCALE_MM, data).with_intrinsics(rig.intrinsics)
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_core::PinholeIntrinsics;
    use std::f32::consts::PI;

    /// Renders a synthetic rectified scene: a plane at depth z(x) seen by a verged rig, with a
    /// random dot texture and 4-step fringes attached to the surface (projector coordinate).
    pub(crate) fn render(rig: &StereoRig, z_of_x: impl Fn(f32) -> f32) -> (RgbImage, RgbImage, FringeImages) {
        let (w, h) = (rig.width as usize, rig.height as usize);
        // Surface coordinate s (mm along x at the surface) -> texture.
        let dots = |s: f32, y: usize| -> f32 {
            // splitmix64 of the (surface cell, row) pair.
            let mut z = ((s.floor() as i64 as u64) << 20 ^ y as u64).wrapping_add(0x9e3779b97f4a7c15);
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
            let v = ((z ^ (z >> 31)) & 0xff) as f32;
            if v > 180.0 {
                220.0
            } else {
                40.0
            }
        };
        let fringe = |s: f32, k: usize| 100.0 + 60.0 * (2.0 * PI * s / 4.0 + PI / 2.0 * k as f32).cos();
        // For each rectified image, find the surface coordinate s seen at pixel x by fixed-point
        // iteration of x = fx * X / Z + cx with X = s (surface point (s, y, z(s))).
        let k = rig.intrinsics;
        let surface_s = |x: usize, right: bool| -> f32 {
            let cx = if right { k.cx + rig.disparity_offset_px } else { k.cx };
            let mut s = 0.0;
            for _ in 0..30 {
                let z = z_of_x(s);
                s = (x as f32 - cx) * z / k.fx + if right { rig.baseline_mm } else { 0.0 };
            }
            s
        };
        let mut left = RgbImage { width: w as u32, height: h as u32, channels: 1, data: vec![0; w * h] };
        let mut right = left.clone();
        let mut fl: Vec<RgbImage> = (0..4).map(|_| left.clone()).collect();
        let mut fr = fl.clone();
        for x in 0..w {
            let (sl, sr) = (surface_s(x, false), surface_s(x, true));
            for y in 0..h {
                left.data[y * w + x] = dots(sl, y) as u8;
                right.data[y * w + x] = dots(sr, y) as u8;
                for kk in 0..4 {
                    fl[kk].data[y * w + x] = fringe(sl, kk) as u8;
                    fr[kk].data[y * w + x] = fringe(sr, kk) as u8;
                }
            }
        }
        (left, right, FringeImages { left: fl, right: fr })
    }

    pub(crate) fn rig() -> StereoRig {
        StereoRig {
            width: 320,
            height: 40,
            intrinsics: PinholeIntrinsics { fx: 742.28, fy: 742.28, cx: 160.0, cy: 20.0 },
            baseline_mm: 118.58,
            disparity_offset_px: 152.0,
            calibration_set: "test".into(),
            rectification: None,
        }
    }

    #[test]
    #[ignore = "release timing on the simulator"]
    fn measure_capture_windows() {
        let rig = StereoRig {
            width: 640,
            height: 512,
            intrinsics: PinholeIntrinsics { fx: 742.28, fy: 742.28, cx: 170.6, cy: 242.6 },
            ..rig()
        };
        let (left, right, fringes) = render(&rig, |_| 300.0);
        let params = [(250.0, 500.0), (200.0, 600.0)]
            .map(|(min_mm, max_mm)| HybridParams { min_mm, max_mm, ..Default::default() });
        let mut times = [Vec::new(), Vec::new()];
        for frame in 0..44 {
            let window = frame % 2;
            let start = std::time::Instant::now();
            let depth = hybrid_depth(&left, &right, Some(&fringes), &rig, &params[window]);
            let elapsed_ms = start.elapsed().as_secs_f64() * 1000.0;
            assert!(depth.valid_pixel_count() > 0);
            std::hint::black_box(depth);
            if frame >= 4 {
                times[window].push(elapsed_ms);
            }
        }
        for (window, samples) in params.iter().zip(&mut times) {
            samples.sort_by(f64::total_cmp);
            println!("{:.0}–{:.0} mm: {:.1} ms/frame median, {:.1}–{:.1} ms range",
                window.min_mm, window.max_mm,
                (samples[9] + samples[10]) / 2.0, samples[0], samples[19]);
        }
    }

    #[test]
    fn hybrid_recovers_slanted_plane() {
        let rig = rig();
        let z = |s: f32| 300.0 + 0.3 * s;
        let (l, r, f) = render(&rig, z);
        let depth = hybrid_depth(&l, &r, Some(&f), &rig, &HybridParams::default());
        let (mut n, mut err2) = (0, 0.0f64);
        let k = rig.intrinsics;
        for y in 8..32 {
            for x in 160..300 {
                let Some(zm) = depth.get_depth_mm(x, y) else { continue };
                // Expected depth at this pixel: solve z = 300 + 0.3 * X, X = (x - cx) z / fx.
                let t = (x as f32 - k.cx) / k.fx;
                let ze = 300.0 / (1.0 - 0.3 * t);
                err2 += ((zm - ze) as f64).powi(2);
                n += 1;
            }
        }
        let rms = (err2 / n as f64).sqrt();
        assert!(n > 2700, "coverage {n}");
        assert!(rms < 0.3, "rms {rms} mm over {n} px");
    }

    /// A wall that was `fringes_mm` away when the fringes were taken and is `dots_mm` away for the
    /// speckle pair, looked at with [`HybridParams::follow_movement`] or without.
    fn moving_wall(fringes_mm: f32, dots_mm: f32, follow_movement: bool) -> (DepthMap, Option<DepthMap>, Option<Movement>) {
        let rig = StereoRig { height: 160, ..rig() };
        let (l, r, _) = render(&rig, |_| dots_mm);
        let (_, _, f) = render(&rig, |_| fringes_mm);
        hybrid_depth_moving(&l, &r, Some(&f), &rig, &HybridParams { follow_movement, dot_fill: DotFill::WeakFringes, ..HybridParams::default() })
    }

    #[test]
    fn a_moving_scanner_keeps_its_depth_and_shows_the_time_of_the_fringes() {
        let median = |d: &DepthMap| {
            let mut z: Vec<f32> = (8..152).flat_map(|y| (160..300).filter_map(move |x| d.get_depth_mm(x, y))).collect();
            z.sort_by(f32::total_cmp);
            (z.len(), z.get(z.len() / 2).copied().unwrap_or(f32::NAN))
        };
        let (still, ..) = moving_wall(300.0, 300.0, true);
        let (n, _) = median(&still);
        assert_eq!(still.data, moving_wall(300.0, 300.0, false).0.data, "a still scanner gets the same depth");
        // 1 mm nearer or farther is about 1 px here, the fringe period about 10 px.
        for dots_mm in [297.0, 303.5] {
            let (lost, ..) = moving_wall(300.0, dots_mm, false);
            assert!(median(&lost).0 < n / 20, "{dots_mm}: {} of {n} px without the rule", median(&lost).0);
            let (found, filled, movement) = moving_wall(300.0, dots_mm, true);
            for depth in [&found, filled.as_ref().unwrap()] {
                let (count, z) = median(depth);
                assert!(count > n * 9 / 10 && (z - 300.0).abs() < 0.1, "{dots_mm}: {count} of {n} px at {z} mm");
            }
            let rig = rig();
            let expected = rig.disparity_from_depth(300.0) - rig.disparity_from_depth(dots_mm);
            let shift = movement.unwrap().shift_px().unwrap();
            assert!((shift - expected).abs() < 0.6, "{dots_mm}: {shift} px, expected {expected}");
        }
    }

    /// How many of the pixels of `depth` in columns `from..to` stay after [`Movement::doubtful`], and their
    /// median depth.
    fn kept(now: &(DepthMap, Option<DepthMap>, Option<Movement>), before: Option<(&Movement, u64)>, from: u32, to: u32) -> (f32, f32) {
        let mut depth = now.0.clone();
        now.2.as_ref().unwrap().doubtful(before).inspect(|d| d.drop_from(&mut depth));
        let count = |d: &DepthMap| -> Vec<f32> { (8..d.height - 8).flat_map(|y| (from..to).map(move |x| (x, y))).filter_map(|(x, y)| d.get_depth_mm(x, y)).collect() };
        let mut z = count(&depth);
        z.sort_by(f32::total_cmp);
        (z.len() as f32 / count(&now.0).len().max(1) as f32, z.get(z.len() / 2).copied().unwrap_or(f32::NAN))
    }

    #[test]
    fn a_shift_of_a_whole_fringe_period_is_told_by_the_picture_before() {
        // The scanner comes nearer by `step` mm from picture to picture, 47 ms apart; the fringes
        // are GAP_MS older than their speckle pair.
        let picture = |z: f32, step: f32| moving_wall(z + step * movement::GAP_MS / 47.0, z, true);
        for step in [0.0, 1.5, 5.0, 9.0, -9.0, 14.0] {
            let (before, now) = (picture(300.0 + step, step).2.unwrap(), picture(300.0, step));
            // Beyond half a period the picture alone reads the wrong turn, and at a whole one no shift at all.
            let expected = -step * movement::GAP_MS / 47.0;
            let read = now.2.as_ref().unwrap().shift_px().unwrap();
            let right = (read - expected).abs() < 2.0;
            assert_eq!(right, step.abs() < 8.0, "{step} mm: {read} px");
            let (share, z) = kept(&now, Some((&before, 47)), 160, 300);
            assert_eq!(share, if right { 1.0 } else { 0.0 }, "{step} mm");
            assert!(!right || (z - 300.0 + expected).abs() < 0.2, "{step} mm: {z} mm");
            // With nothing to go by (the first picture, or one long after the last), only what the phase
            // search finds by itself counts.
            for alone in [None, Some((&before, 400))] {
                assert_eq!(kept(&now, alone, 160, 300).0, if read.abs() <= 1.5 { 1.0 } else { 0.0 }, "{step} mm, alone");
            }
        }
    }

    #[test]
    fn an_object_that_moves_before_a_still_wall_is_followed_or_dropped_by_itself() {
        let rig = StereoRig { width: 640, height: 256, intrinsics: PinholeIntrinsics { cx: 170.0, ..rig().intrinsics }, ..rig() };
        let w = rig.width as usize;
        // Columns from 400 on show an object that comes nearer by `step` mm in 47 ms; it is at 300 mm for the dots.
        let edge = 400;
        let at = |z: f32| edge - rig.disparity_from_depth(z).round() as i32;
        let join = |a: &RgbImage, b: &RgbImage, from: i32| {
            let data = a.data.iter().zip(&b.data).enumerate().map(|(i, (a, b))| if (i % w) as i32 >= from { *b } else { *a }).collect();
            RgbImage { data, ..a.clone() }
        };
        let wall = render(&rig, |_| 330.0);
        let picture = |z: f32, step: f32| {
            let was = z + step * movement::GAP_MS / 47.0;
            let (near, earlier) = (render(&rig, |_| z), render(&rig, |_| was));
            let (l, r) = (join(&wall.0, &near.0, edge), join(&wall.1, &near.1, at(z)));
            let f = FringeImages {
                left: wall.2.left.iter().zip(&earlier.2.left).map(|(a, b)| join(a, b, edge)).collect(),
                right: wall.2.right.iter().zip(&earlier.2.right).map(|(a, b)| join(a, b, at(was))).collect(),
            };
            hybrid_depth_moving(&l, &r, Some(&f), &rig, &HybridParams { follow_movement: true, ..HybridParams::default() })
        };
        for (step, followed) in [(4.5, true), (11.0, false)] {
            let (before, now) = (picture(300.0 + step, step).2.unwrap(), picture(300.0, step));
            let (share, z) = kept(&now, Some((&before, 47)), 230, 330);
            assert!(share == 1.0 && (z - 330.0).abs() < 0.1, "the wall: {share} at {z} mm");
            let (share, z) = kept(&now, Some((&before, 47)), 480, 620);
            let was = 300.0 + step * movement::GAP_MS / 47.0;
            if followed {
                assert!(share == 1.0 && (z - was).abs() < 0.2, "the object: {share} at {z} mm, was at {was}");
            } else {
                // Read a whole period off, it would lie somewhere it never was.
                let (wrong, z) = kept(&now, None, 480, 620);
                assert!(share == 0.0, "the object: {share} left (alone: {wrong} at {z} mm, was at {was})");
            }
        }
    }

    #[test]
    fn weak_fringes_leave_a_hole_unless_the_speckle_match_fills_it() {
        let rig = rig();
        let (l, r, mut f) = render(&rig, |_| 350.0);
        // Dark paint in columns 200..240 of the left image and where the right one sees them: the
        // fringes there are below the limit, the dots are still found.
        let disparity = rig.disparity_from_depth(350.0).round() as i32;
        for (images, shift) in [(&mut f.left, 0), (&mut f.right, disparity)] {
            for (i, v) in images.iter_mut().flat_map(|image| image.data.iter_mut().enumerate()) {
                if (200..240).contains(&(i as i32 % rig.width as i32 + shift)) {
                    *v = (100.0 + (*v as f32 - 100.0) * 0.03).round() as u8;
                }
            }
        }
        let area = |depth: &DepthMap, from: u32, to: u32| -> Vec<f32> {
            (8..32).flat_map(|y| (from..to).map(move |x| (x, y))).filter_map(|(x, y)| depth.get_depth_mm(x, y)).collect()
        };
        let with = |dot_fill: DotFill| hybrid_depth_filled(&l, &r, Some(&f), &rig, &HybridParams { dot_fill, ..HybridParams::default() });
        let (plain, none) = with(DotFill::Off);
        assert!(none.is_none());
        assert!(area(&plain, 205, 235).is_empty(), "{} pixels", area(&plain, 205, 235).len());
        assert!(area(&plain, 250, 290).len() > 500);
        let (placed, filled) = with(DotFill::WeakFringes);
        let filled = filled.unwrap();
        assert_eq!(placed.data, plain.data, "what tracking gets does not depend on the fill");
        assert_eq!(placed.data, hybrid_depth(&l, &r, Some(&f), &rig, &HybridParams { dot_fill: DotFill::WeakFringes, ..HybridParams::default() }).data);
        let dark = area(&filled, 205, 235);
        assert!(dark.len() > 650, "{} of 720 pixels", dark.len());
        let mean = dark.iter().sum::<f32>() / dark.len() as f32;
        assert!((mean - 350.0).abs() < 2.0, "mean {mean}");
        assert_eq!(area(&filled, 250, 290), area(&plain, 250, 290), "readable fringes place their pixels as before");
    }

    #[test]
    fn dots_are_averaged_on_a_slope_beside_a_step_and_lean_on_the_fringes() {
        let (w, h) = (120usize, 60usize);
        // Sloped surface with a step of 5 px at column 80; fringes place the first 30 columns.
        let truth = |x: usize, y: usize| 90.0 + 0.3 * x as f32 - 0.2 * y as f32 + if x >= 80 { 5.0 } else { 0.0 };
        let mut seed = 7u32;
        let mut noise = move || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            ((seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 0.7
        };
        let (mut placed, mut filled) = (vec![f32::NAN; w * h], vec![f32::NAN; w * h]);
        for (i, v) in filled.iter_mut().enumerate() {
            let (x, y) = (i % w, i / w);
            if x < 30 {
                placed[i] = truth(x, y);
                *v = placed[i];
            } else {
                *v = truth(x, y) + noise();
            }
        }
        filled[30 * w + 100] = f32::NAN;
        // A scrap by itself.
        for x in 40..70 {
            for y in 0..20 {
                if !((54..57).contains(&x) && (9..12).contains(&y)) {
                    filled[y * w + x] = f32::NAN;
                }
            }
        }
        let out = fit_dots(&filled, &placed, w, h);
        let rms = |d: &[f32], xs: std::ops::Range<usize>, ys: std::ops::Range<usize>| {
            let e: Vec<f32> = ys.flat_map(|y| xs.clone().map(move |x| (x, y))).map(|(x, y)| d[y * w + x] - truth(x, y)).filter(|e| !e.is_nan()).collect();
            (e.iter().map(|v| v * v).sum::<f32>() / e.len() as f32).sqrt()
        };
        assert!(rms(&filled, 40..70, 25..55) > 0.18);
        assert!(rms(&out, 40..70, 25..55) < 0.045, "{}", rms(&out, 40..70, 25..55));
        assert!(rms(&out, 76..84, 25..55) < 0.09, "the step stays: {}", rms(&out, 76..84, 25..55));
        assert!(rms(&out, 30..32, 25..55) < rms(&out, 40..70, 25..55), "next to the fringes");
        assert!((0..h).all(|y| (0..30).all(|x| out[y * w + x] == placed[y * w + x])), "what the fringes place stays");
        assert!(out[30 * w + 100].is_nan(), "a hole stays a hole");
        assert!(out[10 * w + 55].is_nan(), "a scrap is dropped");
    }

    #[test]
    fn speckle_only_still_gives_depth() {
        let rig = rig();
        let (l, r, _) = render(&rig, |_| 350.0);
        let depth = match_pair(&l, &r, &rig, &HybridParams::default());
        let valid: Vec<f32> = (8..32).flat_map(|y| (160..300).map(move |x| (x, y))).filter_map(|(x, y)| depth.get_depth_mm(x, y)).collect();
        assert!(valid.len() > 2700, "coverage {}", valid.len());
        let mean = valid.iter().sum::<f32>() / valid.len() as f32;
        assert!((mean - 350.0).abs() < 2.0, "mean {mean}");
    }
}
