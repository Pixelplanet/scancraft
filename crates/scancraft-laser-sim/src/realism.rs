//! The flat patches of the recording, drawn: same rig, model, distance, tilt and brightness.

use crate::measure::{percentile, Measure, Noise, Patch, Plane, View};
use crate::render::{finish, sensor_frame, Exposure, Optics};
use crate::rig::{SimRig, WIDTH};
use crate::run::Scanner;
use crate::scene::{plate, Look, Scene};
use crate::sheets::Shot;
use crate::trace::depth_source;
use glam::{DQuat, DVec3};
use rayon::prelude::*;
use scancraft_synth::Rigid;

/// Fill and room light on the paper of the recording, grey over black (measured between
/// lines of the tuning direction).
pub const PAPER_FILL: f64 = 25.0;

/// First and last raw row of the lines that cross the patch (median over the plain detector's
/// chains with at least 15 rows inside it): where the paper ends.
pub fn line_rows(views: &[View], patch: &Patch) -> Option<(f64, f64)> {
    let mut ends = [Vec::new(), Vec::new()];
    for c in views.iter().flat_map(|v| &v.plain[0]) {
        if c.raw.iter().filter(|p| patch.contains_left(p.0 as f64, p.1 as f64)).count() >= 15 {
            let rows = c.raw.iter().map(|p| p.1 as f64);
            ends[0].push(rows.clone().fold(f64::INFINITY, f64::min));
            ends[1].push(rows.fold(0.0, f64::max));
        }
    }
    (!ends[0].is_empty()).then(|| (percentile(&mut ends[0], 0.5), percentile(&mut ends[1], 0.5)))
}

/// The patch's plane, lit between two raw rows of the left image (`rows`), 150 px wider than the
/// outline to both sides.
pub fn patch_scene(rig: &SimRig, patch: &Patch, plane: Plane, rows: (f64, f64), look: Look) -> Scene {
    let (lo, hi) = patch.outline.iter().fold((f64::INFINITY, 0f64), |(a, b), p| (a.min(p.x), b.max(p.x)));
    let (lo, hi) = ((lo - 150.0).max(0.0), (hi + 150.0).min(WIDTH as f64 - 1.0));
    let turn = DQuat::from_rotation_arc(DVec3::Z, plane.normal);
    let corners: Vec<DVec3> = [(lo, rows.0), (hi, rows.0), (hi, rows.1), (lo, rows.1)]
        .iter()
        .map(|p| {
            let (u, v) = rig.rectify(0, p.0, p.1);
            let ray = rig.ray(0, u, v);
            turn.inverse() * (ray * (plane.offset / plane.normal.dot(ray)))
        })
        .collect();
    let lo = corners.iter().fold(DVec3::INFINITY, |a, b| a.min(*b));
    let hi = corners.iter().fold(DVec3::NEG_INFINITY, |a, b| a.max(*b));
    let (mid, half) = (0.5 * (lo + hi), 0.5 * (hi - lo) + DVec3::splat(1.0));
    let sheet = Patch::new("lit", &corners.iter().map(|c| (c.x - mid.x, c.y - mid.y)).collect::<Vec<_>>());
    let look = move |p: DVec3, _| if sheet.contains_left(p.x, p.y) { look } else { Look::matt(0.0) };
    Scene::new(&patch.name, plate(half.x, half.y, 2.0), Rigid::new(turn, turn * mid), true, look)
}

/// Mean grey over black at 0 to 12 px from a line's middle along the row (mean of both sides),
/// for the saturated class or for all others.
pub fn profile(views: &[View], patch: &Patch, side: usize, saturated: bool) -> Vec<f64> {
    let (mut sum, mut n) = (vec![0.0; 13], 0.0);
    for v in views {
        let image = if side == 0 { &v.left } else { &v.right };
        for &(u, y) in v.plain[side].iter().flat_map(|c| &c.raw) {
            let inside = if side == 0 { patch.contains_left(u as f64, y as f64) } else { patch.contains_right(u as f64, y as f64, &v.rig) };
            let (x, row) = (u as f64, y.round() as usize * v.width);
            if !inside || (v.peak(side, u, y) >= 250.0) != saturated || !(14.0..v.width as f64 - 15.0).contains(&x) {
                continue;
            }
            let at = |x: f64| {
                let (i, f) = (x.floor() as usize, x.fract());
                image[row + i] as f64 * (1.0 - f) + image[row + i + 1] as f64 * f - crate::plain::BLACK
            };
            (0..13).for_each(|d| sum[d] += 0.5 * (at(x - d as f64) + at(x + d as f64)));
            n += 1.0;
        }
    }
    sum.iter().map(|s| s / n).collect()
}

/// A patch as it is drawn: which raw rows its lines cover, and how it reflects.
#[derive(Clone)]
pub struct Drawn {
    pub patch: Patch,
    pub rows: (f64, f64),
    pub look: Look,
}

/// How far a drawn value may be from the recorded one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Limit {
    /// Relative, both ways.
    Share(f64),
    Factor(f64),
    /// Difference of two shares.
    Points(f64),
}

impl Limit {
    pub fn holds(&self, recorded: f64, drawn: f64) -> bool {
        match *self {
            Limit::Share(x) => (drawn / recorded - 1.0).abs() <= x,
            Limit::Factor(x) => drawn / recorded <= x && recorded / drawn <= x,
            Limit::Points(x) => (recorded - drawn).abs() <= x,
        }
    }
}

/// One value judged over many independent sets of speckle and noise seeds. A single set is one
/// throw of the dice: the share of points of one set can be off by several points.
#[derive(Debug, Clone, Copy)]
pub struct Ruling {
    /// Mean, smallest and largest over the sets that have the value.
    pub mean: f64,
    /// Two standard errors of the mean.
    pub reach: f64,
    pub range: (f64, f64),
    /// Sets within the limit, and sets in all (a set without the value is not within it).
    pub within: usize,
    pub sets: usize,
    pub verdict: Verdict,
}

/// What the mean over the sets says, give or take two of its standard errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    Within,
    Misses,
    /// The limit lies inside the mean's own uncertainty (always so for a single set).
    TooClose,
}

impl Ruling {
    pub fn of(limit: Limit, recorded: f64, sets: &[f64]) -> Ruling {
        let have: Vec<f64> = sets.iter().copied().filter(|x| x.is_finite()).collect();
        let mean = if have.is_empty() { f64::NAN } else { have.iter().sum::<f64>() / have.len() as f64 };
        let range = have.iter().fold((f64::NAN, f64::NAN), |(a, b), &x| (a.min(x), b.max(x)));
        let within = have.iter().filter(|x| limit.holds(recorded, **x)).count();
        let var = have.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / (have.len() as f64 - 1.0);
        let reach = 2.0 * (var / have.len() as f64).sqrt();
        let verdict = match [mean, mean - reach, mean + reach].map(|x| limit.holds(recorded, x)) {
            _ if have.is_empty() => Verdict::Misses,
            [true, true, true] => Verdict::Within,
            [false, false, false] => Verdict::Misses,
            _ => Verdict::TooClose,
        };
        Ruling { mean, reach, range, within, sets: sets.len(), verdict }
    }
}

/// What is measured on drawn pairs.
#[derive(Default)]
pub struct Simulated {
    /// One entry per set of seeds; no two sets share a seed.
    pub sets: Vec<Measure>,
    pub noise: Noise,
    /// The first frame of every seed of the first set.
    pub views: Vec<View>,
}

impl Simulated {
    /// All sets together.
    pub fn total(&self) -> Measure {
        let mut m = Measure::default();
        self.sets.iter().for_each(|s| m.merge(s));
        m
    }
}

/// The recording's numbers for drawn pairs of the same patches: `sets` times `seeds` speckle
/// seeds, each with two frames that differ only in sensor noise.
pub fn simulate(scanner: &Scanner, patches: &[Drawn], shot: Shot, optics: &Optics, sets: u64, seeds: u64, fill: f64) -> Simulated {
    let mut total = Simulated::default();
    total.sets.resize_with(sets as usize, Measure::default);
    for (i, Drawn { patch, rows, look }) in patches.iter().enumerate() {
        let scene = patch_scene(&scanner.rig, patch, patch.plane.expect("a patch with a plane"), *rows, *look);
        let clean = scanner.draw(&scene, shot, optics, fill);
        let runs: Vec<(Measure, Noise, Option<View>)> = (0..sets * seeds)
            .into_par_iter()
            .map(|seed| {
                let view = |frame: u64| {
                    let e = Exposure { shot, fill, scene_seed: 100 * seed + i as u64, frame_seed: 1000 * seed + 10 * i as u64 + frame };
                    let f = sensor_frame(&scanner.rig, shot, &finish(&clean, optics, &e), frame);
                    View::new(&mut depth_source(crate::render::pattern_of(shot), &scanner.model), &f).expect("a laser frame")
                };
                let (a, b) = (view(0), view(1));
                let (mut m, mut n) = (Measure::default(), Noise::default());
                m.add(&b, Some(&a), patch);
                n.add(&a, &b, patch);
                (m, n, (seed < seeds).then_some(a))
            })
            .collect();
        for (k, (m, n, view)) in runs.into_iter().enumerate() {
            total.sets[k / seeds as usize].merge(&m);
            total.noise.merge(&n);
            total.views.extend(view);
        }
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Shares of points of ten sets of seeds against the recorded 81.5 %, limit 10 points: the
    /// first set passes, and so do six of ten, but the mean does not.
    #[test]
    fn one_lucky_set_of_seeds_does_not_decide() {
        let sets = [0.751, 0.736, 0.724, 0.693, 0.730, 0.709, 0.635, 0.727, 0.713, 0.727];
        let limit = Limit::Points(0.10);
        assert!(limit.holds(0.815, sets[0]));
        assert_eq!(Ruling::of(limit, 0.815, &sets[..1]).verdict, Verdict::TooClose, "one set says nothing");
        let all = Ruling::of(limit, 0.815, &sets);
        assert_eq!((all.within, all.sets, all.range, all.verdict), (6, 10, (0.635, 0.751), Verdict::TooClose));
        // Clear cases, and nothing drawn at all.
        let near = |x: f64| [x - 0.01, x, x + 0.01];
        assert_eq!(Ruling::of(limit, 0.815, &near(0.78)).verdict, Verdict::Within);
        assert_eq!(Ruling::of(limit, 0.815, &near(0.65)).verdict, Verdict::Misses);
        assert_eq!(Ruling::of(limit, 0.815, &[f64::NAN]).verdict, Verdict::Misses);
    }

    #[test]
    fn limits_hold_both_ways() {
        assert!(Limit::Share(0.15).holds(2.0, 2.29) && !Limit::Share(0.15).holds(2.0, 1.69));
        assert!(Limit::Factor(1.5).holds(1.0, 0.67) && !Limit::Factor(1.5).holds(1.0, 0.66) && !Limit::Factor(1.5).holds(1.0, 1.51));
    }
}
