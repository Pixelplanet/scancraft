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

/// The recording's numbers for drawn pairs of the same patches: every speckle seed gives two
/// frames that differ only in sensor noise.
pub fn simulate(scanner: &Scanner, patches: &[Drawn], shot: Shot, optics: &Optics, seeds: u64, fill: f64) -> (Measure, Noise, Vec<View>) {
    let mut total = (Measure::default(), Noise::default(), Vec::new());
    for (i, Drawn { patch, rows, look }) in patches.iter().enumerate() {
        let scene = patch_scene(&scanner.rig, patch, patch.plane.expect("a patch with a plane"), *rows, *look);
        let clean = scanner.draw(&scene, shot, optics, fill);
        let runs: Vec<(Measure, Noise, View)> = (0..seeds)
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
                (m, n, a)
            })
            .collect();
        for (m, n, view) in runs {
            total.0.merge(&m);
            total.1.merge(&n);
            total.2.push(view);
        }
    }
    total
}
