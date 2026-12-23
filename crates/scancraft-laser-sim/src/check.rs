//! The simulator's self-check: a clean flat plate (no noise, no speckle, no clipping) must come
//! back from the real laser code where it was put.

use crate::measure::percentile;
use crate::plain;
use crate::render::{finish, Exposure, Optics, FROZEN};
use crate::rig::{HEIGHT, WIDTH};
use crate::run::Scanner;
use crate::scene::{plate, Look, Scene};
use crate::score::Outcome;
use crate::sheets::Shot;
use scancraft_laser::steger::{self, StegerParams};
use scancraft_synth::Rigid;

/// No noise and no speckle, dim enough not to clip.
pub const CLEAN: Optics = Optics { sheet_mm: 0.15, blur_px: 0.6, brightness: 170.0, noise: [0.0; 2], speckle: 0.0, ..FROZEN };

/// What came back from one plate.
#[derive(Debug, Clone)]
pub struct PlateCheck {
    /// Error of the code's line centres across the line, px: median, left and right.
    pub shift: [f64; 2],
    /// The same without sign.
    pub centre: [f64; 2],
    /// Depth error along the left ray, mm: median and 95 %.
    pub depth: [f64; 2],
    pub wrong_pairs: usize,
    pub ghosts: usize,
    /// Truth samples more than 10 rows from a line end and not "model edge".
    pub samples: usize,
    /// Share of them that become points.
    pub points: f64,
    /// Share of the samples more than 10 rows from a line end that are "model edge" and so left
    /// out of `points`.
    pub left_out: f64,
    /// Share of *all* samples more than 10 rows from a line end that become points.
    pub points_all: f64,
    /// Share of them where a plain detector finds the line in both images.
    pub drawn: f64,
    pub peak: f32,
}

impl PlateCheck {
    /// The line is drawn where it belongs.
    pub fn drawn_right(&self) -> bool {
        self.shift.iter().all(|s| s.abs() < 0.02) && self.centre.iter().all(|c| *c < 0.02) && self.depth[0] < 0.02 && self.depth[1] < 0.05 && self.wrong_pairs == 0 && self.drawn >= 0.95
    }

    /// The code makes points of nearly all of it where the factory model fits the light.
    pub fn code_keeps(&self) -> bool {
        self.points >= 0.95
    }

    /// The code makes points of nearly all of it, also where the model is off.
    pub fn code_keeps_all(&self) -> bool {
        self.points_all >= 0.95
    }
}

/// A large white plate `z` mm away, turned by `tilt` degrees. `shift_px` moves the drawn left
/// image to the right by 0 or 0.5 px: a drawing fault the check has to see.
pub fn check_plate(scanner: &Scanner, z: f64, tilt: f64, shot: Shot, shift_px: f64) -> PlateCheck {
    let scene = Scene::new("plate", plate(400.0, 400.0, 5.0), Rigid::axis_angle([0.3, 1.0, 0.0], tilt, [55.0, 0.0, z]), true, |_, _| Look::matt(1.0));
    let mut clean = scanner.draw(&scene, shot, &CLEAN, 0.0);
    if shift_px != 0.0 {
        assert_eq!(shift_px, 0.5);
        for row in clean[0].grey.chunks_mut(WIDTH) {
            (1..WIDTH).rev().for_each(|x| row[x] = 0.5 * (row[x] + row[x - 1]));
        }
    }
    let peak = clean.iter().flat_map(|c| &c.grey).fold(0f32, |a, b| a.max(*b));
    let buffer = finish(&clean, &CLEAN, &Exposure { shot, fill: 0.0, scene_seed: 1, frame_seed: 1 });
    let (_, score) = scanner.judge(&scene, &clean, shot, &buffer);
    let image = |side: usize| &buffer[side * WIDTH * HEIGHT..(side + 1) * WIDTH * HEIGHT];
    let row = |v: f64| (v.round().max(0.0) as usize).min(HEIGHT - 1);

    // The code's centres against the lit points, across the line.
    let mut centre = [Vec::new(), Vec::new()];
    // Is the line in the images at all? A plain detector has to find it in both.
    let mut plain_rows = [vec![Vec::new(); HEIGHT], vec![Vec::new(); HEIGHT]];
    for side in 0..2 {
        let mut rows = vec![Vec::new(); HEIGHT];
        for c in steger::extract(image(side), WIDTH, HEIGHT, &StegerParams::default(), 0) {
            rows[row(c.v as f64)].push(c);
        }
        for (l, _) in score.samples.iter().filter(|s| s.0.to_end > 3.0) {
            let (x, y) = l.raw[side];
            for c in rows[row(y)].iter().filter(|c| (c.u as f64 - x).abs() < 1.5 && (c.v as f64 - y).abs() < 1.0) {
                // Distance from the true point across the found tangent, positive to the right.
                let n = (c.tv as f64, -c.tu as f64);
                let s = if n.0 < 0.0 { -1.0 } else { 1.0 };
                centre[side].push(s * ((c.u as f64 - x) * n.0 + (c.v as f64 - y) * n.1));
            }
        }
        for c in plain::centres(image(side), WIDTH, HEIGHT) {
            plain_rows[side][row(c.v as f64)].push(c.u as f64);
        }
    }
    let mut depth: Vec<f64> = score.samples.iter().filter_map(|s| if let Outcome::Point(e) = s.1.outcome { Some(e) } else { None }).collect();
    // Ten rows are about 2 mm of the line at these distances.
    let ten_rows = 10.0 * z / 1482.0 * 1.3;
    let (edge, inner): (Vec<_>, Vec<_>) = score.samples.iter().filter(|s| s.0.to_end > ten_rows).partition(|s| s.1.model_edge);
    let share = |n: usize| n as f64 / inner.len() as f64;
    let points = |v: &[&(crate::truth::Lit, crate::score::Scored)]| v.iter().filter(|s| matches!(s.1.outcome, Outcome::Point(_))).count();
    let all = (edge.len() + inner.len()) as f64;
    PlateCheck {
        shift: [0, 1].map(|s| percentile(&mut centre[s].clone(), 0.5)),
        centre: [0, 1].map(|s| percentile(&mut centre[s].iter().map(|x| x.abs()).collect::<Vec<_>>(), 0.5)),
        depth: [percentile(&mut depth, 0.5), percentile(&mut depth, 0.95)],
        wrong_pairs: score.samples.iter().filter(|s| s.1.outcome == Outcome::WrongPair).count(),
        ghosts: score.ghosts,
        samples: inner.len(),
        points: share(points(&inner)),
        left_out: edge.len() as f64 / all,
        points_all: (points(&edge) + points(&inner)) as f64 / all,
        drawn: share(inner.iter().filter(|s| (0..2).all(|k| plain_rows[k][row(s.0.raw[k].1)].iter().any(|u| (u - s.0.raw[k].0).abs() < 1.0))).count()),
        peak,
    }
}
