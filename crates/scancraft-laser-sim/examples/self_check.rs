//! Checks the simulator itself: a clean flat plate (no noise, no speckle, no clipping) must come
//! back from the real laser code where it was put.
//!
//! `cargo run --release -p scancraft-laser-sim --example self_check -- [<pass dir>]`
//!   without a pass: the nominal scanner

use scancraft_laser::steger::{self, StegerParams};
use scancraft_laser_sim::measure::percentile;
use scancraft_laser_sim::plain;
use scancraft_laser_sim::render::{finish, Exposure, Optics};
use scancraft_laser_sim::rig::{HEIGHT, WIDTH};
use scancraft_laser_sim::run::Scanner;
use scancraft_laser_sim::scene::{plate, Look, Scene};
use scancraft_laser_sim::score::Outcome;
use scancraft_laser_sim::sheets::Shot;
use scancraft_synth::Rigid;

fn main() {
    let scanner = match std::env::args().nth(1) {
        Some(p) => Scanner::of(&scancraft_laser_sim::pass::Pass::open(std::path::Path::new(&p)).expect("the pass opens")),
        None => Scanner::nominal(),
    };
    println!("plate            light    | centre error across the line, px             | depth error along the ray, mm | of samples 10 rows off an end");
    println!("                          | L median |L| median  R median |R| median    | median   95 %                 | points   wrong pairs  ghosts  (samples)");
    let (mut ok, mut code) = (true, true);
    for z in [200.0, 280.0, 360.0] {
        for tilt in [0.0, 30.0] {
            let scene = Scene::new("plate", plate(400.0, 400.0, 5.0), Rigid::axis_angle([0.3, 1.0, 0.0], tilt, [55.0, 0.0, z]), true, |_, _| Look::matt(1.0));
            for shot in [Shot::Cross(0), Shot::Cross(1), Shot::Single] {
                let optics = Optics { sheet_mm: 0.15, blur_px: 0.6, brightness: 170.0, noise: [0.0; 2], speckle: 0.0, grain: [0.5; 2] };
                let exposure = Exposure { shot, fill: 0.0, scene_seed: 1, frame_seed: 1 };
                let started = std::time::Instant::now();
                let clean = scanner.draw(&scene, shot, &optics, 0.0);
                let ms = started.elapsed().as_secs_f64() * 1e3;
                let peak = clean.iter().flat_map(|c| &c.grey).fold(0f32, |a, b| a.max(*b));
                let buffer = finish(&clean, &optics, &exposure);
                let (_, score) = scanner.judge(&scene, &clean, shot, &buffer);
                // Centres against the lit points, across the line.
                let mut centre = [Vec::new(), Vec::new()];
                for side in 0..2 {
                    let found = steger::extract(&buffer[side * WIDTH * HEIGHT..(side + 1) * WIDTH * HEIGHT], WIDTH, HEIGHT, &StegerParams::default(), 0);
                    let mut rows = vec![Vec::new(); HEIGHT];
                    for c in &found {
                        rows[(c.v.round() as usize).min(HEIGHT - 1)].push(*c);
                    }
                    for (l, _) in score.samples.iter().filter(|s| s.0.to_end > 3.0) {
                        let (x, y) = l.raw[side];
                        for c in rows[y.round() as usize].iter().filter(|c| (c.u as f64 - x).abs() < 1.5 && (c.v as f64 - y).abs() < 1.0) {
                            // Distance from the true point across the found tangent, positive to the right.
                            let n = (c.tv as f64, -c.tu as f64);
                            let s = if n.0 < 0.0 { -1.0 } else { 1.0 };
                            centre[side].push(s * ((c.u as f64 - x) * n.0 + (c.v as f64 - y) * n.1));
                        }
                    }
                }
                let abs = |v: &Vec<f64>| percentile(&mut v.iter().map(|x| x.abs()).collect::<Vec<_>>(), 0.5);
                let m = [percentile(&mut centre[0].clone(), 0.5), abs(&centre[0]), percentile(&mut centre[1].clone(), 0.5), abs(&centre[1])];
                let mut depth: Vec<f64> = score.samples.iter().filter_map(|s| if let Outcome::Point(e) = s.1.outcome { Some(e) } else { None }).collect();
                let wrong = score.samples.iter().filter(|s| s.1.outcome == Outcome::WrongPair).count();
                // Is the line in the images at all? A plain detector has to find it in both.
                let plain = [0, 1].map(|side| {
                    let mut rows = vec![Vec::new(); HEIGHT];
                    for c in plain::centres(&buffer[side * WIDTH * HEIGHT..(side + 1) * WIDTH * HEIGHT], WIDTH, HEIGHT) {
                        rows[(c.v.round() as usize).min(HEIGHT - 1)].push(c.u as f64);
                    }
                    rows
                });
                // Ten rows are about 2 mm of the line at these distances.
                let ten_rows = 10.0 * z / 1482.0 * 1.3;
                let inner: Vec<_> = score.samples.iter().filter(|s| s.0.to_end > ten_rows && !s.1.model_edge).collect();
                let points = inner.iter().filter(|s| matches!(s.1.outcome, Outcome::Point(_))).count() as f64 / inner.len() as f64;
                let drawn = inner.iter().filter(|s| (0..2).all(|k| plain[k][s.0.raw[k].1.round() as usize].iter().any(|u| (u - s.0.raw[k].0).abs() < 1.0))).count() as f64 / inner.len() as f64;
                let (d50, d95) = (percentile(&mut depth, 0.5), percentile(&mut depth, 0.95));
                let geometry = m.iter().all(|e| e.abs() < 0.02) && d50 < 0.02 && d95 < 0.05 && wrong == 0;
                let pass = geometry && points >= 0.95;
                ok &= geometry && drawn >= 0.95;
                code &= pass;
                println!(
                    "{z:.0} mm {tilt:2.0} deg  {:<9}| {:+.4}   {:.4}      {:+.4}   {:.4}         | {d50:.4}   {d95:.4}               | {:5.1} %  {wrong:3}  {:5}  ({}) {}, drawn {:.1} %, peak {peak:.0}, {ms:.0} ms",
                    format!("{shot:?}"),
                    m[0],
                    m[1],
                    m[2],
                    m[3],
                    100.0 * points,
                    score.ghosts,
                    inner.len(),
                    match (geometry, pass) {
                        (false, _) => "WRONG PLACE",
                        (true, false) => "CODE LOSES POINTS",
                        _ => "ok",
                    },
                    100.0 * drawn
                );
            }
        }
    }
    println!("simulator: {}", if ok { "every line is drawn where it belongs" } else { "FAILED" });
    println!("laser code: {}", if code { "at least 95 % of the samples become points everywhere" } else { "loses more than 5 % of the samples on a clean plate (see the lines above)" });
    std::process::exit(i32::from(!ok));
}
