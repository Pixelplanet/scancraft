//! Fits the light sheets to a pass's factory model and says how far they are from it; then
//! how far the recorded points lie from them: the constants `CROSS_SHIFT` (on a Cross Lines pass)
//! and `SINGLE_OFFSET` (on a Single Line pass) of `sheets.rs`.
//!
//! `cargo run --release -p scancraft-laser-sim --example fit_lights -- <pass dir>`

use glam::DVec3;
use rayon::prelude::*;
use scancraft_core::SensorFrame;
use scancraft_laser::Pattern;
use scancraft_laser_sim::measure::{percentile, Patch};
use scancraft_laser_sim::pass::Pass;
use scancraft_laser_sim::patches;
use scancraft_laser_sim::rig::SimRig;
use scancraft_laser_sim::sheets::{section_shift, sheet_column, single_offset, Lights, CROSS_SHIFT};
use scancraft_laser_sim::trace::{depth_source, trace};

fn main() {
    let folder = std::env::args().nth(1).expect("usage: fit_lights <pass dir>");
    let pass = Pass::open(std::path::Path::new(&folder)).expect("the pass opens");
    let rig = SimRig::new(pass.calibration.clone());
    let (lights, quality) = Lights::fit(&pass.model, &rig);
    for section in 0..2 {
        println!("section {section}: light from {:.2?} mm", lights.cross[section][0].apex().to_array());
        let q: Vec<String> = quality.lines.iter().filter(|q| q.0 == section).map(|q| format!("{:.2}/{:.2}", q.2, q.3)).collect();
        println!("  model minus sheet, 180 to 320 mm, median / largest px per line: {}", q.join(" "));
    }
    let mut frames = Vec::new();
    pass.frames(|f| {
        frames.push(f);
        true
    })
    .expect("the recording decodes");
    if pass.pattern == Pattern::Cross {
        cross(&pass, &rig, &lights, &frames);
    } else {
        let points: Vec<_> = frames
            .par_iter()
            .step_by(4)
            .flat_map_iter(|f| trace(&mut depth_source(pass.pattern, &pass.model), f).expect("a laser frame").samples.into_iter().filter_map(|s| s.point.map(|p| p.as_dvec3())).collect::<Vec<_>>())
            .collect();
        let (c, rms) = single_offset(&pass.model, &points);
        let (lo, hi) = points.iter().fold((f64::MAX, 0f64), |(a, b), p| (a.min(p.z), b.max(p.z)));
        println!("single line: {} points, {lo:.0} to {hi:.0} mm; X = record + {:.4} + {:.6} Y + {:.6} Z, rms {rms:.3} mm", points.len(), c[0], c[1], c[2]);
    }
}

/// Points of the judged paper, or all others.
#[derive(Clone, Copy)]
struct Found {
    section: usize,
    line: usize,
    paper: bool,
    p: DVec3,
}

/// How far recorded points lie from the sheets, line by line, before and after the move that fits
/// the points *off* the paper best: the paper then tells whether the move holds elsewhere.
fn cross(pass: &Pass, rig: &SimRig, lights: &Lights, frames: &[SensorFrame]) {
    let paper = patches::paper();
    let found: Vec<Found> = frames
        .par_iter()
        .flat_map_iter(|f| {
            let t = trace(&mut depth_source(pass.pattern, &pass.model), f).expect("a laser frame");
            let chains = &t.lines.left;
            t.samples
                .iter()
                .filter_map(|s| {
                    let on = |q: &Patch| q.contains_left(s.raw.0 as f64, s.raw.1 as f64);
                    Some(Found { section: usize::from(chains[s.chain].slope > 0.0), line: s.line?, paper: paper.iter().any(on), p: s.point?.as_dvec3() })
                })
                .collect::<Vec<_>>()
        })
        .collect();
    for section in 0..2 {
        let of = |paper: bool, line: usize| found.iter().filter(move |f| f.section == section && f.line == line && f.paper == paper);
        // The same number of points from every line, spread over its frames.
        let mut fit = Vec::new();
        for line in 0..15 {
            let all: Vec<_> = of(false, line).collect();
            fit.extend((0..1000).filter(|_| all.len() >= 500).map(|i| (line, all[i * all.len() / 1000].p)));
        }
        let shift = section_shift(&lights.cross[section], &fit);
        println!("section {section}: recorded light = sheets moved by {:.3?} mm (in use: {:.3?})", shift.to_array(), CROSS_SHIFT[section].to_array());
        let moved = lights.clone().moved([shift; 2]);
        for (what, paper) in [("off the paper (fitted)", false), ("on the paper (not fitted)", true)] {
            let mut lines = Vec::new();
            let mut all = [Vec::new(), Vec::new()];
            for line in 0..15 {
                let pts: Vec<_> = of(paper, line).step_by(5).collect();
                if pts.len() < 100 {
                    continue;
                }
                let miss = |l: &Lights| -> Vec<f64> {
                    pts.iter().map(|f| rig.project(1, f.p).0 - sheet_column(rig, &l.cross[section][line], f.p)).collect()
                };
                let (mut a, mut b) = (miss(lights), miss(&moved));
                lines.push(format!("{line}: {:+.2} -> {:+.2}", percentile(&mut a, 0.5), percentile(&mut b, 0.5)));
                all[0].extend(a.iter().map(|x| x.abs()));
                all[1].extend(b.iter().map(|x| x.abs()));
            }
            println!("  {what}, right column found minus sheet, median px per line: {}", lines.join(", "));
            println!("    all: median {:.2} -> {:.2} px", percentile(&mut all[0], 0.5), percentile(&mut all[1], 0.5));
        }
        for (lo, hi) in [(180.0, 205.0), (205.0, 220.0), (220.0, 250.0), (250.0, 320.0)] {
            let near: Vec<_> = found.iter().filter(|f| f.section == section && (lo..hi).contains(&f.p.z)).step_by(5).collect();
            let miss = |l: &Lights| {
                let mut m: Vec<f64> = near.iter().map(|f| (rig.project(1, f.p).0 - sheet_column(rig, &l.cross[section][f.line], f.p)).abs()).collect();
                percentile(&mut m, 0.5)
            };
            println!("  {lo:.0} to {hi:.0} mm: {} points, median {:.2} -> {:.2} px", near.len(), miss(lights), miss(&moved));
        }
    }
}
