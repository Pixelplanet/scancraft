//! Fits the light sheets to a pass's factory model and says how far they are from it; on a
//! Single Line pass also how far the recorded points lie from the factory record's surface.
//!
//! `cargo run --release -p scancraft-laser-sim --example fit_lights -- <pass dir>`

use rayon::prelude::*;
use scancraft_laser::Pattern;
use scancraft_laser_sim::pass::Pass;
use scancraft_laser_sim::rig::SimRig;
use scancraft_laser_sim::sheets::{single_offset, Lights};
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
    if pass.pattern == Pattern::Single {
        let mut frames = Vec::new();
        pass.frames(|f| {
            frames.push(f);
            true
        })
        .expect("the recording decodes");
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
