//! Auto Align of every further pass of the multi-pass scenes against pass 1 (the app's
//! `align_robust` on the isolated object points, as `synth_eval` runs it) and the error against
//! the truth, without meshing: fast enough to iterate on alignment.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_align -- <data dir> [filter] [--candidates]
//! ```
//!
//! Per pass: rotation error (deg), RMS translation error over the pass's points (mm), the
//! verdict, whether the result is flagged ambiguous, the seconds. `--candidates` lists every
//! candidate with its own error against the truth and its score.

use std::path::PathBuf;
use std::time::Instant;

use scancraft_synth::app_pipeline as app;
use scancraft_synth::Truth;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let positional: Vec<&String> = args.iter().filter(|a| !a.starts_with("--")).collect();
    let Some(data) = positional.first() else {
        eprintln!("usage: synth_align <data dir> [filter] [--candidates]");
        std::process::exit(2);
    };
    let filter = positional.get(1).map(|s| s.as_str()).unwrap_or("");
    let list = args.iter().any(|a| a == "--candidates");
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(data).expect("read the data dir").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
    scenes.sort();
    let (mut flips, mut checked, mut ambiguous) = (0, 0, 0);
    println!("{:30} {:>4} {:>9} {:>9} {:>9} {:>10} {:>5}", "scene", "pass", "rot deg", "trans mm", "verdict", "ambiguous", "s");
    for dir in scenes.iter().filter(|p| p.file_name().is_some_and(|n| n.to_string_lossy().contains(filter))) {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let Ok(truth) = Truth::load(dir) else { continue };
        if truth.passes.len() < 2 {
            continue;
        }
        let passes = match app::load_passes(dir, &truth) {
            Ok(p) => p,
            Err(e) => {
                println!("{name:30} load failed: {e}");
                continue;
            }
        };
        let isolations: Vec<app::Isolation> = passes.iter().map(|p| app::isolate(&p.points)).collect();
        let poses: Vec<_> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
        let placed = app::place(&passes, &isolations, &poses, false);
        for (i, pl) in placed.iter().enumerate().skip(1) {
            let t = Instant::now();
            let mut moving = pl.clone();
            moving.transform = scancraft_core::Transform::default();
            match app::auto_align_full(&moving, &placed[0]) {
                Ok(r) => {
                    let err = |tr: &scancraft_core::Transform| {
                        let rot = scancraft_align::rotation_angle(tr.rotation, poses[i].rotation).to_degrees();
                        let probe: Vec<glam::Vec3> = pl.surfels.iter().step_by((pl.surfels.len() / 5000).max(1)).map(|s| s.0).collect();
                        (rot, scancraft_align::rms_displacement_on(tr, &poses[i], &probe))
                    };
                    let (rot, trans) = err(&r.transform());
                    checked += 1;
                    if rot > 5.0 {
                        flips += 1;
                    }
                    let amb = ambiguity_label(&r);
                    if amb != "no" {
                        ambiguous += 1;
                    }
                    println!("{name:30} {:>4} {rot:>9.3} {trans:>9.3} {:>9} {amb:>10} {:>5.1}", passes[i].id, r.verdict().label(), t.elapsed().as_secs_f32());
                    if list {
                        for c in &r.candidates {
                            let (cr, ct) = err(&c.alignment.transform);
                            println!("      voxel {:>5.2} rev {:5} score {:.3} {:>9} err {cr:7.3} deg {ct:8.3} mm  {:?}", c.voxel_mm, c.reversed, c.score(), c.verdict().label(), c.alignment.quality);
                        }
                    }
                }
                Err(e) => println!("{name:30} {:>4} failed: {e}", passes[i].id),
            }
        }
    }
    println!("\n{checked} passes checked, {flips} more than 5 deg off, {ambiguous} flagged ambiguous");
}

fn ambiguity_label(_r: &scancraft_align::RobustAlignment) -> String {
    "?".into()
}
