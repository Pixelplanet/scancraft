//! Sweep of one-sided through-hole plates over thickness and hole diameter, with Make Solid's
//! tunnel surgery off and on: does the surgery ever close a real hole (solid genus below the
//! truth's), and how measured are the cuts it keeps?
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_through_sweep -- <out dir> [t1,t2,...] [d1,d2,...]
//! ```
//!
//! Defaults: thickness 2,4,6,8 mm; hole diameter 1.5,3,5 mm. Each variant is
//! [`scancraft_synth::scenes::through_hole_variant`] (a plate scanned from the top only, so no
//! bore wall is ever seen), run through the app's pipeline with `--truth-isolation --no-align`,
//! like the through-hole checks of the evaluation. Prints one line per variant: the truth's genus
//! (one per hole), the solid's genus with the surgery off and on, and how many handles it closed
//! (`closed` > 0 on a part whose holes all are real means a real hole was closed).

use std::path::PathBuf;

use scancraft_synth::run::{run_scene_dir, RunOptions};
use scancraft_synth::scenes::{self, Options};
use scancraft_synth::write::{generate, Options as WriteOptions};

fn list(arg: Option<String>, default: &[f64]) -> Vec<f64> {
    match arg {
        Some(a) => a.split(',').filter_map(|v| v.trim().parse().ok()).collect(),
        None => default.to_vec(),
    }
}

fn main() {
    let mut args = std::env::args().skip(1);
    let Some(out) = args.next().map(PathBuf::from) else {
        eprintln!("usage: synth_through_sweep <out dir> [thicknesses] [diameters]");
        std::process::exit(2);
    };
    let thicknesses = list(args.next(), &[2.0, 4.0, 6.0, 8.0]);
    let diameters = list(args.next(), &[1.5, 3.0, 5.0]);
    std::fs::create_dir_all(&out).expect("create the output folder");
    let options = RunOptions { align_check: false, truth_isolation: true, ..RunOptions::default() };
    println!("{:>5} {:>5} {:>6} {:>10} {:>9} {:>9}", "t mm", "d mm", "truth", "genus off", "genus on", "closed");
    for &t in &thicknesses {
        for &d in &diameters {
            let scene = scenes::through_hole_variant(t, d, &Options { spacing_scale: 1.0 });
            generate(&scene, &out, &WriteOptions { reference_mesh: true }).unwrap_or_else(|e| panic!("{}: {e}", scene.name));
            let dir = out.join(&scene.name);
            let mut genus = [i64::MIN; 2];
            let mut truth = i64::MIN;
            for (k, on) in [false, true].into_iter().enumerate() {
                std::env::set_var("SCANCRAFT_SOLID_SURGERY", if on { "1" } else { "0" });
                match run_scene_dir(&dir, &options) {
                    Ok((res, _, _)) => {
                        truth = res.truth_topology.as_ref().map_or(i64::MIN, |t| t.genus);
                        genus[k] = res.eval("solid").map_or(i64::MIN, |m| m.topology.genus);
                    }
                    Err(e) => eprintln!("{}: {e}", scene.name),
                }
            }
            println!("{t:>5} {d:>5} {truth:>6} {:>10} {:>9} {:>9}", genus[0], genus[1], genus[0] - genus[1]);
        }
    }
}
