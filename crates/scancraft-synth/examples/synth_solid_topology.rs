//! Make Solid's topology and mesh defects per scene, with the app's settings
//! (`app_pipeline::make_solid`), the passes at their true poses and isolated by the labels.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_solid_topology -- <data dir> [filter[,filter...]] [--app-isolation]
//! ```
//!
//! One line per scene: watertight, components, genus, (self-intersecting pairs, folded edges)
//! before and after the local repair, the wall median and the time. `synth_eval` reports the
//! topology but not the defects. Uses only API that `main` before the tilt correction already
//! had, so the same file builds on older commits for a before/after comparison.

use std::path::PathBuf;

use scancraft_synth::app_pipeline as app;
use scancraft_synth::write::LABEL_TABLE;
use scancraft_synth::Truth;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let positional: Vec<&String> = args.iter().filter(|a| !a.starts_with("--")).collect();
    let Some(data) = positional.first() else {
        eprintln!("usage: synth_solid_topology <data dir> [filter[,filter...]] [--app-isolation]");
        std::process::exit(2);
    };
    let filters: Vec<&str> = positional.get(1).map(|s| s.split(',').collect()).unwrap_or_else(|| vec![""]);
    let app_isolation = args.iter().any(|a| a == "--app-isolation");
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(data).expect("read the data dir").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
    scenes.sort();
    for dir in scenes.iter().filter(|p| p.file_name().is_some_and(|n| filters.iter().any(|f| n.to_string_lossy().contains(f)))) {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let Ok(truth) = Truth::load(dir) else { continue };
        let passes = app::load_passes(dir, &truth).expect("passes");
        let isolations: Vec<app::Isolation> = passes
            .iter()
            .map(|p| match (&p.labels, app_isolation) {
                (Some(l), false) => {
                    let object: Vec<bool> = l.iter().map(|v| *v != LABEL_TABLE).collect();
                    let kept = object.iter().filter(|o| **o).count();
                    app::Isolation { object, support: app::isolate(&p.points).support, kept, fallback: false, seconds: 0.0 }
                }
                _ => app::isolate(&p.points),
            })
            .collect();
        let poses: Vec<_> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
        let placed = app::place(&passes, &isolations, &poses, false);
        let t = std::time::Instant::now();
        match app::make_solid(&placed) {
            Ok(solid) => {
                let r = &solid.report;
                println!(
                    "{name:28} watertight {} components {} genus {} defects {:?} -> {:?} wall {:.3} mm  {:.1} s",
                    r.topology.watertight,
                    r.topology.components.len(),
                    r.topology.genus_total(),
                    r.defects_before,
                    r.defects_after,
                    r.wall_median_mm,
                    t.elapsed().as_secs_f64()
                );
            }
            Err(e) => println!("{name:28} no solid: {e}"),
        }
    }
}
