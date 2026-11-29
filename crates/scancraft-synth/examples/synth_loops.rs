//! Sorts the boundary loops of Reconstruct's meshes by what they are: pinholes in a measured
//! surface (on an edge or rim, or on a face) against true openings and unmeasured areas.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_loops -- <data dir> <eval dir> [filter[,filter...]] [--remesh] [--csv]
//! ```
//!
//! `<eval dir>` is a `synth_eval` output. Without `--remesh` each scene's `reconstruct.ply` is read;
//! with it `prepared.ply` (Reconstruct's input after its prepare step) is meshed again with the
//! current `implicit::reconstruct`, the app's settings and smoothing (fast: no isolation, merge or
//! evaluation), so a change to the mesher can be checked in seconds. Topology does not depend on
//! the marker fairing that follows in the app, so the loop counts are the app's.
//!
//! The kinds (edge / face pinholes, openings, unmeasured) are those of [`scancraft_synth::loops`].
//! `pin_mm` sums the pinholes' perimeters (a few long open stretches and many small holes can have
//! the same count). With `--csv` every loop goes to
//! `<eval dir>/<scene>/loops.csv` (kind, perimeter, edges, centroid, crossing, normal spread).

use std::path::{Path, PathBuf};

use glam::Vec3;
use scancraft_core::PointCloud;
use scancraft_synth::loops::{boundary_loops, centroid, classify, PointHash};
use scancraft_synth::write::Truth;

#[derive(Default, Clone, Copy)]
struct Counts {
    edge: usize,
    face: usize,
    opening: usize,
    unmeasured: usize,
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let positional: Vec<&String> = args.iter().filter(|a| !a.starts_with("--")).collect();
    let (Some(data), Some(eval)) = (positional.first(), positional.get(1)) else {
        eprintln!("usage: synth_loops <data dir> <eval dir> [filter[,filter...]] [--remesh] [--csv]");
        std::process::exit(2);
    };
    let filters: Vec<&str> = positional.get(2).map(|s| s.as_str()).unwrap_or("").split(',').collect();
    let remesh = args.iter().any(|a| a == "--remesh");
    let csv = args.iter().any(|a| a == "--csv");
    let (data, eval) = (PathBuf::from(data), PathBuf::from(eval));
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(&eval).expect("read the eval dir").flatten().map(|e| e.path()).filter(|p| p.join("merged.ply").is_file()).collect();
    scenes.sort();
    let scenes: Vec<PathBuf> = scenes.into_iter().filter(|p| p.file_name().is_some_and(|n| filters.iter().any(|f| n.to_string_lossy().contains(f)))).collect();
    println!("{:28} {:>6} {:>6} {:>6} {:>8} {:>10} {:>9} {:>6}", "scene", "loops", "edge", "face", "opening", "unmeasured", "pin_mm", "s");
    let mut total = Counts::default();
    let mut total_loops = 0;
    let mut total_pin = 0.0f32;
    for dir in &scenes {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let Ok(truth) = Truth::load(&data.join(&name)) else {
            eprintln!("{name}: no truth.json in the data dir");
            continue;
        };
        let t = std::time::Instant::now();
        let mesh = if remesh {
            let Some(cloud) = read_cloud(&dir.join("prepared.ply")) else {
                eprintln!("{name}: no prepared.ply (run synth_eval of this version first)");
                continue;
            };
            scancraft_synth::app_pipeline::mesh_prepared(&cloud, scancraft_synth::app_pipeline::defaults::MESH_SMOOTHNESS)
        } else {
            match scancraft_io::import_scan(dir.join("reconstruct.ply")).ok().and_then(|s| s.to_mesh()) {
                Some(m) => m,
                None => continue,
            }
        };
        let seconds = t.elapsed().as_secs_f64();
        let merged: Vec<Vec3> = read_cloud(&dir.join("merged.ply")).map(|c| c.points.iter().map(|p| Vec3::from(p.position)).collect()).unwrap_or_default();
        let near = PointHash::new(&merged, 0.7);
        let loops = boundary_loops(&mesh);
        let mut c = Counts::default();
        // Summed perimeter of the pinholes (edge and face loops), mm.
        let mut pin_mm = 0.0f32;
        let mut rows = vec!["kind,perimeter_mm,edges,cx,cy,cz,qx,qy,qz,spread_deg".to_string()];
        for l in &loops {
            let (kind, q, spread) = classify(&truth, &near, l);
            match kind {
                "edge" => c.edge += 1,
                "face" => c.face += 1,
                "opening" => c.opening += 1,
                _ => c.unmeasured += 1,
            }
            let cen = centroid(l);
            let per: f32 = (0..l.len()).map(|i| l[i].distance(l[(i + 1) % l.len()])).sum();
            if kind == "edge" || kind == "face" {
                pin_mm += per;
            }
            rows.push(format!("{kind},{per:.2},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{spread:.1}", l.len(), cen.x, cen.y, cen.z, q.x, q.y, q.z));
        }
        if csv {
            std::fs::write(dir.join(if remesh { "loops-remesh.csv" } else { "loops.csv" }), rows.join("\n") + "\n").expect("write loops.csv");
        }
        println!("{name:28} {:>6} {:>6} {:>6} {:>8} {:>10} {pin_mm:>9.0} {seconds:>6.1}", loops.len(), c.edge, c.face, c.opening, c.unmeasured);
        total_pin += pin_mm;
        total_loops += loops.len();
        total.edge += c.edge;
        total.face += c.face;
        total.opening += c.opening;
        total.unmeasured += c.unmeasured;
    }
    println!("{:28} {:>6} {:>6} {:>6} {:>8} {:>10} {total_pin:>9.0}", "total", total_loops, total.edge, total.face, total.opening, total.unmeasured);
}

fn read_cloud(path: &Path) -> Option<PointCloud> {
    scancraft_io::import_scan(path).ok().map(|s| s.to_point_cloud())
}

