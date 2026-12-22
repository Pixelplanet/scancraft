//! How rough the passes captured as ScanCraft does it are (`CaptureSpec`), with the numbers the
//! app's own scans were published with.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_own_noise -- [scene filter] [key=value ...]
//! ```
//!
//! `key=value` changes a number of the frame model for this run (to calibrate it): `per_view`,
//! `translation_mm`, `rotation_deg`, `white_mm`, `locked_mm`, `merge_normal_mm`,
//! `min_observations`, `width_mm`.
//!
//! Every pass of every matching scene is scanned in memory and measured away from stickers (their
//! site radius + 1 mm) and edges (3 mm): patch spread (`realism::patch_spread`), normal error,
//! signed error against the truth, observations per point.

use glam::DVec3;
use rayon::prelude::*;
use scancraft_synth::realism::{measure, patch_spread, smooth_around};
use scancraft_synth::scan::{scan_pass, PointKind, ScanPoint};
use scancraft_synth::scene::FrameModel;
use scancraft_synth::scenes;
use scancraft_synth::sdf::v3;

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    v.get(v.len() / 2).copied().unwrap_or(0.0)
}

fn tune(model: &mut FrameModel, key: &str, value: f64) {
    match key {
        "per_view" => model.per_view = value as u32,
        "translation_mm" => model.translation_mm = value,
        "rotation_deg" => model.rotation_deg = value,
        "white_mm" => model.white_mm = value,
        "locked_mm" => model.locked_mm = value,
        "merge_normal_mm" => model.merge_normal_mm = value,
        "min_observations" => model.min_observations = value as u32,
        "width_mm" => model.lines.as_mut().expect("a laser scene").width_mm = value,
        _ => panic!("unknown number {key}"),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let filter = args.iter().find(|a| !a.contains('=')).cloned().unwrap_or_else(|| "own_".into());
    for mut scene in scenes::build_matching(&filter, &Default::default()) {
        for model in scene.passes.iter_mut().filter_map(|p| p.capture.as_mut()) {
            for (key, value) in args.iter().filter_map(|a| a.split_once('=')) {
                tune(&mut model.frames, key, value.parse().expect("a number"));
            }
        }
        for i in 0..scene.passes.len() {
            let t = std::time::Instant::now();
            let scan = scan_pass(&scene, i);
            let seconds = t.elapsed().as_secs_f64();
            let pts: Vec<&ScanPoint> = scan.points.iter().filter(|p| p.kind == PointKind::Part).collect();
            let pos: Vec<DVec3> = pts.iter().map(|p| p.pos).collect();
            let nrm: Vec<DVec3> = pts.iter().map(|p| p.normal).collect();
            let clear = |k: usize| {
                let p = pts[k].true_pos;
                scene.stickers.iter().all(|s| p.distance(v3(s.center)) > s.site_radius() + 1.0) && smooth_around(&scene.part, p, 3.0)
            };
            let spread = patch_spread(&pos, &nrm, 4000, clear);
            let error: Vec<f64> = pos.par_iter().map(|p| scene.part.sdf(*p)).collect();
            let mean = error.iter().sum::<f64>() / error.len().max(1) as f64;
            // Along the true normal of the surface each point came from: beside an edge the distance to
            // the part grows whichever way a point is off, so its mean is not zero there.
            let along = pts.iter().map(|p| (p.pos - p.true_pos).dot(p.true_normal)).sum::<f64>() / pts.len().max(1) as f64;
            let mut smooth: Vec<usize> = (0..pts.len()).step_by((pts.len() / 6000).max(1)).collect();
            smooth.retain(|&k| clear(k));
            let mean_smooth = smooth.iter().map(|&k| error[k]).sum::<f64>() / smooth.len().max(1) as f64;
            let angle = median(smooth.iter().map(|&k| pts[k].normal.dot(pts[k].true_normal).clamp(-1.0, 1.0).acos().to_degrees()).collect());
            let mut seen: Vec<u32> = pts.iter().map(|p| p.hits).collect();
            seen.sort_unstable();
            let q = |f: f64| seen.get((f * (seen.len().max(1) - 1) as f64) as usize).copied().unwrap_or(0);
            let r = measure(&pos, &nrm, &[], 3000);
            println!(
                "{:16} {:12} {:>7} pts ({seconds:.1} s) | {:.1} pts/mm² | patch std {:.3} p5-p95 {:.3} ({} patches) layered {:.1} % | normals {:.1}° | mean error {:+.4} all, {:+.4} along the normal, {:+.4} smooth | observations p10/50/90 {}/{}/{} | listed {}",
                scene.name, scene.passes[i].name, pts.len(), r.density_per_mm2, spread.std_mm, spread.p5_p95_mm, spread.patches, 100.0 * spread.layered_share, angle, mean, along, mean_smooth, q(0.1), q(0.5), q(0.9), scan.listed.len()
            );
        }
    }
}
