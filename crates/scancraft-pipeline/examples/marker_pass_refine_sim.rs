//! Refinement of finished marker passes on the simulator: every scene is run through the real
//! pipeline and tracker with several noise seeds and compared with the truth.
//!
//! `cargo run --release -p scancraft-pipeline --example marker_pass_refine_sim -- [--scenes <part of a name>|...] [--seeds 3]`

#[path = "../tests/support/marker_pass_sim.rs"]
mod sim;

use sim::*;
use std::time::Instant;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let value = |name: &str| args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).cloned();
    let filter = value("--scenes").unwrap_or_default();
    let seeds: u64 = value("--seeds").and_then(|s| s.parse().ok()).unwrap_or(3);
    let quick = args.iter().any(|a| a == "--no-surface");
    println!("scene seed | stored lost idle recorded | (a) worst | (b) rms p95 worst | floor rms worst | map rms worst on+off doubles table | surface med p95 cover far");
    // `--shard i/n`: every n-th scene, so several processes can share the work.
    let (shard, shards) = value("--shard").and_then(|s| s.split_once('/').and_then(|(a, b)| Some((a.parse::<usize>().ok()?, b.parse::<usize>().ok()?)))).unwrap_or((0, 1));
    for (k, scene) in all_scenes().into_iter().enumerate() {
        if k % shards.max(1) != shard {
            continue;
        }
        if !filter.is_empty() && !filter.split('|').any(|f| scene.name.contains(f)) {
            continue;
        }
        let t = Instant::now();
        let frames = render(&scene);
        let mut reference = (!quick).then(|| Reference::new(&scene, &frames));
        eprintln!("{}: rendered in {:.1} s", scene.name, t.elapsed().as_secs_f32());
        for seed in 1..=seeds {
            let t = Instant::now();
            let pass = run_pass(&scene, &frames, seed);
            let ran = t.elapsed().as_secs_f32();
            let poses = pass.poses();
            let live = pass.tracker.fused_points();
            // The control costs a rebuild: once per scene.
            let same = if seed == 1 { same_cloud(&live, &rebuilt(&pass, &poses).fused_points()).to_string() } else { "-".into() };
            let fit = best_fit(&poses, &pass.truth);
            let a = pose_error_first(&poses, &pass.truth);
            let b = pose_error(&poses, &pass.truth, &fit);
            let f = floor(&frames, &pass, seed);
            let m = map_error(&pass.map, &fit, 10);
            let s = reference.as_mut().map_or(SurfaceError::default(), |r| {
                r.keep_reached(&placed(&rebuilt(&pass, &pass.truth).fused_points(), &Rigid::IDENTITY));
                r.judge(&placed(&live, &fit))
            });
            println!(
                "{:<22} {seed} | {:>3} {:>3} {:>3} {:>3} | {:.2}/{:.1} | {:.3}/{:.3} {:.3}/{:.3} {:.3}/{:.3} | {:.3}/{:.3} {:.3}/{:.3} | {:.3} {:.3} {}+{} {} {} | {:.3} {:.3} {:.4} {:.4} {} | control {same} | {ran:.1}+{:.1} s",
                scene.name, pass.stored.len(), pass.lost, pass.idle, pass.observations.len(),
                a.deg.worst, a.mm.worst,
                b.deg.rms, b.mm.rms, b.deg.p95, b.mm.p95, b.deg.worst, b.mm.worst,
                f.deg.rms, f.mm.rms, f.deg.worst, f.mm.worst,
                m.rms, m.worst, m.on, m.off, m.doubles, m.table,
                s.median, s.p95, s.coverage, s.far, s.points,
                t.elapsed().as_secs_f32() - ran,
            );
        }
    }
}
