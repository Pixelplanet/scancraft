//! Refinement of finished marker passes on the simulator: every scene is run through the real
//! pipeline and tracker with several noise seeds, refined, rebuilt and compared with the truth
//! before and after.
//!
//! `cargo run --release -p scancraft-pipeline --example marker_pass_refine_sim -- [--scenes a|b]
//! [--seeds 3] [--weights equal,118,50] [--shard i/n] [--no-surface] [--tsv file] [--worst n]
//! [--orbits 0.015|0.03] [--first-seed 1]`
//!
//! `--orbits 0.015|0.03`: instead of the table, circles by hand with these steps (rad a frame,
//! one turn and 5 % overlap), to look for one that enters a sticker twice. `--scenes`: only scenes whose name contains one of the parts. `--weights`: the noise shapes to
//! try (`equal`, or a stereo baseline in mm). `--shard`: every n-th scene, so that several
//! processes can share the work. `--worst`: also list the n worst frames and
//! stickers after the refinement. A pass refused because nothing would improve is measured as well,
//! as it would have become ("refused"), so that the check can be judged. The whole table takes about half an hour of one process.

#[path = "../tests/support/marker_pass_sim.rs"]
mod sim;

use scancraft_markers::global::pass_refine::{refine_pass, PassRefineConfig, PassRefineOutcome, PassRefineReport, PoseCorrections, UnchangedReason};
use sim::*;
use std::fmt::Write as _;
use std::time::Instant;

/// Everything measured about one pass at one set of poses.
struct Measured {
    first: PoseError,
    fitted: PoseError,
    map: MapError,
    surface: SurfaceError,
}

fn measure(pass: &SimPass, poses: &[scancraft_core::Transform], map: &scancraft_markers::MarkerMap, cloud: Option<&[scancraft_core::Point3D]>, reference: Option<&Reference>) -> Measured {
    let fit = best_fit(poses, &pass.truth);
    Measured {
        first: pose_error_first(poses, &pass.truth),
        fitted: pose_error(poses, &pass.truth, &fit),
        map: map_error(map, &fit, 10),
        surface: reference.zip(cloud).map_or(SurfaceError::default(), |(r, c)| r.judge(&placed(c, &fit))),
    }
}

fn row(m: &Measured) -> String {
    let (a, b, s) = (&m.first, &m.fitted, &m.surface);
    format!(
        "(a) {:.2}/{:.2} (b) {:.3}/{:.3} {:.3}/{:.3} {:.3}/{:.3} | map {:.3} {:.3} {}+{} x{} t{} | surf {:.3} {:.3} {:.4} far {:.3} {}",
        a.deg.worst, a.mm.worst, b.deg.rms, b.mm.rms, b.deg.p95, b.mm.p95, b.deg.worst, b.mm.worst,
        m.map.rms, m.map.worst, m.map.on, m.map.off, m.map.doubles, m.map.table, s.median, s.p95, s.coverage, s.far, s.points
    )
}

/// The same numbers for a script: tab separated.
fn cells(m: &Measured) -> String {
    let (a, b, s) = (&m.first, &m.fitted, &m.surface);
    let mut out = String::new();
    for v in [a.deg.rms, a.mm.rms, a.deg.p95, a.mm.p95, a.deg.worst, a.mm.worst, b.deg.rms, b.mm.rms, b.deg.p95, b.mm.p95, b.deg.worst, b.mm.worst, m.map.rms, m.map.worst] {
        let _ = write!(out, "\t{v:.4}");
    }
    let _ = write!(out, "\t{}\t{}\t{}\t{}\t{:.4}\t{:.4}\t{:.5}\t{:.5}\t{}", m.map.on, m.map.off, m.map.doubles, m.map.table, s.median, s.p95, s.coverage, s.far, s.points);
    out
}

/// The `n` frames farthest from the truth after the refinement, and what is known about them.
fn list_worst(pass: &SimPass, before: &[scancraft_core::Transform], after: &[scancraft_core::Transform], frames: &[SimFrame], n: usize) {
    let (was, now) = (best_fit(before, &pass.truth), best_fit(after, &pass.truth));
    let error = |poses: &[scancraft_core::Transform], fit: &Rigid, i: usize| pose_error(&poses[i..=i], &pass.truth[i..=i], fit);
    let mut all: Vec<(usize, PoseError)> = (0..after.len()).map(|i| (i, error(after, &now, i))).collect();
    all.sort_by(|a, b| b.1.mm.worst.total_cmp(&a.1.mm.worst));
    for (i, e) in all.into_iter().take(n) {
        let (id, b) = (pass.stored[i], error(before, &was, i));
        let seen = frames.iter().find(|f| f.index == id).map_or(0, |f| f.detection.markers.len());
        let recorded = pass.observations.iter().find(|o| o.frame_index == id).map(|o| o.markers.len());
        println!("    frame {id}: {:.2} deg {:.2} mm -> {:.2} deg {:.2} mm, {seen} stickers seen, recorded {recorded:?}", b.deg.worst, b.mm.worst, e.deg.worst, e.mm.worst);
    }
}

/// The `n` map entries farthest from a true sticker, with how far off the noise-free detections of
/// that sticker are themselves.
fn list_worst_stickers(map: &scancraft_markers::MarkerMap, fit: &Rigid, frames: &[SimFrame], n: usize) {
    let truth = true_stickers();
    let nearest = |w: glam::DVec3| truth.iter().map(|s| (s.distance(w), *s)).min_by(|a, b| a.0.total_cmp(&b.0)).expect("stickers");
    let mut all: Vec<_> = map.markers.iter().map(|m| (nearest(fit.apply(m.pos().as_dvec3())), m)).collect();
    all.sort_by(|a, b| b.0 .0.total_cmp(&a.0 .0));
    for ((off, sticker), m) in all.into_iter().take(n) {
        let mut seen: Vec<f64> = frames
            .iter()
            .flat_map(|f| f.detection.markers.iter().map(|d| Rigid::of(&f.truth).apply(d.position.as_dvec3()).distance(sticker)))
            .filter(|d| *d < 5.0)
            .collect();
        seen.sort_by(f64::total_cmp);
        println!("    sticker {}: {off:.2} mm off, {} sightings; detected {} times, median {:.2} mm off", m.id, m.observations, seen.len(), seen.get(seen.len() / 2).copied().unwrap_or(f64::NAN));
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let value = |name: &str| args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).cloned();
    let filter = value("--scenes").unwrap_or_default();
    let seeds: u64 = value("--seeds").and_then(|s| s.parse().ok()).unwrap_or(3);
    let first: u64 = value("--first-seed").and_then(|s| s.parse().ok()).unwrap_or(1);
    let weights = value("--weights").unwrap_or_else(|| "equal".into());
    let quick = args.iter().any(|a| a == "--no-surface");
    let (shard, shards) = value("--shard").and_then(|s| s.split_once('/').and_then(|(a, b)| Some((a.parse::<usize>().ok()?, b.parse::<usize>().ok()?)))).unwrap_or((0, 1));
    let worst: usize = value("--worst").and_then(|s| s.parse().ok()).unwrap_or(0);
    let mut tsv = value("--tsv").map(|p| std::fs::File::create(p).expect("--tsv file"));
    println!("pose errors deg/mm at the object: (a) worst, relative to the first frame; (b) RMS, 95 %, worst after one best fit. map: RMS, worst mm, on+off a true sticker, x pairs under 5 mm, t table stickers. surf: median, 95 % mm, coverage, share far off, points");
    let scenes = match value("--orbits") {
        Some(steps) => steps.split('|').filter_map(|s| s.parse().ok()).map(|s: f32| SimScene::handheld(s, (1.05 * std::f32::consts::TAU / s) as u64)).collect(),
        None => all_scenes(),
    };
    for (k, scene) in scenes.into_iter().enumerate() {
        if k % shards.max(1) != shard || !(filter.is_empty() || filter.split('|').any(|f| scene.name.contains(f))) {
            continue;
        }
        let t = Instant::now();
        let frames = render(&scene);
        let mut reference = (!quick).then(|| Reference::new(&scene, &frames));
        eprintln!("{}: rendered in {:.1} s", scene.name, t.elapsed().as_secs_f32());
        for seed in first..first + seeds {
            let pass = run_pass(&scene, &frames, seed);
            let poses = pass.poses();
            let live = pass.tracker.fused_points();
            // The control costs a rebuild: once per scene.
            if seed == first && !quick {
                assert!(same_cloud(&live, &rebuilt(&pass, &poses).fused_points()), "{}: rebuilding unchanged frames gives another cloud", scene.name);
            }
            if let Some(r) = reference.as_mut() {
                r.keep_reached(&placed(&rebuilt(&pass, &pass.truth).fused_points(), &Rigid::IDENTITY));
            }
            let f = floor(&frames, &pass, seed);
            let before = measure(&pass, &poses, &pass.map, Some(&live), reference.as_ref());
            let foreign = pass.observations.iter().flat_map(|o| &o.markers).filter(|m| pass.map.get(m.0).is_none()).count();
            println!("{:<22} {seed} before      {} | floor {:.3}/{:.3} worst {:.3}/{:.3} | stored {} lost {} recorded {}, sightings of stickers no longer in the map {foreign}", scene.name, row(&before), f.deg.rms, f.mm.rms, f.deg.worst, f.mm.worst, pass.stored.len(), pass.lost, pass.observations.len());
            for w in weights.split(',') {
                let cfg = PassRefineConfig { baseline_mm: w.parse().ok(), ..Default::default() };
                let t = Instant::now();
                let outcome = refine_pass(&pass.map, &pass.observations, &cfg);
                let took = t.elapsed().as_secs_f32();
                let r: PassRefineReport = outcome.report().clone();
                let (h, l, s) = (r.holdout, r.holdout_long, scene.name.as_str());
                let mut note = format!(
                    "{took:.3} s, {} rounds, outliers {}/{}, joined {}, left-out {:.4} -> {:.4} p95 {:.4} -> {:.4} (old stickers, new weights {:.4} p95 {:.4}), by quarters {:.4} -> {:.4} p95 {:.4} -> {:.4}, sticker shift max {:.2}",
                    r.iterations, r.outliers, r.sightings, r.joined, h.median_before, h.median_after, h.p95_before, h.p95_after, h.median_reweighted, h.p95_reweighted, l.median_before, l.median_after, l.p95_before, l.p95_after, r.max_sticker_shift_mm
                );
                let refused = matches!(&outcome, PassRefineOutcome::Unchanged { reason: UnchangedReason::NothingToImprove, .. });
                let tried = if refused { refine_pass(&pass.map, &pass.observations, &PassRefineConfig { min_holdout_gain: f64::NEG_INFINITY, ..cfg }) } else { outcome };
                let (verdict, after) = match &tried {
                    PassRefineOutcome::Unchanged { reason, .. } => (reason.to_string(), None),
                    PassRefineOutcome::Refined(refined) => {
                        let c = PoseCorrections::new(refined, |i| pass.times.get(&i).map(|t| *t as f64));
                        let (keyframes, applied) = c.apply(pass.tracker.keyframes(), &pass.stored, &pass.stored_times()).expect("a time for every stored frame");
                        let _ = write!(note, ", frames: borrowed {} jumps {} ends {} gaps {} moved {:.2} (max {:.2}), 3-sticker refused {}", applied.borrowed, applied.jumps, applied.ends, applied.long_gaps, applied.median_shift_mm, applied.max_shift_mm, c.disagreeing);
                        let new: Vec<_> = keyframes.iter().map(|k| k.pose).collect();
                        let cloud = (!quick).then(|| scancraft_slam::Tracker::from_keyframes(pass.tracker.config.clone(), keyframes).fused_points());
                        list_worst(&pass, &poses, &new, &frames, worst);
                        list_worst_stickers(&refined.map, &best_fit(&new, &pass.truth), &frames, worst);
                        (if refused { "refused" } else { "refined" }.to_string(), Some(measure(&pass, &new, &refined.map, cloud.as_deref(), reference.as_ref())))
                    }
                };
                match &after {
                    Some(m) => println!("{s:<22} {seed} {w:<6} {verdict} {} | {note}", row(m)),
                    None => println!("{s:<22} {seed} {w:<6} unchanged: {verdict} | {note}"),
                }
                if let Some(f_out) = tsv.as_mut() {
                    use std::io::Write as _;
                    let after = after.as_ref().unwrap_or(&before);
                    writeln!(
                        f_out,
                        "{s}\t{seed}\t{w}\t{}\t{took:.4}\t{:.4}\t{:.4}\t{:.4}\t{:.4}\t{}\t{}\t{:.4}\t{:.4}\t{:.4}\t{:.4}{}{}",
                        if verdict == "refined" { 1 } else { 0 }, h.median_before, h.median_after, h.p95_before, h.p95_after, r.outliers, r.joined,
                        f.deg.rms, f.mm.rms, f.deg.worst, f.mm.worst, cells(&before), cells(after)
                    )
                    .expect("write --tsv");
                }
            }
        }
    }
}
