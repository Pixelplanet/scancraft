//! Auto Align of every further pass of the multi-pass scenes against pass 1 (the app's
//! `align_robust` on the isolated object points, as `synth_eval` runs it) and the error against
//! the truth, without meshing: fast enough to iterate on alignment.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_align -- <data dir> [filter] [--candidates] [--detail] [--truth] [--truth-isolation]
//! ```
//!
//! Per pass: rotation error (deg), RMS translation error over the pass's points (mm), the
//! verdict, whether the result is flagged ambiguous, the seconds. `--candidates` lists every
//! candidate with its own error against the truth and its score; `--detail` adds the contact, the
//! wall measures and the fine-match factors of each.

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
    let truth_iso = args.iter().any(|a| a == "--truth-isolation");
    let truth_q = args.iter().any(|a| a == "--truth");
    let detail = args.iter().any(|a| a == "--detail");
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
        let isolations: Vec<app::Isolation> = passes
            .iter()
            .map(|p| match (&p.labels, truth_iso) {
                (Some(l), true) => {
                    // The labels choose the points (what Plane Cut and Isolate Object leave when they work).
                    let object: Vec<bool> = l.iter().map(|v| *v != scancraft_synth::write::LABEL_TABLE).collect();
                    let kept = object.iter().filter(|o| **o).count();
                    let support = app::isolate(&p.points).support;
                    app::Isolation { object, support, kept, fallback: false, seconds: 0.0 }
                }
                _ => app::isolate(&p.points),
            })
            .collect();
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
                    {
                        // found = S ∘ truth: the symmetry that turns the true placement into the found one.
                        let sym = scancraft_align::compose(&r.transform(), &poses[i].inverse());
                        let (axis, angle) = sym.rotation.to_axis_angle();
                        // A point on the axis: solve (I - R) p = t in the plane perpendicular to the axis.
                        let pivot = (glam::Mat3::from_quat(sym.rotation) - glam::Mat3::IDENTITY).inverse();
                        let _ = pivot;
                        println!("      symmetry found = S . truth: {:.1} deg about ({:.2} {:.2} {:.2}), translation ({:.1} {:.1} {:.1})", angle.to_degrees(), axis.x, axis.y, axis.z, sym.translation.x, sym.translation.y, sym.translation.z);
                    }
                    println!("{name:30} {:>4} {rot:>9.3} {trans:>9.3} {:>9} {amb:>10} {:>5.1}", passes[i].id, r.verdict().label(), t.elapsed().as_secs_f32());
                    if truth_q {
                        let (src, tgt) = app::align_clouds(&moving, &placed[0]);
                        let t = scancraft_align::global::refine_fine(&src, &tgt, poses[i], 1.0);
                        let (rr, rt) = err(&t.transform);
                        let (fs, ft) = scancraft_align::cloud::downsample_to(&src.points, 1.0, 60_000);
                        let ts = scancraft_align::cloud::downsample(&tgt.points, ft);
                        let idx = scancraft_align::cloud::Index::new(ts.iter().map(|p| p.0).collect());
                        let fine = |tr: &scancraft_core::Transform| scancraft_align::quality::fine_match(&fs, &ts, &idx, tr, 1.5);
                        println!("      fine: found {:?}\n            truth-refined {:?}", fine(&r.transform()), fine(&t.transform));
                        println!("      truth refined: err {rr:.3} deg {rt:.3} mm, score {:.3}, {:?}", t.quality.score(), t.quality);
                    }
                    if list || detail {
                        for c in r.candidates.iter().chain(&r.alternatives) {
                            let (cr, ct) = err(&c.alignment.transform);
                            println!("      voxel {:>5.2} rev {:5} score {:.3} {:>9} err {cr:7.3} deg {ct:8.3} mm  conflict {:.3}/{:.3} {:?} ov {:.3} rmse {:.3}", c.voxel_mm, c.reversed, c.score(), c.verdict().label(), c.fine.conflict, c.reverse_fine.conflict, c.symmetry, c.alignment.quality.overlap, c.alignment.quality.rmse_mm);
                            if detail {
                                let q = &c.alignment.quality;
                                let shell = q.shell.map_or("no shell".to_string(), |w| format!("shell pairs {} frac {:.3} offset {:.2} iqr {:.2} pierce {:.3} wall {}", w.pairs, w.fraction, w.offset_mm, w.iqr_mm, w.piercing, q.wall().is_some()));
                                println!("          contact {:.3} q-score {:.3} fine x{:.3}/{:.3} grazing x{:.3}/{:.3} (conflict {:.3}/{:.3}) score {:.3} score-grazing {:.3} | {shell}", q.contact(), q.score(), c.fine.factor(), c.reverse_fine.factor(), c.fine_grazing.factor(), c.reverse_fine_grazing.factor(), c.fine_grazing.conflict, c.reverse_fine_grazing.conflict, c.score(), c.score_grazing());
                            }
                        }
                    }
                }
                Err(e) => println!("{name:30} {:>4} failed: {e}", passes[i].id),
            }
        }
    }
    println!("\n{checked} passes checked, {flips} more than 5 deg off, {ambiguous} flagged ambiguous");
}

fn ambiguity_label(r: &scancraft_align::RobustAlignment) -> String {
    match &r.ambiguity {
        None => "no".into(),
        Some(a) => format!("yes {:.2}", a.ratio),
    }
}
