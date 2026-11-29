//! Check Overlap (`scancraft_align::overlap`) on the multi-pass scenes against the truth.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_overlap -- <data dir> [filter] [--all]
//! ```
//!
//! Passes are placed at their true poses (the table and clutter are dropped by the labels unless
//! `--all`). The scene's true error of each pass is the signed distance of its points to the
//! true part (`truth.part.sdf`, positive outside); the offset the check should find between two
//! passes is the difference of those over the points that have a neighbour in the other pass.
//! Per pair: measured median, expected median, the facing groups (median, shift, tilt) and the
//! scene's declared fault; then the proposed correction with the RMS distance of each pass's part
//! points to the true surface before and after it (the whole pass, not only the overlap).

use std::path::PathBuf;

use glam::DVec3;
use scancraft_align::overlap::{check_overlap, point_offsets, propose_correction, OverlapConfig, OverlapPass};
use scancraft_align::Oriented;
use scancraft_synth::app_pipeline as app;
use scancraft_synth::write::{LABEL_STRAY, LABEL_TABLE};
use scancraft_synth::Truth;

fn median(v: &mut [f64]) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let positional: Vec<&String> = args.iter().filter(|a| !a.starts_with("--")).collect();
    let Some(data) = positional.first() else {
        eprintln!("usage: synth_overlap <data dir> [filter] [--all]");
        std::process::exit(2);
    };
    let filter = positional.get(1).map(|s| s.as_str()).unwrap_or("");
    let keep_all = args.iter().any(|a| a == "--all");
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(data).expect("read the data dir").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
    scenes.sort();
    let config = OverlapConfig::default();
    for dir in scenes.iter().filter(|p| p.file_name().is_some_and(|n| n.to_string_lossy().contains(filter))) {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let Ok(truth) = Truth::load(dir) else { continue };
        if truth.passes.len() < 2 {
            continue;
        }
        let Ok(passes) = app::load_passes(dir, &truth) else { continue };
        let poses: Vec<_> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
        // Points kept per pass (own frame) and the true error of each.
        let kept: Vec<Vec<usize>> = passes
            .iter()
            .map(|p| (0..p.points.len()).filter(|&k| keep_all || p.labels.as_ref().is_none_or(|l| l[k] != LABEL_TABLE && l[k] != LABEL_STRAY)).collect())
            .collect();
        let points: Vec<Vec<Oriented>> = passes.iter().zip(&kept).map(|(p, k)| k.iter().map(|&i| (glam::Vec3::from(p.points[i].position), glam::Vec3::from(p.points[i].normal))).collect()).collect();
        let sdf: Vec<Vec<f64>> = points.iter().zip(&poses).map(|(pts, t)| pts.iter().map(|(p, _)| truth.part.sdf(t.transform_point3(*p).as_dvec3())).collect()).collect();
        let inputs: Vec<OverlapPass> = points.iter().zip(&poses).enumerate().map(|(i, (p, t))| OverlapPass { points: p, pose: *t, fixed: i == 0 }).collect();
        let offsets = point_offsets(&inputs, &config);
        let report = check_overlap(&inputs, &config);
        println!("== {name}");
        for (i, spec) in truth.passes.iter().enumerate() {
            let e = &spec.spec.pose_error;
            let rot = glam::Quat::from_xyzw(e.rotation[0] as f32, e.rotation[1] as f32, e.rotation[2] as f32, e.rotation[3] as f32);
            println!("   pass {i} {:12} declared: depth bias {:.3} mm, offset {:?} mm, pose error {:.3} deg + {:?} mm", spec.name, spec.spec.depth_bias_mm, spec.spec.offset_mm, rot.to_axis_angle().1.to_degrees(), e.translation);
        }
        for pair in &report.pairs {
            // Expected: the true error of `pass` minus that of `against`, over the points that
            // have a neighbour in the other pass.
            let near = |k: usize| -> Vec<f64> { sdf[k].iter().zip(&offsets[k]).filter(|(_, o)| o.is_some()).map(|(s, _)| *s).collect() };
            let (mut a, mut b) = (near(pair.against), near(pair.pass));
            let expected = median(&mut b) - median(&mut a);
            println!("   pass {} over {}: measured median {:+.3} mm, expected {:+.3} mm (error {:+.3}); {} samples", pair.pass, pair.against, pair.median_mm, expected, pair.median_mm as f64 - expected, pair.samples);
            for g in pair.groups.iter().take(4) {
                println!("      face n=({:+.2} {:+.2} {:+.2}) {:>6} samples: median {:+.3}, shift {:+.3}, tilt {:.3} deg ± {:.3}", g.normal.x, g.normal.y, g.normal.z, g.samples, g.median_mm, g.shift_mm, g.tilt_deg, g.tilt_sigma_deg);
            }
        }
        let proposal = propose_correction(&inputs, &config);
        for c in &proposal.corrections {
            let rms = |pose: &scancraft_core::Transform| -> f64 {
                let pts = &points[c.pass];
                let labelled = &sdf[c.pass];
                let m = pose.to_mat4();
                let step = (pts.len() / 20_000).max(1);
                let d: Vec<f64> = pts.iter().zip(labelled).step_by(step).map(|((p, _), _)| truth.part.sdf(DVec3::from(m.transform_point3(*p).as_dvec3()))).collect();
                (d.iter().map(|x| x * x).sum::<f64>() / d.len().max(1) as f64).sqrt()
            };
            println!(
                "   correction pass {}: {:?}, delta ({:+.3} {:+.3} {:+.3}) mm, {:.3} deg; offsets RMS {:.3} -> {:.3} mm (shift only {:.3}); pass RMS distance to the true surface {:.3} -> {:.3} mm",
                c.pass, c.kind, c.delta.translation.x, c.delta.translation.y, c.delta.translation.z, c.rotation_deg, proposal.before_rms_mm, proposal.expected_rms_mm, proposal.shift_rms_mm, rms(&c.from), rms(&c.pose)
            );
        }
        if report.pairs.is_empty() {
            println!("   (no same-facing overlap)");
        }
    }
}
