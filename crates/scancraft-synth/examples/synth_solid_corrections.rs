//! The correction Make Solid's offset equalisation fits per scan (`SolidReport::scan_corrections`)
//! against the truth, one line per corrected scan.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_solid_corrections -- <data dir> [filter[,filter...]] [--truth-isolation] [--fault-free] [--no-tilt] [--no-bias] [--no-offsets] [--no-offset-checks] [--anchor N] [--json]
//! ```
//!
//! Isolation and fault options are `synth_eval`'s. Passes are placed at their true poses (as the
//! eval does with `--no-align`) and Make Solid runs with the app's settings (`app::make_solid`);
//! `--no-tilt` switches the tilt off (`SolidConfig::equalise_tilt`: offsets only), `--no-bias` the
//! depth bias (`SolidConfig::equalise_bias`: rigid motion only), `--no-offsets` the whole
//! equalisation, `--no-offset-checks` the pair check and the lever-arm limit
//! (`SolidConfig::offset_checks`: the corrections as fitted, as the first tilt build), `--anchor N` sets `SolidConfig::anchor_scan`. Per scene it also prints the
//! solid's topology and defects, the limited or skipped corrections and every pair's agreement
//! (`SolidReport::scan_pairs`). The truth columns: RMS distance of each pass's points to the
//! true part, before and after the correction (the whole pass, not only the overlap), and the
//! mean signed distance over the overlap-free half (points more than 20 mm from the other pass).

use std::path::PathBuf;

use glam::{DVec3, Vec3};
use scancraft_mesh::{build_solid, SolidConfig, SolidPoint};
use scancraft_synth::app_pipeline as app;
use scancraft_synth::write::{LABEL_STRAY, LABEL_TABLE};
use scancraft_synth::Truth;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let has = |f: &str| args.iter().any(|a| a == f);
    let value = |f: &str| args.iter().position(|a| a == f).and_then(|i| args.get(i + 1)).cloned();
    let positional: Vec<&String> = args.iter().enumerate().filter(|(i, a)| !a.starts_with("--") && (*i == 0 || !matches!(args[*i - 1].as_str(), "--anchor"))).map(|(_, a)| a).collect();
    let Some(data) = positional.first() else {
        eprintln!("usage: synth_solid_corrections <data dir> [filter[,filter...]] [--truth-isolation] [--fault-free] [--no-tilt] [--no-bias] [--no-offsets] [--no-offset-checks] [--anchor N] [--json]");
        std::process::exit(2);
    };
    let filters: Vec<&str> = positional.get(1).map(|s| s.split(',').collect()).unwrap_or_else(|| vec![""]);
    let (truth_isolation, fault_free) = (has("--truth-isolation") || has("--fault-free"), has("--fault-free"));
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(data).expect("read the data dir").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
    scenes.sort();
    let cfg = SolidConfig { cell_mm: app::defaults::SOLID_CELL_MM, detect: Some(Default::default()), equalise_tilt: !has("--no-tilt"), equalise_bias: !has("--no-bias"), equalise_offsets: !has("--no-offsets"), offset_checks: !has("--no-offset-checks"), anchor_scan: value("--anchor").and_then(|v| v.parse().ok()), ..Default::default() };
    for dir in scenes.iter().filter(|p| p.file_name().is_some_and(|n| filters.iter().any(|f| n.to_string_lossy().contains(f)))) {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let Ok(truth) = Truth::load(dir) else { continue };
        if truth.passes.len() < 2 {
            continue;
        }
        let passes = if fault_free {
            let mut scene = scancraft_synth::scenes::build(&truth.scene, &Default::default()).expect("scene in the catalogue");
            for p in &mut scene.passes {
                p.depth_bias_mm = 0.0;
                p.offset_mm = [0.0; 3];
                p.pose_error = scancraft_synth::sdf::Rigid::IDENTITY;
            }
            app::scan_in_memory(&scene)
        } else {
            app::load_passes(dir, &truth).expect("passes")
        };
        // Isolation as synth_eval does it.
        let isolations: Vec<app::Isolation> = passes
            .iter()
            .map(|p| match (&p.labels, truth_isolation) {
                (Some(l), true) => {
                    let object: Vec<bool> = l.iter().map(|v| *v != LABEL_TABLE && !(has("--drop-strays") && *v == LABEL_STRAY)).collect();
                    let kept = object.iter().filter(|o| **o).count();
                    app::Isolation { object, support: app::isolate(&p.points).support, kept, fallback: false, seconds: 0.0 }
                }
                _ => app::isolate(&p.points),
            })
            .collect();
        let poses: Vec<_> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
        let placed = app::place(&passes, &isolations, &poses, false);
        let mut points = Vec::new();
        let mut markers = Vec::new();
        for p in &placed {
            markers.extend(app::placed_markers(p));
            let m = p.transform.to_mat4();
            points.extend(
                p.surfels
                    .iter()
                    .map(|(q, n, _)| (m.transform_point3(*q), (p.transform.rotation * *n).normalize_or_zero()))
                    .filter(|(q, n)| q.is_finite() && n.is_finite() && n.length() > 1e-3)
                    .map(|(position, normal)| SolidPoint { position, normal, scan: p.scan }),
            );
        }
        let t = std::time::Instant::now();
        let solid = build_solid(&points, &markers, &cfg);
        println!("== {name}  ({} points, {:.1} s, {} listed markers)", points.len(), t.elapsed().as_secs_f64(), markers.len());
        for (i, spec) in truth.passes.iter().enumerate() {
            let e = &spec.spec.pose_error;
            let rot = glam::Quat::from_xyzw(e.rotation[0] as f32, e.rotation[1] as f32, e.rotation[2] as f32, e.rotation[3] as f32);
            let (ax, an) = rot.to_axis_angle();
            println!("   scan {} {:12} declared: depth bias {:.3} mm, offset {:?} mm, pose error {:.3} deg about ({:.2} {:.2} {:.2}) + {:?} mm", i + 1, spec.name, spec.spec.depth_bias_mm, spec.spec.offset_mm, an.to_degrees(), ax.x, ax.y, ax.z, e.translation);
        }
        let r = &solid.report;
        let t = &r.topology;
        println!(
            "   solid: watertight {}, {} component(s), genus {}, defects (self-intersections, folded edges) {:?} -> {:?}, wall median {:.3} mm",
            t.watertight,
            t.components.len(),
            t.genus_total(),
            r.defects_before,
            r.defects_after,
            r.wall_median_mm
        );
        for (s, why) in &r.scan_skips {
            println!("   scan {s} limited / left alone: {why}");
        }
        for p in &r.scan_pairs {
            println!(
                "   pair {}-{}: {} samples, mean {:+.3} mm, RMS {:.3} mm, worst cell {:.3} mm  ->  {} samples, mean {:+.3} mm, RMS {:.3} mm, worst cell {:.3} mm",
                p.a, p.b, p.samples_before, p.mean_before_mm, p.rms_before_mm, p.worst_cell_before_mm, p.samples_after, p.mean_after_mm, p.rms_after_mm, p.worst_cell_after_mm
            );
        }
        if solid.report.scan_corrections.is_empty() {
            println!("   no correction applied");
        }
        for c in &solid.report.scan_corrections {
            let (deg, ax) = c.rotation_deg();
            let sh = c.shift_at_pivot();
            let other: Vec<Vec3> = points.iter().filter(|p| p.scan != c.scan).map(|p| p.position).collect();
            let mine: Vec<&SolidPoint> = points.iter().filter(|p| p.scan == c.scan).collect();
            let far = |p: &SolidPoint| other.iter().step_by((other.len() / 4000).max(1)).all(|q| q.distance(p.position) > 20.0);
            let sdf = |p: Vec3| truth.part.sdf(DVec3::from(p.as_dvec3()));
            let step = (mine.len() / 20_000).max(1);
            let (mut b2, mut a2, mut n) = (0.0f64, 0.0f64, 0usize);
            let (mut fb, mut fa, mut fnn) = (0.0f64, 0.0f64, 0usize);
            for p in mine.iter().step_by(step) {
                let (q, _) = c.apply(p.position, p.normal);
                let (b, a) = (sdf(p.position), sdf(q));
                b2 += b * b;
                a2 += a * a;
                n += 1;
                // Points of the pass's own half, away from the overlap.
                if far(p) {
                    fb += b;
                    fa += a;
                    fnn += 1;
                }
            }
            let f = |x: f64, k: usize| if k > 0 { x / k as f64 } else { f64::NAN };
            println!(
                "   scan {}: {:.3} deg about ({:+.2} {:+.2} {:+.2}), shift at pivot ({:+.3} {:+.3} {:+.3}) mm, bias {:+.3} mm, mean shift {:+.3} mm; {} samples, {} directions, offsets RMS {:.3} -> {:.3} mm; pass RMS to truth {:.3} -> {:.3} mm; mean signed distance away from the overlap {:+.3} -> {:+.3} mm ({} pts)",
                c.scan, deg, ax.x, ax.y, ax.z, sh.x, sh.y, sh.z, c.bias_mm, c.mean_shift_mm, c.samples, c.observed, c.rms_before_mm, c.rms_after_mm, (b2 / n.max(1) as f64).sqrt(), (a2 / n.max(1) as f64).sqrt(), f(fb, fnn), f(fa, fnn), fnn
            );
        }
        if has("--json") {
            println!("{}", solid.report.to_json());
        }
    }
}
