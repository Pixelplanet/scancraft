//! Diagnostic dump of every `align_robust` candidate of the multi-pass synthetic scenes: the
//! quality terms, the shell (wall) statistics, the fine match and the pose error against the
//! truth, so that the ranking of two-face and symmetric alignments can be analysed.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example align_probe -- <data dir> <out dir> [filter]
//! ```
//!
//! Writes `<out>/results.json` and prints one line per candidate. This is a diagnostic for
//! `docs/reports/2026-12-03-align-two-face.md`; it does not judge anything.

use std::path::PathBuf;

use glam::Vec3;
use scancraft_core::Transform;
use scancraft_synth::app_pipeline as app;
use scancraft_synth::write::Truth;
use serde_json::json;

fn round(x: f32) -> f32 {
    if x.is_finite() {
        (x * 1000.0).round() / 1000.0
    } else {
        x
    }
}

fn scene_dirs(data: &PathBuf, filter: &str) -> Vec<PathBuf> {
    let filters: Vec<&str> = filter.split(',').filter(|f| !f.is_empty()).collect();
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(data)
        .expect("read the data dir")
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.join("truth.json").is_file())
        .collect();
    scenes.sort();
    scenes
        .into_iter()
        .filter(|p| {
            p.file_name()
                .is_some_and(|n| scancraft_synth::scenes::matches_filter(&n.to_string_lossy(), &filters))
        })
        .collect()
}

fn pose_error(found: &Transform, truth: &Transform, points: &[scancraft_core::Point3D]) -> (f64, f64) {
    let step = (points.len() / 5000).max(1);
    let probe: Vec<Vec3> = points.iter().step_by(step).map(|p| Vec3::from(p.position)).collect();
    (
        scancraft_align::rotation_angle(found.rotation, truth.rotation).to_degrees() as f64,
        scancraft_align::rms_displacement_on(found, truth, &probe) as f64,
    )
}

fn env_f32(key: &str, default: f32) -> f32 {
    std::env::var(key).ok().and_then(|v| v.parse().ok()).unwrap_or(default)
}

fn env_usize(key: &str, default: usize) -> usize {
    std::env::var(key).ok().and_then(|v| v.parse().ok()).unwrap_or(default)
}

fn outline_config() -> scancraft_align::outline::OutlineConfig {
    let d = scancraft_align::outline::OutlineConfig::default();
    scancraft_align::outline::OutlineConfig {
        cell_mm: env_f32("OUT_CELL", d.cell_mm),
        close_mm: env_f32("OUT_CLOSE", d.close_mm),
        margin_mm: env_f32("OUT_MARGIN", d.margin_mm),
        min_comparable: env_usize("OUT_CMP", d.min_comparable),
        min_opening_mm2: env_f32("OUT_OPMIN", d.min_opening_mm2),
        min_fill: env_f32("OUT_FILL", d.min_fill),
        min_dim_cells: env_usize("OUT_DIM", d.min_dim_cells),
        match_mm: env_f32("OUT_MATCH", d.match_mm),
        area_ratio: env_f32("OUT_RATIO", d.area_ratio),
        disagree_mm2: env_f32("OUT_DIS", d.disagree_mm2),
        max_cells: env_usize("OUT_CELLS", d.max_cells),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let positional: Vec<&String> = args.iter().filter(|a| !a.starts_with("--")).collect();
    let (Some(data), Some(out)) = (positional.first(), positional.get(1)) else {
        eprintln!("usage: align_probe <data dir> <out dir> [filter]");
        std::process::exit(2);
    };
    let filter = positional.get(2).map(|s| s.as_str()).unwrap_or("");
    let (data, out) = (PathBuf::from(data), PathBuf::from(out));
    std::fs::create_dir_all(&out).expect("create out dir");

    let mut rows = Vec::new();
    for dir in scene_dirs(&data, filter) {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let Ok(truth) = Truth::load(&dir) else { continue };
        let Ok(passes) = app::load_passes(&dir, &truth) else { continue };
        if passes.len() < 2 {
            continue;
        }
        let isolations: Vec<app::Isolation> = passes
            .iter()
            .map(|p| {
                let cut = app::plane_cut(&p.points, 0.5);
                app::isolate_after_cut(&p.points, &cut).0
            })
            .collect();
        let poses: Vec<Transform> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
        let placed = app::place(&passes, &isolations, &poses, false);
        for i in 1..passes.len() {
            let mut moving = placed[i].clone();
            moving.transform = Transform::default();
            let Ok(robust) = app::auto_align_full(&moving, &placed[0]) else { continue };
            let (src, tgt) = app::align_clouds(&moving, &placed[0]);
            let two_sided = robust.candidates.iter().chain(robust.alternatives.iter()).any(|c| {
                c.alignment.quality.wall().is_some_and(|w| w.fraction >= 0.3)
            });
            let default = robust.transform();
            let de = pose_error(&default, &poses[i], &passes[i].points);
            println!(
                "\n{name} pass {}: default {:.2}° {:.2}mm, {} candidates / {} alternatives, ambiguous {}",
                passes[i].id,
                de.0,
                de.1,
                robust.candidates.len(),
                robust.alternatives.len(),
                robust.ambiguity.map(|a| round(a.ratio)).map(|r| r.to_string()).unwrap_or("-".into()),
            );
            let mut cands = Vec::new();
            for (kind, list) in [("candidate", &robust.candidates), ("alternative", &robust.alternatives)] {
                for c in list {
                    let tr = c.alignment.transform;
                    let err = pose_error(&tr, &poses[i], &passes[i].points);
                    let q = &c.alignment.quality;
                    let wall = q.shell.map(|s| {
                        json!({
                            "pairs": s.pairs, "fraction": round(s.fraction), "offset_mm": round(s.offset_mm),
                            "iqr_mm": round(s.iqr_mm), "piercing": round(s.piercing), "is_wall": s.is_wall(),
                        })
                    });
                    let fine = json!({
                        "pairs": c.fine.pairs, "conflict": round(c.fine.conflict), "noise_mm": round(c.fine.noise_mm),
                        "tol_mm": round(c.fine.tolerance_mm), "factor": round(c.fine.factor()),
                        "r_pairs": c.reverse_fine.pairs, "r_conflict": round(c.reverse_fine.conflict),
                        "g_conflict": round(c.fine_grazing.conflict), "factor_g": round(c.fine_grazing.factor()),
                        "rg_conflict": round(c.reverse_fine_grazing.conflict),
                        "agrees_in_detail": c.agrees_in_detail(),
                    });
                    let ot0 = std::time::Instant::now();
                    let outline = scancraft_align::outline::outline_match(
                        &src.points,
                        &tgt.points,
                        &tr,
                        &outline_config(),
                    );
                    let outline_ms = ot0.elapsed().as_secs_f32() * 1000.0;
                    println!(
                        "  {kind:11} {:.3} out {:.2} rot {:.2}° t {:.2}mm | q {:.3} ov {:.2} rmse {:.2} vis {:.2} slide {:.0} | shell {} fine {}",
                        c.score(),
                        q.overlap,
                        err.0,
                        err.1,
                        q.score(),
                        q.overlap,
                        q.rmse_mm,
                        q.visibility_conflict,
                        q.slide_mm,
                        wall.as_ref().map(|w| format!("{}p {:.2}f off{:.2} iqr{:.2} pier{:.3} wall{}", w["pairs"], w["fraction"], w["offset_mm"], w["iqr_mm"], w["piercing"], w["is_wall"])).unwrap_or("-".into()),
                        format!("{}p cf{:.3} n{:.3} tol{:.3} f{:.2} | rev {}p cf{:.3} | g cf{:.3} f{:.2}", c.fine.pairs, c.fine.conflict, c.fine.noise_mm, c.fine.tolerance_mm, c.fine.factor(), c.reverse_fine.pairs, c.reverse_fine.conflict, c.fine_grazing.conflict, c.fine_grazing.factor()),
                    );
                    println!(
                        "      outline {:?} cmp {} openings {}/{} matched {} unmatched {} {:.2}mm2 ({outline_ms:.0} ms)",
                        outline.verdict, outline.comparable, outline.target_openings, outline.source_openings, outline.matched, outline.unmatched, outline.unmatched_mm2
                    );
                    cands.push(json!({
                        "kind": kind,
                        "score": round(c.score()),
                        "verdict": q.verdict().label(),
                        "overlap": round(q.overlap),
                        "rmse_mm": round(q.rmse_mm),
                        "visibility_conflict": round(q.visibility_conflict),
                        "slide_mm": round(q.slide_mm),
                        "shell": wall,
                        "fine": fine,
                        "outline": {
                            "verdict": format!("{:?}", outline.verdict),
                            "comparable": outline.comparable,
                            "target_openings": outline.target_openings,
                            "source_openings": outline.source_openings,
                            "matched": outline.matched,
                            "unmatched": outline.unmatched,
                            "unmatched_mm2": round(outline.unmatched_mm2),
                        },
                        "reversed": c.reversed,
                        "symmetry": c.symmetry.map(|s| format!("{s:?}")),
                        "rotation_deg": round(err.0 as f32),
                        "translation_mm": round(err.1 as f32),
                    }));
                }
            }
            rows.push(json!({
                "scene": name,
                "pass": passes[i].id,
                "two_sided": two_sided,
                "default_rotation_deg": round(de.0 as f32),
                "default_translation_mm": round(de.1 as f32),
                "ambiguous": robust.ambiguity.map(|a| round(a.ratio)),
                "consistent": robust.consistent,
                "candidates": cands,
            }));
        }
    }
    std::fs::write(out.join("results.json"), serde_json::to_string_pretty(&rows).unwrap()).expect("write results.json");
    println!("\nwrote {}", out.join("results.json").display());
}
