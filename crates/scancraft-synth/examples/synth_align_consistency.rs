//! Align All on the synthetic multi-pass scenes and on the align crate's rim pair, with what the
//! direction check decided per pair.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_align_consistency -- <data dir> <out dir> [filter[,filter...]]
//! ```
//!
//! For every scene with two or more passes: the passes as the app imports them (marker lists and
//! the import isolation), then `scancraft_align::align_all` with the first pass as the reference
//! (`GraphConfig::default()`, the app's Align All). Per pair it reports the state, the verdict,
//! how consistency was decided (`Consistency`: both unseeded directions, the seeded reverse ICP,
//! or unconfirmed), the unseeded agreement and the seeded reverse check; per pass whether it was
//! placed and its pose against the true one (rotation, and the largest displacement over the
//! pass's object points).
//!
//! After the scenes, the align crate's synthetic rim pair (`scancraft_align::synthetic`: the
//! outside of a shell cover near its rim against the whole inside plus that band) is measured the
//! same way: the unseeded reverse search is lost there, so only the seeded reverse ICP can
//! confirm the pose (the scene of `graph::tests::a_rim_only_overlap_is_placed_when_only_one_
//! unseeded_search_finds_the_pose`). A scanned catalogue scene cannot be made to fail the unseeded
//! reverse search deterministically without turning ambiguous (see
//! `docs/reports/2026-12-03-eval-coverage.md`), so this pair and the real Revo scans
//! (`tests/real_data_trim.rs`) carry that coverage; the catalogue scenes carry the refusal control
//! and the unconfirmed limit.
//!
//! Scene tags say what the result must be (checked here and written to `results.json`):
//!
//! - `align_place`: every pass placed, each pose within 0.5 deg / 0.5 mm of the truth, and no
//!   pass flagged ambiguous;
//! - `align_refuse`: the reference is placed and every other pass is either not placed or at
//!   least 2 deg / 3 mm from the truth — a wrong pose must never be presented as a placement;
//! - `align_unconfirmed`: the non-reference passes are not placed (numbers only; pins the limit).
//!
//! Output: `<out>/results.json`, `<out>/results.txt`.

use std::path::PathBuf;

use glam::{Quat, Vec3};
use scancraft_align::{align_all, compose, displacement_on, rigid, rotation_angle, synthetic, Consistency, EdgeState, GraphConfig, Oriented, PassCloud};
use scancraft_core::Transform;
use scancraft_synth::app_pipeline::{self, PassData, Placed};
use scancraft_synth::write::Truth;
use serde_json::{json, Value};

/// A placement must be this close to the truth (`align_place`, the built-in rim pair).
const PLACE_DEG: f64 = 0.5;
const PLACE_MM: f64 = 0.5;
/// How far from the truth a placement must be before `align_refuse` calls it refused.
const WRONG_DEG: f64 = 2.0;
const WRONG_MM: f64 = 3.0;

fn consistency_label(c: Consistency) -> &'static str {
    match c {
        Consistency::NotChecked => "not checked",
        Consistency::BothDirections => "both directions",
        Consistency::ReverseIcp => "reverse ICP",
        Consistency::Unconfirmed => "unconfirmed",
    }
}

fn state_label(s: &EdgeState) -> String {
    match s {
        EdgeState::Tree => "tree".into(),
        EdgeState::Kept => "kept".into(),
        EdgeState::Unreached => "unreached".into(),
        EdgeState::Rejected(r) => format!("rejected ({r:?})"),
    }
}

fn round(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// The pass clouds [`align_all`] aligns: the placed pass's object surfels in its own frame (the
/// app's `alignment::align_all_passes` input).
fn cloud(placed: &Placed) -> PassCloud {
    PassCloud { points: placed.surfels.iter().map(|s| (s.0, s.1)).collect::<Vec<Oriented>>(), views: Vec::new(), support: placed.support }
}

/// The pose error of `found` against `truth` (`project <- pass`) over the pass's points.
fn pose_error(found: &Transform, truth: &Transform, points: &[Vec3]) -> (f64, f64) {
    (rotation_angle(found.rotation, truth.rotation).to_degrees() as f64, displacement_on(found, truth, points) as f64)
}

struct Report {
    json: Value,
    text: String,
    /// `Some((ok, why))` when the entry's tag says what must happen.
    verdict: Option<(bool, String)>,
}

/// One catalogue scene: Align All over its passes, and the pose of every pass against the truth.
fn run_scene(name: &str, truth: &Truth, passes: &[PassData]) -> Report {
    let isolations: Vec<app_pipeline::Isolation> = passes.iter().map(|p| app_pipeline::isolate(&p.points)).collect();
    let poses: Vec<Transform> = passes.iter().map(|p| app_pipeline::to_transform(&p.pass_to_part)).collect();
    let placed = app_pipeline::place(passes, &isolations, &poses, false);
    let clouds: Vec<PassCloud> = placed.iter().map(cloud).collect();
    let t0 = std::time::Instant::now();
    let result = align_all(&clouds, 0, &GraphConfig::default());
    let seconds = t0.elapsed().as_secs_f64();
    let names: Vec<String> = passes.iter().map(|p| p.name.clone()).collect();

    let mut edges = Vec::new();
    let mut text = format!("{name}: {} passes, Align All in {seconds:.1} s\n", passes.len());
    for e in &result.edges {
        let agreement = e.agreement.map(|a| (a.rotation_deg, a.offset_mm));
        let reverse = e.reverse_check.map(|a| (a.rotation_deg, a.offset_mm));
        let ambiguity = e.ambiguity.map(|a| (a.ratio, a.agreement.rotation_deg, a.agreement.offset_mm));
        text.push_str(&format!(
            "    {} -> {}: {}, {:?}, consistency {}, agreement {}, reverse check {}, ambiguity {}\n",
            names[e.from],
            names[e.to],
            state_label(&e.state),
            e.verdict,
            consistency_label(e.consistency),
            agreement.map_or("-".into(), |a| format!("{:.3} deg / {:.3} mm", a.0, a.1)),
            reverse.map_or("-".into(), |a| format!("{:.3} deg / {:.3} mm", a.0, a.1)),
            ambiguity.map_or("-".into(), |a| format!("{:.3} ({:.1} deg / {:.1} mm away)", a.0, a.1, a.2)),
        ));
        edges.push(json!({
            "from": e.from, "to": e.to, "from_name": names[e.from], "to_name": names[e.to],
            "state": state_label(&e.state), "accepted": e.accepted(), "verdict": format!("{:?}", e.verdict),
            "consistency": consistency_label(e.consistency), "consistent": e.consistent,
            "agreement_deg": agreement.map(|a| round(a.0 as f64)), "agreement_mm": agreement.map(|a| round(a.1 as f64)),
            "reverse_check_deg": reverse.map(|a| round(a.0 as f64)), "reverse_check_mm": reverse.map(|a| round(a.1 as f64)),
            "ambiguity_ratio": ambiguity.map(|a| round(a.0 as f64)),
            "ambiguity_deg": ambiguity.map(|a| round(a.1 as f64)),
            "ambiguity_mm": ambiguity.map(|a| round(a.2 as f64)),
            "score": round(e.score as f64),
        }));
    }
    let mut out_passes = Vec::new();
    for k in 0..passes.len() {
        let found = result.poses[k];
        let points: Vec<Vec3> = placed[k].surfels.iter().map(|s| s.0).collect();
        let (rot, mm) = found.map_or((None, None), |t| {
            let (r, d) = pose_error(&t, &poses[k], &points);
            (Some(round(r)), Some(round(d)))
        });
        text.push_str(&format!(
            "    pass {} ({}): {} rotation error {} deg, displacement {} mm{}\n",
            k + 1,
            names[k],
            if found.is_some() { "placed" } else { "NOT PLACED" },
            rot.map_or("-".into(), |v| format!("{v:.3}")),
            mm.map_or("-".into(), |v| format!("{v:.3}")),
            if result.is_ambiguous(k) { ", flagged ambiguous" } else { "" },
        ));
        out_passes.push(json!({
            "pass": k + 1, "name": names[k], "placed": found.is_some(),
            "rotation_error_deg": rot, "displacement_mm": mm, "ambiguous": result.is_ambiguous(k),
        }));
    }
    let unconnected: Vec<&str> = result.unconnected.iter().map(|&k| names[k].as_str()).collect();
    text.push_str(&format!("    placed: {} of {}{}\n", passes.len() - unconnected.len(), passes.len(), if unconnected.is_empty() { String::new() } else { format!(" (not placed: {})", unconnected.join(", ")) }));

    // What the scene's tag says must happen.
    let mut why = Vec::new();
    if truth.tags.iter().any(|t| t == "align_place") {
        for (k, p) in out_passes.iter().enumerate() {
            if p["placed"] != json!(true) {
                why.push(format!("pass {} ({}) not placed", k + 1, names[k]));
                continue;
            }
            let (r, d) = (p["rotation_error_deg"].as_f64().unwrap_or(f64::INFINITY), p["displacement_mm"].as_f64().unwrap_or(f64::INFINITY));
            if r > PLACE_DEG || d > PLACE_MM {
                why.push(format!("pass {} ({}) placed {r:.3} deg / {d:.3} mm from the truth", k + 1, names[k]));
            }
            if p["ambiguous"] == json!(true) {
                why.push(format!("pass {} ({}) is flagged ambiguous", k + 1, names[k]));
            }
        }
    } else if truth.tags.iter().any(|t| t == "align_refuse") {
        if result.poses.first().is_none() {
            why.push("the reference is not placed".to_string());
        }
        for (k, p) in out_passes.iter().enumerate().skip(1) {
            if p["placed"] != json!(true) {
                continue;
            }
            let (r, d) = (p["rotation_error_deg"].as_f64().unwrap_or(0.0), p["displacement_mm"].as_f64().unwrap_or(0.0));
            if r < WRONG_DEG && d < WRONG_MM {
                why.push(format!("pass {} ({}) was placed {r:.3} deg / {d:.3} mm off the truth and not refused", k + 1, names[k]));
            }
        }
    } else if truth.tags.iter().any(|t| t == "align_unconfirmed") {
        for (k, p) in out_passes.iter().enumerate().skip(1) {
            if p["placed"] == json!(true) {
                why.push(format!("pass {} ({}) is placed; the scene pins the unconfirmed case", k + 1, names[k]));
            }
        }
    }
    let tagged = truth.tags.iter().any(|t| t == "align_place" || t == "align_refuse" || t == "align_unconfirmed");
    let verdict = tagged.then(|| (why.is_empty(), why.join("; ")));
    if let Some((ok, why)) = &verdict {
        text.push_str(&format!("    verdict: {}\n", if *ok { "ok".to_string() } else { format!("FAILED: {why}") }));
    }
    Report {
        json: json!({
            "scene": name, "passes": out_passes, "edges": edges, "seconds": round(seconds),
            "verdict": verdict.as_ref().map(|(ok, why)| json!({"ok": ok, "why": (!why.is_empty()).then(|| why.clone())})),
        }),
        text,
        verdict,
    }
}

/// The align crate's synthetic rim pair: the unseeded reverse search is lost, so the seeded
/// reverse ICP has to confirm the pose. Reported like a scene, with its exact truth.
fn run_builtin_rim_pair() -> Report {
    let (outer, inner) = synthetic::shell_cover(1.0, 3.0);
    let band: Vec<Oriented> = outer.iter().copied().filter(|(p, _)| p.z < 20.0).collect();
    let a_pose = Transform::default();
    let a = synthetic::pass(&band, &a_pose, &synthetic::ring(Vec3::ZERO, 0.7, 0.0, 5.6, 8, 340.0), 0.08, 1.0, 10);
    let b_pose = rigid(Quat::from_rotation_x(std::f32::consts::PI) * Quat::from_rotation_z(0.7), Vec3::new(40.0, -25.0, 60.0));
    let inside_band: Vec<Oriented> = inner.iter().copied().chain(band.iter().copied()).collect();
    let c = b_pose.transform_point3(Vec3::ZERO);
    let mut views = synthetic::ring(c, 1.0, 0.2, 5.8, 8, 340.0);
    views.extend(synthetic::ring(c, 0.15, 0.0, 5.6, 8, 340.0));
    let b = synthetic::pass(&inside_band, &b_pose, &views, 0.08, 1.0, 11);
    let truth_b = compose(&a_pose, &b_pose.inverse()); // a <- b
    let clouds = vec![a, b.clone()];
    let t0 = std::time::Instant::now();
    let result = align_all(&clouds, 0, &GraphConfig::default());
    let seconds = t0.elapsed().as_secs_f64();
    let edge = result.edge(0, 1);
    let found = result.poses[1];
    let points: Vec<Vec3> = b.points.iter().map(|p| p.0).collect();
    let (rot, mm) = found.map_or((None, None), |t| {
        let (r, d) = pose_error(&t, &truth_b, &points);
        (Some(round(r)), Some(round(d)))
    });
    let mut text = String::from("shell_rim_pair (align crate synthetic; the unit test's rim-only scene): outside band vs inside + band\n");
    text.push_str(&format!(
        "    outside -> inside: {}, consistency {}, agreement {}, reverse check {}\n",
        edge.map_or("not measured".into(), |e| state_label(&e.state)),
        edge.map_or_else(|| "-".to_string(), |e| consistency_label(e.consistency).to_string()),
        edge.and_then(|e| e.agreement).map_or("-".into(), |a| format!("{:.3} deg / {:.3} mm", a.rotation_deg, a.offset_mm)),
        edge.and_then(|e| e.reverse_check).map_or("-".into(), |a| format!("{:.3} deg / {:.3} mm", a.rotation_deg, a.offset_mm)),
    ));
    text.push_str(&format!(
        "    pass 2 (inside): {} rotation error {} deg, displacement {} mm{}\n",
        if found.is_some() { "placed" } else { "NOT PLACED" },
        rot.map_or("-".into(), |v| format!("{v:.3}")),
        mm.map_or("-".into(), |v| format!("{v:.3}")),
        if result.is_ambiguous(1) { ", flagged ambiguous" } else { "" },
    ));
    let mut why = Vec::new();
    if !edge.is_some_and(|e| e.consistency == Consistency::ReverseIcp) {
        why.push(format!("the edge is not confirmed by the seeded reverse ICP: {}", edge.map_or_else(|| "-".to_string(), |e| consistency_label(e.consistency).to_string())));
    }
    if found.is_none() {
        why.push("the inside pass is not placed".into());
    }
    if let (Some(r), Some(d)) = (rot, mm) {
        if r > PLACE_DEG || d > PLACE_MM {
            why.push(format!("placed {r:.3} deg / {d:.3} mm from the truth"));
        }
    }
    if result.is_ambiguous(1) {
        why.push("flagged ambiguous".into());
    }
    text.push_str(&format!("    verdict: {}\n", if why.is_empty() { "ok".to_string() } else { format!("FAILED: {}", why.join("; ")) }));
    let passes = json!([
        {"pass": 1, "name": "outside", "placed": result.poses[0].is_some(), "rotation_error_deg": 0.0, "displacement_mm": 0.0, "ambiguous": false},
        {"pass": 2, "name": "inside", "placed": found.is_some(), "rotation_error_deg": rot, "displacement_mm": mm, "ambiguous": result.is_ambiguous(1)},
    ]);
    let edges = json!([{
        "from": 0, "to": 1, "from_name": "outside", "to_name": "inside",
        "state": edge.map_or("not measured".into(), |e| state_label(&e.state)),
        "accepted": edge.is_some_and(|e| e.accepted()),
        "verdict": edge.map_or_else(|| "-".to_string(), |e| format!("{:?}", e.verdict)),
        "consistency": edge.map_or_else(|| "-".to_string(), |e| consistency_label(e.consistency).to_string()),
        "consistent": edge.is_some_and(|e| e.consistent),
        "agreement_deg": edge.and_then(|e| e.agreement).map(|a| round(a.rotation_deg as f64)),
        "agreement_mm": edge.and_then(|e| e.agreement).map(|a| round(a.offset_mm as f64)),
        "reverse_check_deg": edge.and_then(|e| e.reverse_check).map(|a| round(a.rotation_deg as f64)),
        "reverse_check_mm": edge.and_then(|e| e.reverse_check).map(|a| round(a.offset_mm as f64)),
        "ambiguity_ratio": edge.and_then(|e| e.ambiguity).map(|a| round(a.ratio as f64)),
    }]);
    Report {
        json: json!({
            "scene": "shell_rim_pair", "builtin": true, "passes": passes, "edges": edges, "seconds": round(seconds),
            "verdict": {"ok": why.is_empty(), "why": (!why.is_empty()).then(|| why.join("; "))},
        }),
        text,
        verdict: Some((why.is_empty(), why.join("; "))),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let positional: Vec<&String> = args.iter().filter(|a| !a.starts_with("--")).collect();
    let (Some(data), Some(out)) = (positional.first(), positional.get(1)) else {
        eprintln!("usage: synth_align_consistency <data dir> <out dir> [filter[,filter...]]");
        std::process::exit(2);
    };
    let filters: Vec<&str> = positional.get(2).map(|s| s.as_str()).unwrap_or("").split(',').filter(|f| !f.is_empty()).collect();
    let (data, out) = (PathBuf::from(data), PathBuf::from(out));
    std::fs::create_dir_all(&out).expect("create the out dir");
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(&data).expect("read the data dir").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
    scenes.sort();
    let scenes: Vec<PathBuf> = scenes.into_iter().filter(|p| p.file_name().is_some_and(|n| scancraft_synth::scenes::matches_filter(&n.to_string_lossy(), &filters))).collect();

    let mut rows: Vec<Value> = Vec::new();
    let mut text = String::from("Align All on the synthetic scenes (the app's import and isolation, first pass as the reference)\n\n");
    let (mut ok, mut all, mut failed) = (0, 0, 0);
    let mut account = |report: &Report| {
        text.push_str(&report.text);
        if let Some((good, _)) = &report.verdict {
            all += 1;
            if *good {
                ok += 1;
            } else {
                failed += 1;
            }
        }
        rows.push(report.json.clone());
    };
    for dir in &scenes {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let truth = match Truth::load(dir) {
            Ok(t) => t,
            Err(e) => {
                eprintln!("{name}: {e}");
                continue;
            }
        };
        let passes = match app_pipeline::load_passes(dir, &truth) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("{name}: {e}");
                continue;
            }
        };
        if passes.len() < 2 {
            continue;
        }
        println!("{name}: done");
        account(&run_scene(&name, &truth, &passes));
    }
    println!("shell_rim_pair: done");
    account(&run_builtin_rim_pair());
    text.push_str(&format!("\nVerdict (tagged scenes): {ok} of {all} pass, {failed} failed\n"));
    std::fs::write(out.join("results.json"), serde_json::to_string_pretty(&rows).unwrap()).unwrap();
    std::fs::write(out.join("results.txt"), &text).unwrap();
    print!("{text}");
    println!("wrote {}", out.join("results.txt").display());
    if failed > 0 {
        std::process::exit(1);
    }
}
