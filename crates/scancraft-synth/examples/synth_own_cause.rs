//! Which step of Merge, Reconstruct and Make Solid drops true surface points of a scene, and what
//! the meshes look like with one step switched off.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_own_cause -- <data dir> [scene filter] [--no-solid] [--no-reconstruct-variants] [--steps-only] [step ...]
//! ```
//!
//! First the points each step drops: how many, how many of them lie within three standard
//! deviations (the patch std of the cloud the step works on) of the true surface, and the mean
//! signed distance of those. Then the outer-surface numbers of both meshes as they are and with
//! each step left out in turn (all of them, or the named ones; "a+b" leaves out both). The steps are
//! those of `scancraft_mesh::solid::trace` and Merge's outlier filter.

use std::collections::HashSet;
use std::path::{Path, PathBuf};

use glam::{DVec3, Vec3};
use rayon::prelude::*;
use scancraft_align::{merge, MergeConfig, MergeInput};
use scancraft_mesh::solid::trace;
use scancraft_synth::app_pipeline::{self as app, PassData};
use scancraft_synth::eval::MeshEval;
use scancraft_synth::realism::{patch_spread, smooth_around};
use scancraft_synth::run::{run_scene_dir, RunOptions, SceneResult};
use scancraft_synth::sdf::v3;
use scancraft_synth::write::Truth;

const RECONSTRUCT_STEPS: [&str; 8] = ["merge: outliers", "prepare: off surface", "prepare: ghost layers", "field: strays", "field: dense layers", "field: support radius", "field: outliers", "field: stacked layers"];
const SOLID_STEPS: [&str; 9] = ["solid: isolated", "solid: off surface", "solid: behind strays", "solid: scan offsets", "solid: rough layers", "solid: ghost layers", "solid: scatter limit", "solid: projection", "solid: hole detection"];

type Cloud = Vec<(Vec3, Vec3)>;

fn sigma(truth: &Truth, c: &Cloud) -> f64 {
    let (p, n): (Vec<DVec3>, Vec<DVec3>) = c.iter().map(|(p, n)| (p.as_dvec3(), n.as_dvec3())).unzip();
    patch_spread(&p, &n, 1000, |k| truth.stickers.iter().all(|s| p[k].distance(v3(s.sticker.center)) > s.sticker.site_radius() + 1.0) && smooth_around(&truth.part, p[k], 3.0)).std_mm
}

/// One line about what a step dropped (stickers left out: they are not the true surface).
fn dropped(truth: &Truth, step: &str, before: &Cloud, after: &Cloud) {
    let key = |p: &Vec3| p.to_array().map(f32::to_bits);
    if before.len() == after.len() {
        let moved: Vec<f64> = before.par_iter().zip(after).filter(|(a, b)| a.0 != b.0).map(|(a, b)| f64::from((b.0 - a.0).dot(a.1))).collect();
        if !moved.is_empty() {
            println!("  {step:24} moves {} points by {:+.4} mm along their normals", moved.len(), moved.iter().sum::<f64>() / moved.len() as f64);
        } else {
            println!("  {step:24} drops nothing");
        }
        return;
    }
    let s = sigma(truth, before);
    let kept: HashSet<[u32; 3]> = after.iter().map(|(p, _)| key(p)).collect();
    let on_sticker = |p: DVec3| truth.stickers.iter().any(|s| p.distance(v3(s.sticker.center)) < s.sticker.site_radius() + 1.0);
    let sdf = |c: &Cloud, all: bool| -> Vec<f64> {
        c.par_iter().filter(|(p, _)| (all || !kept.contains(&key(p))) && !on_sticker(p.as_dvec3())).map(|(p, _)| truth.part.sdf(p.as_dvec3())).collect()
    };
    let gone = sdf(before, false);
    let near: Vec<f64> = gone.iter().copied().filter(|d| d.abs() <= 3.0 * s).collect();
    let mean = |v: &[f64]| if v.is_empty() { 0.0 } else { v.iter().sum::<f64>() / v.len() as f64 };
    let (a, b) = (sdf(before, true), sdf(after, true));
    println!(
        "  {step:24} drops {:6} of {} ({:.2} %); off stickers {} within 3 sigma ({:.2} mm), mean {:+.3} mm; cloud mean {:+.4} -> {:+.4} mm",
        before.len() - after.len(),
        before.len(),
        100.0 * (before.len() - after.len()) as f64 / before.len().max(1) as f64,
        near.len(),
        3.0 * s,
        mean(&near),
        mean(&a),
        mean(&b)
    );
}

fn show(name: &str, m: &MeshEval) {
    let o = &m.outer;
    println!(
        "  {name:44} {:6} p50 {:+.4} |p50| {:.4} p95 {:.4} | no mesh {:.3} % lost {:.3} % inner {:.3} % | invented {:.0} mm2 holes {:.0} mm2 | tight {} comp {} genus {} loops {} | failed {}",
        &m.mesh[..5],
        o.outer_p50_mm,
        o.outer_abs_p50_mm,
        o.outer_abs_p95_mm,
        100.0 * o.outer_no_mesh_share,
        100.0 * o.lost_share,
        100.0 * o.inner_layer_share,
        o.invented_near_data_mm2,
        o.open_hole_area_mm2,
        m.topology.watertight,
        m.topology.components,
        m.topology.genus,
        m.topology.boundary_loops,
        m.features.iter().filter(|f| !f.fails.is_empty()).map(|f| f.id.as_str()).collect::<Vec<_>>().join(",")
    );
}

fn merge_steps(truth: &Truth, passes: &[PassData]) {
    let settings = app::app_settings(passes);
    let inputs: Vec<MergeInput> = passes
        .iter()
        .map(|p| {
            let t = app::to_transform(&p.pass_to_part);
            let m = t.to_mat4();
            let points = p
                .points
                .iter()
                .enumerate()
                .filter(|(k, _)| p.labels.as_ref().is_none_or(|l| l[*k] <= 1))
                .map(|(_, q)| (m.transform_point3(Vec3::from(q.position)), t.rotation * Vec3::from(q.normal), q.confidence.max(1.0) as u32))
                .collect();
            MergeInput { points, weight: p.capture.as_ref().map_or(2.0, |c| app::default_weight(c.light)) }
        })
        .collect();
    let run = |min_support, outliers| -> Cloud {
        let c = MergeConfig { pitch_mm: settings.merge_pitch_mm, min_support, outliers, ..Default::default() };
        merge(&inputs, &c).points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).collect()
    };
    let base = MergeConfig::default();
    let fused = run(0, None);
    let supported = run(base.min_support, None);
    println!("  merge: fused            {} points into {}", inputs.iter().map(|i| i.points.len()).sum::<usize>(), fused.len());
    dropped(truth, "merge: isolated", &fused, &supported);
    dropped(truth, "merge: outliers", &supported, &run(base.min_support, base.outliers));
}

fn run(dir: &Path, solid: bool, skip: &str) -> (SceneResult, Vec<trace::Step>) {
    let options = RunOptions { align_check: false, solid, whole_scene: false, truth_isolation: true, keep_merge_outliers: skip.contains("merge: outliers"), ..Default::default() };
    let skip: Vec<&str> = skip.split('+').collect();
    let (r, steps) = trace::run(&skip, || run_scene_dir(dir, &options).expect("run"));
    (r.0, steps)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let flag = |f: &str| args.iter().any(|a| a == f);
    let free: Vec<&String> = args.iter().filter(|a| !a.starts_with("--") && !a.contains(':')).collect();
    let steps: Vec<&String> = args.iter().filter(|a| a.contains(": ")).collect();
    let data = PathBuf::from(free.first().expect("usage: synth_own_cause <data dir> [scene filter] [step ...]"));
    let filter = free.get(1).map_or("own_", |s| s.as_str());
    let mut names: Vec<String> = std::fs::read_dir(&data).expect("data dir").flatten().map(|e| e.file_name().to_string_lossy().to_string()).filter(|n| filter.split(',').any(|f| n.contains(f)) && data.join(n).join("truth.json").exists()).collect();
    names.sort();
    for name in names {
        let dir = data.join(&name);
        let truth = Truth::load(&dir).expect("truth");
        println!("{name}");
        let with_solid = !flag("--no-solid");
        let (base, left) = run(&dir, with_solid, "");
        merge_steps(&truth, &app::load_passes(&dir, &truth).expect("passes"));
        for w in left.windows(2) {
            let stage = |s: &str| s.split(':').next().unwrap_or("").to_string();
            if stage(&w[0].0) == stage(&w[1].0) && !w[1].0.ends_with("input") {
                dropped(&truth, &w[1].0, &w[0].1, &w[1].1);
            }
        }
        for key in ["marker_outcomes", "scan_corrections", "wall_median_mm", "wall_measurements", "scan_noise"] {
            println!("  reconstruct {key}: {}", base.reconstruct_detail.get(key).unwrap_or(&serde_json::Value::Null));
            println!("  solid {key}: {}", base.solid_detail.get(key).unwrap_or(&serde_json::Value::Null));
        }
        for m in &base.evals {
            show("as it is", m);
        }
        if flag("--steps-only") {
            continue;
        }
        let variants: Vec<String> = if steps.is_empty() {
            RECONSTRUCT_STEPS.iter().filter(|_| !flag("--no-reconstruct-variants")).chain(SOLID_STEPS.iter().filter(|_| with_solid)).map(|s| s.to_string()).collect()
        } else {
            steps.iter().map(|s| s.to_string()).collect()
        };
        for v in variants {
            let solid = v.contains("solid: ");
            let (res, _) = run(&dir, solid, &v);
            show(&format!("without {v}"), res.eval(if solid { "solid" } else { "reconstruct" }).expect("a mesh"));
        }
    }
}
