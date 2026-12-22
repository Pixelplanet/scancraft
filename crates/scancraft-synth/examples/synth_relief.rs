//! Where Reconstruct loses fine relief: the relief and edge features of a scene measured after
//! every stage of the app's path (pass points, Merge, the prepare step, the raw mesh, the smoothed
//! mesh) and for variants of one stage at a time (Merge pitch, prepare off, cell, detail, mesher
//! filters, smoothing).
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_relief -- <data dir> [out dir] [filter[,filter...]] [--variants a,b,...]
//! ```
//!
//! Isolation is by the generator's labels (as `synth_eval --truth-isolation`), the passes are
//! placed at their true poses. Default scenes: `relief_fine,box_edges`.
//!
//! On points (stages `pass`, `merged`, `prepared`) a relief top is measured like the eval measures
//! it on a mesh ([`scancraft_synth::eval`] `relief`): (height + deviation at the top - deviation
//! of the base ring) / height, where a point's deviation is its offset from the true surface
//! along the probe normal (the nearest root of the true distance along that line through the
//! point), the deviation at the top is the median over the points within 0.3 mm of the probe line
//! that face along it, and the base is sampled on the eval's rings (points within 0.5 mm of each
//! ring sample). On meshes the eval itself runs ([`scancraft_synth::eval::evaluate`]).
//!
//! Variants (`--variants`, default all): `app` (the app's path, raw and smoothed), `merge=P`
//! (Merge pitch P mm, then the app's path), `noprep` (the merged points straight into the mesher),
//! `cell=C`, `detail=D`, `refine=N` (`refine_levels`), `relief=K` (`relief_kernel`; 0 = off), `outlier=S` (the mesher's `outlier_sigma`; 0 also skips its layer
//! filter), `norefit`, `normalpasses=N`, `smooth=N` (smoother iterations).
//!
//! Writes `<out dir>/<scene>/relief.json` when an out dir is given.

use std::path::PathBuf;

use glam::{DVec3, Vec3};
use scancraft_core::{Mesh, PointCloud};
use scancraft_mesh::{FeatureSmoother, Mesher, PrepareConfig, SurfaceConfig};
use scancraft_synth::app_pipeline::{self as app, defaults};
use scancraft_synth::eval::{evaluate, truth_roots, truth_samples, Context, TruthSamples};
use scancraft_synth::scene::{Feature, ProbeKind};
use scancraft_synth::sdf::{project_to_surface, v3};
use scancraft_synth::write::{Truth, LABEL_TABLE};
use serde_json::{json, Map, Value};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut positional = Vec::new();
    let mut variants: Option<Vec<String>> = None;
    let mut it = args.iter();
    while let Some(a) = it.next() {
        if a == "--variants" {
            variants = it.next().map(|v| v.split(',').map(str::to_string).collect());
        } else {
            positional.push(a.clone());
        }
    }
    let Some(data) = positional.first().map(PathBuf::from) else {
        eprintln!("usage: synth_relief <data dir> [out dir] [filter[,filter...]] [--variants a,b,...]");
        std::process::exit(2);
    };
    let out = positional.get(1).filter(|s| !s.is_empty()).map(PathBuf::from);
    let filters: Vec<String> = positional.get(2).map_or("relief_fine,box_edges".into(), |s| s.clone()).split(',').map(str::to_string).collect();
    let variants = variants.unwrap_or_else(|| ["app", "merge=0.25", "noprep", "cell=0.5", "cell=0.35", "detail=2", "outlier=0", "norefit", "normalpasses=0", "smooth=0"].iter().map(|s| s.to_string()).collect());
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(&data).expect("read the data dir").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
    scenes.sort();
    for dir in scenes.into_iter().filter(|p| p.file_name().is_some_and(|n| filters.iter().any(|f| n.to_string_lossy() == f.as_str()))) {
        let report = run(&dir, &variants);
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        print_report(&name, &report);
        if let Some(out) = &out {
            let d = out.join(&name);
            std::fs::create_dir_all(&d).expect("create the out dir");
            std::fs::write(d.join("relief.json"), serde_json::to_string_pretty(&report).unwrap()).expect("write relief.json");
        }
    }
}

/// One measured stage: per feature id, its metrics.
fn run(dir: &std::path::Path, variants: &[String]) -> Value {
    let truth = Truth::load(dir).expect("truth.json");
    let passes = app::load_passes(dir, &truth).expect("load the passes");
    let file = truth.reference_mesh.as_ref().map(|m| m.file.clone()).unwrap_or_else(|| scancraft_synth::write::REFERENCE_MESH_FILE.into());
    let reference = scancraft_io::import_scan(dir.join(&file)).expect("reference mesh").to_mesh().expect("reference faces");
    let isolations: Vec<app::Isolation> = passes
        .iter()
        .map(|p| {
            let object: Vec<bool> = p.labels.as_ref().map_or_else(|| vec![true; p.points.len()], |l| l.iter().map(|v| *v != LABEL_TABLE).collect());
            let kept = object.iter().filter(|o| **o).count();
            app::Isolation { object, support: None, kept, fallback: false, seconds: 0.0 }
        })
        .collect();
    let poses: Vec<_> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
    let placed = app::place(&passes, &isolations, &poses, false);
    let markers = app::listed_markers(&placed);
    let pass_points: Vec<Vec<Vec3>> = passes
        .iter()
        .map(|p| {
            let m = app::to_transform(&p.pass_to_part).to_mat4();
            p.points.iter().enumerate().filter(|(k, _)| p.labels.as_ref().is_none_or(|l| l[*k] <= 1)).map(|(_, q)| m.transform_point3(Vec3::from(q.position))).collect()
        })
        .collect();
    let samples = truth_samples(&truth, &reference, 0.5, &pass_points);
    let pass_cloud: Vec<(Vec3, Vec3)> = placed
        .iter()
        .flat_map(|p| {
            let m = p.transform.to_mat4();
            let r = p.transform.rotation;
            p.surfels.iter().map(move |(q, n, _)| (m.transform_point3(*q), (r * *n).normalize_or_zero()))
        })
        .collect();

    let mut stages = Map::new();
    stages.insert("pass".into(), point_relief(&truth, &pass_cloud));
    let merged = PointCloud::from_points(app::merge(&placed).points);
    stages.insert("merged".into(), point_relief(&truth, &oriented(&merged)));
    let prepare = PrepareConfig { suppress_artefacts: true, remove_markers: true, ..Default::default() };
    let (prepared, prep) = scancraft_mesh::prepare_points(&merged, &markers, &prepare);
    stages.insert("prepared".into(), point_relief(&truth, &oriented(&prepared)));
    let mut info = Map::new();
    info.insert("merged_points".into(), json!(merged.len()));
    info.insert("prepared_points".into(), json!(prepared.len()));
    info.insert("dropped_off_surface".into(), json!(prep.dropped_off_surface));
    info.insert("dropped_ghosts".into(), json!(prep.dropped_ghosts));

    let app_config = SurfaceConfig { cell_mm: defaults::MC_CELL_MM, detail: defaults::MESH_SMOOTHNESS, ..Default::default() };
    let smoother = |iterations: usize| FeatureSmoother { iterations, sigma_normal: 1.2 + (0.22 - 1.2) * defaults::SMOOTH_KEEP_EDGES.clamp(0.0, 1.0), ..Default::default() };
    let mesh_stage = |name: &str, cloud: &PointCloud, config: &SurfaceConfig, smooth: Option<usize>, stages: &mut Map<String, Value>, info: &mut Map<String, Value>| {
        let t = std::time::Instant::now();
        let (mut mesh, stats) = Mesher::reconstruct_with_stats(cloud, config);
        let seconds = t.elapsed().as_secs_f64();
        info.insert(format!("{name}: mesher"), json!({ "spacing_mm": stats.point_spacing_mm, "h_mm": stats.support_radius_mm, "removed_outliers": stats.removed_outliers, "seconds": seconds, "triangles": mesh.triangles.len() }));
        if smooth.is_none() {
            stages.insert(format!("{name} raw"), mesh_relief(&truth, &samples, &mesh));
        }
        let iterations = smooth.unwrap_or(defaults::MESH_AUTO_SMOOTH);
        if iterations > 0 && !mesh.triangles.is_empty() {
            smoother(iterations).smooth(&mut mesh);
        }
        stages.insert(name.to_string(), mesh_relief(&truth, &samples, &mesh));
    };
    for v in variants {
        let (key, val) = v.split_once('=').map_or((v.as_str(), None), |(k, x)| (k, x.parse::<f32>().ok()));
        let mut config = app_config.clone();
        match (key, val) {
            ("app", _) => mesh_stage("app", &prepared, &config, None, &mut stages, &mut info),
            ("merge", Some(pitch)) => {
                let config_m = scancraft_align::MergeConfig { pitch_mm: pitch, outliers: Some((12, defaults::MERGE_SIGMA)), ..Default::default() };
                let inputs: Vec<scancraft_align::MergeInput> = placed
                    .iter()
                    .map(|p| {
                        let m = p.transform.to_mat4();
                        scancraft_align::MergeInput { points: p.surfels.iter().map(|(q, n, c)| (m.transform_point3(*q), (p.transform.rotation * *n).normalize_or_zero(), *c)).collect(), weight: 2.0 }
                    })
                    .collect();
                let m = PointCloud::from_points(scancraft_align::merge(&inputs, &config_m).points);
                stages.insert(format!("{v} merged"), point_relief(&truth, &oriented(&m)));
                let (p, _) = scancraft_mesh::prepare_points(&m, &markers, &prepare);
                stages.insert(format!("{v} prepared"), point_relief(&truth, &oriented(&p)));
                mesh_stage(v, &p, &config, None, &mut stages, &mut info);
            }
            ("refine", Some(n)) => {
                config.refine_levels = n as usize;
                mesh_stage(v, &prepared, &config, None, &mut stages, &mut info)
            }
            ("relief", Some(k)) => {
                config.relief_kernel = k;
                mesh_stage(v, &prepared, &config, None, &mut stages, &mut info)
            }
            ("noprep", _) => mesh_stage(v, &merged, &config, None, &mut stages, &mut info),
            ("cell", Some(c)) => {
                config.cell_mm = c;
                mesh_stage(v, &prepared, &config, Some(defaults::MESH_AUTO_SMOOTH), &mut stages, &mut info)
            }
            ("detail", Some(d)) => {
                config.detail = d;
                mesh_stage(v, &prepared, &config, Some(defaults::MESH_AUTO_SMOOTH), &mut stages, &mut info)
            }
            ("outlier", Some(s)) => {
                config.outlier_sigma = s;
                mesh_stage(v, &prepared, &config, None, &mut stages, &mut info)
            }
            ("norefit", _) => {
                config.refit_normals = false;
                mesh_stage(v, &prepared, &config, None, &mut stages, &mut info)
            }
            ("normalpasses", Some(n)) => {
                config.normal_passes = n as usize;
                mesh_stage(v, &prepared, &config, None, &mut stages, &mut info)
            }
            ("smooth", Some(n)) => mesh_stage(v, &prepared, &config, Some(n as usize), &mut stages, &mut info),
            _ => eprintln!("unknown variant {v}"),
        }
    }
    json!({ "scene": truth.scene, "info": info, "stages": stages })
}

fn oriented(c: &PointCloud) -> Vec<(Vec3, Vec3)> {
    c.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero())).collect()
}

/// The eval's relief and edge metrics of a mesh, per feature id.
fn mesh_relief(truth: &Truth, samples: &TruthSamples, mesh: &Mesh) -> Value {
    let e = evaluate("mesh", mesh, &Context { truth, samples, strays: None, solid: false, outer: None });
    let mut out = Map::new();
    for f in &e.features {
        let mut m = Map::new();
        for k in ["height_kept", "height_kept_worst", "tops_missing", "edge_dist_median_mm", "rounding_radius_median_mm", "edge_bead_max_mm", "top_relief_std_mm", "diameter_mid_mm", "width_mid_mm", "open", "pilot_mm", "depth_kept"] {
            if let Some(v) = f.metrics.get(k) {
                m.insert(k.into(), v.clone());
            }
        }
        m.insert("probes".into(), json!(format!("{}/{}", f.probes_passed, f.probes)));
        out.insert(f.id.clone(), Value::Object(m));
    }
    out.insert("_probes".into(), json!(format!("{}/{}", e.probes_passed, e.probes)));
    out.insert("_rms".into(), json!(format!("{:.4}", e.global.out_to_truth.rms_mm)));
    Value::Object(out)
}

/// Points near `at` along `n`: their offsets from the true surface (see the module docs).
struct PointIndex<'a> {
    pts: &'a [(Vec3, Vec3)],
    cells: std::collections::HashMap<(i32, i32, i32), Vec<u32>>,
}

const CELL: f32 = 1.0;

impl<'a> PointIndex<'a> {
    fn new(pts: &'a [(Vec3, Vec3)]) -> Self {
        let mut cells: std::collections::HashMap<(i32, i32, i32), Vec<u32>> = Default::default();
        for (i, (p, _)) in pts.iter().enumerate() {
            let k = (*p / CELL).floor().as_ivec3();
            cells.entry((k.x, k.y, k.z)).or_default().push(i as u32);
        }
        PointIndex { pts, cells }
    }

    /// Median deviation from the truth (along `n`) of the points within `lateral` of the line
    /// through `at` along `n`, within ±1.5 mm of `at`, facing along `n`.
    fn dev(&self, truth: &Truth, at: DVec3, n: DVec3, lateral: f64) -> Option<f64> {
        let c = at.as_vec3();
        let r = 1.6f32;
        let lo = ((c - Vec3::splat(r)) / CELL).floor().as_ivec3();
        let hi = ((c + Vec3::splat(r)) / CELL).floor().as_ivec3();
        let mut devs = Vec::new();
        for z in lo.z..=hi.z {
            for y in lo.y..=hi.y {
                for x in lo.x..=hi.x {
                    for &i in self.cells.get(&(x, y, z)).map_or(&[][..], |v| v.as_slice()) {
                        let (p, pn) = self.pts[i as usize];
                        let d = p.as_dvec3() - at;
                        let along = d.dot(n);
                        if along.abs() > 1.5 || (d - n * along).length() > lateral || pn.as_dvec3().dot(n) < 0.5 {
                            continue;
                        }
                        // The true surface along n through the point: the nearest root.
                        if let Some(t) = truth_roots(truth, p.as_dvec3(), n, -1.0, 1.0).into_iter().min_by(|a, b| a.abs().total_cmp(&b.abs())) {
                            devs.push(-t);
                        }
                    }
                }
            }
        }
        median(devs)
    }
}

fn median(mut v: Vec<f64>) -> Option<f64> {
    if v.is_empty() {
        return None;
    }
    v.sort_by(f64::total_cmp);
    Some(v[v.len() / 2])
}

fn frame(n: DVec3) -> (DVec3, DVec3) {
    let a = if n.x.abs() < 0.8 { DVec3::X } else { DVec3::Y };
    let e1 = n.cross(a).normalize();
    (e1, n.cross(e1))
}

/// The relief features measured on points, per feature id (see the module docs).
fn point_relief(truth: &Truth, pts: &[(Vec3, Vec3)]) -> Value {
    let index = PointIndex::new(pts);
    let mut out = Map::new();
    for f in truth.features.iter().filter(|f| f.kind == "real_relief" || f.kind == "curvature_band") {
        if let Some(v) = relief_on_points(truth, &index, f) {
            out.insert(f.id.clone(), v);
        }
    }
    out.insert("_points".into(), json!(pts.len()));
    Value::Object(out)
}

fn relief_on_points(truth: &Truth, index: &PointIndex, f: &Feature) -> Option<Value> {
    let p = &f.params;
    let h = match (p.get("height_mm").and_then(Value::as_f64), p.get("depth_mm").and_then(Value::as_f64)) {
        (Some(h), _) => h,
        (None, Some(d)) => -d,
        _ => return None,
    };
    let half_width = p.get("width_mm").or_else(|| p.get("diameter_mm")).and_then(Value::as_f64).map_or(0.4, |w| 0.5 * w);
    let (r0, r1) = (half_width + 1.6, half_width + 2.9);
    let fs = |q: DVec3| truth.part.sdf(q);
    let normal_of = |probe: &scancraft_synth::scene::Probe| match &probe.check {
        ProbeKind::Height { normal, .. } => Some(v3(*normal).normalize()),
        _ => None,
    };
    let mut kept = Vec::new();
    let mut missing = 0;
    if p.get("peak_valley").and_then(Value::as_bool) == Some(true) {
        let peaks: Vec<_> = f.probes.iter().filter(|q| q.note.contains("peak")).collect();
        let valleys: Vec<_> = f.probes.iter().filter(|q| q.note.contains("valley")).collect();
        for (pk, va) in peaks.iter().zip(&valleys) {
            let (Some(na), Some(nb)) = (normal_of(pk), normal_of(va)) else { continue };
            match (index.dev(truth, v3(pk.point), na, 0.3), index.dev(truth, v3(va.point), nb, 0.3)) {
                (Some(a), Some(b)) => kept.push((h + a - b) / h),
                _ => missing += 1,
            }
        }
    } else {
        for probe in &f.probes {
            let note = probe.note.to_lowercase();
            let is_top = ["top", "peak", "floor", "crest", "ridge"].iter().any(|w| note.contains(w)) && !note.contains("beside");
            let Some(n) = normal_of(probe).filter(|_| is_top) else { continue };
            let at = v3(probe.point);
            let Some(d_top) = index.dev(truth, at, n, 0.3) else {
                missing += 1;
                continue;
            };
            let (e1, e2) = frame(n);
            let mut base = Vec::new();
            for ri in 0..6 {
                let r = r0 + (r1 - r0) * ri as f64 / 5.0;
                for k in 0..16 {
                    let a = std::f64::consts::TAU * k as f64 / 16.0;
                    let q = project_to_surface(fs, at - n * h + (e1 * a.cos() + e2 * a.sin()) * r);
                    let level = (q - at).dot(n) + h;
                    if fs(q).abs() < 1e-4 && level.abs() < 0.03 && truth.part.normal(q).dot(n) > 0.95 {
                        if let Some(d) = index.dev(truth, q, truth.part.normal(q), 0.5) {
                            base.push(d);
                        }
                    }
                }
            }
            kept.push((h + d_top - median(base).unwrap_or(0.0)) / h);
        }
    }
    Some(json!({ "height_kept": median(kept.clone()), "height_kept_worst": kept.iter().copied().reduce(f64::min), "tops_missing": missing }))
}

fn print_report(name: &str, report: &Value) {
    println!("\n== {name}");
    if let Some(info) = report.get("info").and_then(Value::as_object) {
        for (k, v) in info {
            println!("  {k}: {v}");
        }
    }
    let Some(stages) = report.get("stages").and_then(Value::as_object) else { return };
    let mut ids: Vec<String> = Vec::new();
    for s in stages.values() {
        for k in s.as_object().into_iter().flat_map(|o| o.keys()) {
            if !ids.contains(k) {
                ids.push(k.clone());
            }
        }
    }
    println!("  {:22} {}", "stage", ids.iter().map(|i| format!("{i:>22}")).collect::<String>());
    for (stage, s) in stages {
        let cell = |id: &str| -> String {
            let Some(f) = s.get(id) else { return "-".into() };
            if let Some(t) = f.as_str() {
                return t.to_string();
            }
            if !f.is_object() {
                return f.to_string();
            }
            let g = |k: &str| f.get(k).and_then(Value::as_f64);
            if let Some(k) = g("height_kept") {
                let w = g("height_kept_worst").unwrap_or(f64::NAN);
                let miss = f.get("tops_missing").and_then(Value::as_u64).unwrap_or(0);
                return format!("{:.0}% (w{:.0}){}", 100.0 * k, 100.0 * w, if miss > 0 { format!(" m{miss}") } else { String::new() });
            }
            if let Some(sd) = g("top_relief_std_mm") {
                return format!("sd{sd:.4} {}", f.get("probes").and_then(Value::as_str).unwrap_or("-"));
            }
            match (g("edge_dist_median_mm"), g("rounding_radius_median_mm"), g("edge_bead_max_mm")) {
                (Some(d), r, b) => format!("{d:.3} r{} b{}", r.map_or("-".into(), |r| format!("{r:.2}")), b.map_or("-".into(), |b| format!("{b:.2}"))),
                _ => f.get("probes").and_then(Value::as_str).unwrap_or("-").to_string(),
            }
        };
        println!("  {:22} {}", stage, ids.iter().map(|i| format!("{:>22}", cell(i))).collect::<String>());
    }
}
