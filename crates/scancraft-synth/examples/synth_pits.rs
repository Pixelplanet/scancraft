//! Counts pits and rim fringe of a synthetic scene's Reconstruct mesh.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_pits -- <data dir> [scene filter] [--solid] [--whole-scene]
//! ```
//!
//! A **pit** is a connected group of mesh triangles whose middle lies inside the true part
//! (signed distance below zero) by more than a threshold, over an area of at least 0.5 mm²; its
//! depth is the deepest point. The tables give the count at several depth thresholds, because what
//! counts as a pit and what as noise is a matter of the depth. **Fringe** is mesh whose middle has
//! no merged point within 0.5 mm, at open rims (within 3 mm of a boundary loop) and in total.
//!
//! This is a measuring tool; it is not part of the app.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use glam::DVec3;
use scancraft_core::Mesh;
use scancraft_mesh::{FeatureSmoother, Mesher, SurfaceConfig};
use scancraft_synth::loops::{boundary_loops, PointHash};
use scancraft_synth::run::{run_scene_dir, RunOptions};
use scancraft_synth::write::Truth;

/// A mesher configuration for `--raw` runs: a variant of the app's defaults.
#[derive(Clone)]
struct Variant {
    detail: f32,
    cell_mm: f32,
    smooth_steps: usize,
    config: SurfaceConfig,
    skips: Vec<String>,
}

impl Variant {
    fn app() -> Self {
        Variant { detail: 3.0, cell_mm: 0.7, smooth_steps: 4, config: SurfaceConfig { cell_mm: 0.7, detail: 3.0, ..Default::default() }, skips: Vec::new() }
    }
}

fn raw_mesh(cloud: &scancraft_core::PointCloud, v: &Variant) -> (Mesh, scancraft_mesh::SurfaceStats) {
    let mut config = v.config.clone();
    config.cell_mm = v.cell_mm;
    config.detail = v.detail;
    let (mut mesh, stats) = Mesher::reconstruct_with_stats(cloud, &config);
    if !mesh.triangles.is_empty() && v.smooth_steps > 0 {
        let smoother = FeatureSmoother { iterations: v.smooth_steps, sigma_normal: 1.2 + (0.22 - 1.2) * 0.7, ..Default::default() };
        smoother.smooth(&mut mesh);
    }
    (mesh, stats)
}

const MIN_PIT_AREA_MM2: f64 = 0.5;
const DEPTHS_MM: [f64; 5] = [0.15, 0.25, 0.4, 0.6, 1.0];
const FRINGE_MM: f32 = 0.5;
const RIM_BAND_MM: f32 = 3.0;

struct Pit {
    area_mm2: f64,
    depth_mm: f64,
    centre: [f32; 3],
}

fn tri_area(mesh: &Mesh, t: usize) -> f64 {
    let [a, b, c] = mesh.triangles[t].indices.map(|i| DVec3::from_array(mesh.vertices[i as usize].position.map(f64::from)));
    0.5 * (b - a).cross(c - a).length()
}

fn tri_centre(mesh: &Mesh, t: usize) -> DVec3 {
    let [a, b, c] = mesh.triangles[t].indices.map(|i| DVec3::from_array(mesh.vertices[i as usize].position.map(f64::from)));
    (a + b + c) / 3.0
}

fn pits(mesh: &Mesh, truth: &Truth, depth: f64) -> Vec<Pit> {
    let n = mesh.triangles.len();
    let sd: Vec<f64> = (0..n).map(|t| truth.part.sdf(tri_centre(mesh, t))).collect();
    let inside: Vec<bool> = sd.iter().map(|d| *d < -depth).collect();
    // Union by shared edges.
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    let mut edge: HashMap<(u32, u32), usize> = HashMap::new();
    for t in 0..n {
        if !inside[t] {
            continue;
        }
        let [a, b, c] = mesh.triangles[t].indices;
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let k = if u < v { (u, v) } else { (v, u) };
            if let Some(&o) = edge.get(&k) {
                let (ru, ro) = (find(&mut parent, t), find(&mut parent, o));
                if ru != ro {
                    parent[ru] = ro;
                }
            } else {
                edge.insert(k, t);
            }
        }
    }
    let mut groups: HashMap<usize, Pit> = HashMap::new();
    for t in 0..n {
        if !inside[t] {
            continue;
        }
        let r = find(&mut parent, t);
        let a = tri_area(mesh, t);
        let d = -sd[t];
        let c = tri_centre(mesh, t);
        let e = groups.entry(r).or_insert(Pit { area_mm2: 0.0, depth_mm: 0.0, centre: [0.0; 3] });
        if a > e.area_mm2 {
            e.centre = [c.x as f32, c.y as f32, c.z as f32];
        }
        e.area_mm2 += a;
        e.depth_mm = e.depth_mm.max(d);
    }
    let mut v: Vec<Pit> = groups.into_values().filter(|p| p.area_mm2 >= MIN_PIT_AREA_MM2).collect();
    v.sort_by(|a, b| b.area_mm2.total_cmp(&a.area_mm2));
    v
}

/// Mesh area (mm²) whose middle has no merged point within [`FRINGE_MM`], and the part of it
/// within [`RIM_BAND_MM`] of an open rim.
fn fringe(mesh: &Mesh, merged: &[glam::Vec3], loops: &[Vec<glam::Vec3>]) -> (f64, f64) {
    let near = PointHash::new(merged, FRINGE_MM);
    let rim: Vec<glam::Vec3> = loops.iter().flatten().copied().collect();
    let near_rim = PointHash::new(&rim, RIM_BAND_MM);
    let (mut total, mut at_rim) = (0.0f64, 0.0f64);
    for t in 0..mesh.triangles.len() {
        let c = tri_centre(mesh, t);
        if near.count_within(c.as_vec3()) >= 1 {
            continue;
        }
        let a = tri_area(mesh, t);
        total += a;
        if !rim.is_empty() && near_rim.count_within(c.as_vec3()) >= 1 {
            at_rim += a;
        }
    }
    (total, at_rim)
}

fn measure(dir: &Path, options: &RunOptions, variant: Option<&Variant>) -> Result<(), String> {
    let truth = Truth::load(dir).map_err(|e| e.to_string())?;
    let (res, _truth, outputs) = run_scene_dir(dir, options)?;
    let Some(o) = outputs else { return Err("no output".into()) };
    let raw;
    let mesh = match variant {
        Some(v) => {
            let skips: Vec<&str> = v.skips.iter().map(String::as_str).collect();
            let ((mesh, stats), _) = scancraft_mesh::solid::trace::run(&skips, || raw_mesh(&o.prepared, v));
            raw = mesh;
            println!(
                "{}: detail {:.2} cell {:.2} | spacing {:.3} mm, support {:.3} mm, layer noise {:.3} mm",
                res.scene, v.detail, v.cell_mm, stats.point_spacing_mm, stats.support_radius_mm, stats.layer_noise_mm
            );
            &raw
        }
        None => &o.reconstruct,
    };
    if std::env::var_os("INSPECT").is_some() {
        for (tag, cloud) in [("merged", &o.merged), ("prepared", &o.prepared)] {
            let mut deep = [0usize; 3];
            let mut deep_side = [0usize; 3];
            let mut samples = Vec::new();
            for p in &cloud.points {
                let q = DVec3::from_array(p.position.map(f64::from));
                let d = truth.part.sdf(q);
                let n = glam::Vec3::from_array(p.normal).normalize_or_zero();
                let tn = truth.part.normal(q).as_vec3();
                for (k, lim) in [0.5f64, 1.0, 2.0].into_iter().enumerate() {
                    if d < -lim {
                        deep[k] += 1;
                        if n.dot(tn) < 0.5 {
                            deep_side[k] += 1;
                            if samples.len() < 8 {
                                samples.push((q, d, n, tn));
                            }
                        }
                    }
                }
            }
            println!("  [{tag}] {} points; deeper than 0.5/1/2 mm: {deep:?}; of them sideways: {deep_side:?}", cloud.points.len());
            for (q, d, n, tn) in samples.iter().take(4) {
                println!("     inside {d:.2} mm at {q:?} n={n:?} true={tn:?}");
            }
        }
    }
    let loops = boundary_loops(mesh);
    let merged: Vec<glam::Vec3> = o.merged.points.iter().map(|p| glam::Vec3::from_array(p.position)).collect();
    let (total_far, rim_far) = fringe(mesh, &merged, &loops);
    println!(
        "{}: mesh {} tris, {} loops | fringe >= {FRINGE_MM} mm: total {total_far:.1} mm², at open rims {rim_far:.1} mm²",
        res.scene,
        mesh.triangles.len(),
        loops.len()
    );
    for depth in DEPTHS_MM {
        let p = pits(mesh, &truth, depth);
        let area: f64 = p.iter().map(|q| q.area_mm2).sum();
        let deepest = p.iter().map(|q| q.depth_mm).fold(0.0, f64::max);
        print!("  pits < -{depth:.2} mm: {:3} (area {area:7.1} mm², deepest {deepest:.3} mm)", p.len());
        if !p.is_empty() {
            print!(" | largest");
            for q in p.iter().take(4) {
                print!(" {:.2}mm²/{:.2}mm@({:.0},{:.0},{:.0})", q.area_mm2, q.depth_mm, q.centre[0], q.centre[1], q.centre[2]);
            }
        }
        println!();
    }
    Ok(())
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        eprintln!("usage: synth_pits <data dir> [scene filter] [--solid] [--whole-scene]");
        std::process::exit(2);
    }
    let option = |f: &str| args.iter().any(|a| a == f);
    let value = |f: &str| args.iter().position(|a| a == f).and_then(|i| args.get(i + 1));
    let num = |f: &str| value(f).and_then(|v| v.parse::<f32>().ok());
    let takes_value = ["--detail", "--cell", "--smooth", "--relief-kernel", "--outlier-sigma", "--projection", "--refine", "--normal-passes", "--skip"];
    let free: Vec<&String> = args
        .iter()
        .enumerate()
        .filter(|(i, a)| !a.starts_with("--") && !(*i > 0 && takes_value.contains(&args[i - 1].as_str())))
        .map(|(_, a)| a)
        .collect();
    let data = PathBuf::from(free[0]);
    let filter = free.get(1).map_or("own_", |s| s.as_str());
    let detail = num("--detail");
    let options = RunOptions {
        align_check: false,
        solid: option("--solid"),
        whole_scene: option("--whole-scene"),
        truth_isolation: true,
        detail,
        ..Default::default()
    };
    let variant = option("--raw").then(|| {
        let mut v = Variant::app();
        if let Some(d) = num("--detail") {
            v.detail = d;
            v.config.detail = d;
        }
        if let Some(c) = num("--cell") {
            v.cell_mm = c;
            v.config.cell_mm = c;
        }
        if let Some(s) = num("--smooth") {
            v.smooth_steps = s as usize;
        }
        if option("--no-sparse") {
            v.config.sparse_faces = false;
        }
        if option("--no-round") {
            v.config.round_convex_edges = false;
        }
        if option("--no-free") {
            v.config.free_space = false;
        }
        if option("--no-peel") {
            v.config.peel_rims = false;
        }
        if option("--no-refit") {
            v.config.refit_normals = false;
        }
        if let Some(r) = num("--relief-kernel") {
            v.config.relief_kernel = r;
        }
        if let Some(s) = num("--outlier-sigma") {
            v.config.outlier_sigma = s;
        }
        if let Some(n) = num("--projection") {
            v.config.projection_steps = n as usize;
        }
        if let Some(n) = num("--refine") {
            v.config.refine_levels = n as usize;
        }
        if let Some(n) = num("--normal-passes") {
            v.config.normal_passes = n as usize;
        }
        let mut i = 0;
        while i < args.len() {
            if args[i] == "--skip" {
                if let Some(s) = args.get(i + 1) {
                    v.skips.push(s.clone());
                }
            }
            i += 1;
        }
        v
    });
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(&data)
        .map_err(|e| e.to_string())
        .expect("data dir")
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.join("truth.json").is_file() && p.file_name().is_some_and(|n| filter.split(',').any(|f| n.to_string_lossy().contains(f))))
        .collect();
    scenes.sort();
    for dir in &scenes {
        if let Err(e) = measure(dir, &options, variant.as_ref()) {
            println!("{}: ERROR {e}", dir.display());
        }
    }
}
