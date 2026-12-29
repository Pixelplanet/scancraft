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
use scancraft_synth::loops::{boundary_loops, PointHash};
use scancraft_synth::run::{run_scene_dir, RunOptions};
use scancraft_synth::write::Truth;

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

fn measure(dir: &Path, options: &RunOptions) -> Result<(), String> {
    let truth = Truth::load(dir).map_err(|e| e.to_string())?;
    let (res, _truth, outputs) = run_scene_dir(dir, options)?;
    let Some(o) = outputs else { return Err("no output".into()) };
    let mesh = &o.reconstruct;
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
    let free: Vec<&String> = args.iter().filter(|a| !a.starts_with("--") && !a.contains(':')).collect();
    let data = PathBuf::from(free[0]);
    let filter = free.get(1).map_or("own_", |s| s.as_str());
    let detail = args.iter().position(|a| a == "--detail").and_then(|i| args.get(i + 1)).and_then(|v| v.parse::<f32>().ok());
    let options = RunOptions {
        align_check: false,
        solid: option("--solid"),
        whole_scene: option("--whole-scene"),
        truth_isolation: true,
        detail,
        ..Default::default()
    };
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(&data)
        .map_err(|e| e.to_string())
        .expect("data dir")
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.join("truth.json").is_file() && p.file_name().is_some_and(|n| filter.split(',').any(|f| n.to_string_lossy().contains(f))))
        .collect();
    scenes.sort();
    for dir in &scenes {
        if let Err(e) = measure(dir, &options) {
            println!("{}: ERROR {e}", dir.display());
        }
    }
}
