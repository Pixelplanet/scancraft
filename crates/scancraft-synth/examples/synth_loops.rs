//! Sorts the boundary loops of Reconstruct's meshes by what they are: pinholes in a measured
//! surface (on an edge or rim, or on a face) against true openings and unmeasured areas.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_loops -- <data dir> <eval dir> [filter[,filter...]] [--remesh] [--csv]
//! ```
//!
//! `<eval dir>` is a `synth_eval` output. Without `--remesh` each scene's `reconstruct.ply` is read;
//! with it `prepared.ply` (Reconstruct's input after its prepare step) is meshed again with the
//! current `implicit::reconstruct`, the app's settings and smoothing (fast: no isolation, merge or
//! evaluation), so a change to the mesher can be checked in seconds. Topology does not depend on
//! the marker fairing that follows in the app, so the loop counts are the app's.
//!
//! A loop of the mesh is a **pinhole** when the true surface crosses its middle (a line through
//! its centroid along the loop's normal meets the part within the loop's radius, at least 1 mm:
//! marching cubes leaves the rim of a pinhole up to a cell off the surface) and that place
//! was measured (merged points within 0.7 mm). Pinholes are on an **edge** when the true normals
//! within 1 mm of the crossing differ by more than 25° (convex and concave edges, rims, relief
//! flanks), else on a **face**. A loop whose middle the true surface does not cross is an
//! **opening** (a hole through the part, an open rim, the outline of a one-sided scan); one
//! whose crossing was not measured is **unmeasured**. `pin_mm` sums the pinholes' perimeters (a
//! few long open stretches and many small holes can have the same count). With `--csv` every loop goes to
//! `<eval dir>/<scene>/loops.csv` (kind, perimeter, edges, centroid, crossing, normal spread).

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use glam::{DVec3, Vec3};
use scancraft_core::{Mesh, PointCloud};
use scancraft_synth::sdf::project_to_surface;
use scancraft_synth::write::Truth;

#[derive(Default, Clone, Copy)]
struct Counts {
    edge: usize,
    face: usize,
    opening: usize,
    unmeasured: usize,
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let positional: Vec<&String> = args.iter().filter(|a| !a.starts_with("--")).collect();
    let (Some(data), Some(eval)) = (positional.first(), positional.get(1)) else {
        eprintln!("usage: synth_loops <data dir> <eval dir> [filter[,filter...]] [--remesh] [--csv]");
        std::process::exit(2);
    };
    let filters: Vec<&str> = positional.get(2).map(|s| s.as_str()).unwrap_or("").split(',').collect();
    let remesh = args.iter().any(|a| a == "--remesh");
    let csv = args.iter().any(|a| a == "--csv");
    let (data, eval) = (PathBuf::from(data), PathBuf::from(eval));
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(&eval).expect("read the eval dir").flatten().map(|e| e.path()).filter(|p| p.join("merged.ply").is_file()).collect();
    scenes.sort();
    let scenes: Vec<PathBuf> = scenes.into_iter().filter(|p| p.file_name().is_some_and(|n| filters.iter().any(|f| n.to_string_lossy().contains(f)))).collect();
    println!("{:28} {:>6} {:>6} {:>6} {:>8} {:>10} {:>9} {:>6}", "scene", "loops", "edge", "face", "opening", "unmeasured", "pin_mm", "s");
    let mut total = Counts::default();
    let mut total_loops = 0;
    let mut total_pin = 0.0f32;
    for dir in &scenes {
        let name = dir.file_name().unwrap().to_string_lossy().to_string();
        let Ok(truth) = Truth::load(&data.join(&name)) else {
            eprintln!("{name}: no truth.json in the data dir");
            continue;
        };
        let t = std::time::Instant::now();
        let mesh = if remesh {
            let Some(cloud) = read_cloud(&dir.join("prepared.ply")) else {
                eprintln!("{name}: no prepared.ply (run synth_eval of this version first)");
                continue;
            };
            scancraft_synth::app_pipeline::mesh_prepared(&cloud, scancraft_synth::app_pipeline::defaults::MESH_SMOOTHNESS)
        } else {
            match scancraft_io::import_scan(dir.join("reconstruct.ply")).ok().and_then(|s| s.to_mesh()) {
                Some(m) => m,
                None => continue,
            }
        };
        let seconds = t.elapsed().as_secs_f64();
        let merged: Vec<Vec3> = read_cloud(&dir.join("merged.ply")).map(|c| c.points.iter().map(|p| Vec3::from(p.position)).collect()).unwrap_or_default();
        let near = PointHash::new(&merged, 0.7);
        let loops = boundary_loops(&mesh);
        let mut c = Counts::default();
        // Summed perimeter of the pinholes (edge and face loops), mm.
        let mut pin_mm = 0.0f32;
        let mut rows = vec!["kind,perimeter_mm,edges,cx,cy,cz,qx,qy,qz,spread_deg".to_string()];
        for l in &loops {
            let (kind, q, spread) = classify(&truth, &near, l);
            match kind {
                "edge" => c.edge += 1,
                "face" => c.face += 1,
                "opening" => c.opening += 1,
                _ => c.unmeasured += 1,
            }
            let cen = centroid(l);
            let per: f32 = (0..l.len()).map(|i| l[i].distance(l[(i + 1) % l.len()])).sum();
            if kind == "edge" || kind == "face" {
                pin_mm += per;
            }
            rows.push(format!("{kind},{per:.2},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{spread:.1}", l.len(), cen.x, cen.y, cen.z, q.x, q.y, q.z));
        }
        if csv {
            std::fs::write(dir.join(if remesh { "loops-remesh.csv" } else { "loops.csv" }), rows.join("\n") + "\n").expect("write loops.csv");
        }
        println!("{name:28} {:>6} {:>6} {:>6} {:>8} {:>10} {pin_mm:>9.0} {seconds:>6.1}", loops.len(), c.edge, c.face, c.opening, c.unmeasured);
        total_pin += pin_mm;
        total_loops += loops.len();
        total.edge += c.edge;
        total.face += c.face;
        total.opening += c.opening;
        total.unmeasured += c.unmeasured;
    }
    println!("{:28} {:>6} {:>6} {:>6} {:>8} {:>10} {total_pin:>9.0}", "total", total_loops, total.edge, total.face, total.opening, total.unmeasured);
}

fn read_cloud(path: &Path) -> Option<PointCloud> {
    scancraft_io::import_scan(path).ok().map(|s| s.to_point_cloud())
}

/// Points hashed by cell for "any point within `r`".
struct PointHash {
    r: f32,
    cells: HashMap<(i32, i32, i32), Vec<Vec3>>,
}

impl PointHash {
    fn new(points: &[Vec3], r: f32) -> Self {
        let mut cells: HashMap<(i32, i32, i32), Vec<Vec3>> = HashMap::new();
        for p in points {
            let k = (*p / r).floor().as_ivec3();
            cells.entry((k.x, k.y, k.z)).or_default().push(*p);
        }
        PointHash { r, cells }
    }

    fn count_within(&self, x: Vec3) -> usize {
        let k = (x / self.r).floor().as_ivec3();
        let mut n = 0;
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    if let Some(v) = self.cells.get(&(k.x + dx, k.y + dy, k.z + dz)) {
                        n += v.iter().filter(|p| p.distance_squared(x) < self.r * self.r).count();
                    }
                }
            }
        }
        n
    }
}

/// Boundary loops as vertex positions (edges used by one triangle, chained head to tail; a
/// vertex where two loops touch is followed along the first free edge).
fn boundary_loops(mesh: &Mesh) -> Vec<Vec<Vec3>> {
    let mut count: HashMap<(u32, u32), u32> = HashMap::new();
    for t in &mesh.triangles {
        let i = t.indices;
        for k in 0..3 {
            let (a, b) = (i[k], i[(k + 1) % 3]);
            *count.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let mut next: HashMap<u32, Vec<u32>> = HashMap::new();
    for t in &mesh.triangles {
        let i = t.indices;
        for k in 0..3 {
            let (a, b) = (i[k], i[(k + 1) % 3]);
            if count[&(a.min(b), a.max(b))] == 1 {
                next.entry(a).or_default().push(b);
            }
        }
    }
    let pos = |i: u32| Vec3::from(mesh.vertices[i as usize].position);
    let mut loops = Vec::new();
    let starts: Vec<u32> = next.keys().copied().collect();
    for s in starts {
        while next.get(&s).is_some_and(|v| !v.is_empty()) {
            let mut l = vec![pos(s)];
            let mut a = s;
            loop {
                let Some(b) = next.get_mut(&a).and_then(|v| v.pop()) else { break };
                if b == s {
                    break;
                }
                l.push(pos(b));
                a = b;
                if l.len() > 1_000_000 {
                    break;
                }
            }
            loops.push(l);
        }
    }
    loops
}

fn centroid(l: &[Vec3]) -> Vec3 {
    l.iter().copied().sum::<Vec3>() / l.len() as f32
}

/// (kind, where the true surface crosses the loop's middle, spread of the true normals there).
fn classify(truth: &Truth, near: &PointHash, l: &[Vec3]) -> (&'static str, Vec3, f32) {
    let c = centroid(l);
    let radius = l.iter().map(|p| p.distance(c)).fold(0.0f32, f32::max).max(0.35);
    let mut area = Vec3::ZERO;
    for i in 0..l.len() {
        area += (l[i] - c).cross(l[(i + 1) % l.len()] - c);
    }
    let sdf = |p: DVec3| truth.part.sdf(p);
    let cd = c.as_dvec3();
    let dir = if area.length() > 1e-6 { area.normalize().as_dvec3() } else { truth.part.normal(project_to_surface(sdf, cd)) };
    let r = radius.max(1.0) as f64;
    let roots = scancraft_synth::eval::truth_roots(truth, cd, dir, -r, r);
    let Some(t) = roots.iter().copied().min_by(|a, b| a.abs().total_cmp(&b.abs())) else { return ("opening", c, 0.0) };
    let q = cd + dir * t;
    if near.count_within(q.as_vec3()) < 3 {
        return ("unmeasured", q.as_vec3(), 0.0);
    }
    // Normal spread of the true surface within 1 mm of q.
    let nq = truth.part.normal(q);
    let (u, v) = nq.any_orthonormal_pair();
    let mut spread = 0.0f64;
    for k in 0..12 {
        let a = k as f64 / 12.0 * std::f64::consts::TAU;
        for rr in [0.5, 1.0] {
            let p = project_to_surface(sdf, q + (u * a.cos() + v * a.sin()) * rr);
            if p.distance(q) < 1.5 {
                spread = spread.max(truth.part.normal(p).dot(nq).clamp(-1.0, 1.0).acos().to_degrees());
            }
        }
    }
    (if spread > 25.0 { "edge" } else { "face" }, q.as_vec3(), spread as f32)
}
