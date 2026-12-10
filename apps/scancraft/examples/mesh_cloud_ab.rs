//! Meshes a point cloud the way the app's Reconstruct (or Make Solid) does, with every setting
//! overridable, to compare settings on real scan data (e.g. how much of a shallow relief
//! survives). Writes the mesh as binary PLY and prints one `result` line with timings.
//!
//! `cargo run --release -p scancraft --example mesh_cloud_ab -- <in.ply> <out.ply> [options]`
//!
//! Input: ASCII or binary little-endian PLY with float x y z, optional nx ny nz and an optional
//! `count` (observations); other properties are skipped. Points without normals get them from
//! `NormalEstimator` (as the app does for clouds without normals), oriented like the nearest
//! point of `--orient-ref`, if given, else towards the viewpoint.
//!
//! Options (defaults = the app's `Settings::default()`):
//!   --crop X,Y,Z,R        keep the points within R mm of (X,Y,Z)
//!   --thin MM             average the points per MM voxel first (for dense raw points)
//!   --orient-ref PLY      cloud with normals that orients estimated normals
//!   --normals-from-ref    take the nearest `--orient-ref` point's normal instead of estimating
//!                         (raw laser points: k-NN normals at 0.1 mm spacing are mostly noise)
//!   --merge PITCH         run the app's Merge (`scancraft_align::merge`, Merge's outlier step)
//!                         at that pitch first, as a single pass
//!   --cell MM             Reconstruct triangle size (0.7)
//!   --detail S            Smoothness, support radius in point spacings (3.0)
//!   --smooth N            Then smooth iterations (4; 0 = off)
//!   --keep-edges K        Keep edges 0..1 (0.7)
//!   --suppress 0|1        Suppress scan artefacts (1)
//!   --outlier-sigma S, --relief-kernel K, --free-space 0|1, --robust N, --refit-normals 0|1
//!                         mesher internals (`SurfaceConfig`), for diagnosis; the app keeps defaults
//!   --solid MM            run Make Solid at that cell instead of Reconstruct (app defaults
//!                         otherwise: marker detection on, no tunnel surgery)

use glam::Vec3;
use scancraft_core::{Mesh, Point3D, PointCloud};
use scancraft_mesh::{FeatureSmoother, Mesher, NormalEstimator, PrepareConfig, SolidConfig, SolidPoint, SurfaceConfig};
use std::collections::HashMap;
use std::io::{BufRead, BufReader, BufWriter, Read, Write};
use std::time::Instant;

struct Cloud {
    points: Vec<Point3D>,
    counts: Vec<u32>,
}

fn read_ply(path: &str) -> Cloud {
    let mut r = BufReader::new(std::fs::File::open(path).unwrap_or_else(|e| panic!("open {path}: {e}")));
    let (mut binary, mut count, mut props) = (false, 0usize, Vec::<(String, String)>::new());
    loop {
        let mut l = String::new();
        r.read_line(&mut l).unwrap();
        let t: Vec<&str> = l.split_whitespace().collect();
        match t.as_slice() {
            ["format", f, ..] => binary = *f == "binary_little_endian",
            ["element", "vertex", n] => count = n.parse().unwrap(),
            ["property", ty, name] => props.push((ty.to_string(), name.to_string())),
            ["end_header"] => break,
            _ => {}
        }
    }
    let col = |n: &str| props.iter().position(|p| p.1 == n);
    let (x, y, z) = (col("x").unwrap(), col("y").unwrap(), col("z").unwrap());
    let nrm = match (col("nx"), col("ny"), col("nz")) {
        (Some(a), Some(b), Some(c)) => Some([a, b, c]),
        _ => None,
    };
    let cnt = col("count");
    let mut cloud = Cloud { points: Vec::with_capacity(count), counts: Vec::with_capacity(count) };
    let mut push = |v: &[f64]| {
        let mut p = Point3D::new([v[x] as f32, v[y] as f32, v[z] as f32]);
        if let Some([a, b, c]) = nrm {
            p.normal = [v[a] as f32, v[b] as f32, v[c] as f32];
        }
        cloud.points.push(p);
        cloud.counts.push(cnt.map_or(1, |c| v[c] as u32));
    };
    if binary {
        let size = |t: &str| match t {
            "char" | "uchar" | "int8" | "uint8" => 1,
            "short" | "ushort" | "int16" | "uint16" => 2,
            "double" | "float64" => 8,
            _ => 4,
        };
        let stride: usize = props.iter().map(|p| size(&p.0)).sum();
        let mut buf = vec![0u8; stride * count];
        r.read_exact(&mut buf).unwrap();
        let mut v = vec![0f64; props.len()];
        for rec in buf.chunks_exact(stride) {
            let mut o = 0;
            for (i, (ty, _)) in props.iter().enumerate() {
                let b = &rec[o..o + size(ty)];
                v[i] = match ty.as_str() {
                    "float" | "float32" => f32::from_le_bytes(b.try_into().unwrap()) as f64,
                    "double" | "float64" => f64::from_le_bytes(b.try_into().unwrap()),
                    "uint" | "uint32" => u32::from_le_bytes(b.try_into().unwrap()) as f64,
                    "int" | "int32" => i32::from_le_bytes(b.try_into().unwrap()) as f64,
                    "uchar" | "uint8" => b[0] as f64,
                    "ushort" | "uint16" => u16::from_le_bytes(b.try_into().unwrap()) as f64,
                    _ => 0.0,
                };
                o += size(ty);
            }
            push(&v);
        }
    } else {
        for l in r.lines().take(count) {
            let v: Vec<f64> = l.unwrap().split_whitespace().map(|s| s.parse().unwrap_or(0.0)).collect();
            push(&v);
        }
    }
    cloud
}

fn write_ply(mesh: &Mesh, path: &str) {
    let mut w = BufWriter::new(std::fs::File::create(path).expect("create output"));
    write!(
        w,
        "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\n\
         element face {}\nproperty list uchar int vertex_indices\nend_header\n",
        mesh.vertices.len(),
        mesh.triangles.len()
    )
    .unwrap();
    for v in &mesh.vertices {
        for c in &v.position {
            w.write_all(&c.to_le_bytes()).unwrap();
        }
    }
    for t in &mesh.triangles {
        w.write_all(&[3u8]).unwrap();
        for i in t.indices {
            w.write_all(&(i as i32).to_le_bytes()).unwrap();
        }
    }
}

fn has_normal(p: &Point3D) -> bool {
    p.normal.iter().any(|c| *c != 0.0)
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let (input, output) = (&args[1], &args[2]);
    let opt = |k: &str| args.iter().position(|a| a == k).map(|i| args[i + 1].clone());
    let num = |k: &str, d: f32| opt(k).map_or(d, |v| v.parse().unwrap());
    let cell = num("--cell", 0.7);
    let detail = num("--detail", 3.0);
    let smooth = num("--smooth", 4.0) as usize;
    let keep_edges = num("--keep-edges", 0.7);
    let suppress = num("--suppress", 1.0) != 0.0;
    let solid_cell = opt("--solid").map(|v| v.parse::<f32>().unwrap());

    let t = Instant::now();
    let mut cloud = read_ply(input);
    let read_s = t.elapsed().as_secs_f32();
    if let Some(c) = opt("--crop") {
        let v: Vec<f32> = c.split(',').map(|s| s.parse().unwrap()).collect();
        let (centre, r2) = (Vec3::new(v[0], v[1], v[2]), v[3] * v[3]);
        let keep: Vec<bool> = cloud.points.iter().map(|p| Vec3::from(p.position).distance_squared(centre) <= r2).collect();
        let mut it = keep.iter();
        cloud.points.retain(|_| *it.next().unwrap());
        let mut it = keep.iter();
        cloud.counts.retain(|_| *it.next().unwrap());
    }
    if let Some(mm) = opt("--thin").map(|v| v.parse::<f32>().unwrap()) {
        let mut cells: HashMap<[i32; 3], (Vec3, Vec3, u32)> = HashMap::new();
        for p in &cloud.points {
            let q = Vec3::from(p.position);
            let e = cells.entry((q / mm).floor().as_ivec3().to_array()).or_insert((Vec3::ZERO, Vec3::ZERO, 0));
            e.0 += q;
            e.1 += Vec3::from(p.normal);
            e.2 += 1;
        }
        cloud.points = cells
            .values()
            .map(|(s, n, k)| {
                let mut p = Point3D::new((*s / *k as f32).to_array());
                p.normal = n.normalize_or_zero().to_array();
                p
            })
            .collect();
        cloud.counts = cells.values().map(|c| c.2).collect();
    }
    let mut pc = PointCloud::from_points(cloud.points.clone());
    let with_normals = pc.points.iter().filter(|p| has_normal(p)).count();
    if with_normals * 10 < pc.points.len() * 9 {
        // As `Mesher::reconstruct_with_stats` does for clouds without normals; Suppress and Make
        // Solid need normals, so they are estimated here for every variant.
        let copy = args.iter().any(|a| a == "--normals-from-ref");
        if !copy {
            NormalEstimator::default().estimate_normals(&mut pc);
        }
        if let Some(rp) = opt("--orient-ref") {
            let reference = read_ply(&rp).points;
            let mut grid: HashMap<[i32; 3], Vec<u32>> = HashMap::new();
            for (i, p) in reference.iter().enumerate() {
                grid.entry(Vec3::from(p.position).floor().as_ivec3().to_array()).or_default().push(i as u32);
            }
            for p in &mut pc.points {
                let q = Vec3::from(p.position);
                let c = q.floor().as_ivec3();
                let mut best = (f32::MAX, Vec3::ZERO);
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            for &i in grid.get(&(c + glam::IVec3::new(dx, dy, dz)).to_array()).into_iter().flatten() {
                                let d = Vec3::from(reference[i as usize].position).distance_squared(q);
                                if d < best.0 {
                                    best = (d, Vec3::from(reference[i as usize].normal));
                                }
                            }
                        }
                    }
                }
                if copy {
                    p.normal = if best.0 < f32::MAX { best.1.normalize_or_zero().to_array() } else { [0.0; 3] };
                } else if best.0 < f32::MAX && Vec3::from(p.normal).dot(best.1) < 0.0 {
                    p.normal = (-Vec3::from(p.normal)).to_array();
                }
            }
        }
    }
    if let Some(pitch) = opt("--merge").map(|v| v.parse::<f32>().unwrap()) {
        let points = pc.points.iter().zip(&cloud.counts).map(|(p, c)| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero(), *c)).collect();
        let config = scancraft_align::MergeConfig { pitch_mm: pitch, outliers: Some((12, 3.0)), ..Default::default() };
        let r = scancraft_align::merge(&[scancraft_align::MergeInput { points, weight: 1.0 }], &config);
        pc = PointCloud::from_points(r.points);
    }
    pc.recompute_bbox();
    let n_in = pc.points.len();

    let t = Instant::now();
    let (mesh, prep_s, mesh_s, smooth_s, note) = if let Some(c) = solid_cell {
        let points: Vec<SolidPoint> = pc.points.iter().filter(|p| has_normal(p)).map(|p| SolidPoint { position: p.position.into(), normal: Vec3::from(p.normal).normalize(), scan: 1 }).collect();
        let config = SolidConfig { cell_mm: c, detect: Some(Default::default()), anchor_scan: Some(1), ..Default::default() };
        let solid = scancraft_mesh::build_solid(&points, &[], &config);
        let note = format!("solid wall {:.2} mm, {} marker sites, {} holes filled", solid.report.wall_median_mm, solid.report.marker_sites.len(), solid.report.holes_filled);
        (solid.mesh, 0.0, t.elapsed().as_secs_f32(), 0.0, note)
    } else {
        let prepare = PrepareConfig { suppress_artefacts: suppress, ..Default::default() };
        let (prepared, rep) = if suppress { scancraft_mesh::prepare_points(&pc, &[], &prepare) } else { (pc.clone(), Default::default()) };
        let prep_s = t.elapsed().as_secs_f32();
        let t = Instant::now();
        let mut config = SurfaceConfig { cell_mm: cell, detail, ..Default::default() };
        // Mesher internals, for diagnosis only (the app never changes them).
        if let Some(v) = opt("--outlier-sigma") {
            config.outlier_sigma = v.parse().unwrap();
        }
        if let Some(v) = opt("--relief-kernel") {
            config.relief_kernel = v.parse().unwrap();
        }
        if let Some(v) = opt("--free-space") {
            config.free_space = v != "0";
        }
        if let Some(v) = opt("--robust") {
            config.robust_iterations = v.parse().unwrap();
        }
        if let Some(v) = opt("--refit-normals") {
            config.refit_normals = v != "0";
        }
        let (mut mesh, stats) = Mesher::reconstruct_with_stats(&prepared, &config);
        let mesh_s = t.elapsed().as_secs_f32();
        let t = Instant::now();
        if smooth > 0 {
            // The app's `smoother(strength, keep_edges)`.
            let keep = keep_edges.clamp(0.0, 1.0);
            FeatureSmoother { iterations: smooth, sigma_normal: 1.2 + (0.22 - 1.2) * keep, ..Default::default() }.smooth(&mut mesh);
        }
        let note = format!(
            "spacing {:.3} mm, support {:.2} mm, dropped {} off-surface / {} ghosts / {} strays",
            stats.point_spacing_mm, stats.support_radius_mm, rep.dropped_off_surface, rep.dropped_ghosts, rep.dropped_laser_strays
        );
        (mesh, prep_s, mesh_s, t.elapsed().as_secs_f32(), note)
    };
    write_ply(&mesh, output);
    println!(
        "result points={n_in} triangles={} read_s={read_s:.1} prep_s={prep_s:.2} mesh_s={mesh_s:.2} smooth_s={smooth_s:.2} total_s={:.2} | {note}",
        mesh.triangles.len(),
        prep_s + mesh_s + smooth_s
    );
}
