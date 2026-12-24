//! Ablation tool for real ScanCraft recordings: runs `own_scan_mesh`'s chain with individual
//! `scancraft_mesh::solid::trace` steps switched off so every regression on a real recording can
//! be attributed to the exact fix that caused it.
//!
//! Usage:
//!   own_scan_cause --pass <p.ply> [--light laser|fullfield|import] [--accuracy high|standard]
//!       [--markers <json|mkf>] [--ref <r.ply> --ref-pose <pose.txt>]
//!       [--pass <p2.ply> ...] [--only reconstruct|solid] [step ...]
//!
//! Pass `"a+b"` to skip both steps together.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use glam::{DVec3, IVec3, Mat3, Quat, Vec3};
use rayon::prelude::*;
use scancraft_core::{Mesh, Point3D, PointCloud, Transform};
use scancraft_driver::{AccuracyPreset, LightSource};
use scancraft_mesh::solid::trace;
use scancraft_synth::app_pipeline::{self as app, AppSettings, Isolation, PassData, PassMarker};
use scancraft_synth::eval::topology;
use scancraft_synth::loops::{boundary_loops, centroid, PointHash};
use scancraft_synth::scene::CaptureSpec;
use scancraft_synth::score::MeshIndex;
use scancraft_synth::sdf::Rigid;

const SAME_FACING_COS: f64 = 0.3;
const OUTER_RANGE_MM: f64 = 1.0;
const INNER_LAYER_MM: f64 = 0.25;
const SCAN_RADIUS_MM: f32 = 0.75;
const STICKER_EXCLUDE_MM: f32 = 6.6;

const REC_STEPS: &[&str] = &[
    "field: dense layers",
    "field: strays",
    "field: support radius",
    "field: outliers",
    "field: stacked layers",
    "prepare: off surface",
    "prepare: ghost layers",
];
const SOLID_STEPS: &[&str] = &[
    "solid: behind strays",
    "solid: scatter limit",
    "solid: projection",
    "solid: ghost layers",
    "solid: off surface",
    "solid: isolated",
    "solid: rough layers",
    "solid: scan offsets",
    "solid: hole detection",
];

fn read_cloud(path: &Path) -> Vec<Point3D> {
    scancraft_io::import_scan(path)
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()))
        .to_point_cloud()
        .points
        .into_iter()
        .filter(|q| q.position.iter().all(|v| v.is_finite()))
        .collect()
}

fn read_markers_any(path: &Path) -> Vec<PassMarker> {
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if ext == "mkf" {
        scancraft_io::read_marker_framework(path)
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()))
            .iter()
            .map(PassMarker::from_revo)
            .collect()
    } else {
        scancraft_io::project::read_markers(path)
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()))
            .into_iter()
            .map(|r| PassMarker {
                centre: Vec3::from_array(r.centre),
                normal: r
                    .normal
                    .map(|n| Vec3::from_array(n).normalize_or_zero())
                    .filter(|n| n.length_squared() > 0.25),
                radius_mm: r.radius_mm.filter(|v| *v > 0.0),
            })
            .collect()
    }
}

fn read_pose4x4(path: &Path) -> Transform {
    let vals: Vec<f64> = std::fs::read_to_string(path)
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()))
        .split_whitespace()
        .map(|s| s.parse().unwrap())
        .collect();
    let rot = Mat3::from_cols(
        Vec3::new(vals[0] as f32, vals[4] as f32, vals[8] as f32),
        Vec3::new(vals[1] as f32, vals[5] as f32, vals[9] as f32),
        Vec3::new(vals[2] as f32, vals[6] as f32, vals[10] as f32),
    );
    Transform {
        translation: Vec3::new(vals[3] as f32, vals[7] as f32, vals[11] as f32),
        rotation: Quat::from_mat3(&rot).normalize(),
        scale: Vec3::ONE,
    }
}

fn normal_bin(n: Vec3) -> i32 {
    let a = n.abs();
    if a.x >= a.y && a.x >= a.z {
        if n.x >= 0.0 { 0 } else { 1 }
    } else if a.y >= a.z {
        if n.y >= 0.0 { 2 } else { 3 }
    } else if n.z >= 0.0 {
        4
    } else {
        5
    }
}

fn thin_oriented(pts: &[(Vec3, Vec3)], cell: f32) -> Vec<(Vec3, Vec3)> {
    let mut bins: HashMap<([i32; 3], i32), (DVec3, DVec3, usize)> = HashMap::new();
    for &(p, n) in pts {
        if !p.is_finite() || !n.is_finite() || n.length_squared() < 0.25 {
            continue;
        }
        let nu = n.normalize();
        let k = (p / cell).floor().as_ivec3();
        let e = bins
            .entry(([k.x, k.y, k.z], normal_bin(nu)))
            .or_insert((DVec3::ZERO, DVec3::ZERO, 0));
        e.0 += p.as_dvec3();
        e.1 += nu.as_dvec3();
        e.2 += 1;
    }
    let mut keys: Vec<_> = bins.keys().copied().collect();
    keys.sort_unstable();
    keys.into_iter()
        .filter_map(|k| {
            let (ps, ns, c) = bins[&k];
            Some(((ps / c as f64).as_vec3(), ns.try_normalize()?.as_vec3()))
        })
        .collect()
}

struct OrientedGrid<'a> {
    points: &'a [(Vec3, Vec3)],
    cells: HashMap<(i32, i32, i32), Vec<u32>>,
    r: f32,
}

impl<'a> OrientedGrid<'a> {
    fn new(points: &'a [(Vec3, Vec3)], r: f32) -> Self {
        let mut cells: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
        for (i, &(p, _)) in points.iter().enumerate() {
            let k = (p / r).floor().as_ivec3();
            cells.entry((k.x, k.y, k.z)).or_default().push(i as u32);
        }
        OrientedGrid { points, cells, r }
    }
    fn for_each_near(&self, q: Vec3, n: Vec3, radius: f32, mut f: impl FnMut(Vec3, Vec3)) {
        let reach = (radius / self.r).ceil() as i32;
        let k = (q / self.r).floor().as_ivec3();
        let r2 = radius * radius;
        for dz in -reach..=reach {
            for dy in -reach..=reach {
                for dx in -reach..=reach {
                    if let Some(list) = self.cells.get(&(k.x + dx, k.y + dy, k.z + dz)) {
                        for &i in list {
                            let (x, m) = self.points[i as usize];
                            if x.distance_squared(q) <= r2 && m.dot(n) > SAME_FACING_COS as f32 {
                                f(x, m);
                            }
                        }
                    }
                }
            }
        }
    }
    fn for_each_any(&self, q: Vec3, radius: f32, mut f: impl FnMut(Vec3, Vec3)) {
        let reach = (radius / self.r).ceil() as i32;
        let k = (q / self.r).floor().as_ivec3();
        let r2 = radius * radius;
        for dz in -reach..=reach {
            for dy in -reach..=reach {
                for dx in -reach..=reach {
                    if let Some(list) = self.cells.get(&(k.x + dx, k.y + dy, k.z + dz)) {
                        for &i in list {
                            let (x, m) = self.points[i as usize];
                            if x.distance_squared(q) <= r2 {
                                f(x, m);
                            }
                        }
                    }
                }
            }
        }
    }
    fn count_same_facing(&self, q: Vec3, n: Vec3, radius: f32, stop_at: usize) -> usize {
        let mut c = 0usize;
        let reach = (radius / self.r).ceil() as i32;
        let k = (q / self.r).floor().as_ivec3();
        let r2 = radius * radius;
        for dz in -reach..=reach {
            for dy in -reach..=reach {
                for dx in -reach..=reach {
                    if let Some(list) = self.cells.get(&(k.x + dx, k.y + dy, k.z + dz)) {
                        for &i in list {
                            let (x, m) = self.points[i as usize];
                            if x.distance_squared(q) < r2 && m.dot(n) > SAME_FACING_COS as f32 {
                                c += 1;
                                if c >= stop_at {
                                    return c;
                                }
                            }
                        }
                    }
                }
            }
        }
        c
    }
}

fn quantile(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let x = q * (sorted.len() - 1) as f64;
    let (i, f) = (x.floor() as usize, x.fract());
    sorted[i] + (sorted[(i + 1).min(sorted.len() - 1)] - sorted[i]) * f
}

fn open_holes_cloud(mesh: &Mesh, index: &MeshIndex, merged_pts: &[Vec3]) -> f64 {
    let cell = 1.0f32;
    let mut grid: HashMap<IVec3, Vec<u32>> = HashMap::new();
    for (i, p) in merged_pts.iter().enumerate() {
        grid.entry((*p / cell).floor().as_ivec3()).or_default().push(i as u32);
    }
    let near_hash = PointHash::new(merged_pts, 0.7);
    let mut total = 0.0f64;
    for l in boundary_loops(mesh) {
        let c = centroid(&l);
        let radius = l.iter().map(|p| p.distance(c)).fold(0.0f32, f32::max);
        let cd = c.as_dvec3();
        let mut area_vec = DVec3::ZERO;
        for i in 0..l.len() {
            area_vec += (l[i].as_dvec3() - cd).cross(l[(i + 1) % l.len()].as_dvec3() - cd);
        }
        let area = 0.5 * area_vec.length();
        let max_t = (0.5 * radius).max(1.0);
        let dir = if area_vec.length() > 1e-6 { area_vec.normalize().as_vec3() } else { Vec3::ZERO };
        let open = if dir == Vec3::ZERO {
            near_hash.count_within(c) >= 3
        } else {
            let p0 = c - dir * max_t;
            let p1 = c + dir * max_t;
            let lo = ((p0.min(p1) - Vec3::splat(0.75)) / cell).floor().as_ivec3();
            let hi = ((p0.max(p1) + Vec3::splat(0.75)) / cell).floor().as_ivec3();
            let n_boxes = (hi.x - lo.x + 1).max(0) as i64 * (hi.y - lo.y + 1).max(0) as i64 * (hi.z - lo.z + 1).max(0) as i64;
            let mut ts = Vec::new();
            if n_boxes <= 4096 {
                for z in lo.z..=hi.z {
                    for y in lo.y..=hi.y {
                        for x in lo.x..=hi.x {
                            if let Some(v) = grid.get(&IVec3::new(x, y, z)) {
                                for &i in v {
                                    let d = merged_pts[i as usize] - c;
                                    let t = d.dot(dir);
                                    if t.abs() <= max_t && (d - dir * t).length_squared() <= 0.49 {
                                        ts.push(t as f64);
                                    }
                                }
                            }
                        }
                    }
                }
            } else {
                let mut seen = std::collections::HashSet::new();
                let steps = ((2.0 * max_t) / 0.5).ceil() as i32;
                for s in 0..=steps {
                    let pt = p0.lerp(p1, s as f32 / steps.max(1) as f32);
                    let k = (pt / cell).floor().as_ivec3();
                    for dz in -1..=1 {
                        for dy in -1..=1 {
                            for dx in -1..=1 {
                                if let Some(v) = grid.get(&(k + IVec3::new(dx, dy, dz))) {
                                    for &i in v {
                                        if seen.insert(i) {
                                            let d = merged_pts[i as usize] - c;
                                            let t = d.dot(dir);
                                            if t.abs() <= max_t && (d - dir * t).length_squared() <= 0.49 {
                                                ts.push(t as f64);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if ts.len() >= 3 {
                ts.sort_by(f64::total_cmp);
                let q = c + dir * quantile(&ts, 0.5) as f32;
                near_hash.count_within(q) >= 3 && index.crossings(q.as_dvec3(), dir.as_dvec3(), 0.5).is_empty()
            } else {
                false
            }
        };
        if open {
            total += area;
        }
    }
    total
}

fn roughness_mean(mesh: &Mesh) -> f64 {
    let pos = |i: u32| Vec3::from(mesh.vertices[i as usize].position);
    let normals: Vec<Vec3> = mesh
        .triangles
        .par_iter()
        .map(|t| (pos(t.indices[1]) - pos(t.indices[0])).cross(pos(t.indices[2]) - pos(t.indices[0])).normalize_or_zero())
        .collect();
    let mut edges: Vec<(u64, u32)> = mesh
        .triangles
        .iter()
        .enumerate()
        .flat_map(|(ti, t)| {
            let [a, b, c] = t.indices;
            [(a, b), (b, c), (c, a)].into_iter().map(move |(u, v)| ((((u.min(v)) as u64) << 32) | u.max(v) as u64, ti as u32))
        })
        .collect();
    edges.par_sort_unstable();
    let mut sum = 0.0f64;
    let mut cnt = 0usize;
    let mut s = 0;
    while s < edges.len() {
        let mut e = s + 1;
        while e < edges.len() && edges[e].0 == edges[s].0 {
            e += 1;
        }
        if e - s == 2 {
            let (a, b) = (normals[edges[s].1 as usize], normals[edges[e - 1].1 as usize]);
            if a.length_squared() > 0.25 && b.length_squared() > 0.25 {
                sum += a.dot(b).clamp(-1.0, 1.0).acos().to_degrees() as f64;
                cnt += 1;
            }
        }
        s = e;
    }
    sum / cnt.max(1) as f64
}

fn summarize(
    label: &str,
    mesh: &Mesh,
    scan_samples: &[(Vec3, Vec3)],
    scan_hash: &PointHash,
    merged_pos: &[Vec3],
    ref_samples: &[(DVec3, DVec3, bool, bool)],
    ref_pose: &Transform,
    extra: &str,
) {
    let idx = MeshIndex::new(mesh, 1.0);
    let lost_scan = scan_samples
        .par_iter()
        .filter(|&&(p, n)| idx.nearest_facing(p.as_dvec3(), 1.0, n.as_dvec3(), SAME_FACING_COS).is_none())
        .count() as f64
        / scan_samples.len().max(1) as f64;
    let inv_scan: f64 = mesh
        .triangles
        .par_iter()
        .filter_map(|t| {
            let [a, b, c] = t.indices.map(|i| Vec3::from(mesh.vertices[i as usize].position));
            let m = (a + b + c) / 3.0;
            (scan_hash.count_within(m) == 0).then(|| 0.5 * (b - a).cross(c - a).length() as f64)
        })
        .sum();
    let holes = open_holes_cloud(mesh, &idx, merged_pos);
    let topo = topology(mesh);
    let rough = roughness_mean(mesh);
    let mut ref_str = String::new();
    if !ref_samples.is_empty() {
        let mut mr = mesh.clone();
        let m = ref_pose.to_mat4();
        for v in &mut mr.vertices {
            v.position = m.transform_point3(Vec3::from(v.position)).to_array();
        }
        let ir = MeshIndex::new(&mr, 1.0);
        let single: Vec<&(DVec3, DVec3, bool, bool)> = ref_samples.iter().filter(|s| s.2 && s.3).collect();
        let found: Vec<Option<(f64, bool)>> = single
            .par_iter()
            .map(|s| {
                let c = ir.crossings_facing(s.0, s.1, OUTER_RANGE_MM, SAME_FACING_COS);
                let t = *c.last()?;
                Some((t, c.iter().any(|x| *x <= t - INNER_LAYER_MM)))
            })
            .collect();
        let mut tv: Vec<f64> = found.iter().flatten().map(|x| x.0).collect();
        tv.sort_by(f64::total_cmp);
        let mut ab: Vec<f64> = tv.iter().map(|x| x.abs()).collect();
        ab.sort_by(f64::total_cmp);
        let lost_ref = ref_samples
            .par_iter()
            .filter(|s| s.2 && ir.nearest_facing(s.0, 1.0, s.1, SAME_FACING_COS).is_none())
            .count() as f64
            / ref_samples.iter().filter(|s| s.2).count().max(1) as f64;
        let no_m = found.iter().filter(|f| f.is_none()).count() as f64 / single.len().max(1) as f64;
        ref_str = format!(
            " | ref {:+.4}/{:.4}/{:.4} nm {:.2}% lr {:.2}%",
            quantile(&tv, 0.5),
            quantile(&ab, 0.5),
            quantile(&ab, 0.95),
            100.0 * no_m,
            100.0 * lost_ref
        );
    }
    println!(
        "  {label:30} ls {:5.2}% h {:5.1} inv {:7.1} c={} g={:2} lp={:3} tri={:7} r={:.2}{ref_str} {extra}",
        100.0 * lost_scan,
        holes,
        inv_scan,
        topo.components,
        topo.genus,
        topo.boundary_loops,
        topo.triangles,
        rough
    );
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut passes = Vec::new();
    let mut poses = Vec::new();
    let mut ref_path: Option<PathBuf> = None;
    let mut ref_pose_path: Option<PathBuf> = None;
    let mut only: Option<String> = None;
    let mut steps: Vec<String> = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--pass" => {
                let cloud = PathBuf::from(&args[i + 1]);
                let (mut light, mut acc, mut markers, mut pose) = ("laser".to_string(), "high".to_string(), None, Transform::default());
                i += 2;
                while i < args.len() && matches!(args[i].as_str(), "--light" | "--accuracy" | "--markers" | "--pose") {
                    match args[i].as_str() {
                        "--light" => light = args[i + 1].clone(),
                        "--accuracy" => acc = args[i + 1].clone(),
                        "--markers" => markers = Some(PathBuf::from(&args[i + 1])),
                        "--pose" => pose = read_pose4x4(Path::new(&args[i + 1])),
                        _ => {}
                    }
                    i += 2;
                }
                let ap = if acc == "high" { AccuracyPreset::HighDetail } else { AccuracyPreset::Standard };
                let capture = match light.as_str() {
                    "laser" => Some(CaptureSpec { light: LightSource::CrossLines, accuracy: ap, ..CaptureSpec::laser_high_detail() }),
                    "fullfield" => Some(CaptureSpec { light: LightSource::FullFieldHd, accuracy: ap, ..CaptureSpec::laser_high_detail() }),
                    _ => None,
                };
                passes.push(PassData {
                    id: passes.len() + 1,
                    name: format!("pass-{}", passes.len() + 1),
                    points: read_cloud(&cloud),
                    labels: None,
                    markers: markers.as_deref().map(read_markers_any).unwrap_or_default(),
                    pass_to_part: Rigid::IDENTITY,
                    capture,
                });
                poses.push(pose);
            }
            "--ref" => { ref_path = Some(PathBuf::from(&args[i + 1])); i += 2; }
            "--ref-pose" => { ref_pose_path = Some(PathBuf::from(&args[i + 1])); i += 2; }
            "--only" => { only = Some(args[i + 1].clone()); i += 2; }
            s => { steps.push(s.to_string()); i += 1; }
        }
    }

    let isolations: Vec<Isolation> = passes
        .iter()
        .map(|p| Isolation { object: vec![true; p.points.len()], support: None, kept: p.points.len(), fallback: false, seconds: 0.0 })
        .collect();
    let placed = app::place(&passes, &isolations, &poses, true);
    let settings: AppSettings = app::app_settings(&passes);
    let markers = app::listed_markers(&placed);
    let merged = PointCloud::from_points(app::merge_with(&placed, &settings).points);

    let scanned_all: Vec<(Vec3, Vec3)> = placed
        .iter()
        .flat_map(|pl| {
            let m = pl.transform.to_mat4();
            pl.surfels.iter().map(move |&(p, n, _)| (m.transform_point3(p), (pl.transform.rotation * n).normalize_or_zero()))
        })
        .collect();
    let scan_samples = thin_oriented(&scanned_all, 0.5);
    let scan_pos: Vec<Vec3> = scanned_all.iter().map(|x| x.0).collect();
    let scan_hash = PointHash::new(&scan_pos, 0.75);
    let merged_pos: Vec<Vec3> = merged.points.iter().map(|p| Vec3::from(p.position)).collect();

    let ref_pose = ref_pose_path.as_deref().map(read_pose4x4).unwrap_or_default();
    let ref_samples: Vec<(DVec3, DVec3, bool, bool)> = if let Some(rp) = ref_path {
        let rpts: Vec<(Vec3, Vec3)> = read_cloud(&rp)
            .into_iter()
            .map(|p| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero()))
            .filter(|(p, n)| p.is_finite() && n.length_squared() > 0.25)
            .collect();
        let m = ref_pose.to_mat4();
        let scanned_ref: Vec<(Vec3, Vec3)> = scanned_all.iter().map(|&(p, n)| (m.transform_point3(p), (ref_pose.rotation * n).normalize_or_zero())).collect();
        let stickers_ref: Vec<(Vec3, Vec3)> = markers.iter().map(|mk| (m.transform_point3(mk.center), (ref_pose.rotation * mk.normal).normalize_or_zero())).collect();
        let thinned = thin_oriented(&rpts, 0.5);
        let ref_grid = OrientedGrid::new(&rpts, 1.0);
        let seen_grid = OrientedGrid::new(&scanned_ref, SCAN_RADIUS_MM);
        thinned
            .par_iter()
            .filter_map(|&(p0, n0)| {
                let (mut sp, mut sn, mut cnt) = (Vec3::ZERO, Vec3::ZERO, 0usize);
                ref_grid.for_each_near(p0, n0, 1.0, |q, nq| {
                    if nq.dot(n0) > 0.5 { sp += q; sn += nq; cnt += 1; }
                });
                let (pf, nf) = if cnt >= 6 {
                    let mp = sp / cnt as f32;
                    let mn = sn.normalize_or(n0);
                    (p0 - mn * (p0 - mp).dot(mn), mn)
                } else { (p0, n0) };
                if stickers_ref.iter().any(|&(sc, sn)| pf.distance(sc) < STICKER_EXCLUDE_MM && nf.dot(sn) > SAME_FACING_COS as f32) {
                    return None;
                }
                let scanned = seen_grid.count_same_facing(pf, nf, SCAN_RADIUS_MM, 3) >= 3;
                let mut single = true;
                if scanned {
                    ref_grid.for_each_any(pf, 1.25, |q, nq| {
                        if !single { return; }
                        let d = q - pf;
                        let ax = d.dot(nf);
                        let lat = (d - nf * ax).length();
                        if nq.dot(nf) < -0.3 && lat <= 0.75 && ax.abs() <= 1.0 { single = false; }
                        else if nq.dot(nf) > 0.3 && lat <= 0.5 && ax.abs() >= 0.5 && ax.abs() <= 1.0 { single = false; }
                    });
                }
                Some((pf.as_dvec3(), nf.as_dvec3(), scanned, single))
            })
            .collect()
    } else {
        Vec::new()
    };

    let do_rec = only.as_deref() != Some("solid");
    let do_sol = only.as_deref() != Some("reconstruct");

    if do_rec {
        println!("=== RECONSTRUCT ABLATIONS ===");
        let (rec0, trace0) = trace::run(&[], || app::reconstruct_with(&merged, &markers, app::defaults::MESH_SMOOTHNESS, &settings));
        for w in trace0.windows(2) {
            if w[0].0.split(':').next() == w[1].0.split(':').next() && !w[1].0.ends_with("input") {
                println!("  step {:22}: {:7} -> {:7} (dropped {})", w[1].0, w[0].1.len(), w[1].1.len(), w[0].1.len() as isize - w[1].1.len() as isize);
            }
        }
        summarize("baseline (all fixes)", &rec0.mesh, &scan_samples, &scan_hash, &merged_pos, &ref_samples, &ref_pose, &format!("sup={:.3}", rec0.support_radius_mm));
        let list: Vec<String> = if !steps.is_empty() {
            steps.iter().filter(|s| !s.starts_with("solid:")).cloned().collect()
        } else {
            REC_STEPS.iter().map(|s| s.to_string()).collect()
        };
        for st in list {
            let skip: Vec<&str> = st.split('+').collect();
            let (rec, _) = trace::run(&skip, || app::reconstruct_with(&merged, &markers, app::defaults::MESH_SMOOTHNESS, &settings));
            summarize(&format!("no {st}"), &rec.mesh, &scan_samples, &scan_hash, &merged_pos, &ref_samples, &ref_pose, &format!("sup={:.3}", rec.support_radius_mm));
        }
    }

    if do_sol {
        println!("=== SOLID ABLATIONS ===");
        let (sol0, trace0) = trace::run(&[], || app::make_solid_with(&placed, &settings).unwrap());
        println!("  scan_noise={:?} wall={:.3}mm ({} meas)", sol0.report.scan_noise, sol0.report.wall_median_mm, sol0.report.wall_measurements);
        for w in trace0.windows(2) {
            if w[0].0.split(':').next() == w[1].0.split(':').next() && !w[1].0.ends_with("input") {
                println!("  step {:22}: {:7} -> {:7} (dropped {})", w[1].0, w[0].1.len(), w[1].1.len(), w[0].1.len() as isize - w[1].1.len() as isize);
            }
        }
        summarize("baseline (all fixes)", &sol0.mesh, &scan_samples, &scan_hash, &merged_pos, &ref_samples, &ref_pose, &format!("wall={:.3}", sol0.report.wall_median_mm));
        let list: Vec<String> = if !steps.is_empty() {
            steps.iter().filter(|s| s.starts_with("solid:")).cloned().collect()
        } else {
            SOLID_STEPS.iter().map(|s| s.to_string()).collect()
        };
        for st in list {
            let skip: Vec<&str> = st.split('+').collect();
            let (sol, _) = trace::run(&skip, || app::make_solid_with(&placed, &settings).unwrap());
            summarize(&format!("no {st}"), &sol.mesh, &scan_samples, &scan_hash, &merged_pos, &ref_samples, &ref_pose, &format!("wall={:.3}", sol.report.wall_median_mm));
        }
    }
}
