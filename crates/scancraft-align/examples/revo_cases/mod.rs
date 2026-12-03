//! The three Revo shell scans and the Clean-step variants of
//! `docs/reports/2026-12-01-align-investigation.md`, shared by the alignment examples
//! (`align_consistency`, `align_slide_probe`).
//!
//! Variants (on the object-isolated scans):
//! - `raw`: nothing (cases 1a-1c);
//! - `3c`: Plane Cut on S1 at the grid (`min z` over the three scans + 0.5 mm), then Isolate;
//! - `4a` / `4b`: Remove Outliers with 5 / 12 neighbours and 3 sigma on every scan;
//! - `5a`: Remove Strays on every scan (Make Solid's stray test);
//! - `6a`: Downsample 0.8 mm on every scan.

#![allow(dead_code)]

use std::path::{Path, PathBuf};

use glam::Vec3;
use scancraft_align::cloud::Index;
use scancraft_align::Oriented as CloudOriented;
use scancraft_align::{compose, horn, probe, rotation_angle, Agreement, PassCloud};
use scancraft_core::{Point3D, Transform};

#[path = "../merge_ply.rs"]
pub mod merge_ply;

pub type Marker = (Vec3, Vec3);

pub fn data_list() -> PathBuf {
    PathBuf::from(std::env::var_os("SCANCRAFT_ALIGN_DATA").expect("SCANCRAFT_ALIGN_DATA (the fetched list.txt or its folder)"))
}

/// `key = path` lines of the list; paths relative to the list's folder.
pub fn files() -> std::collections::HashMap<String, PathBuf> {
    let list = data_list();
    let mut out = std::collections::HashMap::new();
    if list.is_dir() {
        for key in ["S1", "S2", "S3"] {
            out.insert(key.to_string(), list.join(format!("{key}.ply")));
        }
        return out;
    }
    let base = list.parent().unwrap_or(Path::new(".")).to_path_buf();
    for line in std::fs::read_to_string(&list).expect("read the list").lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
        if let Some((key, value)) = line.split_once('=') {
            out.insert(key.trim().to_string(), base.join(value.trim()));
        }
    }
    out
}

pub fn markers(file: &Path) -> Vec<Marker> {
    let Some(path) = scancraft_io::marker_framework_beside(file) else { return Vec::new() };
    scancraft_io::read_marker_framework(&path)
        .map(|list| list.iter().map(|m| (Vec3::from_array(m.centre.map(|v| v as f32)), Vec3::from_array(m.normal.map(|v| v as f32)))).collect())
        .unwrap_or_default()
}

/// Per point: mean distance to its `k` nearest neighbours above mean + `sigma` sd (the app's
/// Remove Outliers, `apps/scancraft/src/removal.rs::outlier_flags`).
pub fn outlier_flags(points: &[Vec3], k: usize, sigma: f32) -> Vec<bool> {
    if points.len() <= k + 1 {
        return vec![false; points.len()];
    }
    let index = Index::new(points.to_vec());
    let mean: Vec<f32> = points
        .iter()
        .map(|&p| {
            let nn = index.nearest_n(p, k + 1);
            let d: f32 = nn.iter().skip(1).map(|(d, _)| d.sqrt()).sum();
            d / (nn.len().max(2) - 1) as f32
        })
        .collect();
    let mu = mean.iter().sum::<f32>() / mean.len() as f32;
    let sd = (mean.iter().map(|m| (m - mu) * (m - mu)).sum::<f32>() / mean.len() as f32).sqrt();
    let limit = mu + sigma * sd;
    mean.into_iter().map(|m| m > limit).collect()
}

pub fn without(points: &[CloudOriented], drop: &[bool]) -> Vec<CloudOriented> {
    points.iter().zip(drop).filter(|(_, d)| !**d).map(|(p, _)| *p).collect()
}

/// The object isolation of `merge_ply::load_scan`, on a pass's own points.
pub fn isolated(points: &[CloudOriented]) -> (Vec<CloudOriented>, Option<scancraft_align::Plane>) {
    let positions: Vec<Vec3> = points.iter().map(|p| p.0).collect();
    let normals: Vec<Vec3> = points.iter().map(|p| p.1).collect();
    use scancraft_fusion::segment::{segment_object, SegmentConfig, SegmentLabel};
    let seg = segment_object(&positions, Some(&normals), &SegmentConfig::default(), None, None);
    let keep: Vec<CloudOriented> = points.iter().zip(&seg.labels).filter(|(_, l)| **l == SegmentLabel::Object).map(|(p, _)| *p).collect();
    (keep, seg.support.map(|s| scancraft_align::Plane::through(s.point, s.normal)))
}

/// The three scans in the order S1, S2, S3 after `variant`.
pub fn variant_passes(variant: &str) -> Vec<PassCloud> {
    let files = files();
    let mut scans = Vec::new();
    for key in ["S1", "S2", "S3"] {
        let path = files.get(key).unwrap_or_else(|| panic!("no {key} in the list"));
        let scan = merge_ply::load_scan(path, key, false).unwrap_or_else(|e| panic!("{key}: {e}"));
        scans.push(scan);
    }
    let base: Vec<Vec<CloudOriented>> = scans.iter().map(|s| s.pass.points.clone()).collect();
    let supports: Vec<Option<scancraft_align::Plane>> = scans.iter().map(|s| s.pass.support).collect();
    let cut = |points: &[CloudOriented], z: f32| -> Vec<CloudOriented> { points.iter().copied().filter(|(p, _)| p.z >= z).collect() };
    let (mut points, mut pass_supports) = (base.clone(), supports.clone());
    match variant {
        "raw" => {}
        "3c" => {
            // The grid fallback of Plane Cut before the fix: the lowest point of all three scans.
            let grid = base.iter().flatten().map(|(p, _)| p.z).fold(f32::INFINITY, f32::min);
            let cut_s1 = cut(&base[0], grid + 0.5);
            let (s1, support) = isolated(&cut_s1);
            eprintln!("3c: S1 {} -> {} points after the cut, {} after Isolate", base[0].len(), cut_s1.len(), s1.len());
            points[0] = s1;
            pass_supports[0] = support;
        }
        "4a" | "4b" => {
            let k = if variant == "4a" { 5 } else { 12 };
            let mut total = 0;
            for (points_k, support) in points.iter_mut().zip(pass_supports.iter_mut()) {
                let positions: Vec<Vec3> = points_k.iter().map(|p| p.0).collect();
                let flags = outlier_flags(&positions, k, 3.0);
                total += flags.iter().filter(|d| **d).count();
                *points_k = without(points_k, &flags);
                *support = None;
            }
            eprintln!("{variant}: {total} outlier points removed (k = {k}, 3 sigma)");
        }
        "5a" => {
            let mut total = 0;
            for (points_k, support) in points.iter_mut().zip(pass_supports.iter_mut()) {
                let flags = scancraft_mesh::solid::behind_strays(points_k, 2.0, 0.4, 1.6);
                total += flags.iter().filter(|d| **d).count();
                *points_k = without(points_k, &flags);
                *support = None;
            }
            eprintln!("5a: {total} stray points removed");
        }
        "6a" => {
            for (points_k, support) in points.iter_mut().zip(pass_supports.iter_mut()) {
                let cloud = scancraft_core::PointCloud::from_points(
                    points_k.iter().map(|(p, n)| Point3D::new([p.x, p.y, p.z]).with_normal([n.x, n.y, n.z])).collect(),
                );
                let out = scancraft_fusion::VoxelFilter::new(0.8).filter(&cloud);
                *points_k = out.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).collect();
                *support = None;
            }
            eprintln!("6a: downsampled to {:?} points", points.iter().map(|p| p.len()).collect::<Vec<_>>());
        }
        other => panic!("unknown variant {other}"),
    }
    (0..3)
        .map(|k| {
            eprintln!("{}: {} points", ["S1", "S2", "S3"][k], points[k].len());
            PassCloud { points: points[k].clone(), views: Vec::new(), support: pass_supports[k] }
        })
        .collect()
}

/// `S1 <- S2` and `S1 <- S3` (the built-in truth of `tests/real_data.rs`).
pub fn truth() -> (Transform, Transform) {
    const S2_TO_S1: &str = "0.635382 0.742112 -0.213446 57.429396  0.549496 -0.628726 -0.550234 178.606454  -0.542534 0.232321 -0.807269 860.223872  0 0 0 1";
    const S3_TO_S1: ([f32; 4], [f32; 3]) = ([0.4901299, -0.5595679, 0.263982, 0.6139789], [160.2772, 418.6023, 296.6215]);
    let s2 = merge_ply::matrix_from_rows(S2_TO_S1).expect("S2->S1");
    let (q, t) = S3_TO_S1;
    (s2, scancraft_align::rigid(glam::Quat::from_array(q), Vec3::from(t)))
}

/// Markers of `from` and `to` that are the same sticker under `to <- from` = `t`: mutual
/// nearest within 3 mm, facing the same way (as `tests/real_data.rs`). Entries: (from's marker,
/// it moved by `t`, to's marker).
pub fn match_markers(from: &[Marker], to: &[Marker], t: &Transform) -> Vec<(Vec3, Vec3, Vec3)> {
    let moved: Vec<Marker> = from.iter().map(|(c, n)| (t.transform_point3(*c), t.rotation * *n)).collect();
    let nearest = |c: Vec3, set: &[Marker]| set.iter().enumerate().map(|(k, m)| (m.0.distance(c), k)).fold((f32::INFINITY, usize::MAX), |a, b| if b.0 < a.0 { b } else { a });
    let mut out = Vec::new();
    for (i, (c, n)) in moved.iter().enumerate() {
        let (d, j) = nearest(*c, to);
        if d < 3.0 && n.dot(to[j].1) > 0.866 && nearest(to[j].0, &moved).1 == i {
            out.push((from[i].0, *c, to[j].0));
        }
    }
    out
}

/// How far `t` (`to <- from`) lies from the fit of the shared markers: its rotation and the RMS
/// displacement of `points` (the limits of `tests/real_data.rs`: 0.5 deg / 1.2 mm).
pub fn marker_agreement(from: &[Marker], to: &[Marker], t: &Transform, points: &[CloudOriented]) -> Option<Agreement> {
    let first = match_markers(from, to, t);
    if first.len() < 4 {
        return None;
    }
    let correction = horn::horn(&first.iter().map(|(_, a, b)| (*a, *b)).collect::<Vec<_>>())?;
    let pairs: Vec<(Vec3, Vec3)> = match_markers(from, to, &compose(&correction, t)).iter().map(|(a, _, b)| (*a, *b)).collect();
    if pairs.len() < 4 {
        return None;
    }
    let fit = horn::horn(&pairs)?;
    Some(Agreement::between(t, &fit, &probe(points, 4000)))
}

pub fn pose_errors(found: &Transform, truth: &Transform, points: &[CloudOriented]) -> (f32, f32) {
    let probe: Vec<Vec3> = probe(points, 4000);
    (rotation_angle(found.rotation, truth.rotation).to_degrees(), scancraft_align::displacement_on(found, truth, &probe))
}

