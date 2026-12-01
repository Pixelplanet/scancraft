//! Measures Align All on the three Revo scans (`revo-shell-v1`), with and without the routine
//! Clean steps of `docs/reports/2026-12-01-align-investigation.md`, so that the direction check
//! of `align_robust` can be compared before and after the fix in
//! `docs/reports/2026-12-02-align-consistency.md`.
//!
//! ```text
//! tools/testdata/fetch.sh --dest $HOME/testdata
//! SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt \
//!   cargo run -p scancraft-align --release --example align_consistency -- raw 3c 4b 5a 6a
//! SCANCRAFT_ALIGN_DATA=... cargo run -p scancraft-align --release --example align_consistency -- \
//!   --pair 3c S3 S1
//! ```
//!
//! Variants (the investigation's cases, on the object-isolated scans):
//! - `raw`: nothing (cases 1a-1c);
//! - `3c`: Plane Cut on S1 at the grid (`min z` over the three scans + 0.5 mm), then Isolate;
//! - `4a` / `4b`: Remove Outliers with 5 / 12 neighbours and 3 sigma on every scan;
//! - `5a`: Remove Strays on every scan (Make Solid's stray test);
//! - `6a`: Downsample 0.8 mm on every scan.
//!
//! In graph mode the scans are S2, S3, S1 with S2 as the reference (the app's failing setup);
//! each edge prints its state, verdict, score, direction agreement and how consistency was
//! decided, then the placements are compared with the marker fit (the limits of
//! `tests/real_data.rs`: 0.5 deg / 1.2 mm) and with the built-in truth (1.5 deg / 3 mm).

#[allow(dead_code)]
#[path = "merge_ply.rs"]
mod merge_ply;

use std::path::{Path, PathBuf};

use glam::{Quat, Vec3};
use merge_ply::load_scan;
use scancraft_align::cloud::Index;
use scancraft_align::Oriented as CloudOriented;
use scancraft_align::{align_robust, compose, horn, probe, rigid, rotation_angle, Agreement, PassCloud, RobustConfig};
use scancraft_core::{Point3D, Transform};
use scancraft_fusion::VoxelFilter;

/// The verified S2->S1 transform (as in `tests/real_data.rs`, `S1 <- S2`).
const S2_TO_S1: &str = "0.635382 0.742112 -0.213446 57.429396  0.549496 -0.628726 -0.550234 178.606454  -0.542534 0.232321 -0.807269 860.223872  0 0 0 1";
/// The verified S3->S1 transform: quaternion (x, y, z, w) and translation, mm.
const S3_TO_S1: ([f32; 4], [f32; 3]) = ([0.4901299, -0.5595679, 0.263982, 0.6139789], [160.2772, 418.6023, 296.6215]);

type Marker = (Vec3, Vec3);

fn data_list() -> PathBuf {
    PathBuf::from(std::env::var_os("SCANCRAFT_ALIGN_DATA").expect("SCANCRAFT_ALIGN_DATA (the fetched list.txt or its folder)"))
}

/// `key = path` lines of the list; paths relative to the list's folder.
fn files() -> std::collections::HashMap<String, PathBuf> {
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

fn markers(file: &Path) -> Vec<Marker> {
    let Some(path) = scancraft_io::marker_framework_beside(file) else { return Vec::new() };
    scancraft_io::read_marker_framework(&path)
        .map(|list| list.iter().map(|m| (Vec3::from_array(m.centre.map(|v| v as f32)), Vec3::from_array(m.normal.map(|v| v as f32)))).collect())
        .unwrap_or_default()
}

/// Per point: mean distance to its `k` nearest neighbours above mean + `sigma` sd (the app's
/// Remove Outliers, `apps/scancraft/src/removal.rs::outlier_flags`).
fn outlier_flags(points: &[Vec3], k: usize, sigma: f32) -> Vec<bool> {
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

fn without(points: &[CloudOriented], drop: &[bool]) -> Vec<CloudOriented> {
    points.iter().zip(drop).filter(|(_, d)| !**d).map(|(p, _)| *p).collect()
}

/// The object isolation of `merge_ply::load_scan`, on a pass's own points.
fn isolated(points: &[CloudOriented]) -> (Vec<CloudOriented>, Option<scancraft_align::Plane>) {
    let positions: Vec<Vec3> = points.iter().map(|p| p.0).collect();
    let normals: Vec<Vec3> = points.iter().map(|p| p.1).collect();
    use scancraft_fusion::segment::{segment_object, SegmentConfig, SegmentLabel};
    let seg = segment_object(&positions, Some(&normals), &SegmentConfig::default(), None, None);
    let keep: Vec<CloudOriented> = points.iter().zip(&seg.labels).filter(|(_, l)| **l == SegmentLabel::Object).map(|(p, _)| *p).collect();
    (keep, seg.support.map(|s| scancraft_align::Plane::through(s.point, s.normal)))
}

/// The three scans in the order S1, S2, S3 after `variant`.
fn variant_passes(variant: &str) -> Vec<PassCloud> {
    let files = files();
    let mut scans = Vec::new();
    for key in ["S1", "S2", "S3"] {
        let path = files.get(key).unwrap_or_else(|| panic!("no {key} in the list"));
        let scan = load_scan(path, key, false).unwrap_or_else(|e| panic!("{key}: {e}"));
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
                let out = VoxelFilter::new(0.8).filter(&cloud);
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

/// `S1 <- S2` and `S1 <- S3` (the built-in truth).
fn truth() -> (Transform, Transform) {
    let s2 = merge_ply::matrix_from_rows(S2_TO_S1).expect("S2->S1");
    let (q, t) = S3_TO_S1;
    (s2, rigid(Quat::from_array(q), Vec3::from(t)))
}

/// Markers of `from` and `to` that are the same sticker under `to <- from` = `t`: mutual
/// nearest within 3 mm, facing the same way (as `tests/real_data.rs`). Entries: (from's marker,
/// it moved by `t`, to's marker).
fn match_markers(from: &[Marker], to: &[Marker], t: &Transform) -> Vec<(Vec3, Vec3, Vec3)> {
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
fn marker_agreement(from: &[Marker], to: &[Marker], t: &Transform, points: &[CloudOriented]) -> Option<Agreement> {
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

fn pose_errors(found: &Transform, truth: &Transform, points: &[CloudOriented]) -> (f32, f32) {
    let probe: Vec<Vec3> = probe(points, 4000);
    (rotation_angle(found.rotation, truth.rotation).to_degrees(), scancraft_align::displacement_on(found, truth, &probe))
}

/// Align All on (S2, S3, S1) with S2 as the reference, then the placements against markers and
/// truth.
fn graph_report(variant: &str) {
    let s1_s2_s3 = variant_passes(variant);
    // S2, S3, S1.
    let passes = vec![s1_s2_s3[1].clone(), s1_s2_s3[2].clone(), s1_s2_s3[0].clone()];
    let names = ["S2", "S3", "S1"];
    let files = files();
    let marker_files: Vec<Vec<Marker>> = ["S2", "S3", "S1"].iter().map(|k| markers(&files[*k])).collect();
    let scans: Vec<merge_ply::Scan> = (0..3)
        .map(|k| merge_ply::Scan { name: names[k].to_string(), path: PathBuf::new(), pass: passes[k].clone(), file_points: passes[k].points.len(), import_s: 0.0, segment_s: 0.0 })
        .collect();
    let options = merge_ply::Options { reference: 0, ..Default::default() };
    let t0 = std::time::Instant::now();
    let outcome = merge_ply::align_scans(&scans, &options);
    let result = &outcome.graph;
    eprintln!("\n=== {variant}: Align All + refinement (S2 reference) in {:?} (align {:?}, refine {:?}) ===", t0.elapsed(), outcome.align_s, outcome.refine_s);
    if let Some(why) = &outcome.refine_rejected {
        eprintln!("refinement rejected: {why}");
    }
    for e in &result.edges {
        eprintln!(
            "edge {} -> {}: {:?}, {:?}, score {:.3}, agreement {:?}, consistency {}, consistent {}",
            names[e.from], names[e.to], e.state, e.verdict, e.score, e.agreement, consistency_label(e.consistency), e.consistent
        );
    }
    eprintln!("placed: {}", (0..3).filter(|&k| result.poses[k].is_some()).map(|k| names[k]).collect::<Vec<_>>().join(", "));
    let (s2_to_s1, s3_to_s1) = truth();
    // pose[k] is S2 <- pass.
    let expected = [Transform::default(), compose(&s2_to_s1.inverse(), &s3_to_s1), s2_to_s1.inverse()];
    for k in 0..3 {
        match outcome.poses[k] {
            None => eprintln!("{}: NOT PLACED", names[k]),
            Some(p) => {
                let (rot, disp) = pose_errors(&p, &expected[k], &passes[k].points);
                eprintln!("{}: {rot:.3} deg / {disp:.3} mm from the built-in truth", names[k]);
            }
        }
    }
    // The shared markers judge every pair that was placed.
    for a in 0..3 {
        for b in a + 1..3 {
            let (Some(pa), Some(pb)) = (outcome.poses[a], outcome.poses[b]) else { continue };
            let to_a = compose(&pa.inverse(), &pb); // pass a <- pass b
            if let Some(agree) = marker_agreement(&marker_files[b], &marker_files[a], &to_a, &passes[b].points) {
                let ok = agree.within(0.5, 1.2);
                eprintln!("markers {} -> {}: {:.3} deg / {:.3} mm from the marker fit ({})", names[b], names[a], agree.rotation_deg, agree.offset_mm, if ok { "within 0.5 deg / 1.2 mm" } else { "OUTSIDE" });
            }
        }
    }
}

fn consistency_label(c: scancraft_align::Consistency) -> &'static str {
    match c {
        scancraft_align::Consistency::NotChecked => "not checked",
        scancraft_align::Consistency::BothDirections => "both directions",
        scancraft_align::Consistency::ReverseIcp => "reverse ICP",
        scancraft_align::Consistency::Unconfirmed => "unconfirmed",
    }
}

/// `align_robust` on one pair alone, with everything the direction check saw.
fn pair_report(variant: &str, from: &str, to: &str) {
    let s1_s2_s3 = variant_passes(variant);
    let index = |name: &str| match name {
        "S1" => 0,
        "S2" => 1,
        "S3" => 2,
        other => panic!("unknown scan {other}"),
    };
    let (a, b) = (index(from), index(to));
    let t0 = std::time::Instant::now();
    let r = align_robust(&s1_s2_s3[a], &s1_s2_s3[b], &RobustConfig::default()).expect("aligned");
    eprintln!("\n=== {variant}: align_robust({from} on {to}) in {:?} ===", t0.elapsed());
    eprintln!("best: {:?}, score {:.3}, voxel {:.2}, reversed {}", r.best.verdict(), r.best.score(), r.best.voxel_mm, r.best.reversed);
    eprintln!("agreement {:?}, consistency {}, reverse check {:?}, consistent {}, ambiguity {:?}", r.agreement, consistency_label(r.consistency), r.reverse_check, r.consistent, r.ambiguity.map(|x| x.ratio));
    // The best transform is `to <- from`; against the truth.
    let (s2_to_s1, s3_to_s1) = truth();
    let truth_s1_to_s2 = s2_to_s1;
    let truth_s1_to_s3 = s3_to_s1;
    let expected = match (from, to) {
        ("S1", "S2") => Some(truth_s1_to_s2),
        ("S1", "S3") => Some(truth_s1_to_s3), // S3 <- S1
        ("S2", "S1") => Some(s2_to_s1.inverse()),
        ("S3", "S1") => Some(s3_to_s1), // S1 <- S3
        ("S3", "S2") => Some(compose(&s3_to_s1.inverse(), &s2_to_s1)),
        ("S2", "S3") => Some(compose(&s2_to_s1.inverse(), &s3_to_s1)),
        _ => None,
    };
    if let Some(t) = expected {
        let (rot, disp) = pose_errors(&r.best.alignment.transform, &t, &s1_s2_s3[a].points);
        eprintln!("best pose {rot:.3} deg / {disp:.3} mm from the built-in truth");
    }
}

fn main() {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().is_some_and(|a| a == "--pair") {
        let [_, variant, from, to] = args.as_slice() else { panic!("usage: --pair <variant> <from> <to>") };
        pair_report(variant, from, to);
        return;
    }
    if args.is_empty() {
        panic!("usage: align_consistency <variant>... | --pair <variant> <from> <to>");
    }
    for variant in &args {
        graph_report(variant);
    }
}
