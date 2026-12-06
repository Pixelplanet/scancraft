//! Real-data regression for the seeded reverse ICP: case 3c of
//! `docs/reports/2026-12-01-align-investigation.md` (the first failure the fix in
//! `docs/reports/2026-12-02-align-consistency.md` addressed), checked against Revo's markers.
//!
//! The three Revo Scan 6 scans of the shell part (`revo-shell-v1`) are imported and isolated as
//! the app does it. S1's rim is then trimmed the way Plane Cut at the grid does on it (the lowest
//! 0.5 mm above the lowest point of all three scans, then Isolate Object), which is what made
//! Align All reject S3 <-> S1 as "the two directions disagree" and leave S1 unplaced: the
//! unseeded feature search from S1 lands 4 deg / 14 mm away, while S3 -> S1 finds the exact pose.
//! With the seeded reverse ICP the edge is accepted (`Consistency::ReverseIcp`) and S1 is placed.
//! Since 2026-12-06 (exact Kabsch for the 3-point RANSAC hypotheses, every coarse start close to
//! the best one refined) the unseeded search from S1 finds the pose too (1.00 deg / 3.14 mm from
//! S3 -> S1's), so the edge is `Consistency::BothDirections` and the seeded check is not needed
//! here; the synthetic rim pair of `synth_align_consistency` still takes that path.
//!
//! Scans are taken in the app's failing order S2, S3, S1 with S2 as the reference. Pass criteria:
//!
//! - every scan placed (S1 too);
//! - the S3 -> S1 edge is in the tree and consistent, by `Consistency::ReverseIcp` or
//!   `Consistency::BothDirections`;
//! - S1's pose within 1.5 deg of the built-in verified transform and within 5 mm of it (RMS over
//!   the trimmed points), and S1 <-> S3 within 0.5 deg / 1.2 mm of the fit of Revo's shared
//!   markers (the limit of `real_data.rs`);
//! - S3's own pose within the same 1.5 deg / 5 mm of its verified transform, and S2 <-> S3 within
//!   0.5 deg / 1.2 mm of their shared markers. S2 is the reference (the frame), so these two
//!   checks say whether the re-fit could have moved S1 towards a misplaced S3 instead of the
//!   truth (`docs/reports/2026-12-03-align-rim-slide.md`, review finding 4).
//!
//! The two references disagree on this part, which is what makes the case interesting: the
//! rim-only overlap lets S1 slide (measured 1.74 mm from the marker fit,
//! `docs/reports/2026-12-02-align-consistency.md`), and the aligner now re-fits a pass its
//! overlap does not hold (`scancraft_align::refit_free_passes`). That moves S1 2.4 mm to where
//! the union of the other passes and the shared markers put it: 0.14 deg / 0.51 mm from the
//! marker fit, which the verified transform itself misses by 0.28 deg / 1.22 mm. On the trimmed
//! (large) points a 1.1 deg difference is about 4.5 mm, so the verified transform's own offset
//! from the markers is now visible as displacement: 4.50 mm, against 2.41 mm without the re-fit.
//! The truth gates therefore stay a rotation limit plus a loose "not wild" displacement bound
//! (`MAX_TRUTH_MM`, measured 4.50 mm for S1 against a verified transform that is itself 1.22 mm off
//! the markers), while the marker checks carry the accuracy and the before / after checks at the end
//! assert that the re-fit improves S1 <-> S3 against the markers and leaves S3 where it was. Measured here: S3 is 0.865 deg / 2.511 mm from its
//! verified transform (the same order as the 1.05-1.15 deg / 2-2.5 mm those older transforms are
//! off the markers, `real_data.rs`), and S2 <-> S3 is 0.194 deg / 0.360 mm; the verified pair is
//! the reference that disagrees with the markers.
//!
//! The scans are the published test set `revo-shell-v1` (`tools/testdata/fetch.sh`), outside the
//! repository:
//!
//! ```text
//! tools/testdata/fetch.sh --dest $HOME/testdata
//! SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt \
//!   cargo test -p scancraft-align --release --test real_data_trim -- --ignored --nocapture
//! ```

#[allow(dead_code)]
#[path = "../examples/merge_ply.rs"]
mod merge_ply;

use std::collections::HashMap;
use std::path::PathBuf;

use glam::{Quat, Vec3};
use merge_ply::{align_scans, load_scan, Options, Scan};
use scancraft_align::{compose, horn::horn, probe, Agreement, Consistency, EdgeState, PassCloud};
use scancraft_core::Transform;

/// Marker match as in `real_data.rs`: mutual nearest within 3 mm, normals within 30 degrees.
const MARKER_MATCH_MM: f32 = 3.0;
const MARKER_MATCH_COS: f32 = 0.866;
const MIN_MARKER_MATCHES: usize = 4;
/// A pose against its built-in verified transform: the rotation as `real_data.rs`, the
/// displacement loose (see the module comment: the transforms are themselves 0.28 deg / 1.22 mm
/// off the marker fit, which is 4.5 mm on the trimmed points; S3 is 2.51 mm off its own).
const MAX_TRUTH_DEG: f32 = 1.5;
const MAX_TRUTH_MM: f32 = 5.0;
/// S1 <-> S3 against the fit of Revo's shared markers (the limit of `real_data.rs`; the re-fit
/// brings this rim-only pair inside it).
const MAX_MARKER_DEG: f32 = 0.5;
const MAX_MARKER_MM: f32 = 1.2;

/// The verified S2 -> S1 transform (as `real_data.rs`).
const S2_TO_S1: &str = "0.635382 0.742112 -0.213446 57.429396  0.549496 -0.628726 -0.550234 178.606454  -0.542534 0.232321 -0.807269 860.223872  0 0 0 1";
/// The verified S3 -> S1 transform (as `real_data.rs`): S3's own absolute check, so a marker
/// agreement between S1 and S3 cannot hide an S3 that the graph misplaced.
const S3_TO_S1: ([f32; 4], [f32; 3]) = ([0.4901299, -0.5595679, 0.263982, 0.6139789], [160.2772, 418.6023, 296.6215]);
type Marker = (Vec3, Vec3);

/// `SCANCRAFT_ALIGN_DATA` as `key = path` (or a folder with S1.ply, S2.ply, S3.ply).
fn files() -> Option<HashMap<String, PathBuf>> {
    let root = PathBuf::from(std::env::var_os("SCANCRAFT_ALIGN_DATA")?);
    let mut out = HashMap::new();
    if root.is_dir() {
        for key in ["S1", "S2", "S3"] {
            out.insert(key.to_string(), root.join(format!("{key}.ply")));
        }
        return Some(out);
    }
    let base = root.parent().unwrap_or(std::path::Path::new(".")).to_path_buf();
    for line in std::fs::read_to_string(&root).expect("read the list").lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
        if let Some((key, value)) = line.split_once('=') {
            if matches!(key.trim(), "S1" | "S2" | "S3") {
                out.insert(key.trim().to_string(), base.join(value.trim()));
            }
        }
    }
    Some(out)
}

fn markers(path: &std::path::Path) -> Vec<Marker> {
    let Some(mkf) = scancraft_io::marker_framework_beside(path) else { return Vec::new() };
    scancraft_io::read_marker_framework(&mkf)
        .map(|list| list.iter().map(|m| (Vec3::from_array(m.centre.map(|v| v as f32)), Vec3::from_array(m.normal.map(|v| v as f32)))).collect())
        .unwrap_or_default()
}

/// Plane Cut at the grid of all three scans + the 0.5 mm margin, then Isolate Object, on S1 (the
/// app's case 3c; `docs/reports/2026-12-01-align-investigation.md` §2 A).
fn trim_s1_rim(s1: &Scan, grid: f32) -> Scan {
    let keep: Vec<(Vec3, Vec3)> = s1.pass.points.iter().copied().filter(|(p, _)| p.z >= grid + 0.5).collect();
    let positions: Vec<Vec3> = keep.iter().map(|p| p.0).collect();
    let normals: Vec<Vec3> = keep.iter().map(|p| p.1).collect();
    use scancraft_fusion::segment::{segment_object, SegmentConfig, SegmentLabel};
    let seg = segment_object(&positions, Some(&normals), &SegmentConfig::default(), None, None);
    let kept: Vec<(Vec3, Vec3)> = keep.iter().zip(&seg.labels).filter(|(_, l)| **l == SegmentLabel::Object).map(|(p, _)| *p).collect();
    eprintln!("3c: S1 {} -> {} points below z = {:.2} + 0.5 mm cut, {} after Isolate", s1.pass.points.len(), keep.len(), grid, kept.len());
    Scan {
        name: s1.name.clone(),
        path: PathBuf::new(),
        pass: PassCloud { points: kept, views: Vec::new(), support: None },
        file_points: s1.file_points,
        import_s: 0.0,
        segment_s: 0.0,
    }
}

/// Markers of `from` and `to` that are the same sticker under `to <- from` = `t`.
fn match_markers(from: &[Marker], to: &[Marker], t: &Transform) -> Vec<(Vec3, Vec3, Vec3)> {
    let moved: Vec<Marker> = from.iter().map(|(c, n)| (t.transform_point3(*c), t.rotation * *n)).collect();
    let nearest = |c: Vec3, set: &[Marker]| set.iter().enumerate().map(|(k, m)| (m.0.distance(c), k)).fold((f32::INFINITY, usize::MAX), |a, b| if b.0 < a.0 { b } else { a });
    let mut out = Vec::new();
    for (i, (c, n)) in moved.iter().enumerate() {
        let (d, j) = nearest(*c, to);
        if d < MARKER_MATCH_MM && n.dot(to[j].1) > MARKER_MATCH_COS && nearest(to[j].0, &moved).1 == i {
            out.push((from[i].0, *c, to[j].0));
        }
    }
    out
}

/// `t` against the fit of the shared markers (Horn on the matches, matched again under the fit).
fn marker_agreement(from: &[Marker], to: &[Marker], t: &Transform, points: &[(Vec3, Vec3)]) -> Option<Agreement> {
    let first = match_markers(from, to, t);
    if first.len() < MIN_MARKER_MATCHES {
        return None;
    }
    let correction = horn(&first.iter().map(|(_, a, b)| (*a, *b)).collect::<Vec<_>>())?;
    let pairs: Vec<(Vec3, Vec3)> = match_markers(from, to, &compose(&correction, t)).iter().map(|(a, _, b)| (*a, *b)).collect();
    if pairs.len() < MIN_MARKER_MATCHES {
        return None;
    }
    let fit = horn(&pairs)?;
    Some(Agreement::between(t, &fit, &probe(points, 4000)))
}

#[test]
#[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA)"]
fn the_trimmed_rim_is_confirmed_by_the_seeded_reverse_icp() {
    let Some(files) = files() else {
        eprintln!("SCANCRAFT_ALIGN_DATA is not set; skipping");
        return;
    };
    let mut scans = Vec::new();
    for key in ["S1", "S2", "S3"] {
        let path = files.get(key).unwrap_or_else(|| panic!("no {key} in SCANCRAFT_ALIGN_DATA"));
        scans.push(load_scan(path, key, false).expect("load scan"));
    }
    let grid = scans.iter().flat_map(|s| s.pass.points.iter().map(|p| p.0.z)).fold(f32::INFINITY, f32::min);
    let s1 = trim_s1_rim(&scans[0], grid);
    let marker_sets: Vec<Vec<Marker>> = ["S1", "S2", "S3"].iter().map(|k| markers(&files[*k])).collect();
    // The app's failing order: S2 (reference), S3, S1.
    let ordered = vec![
        Scan { name: "S2".into(), path: PathBuf::new(), pass: scans[1].pass.clone(), file_points: scans[1].file_points, import_s: 0.0, segment_s: 0.0 },
        Scan { name: "S3".into(), path: PathBuf::new(), pass: scans[2].pass.clone(), file_points: scans[2].file_points, import_s: 0.0, segment_s: 0.0 },
        s1,
    ];
    let markers_ordered = vec![marker_sets[1].clone(), marker_sets[2].clone(), marker_sets[0].clone()];
    let outcome = align_scans(&ordered, &Options { reference: 0, ..Options::default() });
    for e in &outcome.graph.edges {
        eprintln!(
            "edge {} -> {}: {:?}, {:?}, consistency {:?}, agreement {:?}, reverse check {:?}, consistent {}",
            ordered[e.from].name, ordered[e.to].name, e.state, e.verdict, e.consistency, e.agreement, e.reverse_check, e.consistent
        );
    }
    for (k, name) in ["S2", "S3", "S1"].iter().enumerate() {
        match outcome.poses[k] {
            Some(p) => eprintln!("{name}: placed ({:?})", p.translation),
            None => eprintln!("{name}: NOT PLACED"),
        }
    }

    // Every scan placed; S1 in particular (before the fix it stayed unplaced).
    assert!(outcome.poses.iter().all(|p| p.is_some()), "unplaced: {:?}", (0..3).filter(|&k| outcome.poses[k].is_none()).map(|k| &ordered[k].name).collect::<Vec<_>>());

    // The edge the unseeded search used to leave unconfirmed: since 2026-12-06 (exact Kabsch for
    // the 3-point hypotheses, several fine starts per run) both unseeded directions find it
    // (measured 1.00 deg / 3.14 mm apart); either way it must be confirmed and placed.
    let edge = outcome.graph.edge(1, 2).expect("S3 <-> S1 measured");
    assert_eq!(edge.state, EdgeState::Tree, "S3 <-> S1: {:?} / {:?}", edge.state, edge.verdict);
    assert!(matches!(edge.consistency, Consistency::ReverseIcp | Consistency::BothDirections), "S3 <-> S1 consistency {:?}, agreement {:?}", edge.consistency, edge.agreement);
    assert!(edge.consistent);

    // S1's pose against the verified transform.
    let s2_to_s1 = merge_ply::matrix_from_rows(S2_TO_S1).expect("S2 -> S1");
    let expected_s1 = s2_to_s1.inverse(); // S2 <- S1
    let found = outcome.poses[2].expect("S1 placed");
    let rot = scancraft_align::rotation_angle(found.rotation, expected_s1.rotation).to_degrees();
    let disp = scancraft_align::displacement_on(&found, &expected_s1, &ordered[2].pass.points.iter().map(|p| p.0).collect::<Vec<_>>());
    eprintln!("S1 pose: {rot:.3} deg / {disp:.3} mm from the verified S2 <- S1");
    assert!(rot <= MAX_TRUTH_DEG && disp <= MAX_TRUTH_MM, "S1 placed {rot:.3} deg / {disp:.3} mm from the verified transform");

    // S1 <-> S3 against the shared markers.
    let s1_in_s2 = outcome.poses[2].expect("placed");
    let s3_in_s2 = outcome.poses[1].expect("placed");
    let s1_in_s3 = compose(&s3_in_s2.inverse(), &s1_in_s2); // S3 <- S1
    let Some(agree) = marker_agreement(&markers_ordered[2], &markers_ordered[1], &s1_in_s3, &ordered[2].pass.points) else {
        panic!("S1 and S3 share too few markers to judge the pose");
    };
    eprintln!("S1 <-> S3: {:.3} deg / {:.3} mm from the marker fit (limits {MAX_MARKER_DEG} deg / {MAX_MARKER_MM} mm)", agree.rotation_deg, agree.offset_mm);
    assert!(agree.within(MAX_MARKER_DEG, MAX_MARKER_MM), "S1 <-> S3 is {:.3} deg / {:.3} mm from its marker fit", agree.rotation_deg, agree.offset_mm);

    // The other two checks a triangle argument needs (review finding 4): the reference S2 is the
    // frame, so S3's own pose is checked against its verified transform, and S2 <-> S3 against
    // the markers the two inside scans share. If both hold, S1 <-> S3's agreement says something
    // about S1, not that S2 or S3 moved under it.
    let s3_verified = compose(&expected_s1, &scancraft_align::rigid(Quat::from_array(S3_TO_S1.0), Vec3::from(S3_TO_S1.1)));
    let s3_rot = scancraft_align::rotation_angle(s3_in_s2.rotation, s3_verified.rotation).to_degrees();
    let s3_disp = scancraft_align::displacement_on(&s3_in_s2, &s3_verified, &ordered[1].pass.points.iter().map(|p| p.0).collect::<Vec<_>>());
    eprintln!("S3 pose: {s3_rot:.3} deg / {s3_disp:.3} mm from the verified S2 <- S3 (limits {MAX_TRUTH_DEG} deg / {MAX_TRUTH_MM} mm)");
    assert!(s3_rot <= MAX_TRUTH_DEG && s3_disp <= MAX_TRUTH_MM, "S3 placed {s3_rot:.3} deg / {s3_disp:.3} mm from its verified transform");
    let Some(inside) = marker_agreement(&markers_ordered[0], &markers_ordered[1], &s3_in_s2.inverse(), &ordered[0].pass.points) else {
        panic!("S2 and S3 share too few markers to judge the pose");
    };
    eprintln!("S2 <-> S3: {:.3} deg / {:.3} mm from the marker fit (limits {MAX_MARKER_DEG} deg / {MAX_MARKER_MM} mm)", inside.rotation_deg, inside.offset_mm);
    assert!(inside.within(MAX_MARKER_DEG, MAX_MARKER_MM), "S2 <-> S3 is {:.3} deg / {:.3} mm from its marker fit", inside.rotation_deg, inside.offset_mm);

    // The same numbers before the re-fit (the alignment graph's own poses): the move is S1's, it
    // brings S1 <-> S3 towards the markers (measured 1.736 -> 0.756 mm, a pair the re-fit must
    // never make worse), and S3's pose did not shift under it (measured unchanged).
    let (Some(s1_graph), Some(s3_graph)) = (outcome.graph_poses[2], outcome.graph_poses[1]) else { panic!("the graph placed both") };
    let before = marker_agreement(&markers_ordered[2], &markers_ordered[1], &compose(&s3_graph.inverse(), &s1_graph), &ordered[2].pass.points)
        .expect("the graph's S1 <-> S3 shares the same markers");
    eprintln!("S1 <-> S3 before the re-fit: {:.3} deg / {:.3} mm from the marker fit", before.rotation_deg, before.offset_mm);
    assert!(agree.offset_mm <= before.offset_mm + 0.05 && agree.rotation_deg <= before.rotation_deg + 0.05, "the re-fit made S1 <-> S3 worse against the markers: {:.3} deg / {:.3} mm -> {:.3} deg / {:.3} mm", before.rotation_deg, before.offset_mm, agree.rotation_deg, agree.offset_mm);
    let s3_points: Vec<Vec3> = ordered[1].pass.points.iter().map(|p| p.0).collect();
    let s3_before = scancraft_align::rotation_angle(s3_graph.rotation, s3_verified.rotation).to_degrees();
    let s3_before_mm = scancraft_align::displacement_on(&s3_graph, &s3_verified, &s3_points);
    eprintln!("S3 pose before the re-fit: {s3_before:.3} deg / {s3_before_mm:.3} mm from the verified S2 <- S3");
    let s3_moved = scancraft_align::rotation_angle(s3_graph.rotation, s3_in_s2.rotation).to_degrees();
    let s3_moved_mm = scancraft_align::displacement_on(&s3_graph, &s3_in_s2, &s3_points);
    eprintln!("S3 moved by the joint refinement and the re-fit: {s3_moved:.3} deg / {s3_moved_mm:.3} mm");
    assert!(s3_moved <= 0.25 && s3_moved_mm <= 0.75, "S3 moved {s3_moved:.3} deg / {s3_moved_mm:.3} mm while S1 was re-fitted");
    assert!(s3_before <= MAX_TRUTH_DEG && s3_before_mm <= MAX_TRUTH_MM, "S3 before the re-fit: {s3_before:.3} deg / {s3_before_mm:.3} mm from its verified transform");
}
