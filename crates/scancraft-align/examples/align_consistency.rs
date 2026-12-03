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

#[path = "revo_cases/mod.rs"]
mod revo_cases;

use std::path::PathBuf;

use scancraft_align::{align_robust, compose, RobustConfig};
use scancraft_core::Transform;

use revo_cases::{marker_agreement, merge_ply, pose_errors, truth, variant_passes, Marker};


/// Align All on (S2, S3, S1) with S2 as the reference, then the placements against markers and
/// truth.
fn graph_report(variant: &str) {
    let s1_s2_s3 = variant_passes(variant);
    // S2, S3, S1.
    let passes = vec![s1_s2_s3[1].clone(), s1_s2_s3[2].clone(), s1_s2_s3[0].clone()];
    let names = ["S2", "S3", "S1"];
    let files = revo_cases::files();
    let marker_files: Vec<Vec<Marker>> = ["S2", "S3", "S1"].iter().map(|k| revo_cases::markers(&files[*k])).collect();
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
    eprintln!("weakly held (re-fit against the union moved it): {:?}", (0..3).filter_map(|k| outcome.weak[k].map(|mm| format!("{} {mm:.3} mm", names[k]))).collect::<Vec<_>>());
    {
        let (s2_to_s1, s3_to_s1) = truth();
        let a = marker_agreement(&marker_files[1], &marker_files[2], &s3_to_s1, &passes[1].points);
        eprintln!("markers S3 -> S1 under the built-in truth: {:?}", a);
        for (k, expected) in [(1usize, compose(&s2_to_s1.inverse(), &s3_to_s1)), (2, s2_to_s1.inverse())] {
            if let (Some(p), true) = (outcome.graph_poses[k], true) {
                let (r, d) = pose_errors(&p, &expected, &passes[k].points);
                eprintln!("{} at the graph pose: {r:.3} deg / {d:.3} mm from the built-in truth", names[k]);
            }
        }
    }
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
