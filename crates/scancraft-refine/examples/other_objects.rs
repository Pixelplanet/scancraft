//! The check on parts the tracking benchmark does not have, with made-up faults in the stored
//! poses: `other_objects [--frames N] [--part NAME] [--fault START] [--seed N] [--out FILE]`.
//!
//! 100 noisy depth images once round each part (bracket, block with one boss, smooth cylinder) are
//! stored at their true poses. Then only `KeyframeData.pose` is changed. Judged as the benchmark
//! does: a frame is wrong when it is more than 1 degree or 5 mm off at the anchor that makes the most
//! points right.

#[allow(dead_code)]
#[path = "../../scancraft-pipeline/examples/track_bench/noise.rs"]
mod noise;
#[path = "support/parts.rs"]
mod parts;

use glam::{DQuat, DVec3, Vec3};
use parts::Camera;
use rayon::prelude::*;
use scancraft_refine::math::Pose;
use scancraft_refine::{refine_pass_traced, Decision, Settings, Trace, Verdict};
use scancraft_slam::{Keyframe, KeyframeData, Tracker, TrackerConfig};
use scancraft_synth::sdf::Shape;
use serde_json::json;
use std::sync::atomic::AtomicBool;

const CENTRE: DVec3 = DVec3::new(0.0, 0.0, 28.0);

/// Error at the middle of the part would hide a turn: angle, and distance of the sensor positions.
fn off(got: &Pose, want: &Pose) -> (f64, f64) {
    (
        got.then(&want.inverse()).angle_deg(),
        got.t.distance(want.t),
    )
}

fn right(anchor: &Pose, frame: &KeyframeData, truth: &Pose) -> bool {
    let (deg, mm) = off(&anchor.then(&Pose::of(&frame.pose)), truth);
    !frame.discarded && deg <= 1.0 && mm <= 5.0
}

struct Score {
    wrong: f64,
    right_points: usize,
    worst: (f64, f64),
    surface_p95: f64,
    right: Vec<bool>,
}

/// The best-anchor rule of `track_bench --refine`.
fn score(frames: &[KeyframeData], truth: &[Pose], shape: &Shape) -> Score {
    let kept: Vec<usize> = (0..frames.len())
        .filter(|&i| !frames[i].discarded)
        .collect();
    let points = |a: &Pose| -> usize {
        kept.iter()
            .filter(|&&i| right(a, &frames[i], &truth[i]))
            .map(|&i| frames[i].points.len())
            .sum()
    };
    let tie = |i: usize| truth[i].then(&Pose::of(&frames[i].pose).inverse());
    let mut best = (0, f64::MAX, Pose::IDENTITY);
    for &i in &kept {
        let a = tie(i);
        let mut far: Vec<f64> = kept
            .iter()
            .map(|&j| off(&a.then(&Pose::of(&frames[j].pose)), &truth[j]).1)
            .collect();
        far.sort_by(f64::total_cmp);
        let (n, median) = (points(&a), far[far.len() / 2]);
        if n > best.0 || (n == best.0 && median < best.1) {
            best = (n, median, a);
        }
    }
    let mut anchor = best.2;
    let (mut q, mut t, mut n) = (DQuat::from_xyzw(0.0, 0.0, 0.0, 0.0), DVec3::ZERO, 0.0);
    for &i in kept
        .iter()
        .filter(|&&i| right(&anchor, &frames[i], &truth[i]))
    {
        let b = tie(i);
        q = q + if b.q.dot(anchor.q) < 0.0 { -b.q } else { b.q };
        t += b.t;
        n += 1.0;
    }
    let mean = Pose {
        q: q.normalize(),
        t: t / n,
    };
    if n > 0.0 && points(&mean) >= best.0 {
        anchor = mean;
    }
    let all: usize = kept.iter().map(|&i| frames[i].points.len()).sum();
    let errors: Vec<(f64, f64)> = kept
        .iter()
        .map(|&i| off(&anchor.then(&Pose::of(&frames[i].pose)), &truth[i]))
        .collect();
    let config = TrackerConfig {
        fusion_voxel_mm: 0.5,
        ..TrackerConfig::default()
    };
    let cloud = Tracker::from_keyframes(
        config,
        frames.iter().cloned().map(Keyframe::from_data).collect(),
    )
    .fused_points();
    let mut far: Vec<f64> = cloud
        .par_iter()
        .map(|p| {
            shape
                .sdf(anchor.apply(Vec3::from(p.position).as_dvec3()))
                .abs()
        })
        .collect();
    far.sort_by(f64::total_cmp);
    let right_points = points(&anchor);
    Score {
        wrong: 1.0 - right_points as f64 / all.max(1) as f64,
        right_points,
        worst: errors
            .iter()
            .fold((0.0, 0.0), |m, e| (m.0.max(e.0), m.1.max(e.1))),
        surface_p95: far.get(far.len() * 95 / 100).copied().unwrap_or(f64::NAN),
        right: (0..frames.len())
            .map(|i| right(&anchor, &frames[i], &truth[i]))
            .collect(),
    }
}

/// The faults: name, what is expected, and the change to frame `i` of `n`.
type Fault = (&'static str, &'static str, fn(usize, usize) -> Option<Pose>);

const FAULTS: [Fault; 6] = [
    ("none", "unchanged, or as good as before", |_, _| None),
    (
        "one frame 3 deg off",
        "that frame is put right or set aside",
        |i, n| (i == n / 2).then(|| parts::motion(CENTRE, 3.0, DVec3::ZERO)),
    ),
    (
        "40 % turned by 180 deg",
        "the group is set aside, or refused",
        |i, n| (i >= n * 6 / 10).then(|| parts::motion(CENTRE, 180.0, DVec3::ZERO)),
    ),
    (
        "a fifth shifted by 3 mm / 1 deg",
        "the group is put right or set aside",
        |i, n| {
            (n / 2..n * 7 / 10)
                .contains(&i)
                .then(|| parts::motion(CENTRE, 1.0, DVec3::new(2.0, -2.0, 1.0)))
        },
    ),
    ("drift of 0.02 deg per frame", "drift taken out", |i, _| {
        Some(parts::motion(CENTRE, 0.02 * i as f64, DVec3::ZERO))
    }),
    (
        "two groups without shared surface",
        "both kept, one of them not checked",
        |_, _| None,
    ),
];

fn main() {
    let (mut n, mut only, mut fault_only, mut seed, mut out) =
        (100usize, None, None::<String>, 1u64, None);
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let v = it.next().unwrap_or_else(|| panic!("{a} needs a value"));
        match a.as_str() {
            "--frames" => n = v.parse().expect("a number"),
            "--fault" => fault_only = Some(v),
            "--part" => only = Some(v),
            "--seed" => seed = v.parse().expect("a number"),
            "--out" => out = Some(v),
            _ => panic!("unknown option {a}"),
        }
    }
    let mut results = Vec::new();
    for (name, shape) in [
        ("bracket", parts::bracket()),
        ("block", parts::block_with_boss()),
        ("cylinder", parts::cylinder()),
    ] {
        if only.as_ref().is_some_and(|o| o != name) {
            continue;
        }
        // Once round and 30 degrees more, the height swaying as by hand.
        let truth: Vec<Pose> = (0..n)
            .map(|i| {
                let t = i as f64 / n as f64;
                parts::orbit(CENTRE, 300.0, 390.0 * t, 32.0 + 8.0 * (t * 17.0).sin())
            })
            .collect();
        let frames: Vec<KeyframeData> = truth
            .iter()
            .enumerate()
            .map(|(i, pose)| {
                let mut d = parts::depth(&|p| shape.sdf(p), pose, Camera::FULL);
                noise::noisy_depth(&mut d, noise::seed_for(seed, name), i as u64);
                parts::store(i as u64, &d, pose, 4)
            })
            .collect();
        for (fault, expected, change) in FAULTS {
            if fault_only
                .as_ref()
                .is_some_and(|o| !fault.starts_with(o.as_str()))
            {
                continue;
            }
            let mut frames = frames.clone();
            let mut truth = truth.clone();
            if fault.starts_with("two groups") {
                // Only two opposite views of 50 degrees each are left.
                let keep = |i: usize| {
                    let deg = 390.0 * i as f64 / n as f64;
                    (0.0..50.0).contains(&deg) || (180.0..230.0).contains(&deg)
                };
                let kept: Vec<usize> = (0..n).filter(|&i| keep(i)).collect();
                frames = kept.iter().map(|&i| frames[i].clone()).collect();
                truth = kept.iter().map(|&i| truth[i]).collect();
            }
            let count = frames.len();
            for (i, f) in frames.iter_mut().enumerate() {
                if let Some(m) = change(i, count) {
                    parts::put(f, &m.then(&truth[i]));
                }
            }
            let start = std::time::Instant::now();
            let mut trace = Trace::default();
            trace.live = std::env::var_os("TRACE").is_some();
            let report = refine_pass_traced(
                &parts::stored(&frames),
                &Settings::default(),
                &AtomicBool::new(false),
                &mut trace,
            )
            .expect("not cancelled");
            let seconds = start.elapsed().as_secs_f64();
            let after = report.apply(&frames);
            let (b, a) = (
                score(&frames, &truth, &shape),
                score(&after, &truth, &shape),
            );
            let aside = report.set_aside.iter().filter(|s| **s).count();
            let spoiled = (0..count)
                .filter(|&i| {
                    let (deg, mm) = off(&Pose::of(&after[i].pose), &Pose::of(&frames[i].pose));
                    b.right[i] && !after[i].discarded && !a.right[i] && (deg > 0.3 || mm > 2.0)
                })
                .count();
            if std::env::var_os("TRACE").is_some() {
                // How far each frame's surface lies from its true place, mm.
                let first = truth[0].then(&Pose::of(&after[0].pose).inverse());
                let far: Vec<String> = (0..count)
                    .map(|i| {
                        let x = first
                            .then(&Pose::of(&after[i].pose))
                            .then(&truth[i].inverse())
                            .small_of(CENTRE);
                        format!(
                            "{i}:{:.2}/{:.2}",
                            DVec3::new(x[0], x[1], x[2]).length() * 30.0,
                            DVec3::new(x[3], x[4], x[5]).length()
                        )
                    })
                    .collect();
                eprintln!("turn / shift on the surface: {}", far.join(" "));
            }
            let open = report
                .groups
                .iter()
                .filter(|g| matches!(g.verdict, Verdict::NotChecked(_)))
                .map(|g| g.frames.len())
                .sum::<usize>();
            let decision = match &report.decision {
                Decision::Unchanged(why) => format!("unchanged: {why}"),
                Decision::Changed => format!(
                    "changed (poses {}, {aside} set aside)",
                    if report.moved {
                        "improved"
                    } else {
                        "as stored"
                    }
                ),
            };
            println!("{name:<9} {fault:<34} {seconds:4.1} s  wrong {:5.1} > {:5.1} %  worst {:6.2}/{:6.1} > {:6.2}/{:6.1}  p95 {:.2} > {:.2}  right points {:.0} %  not checked {open}  spoiled {spoiled}  {decision}", b.wrong * 100.0, a.wrong * 100.0, b.worst.0, b.worst.1, a.worst.0, a.worst.1, b.surface_p95, a.surface_p95, 100.0 * a.right_points as f64 / b.right_points.max(1) as f64);
            results.push(json!({ "part": name, "fault": fault, "expected": expected, "decision": decision, "seconds": seconds, "wrong": [b.wrong, a.wrong], "worst_deg": [b.worst.0, a.worst.0], "worst_mm": [b.worst.1, a.worst.1], "surface_p95_mm": [b.surface_p95, a.surface_p95], "right_points": [b.right_points, a.right_points], "set_aside": aside, "not_checked": open, "spoiled": spoiled, "free": report.free }));
        }
    }
    if let Some(out) = out {
        std::fs::write(
            &out,
            serde_json::to_string_pretty(&results).expect("plain JSON"),
        )
        .expect("cannot write the results");
    }
}
