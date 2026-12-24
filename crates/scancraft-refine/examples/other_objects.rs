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
#[path = "support/score.rs"]
mod score;

use glam::DVec3;
use parts::Camera;
use scancraft_refine::math::Pose;
use scancraft_refine::{refine_pass_traced, Decision, Settings, Trace, Verdict};
use scancraft_slam::KeyframeData;
use score::{off, score};
use serde_json::json;
use std::sync::atomic::AtomicBool;

const CENTRE: DVec3 = DVec3::new(0.0, 0.0, 28.0);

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
                score(&frames, &truth, Some(&shape)),
                score(&after, &truth, Some(&shape)),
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
