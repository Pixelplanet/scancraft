//! Passes built to break the check: `hard_passes [--only START] [--seed N] [--surface yes] [--out FILE]`.
//!
//! Gaps between two sides of a part, a wrong first frame, jumps, passes of a few frames, parts
//! without shape, and good short passes. Made as in `other_objects`: noisy depth images stored at
//! their true poses, then only the poses are changed. One line per pass, and at the end how many
//! passes got worse.

#[allow(dead_code)]
#[path = "../../scancraft-pipeline/examples/track_bench/noise.rs"]
mod noise;
#[path = "support/parts.rs"]
mod parts;
#[path = "support/score.rs"]
mod score;

use glam::DVec3;
use parts::{motion, orbit, Camera};
use scancraft_refine::math::Pose;
use scancraft_refine::{refine_pass_traced, Decision, Settings, Trace, Verdict};
use scancraft_slam::KeyframeData;
use scancraft_synth::sdf::Shape;
use score::{off, score};
use serde_json::json;
use std::collections::HashMap;
use std::sync::atomic::AtomicBool;

const CENTRE: DVec3 = DVec3::new(0.0, 0.0, 28.0);
/// Turn between two neighbouring frames of a pass once round, degrees.
const STEP: f64 = 3.9;
const HALF: Camera = Camera {
    width: 320,
    height: 256,
};

struct Case {
    name: String,
    part: &'static str,
    camera: Camera,
    truth: Vec<Pose>,
    stored: Vec<Pose>,
}

/// Frame `i` of a hand-held round trip.
fn ring(i: usize) -> Pose {
    let t = i as f64 / 100.0;
    orbit(
        CENTRE,
        300.0,
        STEP * i as f64,
        32.0 + 8.0 * (t * 17.0).sin(),
    )
}

fn turned(deg: f64) -> Pose {
    motion(CENTRE, deg, DVec3::ZERO)
}

/// Even random numbers in -1..1.
fn noise_of(state: &mut u64) -> f64 {
    *state = state
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    (*state >> 33) as f64 / (1u64 << 31) as f64 * 2.0 - 1.0
}

fn cases(seed: u64) -> Vec<Case> {
    let mut all = Vec::new();
    let mut add = |name: String,
                   part: &'static str,
                   camera: Camera,
                   truth: Vec<Pose>,
                   fault: &mut dyn FnMut(usize) -> Pose| {
        let stored = (truth.iter().enumerate())
            .map(|(i, t)| fault(i).then(t))
            .collect();
        all.push(Case {
            name,
            part,
            camera,
            truth,
            stored,
        });
    };
    // The first side drifts, or its first frame is wrong; then a gap and 14 frames that fit it.
    for (part, camera, tag) in [
        ("bracket", Camera::FULL, ""),
        ("block", Camera::FULL, ""),
        ("block", HALF, " half"),
    ] {
        for gap in [8, 12, 16, 20, 24, 30, 36, 48] {
            let truth = || -> Vec<Pose> { (0..26).chain(25 + gap..39 + gap).map(ring).collect() };
            let deg = gap as f64 * STEP;
            for drift in [1.5, 2.0, 3.0] {
                add(
                    format!("gap {deg:.0} drift {drift}{tag}"),
                    part,
                    camera,
                    truth(),
                    &mut |i| turned(drift * i.min(25) as f64 / 25.0),
                );
            }
            add(
                format!("gap {deg:.0} first 3{tag}"),
                part,
                camera,
                truth(),
                &mut |i| turned(if i == 0 { 3.0 } else { 0.0 }),
            );
            // The first side jumps half-way; the other was stored against its first half. Only where
            // the two share surface (a gap of 31 or 187 degrees) can that be told; elsewhere the
            // other side follows the frame before it, which is wrong here.
            add(
                format!("gap {deg:.0} half-way 10{tag}"),
                part,
                camera,
                truth(),
                &mut |i| turned(if (13..26).contains(&i) { 10.0 } else { 0.0 }),
            );
        }
    }
    // A few frames from each of a few sides.
    for (sides, each) in [(4, 4), (4, 5), (3, 5), (4, 3), (5, 4), (3, 7), (2, 8)] {
        for deg in [0.3, 1.0] {
            let truth = (0..sides * each)
                .map(|k| ring(k / each * 92 / sides + k % each))
                .collect();
            add(
                format!("sides {sides}x{each} off {deg}"),
                "bracket",
                Camera::FULL,
                truth,
                &mut |i| turned(if i % each == 1 { deg } else { 0.0 }),
            );
        }
    }
    for part in ["bracket", "block"] {
        let round = || -> Vec<Pose> { (0..100).map(ring).collect() };
        for at in [20, 35, 50, 65, 80] {
            add(
                format!("jump 20 at {at}"),
                part,
                Camera::FULL,
                round(),
                &mut |i| turned(if i >= at { 20.0 } else { 0.0 }),
            );
        }
        for deg in [2.0, 3.0] {
            for (what, at) in [("first", 0), ("last", 99)] {
                add(
                    format!("{what} frame {deg}"),
                    part,
                    Camera::FULL,
                    round(),
                    &mut |i| turned(if i == at { deg } else { 0.0 }),
                );
            }
        }
    }
    // The same on passes that do not close, and with fewer frames farther apart.
    for part in ["bracket", "block"] {
        for at in [8, 14, 20, 26, 32] {
            add(
                format!("open jump 20 at {at}"),
                part,
                Camera::FULL,
                (0..40).map(ring).collect(),
                &mut |i| turned(if i >= at { 20.0 } else { 0.0 }),
            );
            add(
                format!("sparse jump 20 at {at}"),
                part,
                Camera::FULL,
                (0..50).map(|i| ring(2 * i)).collect(),
                &mut |i| turned(if i >= at { 20.0 } else { 0.0 }),
            );
            add(
                format!("open slip at {at}"),
                part,
                Camera::FULL,
                (0..40).map(ring).collect(),
                &mut |i| motion(CENTRE, 0.0, DVec3::X * if i >= at { 6.0 } else { 0.0 }),
            );
        }
        for (what, at) in [("first", 0), ("second", 1), ("last", 49)] {
            add(
                format!("sparse {what} frame 2.5"),
                part,
                Camera::FULL,
                (0..50).map(|i| ring(2 * i)).collect(),
                &mut |i| turned(if i == at { 2.5 } else { 0.0 }),
            );
        }
        // The far side was stored against the first frames, not against those before the gap.
        for first in [70, 74, 78, 82] {
            for drift in [2.0, 3.0] {
                add(
                    format!("back at {first} drift {drift}"),
                    part,
                    Camera::FULL,
                    (0..26).chain(first..first + 14).map(ring).collect(),
                    &mut |i| turned(if i < 26 { drift * i as f64 / 25.0 } else { 0.0 }),
                );
            }
        }
    }
    // Nothing holds these. Stored poses slide or turn slowly.
    for (up, distance) in [
        (80.0, 200.0),
        (80.0, 250.0),
        (80.0, 300.0),
        (80.0, 400.0),
        (65.0, 200.0),
        (65.0, 250.0),
        (65.0, 300.0),
        (65.0, 400.0),
        (50.0, 200.0),
        (50.0, 250.0),
        (50.0, 300.0),
        (50.0, 400.0),
    ] {
        let truth: Vec<Pose> = (0..40)
            .map(|i| orbit(DVec3::ZERO, distance, i as f64, up))
            .collect();
        add(
            format!("free plate {up}/{distance}"),
            "plate",
            Camera::FULL,
            truth,
            &mut |i| motion(DVec3::ZERO, 0.0, DVec3::X * (6.0 * i as f64 / 39.0)),
        );
    }
    for (part, distance, drift) in [
        ("ball", 200.0, 0.1),
        ("ball", 200.0, 0.3),
        ("ball", 250.0, 0.1),
        ("ball", 250.0, 0.3),
        ("ball", 300.0, 0.1),
        ("ball", 300.0, 0.3),
        ("ball", 400.0, 0.1),
        ("ball", 400.0, 0.3),
        ("cylinder", 220.0, 0.1),
        ("cylinder", 300.0, 0.3),
    ] {
        let truth: Vec<Pose> = (0..60)
            .map(|i| orbit(CENTRE, distance, STEP * i as f64, 35.0))
            .collect();
        add(
            format!("free {part} {distance} drift {drift}"),
            part,
            Camera::FULL,
            truth,
            &mut |i| turned(drift * i as f64),
        );
    }
    // Good short passes: every frame within 0.05 degrees of its place.
    let mut state = seed;
    for part in ["bracket", "block"] {
        for k in 0..10 {
            let first = k * 7;
            let truth: Vec<Pose> = (first..first + 24 + k % 3 * 4).map(ring).collect();
            let poses = truth.clone();
            add(
                format!("good short {k}"),
                part,
                Camera::FULL,
                truth,
                &mut |i| {
                    let x = std::array::from_fn(|c| {
                        noise_of(&mut state) * if c < 3 { 0.0005 } else { 0.1 }
                    });
                    Pose::small(&x, poses[i].t)
                },
            );
        }
    }
    // For the time it takes.
    add(
        "long 600 drift 3".into(),
        "bracket",
        Camera::FULL,
        (0..600)
            .map(|i| orbit(CENTRE, 300.0, 0.65 * i as f64, 32.0))
            .collect(),
        &mut |i| turned(i as f64 / 200.0),
    );
    all
}

fn shape(part: &str) -> Shape {
    match part {
        "bracket" => parts::bracket(),
        "block" => parts::block_with_boss(),
        "cylinder" => parts::cylinder(),
        "ball" => parts::ball(),
        _ => parts::plate(),
    }
}

fn main() {
    let (mut only, mut seed, mut surface, mut out) = (String::new(), 1u64, false, None);
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let v = it.next().unwrap_or_else(|| panic!("{a} needs a value"));
        match a.as_str() {
            "--only" => only = v,
            "--seed" => seed = v.parse().expect("a number"),
            "--surface" => surface = v == "yes",
            "--out" => out = Some(v),
            _ => panic!("unknown option {a}"),
        }
    }
    // The same picture is used by many passes.
    let mut pictures: HashMap<String, KeyframeData> = HashMap::new();
    let mut results = Vec::new();
    let mut worse = 0;
    for case in cases(seed) {
        let label = format!("{} {}", case.part, case.name);
        if !only.is_empty() && !only.split(',').any(|o| label.contains(o)) {
            continue;
        }
        let shape = shape(case.part);
        let frames: Vec<KeyframeData> = (case.truth.iter().zip(&case.stored).enumerate())
            .map(|(i, (truth, stored))| {
                let key = format!("{} {:?} {truth:?}", case.part, case.camera);
                let id = pictures.len() as u64;
                let mut f = pictures
                    .entry(key)
                    .or_insert_with(|| {
                        let mut d = parts::depth(&|p| shape.sdf(p), truth, case.camera);
                        noise::noisy_depth(&mut d, noise::seed_for(seed, case.part), id);
                        parts::store(id, &d, truth, 4 * case.camera.width / 640)
                    })
                    .clone();
                f.id = i as u64;
                parts::put(&mut f, stored);
                f
            })
            .collect();
        let start = std::time::Instant::now();
        let mut trace = Trace::default();
        trace.live = std::env::var_os("TRACE").is_some();
        let found = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            refine_pass_traced(
                &parts::stored(&frames),
                &Settings::default(),
                &AtomicBool::new(false),
                &mut trace,
            )
        }));
        let seconds = start.elapsed().as_secs_f64();
        let Ok(Ok(report)) = found else {
            println!("{label:<34} CRASHED");
            worse += 1;
            continue;
        };
        let after = report.apply(&frames);
        let shape = surface.then_some(&shape);
        let (b, a) = (
            score(&frames, &case.truth, shape),
            score(&after, &case.truth, shape),
        );
        let count = frames.len();
        let aside = report.set_aside.iter().filter(|s| **s).count();
        let good_lost = (0..count)
            .filter(|&i| b.right[i] && report.set_aside[i])
            .count();
        let spoiled = (0..count)
            .filter(|&i| {
                let (deg, mm) = off(&Pose::of(&after[i].pose), &Pose::of(&frames[i].pose));
                b.right[i] && !after[i].discarded && !a.right[i] && (deg > 0.3 || mm > 2.0)
            })
            .count();
        let open: usize = (report.groups.iter())
            .filter(|g| matches!(g.verdict, Verdict::NotChecked(_)))
            .map(|g| g.frames.len())
            .sum();
        let changed = report.decision == Decision::Changed;
        let decision = match &report.decision {
            Decision::Unchanged(why) => why.split([':', '.']).next().unwrap_or("").to_string(),
            Decision::Changed if report.moved => "moved".into(),
            Decision::Changed => "set aside only".into(),
        };
        let mut faults = Vec::new();
        if changed && a.wrong > b.wrong + 1e-9 {
            faults.push("MORE WRONG");
        }
        if spoiled > 0 {
            faults.push("SPOILED");
        }
        if good_lost > 0 && a.right_points < b.right_points {
            faults.push("RIGHT FRAMES LOST");
        }
        if changed
            && b.wrong == 0.0
            && (a.worst.0 > b.worst.0 + 0.05 || a.worst.1 > b.worst.1 + 0.5)
        {
            faults.push("GOOD PASS WORSE");
        }
        if case.name.starts_with("free")
            && !matches!(&report.decision, Decision::Unchanged(why) if why.contains("does not hold") || why.contains("Too few"))
        {
            faults.push("NOT REFUSED");
        }
        worse += usize::from(!faults.is_empty());
        println!("{label:<34} n {count:3} {seconds:4.1} s  wrong {:5.1} > {:5.1}  worst {:6.2}/{:5.1} > {:6.2}/{:5.1}  p95 {:.2} > {:.2}  aside {aside} open {open}  {decision}  {}", b.wrong * 100.0, a.wrong * 100.0, b.worst.0, b.worst.1, a.worst.0, a.worst.1, b.surface_p95, a.surface_p95, faults.join(", "));
        results.push(json!({ "pass": label, "frames": count, "decision": decision, "seconds": seconds, "wrong": [b.wrong, a.wrong], "worst_deg": [b.worst.0, a.worst.0], "worst_mm": [b.worst.1, a.worst.1], "surface_p95_mm": [b.surface_p95, a.surface_p95], "set_aside": aside, "not_checked": open, "faults": faults }));
    }
    println!("{worse} passes with a fault");
    if let Some(out) = out {
        let text = serde_json::to_string_pretty(&results).expect("plain JSON");
        std::fs::write(&out, text).expect("cannot write the results");
    }
}
