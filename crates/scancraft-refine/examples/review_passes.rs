//! Reproduces the review cases of 2026-12-25 against `scancraft-refine`:
//! `review_passes [--parts block|brick] [--passes twice|gap] [--faults sym|jumpturn|fifthturn|driftturn] [--seed N]`
//!
//! Env: `SPARSE=N` zeroes N % of the depth pixels (seeded xorshift) before building the
//! free-space view (`FreeSpaceView::from_depth(&copy, 4)`), `BOTH=1` also stores the points from
//! the dropped image, `GROUPS=1` lists the groups, `TRACE=1` prints the trace. One line per pass:
//! wrong share before and after, frames set aside (right ones among them), not checked, the
//! decision and the summary sentence.

#[allow(dead_code)]
#[path = "../../scancraft-pipeline/examples/track_bench/noise.rs"]
mod noise;
#[path = "support/parts.rs"]
mod parts;
#[path = "support/score.rs"]
mod score;

use glam::DVec3;
use parts::{motion, orbit, put, store, Camera};
use scancraft_core::DepthMap;
use scancraft_refine::math::Pose;
use scancraft_refine::{refine_pass_traced, Decision, Settings, Trace, Verdict};
use scancraft_slam::{FreeSpaceView, KeyframeData};
use scancraft_synth::sdf::Shape;
use score::score;
use std::collections::HashMap;
use std::sync::atomic::AtomicBool;

const CENTRE: DVec3 = DVec3::new(0.0, 0.0, 28.0);

fn shape(part: &str) -> Shape {
    match part {
        "brick" => parts::brick(),
        _ => parts::block_with_boss(),
    }
}

/// Frame `i` of the pass: 3.7 degrees a step, so 200 frames are two turns.
fn ring(i: usize) -> Pose {
    orbit(
        CENTRE,
        300.0,
        3.7 * i as f64,
        32.0 + 8.0 * (i as f64 * 0.17).sin(),
    )
}

fn turned(deg: f64) -> Pose {
    motion(DVec3::ZERO, deg, DVec3::ZERO)
}

/// The fault of stored frame `i` of `n`.
fn fault(name: &str, i: usize, n: usize) -> Pose {
    match name {
        // The last 60 of 200 frames stand turned 90 degrees: on the 4-fold block only the boss tells.
        "sym" => turned(if i + 60 >= n { 90.0 } else { 0.0 }),
        "jumpturn" => turned(if i * 2 >= n { 90.0 } else { 0.0 }),
        "fifthturn" => turned(if i * 2 >= n { 72.0 } else { 0.0 }),
        "driftturn" => turned(if i * 2 >= n { 1.5 * (i - n / 2) as f64 } else { 0.0 }),
        _ => Pose::IDENTITY,
    }
}

/// The noisy depth image of place `k`, cached: every pass of the same part shares them.
fn picture<S: Fn(DVec3) -> f64 + Sync>(
    cache: &mut HashMap<usize, DepthMap>,
    scene: &S,
    part: &str,
    seed: u64,
    k: usize,
) -> DepthMap {
    cache
        .entry(k)
        .or_insert_with(|| {
            let mut d = parts::depth(scene, &ring(k), Camera::FULL);
            noise::noisy_depth(&mut d, noise::seed_for(seed, part), k as u64);
            d
        })
        .clone()
}

fn main() {
    let (mut part, mut passes, mut faults, mut seed) =
        ("block".to_string(), "twice".to_string(), "sym".to_string(), 11u64);
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let v = it.next().unwrap_or_else(|| panic!("{a} needs a value"));
        match a.as_str() {
            "--parts" => part = v,
            "--passes" => passes = v,
            "--faults" => faults = v,
            "--seed" => seed = v.parse().expect("a number"),
            _ => panic!("unknown option {a}"),
        }
    }
    let sparse: u64 = std::env::var("SPARSE")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    let both = std::env::var_os("BOTH").is_some();
    let shape = shape(&part);
    let scene = move |q: DVec3| shape.sdf(q);
    let mut cache: HashMap<usize, DepthMap> = HashMap::new();
    for pass in passes.split(',') {
        for fault_name in faults.split(',') {
            let places: Vec<usize> = match pass {
                "gap" => (0..100).chain(140..240).collect(),
                _ => (0..200).collect(),
            };
            let n = places.len();
            let truth: Vec<Pose> = places.iter().map(|&k| ring(k)).collect();
            let frames: Vec<KeyframeData> = (0..n)
                .map(|i| {
                    let d = picture(&mut cache, &scene, &part, seed, places[i]);
                    let mut f = if sparse > 0 {
                        // Copy the depth image, zero SPARSE % of its pixels, rebuild from the copy.
                        let mut d2 = DepthMap::new(d.width, d.height, d.scale_mm, d.data.clone())
                            .with_intrinsics(d.intrinsics.expect("intrinsics"));
                        let mut s = (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
                        for raw in &mut d2.data {
                            s ^= s << 13;
                            s ^= s >> 7;
                            s ^= s << 17;
                            if *raw != 0 && (s % 100) < sparse {
                                *raw = 0;
                            }
                        }
                        if both {
                            store(i as u64, &d2, &truth[i], 4)
                        } else {
                            let mut f = store(i as u64, &d, &truth[i], 4);
                            f.view = FreeSpaceView::from_depth(&d2, 4);
                            f
                        }
                    } else {
                        store(i as u64, &d, &truth[i], 4)
                    };
                    f.id = i as u64;
                    put(&mut f, &fault(fault_name, i, n).then(&truth[i]));
                    f
                })
                .collect();
            let label = format!(
                "{part} {pass} {fault_name} seed {seed} sparse {sparse}{}",
                if both { " both" } else { "" }
            );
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
            let (b, a) = (score(&frames, &truth, None), score(&after, &truth, None));
            let frame_wrong = |s: &score::Score, fr: &[KeyframeData]| {
                let kept: Vec<usize> = (0..fr.len()).filter(|&i| !fr[i].discarded).collect();
                kept.iter().filter(|&&i| !s.right[i]).count() as f64 / kept.len().max(1) as f64
            };
            let aside = report.set_aside.iter().filter(|s| **s).count();
            let right_aside = (0..n).filter(|&i| b.right[i] && report.set_aside[i]).count();
            let open: usize = report
                .groups
                .iter()
                .filter(|g| matches!(g.verdict, Verdict::NotChecked(_)))
                .map(|g| g.frames.len())
                .sum();
            let decision = match &report.decision {
                Decision::Unchanged(why) => {
                    format!("UNCHANGED: {}", why.split([':', '.']).next().unwrap_or(""))
                }
                Decision::Changed if report.moved => "changed+moved".into(),
                Decision::Changed => "changed aside-only".into(),
            };
            println!(
                "{label:<52} n {n:3} {seconds:5.1}s wrong {:5.1}>{:5.1} frames {:5.1}>{:5.1} aside {aside} (right {right_aside}) open {open:3}  {decision}",
                b.wrong * 100.0,
                a.wrong * 100.0,
                frame_wrong(&b, &frames) * 100.0,
                frame_wrong(&a, &after) * 100.0,
            );
            println!("    summary: {}", report.summary());
            for line in &report.free {
                println!("    free: {line}");
            }
            if std::env::var_os("GROUPS").is_some() {
                for g in &report.groups {
                    println!(
                        "    group {:4} frames {}..{} {:?}",
                        g.frames.len(),
                        g.frames[0],
                        g.frames[g.frames.len() - 1],
                        g.verdict
                    );
                }
            }
        }
    }
}
