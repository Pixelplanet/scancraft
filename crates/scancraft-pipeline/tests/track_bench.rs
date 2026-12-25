//! Tests of the tracking benchmark (`examples/track_bench`): its noise, its metrics and its case
//! list, plus short passes end to end. How each test was seen to fail:
//! `docs/reports/2026-12-22-tracking-benchmark.md`.

#[allow(dead_code)]
#[path = "../examples/track_bench/cases.rs"]
mod cases;
#[allow(dead_code)]
#[path = "../examples/track_bench/metrics.rs"]
mod metrics;
#[allow(dead_code)]
#[path = "../examples/track_bench/noise.rs"]
mod noise;

use cases::{Case, Fault, Group, Motion, RunSettings, Scene, Track};
use glam::{DQuat, DVec3, Vec3};
use metrics::{Anchor, Outcome, PassRun, Pose, Shape, Stored};
use scancraft_core::{DepthMap, PinholeIntrinsics, SensorFrame, Transform};
use serde_json::Value;
use std::collections::HashSet;
use std::sync::OnceLock;

/// Renders the pass's distinct frames on all cores.
fn render(motion: &Motion) -> (Group, Vec<SensorFrame>) {
    let group = Group::new(motion.group, std::slice::from_ref(motion));
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let mut frames: Vec<Option<SensorFrame>> = (0..group.len()).map(|_| None).collect();
    let share = frames.len().div_ceil(threads);
    std::thread::scope(|scope| {
        for (t, part) in frames.chunks_mut(share).enumerate() {
            let group = &group;
            scope.spawn(move || {
                part.iter_mut()
                    .enumerate()
                    .for_each(|(i, f)| *f = Some(group.render(t * share + i)))
            });
        }
    });
    (group, frames.into_iter().flatten().collect())
}

/// The first 40 frames of `table-normal`, shared by the end-to-end tests.
fn short_table() -> Scene<'static> {
    static DATA: OnceLock<(Motion, Group, Vec<SensorFrame>)> = OnceLock::new();
    let (motion, group, frames) = DATA.get_or_init(|| {
        let mut motion = cases::motion("table-normal");
        motion.sources.truncate(40);
        let (group, frames) = render(&motion);
        (motion, group, frames)
    });
    Scene::new(
        motion,
        group
            .order(motion.name)
            .iter()
            .map(|&i| &frames[i])
            .collect(),
    )
}

fn number(metrics: &Value, name: &str) -> f64 {
    metrics[name]
        .as_f64()
        .unwrap_or_else(|| panic!("{name} is {}", metrics[name]))
}

// ------------------------------------------------------------------------------------- shape

/// A clean frame at its true pose lies on the exact shape.
#[test]
fn clean_frames_lie_on_the_exact_shape() {
    let mut worst = std::collections::BTreeMap::new();
    for name in ["table-normal", "hand-normal", "vase"] {
        let mut motion = cases::motion(name);
        motion.sources = [1, 60, 130].into();
        let (group, frames) = render(&motion);
        let scene = Scene::new(
            &motion,
            group.order(name).iter().map(|&i| &frames[i]).collect(),
        );
        let shape = motion.shape();
        let mut by_part = vec![Vec::new(); metrics::PARTS.len()];
        for p in (0..3)
            .flat_map(|k| scene.clean_points(k, 1))
            .filter(|p| !(motion.is_turntable() && metrics::is_scenery(*p)))
        {
            let (part, d) = shape.nearest_part(p);
            by_part[part].push(d);
        }
        for (part, mut d) in metrics::PARTS.into_iter().zip(by_part) {
            if shape == Shape::SmoothVase && (part == "canister" || part == "block") {
                assert!(d.is_empty());
                continue;
            }
            assert!(
                d.len() > 2000,
                "{name}: only {} points on the {part}",
                d.len()
            );
            d.sort_by(f64::total_cmp);
            let p99 = d[d.len() * 99 / 100];
            let entry = worst.entry(part).or_insert(0.0f64);
            *entry = entry.max(p99);
        }
    }
    println!("p99 distance to the shape, mm: {worst:.3?}");
    for (part, p99) in worst {
        let limit = if part == "vase" { 0.25 } else { 0.06 };
        assert!(p99 <= limit, "{part}: p99 {p99:.3} mm, limit {limit}");
    }
}

// ------------------------------------------------------------------------------------- noise

fn plane(z_mm: f32) -> DepthMap {
    let (w, h) = (640u32, 512u32);
    let mut d = DepthMap::new(w, h, 0.1, vec![(z_mm * 10.0) as u16; (w * h) as usize]);
    d.intrinsics = Some(PinholeIntrinsics {
        fx: 654.8,
        fy: 654.8,
        cx: 320.0,
        cy: 256.0,
    });
    d
}

/// Seen head-on the depth noise has the measured size at every place of the interpolation grid,
/// and neighbouring pixels err together.
#[test]
fn depth_noise_has_the_measured_size_and_is_correlated() {
    let (w, z) = (640usize, 300.0f64);
    // The middle of the image, where the view is within 10 degrees of head-on.
    let window = || (170..342usize).flat_map(|y| (234..406usize).map(move |x| (x, y)));
    let mut by_place = vec![Vec::new(); 16];
    let mut products = [0.0f64; 2];
    let mut squares = 0.0f64;
    for k in 0..12 {
        let mut d = plane(z as f32);
        noise::noisy_depth(&mut d, 7, k);
        let error = |x: usize, y: usize| {
            Some(d.data[y * w + x])
                .filter(|v| *v > 0)
                .map(|v| v as f64 * 0.1 - z)
        };
        for (x, y) in window() {
            let Some(e) = error(x, y) else { continue };
            by_place[(y % 4) * 4 + x % 4].push(e);
            if let (Some(near), Some(far)) = (error(x + 1, y), error(x + 12, y)) {
                products[0] += e * near;
                products[1] += e * far;
                squares += e * e;
            }
        }
    }
    let sd = |v: &[f64]| (v.iter().map(|e| e * e).sum::<f64>() / v.len() as f64).sqrt();
    let all = sd(&by_place.concat());
    assert!((all - 0.25).abs() <= 0.02, "standard deviation {all:.4} mm");
    for (i, v) in by_place.iter().enumerate() {
        assert!(
            (sd(v) - 0.25).abs() <= 0.02,
            "grid place {i}: {:.4} mm",
            sd(v)
        );
    }
    let (near, far) = (products[0] / squares, products[1] / squares);
    println!("sd {all:.4} mm, correlation {near:.3} with the next pixel, {far:.3} at 12 px");
    assert!(near > 0.3, "correlation with the next pixel {near:.3}");
    assert!(far.abs() < 0.05, "correlation at 12 px {far:.3}");
}

/// The noise depends on the seed and the frame, not on the order frames are made in.
#[test]
fn noise_is_repeatable() {
    let motion = {
        let mut m = cases::motion("table-normal");
        m.sources.truncate(1);
        m
    };
    let (_, clean) = render(&motion);
    let noisy = |seed: u64, k: u64| {
        let mut f = clean[0].clone();
        noise::apply(&mut f, seed, k);
        let ir = f.ir.expect("IR pair");
        (
            f.depth.expect("depth").data,
            ir.left.data,
            ir.right.expect("right image").data,
            f.color.expect("colour").image.data,
        )
    };
    let forward: Vec<_> = (0..4).map(|k| noisy(1, k)).collect();
    let mut backward: Vec<_> = (0..4).rev().map(|k| noisy(1, k)).collect();
    backward.reverse();
    assert!(
        forward == backward,
        "the noise depends on the order of the frames"
    );
    let noisy = &noisy;
    let on_threads: Vec<_> = std::thread::scope(|s| {
        let jobs: Vec<_> = (0..4).map(|k| s.spawn(move || noisy(1, k))).collect();
        jobs.into_iter().map(|j| j.join().unwrap()).collect()
    });
    assert!(forward == on_threads);
    let other = noisy(2, 0);
    for (a, b, what) in [
        (&forward[0], &other, "seed"),
        (&forward[0], &forward[1], "frame"),
    ] {
        assert!(
            a.0 != b.0 && a.1 != b.1 && a.2 != b.2 && a.3 != b.3,
            "another {what} gives the same noise"
        );
    }

    let dropped = noise::dropped_frames(1, 200);
    assert_eq!(dropped, noise::dropped_frames(1, 200));
    assert_ne!(dropped, noise::dropped_frames(2, 200));
    let count = dropped.iter().filter(|d| **d).count();
    assert!(
        (5..=20).contains(&count) && dropped.windows(5).any(|w| w.iter().all(|d| *d)),
        "{count} dropped"
    );
    assert!(
        (0..500).all(|seed| !noise::dropped_frames(seed, 30)[0]),
        "the first frame was dropped"
    );
}

// ------------------------------------------------------------------------------------- metrics

/// The tracker's world is the sensor frame of its first frame: somewhere else than the object's.
fn tracker_frame() -> Pose {
    Pose {
        q: DQuat::from_euler(glam::EulerRot::XYZ, 0.4, -1.1, 2.0),
        t: DVec3::new(120.0, -260.0, 90.0),
    }
}

/// Scores poses that are `error(k)` (applied in the object's frame, on the left) off the truth.
/// The poses go through `f32`, as the tracker's do.
fn score_poses(
    truth: &[Pose],
    step_deg: f64,
    stored_points: impl Fn(usize) -> usize,
    wrong: impl Fn(usize, &Pose) -> Pose,
) -> Value {
    let to_tracker = tracker_frame();
    let poses: Vec<Pose> = truth
        .iter()
        .enumerate()
        .map(|(k, t)| {
            let p = to_tracker.then(&wrong(k, t));
            Pose::of(&Transform {
                rotation: p.q.as_quat(),
                translation: p.t.as_vec3(),
                scale: Vec3::ONE,
            })
        })
        .collect();
    let run = PassRun {
        outcomes: poses.iter().map(|p| Outcome::Tracked(*p)).collect(),
        truth,
        step_deg,
        anchor: Anchor::FirstPose,
        stored: poses
            .iter()
            .enumerate()
            .map(|(frame, pose)| Stored {
                frame,
                pose: *pose,
                points: stored_points(frame),
            })
            .collect(),
        points: Vec::new(),
        map: None,
        turntable: true,
        shape: Shape::Desk,
        cells: &[],
        diagnostics: Vec::new(),
        times_ms: Vec::new(),
        fusion_wait_ms: 0.0,
    };
    metrics::score(&run)
}

/// `truth` turned by `deg` about a skew axis through the sensor, which also moves `mm`.
fn off_by(truth: &Pose, deg: f64, mm: f64) -> Pose {
    let axis = DVec3::new(0.3, -0.5, 0.8).normalize();
    Pose {
        q: DQuat::from_axis_angle(axis, deg.to_radians()) * truth.q,
        t: truth.t + DVec3::new(0.6, 0.0, -0.8) * mm,
    }
}

#[test]
fn pose_errors_are_measured_exactly() {
    let truth = cases::motion("table-normal").truth();
    let n = truth.len();
    let exact = score_poses(&truth, 2.0, |_| 100, |_, t| *t);
    assert!(
        number(&exact, "rot_worst_deg") < 0.001 && number(&exact, "trans_worst_mm") < 0.001,
        "{exact:#}"
    );
    assert_eq!(
        (
            number(&exact, "bad_frames"),
            number(&exact, "wrong_pose_share"),
            number(&exact, "tracked_share")
        ),
        (0.0, 0.0, 1.0)
    );

    // Off from frame 150 on, and those frames hold three times as many points each.
    let from = 150;
    let m = score_poses(
        &truth,
        2.0,
        |k| if k < from { 100 } else { 300 },
        |k, t| if k < from { *t } else { off_by(t, 1.5, 4.0) },
    );
    assert!(
        (number(&m, "rot_worst_deg") - 1.5).abs() < 0.001
            && (number(&m, "trans_worst_mm") - 4.0).abs() < 0.001,
        "{m:#}"
    );
    assert_eq!(number(&m, "bad_frames"), (n - from) as f64);
    let expected = (300 * (n - from)) as f64 / (100 * from + 300 * (n - from)) as f64;
    assert!(
        (number(&m, "wrong_pose_share") - expected).abs() < 1e-9,
        "{m:#}"
    );
    assert!(number(&m, "rot_median_deg") < 0.001);

    // Only the position off, by more than 5 mm.
    let m = score_poses(
        &truth,
        2.0,
        |_| 1,
        |k, t| if k == 9 { off_by(t, 0.0, 5.5) } else { *t },
    );
    assert_eq!(number(&m, "bad_frames"), 1.0);

    // Far below what an arc cosine in f32 can tell from zero.
    let m = score_poses(
        &truth,
        2.0,
        |_| 1,
        |k, t| if k == 0 { *t } else { off_by(t, 0.02, 0.0) },
    );
    let median = number(&m, "rot_median_deg");
    assert!(
        (median - 0.02).abs() < 0.002,
        "0.02 degrees measured as {median:.4}"
    );
}

#[test]
fn drift_is_measured_per_turn_in_both_directions() {
    let turned = |deg: f64, t: &Pose| {
        Pose {
            q: DQuat::from_rotation_z(deg.to_radians()),
            t: DVec3::ZERO,
        }
        .then(t)
    };
    // The scanner's azimuth runs forwards handheld and backwards on the turntable.
    for (name, step) in [("hand-normal", 1.5), ("table-normal", 2.0)] {
        let truth = cases::motion(name).truth();
        let turns = metrics::true_turns(&truth);
        assert!(
            turns.last().is_some_and(|t| *t > 380.0),
            "{name} turns {:?}",
            turns.last()
        );

        let m = score_poses(
            &truth,
            step,
            |_| 1,
            |k, t| turned(0.8 * turns[k] / 360.0, t),
        );
        assert!(
            (number(&m, "drift_deg_per_turn") - 0.8).abs() < 0.02,
            "{name}: {m:#}"
        );
        assert!(
            (number(&m, "err_270_deg") - 0.6).abs() < 0.05,
            "{name}: {m:#}"
        );
        // About the axis through the object's middle, so that point stays.
        assert!(number(&m, "drift_mm_per_turn") < 0.01, "{name}: {m:#}");

        // Sliding upwards, 3 mm per turn.
        let m = score_poses(
            &truth,
            step,
            |_| 1,
            |k, t| {
                Pose {
                    q: DQuat::IDENTITY,
                    t: DVec3::Z * (3.0 * turns[k] / 360.0),
                }
                .then(t)
            },
        );
        assert!(
            (number(&m, "drift_mm_per_turn") - 3.0).abs() < 0.05
                && number(&m, "drift_deg_per_turn") < 0.001,
            "{name}: {m:#}"
        );

        // Too short for a turn: no number.
        let short = &truth[..truth.len() * 2 / 3];
        let m = score_poses(short, step, |_| 1, |_, t| *t);
        assert!(
            m["drift_deg_per_turn"].is_null() && m["drift_mm_per_turn"].is_null(),
            "{name}: {m:#}"
        );
        let m = score_poses(&truth[..60], step, |_| 1, |_, t| *t);
        assert!(
            m["err_270_deg"].is_null() && m["err_270_mm"].is_null(),
            "{name}: {m:#}"
        );

        // Snapping back onto the first surface hides the drift, but not the error before.
        let m = score_poses(
            &truth,
            step,
            |_| 1,
            |k, t| turned(0.8 * (turns[k] % 359.0) / 360.0, t),
        );
        assert!(number(&m, "drift_deg_per_turn") < 0.02, "{name}: {m:#}");
        assert!(
            (number(&m, "err_270_deg") - 0.6).abs() < 0.05,
            "{name}: {m:#}"
        );
    }
}

/// The sway of `held-fast` first carries the scanner back past its start. Those frames must still
/// be paired with the ones exactly one turn later.
#[test]
fn drift_is_measured_when_the_pass_starts_backwards() {
    let motion = cases::motion("held-fast");
    let truth = motion.truth();
    let turns = metrics::true_turns(&truth);
    // 0.8 degrees per turn, by the azimuth worked out here (it runs backwards on a turntable).
    let mut azimuth = 0.0;
    let added: Vec<f64> = (0..truth.len())
        .map(|k| {
            if k > 0 {
                let (a, b) = (truth[k - 1].t, truth[k].t);
                azimuth += (a.x * b.y - a.y * b.x)
                    .atan2(a.x * b.x + a.y * b.y)
                    .to_degrees();
            }
            -0.8 * azimuth / 360.0
        })
        .collect();
    let m = score_poses(
        &truth,
        motion.step_deg,
        |_| 1,
        |k, t| {
            Pose {
                q: DQuat::from_rotation_z(added[k].to_radians()),
                t: DVec3::ZERO,
            }
            .then(t)
        },
    );
    assert!(
        (number(&m, "drift_deg_per_turn") - 0.8).abs() < 0.02
            && (number(&m, "err_270_deg") - 0.6).abs() < 0.05,
        "{m:#}"
    );
    assert!(
        turns.iter().any(|t| *t < -1.0) && turns.last().is_some_and(|t| *t > 360.0),
        "the motion no longer starts backwards"
    );
}

#[test]
fn coverage_falls_with_the_missing_part() {
    // A tube around the axis, every 0.5 mm, seen by three views; a fourth sees a bit more.
    let tube = |lo: f64, hi: f64| -> Vec<DVec3> {
        let rows = ((hi - lo) / 0.5) as usize;
        (0..rows)
            .flat_map(|i| {
                (0..380).map(move |j| {
                    (
                        lo + i as f64 * 0.5,
                        j as f64 / 380.0 * std::f64::consts::TAU,
                    )
                })
            })
            .map(|(z, a)| DVec3::new(30.0 * a.cos(), 30.0 * a.sin(), z))
            .collect()
    };
    let views = [
        tube(0.0, 80.0),
        tube(0.0, 80.0),
        tube(0.0, 80.0),
        tube(0.0, 110.0),
    ];
    let cells = metrics::coverage_cells(&views, true);
    assert!(
        cells.iter().all(|c| c.z > 5.0 && c.z < 80.0),
        "cells of the turntable or of too few views"
    );
    let all = &views[0];
    assert_eq!(metrics::coverage(&cells, all), 1.0);
    let half: Vec<DVec3> = all.iter().copied().filter(|p| p.x > 0.0).collect();
    let quarter: Vec<DVec3> = half.iter().copied().filter(|p| p.y > 0.0).collect();
    // Up to 1.5 mm beyond each cut still counts as covered: 2 x 1.5 of 188 mm.
    for (points, share) in [(&half, 0.5), (&quarter, 0.25)] {
        let c = metrics::coverage(&cells, points);
        assert!(
            c >= share - 0.01 && c <= share + 0.03,
            "{share} of the points cover {c:.3}"
        );
    }
}

// ------------------------------------------------------------------------------------- cases

#[test]
fn the_case_list_covers_everything() {
    use cases::{MotionKind::*, Speed::*};
    use scancraft_driver::TrackingMode::{Color, Feature, GlobalMarker, Marker};
    let cases = cases::all_cases();
    assert!(cases.len() >= 24, "{} cases", cases.len());
    let names: HashSet<&str> = cases.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(names.len(), cases.len(), "a name is used twice");

    let has = |what: &str, f: &dyn Fn(&Case, &Motion) -> bool| {
        assert!(
            cases.iter().any(|c| f(c, &cases::motion(c.motion))),
            "no case with {what}"
        )
    };
    for mode in [Feature, Marker, GlobalMarker, Color] {
        has(mode.label(), &|c, _| c.track.mode() == mode && c.noisy);
    }
    for mode in [Feature, Marker, Color] {
        has(&format!("{} without noise", mode.label()), &|c, _| {
            c.track.mode() == mode && !c.noisy
        });
        for kind in [Handheld, Tripod, Held, Steps] {
            has(&format!("{} and {kind:?}", mode.label()), &|c, m| {
                c.track.mode() == mode && m.kind == kind
            });
        }
    }
    for kind in [Handheld, Tripod, Held, Steps, Uneven] {
        has(&format!("{kind:?}"), &|c, m| m.kind == kind && c.noisy);
    }
    for speed in [Slow, Normal, Fast] {
        has(&format!("{speed:?}"), &|c, m| m.speed == speed && c.noisy);
    }
    for track in [
        Track::MarkerUsb,
        Track::MarkerAuto,
        Track::GlobalBuild,
        Track::GlobalTrue,
        Track::GlobalCaptured("table-normal"),
        Track::Standin,
    ] {
        has(&format!("{track:?}"), &|c, _| c.track == track);
    }

    let quick: Vec<&Case> = cases.iter().filter(|c| c.quick).collect();
    assert!(
        (8..=10).contains(&quick.len()),
        "{} quick cases",
        quick.len()
    );
    for mode in [Feature, Marker, GlobalMarker, Color] {
        assert!(
            quick.iter().any(|c| c.track.mode() == mode),
            "no quick case with {}",
            mode.label()
        );
    }
    for kind in [Handheld, Tripod, Held, Steps] {
        assert!(
            quick.iter().any(|c| cases::motion(c.motion).kind == kind),
            "no quick case with {kind:?}"
        );
    }

    // The uneven pass: 0 to 4 degrees a frame, two stops, more than a turn.
    let uneven = cases::motion("uneven");
    let strides: Vec<u64> = uneven.sources.windows(2).map(|w| w[1] - w[0]).collect();
    assert_eq!(*strides.iter().max().unwrap(), 4);
    assert!((1..=4).all(|s| strides.contains(&s)));
    let stops = strides
        .split(|s| *s > 0)
        .filter(|run| run.len() >= 9)
        .count();
    assert_eq!(stops, 2, "{strides:?}");
    assert!(
        uneven.sources.last().unwrap() > &390,
        "turns {} degrees",
        uneven.sources.last().unwrap() - 1
    );
    // What is meant to turn full circle does.
    for name in [
        "hand-normal",
        "hand-fast",
        "table-normal",
        "table-fast",
        "held",
        "uneven",
        "vase",
    ] {
        let turn = *metrics::true_turns(&cases::motion(name).truth())
            .last()
            .unwrap();
        assert!(turn >= 370.0, "{name} turns {turn:.0} degrees");
    }
}

// ------------------------------------------------------------------------------------- passes

/// A build that fails must not leave the result of an earlier run to be compared.
#[test]
#[cfg(unix)]
fn a_failed_build_leaves_no_old_result() {
    use std::os::unix::fs::PermissionsExt;
    let dir = std::env::temp_dir().join(format!("track-bench-test-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("bin")).unwrap();
    let cargo = dir.join("bin/cargo");
    std::fs::write(&cargo, "#!/bin/sh\necho 'error: made up' >&2\nexit 101\n").unwrap();
    std::fs::set_permissions(&cargo, std::fs::Permissions::from_mode(0o755)).unwrap();
    let old = dir.join("out/track.json");
    std::fs::create_dir_all(dir.join("out")).unwrap();
    std::fs::write(&old, "{}").unwrap();
    let path = format!(
        "{}:{}",
        dir.join("bin").display(),
        std::env::var("PATH").unwrap()
    );
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let run = std::process::Command::new("bash")
        .args(["tools/eval/track.sh", "--out"])
        .arg(dir.join("out"))
        .current_dir(root)
        .env("PATH", path)
        .env("CARGO_TARGET_DIR", dir.join("target"))
        .output()
        .unwrap();
    let left = old.exists();
    std::fs::remove_dir_all(&dir).unwrap();
    let said = String::from_utf8_lossy(&run.stderr);
    assert!(said.contains("did not build"), "{said}");
    assert_eq!(run.status.code(), Some(1), "{said}");
    assert!(!left, "the old track.json is still there");
}

fn run_short(track: Track, noisy: bool, fault: Option<Fault>) -> (PassRun<'static>, Value) {
    static SCENE: OnceLock<Scene<'static>> = OnceLock::new();
    let scene = SCENE.get_or_init(short_table);
    let case = Case {
        name: format!("test-{track:?}"),
        track,
        motion: "table-normal",
        noisy,
        quick: false,
    };
    let run = RunSettings {
        seed: 1,
        fault,
        tune: None,
    };
    let mut settings = Value::Null;
    let pass =
        cases::run_pass(&case, scene, &[], None, &run, &mut settings).expect("the pass runs");
    let scores = metrics::score(&pass);
    (pass, scores)
}

/// On the waiting-frame path a frame is stored while a later one is processed; it must be judged
/// against its own true pose.
#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimisation")]
fn stored_frames_are_matched_to_the_frame_they_were_measured_in() {
    let (pass, _) = run_short(Track::MarkerUsb, false, None);
    assert!(
        pass.stored.len() >= 30,
        "{} stored frames",
        pass.stored.len()
    );
    let mut early = 0;
    for s in &pass.stored {
        match pass.outcomes[s.frame] {
            Outcome::Tracked(p) => {
                let (deg, mm) = metrics::pose_error(&s.pose, &p);
                assert!(
                    deg < 0.01 && mm < 0.01,
                    "frame {}: stored {deg:.3} deg / {mm:.3} mm away from its tracked pose",
                    s.frame
                );
            }
            // The pass's first frame waits for its pose: it is stored, but its status said "no
            // pose yet".
            Outcome::Idle => early += 1,
            other => panic!("frame {} is stored, but it was {other:?}", s.frame),
        }
    }
    assert!(early <= 1, "{early} stored frames never had a pose");
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimisation")]
fn a_short_marker_pass_is_good_and_repeatable() {
    let without_times = |mut m: Value| {
        for key in ["time_ms_median", "time_ms_p95", "fusion_wait_ms"] {
            m.as_object_mut().unwrap().remove(key).expect("a time");
        }
        m
    };
    let (_, first) = run_short(Track::Marker, true, None);
    let (_, second) = run_short(Track::Marker, true, None);
    assert_eq!(without_times(first.clone()), without_times(second));
    assert!(number(&first, "tracked_share") >= 0.9, "{first:#}");
    assert!(
        number(&first, "rot_worst_deg") < 1.0 && number(&first, "trans_worst_mm") < 5.0,
        "{first:#}"
    );
}

/// Taking every marker into the map at first sight lets the false dots in. Replacing the tracker
/// with the default setting changes nothing.
#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimisation")]
fn markers_taken_at_first_sight_put_false_ones_into_the_map() {
    let (normal, m) = run_short(Track::Marker, true, None);
    let (control, _) = run_short(Track::Marker, true, Some(Fault::SightingsControl));
    assert_eq!(normal.outcomes, control.outcomes);
    assert_eq!(normal.map, control.map);
    let (_, faulty) = run_short(Track::Marker, true, Some(Fault::FirstSighting));
    let (good, bad) = (number(&m, "map_false"), number(&faulty, "map_false"));
    println!("false map markers: {good} normally, {bad} at first sight");
    assert!(
        bad >= good + 5.0,
        "{good} false markers normally, {bad} with the fault"
    );
}
