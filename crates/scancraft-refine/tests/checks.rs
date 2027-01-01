//! The check on small made-up scenes. Most tests also switch the rule they are about off, and show
//! that the fault then gets through.

#[allow(dead_code)]
#[path = "../../scancraft-pipeline/examples/track_bench/noise.rs"]
mod noise;
#[path = "../examples/support/parts.rs"]
mod parts;

use glam::{DQuat, DVec3};
use parts::{
    ball, block_with_boss, bracket, brick, cylinder, depth, motion, orbit, plate, put, store, stored,
    Camera,
};
use scancraft_refine::frame::Frame;
use scancraft_refine::graph::{solve, Link};
use scancraft_refine::holdout::{holdout, single};
use scancraft_refine::math::{Pose, M6};
use scancraft_refine::pair::{register, Pair, PairSettings};
use scancraft_refine::{
    refine_pass, refine_pass_with_progress, Cancelled, Decision, Report, Settings, Verdict,
};
use scancraft_slam::KeyframeData;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::Instant;

/// Enough for the parts here, and a hundredth of a second to register.
const PICTURE: Camera = Camera {
    width: 320,
    height: 256,
};
const CENTRE: DVec3 = DVec3::new(0.0, 0.0, 28.0);

fn take(scene: &(impl Fn(DVec3) -> f64 + Sync), id: u64, pose: &Pose) -> KeyframeData {
    store(id, &depth(scene, pose, PICTURE), pose, 2)
}

/// 48 frames once round the bracket and 30 degrees more, at their true poses.
fn round_trip() -> &'static (Vec<Pose>, Vec<KeyframeData>) {
    static PASS: OnceLock<(Vec<Pose>, Vec<KeyframeData>)> = OnceLock::new();
    PASS.get_or_init(|| {
        let shape = bracket();
        let truth: Vec<Pose> = (0..48)
            .map(|i| {
                orbit(
                    CENTRE,
                    300.0,
                    390.0 * i as f64 / 48.0,
                    32.0 + 8.0 * (i as f64 * 0.35).sin(),
                )
            })
            .collect();
        let frames = truth
            .iter()
            .enumerate()
            .map(|(i, p)| take(&|q| shape.sdf(q), i as u64, p))
            .collect();
        (truth, frames)
    })
}

fn check(frames: &[KeyframeData], s: &Settings) -> Report {
    refine_pass(&stored(frames), s, &AtomicBool::new(false)).expect("not cancelled")
}

fn same_pose(a: &KeyframeData, b: &KeyframeData) -> bool {
    let bits = |k: &KeyframeData| {
        (
            k.pose.rotation.to_array().map(f32::to_bits),
            k.pose.translation.to_array().map(f32::to_bits),
        )
    };
    bits(a) == bits(b)
}

/// Largest error seen from the first frame: degrees, and mm at the middle of the part.
fn worst(frames: &[KeyframeData], truth: &[Pose]) -> (f64, f64) {
    let tie = truth[0].then(&Pose::of(&frames[0].pose).inverse());
    frames.iter().zip(truth).filter(|(f, _)| !f.discarded).fold(
        (0.0, 0.0),
        |m: (f64, f64), (f, t)| {
            let off = tie.then(&Pose::of(&f.pose)).then(&t.inverse());
            (
                m.0.max(off.angle_deg()),
                m.1.max(off.apply(CENTRE).distance(CENTRE)),
            )
        },
    )
}

fn pair_of(
    scene: &(impl Fn(DVec3) -> f64 + Sync),
    a: &Pose,
    b: &Pose,
    start: &Pose,
    s: &PairSettings,
) -> Pair {
    let (fa, fb) = (take(scene, 0, a), take(scene, 1, b));
    register(&Frame::new(&fa), &Frame::new(&fb), start, s).expect("they share surface")
}

fn tell(p: &Pair) -> String {
    format!(
        "weak {} {:?}, {} partners, quality {:.3}, rms {:.3}, conflict {:.4}, lead {:.1}",
        p.weak,
        p.directions.map(|d| d.1),
        p.partners,
        p.quality,
        p.rms_mm,
        p.look.conflict(),
        p.lead
    )
}

fn between(a: &Pose, b: &Pose) -> Pose {
    b.inverse().then(a)
}

#[test]
fn a_plate_and_a_cylinder_report_their_free_directions_and_a_bracket_has_none() {
    let s = PairSettings::default();
    let every = PairSettings {
        min_normal_share: 0.0,
        normal_noise: 0.0,
        free_noise: 0.0,
        max_held_mm: f64::INFINITY,
        restarts_mm: Vec::new(),
        ..s.clone()
    };
    // A plate larger than the picture: two shifts and the turn about its normal are free.
    let (a, b) = (
        orbit(DVec3::ZERO, 300.0, 0.0, 70.0),
        orbit(DVec3::ZERO, 300.0, 10.0, 65.0),
    );
    let plate = |p: DVec3| p.z;
    let pair = pair_of(&plate, &a, &b, &between(&a, &b), &s);
    assert_eq!(pair.weak, 3, "{:?}", pair.directions);
    assert_eq!(
        pair_of(&plate, &a, &b, &between(&a, &b), &every).weak,
        0,
        "without the rule nothing is free"
    );
    // The cylinder's turn, wherever its axis lies: every point of it moves along the surface.
    let shape = cylinder();
    let centre = DVec3::new(0.0, 0.0, 35.0);
    let (a, b) = (
        orbit(centre, 300.0, 0.0, 35.0),
        orbit(centre, 300.0, 15.0, 35.0),
    );
    let pair = pair_of(&|p| shape.sdf(p), &a, &b, &between(&a, &b), &s);
    assert_eq!(pair.weak, 1, "{:?}", pair.directions);
    let turn = Pose::small(&[0.0, 0.0, 0.1, 0.0, 0.0, 0.0], DVec3::ZERO);
    let seen = pair.on_surface(&b.inverse().then(&turn).then(&b));
    let size = seen.iter().map(|v| v * v).sum::<f64>().sqrt();
    let along: f64 = seen
        .iter()
        .zip(&pair.directions[0].0)
        .map(|(x, d)| x * d)
        .sum();
    assert!(along.abs() > 0.99 * size, "{along} of {size}");
    assert_eq!(
        pair_of(&|p| shape.sdf(p), &a, &b, &between(&a, &b), &every).weak,
        0
    );
    let shape = bracket();
    let (a, b) = (
        orbit(CENTRE, 300.0, 40.0, 35.0),
        orbit(CENTRE, 300.0, 55.0, 30.0),
    );
    let pair = pair_of(&|p| shape.sdf(p), &a, &b, &between(&a, &b), &s);
    assert_eq!(pair.weak, 0, "{:?}", pair.directions);
    assert!(pair.sound(&s), "{}", tell(&pair));
}

#[test]
fn a_grooved_plate_that_fits_one_groove_farther_gives_no_link() {
    // Waves 5 mm apart: held across them, but one wave farther fits as well.
    let waves = |p: DVec3| (p.z - 1.6 * (p.x * std::f64::consts::TAU / 5.0).sin()) * 0.4;
    let (a, b) = (
        orbit(DVec3::ZERO, 300.0, 0.0, 75.0),
        orbit(DVec3::ZERO, 300.0, 6.0, 72.0),
    );
    // The flanks of the waves never fit as well as smooth surface: only the rule in question counts.
    let s = PairSettings {
        usual_quality: 0.65,
        ..PairSettings::default()
    };
    let blind = PairSettings {
        restarts_mm: Vec::new(),
        ..s.clone()
    };
    let at = |shift: f64, s: &PairSettings| {
        pair_of(
            &waves,
            &a,
            &b,
            &between(
                &motion(DVec3::ZERO, 0.0, DVec3::new(shift, 0.0, 0.0)).then(&a),
                &b,
            ),
            s,
        )
    };
    for shift in [0.0, 5.0] {
        let pair = at(shift, &s);
        let told = pair.weak > 1 || pair.lead < s.clear_lead;
        assert!(!pair.sound(&s) && told, "{}", tell(&pair));
    }
    // Without the disturbed starts both are called sound and held but for the slide along the grooves,
    // a groove apart.
    let (here, there) = (at(0.0, &blind), at(5.0, &blind));
    assert!(
        here.sound(&blind) && there.sound(&blind) && here.weak == 1 && there.weak == 1,
        "{} / {}",
        tell(&here),
        tell(&there)
    );
    assert!(there.held_part(&there.rel.then(&here.rel.inverse())).1 > 4.0);
}

#[test]
fn a_still_background_does_not_pull_a_pair() {
    // The part turns on a table in front of a wall; both stay where they are, seen from the scanner.
    let shape = bracket();
    let still = |p: DVec3| (p.z + 2.0).min(p.x + 170.0);
    let eye = orbit(CENTRE, 300.0, 0.0, 30.0);
    let turned = |deg: f64| motion(CENTRE, deg, DVec3::ZERO);
    let scene = |deg: f64| {
        let back = turned(deg).inverse();
        let shape = shape.clone();
        move |p: DVec3| shape.sdf(back.apply(p)).min(still(p))
    };
    // The part's own frame is the world: the scanner goes round it the other way.
    let (a, b) = (
        turned(0.0).inverse().then(&eye),
        turned(12.0).inverse().then(&eye),
    );
    let (fa, fb) = (
        store(0, &depth(&scene(0.0), &eye, PICTURE), &a, 2),
        store(1, &depth(&scene(12.0), &eye, PICTURE), &b, 2),
    );
    let shared = fa
        .registration
        .iter()
        .filter(|p| still(eye.apply(DVec3::from_array(p.0.map(f64::from)))) < 1.0)
        .count();
    assert!(
        shared * 3 > fa.registration.len(),
        "{shared} of {} points are background",
        fa.registration.len()
    );
    // Error in all directions, and in those the pair calls held.
    let off = |s: &PairSettings| {
        let start = between(&motion(CENTRE, 0.6, DVec3::new(0.5, 0.0, 0.0)).then(&a), &b);
        let pair =
            register(&Frame::new(&fa), &Frame::new(&fb), &start, s).expect("they share surface");
        let wrong = pair.rel.then(&between(&a, &b).inverse());
        (wrong.angle_deg(), pair.held_part(&wrong))
    };
    let s = PairSettings::default();
    let plain = PairSettings {
        rounds: s.rounds.iter().map(|r| (30.0, 1e9, r.2)).collect(),
        restarts_mm: Vec::new(),
        ..s.clone()
    };
    // Table and wall say little about the turn: it may stay where it was, but it is not pulled away.
    let (all, held) = off(&s);
    assert!(
        all <= 0.6 && held.0 < 0.05 && held.1 < 0.1,
        "{all} {held:?}"
    );
    let (all, held) = off(&plain);
    assert!(
        all > 1.0 && held.0 > 1.0,
        "plain least squares is pulled: {all} {held:?}"
    );
}

#[test]
fn a_group_turned_round_after_a_gap_is_set_aside_and_the_rest_stays_bit_for_bit() {
    let (truth, good) = round_trip();
    let mut frames = good.clone();
    for i in 30..48 {
        put(
            &mut frames[i],
            &motion(CENTRE, 180.0, DVec3::ZERO).then(&truth[i]),
        );
    }
    let s = Settings::default();
    let report = check(&frames, &s);
    assert_eq!(report.decision, Decision::Changed, "{report:?}");
    assert_eq!(
        (0..48).filter(|&i| report.set_aside[i]).collect::<Vec<_>>(),
        (30..48).collect::<Vec<_>>()
    );
    let after = report.apply(&frames);
    for i in 0..48 {
        assert!(
            same_pose(&after[i], &frames[i])
                && after[i].points == frames[i].points
                && after[i].discarded == (i >= 30),
            "{i}"
        );
    }
    let aside: Vec<_> = report
        .groups
        .iter()
        .filter(|g| matches!(g.verdict, Verdict::SetAside(_)))
        .collect();
    assert_eq!(
        (aside.len(), aside[0].first, aside[0].last),
        (1, (0, 31, 31 * 66), (0, 48, 48 * 66))
    );
    // Rule off: nothing counts as a contradiction.
    let blind = Settings {
        contradict_through: 2.0,
        contradict_through_alone: 2.0,
        contradict_quality_alone: 0.0,
        ..s
    };
    assert!(check(&frames, &blind).set_aside.iter().all(|a| !a));
}

#[test]
fn one_frame_off_by_three_degrees_is_found_and_its_neighbours_stay() {
    let (truth, good) = round_trip();
    let mut frames = good.clone();
    put(
        &mut frames[20],
        &motion(CENTRE, 3.0, DVec3::ZERO).then(&truth[20]),
    );
    let report = check(&frames, &Settings::default());
    assert!(report.moved && !report.set_aside[20], "{report:?}");
    let after = report.apply(&frames);
    assert!(
        (0..48).all(|i| i == 20 || same_pose(&after[i], &frames[i]) && !after[i].discarded),
        "{:?}",
        report.set_aside
    );
    let (deg, mm) = worst(&report.apply(&frames), truth);
    // (Seen from the side the wall hardly holds the slide along it.)
    assert!(deg < 0.1 && mm < 1.0, "{deg} deg, {mm} mm");
}

#[test]
fn drift_on_a_closed_loop_is_spread_and_a_good_pass_is_left_alone() {
    let (truth, good) = round_trip();
    let s = Settings::default();
    let report = check(good, &s);
    assert!(
        matches!(&report.decision, Decision::Unchanged(why) if why.starts_with("Every frame fits its neighbours as stored")),
        "{:?} {:?}",
        report.decision,
        report.holdout
    );
    assert!(report
        .apply(good)
        .iter()
        .zip(good)
        .all(|(a, b)| same_pose(a, b) && !a.discarded));
    // Rule off: any small gain counts, and a good pass gets moved about.
    let eager = Settings {
        gain_mm: -1.0,
        min_move_mm: 0.0,
        gain_median: 10.0,
        gain_p95: 10.0,
        move_noise_ratio: 0.0,
        ..s.clone()
    };
    assert!(check(good, &eager).moved);

    let mut frames = good.clone();
    for (i, f) in frames.iter_mut().enumerate() {
        put(
            f,
            &motion(CENTRE, 0.05 * i as f64, DVec3::ZERO).then(&truth[i]),
        );
    }
    let report = check(&frames, &s);
    assert!(report.moved, "{:?} {:?}", report.decision, report.holdout);
    let (before, after) = (worst(&frames, truth), worst(&report.apply(&frames), truth));
    assert!(
        before.0 > 2.3 && after.0 < 0.1 && after.1 < 0.6,
        "{before:?} -> {after:?}"
    );
    assert!(
        same_pose(&report.apply(&frames)[0], &frames[0]),
        "the first frame holds the coordinate frame"
    );
}

#[test]
fn a_group_that_shares_no_surface_stays_and_is_listed_as_not_checked() {
    let (_, good) = round_trip();
    // 14 frames from one side, 6 from the other.
    let frames: Vec<KeyframeData> = (0..14).chain(28..34).map(|i| good[i].clone()).collect();
    let s = Settings {
        min_overlap: 0.4,
        max_turn_deg: 40.0,
        ..Settings::default()
    };
    let report = check(&frames, &s);
    assert!(
        report.set_aside.iter().all(|a| !a) && !report.moved,
        "{report:?}"
    );
    let open: Vec<_> = report
        .groups
        .iter()
        .filter(|g| matches!(g.verdict, Verdict::NotChecked(_)))
        .flat_map(|g| g.frames.clone())
        .collect();
    assert_eq!(open, (14..20).collect::<Vec<_>>(), "{:?}", report.groups);
    // Rule off: no evidence would count as evidence against it.
    let harsh = Settings { min_judged: 0, ..s };
    assert_eq!(
        check(&frames, &harsh)
            .set_aside
            .iter()
            .filter(|a| **a)
            .count(),
        6
    );
}

/// Links with the noise of real ones, each true pose moved by up to about `mm`.
fn noisy_links(truth: &[Pose], mm: f64) -> Vec<Link> {
    let mut state = 7u64;
    let mut next = || {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (state >> 33) as f64 / (1u64 << 31) as f64 * 2.0 - 1.0
    };
    let info: M6 = std::array::from_fn(|r| {
        std::array::from_fn(|c| {
            if r != c {
                0.0
            } else if r < 3 {
                (40.0 / mm).powi(2)
            } else {
                mm.powi(-2)
            }
        })
    });
    let pivot = DVec3::new(0.0, 300.0, 0.0);
    (0..truth.len())
        .flat_map(|a| [1, 2, 3, 5].map(|d| (a, a + d)))
        .filter(|(_, b)| *b < truth.len())
        .map(|(a, b)| {
            let x = std::array::from_fn(|k| next() * mm / if k < 3 { 40.0 } else { 1.0 });
            Link {
                a,
                b,
                rel: Pose::small(&x, pivot).then(&between(&truth[a], &truth[b])),
                pivot,
                lever: 40.0,
                info,
                loose_info: info,
                weakest_share: 0.1,
                firm: false,
            }
        })
        .collect()
}

#[test]
fn the_hold_out_refuses_a_wrong_solution_that_fits_its_own_links_better() {
    let truth: Vec<Pose> = (0..60)
        .map(|i| orbit(CENTRE, 300.0, i as f64 * 3.0, 30.0))
        .collect();
    let links = noisy_links(&truth, 0.5);
    let (s, cancel) = (Settings::default(), AtomicBool::new(false));
    let all: Vec<usize> = (0..60).collect();
    let middles = vec![DVec3::new(0.0, 300.0, 0.0); 60];
    let free: Vec<bool> = (0..60).map(|i| i > 0).collect();
    // Follows the links' noise: away from the truth, and every ordinary measure calls it better.
    let fitted = solve(&truth, &free, &links, None, &[50.0], &cancel)
        .expect("solvable")
        .poses;
    let residual = |p: &[Pose]| links.iter().map(|l| l.chi2(p)).sum::<f64>();
    assert!(
        residual(&fitted) < 0.8 * residual(&truth),
        "{} {}",
        residual(&fitted),
        residual(&truth)
    );
    let h = holdout(&truth, &fitted, &middles, &all, &links, &s, &cancel).expect("not cancelled");
    assert!(!h.better(&s), "{h:?}");
    // The way back, from a drifted pass to the links, is accepted.
    let drifted: Vec<Pose> = truth
        .iter()
        .enumerate()
        .map(|(i, t)| motion(CENTRE, 1.5 * i as f64, DVec3::ZERO).then(t))
        .collect();
    let solved = solve(&drifted, &free, &links, None, &[300.0, 50.0], &cancel)
        .expect("solvable")
        .poses;
    let h = holdout(&drifted, &solved, &middles, &all, &links, &s, &cancel).expect("not cancelled");
    assert!(h.better(&s), "{h:?}");
}

#[test]
fn a_hidden_quarter_does_not_blame_poses_for_two_pieces_nothing_holds_together() {
    // An open pass whose stored poses bend by 3 mm in the second quarter. Three links reach across the
    // hidden second quarter: too few against the stored poses, so the rest falls into two pieces.
    let bend = |i: usize| 3.0 * (i as f64 / 7.5 - 2.0).clamp(0.0, 1.0);
    let truth: Vec<Pose> = (0..60)
        .map(|i| orbit(CENTRE, 300.0, i as f64 * 3.0, 30.0))
        .collect();
    let stored: Vec<Pose> = truth
        .iter()
        .enumerate()
        .map(|(i, t)| motion(CENTRE, 0.0, DVec3::new(0.0, 0.0, bend(i))).then(t))
        .collect();
    let mut links = noisy_links(&truth, 0.1);
    let info = links[0].info;
    for (a, b) in [(13, 30), (14, 30), (14, 31)] {
        links.push(Link {
            a,
            b,
            rel: between(&truth[a], &truth[b]),
            info,
            loose_info: info,
            ..links[0].clone()
        });
    }
    let (s, cancel) = (Settings::default(), AtomicBool::new(false));
    let all: Vec<usize> = (0..60).collect();
    let middles = vec![DVec3::new(0.0, 300.0, 0.0); 60];
    let free: Vec<bool> = (0..60).map(|i| i > 0).collect();
    let hold = Some((&stored[..], &middles[..], s.hold));
    let solved = solve(&stored, &free, &links, hold, &s.cuts, &cancel)
        .expect("solvable")
        .poses;
    let h = holdout(&stored, &solved, &middles, &all, &links, &s, &cancel).expect("not cancelled");
    assert!(h.better(&s), "{h:?}");
}

#[test]
fn frames_the_user_discarded_stay_so_and_give_no_evidence() {
    let (truth, good) = round_trip();
    let mut frames = good.clone();
    for i in 10..13 {
        frames[i].discarded = true;
        put(
            &mut frames[i],
            &motion(CENTRE, 40.0, DVec3::ZERO).then(&truth[i]),
        );
    }
    put(
        &mut frames[30],
        &motion(CENTRE, 3.0, DVec3::ZERO).then(&truth[30]),
    );
    let report = check(&frames, &Settings::default());
    assert_eq!(report.decision, Decision::Changed);
    assert!(report
        .groups
        .iter()
        .all(|g| g.frames.iter().all(|i| !(10..13).contains(i))));
    let after = report.apply(&frames);
    for i in 10..13 {
        assert!(after[i].discarded && !report.set_aside[i] && same_pose(&after[i], &frames[i]));
    }
}

#[test]
fn an_old_or_foreign_pass_is_refused_with_a_reason_and_no_crash() {
    let (_, good) = round_trip();
    let reason = |frames: &[KeyframeData]| match check(frames, &Settings::default()).decision {
        Decision::Unchanged(why) => why,
        Decision::Changed => panic!("changed"),
    };
    let mut frames = good.clone();
    frames.iter_mut().for_each(|f| f.registration.clear());
    assert!(reason(&frames).starts_with("Every frame fits its neighbours as stored"));
    frames.iter_mut().for_each(|f| f.view = None);
    assert!(reason(&frames).contains("empty space"));
    frames[3].points.clear();
    reason(&frames);
    assert!(reason(&[]).contains("too few"));
    assert!(reason(&good[..5]).contains("too few"));
    let mut frames = good.clone();
    frames[7].keyframe = false;
    assert!(reason(&frames).contains("markers or laser lines"));
    // One frame without points or view among good ones.
    let mut frames = good.clone();
    frames[9].registration.clear();
    frames[9].points.clear();
    frames[9].view = None;
    assert!(check(&frames, &Settings::default())
        .set_aside
        .iter()
        .all(|a| !a));
}

#[test]
fn the_result_does_not_depend_on_the_number_of_threads_and_cancel_works() {
    let (truth, good) = round_trip();
    let mut frames = good.clone();
    for i in 34..48 {
        put(
            &mut frames[i],
            &motion(CENTRE, 1.5, DVec3::new(2.0, 0.0, 0.0)).then(&truth[i]),
        );
    }
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .expect("a pool");
        pool.install(|| check(&frames, &Settings::default()))
    };
    let one = run(1);
    assert!(one.moved, "{:?} {:?}", one.decision, one.holdout);
    assert_eq!(one, run(3));
    assert_eq!(
        refine_pass(
            &stored(&frames),
            &Settings::default(),
            &AtomicBool::new(true)
        ),
        Err(Cancelled)
    );
}

#[test]
fn a_turn_by_the_shortest_quaternion_is_a_plain_turn() {
    let p = motion(CENTRE, 90.0, DVec3::ZERO);
    assert!(
        (p.angle_deg() - 90.0).abs() < 1e-9
            && p.q
                .angle_between(DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2))
                < 1e-6
    );
}

/// Frame `k` of a round trip in steps of 3.9 degrees.
fn step(k: usize) -> Pose {
    orbit(
        CENTRE,
        300.0,
        3.9 * k as f64,
        32.0 + 8.0 * (k as f64 * 0.17).sin(),
    )
}

/// The frames `places` of that trip round `shape`, frame `i` of them moved by `fault(i)`.
fn pass_of(
    shape: &scancraft_synth::sdf::Shape,
    places: impl Iterator<Item = usize>,
    fault: impl Fn(usize) -> Pose,
) -> (Vec<Pose>, Vec<KeyframeData>) {
    pass_with(PICTURE, shape, places, fault)
}

/// Pictures of full size also get the scanner's noise.
fn pass_with(
    camera: Camera,
    shape: &scancraft_synth::sdf::Shape,
    places: impl Iterator<Item = usize>,
    fault: impl Fn(usize) -> Pose,
) -> (Vec<Pose>, Vec<KeyframeData>) {
    // Several tests use the same pictures.
    static TAKEN: Mutex<BTreeMap<(String, usize), KeyframeData>> = Mutex::new(BTreeMap::new());
    let places: Vec<usize> = places.collect();
    let truth: Vec<Pose> = places.iter().map(|&k| step(k)).collect();
    let frames = truth
        .iter()
        .enumerate()
        .map(|(i, t)| {
            let key = (format!("{shape:?} {camera:?}"), places[i]);
            let known = TAKEN.lock().expect("no panic inside").get(&key).cloned();
            let mut f = known.unwrap_or_else(|| {
                let block = 4 * camera.width / Camera::FULL.width;
                let mut d = depth(&|q| shape.sdf(q), t, camera);
                if camera.width == Camera::FULL.width {
                    noise::noisy_depth(&mut d, 5, places[i] as u64);
                }
                let f = store(0, &d, t, block);
                TAKEN
                    .lock()
                    .expect("no panic inside")
                    .insert(key, f.clone());
                f
            });
            f.id = i as u64;
            put(&mut f, &fault(i).then(t));
            f
        })
        .collect();
    (truth, frames)
}

fn turned(deg: f64) -> Pose {
    motion(CENTRE, deg, DVec3::ZERO)
}

fn why(report: &Report) -> &str {
    match &report.decision {
        Decision::Unchanged(why) => why,
        Decision::Changed => "changed",
    }
}

#[test]
fn a_side_nothing_links_goes_along_when_the_side_it_was_stored_against_moves() {
    // 26 frames, a gap of 62 degrees, 14 frames from the other side.
    let side = |i: usize| i < 26;
    let places = || (0..26).chain(35..49);
    let check_both = |fault: &dyn Fn(usize) -> Pose| {
        let (truth, frames) = pass_of(&bracket(), places(), fault);
        let report = check(&frames, &Settings::default());
        assert!(report.moved, "{report:?}");
        let open: Vec<usize> = report
            .groups
            .iter()
            .filter(|g| matches!(g.verdict, Verdict::NotChecked(_)))
            .flat_map(|g| g.frames.clone())
            .collect();
        assert!(
            open.len() == 14 && open.iter().all(|&i| !side(i)),
            "{open:?}"
        );
        let after = report.apply(&frames);
        let tie = truth[10].then(&Pose::of(&after[10].pose).inverse());
        for (i, (f, t)) in after.iter().zip(&truth).enumerate() {
            let off = tie.then(&Pose::of(&f.pose)).then(&t.inverse()).angle_deg();
            assert!(!f.discarded && off < 0.4, "frame {i} is {off} degrees off");
        }
        (frames, after)
    };
    // The first side drifts by 3 degrees; the second was stored against its end.
    check_both(&|i| turned(3.0 * i.min(25) as f64 / 25.0));
    // Only the first frame is wrong: only it may move.
    let (frames, after) = check_both(&|i| turned(if i == 0 { 3.0 } else { 0.0 }));
    assert!((26..40).all(|i| same_pose(&frames[i], &after[i])));
}

#[test]
fn a_right_group_is_not_set_aside_for_the_main_parts_own_drift() {
    // The second side shares surface with the first, but too little for links.
    let places = || (0..26).chain(35..49);
    let (_, frames) = pass_with(Camera::FULL, &bracket(), places(), |i| {
        turned(3.0 * i.min(25) as f64 / 25.0)
    });
    let report = check(&frames, &Settings::default());
    assert!(
        report.set_aside.iter().all(|a| !a),
        "{:?} {:?}",
        report.decision,
        report.groups
    );
    // Nor if the main part jumped half-way and the group was stored against the frames before the
    // jump, whether or not the main part's own better places can be proven.
    let (truth, frames) = pass_with(Camera::FULL, &bracket(), places(), |i| {
        turned(if (13..26).contains(&i) { 10.0 } else { 0.0 })
    });
    let report = check(&frames, &Settings::default());
    assert!(report.moved && report.set_aside.iter().all(|a| !a));
    assert!(worst(&report.apply(&frames), &truth).0 < 0.5);
    let nothing_proves = Settings {
        gain_median: 0.0,
        gain_p95_alone: 0.0,
        ..Settings::default()
    };
    let report = check(&frames, &nothing_proves);
    assert!(!report.moved && report.set_aside.iter().all(|a| !a));
    assert!(
        report
            .groups
            .iter()
            .any(|g| matches!(&g.verdict, Verdict::NotChecked(why) if why.contains("had drifted"))),
        "{:?}",
        report.groups
    );
    // One degree off the place it would have been carried to it does not fit there well enough:
    // that is no excuse for contradicting the main part where it is stored.
    let (_, frames) = pass_with(Camera::FULL, &bracket(), places(), |i| {
        turned(if i < 26 { 3.0 * i as f64 / 25.0 } else { 4.0 })
    });
    let lost = |carried_quality: f64| {
        let s = Settings {
            carried_quality,
            ..Settings::default()
        };
        let report = check(&frames, &s);
        assert!(report.moved);
        report.set_aside.iter().filter(|a| **a).count()
    };
    assert_eq!(
        (lost(Settings::default().carried_quality), lost(0.0)),
        (14, 0)
    );
    // The same group where it does not belong is.
    let (_, frames) = pass_with(Camera::FULL, &bracket(), places(), |i| {
        turned(if i < 26 { 0.0 } else { 180.0 })
    });
    let report = check(&frames, &Settings::default());
    assert_eq!(report.set_aside.iter().filter(|a| **a).count(), 14);
}

#[test]
fn a_pass_of_a_few_frames_from_each_side_does_not_crash() {
    for (sides, each) in [(4, 4), (4, 5), (3, 5), (4, 3)] {
        for deg in [0.3, 1.0] {
            let places = (0..sides * each).map(|k| k / each * 92 / sides + k % each);
            let (_, frames) = pass_with(Camera::FULL, &bracket(), places, |i| {
                turned(if i % each == 1 { deg } else { 0.0 })
            });
            let report = check(&frames, &Settings::default());
            assert!(
                !report.moved && report.set_aside.iter().all(|a| !a),
                "{sides} x {each}: {report:?}"
            );
            // A frame a degree off was neither put right nor proven wrong: it must say so.
            let fits = why(&report).starts_with("Every frame fits its neighbours as stored");
            assert!(deg < 1.0 || !fits, "{sides} x {each}: {report:?}");
        }
    }
}

#[test]
fn a_wrong_first_frame_is_put_right_and_the_others_stay() {
    let (truth, good) = round_trip();
    for at in [0, 47] {
        let mut frames = good.clone();
        put(&mut frames[at], &turned(3.0).then(&truth[at]));
        let report = check(&frames, &Settings::default());
        assert!(report.moved, "frame {at}: {:?}", report.decision);
        let after = report.apply(&frames);
        for i in 0..48 {
            assert!(i == at || same_pose(&after[i], &frames[i]), "{at}: {i}");
        }
        let off = Pose::of(&after[at].pose).then(&truth[at].inverse());
        assert!(
            off.angle_deg() < 0.3 && off.apply(CENTRE).distance(CENTRE) < 0.5,
            "{off:?}"
        );
    }
}

#[test]
fn plates_balls_and_cylinders_are_refused_however_close_the_scanner_is() {
    let s = Settings::default();
    // The plate slides along itself, the round parts turn: nothing shows it.
    let fault = |centre: DVec3, i: usize| {
        if centre == DVec3::ZERO {
            motion(centre, 0.0, DVec3::X * (0.25 * i as f64))
        } else {
            motion(centre, 0.3 * i as f64, DVec3::ZERO)
        }
    };
    type View = (scancraft_synth::sdf::Shape, DVec3, f64, f64);
    let views: [View; 5] = [
        (plate(), DVec3::ZERO, 200.0, 80.0),
        (plate(), DVec3::ZERO, 250.0, 65.0),
        (ball(), CENTRE, 200.0, 35.0),
        (ball(), CENTRE, 300.0, 35.0),
        (cylinder(), CENTRE, 220.0, 35.0),
    ];
    for (shape, centre, distance, up) in views {
        let truth: Vec<Pose> = (0..24)
            .map(|i| orbit(centre, distance, 2.0 * i as f64, up))
            .collect();
        let frames: Vec<KeyframeData> = truth
            .iter()
            .enumerate()
            .map(|(i, t)| {
                let mut d = depth(&|p| shape.sdf(p), t, PICTURE);
                noise::noisy_depth(&mut d, 7, i as u64);
                let mut f = store(i as u64, &d, t, 2);
                put(&mut f, &fault(centre, i).then(t));
                f
            })
            .collect();
        let report = check(&frames, &s);
        assert!(
            why(&report).contains("does not hold the scan"),
            "{shape:?} from {distance} mm: {:?}",
            report.decision
        );
        // Rule off: the shape would not be asked.
        let blind = Settings {
            max_free: 1.0,
            ..s.clone()
        };
        assert!(!why(&check(&frames, &blind)).contains("does not hold the scan"));
    }
}

#[test]
fn a_good_short_pass_stays_bit_for_bit() {
    // Every frame within 0.05 degrees and 0.2 mm of its place, over 100 degrees.
    for shape in [bracket(), block_with_boss()] {
        let wobble = |i: usize| {
            let a = i as f64;
            let x = [
                0.0006 * (a * 2.1).sin(),
                0.0006 * (a * 1.3).cos(),
                0.0006 * (a * 0.9).sin(),
                0.1 * (a * 1.7).cos(),
                0.1 * (a * 2.9).sin(),
                0.1 * (a * 0.6).cos(),
            ];
            Pose::small(&x, step(i).t)
        };
        let (_, frames) = pass_of(&shape, 0..26, wobble);
        let report = check(&frames, &Settings::default());
        assert!(why(&report).starts_with("Every frame fits its neighbours as stored"), "{report:?}");
        let after = report.apply(&frames);
        assert!(after.iter().zip(&frames).all(|(a, b)| same_pose(a, b)));
        // Rule off: it would be bent a little to follow each frame's own noise.
        let eager = Settings {
            min_move_mm: 0.0,
            move_noise_ratio: 0.0,
            ..Settings::default()
        };
        assert!(check(&frames, &eager).moved);
    }
}

#[test]
fn a_pass_whose_frames_hardly_hang_together_is_refused() {
    // Four neighbours from each of five sides: the largest part is a fifth of the pass.
    let places = (0..20).map(|k| k / 4 * 18 + k % 4);
    let (_, frames) = pass_of(&bracket(), places, |_| Pose::IDENTITY);
    let report = check(&frames, &Settings::default());
    assert!(why(&report).starts_with("Too few frames"), "{report:?}");
    assert!(report.set_aside.iter().all(|a| !a));
}

#[test]
fn a_turned_side_is_set_aside_only_where_the_pass_itself_condemns_it() {
    // Frames 17..32 are turned 180°, frames 33..47 by 90°. The base set both sides aside on the
    // pass-wide fit bar and then refused the pass, because together they held more than
    // `max_set_aside`. The view-referenced rule condemns only a side whose fit is clearly worse
    // than right pairs of this pass at the same difference between the views: the 180° side is
    // compared at small turns, where the pass's own right pairs fit well, so it goes; at the 90°
    // side's turns they fit as poorly as it does, so fit alone says nothing and it stays where it
    // is stored, reported as not checked.
    let (truth, good) = round_trip();
    let mut frames = good.clone();
    for i in 17..48 {
        let deg = if i < 33 { 180.0 } else { 90.0 };
        put(&mut frames[i], &turned(deg).then(&truth[i]));
    }
    let s = Settings::default();
    let report = check(&frames, &s);
    // The 180° side goes; no right frame with it, and nothing moves.
    assert!(report.set_aside[17..33].iter().all(|a| *a), "{report:?}");
    assert_eq!(
        report.set_aside.iter().filter(|a| **a).count(),
        16,
        "{report:?}"
    );
    assert!(!report.moved, "{report:?}");
    // The 90° side stays bit for bit, reported as not checked.
    let ninety = report
        .groups
        .iter()
        .find(|g| g.frames.contains(&33))
        .expect("the group of frame 33");
    assert!(matches!(&ninety.verdict, Verdict::NotChecked(_)), "{report:?}");
    // Nothing was compared with its stored place, so the report does not claim it fits there.
    assert!(!ninety.stayed_where_stored(), "{report:?}");
    // `max_set_aside` still refuses a pass whose condemned parts hold too much of it: the set-aside
    // side holds 99203 of 325137 points, over a quarter.
    let tight = Settings {
        max_set_aside: 0.25,
        ..s.clone()
    };
    let refused = check(&frames, &tight);
    assert!(
        why(&refused).contains("contradict each other"),
        "{refused:?}"
    );
    assert!(
        refused.set_aside.iter().all(|a| !a) && !refused.moved,
        "{refused:?}"
    );
    // Without the limit only the condemned side goes: the 90° side is not merely saved by it.
    let blind = Settings {
        max_set_aside: 1.0,
        ..s
    };
    let lost = check(&frames, &blind)
        .set_aside
        .iter()
        .filter(|a| **a)
        .count();
    assert_eq!(lost, 16, "without the limit {lost} of 48 frames go");
}

/// A side turned by 90 degrees that nothing links and that has no other place to be compared
/// with: it stays, but the check has not shown that it is right there.
#[test]
fn a_side_with_no_other_place_to_compare_is_not_found_good() {
    let (truth, good) = round_trip();
    let mut frames = good.clone();
    for i in 33..48 {
        put(&mut frames[i], &turned(90.0).then(&truth[i]));
    }
    let report = check(&frames, &Settings::default());
    assert!(report.set_aside.iter().all(|a| !a), "{report:?}");
    assert!(!report.found_good(), "{report:?}");
    assert!(report.partly_judged(), "{report:?}");
    let after = report.apply(&frames);
    for i in 0..48 {
        assert!(same_pose(&after[i], &frames[i]), "frame {i} moved");
    }
}

#[test]
fn a_single_frame_is_only_moved_on_proof() {
    let truth: Vec<Pose> = (0..60)
        .map(|i| orbit(CENTRE, 300.0, i as f64 * 3.0, 30.0))
        .collect();
    let links = noisy_links(&truth, 0.2);
    let (s, cancel) = (Settings::default(), AtomicBool::new(false));
    let others = |i: usize| i != 30;
    // It stands right: its links are predicted as well by its own pose.
    assert!(single(&truth, 30, others, &links, &s, &cancel).is_none());
    let mut wrong = truth.clone();
    wrong[30] = turned(3.0).then(&truth[30]);
    assert!(single(&wrong, 30, others, &links, &s, &cancel).is_some());
    // Too few links to split into two halves.
    let few: Vec<Link> = links
        .iter()
        .filter(|l| l.a == 30 || l.b == 30)
        .take(5)
        .cloned()
        .collect();
    assert!(single(&wrong, 30, others, &few, &s, &cancel).is_none());
    // Links that contradict each other prove nothing.
    let mut torn = links.clone();
    for (k, l) in torn
        .iter_mut()
        .filter(|l| l.a == 30 || l.b == 30)
        .enumerate()
    {
        let x = [
            0.0,
            0.0,
            0.0,
            4.0 * (k % 4) as f64,
            3.0 * (k % 3) as f64,
            0.0,
        ];
        l.rel = Pose::small(&x, l.pivot).then(&l.rel);
    }
    assert!(single(&wrong, 30, others, &torn, &s, &cancel).is_none());
}

#[test]
fn a_hold_out_that_hides_every_frame_proves_nothing() {
    let truth: Vec<Pose> = (0..5).map(step).collect();
    let mut wrong = truth.clone();
    wrong[3] = turned(1.0).then(&truth[3]);
    let links = noisy_links(&truth, 0.1);
    let (s, cancel) = (Settings::default(), AtomicBool::new(false));
    let middles = vec![DVec3::new(0.0, 300.0, 0.0); 5];
    let h = holdout(
        &wrong,
        &truth,
        &middles,
        &[0, 1, 2, 3, 4],
        &links,
        &s,
        &cancel,
    );
    let h = h.expect("not cancelled");
    assert!(h.short.links == 0 && !h.better(&s), "{h:?}");
}

#[test]
fn dense_pass_with_sparse_views_checks_most_frames() {
    use rayon::prelude::*;
    use scancraft_core::DepthMap;
    use scancraft_slam::FreeSpaceView;

    let shape = bracket();
    let cam = PICTURE;
    let n = 1000usize;
    let truth: Vec<Pose> = (0..n)
        .map(|i| {
            orbit(
                CENTRE,
                300.0,
                390.0 * i as f64 / n as f64,
                32.0 + 8.0 * (i as f64 * 0.04).sin(),
            )
        })
        .collect();
    // Apply a small smooth drift and punch scattered 3% depth dropouts into the depth maps so
    // the conservative 12x12 FreeSpaceView erodes to < 5% valid cells, mimicking real captures.
    let frames: Vec<KeyframeData> = truth
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let mut d = depth(&|q| shape.sdf(q), p, cam);
            let drifted = motion(CENTRE, 0.004 * i as f64, DVec3::new(0.01 * i as f64, 0.0, 0.0))
                .then(p);
            let mut kf = store(i as u64, &d, &drifted, 2);
            // Replace view with one made from a depth map with 3% scattered zero dropouts.
            let mut seed = (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
            for raw in &mut d.data {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                if *raw != 0 && (seed % 100) < 3 {
                    *raw = 0;
                }
            }
            let k = d.intrinsics.expect("intrinsics");
            kf.view = FreeSpaceView::from_depth(
                &DepthMap::new(d.width, d.height, d.scale_mm, d.data).with_intrinsics(k),
                2,
            );
            kf
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let not_checked: usize = report
        .groups
        .iter()
        .filter(|g| matches!(g.verdict, Verdict::NotChecked(_)))
        .map(|g| g.frames.len())
        .sum();
    let after = report.apply(&frames);
    let before_w = worst(&frames, &truth);
    let after_w = worst(&after, &truth);
    eprintln!(
        "dense_pass: {:?}, moved={}, not_checked={not_checked}/{n}, groups={}, before={before_w:?}, after={after_w:?}",
        report.decision,
        report.moved,
        report.groups.len(),
    );
    assert_eq!(report.decision, Decision::Changed);
    assert!(report.moved);
    assert!(
        not_checked * 10 <= n,
        "too many not-checked frames: {not_checked}/{n}"
    );
    assert!(
        report.groups.len() <= 20,
        "too many fragmented groups: {}",
        report.groups.len()
    );
    assert!(
        after_w.0 < before_w.0 * 0.5 && after_w.1 < before_w.1 * 0.5,
        "drift not removed: before={before_w:?}, after={after_w:?}"
    );
}

#[test]
fn flat_walled_part_links_across_flat_sides_without_splitting() {
    use rayon::prelude::*;

    // A nearly flat wall with a slight curved ridge along it should mark its continuous sliding
    // direction as weak rather than failing `lead < clear_lead` as a discrete rival.
    let flat_wall = |p: DVec3| {
        let q = p - CENTRE;
        let box_d = {
            let d = q.abs() - DVec3::new(90.0, 20.0, 70.0);
            d.max(DVec3::ZERO).length() + d.x.max(d.y).max(d.z).min(0.0)
        };
        let seam = (q.z - 0.8 * (q.x * 0.04).sin()).abs() - 0.4;
        box_d.min(seam.max(q.y + 20.0).max(-q.y - 22.0))
    };
    let ps = PairSettings::default();
    let (fa, fb) = (
        orbit(CENTRE, 260.0, 88.0, 5.0),
        orbit(CENTRE, 260.0, 92.0, 5.0),
    );
    let wall_pair = pair_of(&flat_wall, &fa, &fb, &between(&fa, &fb), &ps);
    assert!(
        wall_pair.lead >= ps.clear_lead,
        "continuous flat slide misclassified as discrete rival: {}",
        tell(&wall_pair)
    );
    assert!(
        wall_pair.weak >= 1 && wall_pair.weak <= 3,
        "expected sliding directions marked weak: {}",
        tell(&wall_pair)
    );

    // Full 360-degree pass around a box whose 4 vertical corners carry distinct bevels/bosses,
    // so the whole orbit is held while each mid-face view sees a mostly flat wall.
    let asym_box = |p: DVec3| {
        let q = p - CENTRE;
        let d = q.abs() - DVec3::new(60.0, 45.0, 40.0);
        let core = d.max(DVec3::ZERO).length() + d.x.max(d.y).max(d.z).min(0.0);
        let bump = |cx: f64, cy: f64, cz: f64, r: f64| (q - DVec3::new(cx, cy, cz)).length() - r;
        core.min(bump(58.0, 43.0, 12.0, 8.0))
            .min(bump(-58.0, 43.0, -10.0, 10.0))
            .min(bump(-58.0, -43.0, 8.0, 11.0))
            .min(bump(58.0, -43.0, -14.0, 9.0))
    };
    let n = 72usize;
    let truth: Vec<Pose> = (0..n)
        .map(|i| orbit(CENTRE, 280.0, 360.0 * i as f64 / n as f64, 22.0))
        .collect();
    let frames: Vec<KeyframeData> = truth
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let d = depth(&asym_box, p, PICTURE);
            let drifted = motion(CENTRE, 0.05 * i as f64, DVec3::ZERO).then(p);
            store(i as u64, &d, &drifted, 2)
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let not_checked: usize = report
        .groups
        .iter()
        .filter(|g| matches!(g.verdict, Verdict::NotChecked(_)))
        .map(|g| g.frames.len())
        .sum();
    let after = report.apply(&frames);
    let before_w = worst(&frames, &truth);
    let after_w = worst(&after, &truth);
    assert_eq!(report.decision, Decision::Changed, "{:?}", report.groups);
    assert!(
        report.set_aside.iter().all(|a| !a),
        "right frames set aside: {:?}",
        report.groups
    );
    assert!(
        not_checked * 10 <= n,
        "box pass fragmented: {not_checked}/{n} not checked, groups={:?}",
        report.groups
    );
    assert!(
        after_w.0 < before_w.0 * 0.5,
        "drift not reduced: before={before_w:?}, after={after_w:?}"
    );
}

#[test]
fn summary_reports_unchecked_and_weakly_held_passes_honestly() {
    use rayon::prelude::*;

    // 1. A pass with a large unchecked side must name it and not claim all others improved.
    let (_, gap_frames) = pass_of(&bracket(), (0..26).chain(35..49), |i| {
        turned(3.0 * i.min(25) as f64 / 25.0)
    });
    let gap_report = check(&gap_frames, &Settings::default());
    let gap_summary = gap_report.summary();
    assert_eq!(gap_report.decision, Decision::Changed, "{gap_summary}");
    assert!(
        gap_summary.contains("not checked")
            && !gap_summary.contains("the places of the others improved"),
        "{gap_summary}"
    );

    // 2. A firmly held closed pass on the bracket has no weak-shape warning.
    let n_b = 48usize;
    let (_, bracket_frames) = pass_of(&bracket(), 0..n_b, |i| turned(2.5 * i as f64 / n_b as f64));
    let bracket_report = check(&bracket_frames, &Settings::default());
    let bracket_summary = bracket_report.summary();
    assert_eq!(bracket_report.decision, Decision::Changed, "{bracket_summary}");
    assert!(!bracket_summary.contains("weakly"), "{bracket_summary}");
    assert!(
        bracket_summary.contains("moved to a better place"),
        "{bracket_summary}"
    );

    // 3. A nearly-round smooth jar (cylinder r=50, h=110 with a slight 1.5 mm ridge/oval
    // asymmetry) is refined, but its summary warns honestly that shape holds one direction
    // only weakly.
    let jar = |p: DVec3| {
        let q = p - CENTRE;
        let ang = q.y.atan2(q.x);
        let r = 48.0 + 12.0 * (q.z * 0.045).cos() + 4.5 * ang.cos() + 2.5 * (2.0 * ang).sin();
        let radial = (q.x.hypot(q.y) - r) * 0.7;
        let vert = q.z.abs() - 55.0;
        radial.max(vert)
    };
    let n = 48usize;
    let truth: Vec<Pose> = (0..n)
        .map(|i| orbit(CENTRE, 260.0, 360.0 * i as f64 / n as f64, 18.0))
        .collect();
    let jar_frames: Vec<KeyframeData> = truth
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let d = depth(&jar, p, PICTURE);
            let drifted =
                motion(CENTRE, 0.08 * i as f64, DVec3::new(0.15 * i as f64, 0.0, 0.10 * i as f64))
                    .then(p);
            store(i as u64, &d, &drifted, 2)
        })
        .collect();
    let jar_report = check(&jar_frames, &Settings::default());
    let jar_summary = jar_report.summary();
    assert_eq!(jar_report.decision, Decision::Changed, "{jar_summary} {:?}", jar_report.free);
    assert!(!jar_report.free.is_empty(), "{jar_summary}");
    assert!(jar_summary.contains("weakly"), "{jar_summary}");
}

#[test]
fn summary_counts_the_frames_that_actually_moved_and_says_why_none_did() {
    // One frame 3 degrees off among 48: only it moves. The summary must count the moved frames,
    // not the size of the main group, and must not claim the others improved.
    let (_, frames) = pass_of(&block_with_boss(), 0..48, |i| {
        turned(if i == 20 { 3.0 } else { 0.0 })
    });
    let report = check(&frames, &Settings::default());
    assert!(report.moved, "{report:?}");
    let summary = report.summary();
    assert!(summary.contains("1 frame moved to a better place"), "{summary}");
    assert!(
        !summary.contains("the places of the others improved"),
        "{summary}"
    );

    // Set aside only, nothing moved: the summary names the reason the poses were left alone.
    let (truth, good) = round_trip();
    let mut frames = good.clone();
    for i in 30..48 {
        put(
            &mut frames[i],
            &motion(CENTRE, 180.0, DVec3::ZERO).then(&truth[i]),
        );
    }
    let report = check(&frames, &Settings::default());
    assert_eq!(report.decision, Decision::Changed, "{report:?}");
    assert!(!report.moved, "{report:?}");
    let summary = report.summary();
    assert!(summary.contains("18 frames set aside"), "{summary}");
    assert!(
        !summary.contains("Nothing to improve"),
        "changed pass must not say Nothing to improve: {summary}"
    );
    assert!(
        summary.contains("fit each other as stored") || summary.contains("No clear gain"),
        "the reason nothing moved is dropped: {summary}"
    );
}

#[test]
fn summaries_use_plain_words_and_never_contradict_themselves() {
    // The third review found untrue or unclear sentences: "free space between the frames",
    // "predict hidden frames", "fit each other to within a millimetre", and "0 frames set
    // aside, the places of the others improved". No summary may contain them, and a changed
    // pass says what it did, by count.
    let (_, frames) = pass_of(&block_with_boss(), 0..48, |i| {
        turned(if i == 20 { 3.0 } else { 0.0 })
    });
    let moved = check(&frames, &Settings::default());
    let (truth, good) = round_trip();
    let mut turned_frames = good.clone();
    for i in 30..48 {
        put(
            &mut turned_frames[i],
            &motion(CENTRE, 180.0, DVec3::ZERO).then(&truth[i]),
        );
    }
    let aside = check(&turned_frames, &Settings::default());
    let sound = check(good, &Settings::default());
    for (name, report) in [("moved", &moved), ("aside", &aside), ("sound", &sound)] {
        let s = report.summary();
        for bad in [
            "free space",
            "predict hidden",
            "within a millimetre",
            "0 frames set aside",
            "the places of the others improved",
            "Nothing to improve",
        ] {
            assert!(!s.contains(bad), "{name} summary still says {bad:?}: {s}");
        }
    }
    let s = moved.summary();
    assert!(s.contains("moved to a better place"), "{s}");
    assert!(!s.contains("set aside"), "{s}");
}

#[test]
fn nothing_to_improve_is_said_only_when_free_space_was_judged_and_nothing_is_unchecked() {
    // Frames from two sides that share no surface: the second side is not checked, so the
    // "nothing to improve" sentence must say so instead of claiming the pass is sound.
    let (_, good) = round_trip();
    let frames: Vec<KeyframeData> = (0..14).chain(28..34).map(|i| good[i].clone()).collect();
    let s = Settings {
        min_overlap: 0.4,
        max_turn_deg: 40.0,
        ..Settings::default()
    };
    let report = check(&frames, &s);
    assert!(!report.moved && report.set_aside.iter().all(|a| !a), "{report:?}");
    let text = why(&report);
    assert!(
        text.contains("could not be checked"),
        "unchecked frames are not named: {text}"
    );
    assert!(!text.starts_with("Every frame fits its neighbours as stored."), "{text}");

    // A good pass whose views are mostly eroded by dropouts: the free space between the frames
    // could not be checked everywhere, and the sentence must say so.
    use rayon::prelude::*;
    use scancraft_core::DepthMap;
    use scancraft_slam::FreeSpaceView;
    let shape = bracket();
    let truth: Vec<Pose> = (0..48)
        .map(|i| orbit(CENTRE, 300.0, 390.0 * i as f64 / 48.0, 32.0 + 8.0 * (i as f64 * 0.35).sin()))
        .collect();
    let frames: Vec<KeyframeData> = truth
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let mut d = depth(&|q| shape.sdf(q), p, PICTURE);
            let mut seed = (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
            for raw in &mut d.data {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                if *raw != 0 && (seed % 100) < 3 {
                    *raw = 0;
                }
            }
            let k = d.intrinsics.expect("intrinsics");
            let mut kf = store(i as u64, &d, p, 2);
            kf.view = FreeSpaceView::from_depth(
                &DepthMap::new(d.width, d.height, d.scale_mm, d.data).with_intrinsics(k),
                2,
            );
            kf
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let text = why(&report);
    eprintln!("sparse good pass: {text}");
    assert!(
        text.contains("empty space") && text.contains("could not be checked"),
        "the unchecked empty space is not named: {text}"
    );
}

/// Two turns round the block with its boss, scanner noise, and free space worn down by 1 % of
/// depth dropouts; the frames from 140 on are stored turned by a quarter about the upright axis.
/// The sides look alike, so only free space at the boss tells the turned frames from right ones,
/// and the dropouts leave little of it to judge.
fn quarter_turned_with_sparse_views(seed: u64) -> (Vec<Pose>, Vec<KeyframeData>) {
    use rayon::prelude::*;
    use scancraft_slam::FreeSpaceView;
    let shape = block_with_boss();
    let truth: Vec<Pose> = (0..200)
        .map(|i| {
            let t = i as f64 / 100.0;
            orbit(CENTRE, 300.0, 3.7 * i as f64, 32.0 + 8.0 * (t * 17.0).sin())
        })
        .collect();
    let turn = motion(DVec3::ZERO, 90.0, DVec3::ZERO);
    let frames = truth
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let mut d = depth(&|q| shape.sdf(q), p, Camera::FULL);
            noise::noisy_depth(&mut d, noise::seed_for(seed, "block"), i as u64);
            let mut f = store(i as u64, &d, p, 4);
            let mut state = (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
            for raw in &mut d.data {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                if state % 100 == 0 {
                    *raw = 0;
                }
            }
            f.view = FreeSpaceView::from_depth(&d, 4);
            if i >= 140 {
                put(&mut f, &turn.then(p));
            }
            f
        })
        .collect();
    (truth, frames)
}

/// Share of the kept frames more than 1 degree or 5 mm off, tied by the first frame.
fn wrong_share(frames: &[KeyframeData], truth: &[Pose]) -> f64 {
    let first = frames.iter().position(|f| !f.discarded).unwrap_or(0);
    let tie = truth[first].then(&Pose::of(&frames[first].pose).inverse());
    let (mut wrong, mut all) = (0usize, 0usize);
    for (f, t) in frames.iter().zip(truth).filter(|(f, _)| !f.discarded) {
        let off = tie.then(&Pose::of(&f.pose)).then(&t.inverse());
        let mm = off.apply(CENTRE).distance(CENTRE);
        wrong += usize::from(off.angle_deg() > 1.0 || mm > 5.0);
        all += 1;
    }
    wrong as f64 / all.max(1) as f64
}

#[test]
fn a_sparse_pass_whose_free_space_cannot_be_judged_is_not_made_worse() {
    // A quarter of the pass (frames 140..200) is turned 90° and every view is sparse. The base cut
    // the quarter on the pass-wide fit bar, below these shares; the view-referenced rule judges its
    // fit against right pairs of this pass at the same difference between the views, and there it is
    // not clearly worse, so fit alone says nothing and the quarter stays where it is stored. What
    // must hold: no right frame is set aside, the wrong share does not rise, and the pass says
    // plainly that it was left as stored and that the sparse views could not be checked everywhere.
    let mut failed = Vec::new();
    for seed in [11, 12, 13] {
        let (truth, frames) = quarter_turned_with_sparse_views(seed);
        let report = check(&frames, &Settings::default());
        let right_aside = report.set_aside[..140].iter().filter(|a| **a).count();
        let (before, after) = (
            wrong_share(&frames, &truth),
            wrong_share(&report.apply(&frames), &truth),
        );
        let aside = report.set_aside.iter().filter(|a| **a).count();
        eprintln!(
            "seed {seed}: wrong {:.1} -> {:.1} %, {aside} aside ({right_aside} right), {}",
            100.0 * before,
            100.0 * after,
            report.summary()
        );
        for g in &report.groups {
            eprintln!(
                "  frames {}..{} ({} points): {:?}",
                g.frames[0],
                g.frames[g.frames.len() - 1],
                g.points,
                g.verdict
            );
        }
        if right_aside > 0
            || after > before + 1e-9
            || aside > 0
            || report.moved
            || !why(&report).starts_with("Every frame fits its neighbours as stored")
            || !why(&report).contains("too few depth points")
        {
            failed.push((seed, right_aside, after));
        }
    }
    assert!(failed.is_empty(), "{failed:?}");
}

#[test]
fn a_brick_that_holds_only_thanks_to_all_its_links_is_repaired_and_not_called_shapeless() {
    // Two turns round a brick seen from 425 mm, the second half drifting. Counting at most six
    // links a frame, more than a fifth of the frames looks free; counting every link, fewer.
    use rayon::prelude::*;
    let shape = brick();
    let truth: Vec<Pose> = (0..200)
        .map(|i| {
            let up = 32.0 + 8.0 * (i as f64 * 0.17).sin();
            orbit(CENTRE, 425.0, 3.7 * i as f64, up)
        })
        .collect();
    let frames: Vec<KeyframeData> = truth
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let mut d = depth(&|q| shape.sdf(q), p, Camera::FULL);
            noise::noisy_depth(&mut d, noise::seed_for(11, "brick"), i as u64);
            let mut f = store(i as u64, &d, p, 4);
            let drift = 1.5 * i.saturating_sub(100) as f64;
            put(&mut f, &motion(DVec3::ZERO, drift, DVec3::ZERO).then(p));
            f
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let (before, after) = (
        wrong_share(&frames, &truth),
        wrong_share(&report.apply(&frames), &truth),
    );
    eprintln!(
        "brick: wrong {:.1} -> {:.1} %, {} {:?}",
        100.0 * before,
        100.0 * after,
        report.summary(),
        report.free
    );
    assert!(
        report.decision == Decision::Changed && after < 0.02,
        "{}",
        report.summary()
    );
    // The capped count is still what the warning names: here more than a fifth.
    let few: usize = report.free[0]
        .split_whitespace()
        .next()
        .and_then(|n| n.parse().ok())
        .expect("a count");
    assert!(few * 5 > 200, "{:?}", report.free);
}

#[test]
fn a_pass_with_worn_views_is_still_repaired() {
    // 3 % of the depth pixels are missing, so hardly a cell of a view is left: without the
    // measured surface standing in, hardly any two frames can be compared.
    use rayon::prelude::*;
    use scancraft_slam::FreeSpaceView;
    let shape = bracket();
    let truth: Vec<Pose> = (0..100).map(step).collect();
    let frames: Vec<KeyframeData> = truth
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let mut d = depth(&|q| shape.sdf(q), p, PICTURE);
            let mut f = store(i as u64, &d, p, 2);
            let mut state = (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
            for raw in &mut d.data {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                if state % 100 < 3 {
                    *raw = 0;
                }
            }
            f.view = FreeSpaceView::from_depth(&d, 2);
            if i >= 70 {
                put(&mut f, &turned(20.0).then(p));
            }
            f
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let (before, after) = (
        wrong_share(&frames, &truth),
        wrong_share(&report.apply(&frames), &truth),
    );
    let not_checked: usize = report
        .groups
        .iter()
        .filter(|g| matches!(g.verdict, Verdict::NotChecked(_)))
        .map(|g| g.frames.len())
        .sum();
    eprintln!(
        "worn views: wrong {:.1} -> {:.1} %, {}",
        100.0 * before,
        100.0 * after,
        report.summary()
    );
    assert!(
        report.decision == Decision::Changed && after < 0.02 && not_checked <= 10,
        "{}",
        report.summary()
    );
}

#[test]
fn links_that_only_the_loosened_limits_admit_are_dropped_when_nothing_can_be_proven_with_them() {
    // Two sides of the block with a gap, the first drifting. The limits that follow a frame's own
    // neighbours downwards let poor fits in, and with them the hold-out proves nothing.
    let shape = block_with_boss();
    let truth: Vec<Pose> = (0..26).chain(33..47).map(step).collect();
    let frames: Vec<KeyframeData> = truth
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let mut d = depth(&|q| shape.sdf(q), p, PICTURE);
            // The noise of this pass in `hard_passes` (seed 11), where the case was found.
            noise::noisy_depth(&mut d, noise::seed_for(11, "block"), 108 + i as u64);
            let mut f = store(i as u64, &d, p, 2);
            put(&mut f, &turned(3.0 * i.min(25) as f64 / 25.0).then(p));
            f
        })
        .collect();
    let mut trace = scancraft_refine::Trace::default();
    let report = scancraft_refine::refine_pass_traced(
        &stored(&frames),
        &Settings::default(),
        &AtomicBool::new(false),
        &mut trace,
    )
    .expect("not cancelled");
    let again = trace.lines.iter().any(|l| l.contains("without the loosened limits"));
    let (before, after) = (
        wrong_share(&frames, &truth),
        wrong_share(&report.apply(&frames), &truth),
    );
    eprintln!(
        "loosened: again {again}, wrong {:.1} -> {:.1} %, {}",
        100.0 * before,
        100.0 * after,
        report.summary()
    );
    assert!(again && report.moved && after < 0.02, "{}", report.summary());
}

#[test]
fn thin_walls_are_not_called_free_space_through_closed_gaps() {
    // Five parallel 1.6 mm thin fins on a base plate, scanned from far (360 mm, where the edge
    // filter strips the narrow fins from `registration`) and close (220 mm, where they survive).
    // Even with zero extra dropouts, `FreeSpaceView` erodes around the fins and activates the
    // measured-surface fallback: a closed or stripped gap over the plate must not call the fins
    // free space and set aside right frames.
    use rayon::prelude::*;
    use scancraft_synth::sdf::Shape;

    let mut parts_v = vec![
        Shape::Box {
            center: [0.0, 0.0, 15.0],
            half: [50.0, 40.0, 6.0],
            round: 1.0,
        },
        Shape::Cylinder {
            a: [35.0, 26.0, 20.0],
            b: [35.0, 26.0, 38.0],
            radius: 8.0,
        },
    ];
    for k in -2..=2 {
        parts_v.push(Shape::Box {
            center: [k as f64 * 12.0, 0.0, 33.0],
            half: [0.8, 32.0, 12.0],
            round: 0.1,
        });
    }
    let heatsink = Shape::union(parts_v);
    let truth: Vec<Pose> = (0..60)
        .map(|i| {
            let dist = if i < 40 { 360.0 } else { 220.0 };
            let az = if i < 40 {
                360.0 * i as f64 / 40.0
            } else {
                20.0 + 180.0 * (i - 40) as f64 / 20.0
            };
            orbit(CENTRE, dist, az, 55.0 + 8.0 * (i as f64 * 0.2).sin())
        })
        .collect();
    let frames: Vec<KeyframeData> = truth
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let mut d = depth(&|q| heatsink.sdf(q), p, Camera::FULL);
            noise::noisy_depth(&mut d, noise::seed_for(320, "heatsink"), i as u64);
            store(i as u64, &d, p, 4)
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let aside = report.set_aside.iter().filter(|a| **a).count();
    assert_eq!(aside, 0, "right frames set aside: {}", report.summary());
    assert!(
        !report.moved,
        "exact-truth heatsink must not move: {}",
        report.summary()
    );
}

#[test]
fn a_contaminated_main_group_on_a_sparse_pass_does_not_set_aside_right_frames() {
    // Seed 101 of the sparse block pass: before checking `main` against itself, 38 wrong frames
    // merged into `main` and 57 right frames were set aside (wrong share rose 29.7 -> 30.7 %).
    // The base then cut the turned quarter on the pass-wide fit bar (wrong share below 5 %); the
    // view-referenced rule leaves it where it is stored, not clearly worse than right pairs of this
    // pass at its own difference between the views. The regression this test guards must not come
    // back: no right frame set aside, the wrong share not rising, the pass left as stored and saying so.
    let (truth, frames) = quarter_turned_with_sparse_views(101);
    let report = check(&frames, &Settings::default());
    let right_aside = report.set_aside[..140].iter().filter(|a| **a).count();
    let (before, after) = (
        wrong_share(&frames, &truth),
        wrong_share(&report.apply(&frames), &truth),
    );
    eprintln!(
        "sparse seed 101: wrong {:.1} -> {:.1} %, {right_aside} right aside, {}",
        100.0 * before,
        100.0 * after,
        report.summary()
    );
    for g in &report.groups {
        eprintln!(
            "  frames {}..{} ({} points): {:?}",
            g.frames[0],
            g.frames[g.frames.len() - 1],
            g.points,
            g.verdict
        );
    }
    assert_eq!(right_aside, 0, "{}", report.summary());
    assert!(
        after <= before + 1e-9,
        "{before} -> {after}: {}",
        report.summary()
    );
    assert!(
        !report.moved && report.set_aside.iter().all(|a| !a),
        "{}",
        report.summary()
    );
    assert!(
        why(&report).starts_with("Every frame fits its neighbours as stored"),
        "{}",
        report.summary()
    );
}

#[test]
fn a_half_turned_brick_pass_never_reports_improved_while_half_wrong() {
    // Two turns round the brick with the second half turned by 72 degrees (seed 101): before
    // checking `main` against itself, frames from both halves merged on flat faces, 26 right
    // frames were set aside, and 48 % stayed wrong while the summary reported "improved".
    use rayon::prelude::*;
    let shape = brick();
    let n = 200usize;
    let truth: Vec<Pose> = (0..n)
        .map(|i| {
            let up = 32.0 + 8.0 * (i as f64 * 0.17).sin();
            orbit(CENTRE, 300.0, 3.7 * i as f64, up)
        })
        .collect();
    let turn72 = motion(DVec3::ZERO, 72.0, DVec3::ZERO);
    let frames: Vec<KeyframeData> = truth
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let mut d = depth(&|q| shape.sdf(q), p, Camera::FULL);
            noise::noisy_depth(&mut d, noise::seed_for(101, "brick"), i as u64);
            let mut f = store(i as u64, &d, p, 4);
            if i * 2 >= n {
                put(&mut f, &turn72.then(p));
            }
            f
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let after = wrong_share(&report.apply(&frames), &truth);
    let right_aside = report.set_aside[..100].iter().filter(|a| **a).count();
    eprintln!(
        "brick fifthturn seed 101: wrong -> {:.1} %, {right_aside} right aside, {}",
        100.0 * after,
        report.summary()
    );
    // Either refused (unchanged, 0 aside), or cleanly solved (one half kept, < 2% wrong).
    assert!(
        matches!(report.decision, Decision::Unchanged(_)) || (after < 0.02 && right_aside == 0),
        "must not claim improved while half wrong: {}",
        report.summary()
    );
}

#[test]
fn a_good_open_rim_cup_pass_is_left_bit_for_bit() {
    // Exact-truth noisy pass of an open-rim cup (3 mm wall, handle + side boss): previously the
    // strict second try passed hold-out on noise with 1 far frame and 0 individually proven, then
    // cleared `changed` and moved all 69 frames of `main`, degrading worst error to 0.64 deg / 2.2 mm.
    use rayon::prelude::*;
    use scancraft_synth::sdf::Shape;

    let outer = Shape::Cylinder {
        a: [0.0, 0.0, 0.0],
        b: [0.0, 0.0, 55.0],
        radius: 36.0,
    };
    let inner = Shape::Cylinder {
        a: [0.0, 0.0, 5.0],
        b: [0.0, 0.0, 62.0],
        radius: 33.0,
    };
    let handle = Shape::Box {
        center: [40.0, 0.0, 28.0],
        half: [8.0, 5.0, 18.0],
        round: 1.5,
    };
    let boss = Shape::Cylinder {
        a: [-34.0, 12.0, 12.0],
        b: [-42.0, 12.0, 12.0],
        radius: 6.0,
    };
    let cup = Shape::union(vec![Shape::subtract(outer, vec![inner]), handle, boss]);
    let n = 72usize;
    let truth: Vec<Pose> = (0..n)
        .map(|i| {
            orbit(
                CENTRE,
                300.0,
                360.0 * i as f64 / n as f64,
                42.0 + 10.0 * (i as f64 * 0.19).sin(),
            )
        })
        .collect();
    let frames: Vec<KeyframeData> = truth
        .par_iter()
        .enumerate()
        .map(|(i, p)| {
            let mut d = depth(&|q| cup.sdf(q), p, Camera::FULL);
            noise::noisy_depth(&mut d, noise::seed_for(302, "open_rim_cup"), i as u64);
            store(i as u64, &d, p, 4)
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let bit_identical = report.poses.iter().zip(&frames).all(|(p, f)| *p == f.pose);
    let aside = report.set_aside.iter().filter(|a| **a).count();
    assert!(
        !report.moved && bit_identical && aside == 0,
        "good open-rim cup pass was modified: moved={} aside={} {}",
        report.moved,
        aside,
        report.summary()
    );
}

#[test]
fn a_group_without_evidence_is_not_carried_across_a_jump() {
    // Two sides of the block separated by a 78-degree gap (no shared surface). The first side
    // jumps by 10 degrees half-way through (frames 13..26); the second side (frames 26..40) has
    // zero evidence against the main part and two candidate places (before or after the jump).
    // It must be left where it was, and the summary must say its place could not be determined.
    let shape = block_with_boss();
    let truth: Vec<Pose> = (0..26).chain(45..59).map(step).collect();
    let frames: Vec<KeyframeData> = truth
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let mut f = take(&|q| shape.sdf(q), i as u64, p);
            if (13..26).contains(&i) {
                put(&mut f, &turned(10.0).then(p));
            }
            f
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let summary = report.summary();
    let (before, after) = (
        wrong_share(&frames, &truth),
        wrong_share(&report.apply(&frames), &truth),
    );
    let carried_unchanged = (26..40).all(|i| report.poses[i] == frames[i].pose);
    eprintln!(
        "gap half-way 10: wrong {:.1} -> {:.1} %, kept_unmoved={carried_unchanged}, {summary}",
        100.0 * before,
        100.0 * after,
    );
    assert!(
        carried_unchanged,
        "unchecked group was carried across a jump: {summary}"
    );
    assert!(
        after <= before && after < 0.05,
        "wrong share rose {before:.3} -> {after:.3}: {summary}"
    );
    assert!(
        summary.contains("could not be determined"),
        "summary must warn that the group's place could not be determined: {summary}"
    );
}

#[test]
fn summary_warns_on_flat_faced_symmetry_and_sparse_changed_passes() {
    // 1. A symmetric cube (60x60x60 mm) has flat surfaces dominating every view: the check
    // cannot rule out 90- or 180-degree turns without a telling feature, and must say so.
    use scancraft_synth::sdf::Shape;
    let cube = Shape::Box {
        center: [0.0, 0.0, 30.0],
        half: [30.0, 30.0, 30.0],
        round: 1.0,
    };
    let n = 48usize;
    let truth: Vec<Pose> = (0..n)
        .map(|i| orbit(CENTRE, 300.0, 360.0 * i as f64 / n as f64, 34.0))
        .collect();
    let turn90 = motion(CENTRE, 90.0, DVec3::ZERO);
    let frames: Vec<KeyframeData> = truth
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let mut f = take(&|q| cube.sdf(q), i as u64, p);
            let drift = turned(2.5 * i as f64 / n as f64);
            let posed = if i >= n / 2 {
                turn90.then(&drift).then(p)
            } else {
                drift.then(p)
            };
            put(&mut f, &posed);
            f
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let summary = report.summary();
    eprintln!("sym cube summary: {summary}");
    assert!(
        summary.to_lowercase().contains("flat surfaces")
            && (summary.contains("90") || summary.contains("180")),
        "flat-surface 90/180-degree warning missing: {summary}"
    );

    // 2. A sparse-view pass that changes (moves) must still name that free space could not be
    // checked everywhere.
    use scancraft_core::DepthMap;
    use scancraft_slam::FreeSpaceView;
    let shape = bracket();
    let sparse_frames: Vec<KeyframeData> = (0..40)
        .map(|i| {
            let p = orbit(CENTRE, 300.0, 360.0 * i as f64 / 40.0, 32.0);
            let mut d = depth(&|q| shape.sdf(q), &p, PICTURE);
            let mut seed = (i as u64 + 7).wrapping_mul(0x9E37_79B9_7F4A_7C15);
            for raw in &mut d.data {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                if *raw != 0 && (seed % 100) < 3 {
                    *raw = 0;
                }
            }
            let k = d.intrinsics.expect("intrinsics");
            let mut kf = store(i as u64, &d, &p, 2);
            kf.view = FreeSpaceView::from_depth(
                &DepthMap::new(d.width, d.height, d.scale_mm, d.data).with_intrinsics(k),
                2,
            );
            put(&mut kf, &turned(2.5 * i as f64 / 40.0).then(&p));
            kf
        })
        .collect();
    let sparse_report = check(&sparse_frames, &Settings::default());
    let sparse_summary = sparse_report.summary();
    eprintln!("sparse moved summary: {sparse_summary}");
    assert!(
        sparse_report.moved
            && sparse_summary.contains("empty space")
            && sparse_summary.contains("could not be checked")
            && !sparse_summary.contains("Flat surfaces"),
        "sparse-view warning dropped or false flat-surface warning on bracket: {sparse_summary}"
    );
}

#[test]
fn flat_turn_warning_only_when_the_check_changed_the_pass() {
    // Third review, finding 3: the "Flat surfaces dominate ..." warning showed on fault-free
    // passes the check left exactly as stored, right after "Nothing to improve". The warning
    // now belongs to a pass the check changed; a pass left as stored gets none, however flat
    // the part is.
    let shape = brick();
    let scene = |q: DVec3| shape.sdf(q);
    let ring_of = |k: usize| -> Pose {
        orbit(CENTRE, 300.0, 3.7 * k as f64, 32.0 + 8.0 * (k as f64 * 0.17).sin())
    };
    // A fault-free ring of a flat-faced part, left exactly as stored. Before the fix the
    // flat-surface warning was set on this pass.
    let frames: Vec<KeyframeData> = (0..48)
        .map(|i| {
            let truth = ring_of(i);
            let d = depth(&scene, &truth, PICTURE);
            let mut f = store(i as u64, &d, &truth, 4);
            put(&mut f, &truth);
            f
        })
        .collect();
    let report = check(&frames, &Settings::default());
    assert!(!report.moved && report.set_aside.iter().all(|a| !*a));
    assert!(matches!(report.decision, Decision::Unchanged(_)));
    assert!(
        !report.flat_symmetry_risk,
        "flat-surface warning on a pass left exactly as stored: {}",
        report.summary()
    );
    assert!(!report.summary().contains("Flat surfaces"));

    // The warning stays when the check did change the pass: repairing a whole-pass drift on a
    // cube moves every frame, and the flat faces still dominate.
    let cube = scancraft_synth::sdf::Shape::Box {
        center: [0.0, 0.0, 30.0],
        half: [30.0, 30.0, 30.0],
        round: 1.0,
    };
    let n = 48usize;
    let frames: Vec<KeyframeData> = (0..n)
        .map(|i| {
            let truth = orbit(CENTRE, 300.0, 360.0 * i as f64 / n as f64, 34.0);
            let mut f = take(&|q| cube.sdf(q), i as u64, &truth);
            let drift = motion(DVec3::ZERO, 2.5 * i as f64 / n as f64, DVec3::ZERO);
            put(&mut f, &drift.then(&truth));
            f
        })
        .collect();
    let report = check(&frames, &Settings::default());
    assert!(report.moved, "the drift repair should move the pass");
    assert!(
        report.flat_symmetry_risk,
        "the warning was lost on a pass the check changed: {}",
        report.summary()
    );
}
#[test]
fn one_or_two_frame_groups_are_not_set_aside_on_borderline_half_res_fit() {
    // Half-resolution block pass with a 10-degree jump (`block gap 78 half-way 10 half`, seed 101):
    // frame 25 drops out of `main` as a 1-frame group with 0.0% free-space conflict and ~89.5% of
    // usual surface fit, and must not be set aside on a borderline single-frame quality dip.
    let shape = block_with_boss();
    let ring = |i: usize| {
        let t = i as f64 / 100.0;
        orbit(
            CENTRE,
            300.0,
            3.9 * i as f64,
            32.0 + 8.0 * (t * 17.0).sin(),
        )
    };
    let truth: Vec<Pose> = (0..26).chain(45..59).map(ring).collect();
    let frames: Vec<KeyframeData> = truth
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let mut d = depth(&|q| shape.sdf(q), p, PICTURE);
            noise::noisy_depth(&mut d, noise::seed_for(101, "block"), i as u64);
            let mut f = store(i as u64, &d, p, 2);
            if (13..26).contains(&i) {
                put(&mut f, &turned(10.0).then(p));
            }
            f
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let aside = report.set_aside.iter().filter(|a| **a).count();
    let after = wrong_share(&report.apply(&frames), &truth);
    eprintln!(
        "half-res 1-frame group: aside={aside}, wrong -> {:.1} %, {}",
        100.0 * after,
        report.summary()
    );
    assert_eq!(aside, 0, "right 1-frame group was set aside: {}", report.summary());
    assert!(after < 0.02, "{}", report.summary());
}

#[test]
fn midpoint_flat_slide_test_marks_smooth_slide_weak_and_keeps_link_sound() {
    // Two views of the flat-sided brick at 300 mm where the local Hessian looks barely held
    // (`directions[0].1 <= surely_held_mm`, so `directions()` alone sets `weak == 0`) while a
    // restart finds a nearby pose along the flat face: the midpoint flat-slide test must catch it,
    // mark `weak >= 1`, and keep the link sound (`lead >= clear_lead`).
    let shape = brick();
    let ps = PairSettings::default();
    let pose_at = |k: usize| {
        orbit(
            CENTRE,
            300.0,
            3.7 * k as f64,
            32.0 + 8.0 * (k as f64 * 0.17).sin(),
        )
    };
    for (i, j) in [(15usize, 19usize), (18, 19)] {
        let (pa, pb) = (pose_at(i), pose_at(j));
        let mut da = depth(&|q| shape.sdf(q), &pa, Camera::FULL);
        let mut db = depth(&|q| shape.sdf(q), &pb, Camera::FULL);
        noise::noisy_depth(&mut da, noise::seed_for(101, "brick"), i as u64);
        noise::noisy_depth(&mut db, noise::seed_for(101, "brick"), j as u64);
        let fa = store(i as u64, &da, &pa, 4);
        let fb = store(j as u64, &db, &pb, 4);
        let rel = pb.inverse().then(&pa);
        let p = register(&Frame::new(&fa), &Frame::new(&fb), &rel, &ps)
            .expect("brick flat-side pair registers");
        assert!(
            p.directions[0].1 <= ps.surely_held_mm
                && p.weak >= 1
                && p.weakest_share < 0.05
                && p.lead >= ps.clear_lead,
            "pair ({i}, {j}) did not trigger midpoint smooth-slide: weak={} share={:.4} err={:.4} lead={:.2}",
            p.weak,
            p.weakest_share,
            p.directions[0].1,
            p.lead
        );
    }
}

/// A kept frame's error in the pass's own coordinates: tied to the first kept frame, so a
/// global move of the whole pass does not count, but a frame kept at a turned place does.
fn kept_off(after: &[KeyframeData], truth: &[Pose], i: usize, anchor: usize) -> (f64, f64) {
    let tie = truth[anchor].then(&Pose::of(&after[anchor].pose).inverse());
    let got = tie.then(&Pose::of(&after[i].pose));
    (
        got.then(&truth[i].inverse()).angle_deg(),
        got.t.distance(truth[i].t),
    )
}

#[test]
fn a_half_turned_run_is_set_aside_when_its_place_contradicts_the_settled_frames() {
    // Brick, one ring of 200 frames, the second half stored turned 72 degrees about the world
    // origin. Flat faces fit in several places when the boss is out of view, so the check must
    // not keep frames of the turned run at a rival place, nor keep a frame that stays while its
    // neighbours in time were set aside: a frame whose place contradicts the settled frames (free
    // space where they saw surface) is set aside instead.
    let shape = brick();
    let n = 200;
    let ring = |k: usize| {
        orbit(
            CENTRE,
            300.0,
            3.7 * k as f64,
            32.0 + 8.0 * (k as f64 * 0.17).sin(),
        )
    };
    let truth: Vec<Pose> = (0..n).map(ring).collect();
    let frames: Vec<KeyframeData> = (0..n)
        .map(|i| {
            let mut d = depth(&|q| shape.sdf(q), &truth[i], Camera::FULL);
            noise::noisy_depth(&mut d, noise::seed_for(4411, "brick"), i as u64);
            let mut f = store(i as u64, &d, &truth[i], 4);
            put(
                &mut f,
                &motion(DVec3::ZERO, if i * 2 >= n { 72.0 } else { 0.0 }, DVec3::ZERO)
                    .then(&truth[i]),
            );
            f
        })
        .collect();
    let report = check(&frames, &Settings::default());
    let after = report.apply(&frames);
    let anchor = (0..n).find(|&i| !after[i].discarded).expect("a kept frame");
    for i in 0..n {
        if after[i].discarded {
            continue;
        }
        let (deg, mm) = kept_off(&after, &truth, i, anchor);
        assert!(
            deg <= 10.0 && mm <= 40.0,
            "frame {i} kept at {deg:.1} degrees / {mm:.1} mm off (verdict {:?})",
            report.groups.iter().find(|g| g.frames.contains(&i)).map(|g| &g.verdict)
        );
    }
    // No right frame (the first half, stored at its true pose) may be set aside.
    for i in 0..n / 2 {
        assert!(!report.set_aside[i], "right frame {i} set aside");
    }
}

/// A fault-free pass of a small part far away, with noisy depth. The noise gives the pair fits a
/// common bias, and the hidden links carry the same bias, so the hold-out confirms a move that
/// only follows the noise: the check must leave the pass as it was stored, not bend it and call
/// that an improvement. Rule off (move_noise_ratio zero): the pass gets moved about.
#[test]
fn a_fault_free_small_far_pass_is_left_as_stored() {
    let shape = parts::small_part();
    let scene = move |q: DVec3| shape.sdf(q);
    let centre = DVec3::new(0.0, 0.0, 13.5);
    let n = 100;
    let truth: Vec<Pose> = (0..n)
        .map(|i| {
            orbit(
                centre,
                380.0,
                360.0 * i as f64 / n as f64,
                32.0 + 8.0 * (i as f64 * 0.17).sin(),
            )
        })
        .collect();
    let frames: Vec<KeyframeData> = (0..n)
        .map(|i| {
            let mut d = depth(&scene, &truth[i], Camera::FULL);
            noise::noisy_depth(&mut d, noise::seed_for(33, "small"), i as u64);
            store(i as u64, &d, &truth[i], 4)
        })
        .collect();
    let s = Settings::default();
    let report = check(&frames, &s);
    assert!(!report.moved, "a fault-free pass was moved: {report:?}");
    assert!(
        report.set_aside.iter().all(|a| !a),
        "a right frame was set aside: {report:?}"
    );
    let after = report.apply(&frames);
    for i in 0..n {
        assert!(same_pose(&after[i], &frames[i]), "frame {i} moved");
    }
    assert!(why(&report).contains("depth noise"), "{}", why(&report));
    // Rule off: the same pass is moved about.
    let eager = Settings {
        move_noise_ratio: 0.0,
        ..s.clone()
    };
    assert!(check(&frames, &eager).moved, "rule off: nothing moved");
}

/// Third review, finding 4: progress and cancel. On a pass whose check takes seconds, the
/// callback reports the stage and the share done, never backwards, at least every second, and
/// ends at Done; Cancel set 200 ms in ends the check within a second.
#[test]
fn progress_is_monotone_and_cancel_ends_the_check_within_a_second() {
    // The review's brick ring at full resolution with depth noise: the check takes seconds.
    let shape = brick();
    let scene = |q: DVec3| shape.sdf(q);
    let ring_of = |k: usize| -> Pose {
        orbit(CENTRE, 300.0, 3.7 * k as f64, 32.0 + 8.0 * (k as f64 * 0.17).sin())
    };
    let frames: Vec<KeyframeData> = (0..200)
        .map(|i| {
            let mut d = depth(&scene, &ring_of(i), Camera::FULL);
            noise::noisy_depth(&mut d, noise::seed_for(4411, "brick"), i as u64);
            let truth = ring_of(i);
            let mut f = store(i as u64, &d, &truth, 4);
            put(&mut f, &truth);
            f
        })
        .collect();
    let stored = stored(&frames);

    // The seconds are the check's own on a computer that is free for it; other tests running beside it
    // can hold up any one of the runs.
    let measure = || {
        let events: Mutex<Vec<(Instant, &'static str, f64)>> = Mutex::new(Vec::new());
        let t0 = Instant::now();
        let report = refine_pass_with_progress(
            &stored,
            &Settings::default(),
            &AtomicBool::new(false),
            &|p| {
                events.lock().unwrap().push((Instant::now(), p.stage, p.done));
            },
        )
        .expect("not cancelled");
        let seconds = t0.elapsed().as_secs_f64();
        let ev = events.lock().unwrap();
        assert!(ev.len() >= 2, "no progress reported");
        let mut last = 0.0f64;
        let mut max_gap = 0.0f64;
        let mut prev = t0;
        let mut stages: Vec<&str> = Vec::new();
        for (t, stage, done) in ev.iter() {
            assert!(*done >= last - 1e-9, "progress went backwards: {last} -> {done}");
            assert!((0.0..=1.0).contains(done), "share out of range: {done}");
            max_gap = max_gap.max(t.duration_since(prev).as_secs_f64());
            prev = *t;
            last = *done;
            if !stages.contains(stage) {
                stages.push(stage);
            }
        }
        assert_eq!(last, 1.0, "the last report is not Done at 1.0");
        assert_eq!(ev.last().unwrap().1, "Done");
        assert!(stages.len() >= 3, "too few stages: {stages:?}");
        eprintln!(
            "progress: {} reports, stages {stages:?}, largest gap {max_gap:.2}s over a {seconds:.1}s check, decision {:?}",
            ev.len(),
            report.decision
        );
        drop(ev);

        // Cancel set 200 ms in: the check must end within a second.
        let cancel = AtomicBool::new(false);
        let latency = std::thread::scope(|scope| {
            let handle = scope.spawn(|| refine_pass(&stored, &Settings::default(), &cancel));
            std::thread::sleep(std::time::Duration::from_millis(200));
            let set = Instant::now();
            cancel.store(true, Ordering::Relaxed);
            let result = handle.join().expect("the check thread joins");
            assert!(
                matches!(result, Err(Cancelled)),
                "cancel did not stop the check"
            );
            set.elapsed().as_secs_f64()
        });
        eprintln!("cancel: check ended {latency:.2}s after Cancel was set");
        (max_gap, latency)
    };
    let good = |r: &(f64, f64)| r.0 <= 1.0 && r.1 < 1.0;
    let mut runs = vec![measure()];
    while !good(runs.last().unwrap()) && runs.len() < 4 {
        runs.push(measure());
    }
    assert!(good(runs.last().unwrap()), "seconds without progress, seconds to cancel: {runs:?}");
}


#[test]
fn unchecked_frame_stays_where_stored_when_that_place_fits_best() {
    // Review finding 6: a frame the check could not place was carried further off than it was
    // stored. A 200-frame ring round the bracket, stored with a drift of 0.015 degrees a frame:
    // frame 0 stands alone (no link holds it) and is stored exactly right; frame 138 stands alone
    // too and is stored 2.1 degrees off by the drift. The check takes the drift out of the main
    // part. Frame 0's stored place fits the settled frames best (0.81 of the judged surface
    // against 0.56 for the place a far frame's correction carries it to), so it must not be
    // carried off; frame 138's stored place fits badly (0.44, contradicting), so it is still
    // carried to the place that fits and repaired. Before the fix both were carried by the first
    // listed candidate: frame 0 to 2.7 degrees / 12 mm off, and the summary said only
    // "2 frames not checked".
    let n = 200usize;
    let (truth, frames) = pass_with(Camera::FULL, &bracket(), 0..n, |i| turned(0.015 * i as f64));
    let report = check(&frames, &Settings::default());
    let after = report.apply(&frames);
    let err = |fr: &KeyframeData, i: usize| {
        let got = Pose::of(&fr.pose);
        (got.then(&truth[i].inverse()).angle_deg(), got.t.distance(truth[i].t))
    };
    // The scene as built: frame 0 stored exactly right, frame 138 stored wrong by the drift.
    let (d0, m0) = err(&frames[0], 0);
    assert!(d0 < 0.01 && m0 < 0.01, "frame 0 must be stored right: {d0}/{m0}");
    let (d138, m138) = err(&frames[138], 138);
    assert!(
        d138 > 1.0 && m138 > 5.0,
        "frame 138 must be stored wrong by the drift: {d138}/{m138}"
    );
    // The drift of the main part is still repaired.
    assert!(report.moved, "the drift must still be repaired: {}", report.summary());
    let main_err = |fs: &[KeyframeData]| {
        (1..n)
            .filter(|&i| i != 138)
            .map(|i| err(&fs[i], i).0)
            .fold(0.0f64, f64::max)
    };
    let (main_before, main_after) = (main_err(&frames), main_err(&after));
    assert!(
        main_after < main_before,
        "main part not repaired: {main_before} -> {main_after}"
    );
    // Frame 0 is not carried further off than it was stored, and not set aside.
    let (d1, m1) = err(&after[0], 0);
    assert!(
        !after[0].discarded,
        "a right frame is not set aside: {}",
        report.summary()
    );
    assert!(
        d1 <= d0 + 0.1 && m1 <= m0 + 0.3,
        "unchecked frame 0 carried further off than stored: {d0}/{m0} -> {d1}/{m1}; {}",
        report.summary()
    );
    // What stays bit for bit, the text says so.
    if same_pose(&after[0], &frames[0]) {
        assert!(
            report.summary().contains("left where it was stored"),
            "the summary must say frame 0 stays where it was stored: {}",
            report.summary()
        );
    }
    // Frame 138 is still carried to the place that fits and repaired.
    let (e1, f1) = err(&after[138], 138);
    assert!(
        e1 < d138 && f1 < m138,
        "frame 138's repair is lost: {d138}/{m138} -> {e1}/{f1}; {}",
        report.summary()
    );
}

