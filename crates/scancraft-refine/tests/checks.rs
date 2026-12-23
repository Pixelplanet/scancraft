//! The check on small made-up scenes. Most tests also switch the rule they are about off, and show
//! that the fault then gets through.

#[path = "../examples/support/parts.rs"]
mod parts;

use glam::{DQuat, DVec3};
use parts::{bracket, cylinder, depth, motion, orbit, put, store, stored, Camera};
use scancraft_refine::frame::Frame;
use scancraft_refine::graph::{solve, Link};
use scancraft_refine::holdout::holdout;
use scancraft_refine::math::{Pose, M6};
use scancraft_refine::pair::{register, Pair, PairSettings};
use scancraft_refine::{refine_pass, Cancelled, Decision, Report, Settings, Verdict};
use scancraft_slam::KeyframeData;
use std::sync::atomic::AtomicBool;
use std::sync::OnceLock;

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
        assert!(!pair.sound(&s) && pair.weak > 0, "{}", tell(&pair));
    }
    // Without the disturbed starts both are called sound and fully held, a groove apart.
    let (here, there) = (at(0.0, &blind), at(5.0, &blind));
    assert!(
        here.sound(&blind) && there.sound(&blind) && here.weak == 0 && there.weak == 0,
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
    assert_eq!(report.decision, Decision::Changed, "{report:?}");
    let after = report.apply(&frames);
    assert!(
        (0..48).all(|i| i == 20 || same_pose(&after[i], &frames[i]) && !after[i].discarded),
        "{:?}",
        report.set_aside
    );
    let (deg, mm) = worst(&report.apply(&frames), truth);
    assert!(deg < 0.3 && mm < 0.5, "{deg} deg, {mm} mm");
}

#[test]
fn drift_on_a_closed_loop_is_spread_and_a_good_pass_is_left_alone() {
    let (truth, good) = round_trip();
    let s = Settings::default();
    let report = check(good, &s);
    assert!(
        matches!(&report.decision, Decision::Unchanged(why) if why.starts_with("Nothing to improve")),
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
    assert!(reason(&frames).starts_with("Nothing to improve"));
    frames.iter_mut().for_each(|f| f.view = None);
    assert!(reason(&frames).contains("free space"));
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
