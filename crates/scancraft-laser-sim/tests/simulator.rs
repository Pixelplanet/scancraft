//! The simulator's own rules, on the nominal scanner (no recording needed).

use glam::DVec3;
use scancraft_laser_sim::check::{check_plate, CLEAN};
use scancraft_laser_sim::measure::percentile;
use scancraft_laser_sim::render::{finish, Exposure, FROZEN};
use scancraft_laser_sim::rig::{HEIGHT, WIDTH};
use scancraft_laser_sim::run::Scanner;
use scancraft_laser_sim::scene::{plate, Look, Scene};
use scancraft_laser_sim::score::{Judge, Outcome, Stage};
use scancraft_laser_sim::sheets::{model_miss, Shot};
use scancraft_laser_sim::trace::Fate;
use scancraft_laser_sim::truth::lit_points;
use scancraft_synth::{Rigid, Shape};

fn exposure(shot: Shot, scene_seed: u64, frame_seed: u64) -> Exposure {
    Exposure { shot, fill: 0.0, scene_seed, frame_seed }
}

#[test]
fn a_clean_plate_comes_back_where_it_was_put() {
    let scanner = Scanner::nominal();
    for (z, tilt, shot) in [(200.0, 0.0, Shot::Cross(1)), (280.0, 0.0, Shot::Cross(0)), (360.0, 0.0, Shot::Single)] {
        let c = check_plate(&scanner, z, tilt, shot, 0.0);
        assert!(c.drawn_right(), "{z} mm, {tilt} deg, {shot:?}: {c:?}");
        // Single Line: the code itself loses points on a clean plate (see the README).
        assert!(shot == Shot::Single || c.code_keeps(), "{z} mm, {tilt} deg, {shot:?}: {c:?}");
    }
}

#[test]
fn a_drawing_fault_of_half_a_pixel_is_seen() {
    let c = check_plate(&Scanner::nominal(), 280.0, 30.0, Shot::Cross(0), 0.5);
    assert!(!c.drawn_right(), "{c:?}");
    // Across a line that runs at about 45 degrees half a pixel along the row is less.
    assert!((0.25..0.55).contains(&c.shift[0]), "{c:?}");
    assert!(c.shift[1].abs() < 0.02, "the right image did not move: {c:?}");
}

#[test]
fn a_point_has_one_row_in_both_rectified_images() {
    let rig = Scanner::nominal().rig;
    let mut n = 0;
    for z in [180.0, 250.0, 330.0] {
        for (x, y) in (-6..=16).flat_map(|i| (-8..=8).map(move |j| (10.0 * i as f64, 10.0 * j as f64))) {
            let p = DVec3::new(x, y, z);
            let raw = [0, 1].map(|s| rig.project_raw(s, p));
            if raw.iter().any(|r| !(0.0..WIDTH as f64 - 1.0).contains(&r.0) || !(0.0..HEIGHT as f64 - 1.0).contains(&r.1)) {
                continue;
            }
            let back = [0, 1].map(|s| rig.rectify(s, raw[s].0, raw[s].1));
            assert!((back[0].1 - back[1].1).abs() < 0.01, "{p}: rows {:.4} and {:.4}", back[0].1, back[1].1);
            assert!((rig.depth(back[0].0, back[1].0) - z).abs() < 0.01, "{p}: depth {}", rig.depth(back[0].0, back[1].0));
            n += 1;
        }
    }
    assert!(n > 200, "{n} points");
}

/// Whether the way from `p` to `eye` crosses the box (slab test, independent of the ray marcher).
fn crosses(p: DVec3, eye: DVec3, center: DVec3, half: DVec3) -> bool {
    let (o, d) = (p - center, eye - p);
    let (mut a, mut b) = (0.0f64, 1.0f64);
    for k in 0..3 {
        let (t0, t1) = ((-half[k] - o[k]) / d[k], (half[k] - o[k]) / d[k]);
        a = a.max(t0.min(t1));
        b = b.min(t0.max(t1));
    }
    a < b
}

#[test]
fn a_block_hides_lines_from_one_camera() {
    let scanner = Scanner::nominal();
    // A block 40 mm before a plate, both facing the cameras.
    let (center, half) = (DVec3::new(55.0, 0.0, 240.0), DVec3::new(12.0, 20.0, 10.0));
    let block = Shape::Box { center: center.to_array(), half: half.to_array(), round: 0.0 };
    let back = Shape::Box { center: [55.0, 0.0, 302.0], half: [300.0, 300.0, 2.0], round: 0.0 };
    let scene = Scene::new("block", Shape::Union { parts: vec![block, back] }, Rigid::axis_angle([0.0, 0.0, 1.0], 0.0, [0.0; 3]), true, |_, _| Look::matt(1.0));
    let shot = Shot::Cross(0);
    let clean = scanner.draw(&scene, shot, &CLEAN, 0.0);
    let lit = lit_points(&scanner.rig, &scene, scanner.lights.of(shot), Some(&clean));
    let mut hidden = [0; 2];
    for l in lit.iter().filter(|l| (l.point.z - 300.0).abs() < 0.01) {
        for side in 0..2 {
            // Away from the shadow's border by a grown and a shrunk block.
            if crosses(l.point, scanner.rig.centre(side), center, half - DVec3::splat(0.2)) {
                hidden[side] += 1;
                assert!(!l.seen[side] && !l.counts(), "camera {side} cannot see {}", l.point);
            }
        }
        let free = (0..2).all(|s| !crosses(l.point, scanner.rig.centre(s), center, half + DVec3::splat(0.2)));
        let inside = l.raw.iter().all(|r| (10.0..WIDTH as f64 - 11.0).contains(&r.0) && (10.0..HEIGHT as f64 - 11.0).contains(&r.1));
        assert!(!free || !inside || l.seen == [true, true], "both cameras see {}", l.point);
    }
    assert!(hidden.iter().all(|&h| h > 100), "hidden samples {hidden:?}");
}

#[test]
fn the_scorer_names_moved_mispaired_and_missing_points() {
    let scanner = Scanner::nominal();
    let shot = Shot::Cross(0);
    let scene = Scene::new("plate", plate(300.0, 300.0, 5.0), Rigid::axis_angle([0.0, 1.0, 0.0], 10.0, [55.0, 0.0, 250.0]), true, |_, _| Look::matt(1.0));
    let clean = scanner.draw(&scene, shot, &CLEAN, 0.0);
    let buffer = finish(&clean, &CLEAN, &exposure(shot, 1, 1));
    let sheets = scanner.lights.of(shot);
    let lit = lit_points(&scanner.rig, &scene, sheets, Some(&clean));
    let judge = Judge { rig: &scanner.rig, scene: &scene, sheets, shot, clean: &clean, model: &scanner.model };
    let mut trace = scanner.trace(shot, &buffer);
    let none = [Vec::new(), Vec::new()];

    let share = |t: &scancraft_laser_sim::trace::Trace, what: &dyn Fn(&Outcome) -> bool| {
        let s = judge.score(lit.clone(), &t.samples, &none);
        s.samples.iter().filter(|s| what(&s.1.outcome)).count() as f64 / s.samples.len() as f64
    };
    let good = |o: &Outcome| matches!(o, Outcome::Point(e) if *e <= 0.10);
    let off = |o: &Outcome| matches!(o, Outcome::Point(e) if *e > 0.10);
    let whole = share(&trace, &good);
    assert!(whole > 0.95, "good {whole:.3}");

    // Moved by 0.2 mm in depth.
    let kept = trace.samples.clone();
    for s in &mut trace.samples {
        if let Some(p) = &mut s.point {
            p.z += 0.2;
        }
    }
    assert!(share(&trace, &off) > 0.95, "off {:.3}", share(&trace, &off));

    // Every right partner taken from the next line, in the image and in the point.
    trace.samples = kept.clone();
    for s in &mut trace.samples {
        let (Some(p), Some(line)) = (s.point, s.line) else { continue };
        let Some(next) = lit.iter().find(|l| l.line == line + 1 && (l.v - s.v as f64).abs() < 0.6 && l.seen[1]) else { continue };
        s.raw_right = Some((next.raw[1].0 as f32, next.raw[1].1 as f32));
        let z = scanner.rig.depth(s.u as f64, next.u[1]) as f32;
        s.point = Some(p * (z / p.z));
    }
    let wrong = share(&trace, &|o| *o == Outcome::WrongPair);
    assert!(wrong > 0.7, "wrong pairs {wrong:.3}");

    // A stretch without samples, and one whose samples found no partner.
    trace.samples = kept.iter().filter(|s| !(300.0..400.0).contains(&s.v)).cloned().collect();
    for s in trace.samples.iter_mut().filter(|s| (600.0..700.0).contains(&s.v)) {
        (s.fate, s.point) = (Fate::NoPartner, None);
    }
    let score = judge.score(lit.clone(), &trace.samples, &none);
    for (l, s) in &score.samples {
        if (302.0..398.0).contains(&l.v) {
            assert_eq!(s.outcome, Outcome::Lost(Stage::NoCentre), "row {:.1}", l.v);
        } else if (602.0..698.0).contains(&l.v) {
            assert!(matches!(s.outcome, Outcome::Lost(_)), "row {:.1}: {:?}", l.v, s.outcome);
        }
    }
    let lost = score.samples.iter().filter(|s| matches!(s.1.outcome, Outcome::Lost(_))).count();
    let removed = score.samples.iter().filter(|s| (300.0..400.0).contains(&s.0.v) || (600.0..700.0).contains(&s.0.v)).count();
    assert!(lost >= removed * 95 / 100 && lost <= removed + score.samples.len() / 20, "{lost} lost, {removed} removed");
}

#[test]
fn the_same_seed_gives_the_same_bytes() {
    let scanner = Scanner::nominal();
    let shot = Shot::Cross(1);
    let scene = Scene::new("plate", plate(30.0, 30.0, 5.0), Rigid::axis_angle([0.0, 1.0, 0.0], 20.0, [55.0, 0.0, 220.0]), true, |_, _| Look::matt(1.0));
    let clean = scanner.draw(&scene, shot, &FROZEN, 20.0);
    let first = finish(&clean, &FROZEN, &exposure(shot, 5, 6));
    let again = scanner.draw(&scene, shot, &FROZEN, 20.0);
    assert!(first == finish(&again, &FROZEN, &exposure(shot, 5, 6)), "the same seeds");
    let differing = |e: Exposure| finish(&clean, &FROZEN, &e).iter().zip(&first).filter(|(a, b)| a != b).count();
    assert!(differing(exposure(shot, 5, 7)) > 1000, "another frame has other noise");
    assert!(differing(exposure(shot, 6, 6)) > 1000, "another scene has other speckle");
}

#[test]
fn the_model_given_to_the_code_is_not_the_truth() {
    let scanner = Scanner::nominal();
    let mut miss = Vec::new();
    for section in 0..2 {
        for (line, sheet) in scanner.lights.cross[section].iter().enumerate() {
            for (row, z) in (-5..=5).flat_map(|r| (0..=7).map(move |k| (0.06 * r as f64, 180.0 + 20.0 * k as f64))) {
                let m = model_miss(&scanner.model, &scanner.rig, section, line, sheet, sheet.at(row, z)).abs();
                miss.extend(m.is_finite().then_some(m));
            }
        }
    }
    let median = percentile(&mut miss.clone(), 0.5);
    assert!(median > 0.1, "median {median:.3} px over {} places", miss.len());
    assert!(median < 1.0, "too far off to pair lines: {median:.3} px");
}
