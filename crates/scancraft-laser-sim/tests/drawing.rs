//! The rules the images are drawn by (nominal scanner, no recording).

use glam::DVec3;
use scancraft_laser_sim::check::CLEAN;
use scancraft_laser_sim::render::{finish, Clean, Exposure, Optics, FROZEN, REFLECTED};
use scancraft_laser_sim::rig::{HEIGHT, WIDTH};
use scancraft_laser_sim::run::Scanner;
use scancraft_laser_sim::scene::{plate, Look, Scene};
use scancraft_laser_sim::sheets::{section_shift, Sheet, Shot};
use scancraft_synth::{Rigid, Shape};

const SHOT: Shot = Shot::Cross(0);
const ALL: usize = WIDTH * HEIGHT;
/// The driver blanks the first bytes of the left image.
const HEADER: usize = 128;

fn still(parts: Vec<Shape>, look: impl Fn(DVec3, DVec3) -> Look + Send + Sync + 'static) -> Scene {
    Scene::new("test", Shape::Union { parts }, Rigid::axis_angle([0.0, 0.0, 1.0], 0.0, [0.0; 3]), true, look)
}

fn cuboid(center: [f64; 3], half: [f64; 3]) -> Shape {
    Shape::Box { center, half, round: 0.0 }
}

fn exposure(scene_seed: u64, frame_seed: u64) -> Exposure {
    Exposure { shot: SHOT, fill: 0.0, scene_seed, frame_seed }
}

fn differing(a: &[u8], b: &[u8]) -> usize {
    a.iter().zip(b).filter(|(a, b)| a != b).count()
}

#[test]
fn speckle_stands_still_and_noise_does_not_and_the_cameras_share_neither() {
    let scanner = Scanner::nominal();
    let scene = Scene::new("plate", plate(30.0, 30.0, 5.0), Rigid::axis_angle([0.0, 1.0, 0.0], 0.0, [55.0, 0.0, 220.0]), true, |_, _| Look::matt(1.0));
    let speckled = Optics { noise: [0.0; 2], ..FROZEN };
    let noisy = Optics { speckle: 0.0, ..FROZEN };
    let left = || {
        let [left, _] = scanner.draw(&scene, SHOT, &FROZEN, 0.0);
        left
    };
    // The same picture for both cameras: what differs is speckle or noise.
    let twice: [Clean; 2] = [left(), left()];
    for (what, optics) in [("speckle", speckled), ("noise", noisy)] {
        let b = finish(&twice, &optics, &exposure(5, 6));
        assert!(differing(&b[HEADER..ALL], &b[ALL + HEADER..]) > 1000, "both cameras see the same {what}");
    }
    let one = finish(&twice, &speckled, &exposure(5, 6));
    assert_eq!(differing(&one, &finish(&twice, &speckled, &exposure(5, 7))), 0, "speckle of a still scene");
    assert!(differing(&one, &finish(&twice, &speckled, &exposure(6, 6))) > 1000, "speckle of another scene");
}

#[test]
fn a_block_shades_the_plate_from_the_projector() {
    let scanner = Scanner::nominal();
    let (center, half) = (DVec3::new(55.0, 0.0, 240.0), DVec3::new(12.0, 20.0, 10.0));
    let scene = still(vec![cuboid(center.to_array(), half.to_array()), cuboid([55.0, 0.0, 302.0], [300.0, 300.0, 2.0])], |_, _| Look::matt(1.0));
    let clean = scanner.draw(&scene, SHOT, &CLEAN, 0.0);
    // Whether the block (grown by `more`) stands between `p` and `eye`; an independent slab test.
    let hides = |p: DVec3, eye: DVec3, more: f64| {
        let (o, d, h) = (p - center, eye - p, half + DVec3::splat(more));
        let t = |s: f64| (0..3).map(move |k| (s * h[k] * d[k].signum() - o[k]) / d[k]);
        t(-1.0).fold(0.0, f64::max) < t(1.0).fold(1.0, f64::min)
    };
    let mut n = [0; 2];
    for sheet in scanner.lights.of(SHOT) {
        for i in 0..400 {
            // Where the light would meet the plate without the block.
            let p = sheet.along(-0.2 + 0.001 * i as f64, 300.0);
            for side in 0..2 {
                let raw = scanner.rig.project_raw(side, p);
                let inside = (10.0..WIDTH as f64 - 10.0).contains(&raw.0) && (10.0..HEIGHT as f64 - 10.0).contains(&raw.1);
                if inside && hides(p, sheet.apex(), -1.0) && !hides(p, scanner.rig.centre(side), 3.0) {
                    let grey = clean[side].grey[raw.1.round() as usize * WIDTH + raw.0.round() as usize];
                    assert!(grey < 5.0, "camera {side} sees {grey} grey in the shadow at {p}");
                    n[side] += 1;
                }
            }
        }
    }
    assert!(n.iter().all(|n| *n > 50), "{n:?} shaded places seen");
}

#[test]
fn light_seen_in_a_mirror_is_marked() {
    let scanner = Scanner::nominal();
    // A matt wall at 280 mm and a mirror below it that faces up: all light in the mirror is the wall's.
    let scene = still(vec![cuboid([55.0, 0.0, 285.0], [100.0, 40.0, 5.0]), cuboid([55.0, 45.0, 240.0], [100.0, 5.0, 40.0])], |_, n| {
        if n.y < -0.5 {
            Look { albedo: 0.0, glow: 0.0, shine: 0.0, mirror: 0.8 }
        } else {
            Look::matt(1.0)
        }
    });
    let [left, _] = scanner.draw(&scene, SHOT, &CLEAN, 0.0);
    let mut n = [0; 2];
    for (i, &label) in left.line.iter().enumerate().filter(|l| *l.1 != 0) {
        let (u, v) = scanner.rig.rectify(0, (i % WIDTH) as f64, (i / WIDTH) as f64);
        let ray = scanner.rig.ray(0, u, v);
        let Some(z) = scene.hit(DVec3::ZERO, ray) else { continue };
        let p = ray * z;
        // Away from the corner, where one pixel sees both.
        if p.y > 39.99 && (205.0..275.0).contains(&z) {
            assert!(label & REFLECTED != 0, "in the mirror at {p}");
            n[0] += 1;
        } else if p.y < 38.0 && z > 279.0 {
            assert!(label & REFLECTED == 0, "on the wall at {p}");
            n[1] += 1;
        }
    }
    assert!(n.iter().all(|n| *n > 1000), "{n:?} pixels in the mirror and on the wall");
}

#[test]
fn bright_light_clips_at_255() {
    let scanner = Scanner::nominal();
    let scene = Scene::new("plate", plate(30.0, 30.0, 5.0), Rigid::axis_angle([0.0, 1.0, 0.0], 0.0, [55.0, 0.0, 220.0]), true, |_, _| Look::matt(1.0));
    let bright = Optics { brightness: 900.0, ..CLEAN };
    let clean = scanner.draw(&scene, SHOT, &bright, 0.0);
    let b = finish(&clean, &bright, &exposure(1, 1));
    let over: Vec<u8> = clean[0].grey.iter().zip(&b).filter(|(g, _)| **g > 260.0).map(|(_, b)| *b).collect();
    assert!(over.len() > 1000);
    assert!(over.iter().all(|b| *b == 255));
}

/// The numbers of the report: tuned once on one direction, then frozen (commit 0297530). A halo is not one
/// of them.
#[test]
fn the_frozen_numbers_are_frozen() {
    assert_eq!(FROZEN, Optics { sheet_mm: 0.085, blur_px: 0.63, brightness: 343.0, noise: [0.16, 0.0826], speckle: 0.17, grain: [0.42, 0.45], halo: 0.0 });
}

#[test]
fn a_moved_sheet_passes_through_moved_points() {
    let lights = Scanner::nominal().lights;
    let by = DVec3::new(0.4, -0.7, 1.1);
    for sheet in lights.cross.iter().flatten().chain([&lights.single]) {
        let moved = sheet.moved(by);
        for (row, z) in [(-0.2, 190.0), (0.0, 250.0), (0.25, 340.0)] {
            assert!(moved.distance(sheet.at(row, z) + by).abs() < 1e-9, "{sheet:?}");
        }
        assert!((moved.apex() - sheet.apex() - by).length() < 1e-12);
    }
}

#[test]
fn the_move_of_a_section_is_found_from_points_with_strays() {
    let sheets = &Scanner::nominal().lights.cross[1];
    let truth: Vec<Sheet> = sheets.iter().map(|s| s.moved(DVec3::new(0.0, 0.0, 0.3))).collect();
    let mut points = Vec::new();
    for line in 0..13 {
        for i in 0..400 {
            let p = truth[line].at(-0.2 + 0.001 * i as f64, 200.0 + (i % 7) as f64 * 5.0);
            // Every tenth point is a stray 0.3 mm to one side.
            points.push((line, p + DVec3::X * if i % 10 == 0 { 0.3 } else { 0.0 }));
        }
    }
    let shift = section_shift(sheets, &points);
    assert!(shift.length() < 0.5, "a small move: {shift}");
    // Also for the two lines without points.
    for (line, (s, t)) in sheets.iter().zip(&truth).enumerate() {
        let miss = s.moved(shift).distance(t.at(0.05, 210.0));
        assert!(miss.abs() < 0.005, "line {line}: {miss:.4} mm (before the move {:.4})", s.distance(t.at(0.05, 210.0)));
    }
}

/// As on the recording: points of one narrow stretch, 0.015 mm beside the sheets, and a few lines
/// that are off by more in another place. The move must stay small, or the lines without points
/// are carried far away.
#[test]
fn a_few_odd_stretches_do_not_carry_the_section_away() {
    let sheets = &Scanner::nominal().lights.cross[0];
    let mut points = Vec::new();
    for (line, sheet) in sheets.iter().enumerate().skip(3) {
        for i in 0..400 {
            let odd = line < 6 && i % 2 == 0;
            let (row, beside) = if odd { (-0.12, 0.055) } else { (0.26, 0.015) };
            points.push((line, sheet.at(row + 0.0001 * i as f64, 205.0 + (i % 9) as f64) + DVec3::X * beside));
        }
    }
    let shift = section_shift(sheets, &points);
    assert!(shift.length() < 0.3, "moved by {shift}");
    let miss = sheets[10].moved(shift).distance(sheets[10].at(0.27, 208.0) + DVec3::X * 0.015);
    assert!(miss.abs() < 0.006, "the many are met: {miss:.4} mm");
}
