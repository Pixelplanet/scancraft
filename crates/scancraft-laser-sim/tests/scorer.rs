//! The scorer names the right cause and counts the right ghosts (nominal scanner, no recording).

use glam::DVec3;
use scancraft_laser_sim::check::{check_plate, CLEAN};
use scancraft_laser_sim::render::{finish, Clean, Exposure};
use scancraft_laser_sim::rig::{HEIGHT, WIDTH};
use scancraft_laser_sim::run::Scanner;
use scancraft_laser_sim::scene::{plate, Look, Scene};
use scancraft_laser_sim::score::{Cause, Judge, Outcome, Score, Stage};
use scancraft_laser_sim::sheets::Shot;
use scancraft_laser_sim::trace::{Fate, Sample};
use scancraft_laser_sim::truth::{lit_points, Lit};
use scancraft_laser::metro::MetroModel;
use scancraft_laser::steger::{self, LinePoint, StegerParams};
use scancraft_synth::{Rigid, Shape};

const SHOT: Shot = Shot::Cross(0);

/// A clean plate with everything it is scored from; the tests change one thing at a time.
struct Plate {
    scanner: Scanner,
    scene: Scene,
    clean: [Clean; 2],
    lit: Vec<Lit>,
    trace: Vec<Sample>,
    centres: [Vec<LinePoint>; 2],
}

impl Plate {
    fn new() -> Self {
        let scanner = Scanner::nominal();
        let scene = Scene::new("plate", plate(300.0, 300.0, 5.0), Rigid::axis_angle([0.0, 1.0, 0.0], 10.0, [55.0, 0.0, 250.0]), true, |_, _| Look::matt(1.0));
        let clean = scanner.draw(&scene, SHOT, &CLEAN, 0.0);
        let buffer = finish(&clean, &CLEAN, &Exposure { shot: SHOT, fill: 0.0, scene_seed: 1, frame_seed: 1 });
        let lit = lit_points(&scanner.rig, &scene, scanner.lights.of(SHOT), Some(&clean));
        let trace = scanner.trace(SHOT, &buffer).samples;
        let centres = [0, 1].map(|s| steger::extract(&buffer[s * WIDTH * HEIGHT..(s + 1) * WIDTH * HEIGHT], WIDTH, HEIGHT, &StegerParams::default(), 0));
        Self { scanner, scene, clean, lit, trace, centres }
    }

    fn score_with(&self, lit: Vec<Lit>, trace: &[Sample], centres: &[Vec<LinePoint>; 2], model: &MetroModel) -> Score {
        Judge { rig: &self.scanner.rig, scene: &self.scene, sheets: self.scanner.lights.of(SHOT), shot: SHOT, clean: &self.clean, model }.score(lit, trace, centres)
    }

    fn score(&self, lit: Vec<Lit>, trace: &[Sample]) -> Score {
        self.score_with(lit, trace, &self.centres, &self.scanner.model)
    }

    /// The plate's lit points of line 7, rows 400 to 600, changed by `f`.
    fn changed(&self, f: impl Fn(&mut Lit)) -> Vec<Lit> {
        let mut lit = self.lit.clone();
        lit.iter_mut().filter(|l| ours(l)).for_each(f);
        lit
    }

    /// The trace with the samples of the same place changed.
    fn trace_changed(&self, f: impl Fn(&mut Sample)) -> Vec<Sample> {
        let mut samples = self.trace.clone();
        samples.iter_mut().filter(|s| s.line == Some(7) && ROWS.contains(&(s.v as f64))).for_each(f);
        samples
    }
}

const ROWS: std::ops::Range<f64> = 400.0..600.0;

fn ours(l: &Lit) -> bool {
    l.line == 7 && ROWS.contains(&l.v)
}

/// The cause of every sample well inside the changed place, which must be one.
fn cause(s: &Score) -> Cause {
    let v: Vec<Cause> = s.samples.iter().filter(|s| ours(&s.0) && (402.0..598.0).contains(&s.0.v)).map(|s| s.1.cause).collect();
    assert!(v.len() > 150, "{} samples", v.len());
    assert!(v.iter().all(|c| *c == v[0]), "{v:?}");
    v[0]
}

#[test]
fn every_cause_is_named_when_it_is_the_only_one() {
    let p = Plate::new();
    let as_is = |lit: Vec<Lit>| cause(&p.score(lit, &p.trace));
    let lose = |fate: Fate| p.trace_changed(move |s| (s.fate, s.point) = (fate, None));

    assert_eq!(as_is(p.lit.clone()), Cause::Plain);
    assert_eq!(as_is(p.changed(|l| l.touches = true)), Cause::LinesTouch);
    assert_eq!(as_is(p.changed(|l| l.edge = true)), Cause::Edge);
    assert_eq!(as_is(p.changed(|l| l.to_end = 1.4)), Cause::Edge);
    assert_eq!(as_is(p.changed(|l| l.to_end = 1.6)), Cause::Plain);
    assert_eq!(as_is(p.changed(|l| l.stretch = 4.9)), Cause::ShortStrip);
    assert_eq!(as_is(p.changed(|l| l.stretch = 5.1)), Cause::Plain);
    assert_eq!(as_is(p.changed(|l| l.tilt = 65.5)), Cause::Steep);
    assert_eq!(as_is(p.changed(|l| l.tilt = 64.5)), Cause::Plain);
    for side in 0..2 {
        assert_eq!(as_is(p.changed(|l| l.peak[side] = 235.0)), Cause::Saturated);
        assert_eq!(as_is(p.changed(|l| l.peak[side] = 59.0)), Cause::Faint);
    }
    assert_eq!(cause(&p.score(p.lit.clone(), &lose(Fate::TwoPartnersSameLine))), Cause::TwoPartnersSameLine);
    assert_eq!(cause(&p.score(p.lit.clone(), &lose(Fate::NoPartner))), Cause::Plain);

    // A partner from another line in the right image.
    let wrong = p.trace_changed(|s| {
        let next = p.lit.iter().find(|l| l.line == 8 && (l.v - s.v as f64).abs() < 0.6).expect("a next line");
        s.raw_right = Some((next.raw[1].0 as f32, next.raw[1].1 as f32));
    });
    let s = p.score(p.lit.clone(), &wrong);
    assert_eq!(cause(&s), Cause::WrongPair);
}

#[test]
fn missing_centres_and_a_wrong_model_are_told_apart_from_other_losses() {
    let p = Plate::new();
    let lost = p.trace_changed(|s| (s.fate, s.point) = (Fate::NoPartner, None));
    let of_line = |s: &Score, line: usize, rows: std::ops::Range<f64>| -> Vec<Cause> {
        let v: Vec<Cause> = s.samples.iter().filter(|s| s.0.line == line && rows.contains(&s.0.v)).map(|s| s.1.cause).collect();
        assert!(!v.is_empty());
        v
    };

    // Rows 480 to 500 of the line have no centre in one image.
    for side in 0..2 {
        let mut centres = p.centres.clone();
        let at: Vec<(f64, f64)> = p.lit.iter().filter(|l| l.line == 7 && (480.0..500.0).contains(&l.v)).map(|l| l.raw[side]).collect();
        centres[side].retain(|c| !at.iter().any(|a| (c.u as f64 - a.0).hypot(c.v as f64 - a.1) < 4.0));
        // The points are there: only the bare rows are named.
        let s = p.score_with(p.lit.clone(), &p.trace, &centres, &p.scanner.model);
        assert!(of_line(&s, 7, 482.0..498.0).iter().all(|c| *c == Cause::MissingCentre));
        assert!(of_line(&s, 7, 510.0..700.0).iter().all(|c| *c == Cause::Plain));
        // The chain found no partner: the whole stretch blames its missing centres ...
        let s = p.score_with(p.lit.clone(), &lost, &centres, &p.scanner.model);
        assert!(of_line(&s, 7, 410.0..590.0).iter().all(|c| *c == Cause::MissingCentre));
        assert!(of_line(&s, 8, 410.0..590.0).iter().all(|c| *c == Cause::Plain), "another line is not to blame");
        // ... but a single sample dropped for its own place does not.
        let dropped = p.trace_changed(|s| (s.fate, s.point) = (Fate::Dropped, None));
        let s = p.score_with(p.lit.clone(), &dropped, &centres, &p.scanner.model);
        assert!(of_line(&s, 7, 510.0..590.0).iter().all(|c| *c == Cause::Plain));
    }

    // The model of line 7 is 3 px off, everywhere or on one of its bands of rows.
    let shifted = |bands: &[usize]| {
        let mut m = p.scanner.model.clone();
        let b = &mut m.sections[0].blocks[7];
        bands.iter().for_each(|&s| b.left_from_right[s].c[5] += 3.0);
        m
    };
    let s = p.score_with(p.lit.clone(), &p.trace, &p.centres, &shifted(&[0, 1, 2, 3, 4]));
    assert!(s.samples.iter().filter(|s| s.0.line == 7).all(|s| s.1.model_edge && s.1.cause == Cause::ModelEdge));
    assert!(s.samples.iter().filter(|s| s.0.line != 7).all(|s| !s.1.model_edge && s.1.cause != Cause::ModelEdge));
    // Refused for the band that is off, the line is "model edge" in all its rows; a row that is
    // good itself and became a point is not.
    let off: Vec<usize> = (0..5).filter(|s| *s != 2).collect();
    let good = 420.0..590.0;
    let s = p.score_with(p.lit.clone(), &lost, &p.centres, &shifted(&off));
    assert!(of_line(&s, 7, good.clone()).iter().all(|c| *c == Cause::ModelEdge));
    let s = p.score_with(p.lit.clone(), &p.trace, &p.centres, &shifted(&off));
    assert!(of_line(&s, 7, good).iter().all(|c| *c == Cause::Plain));
}

#[test]
fn the_first_cause_that_fits_wins() {
    let p = Plate::new();
    let lost = p.trace_changed(|s| (s.fate, s.point) = (Fate::TwoPartnersSameLine, None));
    let none = [Vec::new(), Vec::new()];
    // Everything at once, then one circumstance after the other taken away.
    let all = |l: &mut Lit| (l.touches, l.edge, l.stretch, l.tilt, l.peak) = (true, true, 1.0, 80.0, [240.0, 30.0]);
    let with = |f: &dyn Fn(&mut Lit), centres| {
        let lit = p.changed(|l| {
            all(l);
            f(l)
        });
        cause(&p.score_with(lit, &lost, centres, &p.scanner.model))
    };
    assert_eq!(with(&|_| (), &none), Cause::LinesTouch);
    assert_eq!(with(&|l| l.touches = false, &none), Cause::Edge);
    let flat = |l: &mut Lit| (l.touches, l.edge, l.to_end) = (false, false, 9.0);
    assert_eq!(with(&flat, &none), Cause::ShortStrip);
    let long = |l: &mut Lit| {
        flat(l);
        l.stretch = 50.0
    };
    assert_eq!(with(&long, &none), Cause::Steep);
    let square = |l: &mut Lit| {
        long(l);
        l.tilt = 20.0
    };
    assert_eq!(with(&square, &none), Cause::MissingCentre);
    assert_eq!(with(&square, &p.centres), Cause::TwoPartnersSameLine);
    let lit = p.changed(|l| {
        all(l);
        square(l)
    });
    assert_eq!(cause(&p.score(lit, &p.trace)), Cause::Saturated, "before faint");
}

#[test]
fn a_point_belongs_to_a_lit_point_within_two_pixels_or_is_a_ghost() {
    let p = Plate::new();
    let base = p.score(p.lit.clone(), &p.trace);
    assert_eq!(base.ghosts, 0, "a clean plate has none, also at the image border");
    let moved = |px: f32| p.score(p.lit.clone(), &p.trace_changed(|s| s.u += px));
    let n = p.trace.iter().filter(|s| s.line == Some(7) && ROWS.contains(&(s.v as f64)) && s.fate == Fate::Point).count();
    assert!(n > 150);
    let points = |s: &Score| s.samples.iter().filter(|s| ours(&s.0) && (402.0..598.0).contains(&s.0.v) && matches!(s.1.outcome, Outcome::Point(_))).count();
    let near = moved(1.7);
    assert_eq!((near.ghosts, points(&near)), (0, points(&base)));
    // The next row counts too, and there a slanted line is about 1 px further on.
    for px in [3.5, 5.0, -5.0] {
        let far = moved(px);
        assert_eq!(far.ghosts, n, "moved by {px} px");
        assert_eq!(points(&far), 0, "moved by {px} px");
        // The centre is there, but no chain used it.
        assert!(far.samples.iter().filter(|s| ours(&s.0) && (402.0..598.0).contains(&s.0.v)).all(|s| s.1.outcome == Outcome::Lost(Stage::ShortChain)));
    }
    // Lit points that the left camera cannot see explain nothing.
    let s = p.score(p.changed(|l| (l.open[0], l.seen[0]) = (false, false)), &p.trace);
    assert!(s.ghosts > n * 9 / 10, "{} ghosts of {n}", s.ghosts);
}

#[test]
fn the_truth_knows_edges_steps_strips_and_tilts() {
    let scanner = Scanner::nominal();
    // A plate at 300 mm; before it a block with a front face of 40 x 40 mm at 250 mm and a thin
    // strip 4 mm high at 280 mm.
    let (block, half) = (DVec3::new(55.0, -20.0, 260.0), DVec3::new(20.0, 20.0, 10.0));
    let part = |c: DVec3, h: DVec3| Shape::Box { center: c.to_array(), half: h.to_array(), round: 0.0 };
    let strip = DVec3::new(55.0, 45.0, 280.05);
    let parts = vec![part(block, half), part(strip, DVec3::new(30.0, 2.0, 0.05)), part(DVec3::new(55.0, 0.0, 302.0), DVec3::new(300.0, 300.0, 2.0))];
    let scene = Scene::new("steps", Shape::Union { parts }, Rigid::axis_angle([0.0, 0.0, 1.0], 0.0, [0.0; 3]), true, |_, _| Look::matt(1.0));
    let lit = lit_points(&scanner.rig, &scene, scanner.lights.of(SHOT), None);

    let front: Vec<&Lit> = lit.iter().filter(|l| (l.point.z - 250.0).abs() < 0.01).collect();
    let (mut at_edge, mut inside) = (0, 0);
    for l in &front {
        let d = (half.x - (l.point.x - block.x).abs()).min(half.y - (l.point.y - block.y).abs());
        if d < 1.2 {
            assert!(l.edge, "{d:.2} mm from the edge");
            at_edge += 1;
        } else if d > 1.5 {
            assert!(!l.edge, "{d:.2} mm from the edge");
            inside += 1;
        }
        // Facing the cameras: the steepest way is that to the farthest eye.
        let eyes = [scanner.rig.centre(0), scanner.rig.centre(1), scanner.lights.of(SHOT)[l.line].apex()];
        let steepest = eyes.iter().map(|e| ((e.truncate() - l.point.truncate()).length() / (l.point.z - e.z)).atan().to_degrees()).fold(0.0, f64::max);
        assert!((l.tilt - steepest).abs() < 0.01, "tilt {} or {steepest}", l.tilt);
    }
    assert!(at_edge > 50 && inside > 500, "{at_edge} and {inside}");

    // The lines run about 35 degrees off the vertical: 4 mm of height are just under 5 mm of line.
    let on_strip: Vec<&Lit> = lit.iter().filter(|l| (l.point.z - 280.0).abs() < 0.01 && l.seen == [true, true]).collect();
    assert!(on_strip.len() > 100);
    let longest = on_strip.iter().max_by(|a, b| a.stretch.total_cmp(&b.stretch)).unwrap();
    assert!(on_strip.iter().all(|l| l.stretch < 5.2 && l.to_end < 2.6), "{longest:?}");
    let whole = on_strip.iter().filter(|l| (l.point.x - strip.x).abs() < 25.0).map(|l| l.stretch).fold(0.0, f64::max);
    assert!((4.0..5.2).contains(&whole), "{whole} mm");

    // At the step two lines come close to each other in an image; on the bare plate none do.
    assert!(lit.iter().any(|l| l.touches));
    let bare = Scene::new("plate", plate(300.0, 300.0, 5.0), Rigid::axis_angle([0.0, 1.0, 0.0], 0.0, [55.0, 0.0, 300.0]), true, |_, _| Look::matt(1.0));
    assert!(lit_points(&scanner.rig, &bare, scanner.lights.of(SHOT), None).iter().all(|l| !l.touches));
}

#[test]
fn the_self_check_counts_the_lines_the_model_loses() {
    let mut scanner = Scanner::nominal();
    // The model of three lines is 3 px off, so the code refuses them.
    for line in [5, 7, 9] {
        scanner.model.sections[0].blocks[line].left_from_right.iter_mut().for_each(|s| s.c[5] += 3.0);
    }
    let c = check_plate(&scanner, 280.0, 0.0, SHOT, 0.0);
    assert!(c.drawn_right(), "{c:?}");
    assert!(c.points > 0.95, "where the model fits all is well: {c:?}");
    assert!((0.15..0.30).contains(&c.left_out), "three of 15 lines are left out: {c:?}");
    assert!((c.points_all - (1.0 - c.left_out)).abs() < 0.02 && !c.code_keeps_all(), "and lost: {c:?}");
}
