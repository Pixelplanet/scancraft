//! Placing a pass by hand (`scancraft_align::manual`): the flip and the nudge themselves, the box
//! axes, fitting from a hand placement (turned-over plate, start errors, when the fit is dropped)
//! and Two Sides (thin sheets, a wrong typed thickness, unrelated parts, the real Revo scans).
//!
//! ```text
//! cargo test --release -p scancraft-align --test manual_place
//! SCANCRAFT_ALIGN_DATA=<list> cargo test --release -p scancraft-align --test manual_place -- --ignored --nocapture --test-threads=1
//! ```

#[allow(dead_code)]
#[path = "../examples/merge_ply.rs"]
mod merge_ply;

use glam::{Quat, Vec3};
use scancraft_align::cloud::Rng;
use scancraft_align::synthetic::{object, pass, ring, thin_sheet_passes, SheetKind};
use scancraft_align::{
    align_robust, align_two_sides, compose, fit_from, half_turn, left_placement, measure_placement, nudge, pass_axes, probe, rigid, rotation_angle, Agreement, HandFitConfig, HandLimits, HandOutcome, LeftBecause, Oriented, PassAxes, PassCloud, Plane,
    RobustConfig, TwoSidesConfig, Verdict, WallThickness, FaceDoubt,
};
use scancraft_align::quality::{SAME_SURFACE_NOISE_MAX_MM, SAME_SURFACE_NOISE_MM};
use scancraft_core::Transform;

// The plate of `turned_over_plate.rs`.
const LENGTH: f32 = 100.0;
const WIDTH: f32 = 80.0;
const THICKNESS: f32 = 3.0;
const NOISE_MM: f32 = 0.03;
const STICKER_MM: f32 = 0.4;
/// Sticker discs (centre x, y in the pass's own face coordinates; radius 5 mm): the top face and
/// the bottom face carry different ones.
const TOP_STICKERS: [(f32, f32); 4] = [(-31.0, 22.0), (-12.0, -18.0), (18.0, -27.0), (33.0, 14.0)];
const BOTTOM_STICKERS: [(f32, f32); 4] = [(-22.0, -24.0), (9.0, 12.0), (28.0, -9.0), (-36.0, 5.0)];

/// Through holes (centre x, y in face coordinates; radius 1.5 mm) on a 6 mm grid that is symmetric
/// about both axes, like the vents of a grille: the plate looks the same from either face.
fn holes(pitch: f32) -> Vec<(f32, f32)> {
    if pitch <= 0.0 {
        return Vec::new();
    }
    (-7..=7).flat_map(|i| (-5..=5).map(move |j| (i as f32 * pitch, j as f32 * pitch))).collect()
}

/// A notch in the right edge, symmetric about the x axis: turning the plate over about that axis
/// keeps it where it is, spinning it half way round does not.
fn in_notch(x: f32, y: f32) -> bool {
    x > LENGTH / 2.0 - 10.0 && y.abs() < 8.0
}

/// One face of the plate with its stickers (face at z = 0, normal +z) and the four edge strips
/// running down to z = -THICKNESS: what a scanner looking at that face measures.
fn face_pass(seed: u64, stickers: &[(f32, f32)], pitch: f32) -> Vec<Oriented> {
    let mut rng = Rng::new(seed);
    let mut out: Vec<Oriented> = Vec::new();
    for _ in 0..(LENGTH * WIDTH / 0.16) as usize {
        let (x, y) = (-LENGTH / 2.0 + rng.unit() * LENGTH, -WIDTH / 2.0 + rng.unit() * WIDTH);
        if in_notch(x, y) {
            continue;
        }
        if holes(pitch).iter().any(|&(hx, hy)| (x - hx).hypot(y - hy) < 1.5) {
            continue;
        }
        let proud = stickers.iter().any(|&(sx, sy)| (x - sx).hypot(y - sy) < 5.0);
        out.push((Vec3::new(x, y, if proud { STICKER_MM } else { 0.0 } + NOISE_MM * rng.normal()), Vec3::Z));
    }
    for _ in 0..1500 {
        let (t, z) = (rng.unit(), -THICKNESS * rng.unit());
        for (p, n) in [
            (Vec3::new(-LENGTH / 2.0 + LENGTH * t, -WIDTH / 2.0, z), -Vec3::Y),
            (Vec3::new(-LENGTH / 2.0 + LENGTH * t, WIDTH / 2.0, z), Vec3::Y),
            (Vec3::new(-LENGTH / 2.0, -WIDTH / 2.0 + WIDTH * t, z), -Vec3::X),
            (Vec3::new(LENGTH / 2.0, -WIDTH / 2.0 + WIDTH * t, z), Vec3::X),
        ] {
            if !in_notch(p.x, p.y) && !(p.x > LENGTH / 2.0 - 1e-3 && p.y.abs() < 8.0) {
                out.push((p + Vec3::new(NOISE_MM * rng.normal(), NOISE_MM * rng.normal(), 0.0), n));
            }
        }
        // The walls of the notch.
        let (u, z) = (rng.unit(), -THICKNESS * rng.unit());
        out.push((Vec3::new(LENGTH / 2.0 - 10.0, -8.0 + 16.0 * u, z), Vec3::X));
        out.push((Vec3::new(LENGTH / 2.0 - 10.0 + 10.0 * u, 8.0, z), -Vec3::Y));
        out.push((Vec3::new(LENGTH / 2.0 - 10.0 + 10.0 * u, -8.0, z), Vec3::Y));
    }
    // The walls of the holes.
    for &(hx, hy) in &holes(pitch) {
        for k in 0..60 {
            let (a, z) = (k as f32 * 0.1047 + 0.02 * rng.unit(), -THICKNESS * rng.unit());
            let n = Vec3::new(-a.cos(), -a.sin(), 0.0);
            out.push((Vec3::new(hx + 1.5 * a.cos(), hy + 1.5 * a.sin(), z) + n * (NOISE_MM * rng.normal()), n));
        }
    }
    out
}

fn in_frame(points: &[Oriented], pose: &Transform) -> PassCloud {
    let m = pose.to_mat4();
    PassCloud { points: points.iter().map(|&(p, n)| (m.transform_point3(p), pose.rotation * n)).collect(), ..Default::default() }
}

/// (rotation, degrees; RMS displacement over the pass, mm) of `found` from `truth`.
fn error(found: &Transform, truth: &Transform, source: &PassCloud) -> (f32, f32) {
    let a = Agreement::between(found, truth, &probe(&source.points, 3000));
    (a.rotation_deg, a.offset_mm)
}

fn some_pose() -> Transform {
    rigid(Quat::from_euler(glam::EulerRot::XYZ, 0.4, -0.9, 1.7), Vec3::new(120.0, -35.0, 260.0))
}

// ------------------------------------------------------------------ the placements themselves

#[test]
fn a_half_turn_keeps_the_middle_and_the_axis_and_undoes_itself() {
    let (start, centre) = (some_pose(), Vec3::new(14.0, -8.0, 31.0));
    for axis in [Vec3::X, Vec3::new(0.3, -0.8, 0.52).normalize(), Vec3::new(-5.0, 1.0, 0.0)] {
        let once = half_turn(&start, axis, centre);
        assert!((rotation_angle(once.rotation, start.rotation).to_degrees() - 180.0).abs() < 0.05);
        assert!(once.transform_point3(centre).distance(start.transform_point3(centre)) < 1e-3, "the middle moved");
        assert!((once.rotation * axis.normalize()).distance(start.rotation * axis.normalize()) < 1e-4, "the axis turned");
        let twice = half_turn(&once, axis, centre);
        for p in [Vec3::ZERO, Vec3::new(100.0, 0.0, 0.0), Vec3::new(0.0, -80.0, 50.0)] {
            assert!(twice.transform_point3(p).distance(start.transform_point3(p)) < 2e-3);
        }
    }
}

#[test]
fn a_nudge_turns_about_the_middle_in_the_order_x_y_z() {
    let (start, centre) = (some_pose(), Vec3::new(14.0, -8.0, 31.0));
    assert_eq!(nudge(&start, centre, Vec3::ZERO, Vec3::ZERO), start);
    let at = start.transform_point3(centre);
    let turned = nudge(&start, centre, Vec3::ZERO, Vec3::new(30.0, -50.0, 70.0));
    assert!(turned.transform_point3(centre).distance(at) < 1e-3, "a pure turn moved the middle");
    let order = Quat::from_rotation_z(70f32.to_radians()) * Quat::from_rotation_y(-50f32.to_radians()) * Quat::from_rotation_x(30f32.to_radians());
    assert!(rotation_angle(turned.rotation, order * start.rotation).to_degrees() < 0.05, "not X, then Y, then Z");
    // The other order is something else, so the check above can fail.
    let other = Quat::from_rotation_x(30f32.to_radians()) * Quat::from_rotation_y(-50f32.to_radians()) * Quat::from_rotation_z(70f32.to_radians());
    assert!(rotation_angle(turned.rotation, other * start.rotation).to_degrees() > 10.0);
    let moved = nudge(&start, centre, Vec3::new(1.0, 2.0, 3.0), Vec3::new(30.0, -50.0, 70.0));
    assert!((moved.transform_point3(centre) - at).distance(Vec3::new(1.0, 2.0, 3.0)) < 1e-3, "not moved along the target's axes");
}

/// A 60 x 60 x 3 mm plate (face and edges), where the two in-plane principal axes say nothing.
fn square_plate(rng: &mut Rng) -> Vec<Oriented> {
    let mut out = Vec::new();
    for _ in 0..30_000 {
        out.push((Vec3::new(60.0 * rng.unit() - 30.0, 60.0 * rng.unit() - 30.0, 0.03 * rng.normal()), Vec3::Z));
    }
    for _ in 0..600 {
        let (t, z) = (60.0 * rng.unit() - 30.0, -3.0 * rng.unit());
        for n in [Vec3::X, -Vec3::X] {
            out.push((n * 30.0 + Vec3::new(0.0, t, z), n));
        }
        for n in [Vec3::Y, -Vec3::Y] {
            out.push((n * 30.0 + Vec3::new(t, 0.0, z), n));
        }
    }
    out
}

fn angle_to_nearest(axis: Vec3, of: &[Vec3]) -> f32 {
    of.iter().map(|o| axis.dot(*o).abs().min(1.0).acos().to_degrees()).fold(f32::MAX, f32::min)
}

#[test]
fn the_axes_of_a_square_plate_are_its_edges() {
    let mut rng = Rng::new(5);
    for _ in 0..4 {
        let q = Quat::from_xyzw(rng.normal(), rng.normal(), rng.normal(), rng.normal()).normalize();
        let pose = rigid(q, Vec3::new(40.0, -90.0, 300.0));
        let plate = in_frame(&square_plate(&mut rng), &pose);
        let a = pass_axes(&plate).expect("axes");
        for k in [0, 1] {
            let off = angle_to_nearest(a.axes[k], &[q * Vec3::X, q * Vec3::Y]);
            assert!(off < 2.0, "axis {k} is {off:.1} deg off the edges");
        }
        assert!(angle_to_nearest(a.axes[2], &[q * Vec3::Z]) < 1.0);
        assert!((a.size_mm[0] - 60.0).abs() < 2.5 && (a.size_mm[1] - 60.0).abs() < 2.5, "{:?}", a.size_mm);
        assert!(a.centre.distance(pose.transform_point3(Vec3::new(0.0, 0.0, -1.0))) < 2.5, "middle {:?}", a.centre);
    }
}

/// The table z = `z`, the part above it.
fn table(z: f32) -> Option<Plane> {
    Some(Plane::through(Vec3::Z * z, Vec3::Z))
}

/// Blocks that stood on the table beside the plate are not part of its box. Without `without_clutter`
/// the box takes them in and its axes turn away from the edges.
#[test]
fn loose_blocks_beside_a_plate_do_not_turn_its_axes() {
    let mut rng = Rng::new(6);
    let mut points: Vec<Oriented> = Vec::new();
    for _ in 0..20_000 {
        points.push((Vec3::new(100.0 * rng.unit() - 50.0, 60.0 * rng.unit() - 30.0, 0.0), Vec3::Z));
    }
    for (x, y) in [(62.0, -20.0), (-65.0, 24.0)] {
        for _ in 0..2_000 {
            points.push((Vec3::new(x + 16.0 * rng.unit() - 8.0, y + 16.0 * rng.unit() - 8.0, 14.0), Vec3::Z));
        }
        // Its side towards the scanner, down to the table.
        for _ in 0..1_000 {
            points.push((Vec3::new(x + 16.0 * rng.unit() - 8.0, y - 8.0, 14.0 * rng.unit()), -Vec3::Y));
        }
    }
    let a = pass_axes(&PassCloud { points, support: table(0.0), ..Default::default() }).expect("axes");
    let off = angle_to_nearest(a.axes[0], &[Vec3::X]);
    assert!(off < 2.0 && a.size_mm[2] < 3.0, "long axis {off:.1} deg off, box {:?}", a.size_mm);
}

// ------------------------------------------------------------------ fitting from a placement

/// Align Pass folds the turned-over plate onto the first face (the control: it is half a turn off);
/// one flip about a box axis and the fit put it right. The plate has a grid of holes 6 mm apart:
/// without it Align Pass ends a quarter turn off on some seeds, which no flip about a box axis undoes.
#[test]
fn a_folded_plate_is_put_right_by_one_flip() {
    for seed in [31u64, 41] {
        let top = PassCloud { points: face_pass(seed, &TOP_STICKERS, 6.0), ..Default::default() };
        let over = rigid(Quat::from_rotation_x(std::f32::consts::PI), Vec3::new(0.0, 0.0, -THICKNESS));
        let own = rigid(Quat::from_rotation_z(0.9), Vec3::new(17.0, -9.0, 4.0));
        let bottom = in_frame(&face_pass(seed + 1, &BOTTOM_STICKERS, 6.0), &own);
        let truth = compose(&over, &own.inverse());
        let auto = align_robust(&bottom, &top, &RobustConfig::default()).expect("aligned").transform();
        let before = error(&auto, &truth, &bottom);
        assert!(before.0 > 170.0, "premise: Align Pass puts it half a turn wrong, {before:?}");
        let axes = pass_axes(&bottom).expect("axes");
        let hand = (0..3).map(|k| half_turn(&auto, axes.axes[k], axes.centre)).min_by(|a, b| error(a, &truth, &bottom).0.total_cmp(&error(b, &truth, &bottom).0)).expect("three flips");
        let r = fit_from(&bottom, std::slice::from_ref(&top), &hand, Some(&auto), &HandFitConfig::flipped()).expect("enough points");
        let (at, end) = (error(&hand, &truth, &bottom), r.fitted.map(|c| error(&c.alignment.transform, &truth, &bottom)));
        eprintln!("seed {seed}: Align Pass {before:?}, flipped {at:?}, fitted {end:?} {:?} {:?}", r.outcome, r.fitted.map(|c| c.verdict()));
        let end = end.expect("fitted");
        assert_eq!(r.outcome, HandOutcome::Fitted);
        assert!(end.0 < 1.0 && end.1 < 1.5, "{end:?}");
        assert!(end.0 < at.0 && end.1 < 0.5 * at.1, "the fit did not improve the flip: {at:?} -> {end:?}");
    }
}

/// The decision itself, with given poses.
#[test]
fn a_fit_that_leaves_the_placement_is_told_by_where_it_went() {
    let probe: Vec<Vec3> = (0..8).map(|i| Vec3::new(if i & 1 == 0 { -40.0 } else { 40.0 }, if i & 2 == 0 { -20.0 } else { 20.0 }, if i & 4 == 0 { -1.0 } else { 1.0 })).collect();
    let own = PassAxes { centre: Vec3::ZERO, axes: [Vec3::X, Vec3::Y, Vec3::Z], size_mm: [80.0, 40.0, 2.0] };
    let before = some_pose();
    let start = half_turn(&before, Vec3::X, Vec3::ZERO);
    let by = |move_mm: Vec3, turn: Vec3| nudge(&start, Vec3::ZERO, move_mm, turn);
    let check = |result: &Transform, limits| left_placement(&start, Some(&before), result, &probe, Some(&own), limits);
    let flipped = HandLimits::FLIPPED;
    assert_eq!(check(&start, flipped), None);
    assert_eq!(check(&by(Vec3::X * 5.0, Vec3::Y * 10.0), flipped), None);
    assert_eq!(check(&before, flipped), Some(LeftBecause::SlidBack));
    assert_eq!(check(&nudge(&before, Vec3::ZERO, Vec3::X * 3.0, Vec3::Z * 30.0), flipped), Some(LeftBecause::SlidBack));
    assert_eq!(check(&by(Vec3::X * 70.0, Vec3::ZERO), flipped), Some(LeftBecause::TooFar));
    // Turned by 40 degrees: fine about the plate's own normal after a flip, too far about any
    // other axis, for a part that is no plate, and for Move / Turn.
    let about = |axis: Vec3, deg: f32| compose(&start, &rigid(Quat::from_axis_angle(axis, deg.to_radians()), Vec3::ZERO));
    for sign in [1.0, -1.0] {
        assert_eq!(check(&about(Vec3::Z, 40.0 * sign), flipped), None);
        assert_eq!(check(&about(Vec3::Z, 85.0 * sign), flipped), Some(LeftBecause::TooFar));
        assert_eq!(check(&about(Vec3::Y, 40.0 * sign), flipped), Some(LeftBecause::TooFar));
        let block = PassAxes { size_mm: [80.0, 40.0, 30.0], ..own };
        assert_eq!(left_placement(&start, Some(&before), &about(Vec3::Z, 40.0 * sign), &probe, Some(&block), flipped), Some(LeftBecause::TooFar));
        assert_eq!(left_placement(&start, None, &about(Vec3::Z, 40.0 * sign), &probe, Some(&own), HandLimits::MOVED), Some(LeftBecause::TooFar));
    }
    // Without a placement before it nothing slides back.
    assert_eq!(left_placement(&start, None, &before, &probe, None, HandLimits::MOVED), Some(LeftBecause::TooFar));
}

/// Two passes of the test object seen from two sides, and the true `target <- source`.
fn object_passes(seed: u64) -> (PassCloud, PassCloud, Transform) {
    let part = object(0.8);
    let pose = rigid(Quat::from_euler(glam::EulerRot::XYZ, 0.7, 0.3, -1.1), Vec3::new(60.0, 25.0, -40.0));
    let target = pass(&part, &Transform::default(), &ring(Vec3::ZERO, 0.7, 0.0, 3.6, 6, 320.0), 0.05, 0.8, seed);
    let source = pass(&part, &pose, &ring(pose.translation, 0.6, 1.8, 5.6, 6, 320.0), 0.05, 0.8, seed + 1);
    (source, target, pose.inverse())
}

#[test]
fn a_rough_placement_is_fitted_back() {
    let (source, target, truth) = object_passes(3);
    let centre = pass_axes(&source).expect("axes").centre;
    let mut rng = Rng::new(17);
    for i in 0..6 {
        let dir = |rng: &mut Rng| Vec3::new(rng.normal(), rng.normal(), rng.normal()).normalize();
        let turn = Quat::from_axis_angle(dir(&mut rng), 10f32.to_radians());
        let c = truth.transform_point3(centre);
        let start = compose(&rigid(turn, c - turn * c + dir(&mut rng) * 10.0), &truth);
        let off = error(&start, &truth, &source);
        assert!(off.0 > 9.0 && off.1 > 5.0, "premise: a rough start, {off:?}");
        let r = fit_from(&source, std::slice::from_ref(&target), &start, None, &HandFitConfig::moved()).expect("enough points");
        let end = error(&r.fitted.expect("fitted").alignment.transform, &truth, &source);
        eprintln!("start {i} {off:?} -> {end:?} {:?}", r.fitted.map(|c| c.verdict()));
        assert!(end.0 < 0.5 && end.1 < 1.0, "start {i}: {end:?}");
    }
}

#[test]
fn a_placement_the_fit_leaves_or_that_meets_nothing_is_kept() {
    let (source, target, truth) = object_passes(5);
    let centre = pass_axes(&source).expect("axes").centre;
    // Too far off for the limits.
    let start = nudge(&truth, centre, Vec3::new(35.0, 0.0, 10.0), Vec3::new(0.0, 25.0, 25.0));
    let r = fit_from(&source, std::slice::from_ref(&target), &start, None, &HandFitConfig::moved()).expect("enough points");
    eprintln!("far start: {:?}, hand {:?}", r.outcome, r.hand.verdict());
    assert_ne!(r.outcome, HandOutcome::Fitted);
    assert!(r.fitted.is_none() && r.hand.alignment.transform == start, "the hand placement is kept");
    // Half a metre away from the other pass there is nothing to hold it.
    let start = nudge(&truth, centre, Vec3::new(500.0, 0.0, 0.0), Vec3::ZERO);
    let r = fit_from(&source, std::slice::from_ref(&target), &start, None, &HandFitConfig::moved()).expect("enough points");
    assert!(r.fitted.is_none() && r.hand.alignment.transform == start, "{:?}", r.outcome);
    assert_ne!(r.hand.verdict(), Verdict::Good);
}

/// `n` points with some relief over x, y, at height `z`; `up` is 1 for a face seen from above, -1 from
/// below. `phase` makes different surfaces.
fn relief(rng: &mut Rng, n: usize, x: (f32, f32), y: (f32, f32), z: f32, up: f32, phase: f32) -> Vec<Oriented> {
    let h = |x: f32, y: f32| 2.5 * (0.21 * x + phase).sin() * (0.17 * y + 0.4).cos() + 1.5 * (0.1 * x + 0.23 * y + phase).sin();
    (0..n)
        .map(|_| {
            let (px, py) = (x.0 + (x.1 - x.0) * rng.unit(), y.0 + (y.1 - y.0) * rng.unit());
            let (dx, dy) = ((h(px + 0.05, py) - h(px - 0.05, py)) / 0.1, (h(px, py + 0.05) - h(px, py - 0.05)) / 0.1);
            (Vec3::new(px, py, z + h(px, py) + 0.03 * rng.normal()), Vec3::new(-dx, -dy, 1.0).normalize() * up)
        })
        .collect()
}

/// A smooth plate in the air that slides freely, and the boss that stops it from sliding, which the
/// scan shows without a connection to the plate (20 mm of nothing between them) and outside its
/// box: it hangs in the air as well, so it is part of the part, however loose it is. A block of the
/// same size on the table, which moved between the passes, is not.
#[test]
fn a_loose_piece_of_the_part_holds_it_and_a_block_on_the_table_does_not() {
    let scan = |seed: u64, block: f32| {
        let mut rng = Rng::new(seed);
        let mut p: Vec<Oriented> = (0..30_000).map(|_| (Vec3::new(100.0 * rng.unit(), 70.0 * rng.unit(), 40.0 + 0.03 * rng.normal()), Vec3::Z)).collect();
        p.extend(relief(&mut rng, 6_000, (120.0, 150.0), (20.0, 50.0), 60.0, 1.0, 0.3));
        p.extend(relief(&mut rng, 6_000, (120.0, 150.0), (-60.0 + block, -30.0 + block), 4.0, 1.0, 1.9));
        PassCloud { points: p, support: table(0.0), ..Default::default() }
    };
    let (source, target) = (scan(5, 12.0), scan(6, 0.0));
    let truth = Transform::default();
    let start = nudge(&truth, Vec3::new(50.0, 35.0, 40.0), Vec3::new(3.0, -2.5, 1.0), Vec3::new(1.0, 0.0, 2.0));
    let r = fit_from(&source, std::slice::from_ref(&target), &start, None, &HandFitConfig::moved()).expect("enough points");
    let c = r.fitted.expect("fitted");
    let end = error(&c.alignment.transform, &truth, &source);
    eprintln!("{end:?} {:?}, left out {:.3}", c.verdict(), r.left_out);
    assert!(end.0 < 0.2 && end.1 < 0.3, "{end:?}");
    assert!((r.left_out - 6.0 / 42.0).abs() < 0.03, "the block and only it is left out: {}", r.left_out);
}

/// Two placed passes that do not touch: the top of a part and a smaller patch of its underside. The
/// moving pass sees that patch, so it is held by it, however small it is beside the other one.
#[test]
fn a_small_placed_pass_that_touches_no_other_still_holds_the_pass() {
    let mut rng = Rng::new(9);
    let top = PassCloud { points: relief(&mut rng, 40_000, (0.0, 120.0), (0.0, 90.0), 0.0, 1.0, 0.0), support: table(-60.0), ..Default::default() };
    // Turned over, it stood on a table above it.
    let under = PassCloud { points: relief(&mut rng, 14_000, (0.0, 60.0), (0.0, 60.0), -30.0, -1.0, 1.7), support: Some(Plane::through(Vec3::Z * 30.0, -Vec3::Z)), ..Default::default() };
    let source = PassCloud { points: relief(&mut rng, 14_000, (0.0, 60.0), (0.0, 60.0), -30.0, -1.0, 1.7), ..Default::default() };
    let (targets, truth) = ([top, under], Transform::default());
    for (mm, deg) in [(0.0, 0.0), (3.0, 3.0), (6.0, 5.0)] {
        let start = nudge(&truth, Vec3::new(30.0, 30.0, -30.0), Vec3::new(mm, 0.5 * mm, 0.0), Vec3::new(deg, 0.0, deg));
        let r = fit_from(&source, &targets, &start, None, &HandFitConfig::moved()).expect("enough points");
        let c = r.fitted.unwrap_or_else(|| panic!("{mm} mm, {deg} deg off: {:?}", r.outcome));
        let end = error(&c.alignment.transform, &truth, &source);
        assert!(end.0 < 0.1 && end.1 < 0.1 && c.verdict() == Verdict::Good, "{mm} mm, {deg} deg off: {end:?} {:?}", c.verdict());
    }
    let c = measure_placement(&source, &targets, &truth, &HandFitConfig::moved()).expect("enough points");
    assert!(c.verdict() == Verdict::Good && c.alignment.quality.contact() > 0.9, "{:?}, contact {:.2}", c.verdict(), c.alignment.quality.contact());
}

/// Two passes of a plate full of small holes that overlap over a third of it. One row of holes
/// further along more of the plate overlaps, so the coarse fit jumps there even from the right
/// place, and the holes' walls make the right place Poor.
fn holed_plate(seed: u64, x: (f32, f32)) -> PassCloud {
    let mut rng = Rng::new(seed);
    let hole = |x: f32, y: f32| ((x / 3.0).round() * 3.0, (y / 3.0).round() * 3.0);
    let mut p: Vec<Oriented> = Vec::new();
    for _ in 0..((x.1 - x.0) * 60.0 / 0.12) as usize {
        let (px, py) = (x.0 + (x.1 - x.0) * rng.unit(), 60.0 * rng.unit() - 30.0);
        let (hx, hy) = hole(px, py);
        if (px - hx).hypot(py - hy) > 0.75 {
            p.push((Vec3::new(px, py, 0.03 * rng.normal()), Vec3::Z));
        }
    }
    for i in (x.0 / 3.0).ceil() as i32..=(x.1 / 3.0).floor() as i32 {
        for j in -9..=9 {
            for _ in 0..24 {
                let (n, z) = (Quat::from_rotation_z(rng.unit() * std::f32::consts::TAU) * -Vec3::X, -1.5 * rng.unit());
                p.push((Vec3::new(3.0 * i as f32, 3.0 * j as f32, z) - n * 0.75, n));
            }
        }
    }
    // Three stickers, all in the overlap: the only thing that tells one row from the next.
    for (p, _) in p.iter_mut().filter(|(_, n)| n.z > 0.5) {
        if [(-6.0, -18.0), (4.0, 3.0), (-2.0, 20.0)].iter().any(|&(sx, sy)| (p.x - sx).hypot(p.y - sy) < 3.0) {
            p.z += 0.4;
        }
    }
    PassCloud { points: p, ..Default::default() }
}

#[test]
fn a_right_placement_on_repeating_holes_is_not_swapped_for_a_worse_one() {
    let (target, source) = (holed_plate(21, (-40.0, 14.0)), holed_plate(22, (-14.0, 40.0)));
    let truth = Transform::default();
    for (mm, deg) in [(Vec3::ZERO, 0.0), (Vec3::new(2.0, -1.0, 0.5), 1.0), (Vec3::new(-5.0, 4.0, 0.0), 4.0)] {
        let start = nudge(&truth, Vec3::new(13.0, 0.0, 0.0), mm, Vec3::new(0.0, 0.0, deg));
        let r = fit_from(&source, std::slice::from_ref(&target), &start, None, &HandFitConfig::moved()).expect("enough points");
        let end = r.fitted.map(|c| error(&c.alignment.transform, &truth, &source));
        eprintln!("{mm} {deg}: {:?} {end:?} {:?}, hand {:.4}", r.outcome, r.fitted.map(|c| (c.score(), c.verdict())), r.hand.score());
        for c in &r.tried {
            eprintln!("    {:?} score {:.4} {:?}", error(&c.alignment.transform, &truth, &source), c.score(), c.verdict());
        }
        assert!(end.is_some_and(|e| e.0 < 0.5 && e.1 < 1.0), "{mm} {deg}: {end:?}");
    }
}

/// A block whose top is nearly square, flipped the right way up but a quarter turn off: nothing
/// contradicts the fit there, so the quarter turn has to be named, and it is the right placement.
/// (Its sides miss each other by 0.3 mm, so [`one_face_laid_on_the_other_is_never_good`] applies too.)
#[test]
fn a_block_a_quarter_turn_off_is_ambiguous() {
    // Top and sides, seen from above; the bosses on top are the only thing that is not square.
    let scan = |seed: u64| {
        let mut rng = Rng::new(seed);
        let mut p: Vec<Oriented> = Vec::new();
        for _ in 0..30_000 {
            let (x, y) = (60.0 * rng.unit() - 30.0, 59.4 * rng.unit() - 29.7);
            let proud = [(-20.0f32, 12.0f32), (15.0, 18.0)].iter().any(|&(a, b)| (x - a).hypot(y - b) < 4.0);
            p.push((Vec3::new(x, y, if proud { 0.5 } else { 0.0 } + 0.03 * rng.normal()), Vec3::Z));
        }
        for _ in 0..6_000 {
            let (t, z) = (rng.unit() - 0.5, -30.0 * rng.unit());
            for (n, half, along) in [(Vec3::X, 30.0, Vec3::Y * 59.4), (-Vec3::X, 30.0, Vec3::Y * 59.4), (Vec3::Y, 29.7, Vec3::X * 60.0), (-Vec3::Y, 29.7, Vec3::X * 60.0)] {
                p.push((n * half + along * t + Vec3::Z * z, n));
            }
        }
        PassCloud { points: p, ..Default::default() }
    };
    let (source, target, truth) = (scan(3), scan(4), Transform::default());
    let hand = rigid(Quat::from_rotation_z(88f32.to_radians()), Vec3::new(1.0, -1.0, 0.5));
    let before = half_turn(&hand, Vec3::X, Vec3::new(0.0, 0.0, -15.0));
    let r = fit_from(&source, std::slice::from_ref(&target), &hand, Some(&before), &HandFitConfig::flipped()).expect("enough points");
    let c = r.fitted.expect("fitted");
    let end = error(&c.alignment.transform, &truth, &source);
    assert!(end.0 > 80.0 && c.verdict() != Verdict::Poor, "premise: a quarter turn off and nothing contradicts it, {end:?} {:?}", c.verdict());
    let a = r.ambiguity.expect("the quarter turn is a rival");
    let rival = error(&a.rival.alignment.transform, &truth, &source);
    eprintln!("fit {end:?}, rival {rival:?} at {:.2}", a.ratio);
    assert!(rival.0 < 0.5 && rival.1 < 0.5, "the rival is the right placement: {rival:?}");
    // From the right quarter turn, clearly better than the wrong ones, there is nothing in doubt.
    let hand = rigid(Quat::from_rotation_z(4f32.to_radians()), Vec3::new(1.0, -1.0, 0.5));
    let before = half_turn(&hand, Vec3::X, Vec3::new(0.0, 0.0, -15.0));
    let r = fit_from(&source, std::slice::from_ref(&target), &hand, Some(&before), &HandFitConfig::flipped()).expect("enough points");
    let end = error(&r.fitted.expect("fitted").alignment.transform, &truth, &source);
    assert!(end.0 < 0.5 && end.1 < 0.5 && r.ambiguity.is_none(), "{end:?}, {:?}", r.ambiguity.map(|a| a.ratio));
}

/// A bar of 120 x 44 x 8 mm: its top with ribs of `top_mm`, its bottom with other ribs of `bottom_mm`,
/// and its four sides. `top`, `bottom`: which faces this scan saw.
fn bar(seed: u64, top: bool, bottom: bool, top_mm: f32, bottom_mm: f32) -> PassCloud {
    let mut rng = Rng::new(seed);
    let mut p: Vec<Oriented> = Vec::new();
    for _ in 0..12_000 {
        let (x, y) = (120.0 * rng.unit() - 60.0, 44.0 * rng.unit() - 22.0);
        if top {
            let (angle, slope) = (x / 4.0, top_mm / 4.0);
            p.push((Vec3::new(x, y, 4.0 + top_mm * angle.sin() + 0.03 * rng.normal()), Vec3::new(-slope * angle.cos(), 0.0, 1.0).normalize()));
        }
        if bottom {
            let (angle, slope) = (y / 3.0 + 0.7, bottom_mm / 3.0);
            p.push((Vec3::new(x, y, -4.0 - bottom_mm * angle.sin() + 0.03 * rng.normal()), Vec3::new(0.0, -slope * angle.cos(), -1.0).normalize()));
        }
    }
    for _ in 0..3_000 {
        let (t, z) = (rng.unit() - 0.5, 8.0 * rng.unit() - 4.0);
        for (n, half, along) in [(Vec3::X, 60.0, Vec3::Y * 44.0), (-Vec3::X, 60.0, Vec3::Y * 44.0), (Vec3::Y, 22.0, Vec3::X * 120.0), (-Vec3::Y, 22.0, Vec3::X * 120.0)] {
            p.push((n * half + along * t + Vec3::Z * z, n));
        }
    }
    PassCloud { points: p, ..Default::default() }
}

/// The user turns the pass about the wrong axis: its top then lies on the other scan's bottom, the
/// outlines meet and it reads Good. The half turn about the axis that was not taken fits far better,
/// so it has to be offered.
#[test]
fn a_flip_about_the_wrong_axis_offers_the_right_one() {
    let (source, target, truth) = (bar(61, true, false, 0.15, 0.15), bar(62, true, true, 0.15, 0.15), Transform::default());
    let own = pass_axes(&source).expect("axes");
    let before = half_turn(&truth, own.axes[1], own.centre);
    let flip = |axis: usize| fit_from(&source, std::slice::from_ref(&target), &half_turn(&before, own.axes[axis], own.centre), Some(&before), &HandFitConfig::flipped()).expect("enough points");
    let r = flip(2);
    let c = r.fitted.expect("fitted");
    let end = error(&c.alignment.transform, &truth, &source);
    assert!(end.0 > 170.0 && c.verdict() == Verdict::Good, "premise: the wrong face up and it looks Good, {end:?} {:?}", c.verdict());
    let a = r.ambiguity.expect("the other axis is a rival");
    let rival = error(&a.rival.alignment.transform, &truth, &source);
    eprintln!("fit {end:?}, rival {rival:?} at {:.2}", a.ratio);
    assert!(rival.0 < 0.5 && rival.1 < 0.5 && a.ratio > 1.0, "the rival is the right placement: {rival:?} at {:.2}", a.ratio);
    // About the right axis there is nothing in doubt.
    let r = flip(1);
    let end = error(&r.fitted.expect("fitted").alignment.transform, &truth, &source);
    assert!(end.0 < 0.5 && end.1 < 0.5 && r.ambiguity.is_none(), "{end:?}, {:?}", r.ambiguity.map(|a| a.ratio));
}

/// One scan saw the top, the other the bottom. Laid on each other the outlines meet and all of it is
/// within the 1.5 mm gate, but the ribs do not: half of the pairs are 0.4 mm apart, in scans that are good
/// to 0.03 mm. Two scans of one face are not held back.
#[test]
fn one_face_laid_on_the_other_is_never_good() {
    let (top, bottom, again) = (bar(71, true, false, 0.8, 0.6), bar(72, false, true, 0.8, 0.6), bar(73, true, false, 0.8, 0.6));
    let own = pass_axes(&top).expect("axes");
    let folded = half_turn(&Transform::default(), own.axes[0], Vec3::ZERO);
    let before = half_turn(&folded, own.axes[2], own.centre);
    let fit = |target: &PassCloud, start: &Transform, before: &Transform| fit_from(&top, std::slice::from_ref(target), start, Some(before), &HandFitConfig::flipped()).expect("enough points").fitted.expect("fitted");
    let c = fit(&bottom, &folded, &before);
    let q = c.alignment.quality;
    eprintln!("folded: {:?} overlap {:.2} rms {:.2} noise {:.3}/{:.3}", c.verdict(), q.overlap, q.rmse_mm, c.fine.noise_mm, c.reverse_fine.noise_mm);
    assert!(q.overlap > 0.5 && q.rmse_mm <= 0.8 && !q.contradicted() && !q.sliding(), "premise: nothing else speaks against it, {q:?}");
    assert_ne!(c.verdict(), Verdict::Good, "the top does not fit the bottom");
    let right = Transform::default();
    let c = fit(&again, &right, &half_turn(&right, own.axes[0], own.centre));
    eprintln!("same face: {:?} noise {:.3}/{:.3}", c.verdict(), c.fine.noise_mm, c.reverse_fine.noise_mm);
    assert_eq!(c.verdict(), Verdict::Good);
}

/// The pass stood right and the flip was a mistake. Whatever comes out is wrong, and the place it came
/// from has to be named as fitting as well: it is the one placement the other axes do not give.
#[test]
fn a_flip_of_a_pass_that_stood_right_is_never_good() {
    let (source, target, truth) = (bar(81, true, false, 0.15, 0.15), bar(82, true, true, 0.15, 0.15), Transform::default());
    let own = pass_axes(&source).expect("axes");
    let mut looks_good = 0;
    for axis in 0..3 {
        let r = fit_from(&source, std::slice::from_ref(&target), &half_turn(&truth, own.axes[axis], own.centre), Some(&truth), &HandFitConfig::flipped()).expect("enough points");
        let c = r.fitted.expect("fitted");
        let end = error(&c.alignment.transform, &truth, &source);
        let was = r.rivals.iter().find(|r| r.before).expect("the place it came from is a rival");
        let was_off = error(&was.found.rival.alignment.transform, &truth, &source);
        eprintln!("axis {axis}: {end:?} {:?}, where it was {:.2} at {was_off:?}, strongest {:?}", c.verdict(), was.found.ratio, r.ambiguity.map(|a| a.ratio));
        assert!(end.0 > 170.0, "premise: turned over, {end:?}");
        assert!(r.ambiguity.is_some() && r.rival_is_before() && was.found.ratio > 0.9 && was_off.0 < 0.5 && was_off.1 < 0.5, "axis {axis}: {was_off:?}");
        looks_good += usize::from(c.verdict() == Verdict::Good);
    }
    assert!(looks_good > 0, "premise: by itself a wrong flip can look Good");
}

/// The two faces of a sheet fit each other in more than one half turn. After a flip nothing that faces
/// the same way says which it is; Move / Turn leaves the face to the user, and Two Sides asks for it.
#[test]
fn a_flip_held_only_through_the_wall_is_in_doubt_and_a_move_is_not() {
    let (top, bottom, pose) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 11);
    let truth = pose.inverse();
    let own = pass_axes(&bottom).expect("axes");
    let before = half_turn(&truth, own.axes[0], own.centre);
    let fit = |before: Option<&Transform>, config: &HandFitConfig| fit_from(&bottom, std::slice::from_ref(&top), &truth, before, config).expect("enough points").fitted.expect("fitted");
    let flipped = fit(Some(&before), &HandFitConfig::flipped());
    eprintln!("{} / {} pairs, {:?}", flipped.fine.pairs, flipped.reverse_fine.pairs, flipped.alignment.quality);
    assert_eq!(flipped.alignment.quality.faces, Some(FaceDoubt::TooLittle));
    assert_ne!(flipped.verdict(), Verdict::Good);
    let moved = fit(None, &HandFitConfig::moved());
    assert_eq!(moved.alignment.quality.faces, None);
}

/// Two scans of the two faces of a sheet also share a bit of its rim, where both are poor. That scatter
/// says nothing about a placement the faces hold (the real shell: 0.44 mm over 349 rim pairs, 0.6 mm
/// from the markers).
#[test]
fn a_ragged_rim_is_no_doubt_about_a_placement_the_faces_hold() {
    let r = rim(0.9);
    assert_eq!(r.0, None);
    // After a flip it stays in doubt: a rim, ragged or clean, does not tell the half turns apart.
    assert!(matches!(r.1, Some(FaceDoubt::Differ(_))), "{:?}", r.1);
    assert_eq!(rim(0.03), (None, Some(FaceDoubt::TooLittle)));
}

/// [`scancraft_align::Quality::faces`] of a sheet whose two scans share a rim this ragged: (after Move /
/// Turn, after a flip).
fn rim(ragged_mm: f32) -> (Option<FaceDoubt>, Option<FaceDoubt>) {
    let (mut top, mut bottom, pose) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 11);
    let (truth, middle) = (pose.inverse(), pass_axes(&top).expect("axes").centre);
    let mut rng = Rng::new(5);
    let edge = top.points.iter().map(|p| p.0.x).fold(f32::NEG_INFINITY, f32::max);
    for _ in 0..1500 {
        let mut at = || Vec3::new(edge + ragged_mm * rng.normal(), middle.y + 60.0 * (rng.unit() - 0.5), middle.z + 12.0 * (rng.unit() - 0.5));
        top.points.push((at(), Vec3::X));
        bottom.points.push((pose.transform_point3(at()), pose.rotation * Vec3::X));
    }
    let own = pass_axes(&bottom).expect("axes");
    let before = half_turn(&truth, own.axes[0], own.centre);
    let faces = [None, Some(&before)].map(|before| {
        let c = fit_from(&bottom, std::slice::from_ref(&top), &truth, before, &if before.is_some() { HandFitConfig::flipped() } else { HandFitConfig::moved() }).expect("enough points").fitted.expect("fitted");
        let (q, end) = (c.alignment.quality, error(&c.alignment.transform, &truth, &bottom));
        eprintln!("rim: {end:?} {} pairs {:.3}, wall {:?}, {:?}", c.fine.pairs, c.fine.noise_mm.max(c.reverse_fine.noise_mm), q.wall().map(|w| w.pairs), q.faces);
        // Along its crease (y) nothing but the rim holds the sheet, and a ragged one pulls it some
        // millimetres either way: how far is chance (2.4 mm on Windows, 7.1 mm on Linux with the same
        // points), so the placement only has to say that it slides. Across, the rim holds it (x); the
        // wall's thickness (z) is as loose as the gentle fold leaves it.
        let slid = c.alignment.transform.to_mat4().transform_point3(own.centre) - truth.to_mat4().transform_point3(own.centre);
        assert!(end.0 < 1.0 && slid.x.abs() < 0.5 && slid.z.abs() < 4.0 && q.sliding(), "{end:?}, slid {slid:?}, sliding {}", q.sliding());
        assert!(c.fine.pairs.min(c.reverse_fine.pairs) >= 100 && q.wall().is_some_and(|w| w.pairs > c.fine.pairs), "premise: a rim beside a wall");
        assert_eq!(c.fine.noise_mm > 0.5, ragged_mm > 0.5, "premise: {:.3}", c.fine.noise_mm);
        q.faces
    });
    (faces[0], faces[1])
}

/// Two noisy scans of one face scatter more than two good ones of different faces may. Judged by their
/// own noise they show the same surface; but no noise excuses more than
/// `SAME_SURFACE_NOISE_MAX_MM`.
#[test]
fn a_noisy_scan_is_judged_by_its_own_noise() {
    let noisy = |pass: PassCloud, seed: u64| {
        let mut rng = Rng::new(seed);
        PassCloud { points: pass.points.into_iter().map(|(p, n)| (p + n * (0.62 * rng.normal()), n)).collect(), ..pass }
    };
    let (a, b, other) = (noisy(bar(91, true, false, 1.5, 1.2), 1), noisy(bar(92, true, false, 1.5, 1.2), 2), noisy(bar(93, false, true, 1.5, 1.2), 3));
    let own = pass_axes(&a).expect("axes");
    let noise = |pass: &PassCloud| {
        let points = scancraft_align::cloud::downsample(&pass.points, 1.5);
        scancraft_align::quality::own_noise(&points, &scancraft_align::cloud::Index::new(points.iter().map(|p| p.0).collect()), 1.5)
    };
    eprintln!("own noise {:.3} and {:.3} of a noisy scan, {:.3} of a good one", noise(&a), noise(&b), noise(&bar(91, true, false, 1.5, 1.2)));
    let right = Transform::default();
    let moved = |target: &PassCloud, start: &Transform| fit_from(&a, std::slice::from_ref(target), start, None, &HandFitConfig::moved()).expect("enough points").fitted.expect("fitted");
    let c = moved(&b, &right);
    eprintln!("same face: {:?} {:.3}/{:.3} {:?}", c.verdict(), c.fine.noise_mm, c.reverse_fine.noise_mm, c.alignment.quality.faces);
    assert!(c.fine.noise_mm > SAME_SURFACE_NOISE_MM, "premise: noisier than the floor, {:.3}", c.fine.noise_mm);
    assert_eq!((c.alignment.quality.faces, c.verdict()), (None, Verdict::Good));
    let c = moved(&other, &half_turn(&right, own.axes[0], Vec3::ZERO));
    eprintln!("other face: {:?} {:.3}/{:.3} {:?}", c.verdict(), c.fine.noise_mm, c.reverse_fine.noise_mm, c.alignment.quality.faces);
    assert!(matches!(c.alignment.quality.faces, Some(FaceDoubt::Differ(mm)) if mm > SAME_SURFACE_NOISE_MAX_MM), "{:?}", c.alignment.quality.faces);
}

/// What the extra starts of a flip are for: the search had also turned the plate in its own plane,
/// and the middle of its box is a few mm off in height.
#[test]
fn a_flip_also_undoes_a_turn_in_the_plane_of_a_plate() {
    let top = PassCloud { points: face_pass(51, &TOP_STICKERS, 6.0), ..Default::default() };
    let bottom = PassCloud { points: face_pass(52, &BOTTOM_STICKERS, 6.0), ..Default::default() };
    let truth = rigid(Quat::from_rotation_x(std::f32::consts::PI), Vec3::new(0.0, 0.0, -THICKNESS));
    for deg in [32f32, -43.0] {
        let hand = nudge(&truth, Vec3::ZERO, Vec3::new(3.0, -4.0, 6.0), Vec3::new(0.0, 0.0, deg));
        let axes = pass_axes(&bottom).expect("axes");
        let before = half_turn(&hand, axes.axes[0], axes.centre);
        let r = fit_from(&bottom, std::slice::from_ref(&top), &hand, Some(&before), &HandFitConfig::flipped()).expect("enough points");
        let end = r.fitted.map(|c| error(&c.alignment.transform, &truth, &bottom));
        eprintln!("{deg}: {:?} {end:?} {:?} {:?}", r.outcome, r.fitted.map(|c| c.verdict()), r.ambiguity.map(|a| a.ratio));
        assert!(end.is_some_and(|e| e.0 < 1.0 && e.1 < 1.5), "{deg} deg: {end:?}");
    }
}

/// Two passes on the two faces of a thin sheet share no surface: only the fit that pairs the faces
/// (`refine_shell`) holds them.
#[test]
fn a_thin_part_is_held_by_its_two_faces() {
    let (top, bottom, pose) = thin_sheet_passes(SheetKind::Dome, 3.0, 0.06, 4.0, 12);
    let truth = pose.inverse();
    let centre = pass_axes(&bottom).expect("axes").centre;
    let start = nudge(&truth, centre, Vec3::new(1.5, -1.0, 1.0), Vec3::new(1.0, -1.0, 1.0));
    let off = error(&start, &truth, &bottom);
    let r = fit_from(&bottom, std::slice::from_ref(&top), &start, None, &HandFitConfig::moved()).expect("enough points");
    let c = r.fitted.expect("fitted");
    let end = error(&c.alignment.transform, &truth, &bottom);
    eprintln!("{off:?} -> {end:?} {:?} wall {:?}", c.verdict(), c.alignment.quality.wall().map(|w| w.thickness_mm()));
    assert!(end.0 < 0.5 * off.0 && end.1 < 1.0, "{off:?} -> {end:?}");
    assert!(c.alignment.quality.wall().is_some_and(|w| (w.thickness_mm() - 3.0).abs() < 0.5));
}

// ------------------------------------------------------------------ the two sides of a wall

fn two_sides(kind: SheetKind, wall: f32, seed: u64) {
    let (top, bottom, pose) = thin_sheet_passes(kind, wall, 0.06, 4.0, seed);
    let start = std::time::Instant::now();
    let r = align_two_sides(&bottom, &top, WallThickness::About(wall), &TwoSidesConfig::default()).unwrap_or_else(|e| panic!("{kind:?} {wall}: {e}"));
    let end = error(&r.best.alignment.transform, &pose.inverse(), &bottom);
    eprintln!("{kind:?} wall {wall}: {:.3} deg {:.3} mm, {:?}, {:?}, free {:.2} mm, ambiguity {:?} ({:.1} s)", end.0, end.1, r.best.verdict(), r.wall(), r.free_mm, r.ambiguity.map(|a| a.ratio), start.elapsed().as_secs_f32());
    assert!(end.0 <= 0.1 && end.1 <= 0.35, "{kind:?} {wall}: {end:?}");
    assert_eq!(r.best.verdict(), Verdict::Good);
    assert!(r.wall().solid() && r.better_thickness().is_none() && !r.weak(), "{kind:?} {wall}: {:?}", r.better_thickness());
}

#[test]
fn a_v_fold_is_placed_as_two_sides() {
    two_sides(SheetKind::VFold, 3.7, 11);
}

#[test]
fn a_dome_is_placed_as_two_sides() {
    two_sides(SheetKind::Dome, 2.0, 12);
}

#[test]
#[ignore = "slow: the other four sheets"]
fn all_sheets_are_placed_as_two_sides() {
    for wall in [2.0, 3.7, 6.0] {
        two_sides(SheetKind::VFold, wall, 11);
        two_sides(SheetKind::Dome, wall, 12);
    }
}

/// 6.5 mm typed for a 2 mm wall: whatever comes back must not look like a good placement.
#[test]
fn a_wrong_thickness_is_never_good() {
    for (kind, seed) in [(SheetKind::VFold, 11), (SheetKind::Dome, 12)] {
        let (top, bottom, pose) = thin_sheet_passes(kind, 2.0, 0.06, 4.0, seed);
        match align_two_sides(&bottom, &top, WallThickness::About(6.5), &TwoSidesConfig::default()) {
            Ok(r) => {
                eprintln!("{kind:?}: {:?} from the truth, {:?}, weak {}, fits {:?} mm better", error(&r.best.alignment.transform, &pose.inverse(), &bottom), r.best.verdict(), r.weak(), r.better_thickness());
                assert!(r.weak(), "{kind:?}: a 2 mm wall was accepted as 6.5 mm: {:?}", r.wall());
            }
            Err(e) => eprintln!("{kind:?}: {e}"),
        }
    }
}

#[test]
fn unrelated_parts_are_never_good_as_two_sides() {
    let (v_top, _, _) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 21);
    let (_, dome_bottom, _) = thin_sheet_passes(SheetKind::Dome, 3.7, 0.06, 4.0, 22);
    match align_two_sides(&dome_bottom, &v_top, WallThickness::About(3.7), &TwoSidesConfig::default()) {
        Ok(r) => {
            eprintln!("unrelated: {:?}, weak {}, {:?}", r.best.verdict(), r.weak(), r.wall());
            assert!(r.weak(), "unrelated parts placed with confidence: {:?}", r.wall());
        }
        Err(e) => eprintln!("unrelated: {e}"),
    }
}

// ------------------------------------------------------------------ the real Revo scans

type Marker = (Vec3, Vec3);
const MARKER_MATCH_MM: f32 = 3.0;
const MARKER_MATCH_COS: f32 = 0.866;
const S2_TO_S1: &str = "0.635382 0.742112 -0.213446 57.429396  0.549496 -0.628726 -0.550234 178.606454  -0.542534 0.232321 -0.807269 860.223872  0 0 0 1";
const S3_TO_S1: ([f32; 4], [f32; 3]) = ([0.4901299, -0.5595679, 0.263982, 0.6139789], [160.2772, 418.6023, 296.6215]);

/// The scan files of `SCANCRAFT_ALIGN_DATA`, as in `real_data_wall.rs`.
fn files() -> Option<std::collections::HashMap<String, std::path::PathBuf>> {
    let root = std::path::PathBuf::from(std::env::var_os("SCANCRAFT_ALIGN_DATA")?);
    let text = std::fs::read_to_string(&root).ok()?;
    let base = root.parent()?.to_path_buf();
    Some(text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')).filter_map(|l| l.split_once('=')).map(|(k, v)| (k.trim().to_string(), base.join(v.trim()))).collect())
}

fn markers(path: &std::path::Path) -> Vec<Marker> {
    let mkf = scancraft_io::marker_framework_beside(path).expect("Revo's marker file beside the scan");
    scancraft_io::read_marker_framework(&mkf).expect("markers").iter().map(|m| (Vec3::from_array(m.centre.map(|v| v as f32)), Vec3::from_array(m.normal.map(|v| v as f32)))).collect()
}

/// Markers of `from` and `to` that are the same sticker under `to <- from` = `t`.
fn match_markers(from: &[Marker], to: &[Marker], t: &Transform) -> Vec<(Vec3, Vec3, Vec3)> {
    let moved: Vec<Marker> = from.iter().map(|(c, n)| (t.transform_point3(*c), t.rotation * *n)).collect();
    let nearest = |c: Vec3, set: &[Marker]| set.iter().enumerate().map(|(k, m)| (m.0.distance(c), k)).fold((f32::INFINITY, usize::MAX), |a, b| if b.0 < a.0 { b } else { a });
    let mut out = Vec::new();
    for (i, (c, n)) in moved.iter().enumerate() {
        let (d, j) = nearest(*c, to);
        if d < MARKER_MATCH_MM && n.dot(to[j].1) > MARKER_MATCH_COS && nearest(to[j].0, &moved).1 == i {
            out.push((from[i].0, *c, to[j].0));
        }
    }
    out
}

/// The best fit of the markers two scans share, near `t` (`real_data_trim.rs`, `marker_agreement`).
fn marker_fit(from: &[Marker], to: &[Marker], t: &Transform) -> Transform {
    let first = match_markers(from, to, t);
    assert!(first.len() >= 4, "{} shared markers", first.len());
    let correction = scancraft_align::horn::horn(&first.iter().map(|(_, a, b)| (*a, *b)).collect::<Vec<_>>()).expect("fit");
    let pairs: Vec<(Vec3, Vec3)> = match_markers(from, to, &compose(&correction, t)).iter().map(|(a, _, b)| (*a, *b)).collect();
    assert!(pairs.len() >= 4, "{} shared markers", pairs.len());
    scancraft_align::horn::horn(&pairs).expect("fit")
}

/// S2 (inside) onto S1 (outside) with 3.0 mm typed, beside what Align Pass does in the same run.
/// Judged by the verified transform and by the marker chain S2 -> S3 -> S1.
#[test]
#[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA)"]
fn the_real_shell_is_placed_as_two_sides() {
    let Some(files) = files() else {
        eprintln!("SCANCRAFT_ALIGN_DATA is not set; skipping");
        return;
    };
    let scan = |key: &str| merge_ply::load_scan(&files[key], key, false).expect("load scan");
    let (s1, s2) = (scan("S1"), scan("S2"));
    let truth = merge_ply::matrix_from_rows(S2_TO_S1).expect("truth");
    let s3_to_s1 = rigid(Quat::from_array(S3_TO_S1.0), Vec3::from(S3_TO_S1.1));
    let [m1, m2, m3] = ["S1", "S2", "S3"].map(|k| markers(&files[k]));
    let chain = compose(&marker_fit(&m3, &m1, &s3_to_s1), &marker_fit(&m2, &m3, &compose(&s3_to_s1.inverse(), &truth)));
    let clock = std::time::Instant::now();
    let auto = align_robust(&s2.pass, &s1.pass, &RobustConfig::default()).expect("Align Pass");
    let auto_s = clock.elapsed().as_secs_f32();
    let clock = std::time::Instant::now();
    let r = align_two_sides(&s2.pass, &s1.pass, WallThickness::About(3.0), &TwoSidesConfig::default()).expect("Two Sides");
    let hand_s = clock.elapsed().as_secs_f32();
    let both = |t: &Transform| (error(t, &truth, &s2.pass), error(t, &chain, &s2.pass));
    let (a, h) = (both(&auto.transform()), both(&r.best.alignment.transform));
    eprintln!("the two references are {:?} apart", error(&truth, &chain, &s2.pass));
    eprintln!("Align Pass: {:?} from the verified transform, {:?} from the markers, {:?}, {:?}, {auto_s:.1} s", a.0, a.1, auto.verdict(), auto.best.through_wall);
    eprintln!("Two Sides:  {:?} from the verified transform, {:?} from the markers, {:?}, {:?}, free {:.2} mm, weak {}, ambiguity {:?}, {hand_s:.1} s", h.0, h.1, r.best.verdict(), r.wall(), r.free_mm, r.weak(), r.ambiguity.map(|a| a.ratio));
    assert!(h.0 .0 < 2.0 && h.0 .1 < 4.0, "{:?} from the verified transform", h.0);
    assert!((2.5..=3.5).contains(&r.wall().thickness_mm), "wall {:.2} mm", r.wall().thickness_mm);
    // The faces hold it; the few pairs along the rim, where scans are at their worst, are no reason to
    // doubt it.
    assert!(r.best.verdict() == Verdict::Good && !r.weak(), "a right placement is called a guess: {:?}", r.best.alignment.quality);
    assert!(h.0 .0 <= a.0 .0 + 0.05 && h.0 .1 <= a.0 .1 + 0.1, "farther off than Align Pass: {:?} against {:?}", h.0, a.0);
}

/// Move / Turn of S2 onto S3 (both see the inside), from 12 random starts of up to 10 degrees and
/// 10 mm, judged by the stickers both scans show. A fifth of S2 (its rim and bosses) hangs loose
/// beside its largest piece; without it the fit slides.
#[test]
#[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA)"]
fn the_real_shell_is_fitted_back_from_a_rough_placement() {
    let Some(files) = files() else {
        eprintln!("SCANCRAFT_ALIGN_DATA is not set; skipping");
        return;
    };
    let scan = |key: &str| merge_ply::load_scan(&files[key], key, false).expect("load scan").pass;
    let (s2, s3) = (scan("S2"), scan("S3"));
    let s3_to_s1 = rigid(Quat::from_array(S3_TO_S1.0), Vec3::from(S3_TO_S1.1));
    let near = compose(&s3_to_s1.inverse(), &merge_ply::matrix_from_rows(S2_TO_S1).expect("truth"));
    let truth = marker_fit(&markers(&files["S2"]), &markers(&files["S3"]), &near);
    let centre = truth.transform_point3(pass_axes(&s2).expect("axes").centre);
    let mut rng = Rng::new(77);
    let (mut good, mut sum) = (0, 0.0);
    for i in 0..12 {
        let dir = |rng: &mut Rng| Vec3::new(rng.normal(), rng.normal(), rng.normal()).normalize();
        let (deg, mm) = (10.0 * rng.unit(), 10.0 * rng.unit());
        let turn = Quat::from_axis_angle(dir(&mut rng), deg.to_radians());
        let start = compose(&rigid(turn, centre - turn * centre + dir(&mut rng) * mm), &truth);
        let clock = std::time::Instant::now();
        let r = fit_from(&s2, std::slice::from_ref(&s3), &start, None, &HandFitConfig::moved()).expect("enough points");
        let end = r.fitted.map_or((f32::INFINITY, f32::INFINITY), |c| error(&c.alignment.transform, &truth, &s2));
        eprintln!("start {i} ({deg:.1} deg {mm:.1} mm): {end:?} {:?}, ambiguity {:?}, left out {:.3} ({:.1} s)", r.fitted.map(|c| c.verdict()), r.ambiguity.map(|a| a.ratio), r.left_out, clock.elapsed().as_secs_f32());
        good += usize::from(end.0 <= 0.5 && end.1 <= 1.0);
        sum += end.1;
    }
    eprintln!("{good} of 12 within 0.5 deg / 1 mm of the markers, mean {:.2} mm", sum / 12.0);
    assert!(good >= 11, "{good} of 12");
}
