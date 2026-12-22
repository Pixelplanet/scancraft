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
    align_robust, align_two_sides, compose, fit_from, half_turn, left_placement, nudge, pass_axes, probe, rigid, rotation_angle, Agreement, HandFitConfig, HandLimits, HandOutcome, LeftBecause, Oriented, PassAxes, PassCloud,
    RobustConfig, TwoSidesConfig, Verdict, WallThickness,
};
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
        let a = pass_axes(&plate.points).expect("axes");
        for k in [0, 1] {
            let off = angle_to_nearest(a.axes[k], &[q * Vec3::X, q * Vec3::Y]);
            assert!(off < 2.0, "axis {k} is {off:.1} deg off the edges");
        }
        assert!(angle_to_nearest(a.axes[2], &[q * Vec3::Z]) < 1.0);
        assert!((a.size_mm[0] - 60.0).abs() < 2.5 && (a.size_mm[1] - 60.0).abs() < 2.5, "{:?}", a.size_mm);
        assert!(a.centre.distance(pose.transform_point3(Vec3::new(0.0, 0.0, -1.0))) < 2.5, "middle {:?}", a.centre);
    }
}

/// Blocks that stood on the table beside the plate are not part of its box. Without `main_piece`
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
    }
    let a = pass_axes(&points).expect("axes");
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
        let axes = pass_axes(&bottom.points).expect("axes");
        let hand = (0..3).map(|k| half_turn(&auto, axes.axes[k], axes.centre)).min_by(|a, b| error(a, &truth, &bottom).0.total_cmp(&error(b, &truth, &bottom).0)).expect("three flips");
        let r = fit_from(&bottom, &top, &hand, Some(&auto), &HandFitConfig::flipped()).expect("enough points");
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
    let centre = pass_axes(&source.points).expect("axes").centre;
    let mut rng = Rng::new(17);
    for i in 0..6 {
        let dir = |rng: &mut Rng| Vec3::new(rng.normal(), rng.normal(), rng.normal()).normalize();
        let turn = Quat::from_axis_angle(dir(&mut rng), 10f32.to_radians());
        let c = truth.transform_point3(centre);
        let start = compose(&rigid(turn, c - turn * c + dir(&mut rng) * 10.0), &truth);
        let off = error(&start, &truth, &source);
        assert!(off.0 > 9.0 && off.1 > 5.0, "premise: a rough start, {off:?}");
        let r = fit_from(&source, &target, &start, None, &HandFitConfig::moved()).expect("enough points");
        let end = error(&r.fitted.expect("fitted").alignment.transform, &truth, &source);
        eprintln!("start {i} {off:?} -> {end:?} {:?}", r.fitted.map(|c| c.verdict()));
        assert!(end.0 < 0.5 && end.1 < 1.0, "start {i}: {end:?}");
    }
}

#[test]
fn a_placement_the_fit_leaves_or_that_meets_nothing_is_kept() {
    let (source, target, truth) = object_passes(5);
    let centre = pass_axes(&source.points).expect("axes").centre;
    // Too far off for the limits.
    let start = nudge(&truth, centre, Vec3::new(35.0, 0.0, 10.0), Vec3::new(0.0, 25.0, 25.0));
    let r = fit_from(&source, &target, &start, None, &HandFitConfig::moved()).expect("enough points");
    eprintln!("far start: {:?}, hand {:?}", r.outcome, r.hand.verdict());
    assert_ne!(r.outcome, HandOutcome::Fitted);
    assert!(r.fitted.is_none() && r.hand.alignment.transform == start, "the hand placement is kept");
    // Half a metre away from the other pass there is nothing to hold it.
    let start = nudge(&truth, centre, Vec3::new(500.0, 0.0, 0.0), Vec3::ZERO);
    let r = fit_from(&source, &target, &start, None, &HandFitConfig::moved()).expect("enough points");
    assert!(r.fitted.is_none() && r.hand.alignment.transform == start, "{:?}", r.outcome);
    assert_ne!(r.hand.verdict(), Verdict::Good);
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
    assert!(h.0 .0 <= a.0 .0 + 0.05 && h.0 .1 <= a.0 .1 + 0.1, "farther off than Align Pass: {:?} against {:?}", h.0, a.0);
}
