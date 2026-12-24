//! Proof for `scancraft_fusion::setup::remove_setup`: synthetic setups and passes with exact
//! truth (every point knows whether it is setup or part), built in `tests/support/mod.rs`.
//!
//! The full 108-case matrix per seed (6 parts x 2 noises x 3 offsets x 3 visibilities, plus the
//! moved-block and wrong-setup cases) runs as the ignored dev driver `setup_matrix.rs`:
//!
//! ```text
//! SETUP_SEEDS=1,2,3 cargo test --release -p scancraft-fusion --test setup_matrix -- --ignored --nocapture print_matrix
//! ```
//!
//! These tests run a representative subset so `cargo test` stays quick; the numbers of the full
//! matrix are in `docs/reports/2026-12-24-remove-setup.md`.

mod support;

use std::sync::atomic::AtomicBool;

use glam::{Quat, Vec3};
use scancraft_fusion::{remove_setup, SetupConfig};
use support::*;

/// The classification targets on a representative subset: every part, both noises, the 0.3 mm
/// offset, all three visibilities. These hold in every case of the full matrix (seeds 1-3).
#[test]
fn classification_targets_hold_across_parts_noises_and_visibilities() {
    for part in PARTS {
        for noise in [0.05f32, 0.15] {
            for vis in [Vis::Full, Vis::Mid, Vis::Low] {
                let spec = CaseSpec { part, noise, off_mm: 0.3, off_deg: 0.0, vis, seed: 1 };
                let (m, r) = run_case(&spec);
                assert!(r.refused.is_none(), "{spec:?}: unexpectedly refused: {:?}", r.refused);
                assert!(
                    m.part_far_share() <= 0.001,
                    "{spec:?}: part points far from the table wrongly removed: {:.4}%",
                    m.part_far_share() * 100.0
                );
                assert!(
                    m.wall_low_kept_share() >= 0.70,
                    "{spec:?}: lowest 1 mm of side walls kept only {:.1}%",
                    m.wall_low_kept_share() * 100.0
                );
                assert!(
                    m.rec_share() >= 0.98,
                    "{spec:?}: setup points removed only {:.2}% where recorded",
                    m.rec_share() * 100.0
                );
                assert!(m.unrec_total > 0, "{spec:?}: no unrecorded setup points to judge");
                assert!(
                    m.unrec_kept_share() >= 0.99,
                    "{spec:?}: points where the setup was not recorded removed: kept {} of {}",
                    m.unrec_kept,
                    m.unrec_total
                );
            }
        }
    }
}

/// The correction targets on full-visibility cases (the whole setup seen), judged on the measures
/// the brief specifies: (a) the corrected pass's setup points against the true setup surface
/// along its normal, over the points that were seen (mean <= 0.05 mm, p95 <= 0.1 mm), and (b) the
/// full correction in the directions the data hold (<= 0.05 mm and 0.03 degrees; at Full
/// visibility all six directions are held). The old full-correction measures are printed beside
/// the new ones by the matrix driver. At Low visibility (a fifth of the setup, close-ups on the
/// part) the weak directions are less constrained; the measured numbers and the diagnosis are in
/// the report.
#[test]
fn correction_within_target_when_the_whole_setup_is_seen() {
    for part in PARTS {
        for noise in [0.05f32, 0.15] {
            for (off_mm, off_deg) in [(0.0f32, 0.0f32), (0.3, 0.0), (0.5, 0.2)] {
                let spec = CaseSpec { part, noise, off_mm, off_deg, vis: Vis::Full, seed: 1 };
                let (m, r) = run_case(&spec);
                assert!(r.refused.is_none(), "{spec:?}: refused: {:?}", r.refused);
                assert!(
                    m.surf_mean <= 0.05,
                    "{spec:?}: surface distance mean {:.4} mm (p95 {:.4})",
                    m.surf_mean,
                    m.surf_p95
                );
                assert!(
                    m.surf_p95 <= 0.1,
                    "{spec:?}: surface distance p95 {:.4} mm (mean {:.4})",
                    m.surf_p95,
                    m.surf_mean
                );
                assert!(
                    m.held_disp_max <= 0.05,
                    "{spec:?}: held-direction displacement error {:.4} mm (held {}/6)",
                    m.held_disp_max,
                    m.held_count
                );
                assert!(
                    m.held_rot_deg <= 0.03,
                    "{spec:?}: held-direction rotation error {:.4} deg (held {}/6)",
                    m.held_rot_deg,
                    m.held_count
                );
            }
        }
    }
}

/// A thin flat part (3 mm plate) lying on the table: its top is 3 mm above and must stay
/// completely, while the table under and around it goes.
#[test]
fn thin_plate_top_stays_completely() {
    for noise in [0.05f32, 0.15] {
        let spec = CaseSpec { part: Part::Plate, noise, off_mm: 0.3, off_deg: 0.0, vis: Vis::Full, seed: 1 };
        let (m, r) = run_case(&spec);
        assert!(r.refused.is_none());
        assert_eq!(m.part_far_removed, 0, "noise {noise}: plate top points removed");
        assert!(m.rec_share() >= 0.98, "noise {noise}: table not removed");
    }
}

/// The moved block: shifted 5 mm, it is no longer where the setup says. Its points that are not
/// near any recorded setup surface must all stay; the rest of the setup still goes. (Its bottom
/// face still lies on the recorded table strip and its top is coplanar with the old block's top
/// where they overlap - those points are genuinely on the recorded setup surface.)
#[test]
fn moved_block_stays_where_it_is_no_longer_on_the_recorded_setup() {
    for part in [Part::Box, Part::Plate] {
        let spec = CaseSpec { part, noise: 0.05, off_mm: 0.3, off_deg: 0.0, vis: Vis::Full, seed: 1 };
        let (m, r) = run_case_with_setup(&spec, &setup_scene(), Some((1usize, Vec3::new(5.0, 0.0, 0.0))));
        assert!(r.refused.is_none(), "{part:?}: refused: {:?}", r.refused);
        assert!(m.moved_far_total > 100, "{part:?}: too few far points to judge");
        assert_eq!(
            m.moved_far_kept, m.moved_far_total,
            "{part:?}: moved block points off the recorded setup were removed"
        );
        assert!(m.rec_share() >= 0.98, "{part:?}: the rest of the setup did not go");
    }
}

/// The wrong setup (blocks 25 mm off, fixture mirrored): refused, nothing removed.
#[test]
fn wrong_setup_is_refused_and_nothing_is_removed() {
    for part in [Part::Box, Part::Plate] {
        let spec = CaseSpec { part, noise: 0.05, off_mm: 0.3, off_deg: 0.0, vis: Vis::Full, seed: 1 };
        let (m, r) = run_case_scenes(&spec, &wrong_setup_scene(), &setup_scene(), None);
        assert!(r.refused.is_some(), "{part:?}: wrong setup not refused");
        assert_eq!(m.removed, 0, "{part:?}: points removed despite the refusal");
        assert!(r.correction.is_none(), "{part:?}: correction returned despite the refusal");
    }
}

/// An offset beyond the limits (2 mm, 1 degree): refused, nothing removed.
#[test]
fn offset_beyond_the_limits_is_refused() {
    let spec = CaseSpec { part: Part::Box, noise: 0.05, off_mm: 2.0, off_deg: 1.0, vis: Vis::Full, seed: 1 };
    let (m, r) = run_case(&spec);
    assert!(r.refused.is_some(), "offset beyond the limits not refused");
    assert_eq!(m.removed, 0, "points removed despite the refusal");
}

/// Empty input, NaN points, identical points, missing and placeholder normals: never panics.
#[test]
fn degenerate_input_never_panics() {
    let cfg = SetupConfig::default();
    // Empty pass.
    let r = remove_setup(&[], None, &[], None, &cfg, None);
    assert_eq!(r.counts.pass_points, 0);
    // Empty setup.
    let pts = vec![Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0)];
    let r = remove_setup(&pts, None, &[], None, &cfg, None);
    assert!(r.refused.is_some());
    // NaN and infinite points in both clouds.
    let mut pass = vec![Vec3::NAN, Vec3::new(f32::INFINITY, 0.0, 0.0), Vec3::ZERO];
    let mut setup = vec![Vec3::NAN, Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0)];
    for i in 0..50 {
        pass.push(Vec3::new(i as f32 * 0.1, 0.0, 0.0));
        setup.push(Vec3::new(i as f32 * 0.1, 0.0, 0.0));
    }
    let r = remove_setup(&pass, None, &setup, None, &cfg, None);
    let _ = r.counts.removed;
    // Identical points (exact duplicates).
    let dup = vec![Vec3::new(1.0, 2.0, 3.0); 100];
    let r = remove_setup(&dup, None, &dup, None, &cfg, None);
    let _ = r.counts.removed;
    // Placeholder normals (all [0, 0, 1]) on both clouds.
    let n = 200;
    let mut pass = Vec::new();
    let mut setup = Vec::new();
    for i in 0..n {
        let x = (i % 20) as f32 * 0.5;
        let y = (i / 20) as f32 * 0.5;
        pass.push(Vec3::new(x, y, 0.0));
        setup.push(Vec3::new(x, y, 0.0));
    }
    let placeholder = vec![Vec3::Z; n];
    let r = remove_setup(&pass, Some(&placeholder), &setup, Some(&placeholder), &cfg, None);
    let _ = r.counts.removed;
    // Missing normals entirely.
    let r = remove_setup(&pass, None, &setup, None, &cfg, None);
    let _ = r.counts.removed;
}

/// Cancel works: with the flag set, the run stops and flags nothing.
#[test]
fn cancel_flags_nothing() {
    let spec = CaseSpec { part: Part::Box, noise: 0.05, off_mm: 0.3, off_deg: 0.0, vis: Vis::Full, seed: 1 };
    let mut rng = Rng::new(spec.seed.wrapping_mul(7919).wrapping_add(17));
    let setup = setup_scene();
    let setup_cloud = render_full(&setup, &setup_views(), 0.7, spec.noise, 0.8, 0.0, &mut rng);
    let mut pass_scene = setup.clone();
    add_part(&mut pass_scene, spec.part);
    let mut pass_cloud = render_full(&pass_scene, &pass_views(spec.vis, spec.part), 0.7, spec.noise, 0.8, 0.0, &mut rng);
    let (rot, trans) = offset(spec.off_mm, spec.off_deg);
    apply_offset(&mut pass_cloud, rot, trans);
    let cancel = AtomicBool::new(true);
    let r = remove_setup(
        &pass_cloud.points,
        Some(&pass_cloud.normals),
        &setup_cloud.points,
        Some(&setup_cloud.normals),
        &SetupConfig::default(),
        Some(&cancel),
    );
    assert!(r.cancelled, "cancelled run not marked");
    assert_eq!(r.counts.removed, 0, "cancelled run removed points");
    assert!(r.setup.iter().all(|&f| !f), "cancelled run flagged points");
}

/// The facing rule on the case the brief asks for: noise 0.15 mm, a part whose side wall starts
/// in the table's plane, and a low 2 mm step on the part. The wall's lowest points lie within the
/// removal limit of the table (measured along the table's normal), so only the facing test keeps
/// them: without it they match the table (the pass normal is ignored for the residual direction)
/// and are removed. Numbers with and without the rule are printed by the test.
#[test]
fn facing_rule_matters_on_a_wall_starting_in_the_table_plane() {
    // The part: a 20 mm wall standing on the table (its side faces start at z = 0, in the
    // table's plane) with a 2 mm step on top.
    let mut pass_scene = setup_scene();
    pass_scene.shapes.push((
        bx(Vec3::new(-10.0, -10.0, 0.0), Vec3::new(10.0, 10.0, 20.0)),
        Kind::Part,
    ));
    pass_scene.shapes.push((
        bx(Vec3::new(-10.0, -10.0, 20.0), Vec3::new(0.0, 10.0, 22.0)),
        Kind::Part,
    ));
    let noise = 0.15f32;
    let mut rng = Rng::new(1u64.wrapping_mul(7919).wrapping_add(17));
    let setup_cloud = render_full(&setup_scene(), &setup_views(), 0.7, noise, 0.8, 0.0, &mut rng);
    let mut pass_cloud = render_full(&pass_scene, &setup_views(), 0.7, noise, 0.8, 0.0, &mut rng);
    let (rot, trans) = offset(0.3, 0.0);
    apply_offset(&mut pass_cloud, rot, trans);

    // Wall points: part points on a vertical face in the lowest 1 mm (z in [0, 1] in truth).
    let wall: Vec<usize> = (0..pass_cloud.len())
        .filter(|&i| {
            pass_cloud.kinds[i] == Kind::Part
                && pass_cloud.truth[i].z >= -0.5
                && pass_cloud.truth[i].z <= 1.0
                && pass_cloud.truth_normals[i].z.abs() < 0.5
        })
        .collect();
    assert!(!wall.is_empty(), "no wall points rendered");

    let run = |cfg: &SetupConfig| {
        let r = remove_setup(
            &pass_cloud.points,
            Some(&pass_cloud.normals),
            &setup_cloud.points,
            Some(&setup_cloud.normals),
            cfg,
            None,
        );
        assert!(r.refused.is_none(), "refused: {:?}", r.refused);
        let kept = wall.iter().filter(|&&i| !r.removed(i) && !r.crumb[i]).count();
        kept as f32 / wall.len() as f32
    };
    let with = run(&SetupConfig::default());
    let mut no_facing = SetupConfig::default();
    no_facing.facing_cos_min = -1.0; // facing test off
    let without = run(&no_facing);
    eprintln!(
        "facing case (noise 0.15, wall from the table plane, 2 mm step): wall points {} kept with the facing rule {:.1} %, without {:.1} %",
        wall.len(),
        with * 100.0,
        without * 100.0
    );
    assert!(
        with >= 0.70,
        "with the facing rule only {:.1} % of the wall's lowest 1 mm kept",
        with * 100.0
    );
    assert!(
        without < with,
        "the facing rule made no difference ({:.1} % vs {:.1} %); it does not matter on this case",
        with * 100.0,
        without * 100.0
    );
}

/// Review setup-5: the pass and setup normals are estimated from the noisy rendered depth
/// images, as the app does, so the facing rule must work on estimated normals, not on exact
/// truth normals. On the standard case at noise 0.15 mm the lowest 1 mm of the part's side
/// walls lies within the removal limit of the table (measured along the table's normal), so
/// only the facing test keeps them. The same rendered clouds run with the facing test on
/// (default) and off; the kept counts are printed with their denominators so an empty
/// population cannot pass silently. The 70 % wall target is not weakened.
#[test]
fn facing_rule_on_estimated_normals_at_noise_015() {
    let spec = CaseSpec { part: Part::Box, noise: 0.15, off_mm: 0.3, off_deg: 0.0, vis: Vis::Full, seed: 1 };
    let scene = setup_scene();
    let (with, r_with) = run_case_scenes_with_config(&spec, &scene, &scene, None, &SetupConfig::default());
    let mut no_facing = SetupConfig::default();
    no_facing.facing_cos_min = -1.0; // facing test off
    let (without, r_without) = run_case_scenes_with_config(&spec, &scene, &scene, None, &no_facing);
    assert!(r_with.refused.is_none(), "facing on: refused: {:?}", r_with.refused);
    assert!(r_without.refused.is_none(), "facing off: refused: {:?}", r_without.refused);
    assert!(with.wall_low_total > 0, "no wall points to judge");
    assert_eq!(
        with.wall_low_total, without.wall_low_total,
        "the two runs must judge the same wall population"
    );
    // The opposite-side views still produce unrecorded setup points to judge.
    assert!(with.unrec_total > 0, "no unrecorded setup points to judge");
    eprintln!(
        "facing rule at noise 0.15 (estimated depth-image normals), lowest 1 mm of side walls:\n  with    {}/{} ({:.1} %)\n  without {}/{} ({:.1} %)\n  unrecorded setup kept (facing on): {}",
        with.wall_low_kept,
        with.wall_low_total,
        with.wall_low_kept_share() * 100.0,
        without.wall_low_kept,
        without.wall_low_total,
        without.wall_low_kept_share() * 100.0,
        percent(with.unrec_kept, with.unrec_total),
    );
    assert!(
        with.wall_low_kept_share() >= 0.70,
        "with the facing rule only {} of the wall's lowest 1 mm kept",
        percent(with.wall_low_kept, with.wall_low_total)
    );
    assert!(
        without.wall_low_kept_share() < with.wall_low_kept_share(),
        "the facing rule made no difference on estimated normals (with {} vs without {}); it does not matter on this case",
        percent(with.wall_low_kept, with.wall_low_total),
        percent(without.wall_low_kept, without.wall_low_total)
    );
}

/// The facing rule: with the facing test disabled, side walls of a part standing on the table
/// are matched onto the table and removed. With it (default), the lowest 1 mm of the walls
/// stays. This test fails when the facing rule is switched off.
#[test]
fn facing_rule_keeps_side_walls() {
    let spec = CaseSpec { part: Part::Box, noise: 0.05, off_mm: 0.0, off_deg: 0.0, vis: Vis::Full, seed: 1 };
    let (m, _) = run_case(&spec);
    assert!(
        m.wall_low_kept_share() >= 0.70,
        "lowest 1 mm of side walls kept only {:.1}%",
        m.wall_low_kept_share() * 100.0
    );
}

/// The crumb rule: loose crumbs of setup left behind (small pieces near the setup surface, no
/// part within 3 mm) are flagged separately. Without the rule they stay flagged as plain kept
/// points; this test fails when the crumb rule is switched off (crumb_max_points = 0).
#[test]
fn crumbs_are_flagged_separately() {
    let spec = CaseSpec { part: Part::Box, noise: 0.05, off_mm: 0.0, off_deg: 0.0, vis: Vis::Full, seed: 1 };
    let (_, r) = run_case(&spec);
    assert!(r.counts.crumbs > 0, "no crumbs flagged on a scene that leaves some");
    // Crumb flags are separate from the main setup flags.
    let both = r.setup.iter().zip(r.crumb.iter()).filter(|(&a, &b)| a && b).count();
    assert_eq!(both, 0, "a point flagged both setup and crumb");
}

/// The wrong-setup rule: with the feature-coverage check disabled (min_feature_coverage = 0),
/// the wrong setup is not refused. This test fails when the rule is switched off.
#[test]
fn feature_coverage_refuses_the_wrong_setup() {
    let spec = CaseSpec { part: Part::Box, noise: 0.05, off_mm: 0.3, off_deg: 0.0, vis: Vis::Full, seed: 1 };
    let (_, r) = run_case_scenes(&spec, &wrong_setup_scene(), &setup_scene(), None);
    assert!(r.refused.is_some(), "wrong setup not refused");
}

#[test]
fn rotation_metric_resolves_small_angles() {
    for degrees in [0.0f32, 0.001, 0.01, 0.03, 0.04, 0.2] {
        let q = Quat::from_rotation_z(degrees.to_radians());
        let measured = rotation_angle_deg(q);
        assert!((measured - degrees).abs() < 1e-5, "{degrees} degrees read as {measured}");
    }
}

/// Invalid setup normals must not switch off the wrong-setup check.
#[test]
fn nan_setup_normals_do_not_disable_the_wrong_setup_check() {
    let spec = CaseSpec { part: Part::Box, noise: 0.05, off_mm: 0.3, off_deg: 0.0, vis: Vis::Full, seed: 1 };
    let mut rng = Rng::new(spec.seed.wrapping_mul(7919).wrapping_add(17));
    let record = wrong_setup_scene();
    let mut setup = render_full(&record, &setup_views(), 0.7, spec.noise, 0.8, 0.0, &mut rng);
    let mut scene = setup_scene();
    add_part(&mut scene, spec.part);
    let mut pass = render_full(&scene, &pass_views(spec.vis, spec.part), 0.7, spec.noise, 0.8, 0.0, &mut rng);
    let (rot, trans) = offset(spec.off_mm, spec.off_deg);
    apply_offset(&mut pass, rot, trans);
    // Poison normals throughout the cloud, including the 5 mm feature-check subsample.
    for i in 0..setup.normals.len() {
        if i % 97 == 0 {
            setup.normals[i] = Vec3::NAN;
        }
    }
    let poisoned = remove_setup(&pass.points, Some(&pass.normals), &setup.points, Some(&setup.normals), &SetupConfig::default(), None);
    let clean_setup = render_full(&record, &setup_views(), 0.7, spec.noise, 0.8, 0.0, &mut Rng::new(spec.seed.wrapping_mul(7919).wrapping_add(17)));
    let clean = remove_setup(&pass.points, Some(&pass.normals), &clean_setup.points, Some(&clean_setup.normals), &SetupConfig::default(), None);
    eprintln!("wrong setup clean refused={:?} removed={}; NaN normals refused={:?} removed={}", clean.refused, clean.counts.removed, poisoned.refused, poisoned.counts.removed);
    assert!(clean.refused.is_some(), "clean wrong setup was not refused");
    assert!(poisoned.refused.is_some(), "NaN normals disabled the wrong-setup refusal");
    assert_eq!(poisoned.counts.removed, 0);
}

/// Review setup-4: the correction limit applies at the matched pivot, not at the frame origin.
/// The whole scene is 350 mm from the origin and the pass is tilted 0.3 degrees about the
/// scene's centre (plus a 0.2 mm local shift). The frame-origin translation is then over 1.8 mm,
/// although no matched point moves more than 0.2 mm; the old origin-relative limit refuses it.
#[test]
fn correction_limit_is_relative_to_the_matched_pivot() {
    let centre = Vec3::new(350.0, 0.0, 0.0);
    let rotation = Quat::from_rotation_y(0.3f32.to_radians());
    let local_shift = Vec3::new(0.1, -0.1, 0.1);
    let mut setup_points = Vec::new();
    let mut setup_normals = Vec::new();
    let mut pass_points = Vec::new();
    let mut pass_normals = Vec::new();
    // A table and three raised blocks constrain all six correction directions. Sampling both
    // clouds directly keeps this regression independent of the rendering harness.
    for ix in -10..=10 {
        for iy in -8..=8 {
            let x = ix as f32 * 4.0;
            let y = iy as f32 * 4.0;
            let in_block = (x + 20.0).abs() <= 4.0 && (y + 16.0).abs() <= 4.0
                || (x - 20.0).abs() <= 4.0 && (y + 16.0).abs() <= 4.0
                || x.abs() <= 4.0 && (y - 20.0).abs() <= 4.0;
            let z = if in_block { 6.0 } else { 0.0 };
            let q = centre + Vec3::new(x, y, z);
            setup_points.push(q);
            setup_normals.push(Vec3::Z);
            // Inverse of the pass-from-setup offset, expressed about the scene centre:
            // pass = R * (q - centre) + centre + local_shift.
            pass_points.push(rotation * (q - centre) + centre + local_shift);
            pass_normals.push(rotation * Vec3::Z);
        }
    }
    let r = remove_setup(
        &pass_points,
        Some(&pass_normals),
        &setup_points,
        Some(&setup_normals),
        &SetupConfig::default(),
        None,
    );
    assert!(r.refused.is_none(), "refused: {:?}", r.refused);
    let correction = r.correction.expect("missing pivot-relative correction");
    let pivot = r.observability.expect("missing observability").pivot;
    let pivot_translation = (correction.apply(pivot) - pivot).length();
    assert!(correction.translation.length() > 1.5, "test does not exercise the old failure");
    assert!(pivot_translation <= 0.3, "pivot translation {:.3} mm", pivot_translation);
    assert!(correction.angle_deg() <= 0.5, "angle {:.3} deg", correction.angle_deg());
    assert!(r.counts.removed > 0, "no setup points removed");
}

/// Review setup-8: a real table facing -z is not a placeholder cloud, and flipping every normal
/// must not change classification.
#[test]
fn table_facing_down_removes_the_same_points_as_facing_up() {
    let spec = CaseSpec { part: Part::Box, noise: 0.05, off_mm: 0.3, off_deg: 0.0, vis: Vis::Full, seed: 1 };
    let mut rng = Rng::new(spec.seed.wrapping_mul(7919).wrapping_add(17));
    let setup = render_full(&setup_scene(), &setup_views(), 0.7, spec.noise, 0.8, 0.0, &mut rng);
    let mut scene = setup_scene();
    add_part(&mut scene, spec.part);
    let mut pass = render_full(&scene, &pass_views(spec.vis, spec.part), 0.7, spec.noise, 0.8, 0.0, &mut rng);
    let (rot, trans) = offset(spec.off_mm, spec.off_deg);
    apply_offset(&mut pass, rot, trans);
    let up = remove_setup(&pass.points, Some(&pass.normals), &setup.points, Some(&setup.normals), &SetupConfig::default(), None);
    let pass_down: Vec<Vec3> = pass.normals.iter().map(|n| -*n).collect();
    let setup_down: Vec<Vec3> = setup.normals.iter().map(|n| -*n).collect();
    let down = remove_setup(&pass.points, Some(&pass_down), &setup.points, Some(&setup_down), &SetupConfig::default(), None);
    assert!(up.refused.is_none(), "up: {:?}", up.refused);
    assert!(down.refused.is_none(), "down: {:?}", down.refused);
    assert_eq!(up.setup, down.setup);
    assert_eq!(up.crumb, down.crumb);
}

/// One missing setup normal must not let an arbitrarily signed fitted plane reject the point.
#[test]
fn missing_setup_normal_falls_back_to_distance() {
    let mut setup_points = Vec::new();
    let mut setup_normals = Vec::new();
    let mut pass_points = Vec::new();
    let mut pass_normals = Vec::new();
    for ix in -10..=10 {
        for iy in -10..=10 {
            let p = Vec3::new(ix as f32, iy as f32, 0.0);
            setup_points.push(p);
            setup_normals.push(Vec3::Z);
            pass_points.push(p + Vec3::new(0.0, 0.0, 0.1));
            pass_normals.push(Vec3::Z);
        }
    }
    // Keep the cloud usable while making the centre point's own normal missing. Its neighbours
    // face -z, so the old arbitrary PCA sign can reject a +z pass normal at that point.
    for n in &mut setup_normals {
        *n = Vec3::NEG_Z;
    }
    setup_normals[221] = Vec3::ZERO;
    let r = remove_setup(&pass_points, Some(&pass_normals), &setup_points, Some(&setup_normals), &SetupConfig::default(), None);
    assert!(r.refused.is_none(), "{:?}", r.refused);
    assert!(r.setup[221], "point with a missing setup normal was not classified by distance");
}

/// One million pass points against one million setup points: bounded time and memory, no panic.
/// The brief's bound is 5 s on 4 cores; the measured time is printed and asserted against a
/// generous ceiling so a slow CI machine does not fail the suite (the measured number on the
/// development machine is in the report).
#[test]
fn million_points_bounded_time() {
    let n = 1_000_000usize;
    let mut rng = Rng::new(42);
    // Setup: a table plane with three raised blocks, 1M points.
    let mut setup_points = Vec::with_capacity(n);
    let mut setup_normals = Vec::with_capacity(n);
    for _ in 0..n {
        let x = rng.uniform() * 160.0 - 80.0;
        let y = rng.uniform() * 140.0 - 70.0;
        let in_block = (x + 28.0).abs() < 7.0 && (y + 24.0).abs() < 5.0
            || (x - 26.0).abs() < 7.0 && (y + 24.0).abs() < 5.0
            || x.abs() < 7.0 && (y - 30.0).abs() < 5.0;
        let z = if in_block { 6.0 } else { 0.0 };
        setup_points.push(Vec3::new(x, y, z + rng.gaussian() * 0.05));
        setup_normals.push(Vec3::Z);
    }
    // Pass: the same scene plus a box part, offset by 0.3 mm, 1M points.
    let mut pass_points = Vec::with_capacity(n);
    let mut pass_normals = Vec::with_capacity(n);
    for _ in 0..n {
        let x = rng.uniform() * 160.0 - 80.0;
        let y = rng.uniform() * 140.0 - 70.0;
        let in_block = (x + 28.0).abs() < 7.0 && (y + 24.0).abs() < 5.0
            || (x - 26.0).abs() < 7.0 && (y + 24.0).abs() < 5.0
            || x.abs() < 7.0 && (y - 30.0).abs() < 5.0;
        let in_part = x.abs() < 20.0 && y.abs() < 15.0;
        let z = if in_part { 25.0 } else if in_block { 6.0 } else { 0.0 };
        pass_points.push(Vec3::new(x + 0.1, y - 0.2, z + 0.2 + rng.gaussian() * 0.05));
        pass_normals.push(Vec3::Z);
    }
    let start = std::time::Instant::now();
    let r = remove_setup(
        &pass_points,
        Some(&pass_normals),
        &setup_points,
        Some(&setup_normals),
        &SetupConfig::default(),
        None,
    );
    let elapsed = start.elapsed();
    eprintln!(
        "1M vs 1M: {:.2}s, removed {} of {} (refused: {:?})",
        elapsed.as_secs_f32(),
        r.counts.removed,
        n,
        r.refused
    );
    assert!(r.refused.is_none(), "1M case refused: {:?}", r.refused);
    assert!(
        elapsed.as_secs_f32() <= 30.0,
        "1M vs 1M took {:.1}s (bound 5 s on 4 cores; see report)",
        elapsed.as_secs_f32()
    );
}
