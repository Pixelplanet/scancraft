//! Two passes on the two faces of a thin bent sheet, sharing no surface: a scan from above sees
//! the top face only, a scan from below the bottom face only, and the rim is in neither. The
//! ordinary feature search finds nothing (or a flank of one lying on a flank of the other);
//! `align_robust` now also tries the passes as the two sides of a wall
//! (`scancraft_align::thin_wall`) and must place them within 1 degree and 1 mm of the truth with
//! the thickness within 0.3 mm. Two unrelated parts must not be placed.
//!
//! The scenes are `scancraft_align::synthetic::thin_sheet_passes`: a V fold with a rounded crease
//! and a curved shell, walls 2, 3.7 and 6 mm, 0.06 mm noise along the lines of sight and normals
//! about 4 degrees off, as a depth-image normal is (`scancraft-synth` README).

use glam::Vec3;
use scancraft_align::synthetic::{thin_sheet_passes, SheetKind};
use scancraft_align::{align_ordinary, align_robust, PassCloud, RobustConfig, ThinWallConfig, Verdict};
use scancraft_core::Transform;

/// (rotation error in degrees, RMS displacement over the pass in mm) against the truth.
fn error(found: &Transform, pose: &Transform, source: &PassCloud) -> (f32, f32) {
    let truth = pose.inverse();
    let probe: Vec<Vec3> = scancraft_align::probe(&source.points, 3000);
    (scancraft_align::rotation_angle(found.rotation, truth.rotation).to_degrees(), scancraft_align::rms_displacement_on(found, &truth, &probe))
}

fn check(kind: SheetKind, wall: f32, seed: u64) {
    let (top, bottom, pose) = thin_sheet_passes(kind, wall, 0.06, 4.0, seed);
    let start = std::time::Instant::now();
    let r = align_robust(&bottom, &top, &RobustConfig::default()).expect("aligned");
    let (rot, mm) = error(&r.transform(), &pose, &bottom);
    let through = r.best.through_wall;
    eprintln!("{kind:?} wall {wall}: {rot:.2} deg {mm:.2} mm, {:?} {:?} consistent {} ambiguous {} ({:.0} s)", r.verdict(), through, r.consistent, r.ambiguous(), start.elapsed().as_secs_f32());
    assert!(rot < 1.0 && mm < 1.0, "{kind:?} wall {wall}: {rot:.2} deg, {mm:.2} mm from the truth");
    let tw = through.unwrap_or_else(|| panic!("{kind:?} wall {wall}: not found through the wall"));
    assert!((tw.thickness_mm - wall).abs() < 0.3, "{kind:?} wall {wall}: thickness {:.2} mm", tw.thickness_mm);
    assert!(tw.fraction > 0.9 && tw.reverse_fraction > 0.9, "{tw:?}");
    assert_eq!(r.verdict(), Verdict::Good, "{:?}", r.best.alignment.quality);
    assert!(r.consistent && !r.ambiguous(), "consistent {} ambiguous {}", r.consistent, r.ambiguous());
}

#[test]
fn a_v_fold_is_placed_through_its_wall() {
    for wall in [2.0, 3.7, 6.0] {
        check(SheetKind::VFold, wall, 11);
    }
}

#[test]
fn a_curved_shell_is_placed_through_its_wall() {
    for wall in [2.0, 3.7, 6.0] {
        check(SheetKind::Dome, wall, 12);
    }
}

/// Without the thin-wall search the same pair has no usable placement: the flat flanks of the
/// folded sheet lie on each other's planes, so the search finds a Good-looking result over a third
/// of the pass that is 140 mm and a half turn from the truth. This is the control for the tests
/// above: `thin_wall: None` is the ordinary search alone, as on the base commit (the tests above
/// cannot be compiled there, they use the new API, so this A/B is what shows the base's failure).
#[test]
fn the_ordinary_search_does_not_find_the_wall_placement() {
    let (top, bottom, pose) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 11);
    let r = align_robust(&bottom, &top, &RobustConfig { thin_wall: None, ..RobustConfig::default() }).expect("aligned");
    let (rot, mm) = error(&r.transform(), &pose, &bottom);
    eprintln!("ordinary: {rot:.1} deg {mm:.1} mm, {:?}, contact {:.2}", r.verdict(), r.best.alignment.quality.contact());
    assert!(rot > 10.0 || mm > 20.0, "the ordinary search placed it: {rot:.2} deg {mm:.2} mm");
    assert!(r.best.through_wall.is_none());
}

/// Two unrelated parts (the bottom of a curved shell against the top of a V fold) have no wall in
/// common: nothing may be placed through a wall, and the result must be exactly what the ordinary
/// search gives without the thin-wall path (the ordinary search may still call a poor overlap of
/// two unrelated surfaces what it likes; that is not changed here, its score is far below any
/// real placement).
#[test]
fn unrelated_parts_are_not_placed_through_a_wall() {
    let (v_top, _, _) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 21);
    let (_, dome_bottom, _) = thin_sheet_passes(SheetKind::Dome, 3.7, 0.06, 4.0, 22);
    let with = align_robust(&dome_bottom, &v_top, &RobustConfig::default());
    let without = align_robust(&dome_bottom, &v_top, &RobustConfig { thin_wall: None, ..RobustConfig::default() });
    match (with, without) {
        (Ok(w), Ok(o)) => {
            eprintln!("unrelated: {:?} through {:?} score {:.3}; ordinary {:?} score {:.3}", w.verdict(), w.best.through_wall, w.best.score(), o.verdict(), o.best.score());
            assert!(w.best.through_wall.is_none(), "placed through a wall: {:?}", w.best.through_wall);
            assert!(w.candidates.iter().all(|c| c.through_wall.is_none()), "a wall candidate survived");
            assert_eq!((w.verdict(), w.consistent), (o.verdict(), o.consistent), "the thin-wall path changed the result");
            assert!((w.best.score() - o.best.score()).abs() < 1e-4);
            assert!(w.best.score() < 0.05, "a placement of unrelated parts scored {:.3}", w.best.score());
        }
        (Err(_), Err(_)) => {}
        (w, o) => panic!("the thin-wall path changed whether there is a placement: {} / {}", w.is_ok(), o.is_ok()),
    }
}

/// The expensive refinement runs once per hypothesis, not once per thickness and direction that
/// found the same placement: the six coarse poses of a V fold (three thicknesses, two directions)
/// agree within the supporters' limits in each direction, so fewer than six are refined, and the
/// result is as good as ever.
#[test]
fn the_refinement_runs_once_per_distinct_pose() {
    let (top, bottom, pose) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 11);
    let r = align_robust(&bottom, &top, &RobustConfig::default()).expect("aligned");
    let search = r.wall_search.as_ref().expect("the wall search ran");
    eprintln!("poses {} walls {} distinct {} polished {}", search.poses.len(), search.walls, search.distinct, search.polished);
    assert!(search.walls >= 5, "premise: the thicknesses and directions find a wall {} times", search.walls);
    assert!(search.polished < search.walls, "{} of {} refined: a pose found again was refined again", search.polished, search.walls);
    assert_eq!(search.polished, search.distinct.min(ThinWallConfig::default().polish));
    let (rot, mm) = error(&r.transform(), &pose, &bottom);
    assert!(rot < 1.0 && mm < 1.0, "{rot:.2} deg {mm:.2} mm");
    assert!(r.best.through_wall.is_some());
}

/// The ordinary search finding nothing at all (every feature run fails) is no reason not to try
/// the wall: a smooth opposite-face pair has no shared surface for the features to find. Here the
/// ordinary feature grid is made far too coarse to find anything.
#[test]
fn a_wall_pair_is_placed_when_the_ordinary_search_finds_nothing() {
    for kind in [SheetKind::VFold, SheetKind::Dome] {
        let (top, bottom, pose) = thin_sheet_passes(kind, 3.7, 0.06, 4.0, 11);
        let coarse = RobustConfig { voxel_factors: vec![40.0], ..RobustConfig::default() };
        let ordinary = align_robust(&bottom, &top, &RobustConfig { thin_wall: None, ..coarse.clone() });
        assert!(ordinary.is_err(), "premise: the ordinary search finds nothing, {:?}", ordinary.map(|r| r.verdict()));
        let r = align_robust(&bottom, &top, &coarse).unwrap_or_else(|e| panic!("{kind:?}: not placed: {e}"));
        let (rot, mm) = error(&r.transform(), &pose, &bottom);
        eprintln!("{kind:?}: {rot:.2} deg {mm:.2} mm, {:?}", r.best.through_wall);
        assert!(rot < 1.0 && mm < 1.0, "{kind:?}: {rot:.2} deg, {mm:.2} mm from the truth");
        let tw = r.best.through_wall.expect("through the wall");
        assert!((tw.thickness_mm - 3.7).abs() < 0.3, "{tw:?}");
        assert_eq!(r.verdict(), Verdict::Good);
    }
}

/// Only refined placements are offered: every wall placement in the result is one the refinement
/// produced and kept (with a single refinement, the others of the coarse search are dropped, not
/// listed unrefined as rivals).
#[test]
fn only_refined_wall_placements_are_offered() {
    for (kind, wall, seed) in [(SheetKind::VFold, 3.7, 11), (SheetKind::Dome, 3.7, 12), (SheetKind::Dome, 2.0, 12)] {
        let (top, bottom, _) = thin_sheet_passes(kind, wall, 0.06, 4.0, seed);
        let config = RobustConfig { thin_wall: Some(ThinWallConfig { polish: 1, ..ThinWallConfig::default() }), ..RobustConfig::default() };
        let r = align_robust(&bottom, &top, &config).expect("aligned");
        let search = r.wall_search.as_ref().expect("the wall search ran");
        let offered: Vec<&scancraft_align::Candidate> = r.candidates.iter().chain(&r.alternatives).filter(|c| c.through_wall.is_some()).collect();
        eprintln!("{kind:?} {wall}: {} refined, {} wall placements offered, {} coarse poses", search.refined.len(), offered.len(), search.poses.len());
        assert!(search.polished <= 1);
        for c in offered {
            assert!(search.refined.contains(&c.alignment.transform), "{kind:?} {wall}: an unrefined wall placement is offered");
        }
    }
}

/// The thicknesses that "support" a placement are counted at the pose it ended at, after the
/// refinement and the slide, on the probe the search used, not at the coarse pose it started from.
/// With the agreement limits tight (0.2 deg / 0.5 mm) a refined pose agrees with none of the coarse
/// poses it grew from: the old count (taken at the coarse pose, so at least 1) differs from the new.
#[test]
fn the_supporters_are_counted_at_the_final_pose() {
    let tight = ThinWallConfig { agree_rotation_deg: 0.2, agree_offset_mm: 0.5, ..ThinWallConfig::default() };
    let mut differs = 0;
    for (kind, wall, seed) in [(SheetKind::Dome, 3.7, 12), (SheetKind::VFold, 3.7, 11)] {
        let (top, bottom, _) = thin_sheet_passes(kind, wall, 0.06, 4.0, seed);
        let config = RobustConfig { thin_wall: Some(tight.clone()), ..RobustConfig::default() };
        let r = align_robust(&bottom, &top, &config).expect("aligned");
        let search = r.wall_search.as_ref().expect("the wall search ran");
        let tw = r.best.through_wall.expect("through the wall");
        let recount = scancraft_align::thin_wall::supporters(&r.best.alignment.transform, &search.poses, &search.probe, &tight);
        let at_start = search.poses.iter().map(|p| scancraft_align::thin_wall::supporters(&p.transform, &search.poses, &search.probe, &tight)).min().unwrap_or(0);
        eprintln!("{kind:?} {wall}: supporting {} (recount {recount}), at a coarse pose {at_start}", tw.supporting);
        assert_eq!(tw.supporting, recount, "{kind:?} {wall}");
        if recount != at_start {
            differs += 1;
        }
    }
    assert!(differs > 0, "premise: the final pose is counted differently from a coarse pose on some sheet");
}

/// Two passes of an ordinary (solid) part, each seen from one side, overlapping by about half:
/// Good and consistent over less than the 0.6 of the pass that settles a pair, which used to start
/// the wall search (1-2 minutes on real passes) for the same result.
fn partial_overlap_of_a_solid_part() -> (PassCloud, PassCloud) {
    use glam::Quat;
    use scancraft_align::synthetic::{object, pass, ring};
    let part = object(3.0);
    let views = |pose: &Transform| {
        let target = pose.transform_point3(Vec3::ZERO);
        let mut v = ring(target, 0.8, 0.0, 1.2, 6, 340.0);
        v.extend(ring(target, 0.3, 0.0, 1.2, 6, 340.0));
        v
    };
    let (a_pose, b_pose) = (Transform::default(), scancraft_align::rigid(Quat::from_rotation_z(2.0), Vec3::ZERO));
    (pass(&part, &b_pose, &views(&b_pose), 0.08, 1.5, 6), pass(&part, &a_pose, &views(&a_pose), 0.08, 1.5, 5))
}

/// The wall search only runs where there is a reason: a Good, consistent partial overlap of an
/// ordinary part shows no sign of a thin wall (the passes are not sheet-like, no result pairs
/// them as two faces) and gets the ordinary result as it is, at the ordinary cost.
#[test]
fn a_good_partial_overlap_of_an_ordinary_part_does_not_run_the_wall_search() {
    let (moving, reference) = partial_overlap_of_a_solid_part();
    let ordinary = align_ordinary(&moving, &reference, &RobustConfig::default()).expect("aligned");
    let contact = ordinary.best.alignment.quality.contact();
    assert!(ordinary.verdict() == Verdict::Good && ordinary.consistent && contact < ThinWallConfig::default().settled_contact, "premise: {:?} consistent {} contact {contact:.2}", ordinary.verdict(), ordinary.consistent);
    assert!(scancraft_align::thin_wall::sheet_likeness(&moving.points) > ThinWallConfig::default().sheet_likeness_max, "premise: a solid part");
    let start = std::time::Instant::now();
    let r = align_robust(&moving, &reference, &RobustConfig::default()).expect("aligned");
    eprintln!("partial overlap {contact:.2}: {:.1} s, wall search ran: {}", start.elapsed().as_secs_f32(), r.wall_search.is_some());
    assert!(r.wall_search.is_none(), "the wall search ran for an ordinary partial overlap");
    assert!(r.best.through_wall.is_none());
    assert_eq!(r.transform(), ordinary.transform());
}

/// ...while the same low coverage on two sheets (a thin part has two faces) does look: the sheet
/// of the tests above (Good and consistent over 0.4 of the pass at 6 mm) is placed through its wall.
#[test]
fn a_good_partial_overlap_of_two_sheets_still_runs_the_wall_search() {
    let (top, bottom, _) = thin_sheet_passes(SheetKind::VFold, 6.0, 0.06, 4.0, 11);
    let ordinary = align_ordinary(&bottom, &top, &RobustConfig::default()).expect("aligned");
    assert!(ordinary.verdict() == Verdict::Good && ordinary.best.alignment.quality.contact() < 0.6, "premise: a Good ordinary result over little of the pass, {:?}", ordinary.best.alignment.quality);
    let r = align_robust(&bottom, &top, &RobustConfig::default()).expect("aligned");
    assert!(r.wall_search.is_some(), "no wall search for two sheets");
    assert!(r.best.through_wall.is_some());
}

/// Align All on two scans of the top of a sheet and two of the bottom: the same-face pairs are
/// settled (the ordinary search places them), the cross pairs are the only ones the wall search can
/// help, and one batch of them is enough. Unrelated pairs and the other cross pairs of a bigger
/// project are not searched, and the ordinary results are not computed twice.
#[test]
fn align_all_runs_the_wall_search_for_one_batch_of_cross_pairs() {
    use scancraft_align::{align_all, GraphConfig};
    let (top_a, bottom_a, _) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 11);
    let (top_b, bottom_b, _) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 13);
    let passes = vec![top_a, top_b, bottom_a, bottom_b];
    let config = GraphConfig::default();
    let result = align_all(&passes, 0, &config);
    let searched: Vec<(usize, usize)> = result.edges.iter().filter(|e| e.wall_search).map(|e| (e.from, e.to)).collect();
    eprintln!("searched {searched:?}; connected {}", result.connected());
    assert!(!searched.is_empty() && searched.len() <= config.wall_batch, "{searched:?}");
    assert!(searched.iter().all(|&(a, b)| (a < 2) != (b < 2)), "only pairs between the faces: {searched:?}");
    assert!(result.connected(), "unconnected {:?}", result.unconnected);
    // Bounded: one pair at a time, one pair at most.
    let one = GraphConfig { max_wall_pairs: 1, wall_batch: 1, ..GraphConfig::default() };
    let edges = scancraft_align::graph::measure_edges(&passes, &one);
    assert_eq!(edges.iter().filter(|e| e.wall_search).count(), 1);
}
