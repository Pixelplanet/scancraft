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
use scancraft_align::{align_robust, PassCloud, RobustConfig, ThinWallConfig, Verdict};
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

/// Only refined placements are offered: with a single refinement the result list holds nothing
/// beyond the family of the one that was refined.
#[test]
fn only_refined_wall_placements_are_offered() {
    let (top, bottom, _) = thin_sheet_passes(SheetKind::VFold, 3.7, 0.06, 4.0, 11);
    let config = RobustConfig { thin_wall: Some(ThinWallConfig { polish: 1, ..ThinWallConfig::default() }), ..RobustConfig::default() };
    let r = align_robust(&bottom, &top, &config).expect("aligned");
    let probe: Vec<Vec3> = scancraft_align::probe(&bottom.points, 1000);
    let best = r.best.alignment.transform;
    for c in r.candidates.iter().chain(&r.alternatives).filter(|c| c.through_wall.is_some()) {
        let a = scancraft_align::Agreement::between(&best, &c.alignment.transform, &probe);
        assert!(a.within(6.0, 10.0), "an unrefined wall placement {a:?} away is offered");
    }
}

/// The thicknesses that "support" a placement are counted at the pose it ended at, after the
/// refinement and the slide, not at the coarse pose it started from.
#[test]
fn the_supporters_are_counted_at_the_final_pose() {
    let (top, bottom, _) = thin_sheet_passes(SheetKind::Dome, 3.7, 0.06, 4.0, 12);
    let config = RobustConfig::default();
    let r = align_robust(&bottom, &top, &config).expect("aligned");
    let search = r.wall_search.as_ref().expect("the wall search ran");
    let tw = r.best.through_wall.expect("through the wall");
    let probe: Vec<Vec3> = scancraft_align::probe(&bottom.points, 1000);
    let recount = scancraft_align::thin_wall::supporters(&r.best.alignment.transform, &search.poses, &probe, &ThinWallConfig::default());
    assert_eq!(tw.supporting, recount);
}
