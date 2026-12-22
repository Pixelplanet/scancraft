//! The refinement of a finished marker pass (`scancraft_markers::global::pass_refine`) end to
//! end: rendered frames, the real pipeline and tracker, and the truth of the simulator. The full
//! table of scenes is in `examples/marker_pass_refine_sim.rs`.

#[path = "support/marker_pass_sim.rs"]
mod sim;

use scancraft_markers::global::pass_refine::{refine_pass, AppliedReport, PassRefineConfig, PassRefineOutcome, PassRefinement, PoseCorrections, UnchangedReason};
use scancraft_slam::{Keyframe, Tracker};
use sim::*;

/// The refinement of a pass that must succeed, and its stored frames at their new poses.
fn refined(pass: &SimPass) -> (PassRefinement, Vec<Keyframe>, AppliedReport) {
    let refined = match refine_pass(&pass.map, &pass.observations, &PassRefineConfig::default()) {
        PassRefineOutcome::Refined(r) => *r,
        PassRefineOutcome::Unchanged { reason, report } => panic!("refused: {reason} {report:?}"),
    };
    let corrections = PoseCorrections::new(&refined, |i| pass.times.get(&i).map(|t| *t as f64));
    assert_eq!(corrections.untimed, 0);
    let (frames, applied) = corrections.apply(pass.tracker.keyframes(), &pass.stored, &pass.stored_times()).expect("a time for every stored frame");
    assert_eq!(applied.borrowed + applied.between + applied.jumps + applied.ends, pass.stored.len(), "every stored frame is corrected and counted: {applied:?}");
    (refined, frames, applied)
}

/// Pose error after one best fit, before and after.
fn pose_errors(pass: &SimPass, frames: &[Keyframe]) -> (PoseError, PoseError) {
    let of = |poses: &[scancraft_core::Transform]| pose_error(poses, &pass.truth, &best_fit(poses, &pass.truth));
    let new: Vec<_> = frames.iter().map(|k| k.pose).collect();
    let (before, after) = (of(&pass.poses()), of(&new));
    println!("pose error RMS {:.3} deg {:.3} mm -> {:.3} deg {:.3} mm, worst {:.2} mm -> {:.2} mm", before.deg.rms, before.mm.rms, after.deg.rms, after.mm.rms, before.mm.worst, after.mm.worst);
    (before, after)
}

fn surface(scene: &SimScene, frames: &[SimFrame], pass: &SimPass, new: Vec<Keyframe>) -> (SurfaceError, SurfaceError) {
    let mut reference = Reference::new(scene, frames);
    reference.keep_reached(&placed(&rebuilt(pass, &pass.truth).fused_points(), &Rigid::IDENTITY));
    let judge = |tracker: &Tracker| {
        let poses: Vec<_> = tracker.keyframes().iter().map(|k| k.pose).collect();
        reference.judge(&placed(&tracker.fused_points(), &best_fit(&poses, &pass.truth)))
    };
    let (before, after) = (judge(&pass.tracker), judge(&Tracker::from_keyframes(pass.tracker.config.clone(), new)));
    println!("surface: before {before:?}\n         after  {after:?}");
    (before, after)
}

fn surface_holds(before: &SurfaceError, after: &SurfaceError) {
    assert!(after.median <= before.median + 0.02 && after.p95 <= before.p95 + 0.02, "{before:?} -> {after:?}");
    assert!(after.coverage >= before.coverage - 0.01, "surface lost: {before:?} -> {after:?}");
}

/// A quick circle by hand drifts: one sticker of the map ends up 1.5 mm off.
#[test]
fn a_circle_by_hand_gets_its_map_straightened() {
    let scene = SimScene::handheld(0.02, 330);
    let pass = run_pass(&scene, &render(&scene), 1);
    let (refined, frames, _) = refined(&pass);
    let (before, after) = pose_errors(&pass, &frames);
    let map = |m| map_error(m, &best_fit(&pass.poses(), &pass.truth), 10);
    let (was, now) = (map(&pass.map), map(&refined.map));
    println!("map: {was:?} -> {now:?}");
    assert_eq!(now.doubles, 0);
    assert!(now.rms <= 0.15 && now.worst <= 0.5, "{was:?} -> {now:?}");
    assert!(after.mm.rms < 0.7 * before.mm.rms && after.deg.rms < 0.7 * before.deg.rms);
}

/// Stickers on the static table are no part of the object and stay out of the result.
#[test]
fn a_turntable_pass_gets_better_poses_and_keeps_its_surface() {
    let scene = SimScene::turntable(false, 13, 2.0, 110, false);
    let frames = render(&scene);
    let pass = run_pass(&scene, &frames, 1);
    let live = pass.tracker.fused_points();
    assert!(same_cloud(&live, &rebuilt(&pass, &pass.poses()).fused_points()), "unchanged frames must give the live cloud");
    let (refined, new, _) = refined(&pass);
    let map = map_error(&refined.map, &best_fit(&pass.poses(), &pass.truth), 10);
    assert_eq!(map.table, 0, "{map:?}");
    assert!(refined.map.markers.iter().all(|m| pass.map.get(m.id).is_some()));
    let (before, after) = pose_errors(&pass, &new);
    assert!(after.mm.rms < 0.7 * before.mm.rms && after.mm.worst < 0.7 * before.mm.worst);
    let (before, after) = surface(&scene, &frames, &pass, new);
    surface_holds(&before, &after);
}

/// Over USB the depth is taken 16 ms after the infrared pair whose stickers place it.
#[test]
fn a_usb_pass_is_corrected_at_the_time_of_its_depth() {
    let scene = SimScene::turntable(true, 13, 0.14, 100, true);
    let pass = run_pass(&scene, &render(&scene), 1);
    assert_eq!(pass.depth_offset_ms, 16.0);
    let (_, new, applied) = refined(&pass);
    println!("{applied:?}");
    // `truth` is the pose at depth time.
    let (before, after) = pose_errors(&pass, &new);
    assert!(after.mm.rms < 0.7 * before.mm.rms && after.deg.rms < 0.7 * before.deg.rms);
}

/// After two frames only three stickers are left in view: too few for the tracker to place frames
/// by, so hardly any sightings are on record.
#[test]
fn a_pass_with_three_stickers_stays_as_it_is() {
    let mut scene = SimScene::handheld(0.004, 40);
    scene.max_stickers = 3;
    let pass = run_pass(&scene, &render(&scene), 1);
    let (live, poses) = (pass.tracker.fused_points(), pass.poses());
    assert!(!live.is_empty() && pass.map.len() >= 3 && !pass.observations.is_empty(), "{} stickers, {} stored", pass.map.len(), pass.stored.len());
    match refine_pass(&pass.map, &pass.observations, &PassRefineConfig::default()) {
        PassRefineOutcome::Unchanged { reason, .. } => {
            println!("{} stickers in the map, {} frames recorded, {} stored: {reason}", pass.map.len(), pass.observations.len(), pass.stored.len());
            assert!(matches!(reason, UnchangedReason::TooFewStickers { found, needed: 4 } if found <= 3), "{reason:?}");
        }
        PassRefineOutcome::Refined(r) => panic!("refined with three stickers: {:?}", r.report),
    }
    assert_eq!(pass.poses(), poses);
    assert!(same_cloud(&live, &pass.tracker.fused_points()));
}

/// Laser lines: every frame stored, thin geometry, placed by the stickers alone.
#[test]
fn a_laser_pass_gets_better_poses_and_keeps_its_surface() {
    let scene = SimScene::turntable(false, 26, 2.0, 110, false).with_laser();
    let frames = render(&scene);
    let pass = run_pass(&scene, &frames, 1);
    let (_, new, _) = refined(&pass);
    let (before, after) = pose_errors(&pass, &new);
    assert!(after.mm.rms < 0.7 * before.mm.rms && after.mm.worst < 0.7 * before.mm.worst);
    let (before, after) = surface(&scene, &frames, &pass, new);
    surface_holds(&before, &after);
}
