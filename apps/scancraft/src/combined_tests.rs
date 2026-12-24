//! What Track Again and Recover do to the rules for saving, results and the undo history, to the
//! placement of a pass, and to a scanner that starts, stops or is let go: features that were built
//! apart. A child of `track_again_tests`, whose helpers these tests use.

use super::*;
use crate::app::results::{MadeFrom, MeshSource};
use scancraft_core::Point3D;

fn small(dir: &std::path::Path) -> ScanCraftApp {
    recording_app_motion(dir, MockMotion { period_ms: 60, ..Default::default() })
}

fn features() -> ScanConfig {
    plain(TrackingMode::Feature, TurntableMode::HandheldFreeform)
}

fn open(app: &mut ScanCraftApp, folder: &std::path::Path) {
    app.open_project(folder.to_path_buf());
    wait_for_jobs(app, JOB);
    assert!(!app.passes.is_empty(), "{}", app.status);
}

/// The project file's list of deleted passes.
fn deleted_on_disk(folder: &std::path::Path) -> Vec<u32> {
    let file = scancraft_io::project::locate(folder).unwrap().file;
    scancraft_io::project::read_project_file(&file).unwrap().deleted_passes()
}

/// Taking Recover back is not deleting the scan: its recording is one that was never saved again,
/// also after a save and in the next session. Deleting the recovered pass is.
#[test]
fn a_recover_taken_back_leaves_the_recording_never_saved_and_a_deleted_pass_is_deleted() {
    let dir = temp_dir("combined-recover");
    let folder = dir.join("Bracket");
    let mut app = small(&dir);
    let first = capture_pass(&mut app, features(), 8);
    recorded(&app, first);
    saved(&mut app, &folder);
    let second = capture_pass(&mut app, features(), 12);
    recorded(&app, second);
    release(&mut app);
    app.disconnect();
    drop(app);
    let raw = folder.join(scancraft_io::project::raw_path(second));
    let size = file_len(&raw);
    assert!(size > 0);

    let mut app = next_app(&dir);
    open(&mut app, &folder);
    app.recover_unsaved_passes();
    wait_for_jobs(&mut app, JOB);
    assert_eq!(app.passes.len(), 2, "{}", app.status);
    app.undo();
    assert_eq!(app.unsaved_pass_folders(), [second], "the scan counts as deleted after an Undo of Recover");
    saved(&mut app, &folder);
    assert!(deleted_on_disk(&folder).is_empty(), "{:?}", deleted_on_disk(&folder));
    release(&mut app);
    drop(app);

    // The next session offers it again. Recovered and then deleted, it is deleted.
    let mut app = next_app(&dir);
    open(&mut app, &folder);
    assert!(app.toast_action.is_some_and(|a| a.label() == "Recover"), "{}", app.status);
    app.recover_unsaved_passes();
    wait_for_jobs(&mut app, JOB);
    app.delete_pass(second);
    let gone = |app: &ScanCraftApp| app.unsaved_pass_folders().is_empty() && app.deleted_passes() == [second];
    let never_saved = |app: &ScanCraftApp| app.unsaved_pass_folders() == [second] && app.deleted_passes().is_empty();
    assert!(gone(&app));
    // Step by step and in one jump, back and forth.
    app.undo();
    app.undo();
    assert!(never_saved(&app));
    app.redo();
    app.redo();
    assert!(gone(&app));
    let done = app.history.done_count();
    app.jump_to_step(done - 2);
    assert!(never_saved(&app));
    app.jump_to_step(done);
    assert!(gone(&app));
    saved(&mut app, &folder);
    assert_eq!((deleted_on_disk(&folder), file_len(&raw)), (vec![second], size));
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Track Again makes everything a pass consists of anew, so it does not run while a part of the pass
/// could not be read: the reason says so, and not that there is no recording.
#[test]
fn a_pass_that_could_not_be_read_whole_is_not_tracked_again() {
    use scancraft_io::project as files;
    let dir = temp_dir("combined-unread");
    let folder = dir.join("Bracket");
    let mut app = small(&dir);
    let id = capture_pass(&mut app, ScanConfig { color_texture: true, ..plain(TrackingMode::Marker, TurntableMode::HandheldFreeform) }, 15);
    recorded(&app, id);
    assert!(!app.passes[0].markers.is_empty() && !app.passes[0].rgb_keyframes.is_empty());
    saved(&mut app, &folder);
    release(&mut app);
    app.disconnect();
    drop(app);
    for rel in [format!("{}/capture.json", files::pass_dir(id)), files::markers_path(id), files::rgb_manifest_path(id), files::views_path(id)] {
        let file = folder.join(&rel);
        let whole = std::fs::read(&file).unwrap_or_else(|e| panic!("{rel}: {e}"));
        std::fs::write(&file, b"cut").unwrap();
        let mut app = next_app(&dir);
        open(&mut app, &folder);
        assert!(app.status.contains("Could not read"), "{rel}: {}", app.status);
        let why = app.track_again_refusal(id).unwrap_or_else(|| panic!("{rel}: Track Again runs without it"));
        assert!(why.contains("could not be read") && why.contains("open the project again"), "{rel}: {why}");
        app.open_track_again(id);
        assert!(app.track_again.is_none());
        release(&mut app);
        std::fs::write(&file, whole).unwrap();
    }
    let mut app = next_app(&dir);
    open(&mut app, &folder);
    assert_eq!(app.track_again_refusal(id), None);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Replace deletes what was made from this pass, as its card says, and nothing else. A merged model
/// or a mesh that could not be read follows the same rule.
#[test]
fn a_replaced_pass_takes_only_the_results_made_from_it() {
    let dir = temp_dir("combined-results");
    let mut app = small(&dir);
    let id = capture_pass(&mut app, features(), 12);
    recorded(&app, id);
    let points = app.passes[0].layer.cloud.points.clone();
    add_fixed_pass(&mut app, 7, points.clone(), Transform::default());
    let results_of = |app: &mut ScanCraftApp, merged: u32, mesh: u32| {
        let g = app.generation();
        app.merged = Some(crate::model::MergedLayer::new(PointCloud::from_points(points.clone()), g, vec![merged], "1 pass".into()));
        let empty = scancraft_core::Mesh::default();
        let analysis = scancraft_mesh::Mesher::analyze(&empty);
        app.mesh = Some(MeshLayer { source: Some(MeshSource { from: MadeFrom::ShownPasses, passes: vec![mesh] }), ..MeshLayer::new(empty, analysis, g) });
    };
    for (merged, mesh, stay) in [(7, 7, (true, true)), (id, 7, (false, true)), (7, id, (true, false))] {
        results_of(&mut app, merged, mesh);
        track(&mut app, id);
        app.replace_with_tracked();
        assert!(app.passes[0].meta.tracked_again.is_some(), "{}", app.status);
        assert_eq!((app.merged.is_some(), app.mesh.is_some()), stay, "made from {merged} and {mesh}");
        app.undo();
        assert!(app.merged.is_some() && app.mesh.is_some(), "Undo brings them back");
    }
    let unread = |kind: &str, passes| scancraft_io::project::OutputRecord { kind: kind.into(), file: format!("outputs/{kind}.ply"), points: 1, passes };
    (app.merged, app.mesh) = (None, None);
    app.project.unread.outputs = vec![unread("merged", vec![7]), unread("mesh", vec![id])];
    app.project.unread.mesh_source = Some(MeshSource { from: MadeFrom::ShownPasses, passes: vec![id] });
    track(&mut app, id);
    app.replace_with_tracked();
    let kinds = |app: &ScanCraftApp| app.project.unread.outputs.iter().map(|o| o.kind.clone()).collect::<Vec<_>>();
    assert_eq!(kinds(&app), ["merged"]);
    app.undo();
    assert_eq!(kinds(&app), ["merged", "mesh"]);
    let _ = std::fs::remove_dir_all(&dir);
}

/// What the user decided about a pass: where it lies and how sure that is, its part in Merge, the
/// object, the table cut.
fn decided(app: &ScanCraftApp, id: u32) -> String {
    let p = app.passes.iter().find(|p| p.id == id).unwrap();
    let cut = p.meta.table_cut.as_ref().map(|t| (t.margin_mm, (t.plane.normal.dot(t.plane.point) * 1000.0).round()));
    format!("{:?} {:?} {} {} | {} {cut:?} {:?}", p.meta.transform, p.meta.alignment, p.meta.included, p.meta.weight, p.meta.object_set, p.edit.as_ref().map(|e| e.points.len()))
}

/// The part of [`decided`] Track Again keeps.
fn placed_as(state: &str) -> &str {
    state.split(" | ").next().unwrap()
}

/// A pass placed by hand, with the doubts that come with that, its object set and its table cut:
/// all of it through save and reopen, Track Again, Undo, and again save and reopen.
#[test]
fn a_hand_placed_cleaned_pass_keeps_its_place_and_doubt_through_track_again_undo_and_saves() {
    let dir = temp_dir("combined-by-hand");
    let folder = dir.join("Bracket");
    let mut app = small(&dir);
    let id = capture_pass(&mut app, features(), 15);
    recorded(&app, id);
    let points = app.passes[0].layer.cloud.points.clone();
    add_fixed_pass(&mut app, 7, points, Transform::default());
    app.passes[1].meta.alignment = AlignState::Reference;
    let faces = scancraft_align::FaceDoubt::Differ(1.25);
    let quality = scancraft_align::Quality { rmse_mm: 0.21, overlap: 0.4, faces: Some(faces), ..scancraft_align::Quality::NONE };
    let doubt = project::PlacementDoubt { ratio: None, alternative: false, weak_wall: false, by_hand: true };
    let own = app.passes[0].tracker.lock().unwrap().fused_points();
    let place = motion(35.0, [12.0, -8.0, 30.0]);
    let plane = scancraft_fusion::SupportPlane { point: Vec3::new(0.0, 0.0, 300.0), normal: Vec3::new(0.1, 0.2, -1.0).normalize() };
    let g = app.generation();
    let p = &mut app.passes[0];
    p.meta.transform = place;
    p.meta.alignment = AlignState::Aligned { method: project::AlignMethod::ByHand, quality: Some(quality), doubt: Some(doubt), check: None, wall: None };
    (p.meta.included, p.meta.weight) = (false, 2.5);
    let kept: Vec<_> = own.iter().step_by(2).copied().collect();
    p.layer = CloudLayer::from_capture(kept.clone(), &p.rgb_keyframes, place, g);
    p.edit = Some(Arc::new(PointCloud::from_points(kept)));
    p.meta.object_set = true;
    p.meta.table_cut = Some(scancraft_fusion::KnownTable { plane, margin_mm: 0.5, centre: Vec3::new(1.0, 2.0, 300.0) });
    let before = decided(&app, id);
    saved(&mut app, &folder);
    release(&mut app);
    app.disconnect();
    drop(app);

    let mut app = next_app(&dir);
    open(&mut app, &folder);
    assert_eq!(decided(&app, id), before, "saved and reopened");
    track(&mut app, id);
    assert_eq!(decided(&app, id), before, "a waiting result");
    app.replace_with_tracked();
    let after = decided(&app, id);
    assert_eq!(placed_as(&after), placed_as(&before), "placed as before, with the same doubt");
    let p = &app.passes[0];
    assert!(!p.meta.object_set && p.meta.table_cut.is_none() && p.edit.is_none(), "{after}");
    saved(&mut app, &folder);
    app.undo();
    assert_eq!(decided(&app, id), before, "Undo");
    app.redo();
    assert_eq!(decided(&app, id), after, "Redo");
    release(&mut app);
    drop(app);
    let mut app = next_app(&dir);
    open(&mut app, &folder);
    assert_eq!(decided(&app, id), after, "replaced, saved and reopened");

    // The same way back: taken back after a save, and saved again.
    track(&mut app, id);
    app.replace_with_tracked();
    saved(&mut app, &folder);
    app.undo();
    saved(&mut app, &folder);
    release(&mut app);
    drop(app);
    let mut app = next_app(&dir);
    open(&mut app, &folder);
    assert_eq!(decided(&app, id), after);
    // Kept both: the new pass lies where the old one does, with the doubt, and is left out of Merge.
    track(&mut app, id);
    app.keep_both_tracked();
    assert_eq!(decided(&app, id), after);
    let new = app.passes[1].id;
    assert!(new != id && app.passes[1].meta.alignment == app.passes[0].meta.alignment);
    saved(&mut app, &folder);
    let both = (decided(&app, id), decided(&app, new));
    release(&mut app);
    drop(app);
    let mut app = next_app(&dir);
    open(&mut app, &folder);
    assert_eq!((decided(&app, id), decided(&app, new)), both, "both saved and reopened");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The frames each pass keeps and how it was tracked.
fn frames_kept(app: &ScanCraftApp) -> Vec<(u32, usize, Vec<u64>, bool)> {
    app.passes
        .iter()
        .map(|p| {
            let t = p.tracker.lock().unwrap();
            let kept = t.keyframes().iter().filter(|k| !k.discarded).map(|k| k.id).collect();
            (p.id, p.layer.len(), kept, p.meta.tracked_again.is_some())
        })
        .collect()
}

/// Settings a later version wrote stay in the project file as they are, but not in the place of
/// what Track Again tracked the pass with: opened again, the pass would be read as another one.
#[test]
fn a_replaced_pass_is_saved_with_the_settings_of_its_run() {
    let dir = temp_dir("combined-kept-config");
    let folder = dir.join("Bracket");
    let mut app = small(&dir);
    let id = capture_pass(&mut app, features(), 12);
    recorded(&app, id);
    app.passes[0].meta.kept_config = vec![("accuracy".into(), "later_detail".into()), ("later_setting".into(), 7.into())];
    saved(&mut app, &folder);
    assert_eq!(field(&folder, 0, "scan_config")["accuracy"], "later_detail");
    app.open_track_again(id);
    app.track_again.as_mut().unwrap().options.accuracy = scancraft_driver::AccuracyPreset::FastPreview;
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    app.replace_with_tracked();
    saved(&mut app, &folder);
    let config = field(&folder, 0, "scan_config");
    let detail: Option<scancraft_driver::AccuracyPreset> = serde_json::from_value(config["accuracy"].clone()).ok();
    assert_eq!((detail, config["later_setting"].as_u64()), (Some(scancraft_driver::AccuracyPreset::FastPreview), Some(7)), "{config}");
    app.undo();
    saved(&mut app, &folder);
    assert_eq!(field(&folder, 0, "scan_config")["accuracy"], "later_detail", "Undo");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Captures and Track Again as steps of one history: scanned, continued, replaced, continued again.
/// Every state comes back with its own frames, step by step and in one jump.
#[test]
fn a_history_of_captures_and_track_again_brings_every_state_back() {
    let dir = temp_dir("combined-history");
    let folder = dir.join("Bracket");
    let mut app = small(&dir);
    let id = capture_pass(&mut app, features(), 10);
    recorded(&app, id);
    let mut states = vec![(app.history.done_count(), frames_kept(&app))];
    let mut note = |app: &ScanCraftApp| states.push((app.history.done_count(), frames_kept(app)));
    continue_pass(&mut app, id, 8);
    recorded(&app, id);
    note(&app);
    track(&mut app, id);
    app.replace_with_tracked();
    note(&app);
    continue_pass(&mut app, id, 8);
    recorded(&app, id);
    note(&app);
    let steps: Vec<usize> = states.iter().map(|s| s.0).collect();
    assert!(steps.windows(2).all(|w| w[1] == w[0] + 1), "one step each: {steps:?}");
    let same = |app: &ScanCraftApp, i: usize, how: &str| {
        let (now, then) = (frames_kept(app), &states[i].1);
        assert_eq!(now.len(), then.len());
        for (a, b) in now.iter().zip(then) {
            assert_eq!((a.0, &a.2, a.3), (b.0, &b.2, b.3), "{how}: state {i}");
            assert!(a.1.abs_diff(b.1) * 200 <= b.1, "{how}: state {i} has {} points, had {}", a.1, b.1);
        }
    };
    for i in (0..3).rev() {
        app.undo();
        wait_for_jobs(&mut app, JOB);
        same(&app, i, "Undo");
    }
    for i in 1..4 {
        app.redo();
        wait_for_jobs(&mut app, JOB);
        same(&app, i, "Redo");
    }
    for i in [0, 3, 1, 2] {
        app.jump_to_step(steps[i]);
        wait_for_jobs(&mut app, JOB);
        same(&app, i, "jump");
    }
    // The replaced state, saved without the frames that came after it.
    let kept = frames_kept(&app);
    saved(&mut app, &folder);
    release(&mut app);
    app.disconnect();
    drop(app);
    let mut app = next_app(&dir);
    open(&mut app, &folder);
    assert_eq!(frames_kept(&app)[0].2, kept[0].2);
    assert!(app.passes[0].meta.tracked_again.is_some());
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A save that cannot replace a file leaves the old result in the project, with a new one waiting in
/// the app; once the file is free it saves the new one.
#[cfg(windows)]
#[test]
fn a_failed_save_after_replace_leaves_the_old_result_on_disk() {
    use std::os::windows::fs::OpenOptionsExt;
    let dir = temp_dir("combined-failed-save");
    let folder = dir.join("Bracket");
    let mut app = small(&dir);
    let id = capture_pass(&mut app, features(), 12);
    recorded(&app, id);
    saved(&mut app, &folder);
    let keyframes = folder.join(scancraft_io::project::keyframes_path(id));
    let (old, raw) = (std::fs::read(&keyframes).unwrap(), file_len(&folder.join(scancraft_io::project::raw_path(id))));
    app.open_track_again(id);
    app.track_again.as_mut().unwrap().options.accuracy = scancraft_driver::AccuracyPreset::FastPreview;
    app.run_track_again();
    wait_for_jobs(&mut app, JOB);
    // A result that waits is not in the project, and saving meanwhile does not take it away.
    saved(&mut app, &folder);
    assert!(app.track_again_waits() && field(&folder, 0, "tracked_again").is_null());
    app.replace_with_tracked();
    let new = decided(&app, id);
    let held = std::fs::OpenOptions::new().read(true).share_mode(1).open(&keyframes).unwrap();
    app.save_project(folder.clone());
    wait_for_jobs(&mut app, JOB);
    assert!(app.dirty() && app.passes[0].meta.tracked_again.is_some(), "{}", app.status);
    drop(held);
    assert!(std::fs::read(&keyframes).unwrap() == old && field(&folder, 0, "tracked_again").is_null(), "half of the new result was saved");
    saved(&mut app, &folder);
    assert!(std::fs::read(&keyframes).unwrap() != old && !field(&folder, 0, "tracked_again").is_null());
    assert_eq!(file_len(&folder.join(scancraft_io::project::raw_path(id))), raw);
    release(&mut app);
    app.disconnect();
    drop(app);
    let mut app = next_app(&dir);
    open(&mut app, &folder);
    assert_eq!(decided(&app, id), new);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Not while the scanner starts, runs or stops a capture, and no capture while a run reads the
/// recordings: each says why with its own words. Quitting calls the run off and lets the scanner go.
#[test]
fn track_again_and_the_scanners_start_and_stop_keep_out_of_each_others_way() {
    let dir = temp_dir("combined-scanner");
    let mut app = small(&dir);
    let id = capture_pass(&mut app, features(), 15);
    recorded(&app, id);
    assert_eq!(app.track_again_refusal(id), None);
    app.scan_config.tracking = TrackingMode::Feature;
    let refused = |app: &mut ScanCraftApp, when: &str| {
        assert!(app.track_again_refusal(id).is_some_and(|w| w.contains("capture")), "{when}: {:?}", app.track_again_refusal(id));
        app.open_track_again(id);
        assert!(app.track_again.is_none(), "{when}");
    };
    app.start_scan();
    assert_eq!(app.capture, Capture::Starting, "{}", app.status);
    refused(&mut app, "starting");
    // Called off while it starts.
    app.stop_scan();
    assert_eq!(app.capture, Capture::Stopping);
    refused(&mut app, "stopping a start");
    pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
    assert_eq!(app.passes.len(), 1, "nothing was captured");
    assert_eq!(app.track_again_refusal(id), None);

    app.open_track_again(id);
    app.run_track_again();
    let run = app.track_again_run().unwrap();
    let why = app.start_blocked().unwrap();
    assert!(why.contains("Track Again is running"), "{why}");
    let why = app.start_blocked_for_new_pass(id).unwrap();
    assert!(why.contains("Track Again is running"), "{why}");
    app.setup_seen = true;
    app.start_scan();
    assert!(app.capture == Capture::Idle && app.status.contains("Track Again is running"), "{}", app.status);
    app.start_preview();
    pump(&mut app, Duration::from_secs(60), "the preview", &|a| a.previewing);
    let quit = app.begin_shutdown(Arc::default()).expect("the scanner has to be stopped");
    assert!(run.cancelled());
    let rt = Arc::clone(&app.rt);
    rt.block_on(async { tokio::time::timeout(Duration::from_secs(60), quit).await }).expect("the quit ends").unwrap();
    assert!(!app.stops.running() && !app.stops.unconfirmed() && app.connection.is_none());
    wait_for_jobs(&mut app, JOB);
    assert!(app.track_again_run().is_none() && !app.track_again_waits());
    let _ = std::fs::remove_dir_all(&dir);
}

/// Quitting while recordings a crash left are being recovered: the app goes on working while its
/// window says that the scanner is being stopped. Neither the recording already made into a pass nor
/// the one being read is deleted; both are offered again.
#[test]
fn quitting_during_a_recovery_deletes_no_recording() {
    let dir = temp_dir("combined-quit-recovery");
    let mut app = small(&dir);
    let id = capture_pass(&mut app, features(), 15);
    recorded(&app, id);
    let staging = app.project.staging.clone().unwrap();
    let captures = dir.join("work/captures");
    let old = captures.join(format!("{}-1", dead_pid()));
    assert!((0..20).any(|_| copy_tree(&staging, &old)));
    assert!(copy_tree(&old.join("pass-1"), &old.join("pass-2")));
    release(&mut app);
    app.disconnect();
    app.close_active_tab();
    drop(app);
    let recordings = || {
        let mut sizes: Vec<u64> = std::fs::read_dir(&captures).unwrap().flatten().flat_map(|d| raw_files_in(&d.path())).map(|f| f.1).collect();
        sizes.sort_unstable();
        sizes
    };
    let all = recordings();
    assert_eq!(all.len(), 2, "{all:?}");

    let mut app = next_app(&dir);
    simulator(&mut app, MockMotion::default());
    app.check_leftovers();
    app.recover_orphan_captures();
    pump(&mut app, JOB, "the first recovered pass", &|a| a.passes.len() == 1);
    assert!(app.track_again_run().is_some(), "the second one is being read: {}", app.status);
    let quit = app.begin_shutdown(Arc::default()).expect("the scanner has to be stopped");
    wait_for_jobs(&mut app, JOB);
    let rt = Arc::clone(&app.rt);
    let _ = rt.block_on(async { tokio::time::timeout(Duration::from_secs(60), quit).await }).expect("the quit ends");
    app.shutdown();
    drop(app);
    assert_eq!(recordings(), all, "quitting deleted a recording that is nowhere else");
    let _ = std::fs::remove_dir_all(&dir);
}

/// The laser lines are measured over a fixed range: the card shows it, as the Camera View does,
/// instead of a window that changes nothing.
#[test]
fn the_card_shows_the_fixed_range_of_the_laser_modes() {
    let mut app = app();
    add_pass(&mut app, 1, AlignState::Reference);
    app.fake_track_again_run();
    app.track_again.as_mut().unwrap().run = None;
    assert!(!card_texts(&mut app).contains("fixed range"));
    app.passes[0].meta.scan_config.light = LightSource::CrossLines;
    for (tracking, fixed) in [(TrackingMode::Marker, true), (TrackingMode::Color, false)] {
        app.track_again.as_mut().unwrap().options.tracking = tracking;
        let card = card_texts(&mut app);
        assert_eq!(card.contains("fixed range of 150–450 mm"), fixed, "{tracking:?}: {card}");
    }
}

/// The automatic object and what is said about it belong to the points of a pass: found again when it
/// was tracked again, back with Undo, the same after save and reopen. Labels an older version saved
/// are no part of the pass that could not be read: they are found again without a word.
#[test]
fn the_automatic_object_follows_a_pass_through_track_again_undo_and_saves() {
    fn choice(app: &mut ScanCraftApp) -> (usize, usize, Option<scancraft_fusion::Unsure>, Option<(String, bool)>) {
        app.stage = Stage::Clean;
        assert!(app.wait_for_proposal(Duration::from_secs(120)), "{}", app.status);
        let m = crate::isolation::cached_matching(&app.passes[0].mask).expect("an isolation of these points");
        assert_eq!(m.object.len(), own_points(app, app.passes[0].id).len());
        (m.kept, m.object.len(), m.unsure, app.auto_isolation_pill())
    }
    let turntable = MockMotion { turntable_step_rad: 3.0f32.to_radians(), period_ms: 60, ..Default::default() };
    for (name, motion, mode) in [("Handheld", MockMotion { period_ms: 60, ..Default::default() }, TurntableMode::HandheldFreeform), ("Turntable", turntable, TurntableMode::TurntableContinuous)] {
        let dir = temp_dir("combined-isolation");
        let folder = dir.join("Bracket");
        let mut app = recording_app_motion(&dir, motion);
        let id = capture_pass(&mut app, plain(TrackingMode::Feature, mode), 25);
        recorded(&app, id);
        let before = choice(&mut app);
        println!("{name}: {before:?}");
        saved(&mut app, &folder);
        track(&mut app, id);
        assert_eq!(choice(&mut app), before, "{name}: while a result waits");
        app.replace_with_tracked();
        let after = choice(&mut app);
        println!("{name}, tracked again: {after:?}");
        assert_eq!((after.2, after.3.as_ref().map(|p| p.1)), (before.2, before.3.as_ref().map(|p| p.1)), "{name}: {after:?}");
        app.undo();
        assert_eq!(choice(&mut app), before, "{name}: Undo");
        app.redo();
        assert_eq!(choice(&mut app), after, "{name}: Redo");
        saved(&mut app, &folder);
        release(&mut app);
        app.disconnect();
        drop(app);
        let labels = folder.join(scancraft_io::project::object_labels_path(id));
        for older in [false, true] {
            if older {
                let mut file = std::fs::read(&labels).unwrap();
                file[4..8].copy_from_slice(&5u32.to_le_bytes());
                std::fs::write(&labels, file).unwrap();
            }
            let mut app = next_app(&dir);
            open(&mut app, &folder);
            assert!(!app.status.contains("ould not") && app.passes[0].meta.unread.is_empty(), "{name}: {}", app.status);
            assert_eq!(app.track_again_refusal(id), None);
            assert_eq!(choice(&mut app), after, "{name}: reopened, labels of an older version: {older}");
            release(&mut app);
        }
        let _ = std::fs::remove_dir_all(&dir);
    }
}

/// Points about `pitch` apart over `w` x `h` mm on the plane through `at` spanned by `u` and `v`,
/// scattered by `noise` along its normal.
fn face(at: Vec3, (u, v): (Vec3, Vec3), (w, h): (f32, f32), pitch: f32, noise: f32) -> Vec<Point3D> {
    let normal = u.cross(v);
    let mut seed = 0x2545_F491u32;
    let mut unit = move || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed as f32 / u32::MAX as f32 - 0.5
    };
    let mut out = Vec::new();
    for i in 0..(w / pitch) as i32 {
        for j in 0..(h / pitch) as i32 {
            let along = (u * (i as f32 + 0.5 * unit()) + v * (j as f32 + 0.5 * unit())) * pitch;
            let off = (0..12).map(|_| unit()).sum::<f32>() * noise;
            out.push(Point3D::new((at + along + normal * off).to_array()).with_normal(normal.to_array()));
        }
    }
    out
}

/// Merge keeps a face that was scanned more sparsely than the rest of the part, wherever the pass
/// lies, and its message counts what it really took out: the strays.
#[test]
fn merge_keeps_a_sparse_face_and_counts_only_the_strays() {
    let mut app = app();
    let top = face(Vec3::ZERO, (Vec3::X, Vec3::Y), (48.0, 48.0), 0.3, 0.0);
    let wall = face(Vec3::new(50.0, 0.0, -20.0), (Vec3::Y, Vec3::Z), (48.0, 19.0), 0.95, 0.0);
    let strays: Vec<Point3D> = (0..12).map(|i| Point3D::new([4.0 * i as f32, 20.0, 9.0 + (i % 3) as f32 * 3.0]).with_normal([0.0, 0.0, 1.0])).collect();
    let (all, few) = (top.len() + wall.len() + strays.len(), strays.len());
    let place = motion(35.0, [12.0, -8.0, 30.0]);
    add_fixed_pass(&mut app, 1, top.into_iter().chain(wall.clone()).chain(strays.clone()).collect(), place);
    app.settings.whole_scene = true;
    app.merge_passes();
    wait_for_jobs(&mut app, JOB);
    let m = app.merged.as_ref().unwrap_or_else(|| panic!("{}", app.status));
    let merged: Vec<Vec3> = m.layer.cloud.points.iter().map(|p| p.position.into()).collect();
    let there = |p: &&Point3D| {
        let p = place.to_mat4().transform_point3(p.position.into());
        merged.iter().any(|q| q.distance(p) < 0.4)
    };
    let (kept, stray) = (wall.iter().filter(there).count(), strays.iter().filter(there).count());
    assert!(kept * 100 >= wall.len() * 97 && stray == 0, "{kept} of {} wall points, {stray} strays: {}", wall.len(), app.status);
    let outliers: usize = app.status.split(" outliers removed").next().and_then(|t| t.rsplit(' ').next()).and_then(|n| n.replace(['.', ',', ' ', '\u{202f}', '\u{a0}'], "").parse().ok()).unwrap_or_else(|| panic!("{}", app.status));
    assert!((few..few + all / 100).contains(&outliers), "{outliers} of {all}: {}", app.status);
}

/// Reconstruct averages a rough scan further than Smoothness says, but at most about twice as far,
/// and its message says how far.
#[test]
fn reconstruct_says_how_far_it_averages_a_rough_scan() {
    let mut factors = Vec::new();
    for (noise, smoothness) in [(0.02, 3.0), (0.3, 3.0), (0.9, 3.0), (0.3, 6.0)] {
        let mut app = app();
        let sheet = face(Vec3::ZERO, (Vec3::X, Vec3::Y), (60.0, 60.0), 0.5, noise);
        let g = app.generation();
        app.merged = Some(crate::model::MergedLayer::new(PointCloud::from_points(sheet), g, Vec::new(), "1 pass".into()));
        app.settings.mesh_smoothness = smoothness;
        app.settings.mesh_suppress_artefacts = false;
        app.run_tool(Tool::Reconstruct);
        wait_for_jobs(&mut app, JOB);
        assert!(app.mesh.is_some(), "{}", app.status);
        let number = |after: &str| -> f32 {
            let t = app.status.split(after).nth(1).unwrap_or_else(|| panic!("{}", app.status));
            t.trim().split(' ').next().unwrap().replace(',', ".").parse().unwrap()
        };
        let set = (smoothness * number("point spacing")).max(1.5 * app.settings.mc_cell_mm);
        factors.push(number("smoothing radius") / set);
    }
    println!("{factors:.2?}");
    assert!((factors[0] - 1.0).abs() < 0.06, "a smooth scan: as set: {factors:?}");
    assert!(factors[1] > 1.3 && factors[1..].iter().all(|f| *f < 2.2), "{factors:?}");
    assert!(factors[3] < 0.8 * factors[1], "Smoothness still counts on a rough scan: {factors:?}");
}
