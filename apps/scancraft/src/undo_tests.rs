//! Undo, Continue Pass and scan worlds that ended (report `2026-12-31-fix-undo.md`).

use glam::Vec3;
use scancraft_core::Transform;

use super::tests::*;
use super::*;
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};

const JOB: Duration = Duration::from_secs(300);

fn config() -> ScanConfig {
    ScanConfig { tracking: TrackingMode::Feature, turntable_mode: TurntableMode::HandheldFreeform, color_texture: true, ..Default::default() }
}

fn pass_of(app: &ScanCraftApp, id: u32) -> &ScanPass {
    app.passes.iter().find(|p| p.id == id).expect("the pass is there")
}

fn frames(app: &ScanCraftApp, id: u32) -> Vec<(u64, bool)> {
    pass_of(app, id).tracker.lock().unwrap().keyframes().iter().map(|k| (k.id, k.discarded)).collect()
}

fn discarded(app: &ScanCraftApp, id: u32, frame: u64) -> bool {
    frames(app, id).iter().find(|k| k.0 == frame).expect("the frame is stored").1
}

fn world_start(app: &ScanCraftApp, id: u32) -> u64 {
    pass_of(app, id).tracker.lock().unwrap().world_start_keyframe_id()
}

fn pictures(app: &ScanCraftApp, id: u32) -> Vec<(u64, u64)> {
    pass_of(app, id).rgb_keyframes.iter().map(|k| (k.timestamp_ms, k.depth_frame_index)).collect()
}

/// A frame discard or restore that must go through.
fn set(app: &mut ScanCraftApp, id: u32, frame: u64, discard: bool) {
    app.set_frame_discarded(id, frame, discard);
    assert!(app.busy.is_some(), "frame {frame} discard={discard}: {}", app.status);
    wait_for_jobs(app, JOB);
    assert_eq!(discarded(app, id, frame), discard, "frame {frame}: {}", app.status);
}

/// A restore that must be refused without a job or an undo step.
fn refused(app: &mut ScanCraftApp, id: u32, frame: u64) {
    let steps = app.history.done_count();
    app.set_frame_discarded(id, frame, false);
    assert!(app.busy.is_none(), "frame {frame} was restored into another world");
    assert!(app.status.contains("another start of the scan"), "{}", app.status);
    assert_eq!(app.history.done_count(), steps);
    assert!(discarded(app, id, frame));
}

fn undo(app: &mut ScanCraftApp) {
    app.undo();
    wait_for_jobs(app, JOB);
}

fn save(app: &mut ScanCraftApp, folder: &std::path::Path) {
    app.save_project(folder.to_path_buf());
    wait_for_jobs(app, JOB);
    assert!(!app.dirty(), "{}", app.status);
}

fn open(app: &mut ScanCraftApp, folder: &std::path::Path) {
    app.open_project(folder.to_path_buf());
    wait_for_jobs(app, JOB);
    assert!(!app.passes.is_empty(), "{}", app.status);
}

/// Continue Pass on `id` of which not one frame reaches the tracker.
fn continue_without_a_frame(app: &mut ScanCraftApp, id: u32) {
    app.continue_pass = Some(id);
    app.capture = Capture::Starting;
    let config = pass_of(app, id).meta.scan_config.clone();
    let (tx, rx) = mpsc::channel::<scancraft_core::SensorFrame>(1);
    let start = Box::new(CaptureStart { info: None, target: None, pass_dir: None, not_recorded: Some("test".into()), drops: None });
    app.dev_tx.try_send(DeviceEvent::ScanStarted(rx.into(), config, start)).unwrap();
    app.poll_device_events();
    assert_eq!(app.capture, Capture::Running, "{}", app.status);
    // The stream ends: the worker ends the capture.
    drop(tx);
    pump(app, Duration::from_secs(60), "the capture to end", &|a| a.capture == Capture::Idle);
    settle_capture(app, id);
}

/// A pass with three colour pictures and all frames discarded.
fn emptied_pass(app: &mut ScanCraftApp) -> (u32, Vec<u64>) {
    let id = capture_pass(app, config(), 12);
    let old: Vec<u64> = frames(app, id).iter().map(|f| f.0).collect();
    assert!(old.len() >= 3, "{old:?}");
    app.discard_frames_from(id, old[0]);
    wait_for_jobs(app, JOB);
    assert!(frames(app, id).iter().all(|f| f.1));
    (id, old)
}

#[test]
fn undo_of_a_new_start_brings_the_old_world_back() {
    let dir = temp_dir("undo-new-world");
    let mut app = recording_app(&dir);
    let (id, old) = emptied_pass(&mut app);
    let old_pictures = pictures(&app, id);
    assert!(!old_pictures.is_empty());

    continue_pass(&mut app, id, 12);
    let start = world_start(&app, id);
    assert!(start > *old.last().unwrap(), "a new world starts: {start}");
    let new: Vec<u64> = frames(&app, id).iter().filter(|f| f.0 >= start && !f.1).map(|f| f.0).collect();
    assert!(!new.is_empty(), "the new capture stored frames");

    undo(&mut app); // Continue
    undo(&mut app); // Discard Frames
    assert_eq!(world_start(&app, id), 0, "the old world is the present one again");
    assert_eq!(pass_of(&app, id).meta.world_start_keyframe_id, 0);
    assert_eq!(pictures(&app, id), old_pictures);
    set(&mut app, id, old[1], true);
    set(&mut app, id, old[1], false);
    refused(&mut app, id, new[0]);

    let folder = dir.join("Project");
    save(&mut app, &folder);
    drop(app); // (its lock on the project goes with it)
    let mut app = recording_app(&dir);
    open(&mut app, &folder);
    assert_eq!(world_start(&app, id), 0);
    set(&mut app, id, old[2], true);
    set(&mut app, id, old[2], false);
    refused(&mut app, id, new[0]);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A frame of an undone start restored by hand instead of by Redo: the pictures are those of its
/// world, as long as Redo holds them, and none otherwise; never the ones of the other world.
#[test]
fn a_restore_into_an_undone_world_takes_that_worlds_pictures() {
    let dir = temp_dir("restore-undone-world");
    let mut app = recording_app(&dir);
    let (id, old) = emptied_pass(&mut app);
    // (The simulator stamps both captures' pictures alike: these are told apart by hand.)
    app.passes.iter_mut().find(|p| p.id == id).unwrap().rgb_keyframes.iter_mut().for_each(|k| k.timestamp_ms += 1_000_000);
    let old_pictures = pictures(&app, id);
    continue_pass(&mut app, id, 12);
    let start = world_start(&app, id);
    let new: Vec<u64> = frames(&app, id).iter().filter(|f| f.0 >= start && !f.1).map(|f| f.0).collect();
    let new_pictures = pictures(&app, id);
    assert!(!new_pictures.is_empty() && new_pictures != old_pictures);

    undo(&mut app); // Continue
    set(&mut app, id, new[0], false);
    assert_eq!(world_start(&app, id), start);
    assert_eq!(pictures(&app, id), new_pictures);
    undo(&mut app); // Restore
    assert_eq!(world_start(&app, id), 0);
    assert_eq!(pictures(&app, id), old_pictures);

    // Another step drops Redo, and with it the new world's pictures.
    set(&mut app, id, old[1], false);
    set(&mut app, id, old[1], true);
    assert_eq!(pictures(&app, id), old_pictures, "the world did not change");
    set(&mut app, id, new[0], false);
    assert_eq!(pictures(&app, id), Vec::new());
    undo(&mut app);
    assert_eq!(pictures(&app, id), old_pictures);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The old world goes on after the Undo of a new one: the frames stored then belong to it,
/// although their ids come after the ones of the world that was undone.
#[test]
fn frames_stored_after_the_undo_of_a_new_start_belong_to_the_old_world() {
    let dir = temp_dir("undo-new-world-continue");
    let mut app = recording_app(&dir);
    let (id, old) = emptied_pass(&mut app);
    continue_pass(&mut app, id, 12);
    let start = world_start(&app, id);
    let undone: Vec<u64> = frames(&app, id).iter().filter(|f| f.0 >= start).map(|f| f.0).collect();
    undo(&mut app); // Continue
    undo(&mut app); // Discard Frames

    let before = frames(&app, id).len();
    continue_pass(&mut app, id, 12);
    let added: Vec<u64> = frames(&app, id)[before..].iter().filter(|f| !f.1).map(|f| f.0).collect();
    assert!(!added.is_empty(), "the old world went on: {}", app.status);
    set(&mut app, id, old[1], true);
    set(&mut app, id, old[1], false);
    set(&mut app, id, added[0], true);
    set(&mut app, id, added[0], false);
    refused(&mut app, id, undone[0]);
    let _ = std::fs::remove_dir_all(&dir);
}

fn continue_without_a_frame_changes_nothing(record: bool) {
    let dir = temp_dir(if record { "empty-continue-recorded" } else { "empty-continue" });
    let mut app = if record {
        recording_app(&dir)
    } else {
        let mut app = app();
        app.prefs.work_root = Some(dir.join("work"));
        simulator(&mut app, scancraft_driver::mock::MockMotion { period_ms: 90, ..Default::default() });
        app
    };
    let (id, old) = emptied_pass(&mut app);
    let picture = pictures(&app, id)[..1].to_vec();
    assert_eq!(picture.len(), 1);
    app.passes.iter_mut().find(|p| p.id == id).unwrap().rgb_keyframes.truncate(1);
    let _ = app.generation();
    let folder = dir.join("Project");
    save(&mut app, &folder);

    drop(app); // (its lock on the project goes with it)
    let mut app = if record { recording_app(&dir) } else { self::app() };
    app.prefs.work_root = Some(dir.join("work"));
    open(&mut app, &folder);
    continue_without_a_frame(&mut app, id);
    assert!(app.passes.iter().any(|p| p.id == id), "a continued pass stays: {}", app.status);
    assert_eq!(pictures(&app, id), picture, "the picture is back");
    assert_eq!(world_start(&app, id), 0);
    assert_eq!(pass_of(&app, id).meta.world_start_keyframe_id, 0);
    assert_eq!(app.history.undo_label(), None, "a capture that caught nothing is no step");
    set(&mut app, id, old[0], false);

    save(&mut app, &folder);
    drop(app); // (its lock on the project goes with it)
    let mut app = self::app();
    open(&mut app, &folder);
    assert_eq!(pictures(&app, id), picture);
    assert!(!discarded(&app, id, old[0]));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_continue_without_a_frame_keeps_pictures_and_world() {
    continue_without_a_frame_changes_nothing(true);
}

#[test]
fn a_continued_pass_without_points_or_recording_is_not_removed() {
    continue_without_a_frame_changes_nothing(false);
}

/// Continue Pass on an emptied pass and Stop before a frame is stored: the pass keeps its place,
/// and the message does not say otherwise. `logged`: the pass has a capture record, so the stop
/// waits for the scan worker before the pass is judged.
fn stop_without_a_frame_says_nothing_untrue(logged: bool) {
    let dir = temp_dir(if logged { "empty-stop-logged" } else { "empty-stop" });
    let mut app = recording_app(&dir);
    let (id, _) = emptied_pass(&mut app);
    app.continue_pass = Some(id);
    app.capture = Capture::Starting;
    let config = pass_of(&app, id).meta.scan_config.clone();
    let (tx, rx) = mpsc::channel::<scancraft_core::SensorFrame>(1);
    let start = Box::new(CaptureStart { info: None, target: None, pass_dir: None, not_recorded: Some("test".into()), drops: None });
    app.dev_tx.try_send(DeviceEvent::ScanStarted(rx.into(), config, start)).unwrap();
    app.poll_device_events();
    assert_eq!(app.capture, Capture::Running, "{}", app.status);
    if !logged {
        app.passes.iter_mut().find(|p| p.id == id).unwrap().meta.capture = None;
    }
    app.dev_tx.try_send(DeviceEvent::ScanStopped).unwrap();
    app.poll_device_events();
    assert_eq!(app.pending_final.contains_key(&id), logged, "{}", app.status);
    drop(tx);
    settle_capture(&mut app, id);
    assert_eq!(pass_of(&app, id).meta.alignment, AlignState::Reference, "{}", app.status);
    assert!(pass_of(&app, id).meta.included);
    assert!(app.status.starts_with("Capture stopped · no points; the pass is kept for "), "{}", app.status);
    assert!(!app.status.contains("unplaced") && !app.status.contains("not merged"), "{}", app.status);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_stop_without_a_frame_does_not_call_the_pass_unplaced() {
    stop_without_a_frame_says_nothing_untrue(false);
}

#[test]
fn a_late_stop_without_a_frame_does_not_call_the_pass_unplaced() {
    stop_without_a_frame_says_nothing_untrue(true);
}

/// The same after the Undo of a capture that had frames.
#[test]
fn a_continue_without_a_frame_after_an_undone_capture_keeps_pictures_and_world() {
    let dir = temp_dir("empty-continue-after-undo");
    let mut app = recording_app(&dir);
    let (id, old) = emptied_pass(&mut app);
    let old_pictures = pictures(&app, id);
    continue_pass(&mut app, id, 12);
    undo(&mut app);
    continue_without_a_frame(&mut app, id);
    assert_eq!(pictures(&app, id), old_pictures);
    assert_eq!(world_start(&app, id), 0);
    assert!(app.history.set_aside.is_empty());
    set(&mut app, id, old[0], false);
    let _ = std::fs::remove_dir_all(&dir);
}

/// history-4: a capture that keeps its step drops the redo steps it had set aside.
#[test]
fn a_settled_capture_holds_no_set_aside_steps() {
    let dir = temp_dir("settled-set-aside");
    let mut app = recording_app(&dir);
    let id = capture_pass(&mut app, config(), 10);
    let first = frames(&app, id)[0].0;
    set(&mut app, id, first, true);
    undo(&mut app);
    assert!(app.history.can_redo());
    continue_pass(&mut app, id, 10);
    assert!(app.history.set_aside.is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}

fn frame(id: u64, discarded: bool) -> scancraft_slam::KeyframeData {
    scancraft_slam::KeyframeData {
        id,
        pose: Transform::default(),
        rmse_mm: 0.2,
        visibility_conflict: 0.0,
        new_points: 100,
        discarded,
        keyframe: true,
        imu: None,
        centroid: Vec3::new(5.0, 5.0, 1.0),
        points: (0..100).map(|i| ([(i % 10) as f32, (i / 10) as f32, 1.0], [0, 0, 127])).collect(),
        view: None,
        registration: vec![([1.0, 2.0, 1.0], [0, 0, 127])],
        coarse_voxels: Some(8),
        leave_out_still: false,
    }
}

/// Pass 1 with these frames (`(id, discarded)`) and the world start `start`, on a new tracker.
fn put_frames(app: &mut ScanCraftApp, list: &[(u64, bool)], start: u64) {
    let pass = app.passes.iter_mut().find(|p| p.id == 1).unwrap();
    let mut tracker = scancraft_slam::Tracker::from_keyframes(
        project::tracker_config(&pass.meta.scan_config, None, false, false),
        list.iter().map(|&(id, d)| scancraft_slam::Keyframe::from_data(frame(id, d))).collect(),
    );
    tracker.set_world_start_keyframe_id(start);
    pass.keyframes = KeyframeInfo::list(&tracker);
    pass.tracker = Arc::new(std::sync::Mutex::new(tracker));
    pass.meta.world_start_keyframe_id = start;
}

fn five_and_four() -> Vec<(u64, bool)> {
    (0..9).map(|i| (i, i >= 5)).collect()
}

#[test]
fn kept_frames_decide_which_frames_can_be_restored() {
    let mut app = app();
    add_pass(&mut app, 1, AlignState::Reference);
    put_frames(&mut app, &five_and_four(), 5);
    set(&mut app, 1, 2, true);
    set(&mut app, 1, 2, false);
    refused(&mut app, 1, 6);
}

/// false-notice-2: nothing kept and no frame stored since the start was marked (a false alarm):
/// nothing can be spoilt, the old frames come back.
#[test]
fn an_emptied_pass_without_newer_frames_takes_its_frames_back() {
    let mut app = app();
    add_pass(&mut app, 1, AlignState::Reference);
    put_frames(&mut app, &[(1, true), (2, true), (3, true)], 8);
    set(&mut app, 1, 2, false);
    assert_eq!(world_start(&app, 1), 0, "the world of the restored frame is the present one");
    assert_eq!(pass_of(&app, 1).meta.world_start_keyframe_id, 0);
    set(&mut app, 1, 3, false);
}

#[test]
fn an_emptied_pass_refuses_old_frames_during_a_capture() {
    let mut app = app();
    add_pass(&mut app, 1, AlignState::Reference);
    put_frames(&mut app, &[(1, true), (2, true), (3, true)], 8);
    app.capture = Capture::Paused;
    app.active_pass = Some(1);
    refused(&mut app, 1, 2);
}

/// A notice took frame 2 out of a settled capture.
fn noticed(app: &mut ScanCraftApp) {
    let tx = start_view_capture(app, 1);
    app.record_capture(1, false);
    put_frames(app, &[(1, false), (2, false), (3, false)], 0);
    app.passes[0].tracker.lock().unwrap().set_discarded_many(&[(2, true)]);
    tx.try_send(ScanUpdate { still_background_discarded: vec![2], ..Default::default() }).unwrap();
    app.poll_updates(&egui::Context::default());
    app.capture = Capture::Idle;
    app.active_pass = None;
    app.settle_capture_step(1);
}

#[test]
fn undo_takes_back_a_restore_or_discard_of_a_frame_the_notice_took_out() {
    let mut app = app();
    noticed(&mut app);
    set(&mut app, 1, 2, false);
    undo(&mut app);
    assert!(discarded(&app, 1, 2), "Undid Restore Frame 2: {}", app.status);
    set(&mut app, 1, 2, false);
    set(&mut app, 1, 2, true);
    undo(&mut app);
    assert!(!discarded(&app, 1, 2), "Undid Discard Frame 2: {}", app.status);
}

/// saving-1 and saving-4: a user discards frame 1 in a pause, the notice voids the world, frame 4
/// comes in the new one. Undo of the pause edit leaves frame 1 out: it would be fused into a
/// world it does not belong to. `lost`: what the worker had not delivered at Stop.
fn voided_world_after_a_pause_edit(lost: bool) {
    let mut app = app();
    let tx = start_view_capture(&mut app, 1);
    app.record_capture(1, false);
    put_frames(&mut app, &[(1, false), (2, false), (3, false)], 0);
    app.capture = Capture::Paused;
    set(&mut app, 1, 1, true);
    app.capture = Capture::Running;
    let tracker = app.passes[0].tracker.clone();
    {
        let mut t = tracker.lock().unwrap();
        t.set_discarded_many(&[(2, true), (3, true)]);
        t.mark_world_start();
        let start = t.world_start_keyframe_id();
        let mut data: Vec<_> = t.keyframes().iter().map(scancraft_slam::Keyframe::to_data).collect();
        data.push(frame(4, false));
        *t = scancraft_slam::Tracker::from_keyframes(t.config().clone(), data.into_iter().map(scancraft_slam::Keyframe::from_data).collect());
        t.set_world_start_keyframe_id(start);
    }
    if lost {
        let log = app.passes[0].meta.capture.get_or_insert_with(crate::capture::CaptureLog::shared);
        log.lock().unwrap().left = Some(crate::capture::LeftByWorker { notice_discarded: vec![2, 3], notice_voided: true, ..Default::default() });
    } else {
        let new = KeyframeInfo::list(&tracker.lock().unwrap()).into_iter().filter(|k| k.id == 4).collect();
        tx.try_send(ScanUpdate { still_background_discarded: vec![2, 3], rgb_keyframes_voided: true, keyframes: new, ..Default::default() }).unwrap();
        app.poll_updates(&egui::Context::default());
    }
    // (Not `finish_capture`: made-up frames give no fused point, and the pass would go.)
    app.capture = Capture::Idle;
    app.active_pass = None;
    app.take_tracker_state(1, true);
    app.settle_capture_step(1);
    assert_eq!(frames(&app, 1), [(1, true), (2, true), (3, true), (4, false)]);

    assert_eq!(app.history.undo_label(), Some("Discard Frame 1"));
    undo(&mut app);
    assert_eq!(frames(&app, 1), [(1, true), (2, true), (3, true), (4, false)], "no frame of the ended world comes back");
}

/// The worker's word at Stop that a world was voided is about the frames of that world: one of the
/// new world, which the user discarded since, stays the user's to undo.
#[test]
fn a_discard_in_the_new_world_stays_undoable_after_stop() {
    let mut app = app();
    start_view_capture(&mut app, 1);
    app.record_capture(1, false);
    put_frames(&mut app, &[(1, true), (2, true), (4, false), (5, false)], 4);
    app.capture = Capture::Paused;
    set(&mut app, 1, 5, true);
    let log = app.passes[0].meta.capture.get_or_insert_with(crate::capture::CaptureLog::shared);
    log.lock().unwrap().left = Some(crate::capture::LeftByWorker { notice_discarded: vec![1, 2], notice_voided: true, ..Default::default() });
    app.capture = Capture::Idle;
    app.active_pass = None;
    app.take_tracker_state(1, true);
    app.settle_capture_step(1);
    undo(&mut app);
    assert_eq!(frames(&app, 1), [(1, true), (2, true), (4, false), (5, false)], "{}", app.status);
}

#[test]
fn undo_of_a_pause_edit_keeps_the_frames_of_a_voided_world_out() {
    voided_world_after_a_pause_edit(false);
}

#[test]
fn notice_discards_still_on_their_way_at_stop_are_not_undone() {
    voided_world_after_a_pause_edit(true);
}

/// restart-3: an update that names only frames the pass does not list says no "0 frames".
#[test]
fn the_notice_of_an_unlisted_frame_names_no_number() {
    let mut app = app();
    let tx = start_view_capture(&mut app, 1);
    put_frames(&mut app, &[(1, false), (2, true)], 0);
    tx.try_send(ScanUpdate { still_background_discarded: vec![99], ..Default::default() }).unwrap();
    app.poll_updates(&egui::Context::default());
    let toast = app.current_toast().unwrap_or("").to_string();
    assert!(toast.starts_with("A frame ") && !toast.contains("0 frames"), "{toast:?}");
    // Frames that are all out already are no news.
    app.dismiss_toast();
    tx.try_send(ScanUpdate { still_background_discarded: vec![2], ..Default::default() }).unwrap();
    app.poll_updates(&egui::Context::default());
    assert_eq!(app.current_toast(), None);
}
