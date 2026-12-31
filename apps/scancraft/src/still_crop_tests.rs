//! What stands still around a part on a turntable is left out, through the whole app: capture, the live
//! view, save and open, undo, Continue Pass, replay and Track Again (`docs/reports/2026-12-30-still-crop.md`).

use super::tests::*;
use super::*;
use crate::replay::{ReplayFrames, ReplayTuning};
use crate::track_again::{self as again, Options, Progress};
use scancraft_driver::mock::{MockMotion, MOCK_STILL_THINGS};
use scancraft_driver::{MockDevice, TrackingMode, TurntableMode};
use scancraft_slam::StillOut;

/// An app whose simulated scanner sees a black turntable with still things around it.
fn turntable_app(dir: &std::path::Path) -> (ScanCraftApp, ScanConfig) {
    let mut app = recording_app(dir);
    app.disconnect();
    let motion = MockMotion {
        period_ms: 90,
        turntable_step_rad: 2f32.to_radians(),
        dark_platter: true,
        still_things: MOCK_STILL_THINGS,
        ..Default::default()
    };
    simulator_device(&mut app, MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() }).with_motion(motion).with_mode_support(scancraft_driver_revopoint::modes::pop4_modes()));
    let config = ScanConfig { tracking: TrackingMode::Color, turntable_mode: TurntableMode::TurntableContinuous, color_texture: true, ..ScanConfig::default() };
    (app, config)
}

fn tracker(app: &ScanCraftApp, id: u32) -> std::sync::MutexGuard<'_, scancraft_slam::Tracker> {
    app.passes.iter().find(|p| p.id == id).unwrap().tracker.lock().unwrap()
}

/// (points shown, points left out, frames with the rule, frames)
fn counts(t: &scancraft_slam::Tracker) -> (usize, usize, usize, usize) {
    (t.fused_points().len(), t.still_points_left_out(), t.keyframes().iter().filter(|k| k.leaves_out_still()).count(), t.keyframes().len())
}

fn said(app: &ScanCraftApp, id: u32, session: usize) -> Option<bool> {
    capture_of(app, id).lock().unwrap().record.captures[session].settings.get("leave_out_still").and_then(|v| v.as_bool())
}

#[test]
fn still_things_go_from_the_live_view_the_saved_pass_and_the_next_runs() {
    let dir = temp_dir("still-crop");
    let (mut app, config) = turntable_app(&dir);
    assert!(app.settings.leave_out_still, "on for a new pass");
    // (One turn: the next capture starts where this one ends.)
    let id = capture_pass(&mut app, config, 183);
    let first = counts(&tracker(&app, id));
    println!("captured: {first:?}");
    assert!(first.1 > 3000 && first.2 == first.3, "{first:?}");
    assert_eq!(said(&app, id, 0), Some(true));
    assert_eq!(app.still_out, StillOut::LeftOut, "the view says so");
    let events = |app: &ScanCraftApp| capture_of(app, id).lock().unwrap().record.captures[0].events.iter().filter(|e| e.what == crate::model::TURNTABLE_STILL_LEFT_OUT).count();
    assert_eq!(events(&app), 1);
    assert_eq!(app.passes[0].layer.len(), first.0);

    // Undo of a frame range and back.
    let last = tracker(&app, id).keyframes().last().unwrap().id;
    tracker(&app, id).set_discarded(last, true);
    tracker(&app, id).set_discarded(last, false);
    assert_eq!(counts(&tracker(&app, id)), first);

    // Continue Pass with the rule switched off: its frames show all they see, the first ones do not.
    app.settings.leave_out_still = false;
    continue_pass(&mut app, id, 40);
    recorded(&app, id);
    assert_eq!(said(&app, id, 1), Some(false));
    assert_eq!(app.still_out, StillOut::Stays, "this session leaves nothing out");
    assert_eq!(capture_of(&app, id).lock().unwrap().record.captures[1].events.iter().filter(|e| e.what == crate::model::TURNTABLE_STILL_LEFT_OUT).count(), 0);
    let both = counts(&tracker(&app, id));
    println!("continued without the rule: {both:?}");
    assert!(both.2 == first.2 && both.3 > first.3, "{both:?}");

    // Saved and opened again: the same, frame by frame.
    let folder = dir.join("Still");
    app.save_project(folder.clone());
    wait_for_jobs(&mut app, Duration::from_secs(60));
    let open = |folder: &std::path::Path| crate::project::rebuild(crate::project::load(folder).unwrap().passes.into_iter().next().unwrap()).tracker;
    assert_eq!(counts(&open(&folder)), both);
    // As a file from before the rule: nothing is left out.
    let file = scancraft_io::project::locate(&folder).unwrap().file;
    let mut json: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
    json["passes"][0].as_object_mut().unwrap().remove(crate::project::LEAVE_OUT_STILL_FIELD).expect("the field");
    let old = dir.join("Old");
    assert!(copy_tree(&folder, &old));
    std::fs::write(old.join(file.file_name().unwrap()), serde_json::to_vec(&json).unwrap()).unwrap();
    let whole = counts(&open(&old));
    assert_eq!((whole.1, whole.2), (0, 0));
    assert_eq!(whole.0, both.0 + both.1);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_replay_does_as_its_record_says_and_track_again_as_the_setting_says() {
    let dir = temp_dir("still-crop-again");
    let (mut app, config) = turntable_app(&dir);
    app.settings.leave_out_still = false;
    let id = capture_pass(&mut app, config, 195);
    recorded(&app, id);
    assert_eq!((said(&app, id, 0), app.still_out), (Some(false), StillOut::Stays));
    let off = counts(&tracker(&app, id));
    assert_eq!((off.1, off.2), (0, 0));

    let options = {
        let log = capture_of(&app, id);
        let log = log.lock().unwrap();
        Options::recorded(&again::session_configs(&log.record)[0])
    };
    let input = |options| track_again_tests::input(&app, id, options);
    // The same recording as one with the rule, without it, and from before there was the rule.
    let i = input(options);
    for (entry, on) in [(Some(true), true), (Some(false), false), (None, false)] {
        let mut log = i.log.clone();
        let settings = log.record.captures[0].settings.as_object_mut().unwrap();
        match entry {
            Some(on) => settings.insert("leave_out_still".into(), on.into()),
            None => settings.remove("leave_out_still"),
        };
        let r = crate::replay::replay_log(&log, &i.pass_dir, id, None, ReplayFrames::Logged, &ReplayTuning::default()).unwrap();
        let c = r.comparison.unwrap();
        assert!(c.state_differs == 0 && c.max_translation_mm < 0.05, "{entry:?}: the poses are the recorded ones: {c:?}");
        let n = counts(&r.tracker);
        println!("replay {entry:?}: {n:?}");
        assert_eq!((n.1 > 3000, n.2 > 0), (on, on), "{entry:?}: {n:?}");
    }
    for on in [true, false] {
        let r = again::run(input(Options { leave_out_still: on, ..options }), &Progress::default()).unwrap();
        let n = counts(&r.tracker);
        println!("Track Again, {on}: {n:?}");
        assert_eq!((n.1 > 3000, n.2 > 0), (on, on), "{n:?}");
    }
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

/// track-again-3: a recovery of a recording ignored that its session was captured with "leave out
/// still things" off, so every frame of the recovered pass left points out. The recovery takes the
/// setting from the session's own settings now; a session from before the rule (whose settings do
/// not name it) keeps it on.
#[test]
fn a_recovered_recording_leaves_still_things_out_only_as_its_capture_did() {
    let dir = temp_dir("still-crop-recover");
    let (mut app, config) = turntable_app(&dir);
    app.settings.leave_out_still = false;
    let id = capture_pass(&mut app, config, 60);
    recorded(&app, id);
    let off = counts(&tracker(&app, id));
    assert_eq!((off.1, off.2), (0, 0), "the capture itself left nothing out: {off:?}");
    assert_eq!(said(&app, id, 0), Some(false));
    // The recording is left behind as a crash leaves it, and a fresh app recovers it.
    let staging = app.project.staging.clone().unwrap();
    pump(&mut app, Duration::from_secs(60), "the capture files", &|_| {
        crate::capture::read(&staging, id).is_some_and(|l| l.rows.len() >= 60)
    });
    let captures = dir.join("work/captures");
    let old = captures.join(format!("{}-1", dead_pid()));
    assert!(copy_tree(&staging, &old));
    release(&mut app);
    app.disconnect();
    app.close_active_tab();
    drop(app);
    let mut app = crate::app::tests::app();
    app.prefs.work_root = Some(dir.join("work"));
    app.check_leftovers();
    assert_eq!(app.orphan_captures.len(), 1, "{}", app.status);
    app.recover_orphan_captures();
    wait_for_jobs(&mut app, Duration::from_secs(120));
    assert_eq!(app.passes.len(), 1, "the recording was recovered: {}", app.status);
    let n = counts(&tracker(&app, id));
    assert_eq!((n.1, n.2), (0, 0), "no frame of the recovered pass leaves points out: {n:?}");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_live_view_drops_what_was_shown_before_the_limit_was_known() {
    // Points of the view that the pass's limit does not keep go out, in the pass's own frame. The others move up:
    // without a new generation the renderer keeps what it has uploaded and leaves some of them out.
    let dir = temp_dir("still-crop-live");
    let (mut app, config) = turntable_app(&dir);
    app.scan_config = config.clone();
    let most = std::cell::Cell::new(0);
    let uploaded = std::cell::Cell::new(None);
    let pace = MockPace::start(&app);
    app.start_scan();
    pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(&mut app, Duration::from_secs(200), "still things to go", &|a| {
        let done = logged(a, id);
        if let Some(pace) = &pace {
            pace.go_on(done, 250usize.saturating_sub(done));
        }
        most.set(most.get().max(a.passes[0].layer.len()));
        if a.still_out == StillOut::Stays {
            uploaded.set(Some(a.passes[0].layer.generation));
        }
        assert!(done < 250, "nothing went in {done} frames");
        a.still_out == StillOut::LeftOut && a.passes[0].layer.len() + 3000 < most.get()
    });
    println!("live view: {} points at most, then {}", most.get(), app.passes[0].layer.len());
    assert!(uploaded.get().is_some_and(|g| g != app.passes[0].layer.generation), "the view is uploaded again");
    app.stop_scan();
    pump(&mut app, Duration::from_secs(60), "the capture to stop", &|a| a.capture == Capture::Idle);
    drop(pace);
    settle_capture(&mut app, id);
    // Continue Pass: the pass knows its limit already, and the view says so at once.
    app.still_out = StillOut::Stays;
    continue_pass(&mut app, id, 10);
    assert_eq!(app.still_out, StillOut::LeftOut, "still left out after Continue Pass");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}
