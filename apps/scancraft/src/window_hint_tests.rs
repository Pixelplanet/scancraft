//! The hint while a turntable pass runs that part of the object is out of the depth window
//! (open-issues 4.29): what the pass's axis and reach say, through the whole app — the capture
//! record, the viewport and the status bar.

use super::tests::*;
use super::*;
use scancraft_driver::mock::MOCK_STILL_THINGS;
use scancraft_driver::{MockDevice, TrackingMode, TurntableMode};

/// An app whose simulated scanner sees a black turntable with still things around it, from
/// `camera_distance_mm` (the mock's look-at target sits on the platter's axis).
fn window_app(dir: &std::path::Path, camera_distance_mm: f32) -> (ScanCraftApp, ScanConfig) {
    let mut app = recording_app(dir);
    app.disconnect();
    let motion = scancraft_driver::mock::MockMotion {
        period_ms: 90,
        turntable_step_rad: 2f32.to_radians(),
        dark_platter: true,
        still_things: MOCK_STILL_THINGS,
        camera_distance_mm: Some(camera_distance_mm),
        ..Default::default()
    };
    simulator_device(&mut app, MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() }).with_motion(motion).with_mode_support(scancraft_driver_revopoint::modes::pop4_modes()));
    let config = ScanConfig { tracking: TrackingMode::Color, turntable_mode: TurntableMode::TurntableContinuous, color_texture: true, ..ScanConfig::default() };
    (app, config)
}

/// The capture record's events that say something about the depth window.
fn window_events(app: &ScanCraftApp, id: u32) -> Vec<String> {
    capture_of(app, id).lock().unwrap().record.captures[0].events.iter().filter(|e| e.what.contains("the scanner about") || e.what.contains("too large for the depth window")).map(|e| e.what.clone()).collect()
}

#[test]
fn a_part_too_near_says_how_far_to_move_the_scanner_and_says_it_once() {
    // The scanner 280 mm away, the scene reaching 90 mm out: its near side comes to about 194 mm,
    // below the 250 mm Full-field HD measures from.
    let dir = temp_dir("window-near");
    let (mut app, config) = window_app(&dir, 280.0);
    let id = capture_pass(&mut app, config, 120);
    let t = app.passes.iter().find(|p| p.id == id).unwrap().tracker.lock().unwrap();
    println!("too near: window {:?} -> {:?}", t.part_window(), app.window_hint);
    drop(t);
    let hint = app.window_hint.expect("the pass says something about the depth window");
    match hint {
        scancraft_slam::WindowVerdict::MoveBack { cm } => assert!((7..=10).contains(&cm), "move {cm} cm back"),
        other => panic!("{other:?}"),
    }
    // The record says the same as the interface does, in the order it was said: one standing
    // line, whose centimetres may only grow as more of the part comes into view.
    let events = window_events(&app, id);
    assert!(!events.is_empty() && events.len() <= 4, "{events:?}");
    let cms = |events: &[String]| {
        events.iter().map(|e| e.split(" about ").nth(1).and_then(|rest| rest.split(" cm").next()).and_then(|cm| cm.parse::<u32>().ok())).collect::<Vec<_>>()
    };
    let said = cms(&events);
    assert_eq!(said, {
        let mut sorted = said.clone();
        sorted.sort_unstable();
        sorted
    }, "the move never shrinks: {events:?}");
    assert_eq!(events.last().unwrap(), &crate::model::depth_window_line(&hint, app.settings.min_mm, app.settings.max_mm));
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_part_too_far_says_how_far_to_move_the_scanner() {
    let dir = temp_dir("window-far");
    let (mut app, config) = window_app(&dir, 480.0);
    let id = capture_pass(&mut app, config, 120);
    let hint = app.window_hint.expect("the pass says something about the depth window");
    println!("too far: {hint:?}");
    match hint {
        scancraft_slam::WindowVerdict::MoveNearer { cm } => assert!((8..=12).contains(&cm), "move {cm} cm nearer"),
        other => panic!("{other:?}"),
    }
    assert_eq!(window_events(&app, id).len(), 1);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_part_that_fits_the_window_says_nothing() {
    // Full-field HD measures from 250 to 500 mm; the scene reaches about 90 mm out. Nothing may
    // be said and nothing may change.
    for camera in [360.0, 380.0] {
        let dir = temp_dir(&format!("window-silent-{camera:.0}"));
        let (mut app, config) = window_app(&dir, camera);
        let id = capture_pass(&mut app, config, 120);
        println!("axis {:.0} mm: {:?}", camera * 18f32.to_radians().cos(), app.window_hint);
        assert_eq!(app.window_hint, None, "an honest scene must stay silent");
        assert!(window_events(&app, id).is_empty());
        release(&mut app);
        let _ = std::fs::remove_dir_all(&dir);
    }
}

#[test]
fn a_part_off_the_axis_is_judged_by_its_reach_not_its_centre() {
    // A smooth vase standing 40 mm off the axis, about 41 mm across at its widest: its centre
    // would fit the window (250 mm), what reaches out (81 mm) comes as near as about 210 mm.
    let dir = temp_dir("window-off-axis");
    let mut app = recording_app(&dir);
    app.disconnect();
    let motion = scancraft_driver::mock::MockMotion {
        period_ms: 90,
        turntable_step_rad: 2f32.to_radians(),
        dark_platter: true,
        still_things: MOCK_STILL_THINGS,
        smooth_textured_vase: true,
        spin_cue_only_on_object: true,
        vase_offset_mm: [40.0, 0.0],
        camera_distance_mm: Some(300.0),
        ..Default::default()
    };
    simulator_device(&mut app, MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() }).with_motion(motion).with_mode_support(scancraft_driver_revopoint::modes::pop4_modes()));
    let config = ScanConfig { tracking: TrackingMode::Color, turntable_mode: TurntableMode::TurntableContinuous, color_texture: true, ..ScanConfig::default() };
    let id = capture_pass(&mut app, config, 120);
    match app.window_hint {
        Some(scancraft_slam::WindowVerdict::MoveBack { cm }) => {
            println!("off the axis: move {cm} cm back");
            assert!((3..=7).contains(&cm), "move {cm} cm back");
        }
        other => panic!("the reach counts, not the centre: {other:?}"),
    }
    // (It turns nearer bit by bit, so the move may grow a few times.)
    let events = window_events(&app, id);
    assert!((1..=4).contains(&events.len()), "{events:?}");
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_handheld_pass_says_nothing_about_the_depth_window() {
    // No turntable, no axis: nothing turns about a line in front of the scanner, so the depth
    // window is not the pass's business.
    let dir = temp_dir("window-handheld");
    let mut app = recording_app(&dir);
    let id = capture_pass(&mut app, ScanConfig::default(), 40);
    assert_eq!(app.window_hint, None);
    assert!(window_events(&app, id).is_empty());
    release(&mut app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_viewport_and_the_status_bar_say_what_to_do_about_the_depth_window() {
    use scancraft_slam::TrackingState;
    let line = |app: &ScanCraftApp| crate::ui_viewport::viewport_notice(app, &scancraft_ui::Tokens::get());
    let status = |app: &ScanCraftApp| crate::ui_shell::status_tracking_text_for_test(app);
    // While tracking holds, the one plain line, and the short one in the status bar.
    let (mut app, _ctx) = capturing_app();
    app.window_hint = Some(scancraft_slam::WindowVerdict::MoveBack { cm: 4 });
    app.tracking = Some(tracking_status(TrackingState::Tracking));
    app.turntable_state = Some(scancraft_pipeline::TurntableState::NoSupport);
    app.still_out = scancraft_slam::StillOut::LeftOut;
    match line(&app) {
        Some(crate::ui_viewport::Notice::Alert(level, text)) => {
            assert_eq!(level, scancraft_ui::kit::AlertLevel::Warning);
            assert_eq!(text, "Move the scanner about 4 cm back: part of the object is too near to measure");
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(status(&app), "Too near · Move back 4 cm");
    // A part that is lost names the distance as the reason: aiming back at the scanned area
    // would not help.
    app.tracking = Some(tracking_status(TrackingState::Lost));
    match line(&app) {
        Some(crate::ui_viewport::Notice::Alert(level, text)) => {
            assert_eq!(level, scancraft_ui::kit::AlertLevel::Error);
            assert_eq!(text, "Tracking lost · the scanner was about 4 cm too near: move it back and let the object come round again");
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(status(&app), "Tracking lost · the scanner was about 4 cm too near: move it back and let the object come round again");
    // What asks for something at once comes first while tracking holds.
    app.tracking = Some(tracking_status(TrackingState::Slow));
    assert!(line(&app).is_some_and(|n| matches!(n, crate::ui_viewport::Notice::Alert(_, t) if t.starts_with("Slow down"))), "{:?}", line(&app));
    // The other verdicts in their own words, and none of it after the capture ended.
    app.tracking = Some(tracking_status(TrackingState::Tracking));
    // In a pause the scanner may have been moved since: what was is said, not what to do.
    app.capture = Capture::Paused;
    app.window_hint = Some(scancraft_slam::WindowVerdict::MoveBack { cm: 4 });
    assert_eq!(status(&app), "Paused · was 4 cm too near");
    app.tracking = Some(tracking_status(TrackingState::Lost));
    assert_eq!(status(&app), "Paused · was 4 cm too near");
    app.window_hint = Some(scancraft_slam::WindowVerdict::MoveNearer { cm: 6 });
    assert_eq!(status(&app), "Paused · was 6 cm too far");
    app.capture = Capture::Running;
    app.tracking = Some(tracking_status(TrackingState::Tracking));
    assert_eq!(status(&app), "Too far · Move nearer 6 cm");
    assert!(line(&app).is_some_and(|n| matches!(n, crate::ui_viewport::Notice::Alert(_, t) if t.starts_with("Move the scanner about 6 cm nearer"))));
    app.window_hint = Some(scancraft_slam::WindowVerdict::TooLarge);
    app.settings.min_mm = 250.0;
    app.settings.max_mm = 500.0;
    assert_eq!(status(&app), "Too large for the depth window");
    assert!(line(&app).is_some_and(|n| matches!(n, crate::ui_viewport::Notice::Alert(_, t) if t == "The object is too large for the depth window (250-500 mm): no scanner distance shows it whole")));
    app.capture = Capture::Idle;
    // The simulator's preview may or may not have started while it connected, and says its own.
    app.previewing = false;
    assert_eq!((line(&app), status(&app)), (None, "Tracking —".to_string()));
}

#[test]
fn what_a_pause_sends_late_does_not_take_the_word_away() {
    // While paused the worker may still hand over merged points; that update says nothing about the distance.
    let mut app = app();
    let ctx = egui::Context::default();
    let (tx, rx) = app.update_channel();
    app.updates = Some(rx);
    let send = |app: &mut ScanCraftApp, u: ScanUpdate| {
        tx.try_send(u).unwrap();
        let t0 = Instant::now();
        while !app.poll_updates(&ctx) {
            assert!(t0.elapsed() < Duration::from_secs(60), "the update never arrived");
            std::thread::sleep(Duration::from_millis(2));
        }
    };
    let hint = Some(scancraft_slam::WindowVerdict::MoveBack { cm: 4 });
    app.capture = Capture::Running;
    send(&mut app, ScanUpdate { distance_window_mm: Some((200.0, 600.0)), depth_window_hint: hint, ..Default::default() });
    assert_eq!(app.window_hint, hint);
    app.capture = Capture::Paused;
    send(&mut app, ScanUpdate::default());
    assert_eq!(app.window_hint, hint, "a late update of the pause knows nothing of it");
    // A frame that says nothing any more does take it away.
    app.capture = Capture::Running;
    send(&mut app, ScanUpdate { distance_window_mm: Some((200.0, 600.0)), ..Default::default() });
    assert_eq!(app.window_hint, None);
}
