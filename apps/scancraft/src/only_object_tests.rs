//! "Capture: Everything / Only the Object" on Scan: the choice, the large picture, what the dock,
//! the card, the Camera View and the pill say, and what a pass left out. The AI is a stand-in
//! (`live_ai::fake`), the scanner the simulator.

use std::time::Duration;

use eframe::egui;
use scancraft_driver::{LightSource, TrackingMode, TurntableMode};

use super::only_object::{ObjectState, SetupFix, Wanted};
use super::tests::*;
use super::*;
use crate::live_ai::{LiveAction, LivePhase, fake};

const LIMIT: Duration = Duration::from_secs(120);
const CLICK: LiveAction = LiveAction::Include { nx: 0.5, ny: 0.5 };

fn motion() -> scancraft_driver::mock::MockMotion {
    scancraft_driver::mock::MockMotion { period_ms: 40, ..Default::default() }
}

/// Connected to `device`, the preview that starts by itself stopped, the AI installed.
fn on_scan(device: Option<scancraft_driver::MockDevice>) -> (ScanCraftApp, Arc<fake::FakeBackend>) {
    let mut app = app();
    // Whatever this PC keeps from the last session.
    app.settings.live_ai_segment = false;
    app.sync_live_ai_setting();
    let ai = fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
    app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(ai.clone()));
    match device {
        Some(d) => simulator_device(&mut app, d),
        None => simulator(&mut app, motion()),
    }
    app.stage = Stage::Scan;
    app.ai_status = ai_ready();
    app.scan_config.color_texture = true;
    pump(&mut app, LIMIT, "the preview after connecting", &|a| a.previewing);
    app.stop_preview();
    pump(&mut app, LIMIT, "the preview to stop", &|a| !a.previewing && !a.preview_starting && !a.stops.running());
    (app, ai)
}

fn scanner() -> ScanCraftApp {
    on_scan(None).0
}

/// A scanner with the POP 4's modes.
fn pop4() -> ScanCraftApp {
    let device = scancraft_driver::MockDevice::new(DeviceTransport::Virtual { name: "simulated_scanner_0".into() })
        .with_motion(motion())
        .with_mode_support(scancraft_driver_revopoint::modes::pop4_modes());
    on_scan(Some(device)).0
}

fn previewing(app: &mut ScanCraftApp) {
    pump(app, LIMIT, "the live preview", &|a| a.previewing);
}

fn window() -> egui::Context {
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    ctx.all_styles_mut(|s| s.animation_time = 0.0);
    ctx
}

/// One frame of `draw` in a `size` window.
fn frame(ctx: &egui::Context, size: (f32, f32), events: Vec<egui::Event>, draw: &mut dyn FnMut(&mut egui::Ui)) -> egui::FullOutput {
    let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(size.0, size.1))), events, ..Default::default() };
    crate::test_frame::run_ui(ctx, input, |ui| draw(ui))
}

fn words(out: &egui::FullOutput) -> String {
    let mut texts = Vec::new();
    out.shapes.iter().for_each(|c| collect_shape_text(&c.shape, &mut texts));
    texts.join(" | ")
}

/// Whether a text that begins with `start` was drawn with its end cut off.
fn cut_off(shape: &egui::Shape, start: &str) -> bool {
    match shape {
        egui::Shape::Text(t) => t.galley.elided && t.galley.text().starts_with(start),
        egui::Shape::Vec(v) => v.iter().any(|s| cut_off(s, start)),
        _ => false,
    }
}

fn press(at: egui::Pos2, button: egui::PointerButton, pressed: bool) -> egui::Event {
    egui::Event::PointerButton { pos: at, button, pressed, modifiers: Default::default() }
}

/// Clicks the control with this accessibility label that `draw` shows.
fn click(app: &mut ScanCraftApp, label: &str, draw: fn(&mut ScanCraftApp, &mut egui::Ui)) {
    let ctx = window();
    ctx.enable_accesskit();
    let size = (700.0, 1600.0);
    // A dialog finds its size and place in the first frames.
    for _ in 0..4 {
        frame(&ctx, size, vec![], &mut |ui| draw(app, ui));
    }
    let out = frame(&ctx, size, vec![], &mut |ui| draw(app, ui));
    let update = out.platform_output.accesskit_update.expect("AccessKit is on");
    let labels: Vec<_> = update.nodes.iter().filter_map(|(_, n)| n.label()).collect();
    let b = update.nodes.iter().find(|(_, n)| n.label() == Some(label)).and_then(|(_, n)| n.bounds()).unwrap_or_else(|| panic!("no {label:?}: {labels:?}"));
    let at = egui::pos2(((b.x0 + b.x1) / 2.0) as f32, ((b.y0 + b.y1) / 2.0) as f32);
    frame(&ctx, size, vec![egui::Event::PointerMoved(at), press(at, egui::PointerButton::Primary, true)], &mut |ui| draw(app, ui));
    frame(&ctx, size, vec![press(at, egui::PointerButton::Primary, false)], &mut |ui| draw(app, ui));
}

/// Whether the control with this accessibility label is disabled.
fn is_grey(app: &mut ScanCraftApp, label: &str, draw: fn(&mut ScanCraftApp, &mut egui::Ui)) -> bool {
    let ctx = window();
    ctx.enable_accesskit();
    let out = frame(&ctx, (700.0, 1600.0), vec![], &mut |ui| draw(app, ui));
    let update = out.platform_output.accesskit_update.expect("AccessKit is on");
    update.nodes.iter().find(|(_, n)| n.label() == Some(label)).unwrap_or_else(|| panic!("no {label:?}")).1.is_disabled()
}

fn card(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    ui.set_width(256.0);
    scancraft_ui::kit::scope(ui, |ui| crate::ui_ai::scan_live_ai_controls(app, ui));
}

fn card_text(app: &mut ScanCraftApp) -> String {
    let ctx = window();
    words(&frame(&ctx, (400.0, 1600.0), vec![], &mut |ui| card(app, ui)))
}

fn setup_row(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let locked = app.capture != Capture::Idle;
    scancraft_ui::kit::scope(ui, |ui| crate::ui_ai_choose::setup_row(app, ui, locked, 52.0));
}

fn dialog(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    crate::ui_ai::ai_pack_modal(app, &ui.ctx().clone());
}

fn dock_text(app: &mut ScanCraftApp) -> String {
    let ctx = window();
    words(&frame(&ctx, (900.0, 300.0), vec![], &mut |ui| {
        let room = ui.max_rect();
        crate::ui_dock::dock(app, ui, room);
    }))
}

/// What `draw` shows once it says `wanted`. While no stream runs a chosen object shows as "chosen",
/// then as "looking for it" until the new stream's first answer, so one look at the state proves
/// nothing about the text drawn after it.
fn once_it_says(app: &mut ScanCraftApp, wanted: &str, draw: fn(&mut ScanCraftApp) -> String) -> String {
    let t0 = std::time::Instant::now();
    loop {
        let text = draw(app);
        if text.contains(wanted) {
            return text;
        }
        assert!(t0.elapsed() < LIMIT, "never said \"{wanted}\": {text}");
        let looks = std::cell::Cell::new(0);
        pump(app, LIMIT, "one more look", &|_| looks.replace(looks.get() + 1) > 0);
    }
}

/// The ribbon's AI Object on Scan.
struct RibbonState {
    pressed: bool,
    disabled: Option<String>,
}

fn ribbon_button(app: &ScanCraftApp) -> RibbonState {
    let b = crate::ui_shell::ribbon_groups(app).into_iter().flat_map(|g| g.buttons).find(|b| b.id == "ai_mask").expect("AI Object is on the Scan ribbon");
    RibbonState { pressed: b.pressed, disabled: (!b.enabled).then(|| b.tip.to_string()) }
}

/// The main view of a `w` x `h` window, a few frames.
fn view(app: &mut ScanCraftApp, ctx: &egui::Context, w: f32, h: f32) -> String {
    let mut out = None;
    for _ in 0..4 {
        out = Some(view_frame(app, ctx, w, h, vec![]));
    }
    words(&out.unwrap())
}

fn view_frame(app: &mut ScanCraftApp, ctx: &egui::Context, w: f32, h: f32, events: Vec<egui::Event>) -> egui::FullOutput {
    // The app bar and the status bar take 58 pt.
    frame(ctx, (w, h - 58.0), events, &mut |ui| crate::ui_viewport::central(app, ui))
}

fn picture(ctx: &egui::Context) -> egui::Rect {
    ctx.memory(|m| m.area_rect(egui::Id::new("object_picture"))).expect("the large picture is drawn")
}

/// A stream with nothing chosen, without waiting for real frames.
fn asks_for_the_object(app: &mut ScanCraftApp) {
    // A state of its own: the last frame of the stopped preview may still be on its way.
    app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
    app.settings.live_ai_segment = true;
    app.sync_live_ai_setting();
    app.previewing = true;
    app.live_ai.publish_for_test(LivePhase::NeedsClick);
}

// ------------------------------------------------------------------------------- the choice

#[test]
fn only_the_object_shows_the_colour_picture_and_starts_the_preview() {
    let mut app = scanner();
    app.show_inset = false;
    app.inset_view = InsetView::Ir;
    app.scan_config.color_texture = false;
    app.choose_only_object(true);
    assert!(app.settings.live_ai_segment && app.live_ai.is_enabled());
    assert!(app.show_inset && app.inset_view == InsetView::Color, "the picture to click in");
    assert!(app.preview_starting || app.previewing, "the live preview starts: {}", app.status);
    assert!(app.scan_config.color_texture, "colour was all that was missing");
    assert!(app.setup_notice.as_ref().is_some_and(|n| n.text.contains("Record colour was switched on")), "and it says so");
    previewing(&mut app);
    // Off again: nothing else changes.
    app.choose_only_object(false);
    assert!(!app.settings.live_ai_segment && !app.live_ai.is_enabled() && app.previewing);
    app.shutdown();
}

#[test]
fn a_script_an_engine_reload_or_a_held_preview_starts_no_stream() {
    let mut app = scanner();
    app.settings.live_ai_segment = true;
    app.sync_live_ai_setting();
    assert!(!app.preview_starting, "the setting alone starts nothing");
    for held in ["the window closes", "the models are being replaced"] {
        app.choose_only_object(false);
        app.close_window = held == "the window closes";
        app.engine_replacement_pending = held != "the window closes";
        app.choose_only_object(true);
        assert!(!app.preview_starting && !app.previewing, "{held}");
        assert!(app.settings.live_ai_segment);
    }
    (app.close_window, app.engine_replacement_pending) = (false, false);
    // While a capture runs there is a picture already.
    app.capture = Capture::Paused;
    app.choose_only_object(true);
    assert!(!app.preview_starting);
    app.capture = Capture::Idle;
    app.shutdown();
}

#[test]
fn the_setup_dialog_starts_the_preview_when_it_closes_but_not_with_start() {
    let mut app = scanner();
    app.open_setup();
    click(&mut app, "Only the Object", setup_row);
    assert!(app.settings.live_ai_segment && app.setup_open);
    assert!(!app.preview_starting, "the dialog covers the picture");
    app.close_setup();
    assert!(app.preview_starting || app.previewing);
    previewing(&mut app);
    app.stop_preview();
    pump(&mut app, LIMIT, "the preview to stop", &|a| !a.previewing && !a.stops.running());
    // Start Capture closes the dialog too, and streams itself.
    app.open_setup();
    app.choose_only_object(true);
    app.setup_open = false;
    app.setup_closed(true);
    assert!(!app.preview_starting);
    app.close_setup();
    assert!(!app.preview_starting, "asked once");
    // Everything needs no preview.
    app.open_setup();
    click(&mut app, "Everything", setup_row);
    app.close_setup();
    assert!(!app.settings.live_ai_segment && !app.preview_starting);
    app.shutdown();
}

#[test]
fn the_ribbon_button_turns_it_on_shows_its_card_and_turns_it_off() {
    let mut app = scanner();
    assert!(!ribbon_button(&app).pressed && ribbon_button(&app).disabled.is_none());
    app.press_ai_object();
    assert!(app.settings.live_ai_segment && app.ai_mask_open && ribbon_button(&app).pressed);
    app.ai_mask_open = false;
    assert!(ribbon_button(&app).pressed, "pressed means on, not that the card is open");
    app.press_ai_object();
    assert!(app.settings.live_ai_segment && app.ai_mask_open, "on with its card closed: shows the card");
    app.press_ai_object();
    assert!(!app.settings.live_ai_segment && !app.ai_mask_open && !ribbon_button(&app).pressed);
    app.ai_mask_open = true;
    assert!(!ribbon_button(&app).pressed, "an open card alone is not on");
    app.shutdown();
}

#[test]
fn the_ribbon_button_is_grey_with_the_reason_before_any_download() {
    let mut app = app();
    app.stage = Stage::Scan;
    app.settings.live_ai_segment = false;
    app.ai_status = ai_not_installed();
    assert_eq!(ribbon_button(&app).disabled.as_deref(), Some("Connect a scanner first"));
    app.press_ai_object();
    assert!(!app.ai_pack_modal && !app.settings.live_ai_segment && !app.ai_mask_open);
    // Left on: it can always be reached and turned off.
    app.settings.live_ai_segment = true;
    app.sync_live_ai_setting();
    assert_eq!(ribbon_button(&app).disabled, None);
    app.press_ai_object();
    app.press_ai_object();
    assert!(!app.settings.live_ai_segment);

    let mut app = scanner();
    app.ai_status = ai_not_installed();
    app.connection.as_mut().unwrap().capabilities.has_rgb_camera = false;
    assert_eq!(ribbon_button(&app).disabled.as_deref(), Some("This scanner has no colour camera, which AI Object needs"));
    app.ai_mask_open = true;
    let text = card_text(&mut app);
    assert!(text.contains("Install AI Models…"), "{text}");
    click(&mut app, "Install AI Models…", card);
    assert!(!app.ai_pack_modal, "no download for a scanner that cannot use it");
    // With the camera the press offers the models and stays off until they are there.
    app.connection.as_mut().unwrap().capabilities.has_rgb_camera = true;
    app.ai_mask_open = false;
    app.press_ai_object();
    assert!(app.ai_pack_modal && app.ai_mask_open && !app.settings.live_ai_segment);
    app.shutdown();
}

#[test]
fn a_running_hybrid_pass_keeps_what_it_began_with() {
    let mut app = scanner();
    app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
    app.live_ai.set_always_wait();
    (app.scan_config.tracking, app.scan_config.turntable_mode) = (TrackingMode::Feature, TurntableMode::HandheldFreeform);
    for on in [true, false] {
        app.capture = Capture::Idle;
        app.choose_only_object(on);
        app.capture = Capture::Paused;
        app.ai_mask_open = true;
        assert!(ribbon_button(&app).disabled.is_some_and(|why| why.contains("Hybrid HD pass")), "{on}");
        app.press_ai_object();
        click(&mut app, if on { "Everything" } else { "Only the Object" }, card);
        assert_eq!(app.settings.live_ai_segment, on, "the pass runs");
        app.ai_mask_open = false;
        assert_eq!(ribbon_button(&app).disabled.is_none(), on, "its card can be shown while it is on");
    }
    app.capture = Capture::Idle;
    app.shutdown();
}

#[test]
fn the_choice_is_grey_where_the_setup_cannot_do_it_and_offers_the_one_change() {
    let mut app = pop4();
    // (setup, the button that helps)
    let cases = [
        ((LightSource::FullFieldHd, TurntableMode::HandheldFreeform), None),
        ((LightSource::HybridHd, TurntableMode::HandheldFreeform), None),
        ((LightSource::HybridHd, TurntableMode::TurntableContinuous), Some(SetupFix::Handheld)),
        ((LightSource::CrossLines, TurntableMode::HandheldFreeform), Some(SetupFix::FullField)),
    ];
    for ((light, turntable), fix) in cases {
        app.scan_config.light = light;
        app.scan_config.tracking = if light == LightSource::CrossLines { TrackingMode::Marker } else { TrackingMode::Feature };
        app.scan_config.turntable_mode = turntable;
        app.scan_config.color_texture = true;
        app.settings.live_ai_segment = false;
        app.sync_live_ai_setting();
        assert_eq!(app.only_object_fix(), fix, "{light:?} {turntable:?}");
        assert_eq!(app.only_object_blocked().is_some(), fix.is_some(), "{light:?} {turntable:?}: {:?}", app.live_mask_off_reason());
        for draw in [setup_row as fn(&mut ScanCraftApp, &mut egui::Ui), card] {
            let ctx = window();
            let text = words(&frame(&ctx, (400.0, 1600.0), vec![], &mut |ui| draw(&mut app, ui)));
            assert!(text.contains("Everything") && text.contains("Only the Object"), "{text}");
            assert_eq!(text.contains("Only the Object does not work with this setup"), fix.is_some(), "{text}");
        }
        let Some(fix) = fix else { continue };
        app.press_ai_object();
        assert!(!app.settings.live_ai_segment && app.ai_mask_open, "the press shows the card with the reason");
        app.ai_mask_open = false;
        click(&mut app, "Only the Object", card);
        assert!(!app.settings.live_ai_segment, "grey");
        click(&mut app, fix.label(), setup_row);
        assert_eq!(app.only_object_blocked(), None, "{fix:?} was enough");
        // Left on in a setup that cannot do it: said, with the same button.
        assert!(!app.settings.live_ai_segment, "the button changes the setup only");
    }
    // Colour switched off afterwards.
    app.choose_only_object(true);
    app.set_record_colour(false);
    assert_eq!(app.only_object_fix(), Some(SetupFix::RecordColour));
    let text = card_text(&mut app);
    assert!(text.contains("The next pass is captured whole · colour is off for this scan"), "{text}");
    click(&mut app, SetupFix::RecordColour.label(), card);
    assert!(app.scan_config.color_texture && app.live_mask_off_reason().is_none());
    app.shutdown();
}

#[test]
fn the_setup_says_what_is_captured_and_when_the_object_may_be_turned() {
    let mut app = pop4();
    let hint = |app: &mut ScanCraftApp| {
        let ctx = window();
        words(&frame(&ctx, (900.0, 400.0), vec![], &mut |ui| setup_row(app, ui)))
    };
    assert!(hint(&mut app).contains("Every surface in the depth range is captured"));
    assert!(!app.setup_summary().contains("only the object"));
    app.scan_config.light = LightSource::FullFieldHd;
    app.scan_config.turntable_mode = TurntableMode::HandheldFreeform;
    app.settings.live_ai_segment = true;
    app.sync_live_ai_setting();
    let text = hint(&mut app);
    assert!(text.contains("Only the object you mark is captured.") && !text.contains("by hand"), "{text}");
    app.scan_config.light = LightSource::HybridHd;
    let text = hint(&mut app);
    assert!(text.contains("You may turn it by hand while the scanner stands."), "{text}");
    assert!(app.setup_summary().ends_with(" · only the object") && dock_text(&mut app).contains(" · only the object"));
    // Not where it will not apply.
    app.scan_config.turntable_mode = TurntableMode::TurntableContinuous;
    assert!(!app.setup_summary().contains("only the object"));
    let text = hint(&mut app);
    assert!(text.contains("The next pass is captured whole") && text.contains("Every surface in the depth range is captured."), "{text}");
    assert!(!text.contains("Only the object you mark is captured"), "both at once: {text}");
    // The dialog says it once: More settings speaks up only for its own Record colour.
    let dialog = |app: &mut ScanCraftApp| {
        app.setup_open = true;
        let ctx = window();
        let mut text = String::new();
        for _ in 0..30 {
            text = words(&frame(&ctx, (1400.0, 1400.0), vec![], &mut |ui| crate::ui_setup::scan_setup_modal(app, &ui.ctx().clone())));
        }
        app.setup_open = false;
        text
    };
    let text = dialog(&mut app);
    assert!(text.contains("The next pass is captured whole") && !text.contains("AI Object is off"), "{text}");
    app.scan_config.turntable_mode = TurntableMode::HandheldFreeform;
    app.set_record_colour(false);
    assert!(dialog(&mut app).contains("AI Object is off: colour is off for this scan"));
    app.set_record_colour(true);
    // Locked while a capture runs.
    app.capture = Capture::Running;
    click(&mut app, "Everything", setup_row);
    assert!(app.settings.live_ai_segment);
    app.capture = Capture::Idle;
    app.shutdown();
}

// ------------------------------------------------------------------------- the large picture

#[test]
fn the_large_picture_opens_by_itself_only_before_a_capture() {
    let mut app = scanner();
    app.choose_only_object(true);
    assert!(!app.object_picture_open(), "nothing to show yet");
    previewing(&mut app);
    assert!(app.object_picture_open());
    app.previewing = false;
    for c in [Capture::Starting, Capture::Running, Capture::Paused, Capture::Stopping] {
        app.capture = c;
        assert!(!app.object_picture_open(), "{c:?}");
        app.live_ai.publish_for_test(LivePhase::Lost);
        assert!(!app.object_picture_open(), "not when the object is lost either: {c:?}");
    }
    // The user's press opens it there.
    app.capture = Capture::Running;
    app.choose_object_again();
    assert!(app.object_picture_open());
    app.close_object_picture();
    assert!(!app.object_picture_open());
    app.capture = Capture::Idle;
    app.previewing = true;
    assert!(!app.object_picture_open(), "closed by the user: it does not come back by itself");
    app.open_object_picture();
    assert!(app.object_picture_open());
    // A tool, the setup, another stage or a mode without it.
    app.setup_open = true;
    assert!(!app.object_picture_open());
    app.setup_open = false;
    app.stage = Stage::Clean;
    assert!(!app.object_picture_open());
    app.stage = Stage::Scan;
    app.scan_config.color_texture = false;
    assert!(!app.object_picture_open());
    app.scan_config.color_texture = true;
    assert!(app.object_picture_open());
    // Track Again and Check Pass are judged in the 3D view behind it.
    app.fake_track_again_run();
    assert!(!app.object_picture_open());
    app.track_again = None;
    app.fake_check_pass_run();
    assert!(!app.object_picture_open());
    app.check_pass = None;
    app.choose_only_object(false);
    assert!(!app.object_picture_open());
    app.shutdown();
}

#[test]
fn a_click_in_the_large_picture_chooses_the_object_and_done_closes_it() {
    let (mut app, ai) = on_scan(None);
    app.choose_only_object(true);
    previewing(&mut app);
    let ctx = window();
    pump(&mut app, LIMIT, "a preview picture", &|a| a.live_color_frame_index.is_some());
    // The picture is uploaded once the view shows it.
    let t0 = std::time::Instant::now();
    let mut text = String::new();
    while !text.contains("Drag a box round the object, or click it") || app.color_texture.is_none() {
        assert!(t0.elapsed() < LIMIT, "{text}");
        app.poll_updates(&ctx);
        text = view(&mut app, &ctx, 1440.0, 900.0);
    }
    assert!(text.contains("Capture Everything Instead") && !text.contains("Done"), "{text}");
    let middle = picture(&ctx).center();
    let click_at = |app: &mut ScanCraftApp, at: egui::Pos2| {
        view_frame(app, &ctx, 1440.0, 900.0, vec![egui::Event::PointerMoved(at), press(at, egui::PointerButton::Primary, true)]);
        view_frame(app, &ctx, 1440.0, 900.0, vec![press(at, egui::PointerButton::Primary, false)]);
    };
    click_at(&mut app, middle);
    assert!(app.object_chosen(), "the click went to the AI");
    pump(&mut app, LIMIT, "the object to be found", &|a| a.live_ai.hud().phase == LivePhase::Tracking);
    {
        let script = ai.script.lock().unwrap();
        let p = &script.prompts[0].points[0];
        let [w, h] = app.color_texture.as_ref().unwrap().size().map(|n| n as f32);
        assert!(p.positive && (p.x / w - 0.5).abs() < 0.05 && (p.y / h - 0.5).abs() < 0.06, "where it was clicked: {} {} of {w} x {h}", p.x, p.y);
    }
    pump(&mut app, LIMIT, "the green picture", &|a| a.ai_mask_texture.is_some());
    assert!(app.object_picture_open(), "it stays to be checked");
    let text = view(&mut app, &ctx, 1440.0, 900.0);
    assert!(text.contains("Done") && text.contains("Choose Again") && text.contains("The green object is captured"), "{text}");
    // Not the Object: a plain click means that now.
    app.ai_object.scan.click_excludes = true;
    let right = picture(&ctx).center() + egui::vec2(0.12 * picture(&ctx).width(), 0.0);
    click_at(&mut app, right);
    let t0 = std::time::Instant::now();
    while ai.script.lock().unwrap().prompts.len() < 2 {
        assert!(t0.elapsed() < LIMIT, "the second click");
        pump(&mut app, LIMIT, "a frame", &|_| true);
        app.poll_updates(&ctx);
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(ai.script.lock().unwrap().prompts[1].points.iter().any(|p| !p.positive), "a click on what does not belong");
    app.close_object_picture();
    assert!(!app.object_picture_open() && app.object_chosen() && !app.ai_object.scan.click_excludes);
    // Choose Again forgets the object and asks again.
    app.choose_object_again();
    assert!(app.object_picture_open() && !app.object_chosen());
    app.shutdown();
}

/// New models forget the object: a click names one again, whatever the switch said before.
#[test]
fn not_the_object_ends_with_the_object() {
    let mut app = scanner();
    app.choose_only_object(true);
    previewing(&mut app);
    app.trigger_live_ai(CLICK);
    pump(&mut app, LIMIT, "the object to be found", &|a| a.live_ai.hud().phase == LivePhase::Tracking);
    app.ai_object.scan.click_excludes = true;
    app.run_ai_model_job(installed);
    finish_job(&mut app);
    previewing(&mut app);
    assert!(app.object_picture_open() && !app.object_chosen());
    assert!(!app.ai_object.scan.click_excludes);
    let ctx = window();
    let t0 = std::time::Instant::now();
    while app.color_texture.is_none() || !view(&mut app, &ctx, 1440.0, 900.0).contains("Drag a box round the object, or click it") {
        assert!(t0.elapsed() < LIMIT);
        app.poll_updates(&ctx);
        app.poll_jobs();
        std::thread::sleep(Duration::from_millis(5));
    }
    let at = picture(&ctx).center();
    view_frame(&mut app, &ctx, 1440.0, 900.0, vec![egui::Event::PointerMoved(at), press(at, egui::PointerButton::Primary, true)]);
    view_frame(&mut app, &ctx, 1440.0, 900.0, vec![press(at, egui::PointerButton::Primary, false)]);
    pump(&mut app, LIMIT, "the clicked object", &|a| a.live_ai.hud().phase == LivePhase::Tracking && a.object_chosen());
    // Forgotten any other way: the same.
    app.ai_object.scan.click_excludes = true;
    app.reset_live_ai_mask();
    assert!(!app.ai_object.scan.click_excludes);
    app.shutdown();
}

/// A panic in the model while "Not the Object" is on (the second review's finding): the crash
/// forgets the lock, and whatever forgets the object takes the click mode back with it — the
/// large picture must not keep turning every click and box into an exclusion that nothing is
/// locked to exclude from. Old code: the mode stayed set, a box on the picture reached the AI as
/// an exclusion and `run_job` dropped it unheard (`Reply::Idle`) while the switch showed
/// "Object" — nothing happened, and nothing said why.
#[test]
fn a_panic_in_not_the_object_mode_takes_the_click_mode_back_and_the_picture_chooses_again() {
    let (mut app, ai) = on_scan(None);
    app.choose_only_object(true);
    previewing(&mut app);
    app.trigger_live_ai(CLICK);
    pump(&mut app, LIMIT, "the object to be found", &|a| a.live_ai.hud().phase == LivePhase::Tracking && a.object_chosen());
    // "Not the Object": a plain click or box means that now.
    app.ai_object.scan.click_excludes = true;
    // The model crashes on the next call (a follow-up of the lock).
    ai.script.lock().unwrap().panic_next_calls(64);
    pump(&mut app, LIMIT, "the crash to forget the lock", &|a| !a.object_chosen() && matches!(a.live_ai.hud().phase, LivePhase::Unavailable(_)));
    // The next app frame: whatever forgets the object takes the click mode back with it.
    app.poll_jobs();
    assert!(!app.ai_object.scan.click_excludes, "the crash left the click mode set: the picture would keep excluding");
    // The model works again; a box drawn on the large picture chooses the object anew.
    ai.script.lock().unwrap().panic_calls.clear();
    let ctx = window();
    let prompts = ai.script.lock().unwrap().prompts.len();
    let t0 = std::time::Instant::now();
    loop {
        app.poll_updates(&ctx);
        let text = view(&mut app, &ctx, 1440.0, 900.0);
        if app.color_texture.is_some() && ctx.memory(|m| m.area_rect(egui::Id::new("object_picture"))).is_some() {
            break;
        }
        assert!(t0.elapsed() < LIMIT, "the picture never came back: {text}");
        std::thread::sleep(Duration::from_millis(5));
    }
    let pic = picture(&ctx);
    let (from, to) = (pic.center() - pic.size() * 0.15, pic.center() + pic.size() * 0.15);
    view_frame(&mut app, &ctx, 1440.0, 900.0, vec![egui::Event::PointerMoved(from), press(from, egui::PointerButton::Primary, true)]);
    view_frame(&mut app, &ctx, 1440.0, 900.0, vec![egui::Event::PointerMoved(from + (to - from) * 0.5)]);
    view_frame(&mut app, &ctx, 1440.0, 900.0, vec![egui::Event::PointerMoved(to)]);
    view_frame(&mut app, &ctx, 1440.0, 900.0, vec![press(to, egui::PointerButton::Primary, false)]);
    pump(&mut app, LIMIT, "the boxed object to be found", &|a| a.object_chosen() && a.live_ai.hud().phase == LivePhase::Tracking);
    assert!(ai.script.lock().unwrap().prompts.len() > prompts, "the box never reached the AI: it was turned into an exclusion and dropped");
    app.shutdown();
}

/// The large picture asks for the object whenever none is chosen, in the same frame that forgot
/// the last one (the second review's finding): the gesture follows what the switch shows
/// ("Object"), not a click mode left set. Old code (`ui_ai_choose` passed the mode through
/// ungated): with the mode set and no lock, a click became an exclusion that `run_job` dropped
/// unheard — the picture ignored every click and box. No app frame runs between setting the
/// state and the click here, so only the picture's own gate can turn the click into a choice.
#[test]
fn the_picture_chooses_the_object_while_none_is_chosen_whatever_the_click_mode_says() {
    let (mut app, ai) = on_scan(None);
    app.choose_only_object(true);
    previewing(&mut app);
    // The state a crash leaves behind until the next app frame: the click mode still set, no lock.
    app.ai_object.scan.click_excludes = true;
    assert!(!app.object_chosen());
    let ctx = window();
    let t0 = std::time::Instant::now();
    loop {
        app.poll_updates(&ctx);
        let text = view(&mut app, &ctx, 1440.0, 900.0);
        if app.color_texture.is_some() && text.contains("Drag a box round the object, or click it") {
            break;
        }
        assert!(t0.elapsed() < LIMIT, "the picture never came up: {text}");
        std::thread::sleep(Duration::from_millis(5));
    }
    let mid = picture(&ctx).center();
    view_frame(&mut app, &ctx, 1440.0, 900.0, vec![egui::Event::PointerMoved(mid), press(mid, egui::PointerButton::Primary, true)]);
    view_frame(&mut app, &ctx, 1440.0, 900.0, vec![press(mid, egui::PointerButton::Primary, false)]);
    pump(&mut app, LIMIT, "the clicked object", &|a| a.object_chosen() && a.live_ai.hud().phase == LivePhase::Tracking);
    assert_eq!(ai.script.lock().unwrap().prompts.len(), 1, "the click did not reach the AI as a choice");
    app.shutdown();
}

#[test]
fn the_card_has_the_ribbons_icon() {
    let mut app = scanner();
    app.ai_mask_open = true;
    assert_eq!(crate::ui_panels::scan_card_title(&app), (crate::ai_object::ICON, crate::ai_object::NAME));
    assert_eq!(Tool::AiSegment.icon(), crate::ai_object::ICON, "the same on Clean");
    app.shutdown();
}

#[test]
fn start_closes_the_large_picture_and_the_capture_keeps_the_object() {
    let mut app = scanner();
    app.choose_only_object(true);
    previewing(&mut app);
    app.trigger_live_ai(CLICK);
    pump(&mut app, LIMIT, "the object to be found", &|a| a.live_ai.hud().phase == LivePhase::Tracking);
    assert!(app.object_picture_open());
    app.start_scan();
    pump(&mut app, LIMIT, "the capture", &|a| a.capture == Capture::Running);
    assert!(!app.object_picture_open());
    let id = app.active_pass.unwrap();
    pump(&mut app, LIMIT, "frames", &|a| logged(a, id) >= 3);
    app.stop_scan();
    pump(&mut app, LIMIT, "the stop", &|a| a.capture == Capture::Idle);
    app.shutdown();
}

#[test]
fn the_large_picture_leaves_the_controls_free_at_every_window_size() {
    for (w, h) in [(1440.0, 900.0), (1100.0, 680.0)] {
        for open_card in [false, true] {
            for capturing in [false, true] {
                let mut app = scanner();
                asks_for_the_object(&mut app);
                app.show_inset = true;
                app.ai_mask_open = open_card;
                let ctx = window();
                app.color_texture = Some(ctx.load_texture("colour", egui::ColorImage::filled([640, 512], egui::Color32::GRAY), TextureOptions::LINEAR));
                if capturing {
                    app.previewing = false;
                    app.capture = Capture::Running;
                    app.live_ai.publish_for_test(LivePhase::Lost);
                    app.choose_object_again();
                }
                let text = view(&mut app, &ctx, w, h);
                let shown = picture(&ctx);
                let at = format!("{w}x{h}, card {open_card}, capturing {capturing}: {shown:?}");
                assert!(shown.width() >= 390.0 && shown.height() >= 250.0, "large enough: {at}");
                let ribbon = scancraft_ui::kit::Cards::new(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(w, h - 58.0))).bottom;
                assert!(shown.top() >= ribbon, "under the ribbon with Start and Stop: {at}");
                assert!(shown.bottom() <= app.nav_rect.top() - 30.0, "above the pill: {at}");
                assert!(shown.left() >= 0.0 && shown.right() <= w, "{at}");
                if open_card {
                    let card = ctx.memory(|m| m.area_rect(egui::Id::new("properties_card"))).unwrap();
                    assert!(shown.right() <= card.left() + 0.5, "beside the card {card:?}: {at}");
                }
                // Nothing of the view shows through or lies on top.
                let grip = |ctx: &egui::Context| ctx.memory(|m| m.areas().visible_last_frame(&egui::LayerId::new(egui::Order::Foreground, egui::Id::new("camera_inset_grip_area"))));
                assert!(!grip(&ctx), "the Camera View's grip lies on the picture: {at}");
                assert!(!text.contains("No scan data"), "behind the picture: {at}");
                assert_eq!(app.viewport_alert.is_some(), capturing, "{at}");
                if let Some(alert) = &app.viewport_alert {
                    assert!(shown.top() >= alert.rect.bottom(), "under the alert {:?}: {at}", alert.rect);
                    assert!(alert.action.is_none(), "the picture is open already");
                }
                // The footer is whole.
                for label in if capturing { ["Done", "Choose Again"] } else { ["Not the Object", "Capture Everything Instead"] } {
                    assert!(capturing && !app.object_chosen() || text.contains(label), "{label}: {text}");
                }
                app.close_object_picture();
                let text = view(&mut app, &ctx, w, h);
                // (Capture Focus sets the size itself while capturing.)
                assert_eq!(grip(&ctx), !capturing, "back with the picture closed: {at}");
                assert_eq!(text.contains("No scan data"), !capturing, "{at}");
                app.capture = Capture::Idle;
                app.shutdown();
            }
        }
    }
}

#[test]
fn the_preview_sends_a_large_picture_only_while_it_is_shown() {
    let mut app = scanner();
    asks_for_the_object(&mut app);
    let ctx = window();
    app.color_texture = Some(ctx.load_texture("colour", egui::ColorImage::filled([640, 512], egui::Color32::GRAY), TextureOptions::LINEAR));
    assert_eq!(app.live_ai.preview_width(320), 320);
    view(&mut app, &ctx, 1440.0, 900.0);
    assert!(app.live_ai.preview_width(320) >= 640, "the camera's full picture");
    app.close_object_picture();
    view(&mut app, &ctx, 1440.0, 900.0);
    assert_eq!(app.live_ai.preview_width(320), 320, "small again for the Camera View");
    app.previewing = false;
    app.shutdown();
}

// --------------------------------------------------------------------- every message is true

#[test]
fn dock_card_caption_and_pill_say_the_same_in_every_state() {
    let mut app = scanner();
    app.show_inset = true;
    asks_for_the_object(&mut app);
    // (phase, capture, object chosen, state, dock, card, colour picture, pill or alert)
    let cases: [(LivePhase, Capture, bool, ObjectState, &str, &str, &str, Option<&str>); 7] = [
        (LivePhase::NeedsClick, Capture::Idle, false, ObjectState::NotChosen, "not chosen yet: nothing is captured until you choose it", "Choose the object", "Drag a box round the object in the colour view to start", None),
        (LivePhase::Tracking, Capture::Idle, true, ObjectState::Chosen, "Only the object · chosen", "Object chosen: press Start", "Object chosen", Some("Live preview")),
        (LivePhase::Tracking, Capture::Running, true, ObjectState::Capturing, "Only the object · found", "Object found: only it is captured", "Capturing only the object", None),
        (LivePhase::Lost, Capture::Running, true, ObjectState::Lost, "Object lost · nothing is captured", "Object lost: nothing is captured", "Object lost · show it to the camera or choose it again", Some("Object lost · show it to the camera or choose it again")),
        (LivePhase::NeedsClick, Capture::Running, false, ObjectState::NotChosen, "nothing is captured until you choose it", "Choose the object", "Drag a box round the object in the colour view to start", Some("Drag a box round the object in the colour view to start")),
        // Clicked, and the worker has not answered a picture yet: no second click is asked for.
        (LivePhase::NeedsClick, Capture::Running, true, ObjectState::Finding, "looking for it", "Looking for", "Looking for the object…", Some("Looking for the object…")),
        (LivePhase::Off, Capture::Running, false, ObjectState::GettingReady, "getting the AI ready", "Getting the AI ready…", "Starting AI Object…", None),
    ];
    for (phase, capture, chosen, state, dock, in_card, caption, pill) in cases {
        let ctx = window();
        app.color_texture = Some(ctx.load_texture("colour", egui::ColorImage::filled([640, 512], egui::Color32::GRAY), TextureOptions::LINEAR));
        app.close_object_picture();
        app.inset_view = InsetView::Color;
        app.inset_view_manual = true;
        app.capture = capture;
        app.previewing = capture == Capture::Idle;
        app.live_ai.reset();
        if chosen {
            app.live_ai.act(CLICK);
        }
        app.live_ai.publish_for_test(phase.clone());
        let at = format!("{phase:?} {capture:?}");
        assert_eq!(app.object_state(), state, "{at}");
        let text = dock_text(&mut app);
        assert!(text.contains(dock), "dock, {at}: {text}");
        let text = card_text(&mut app);
        assert!(text.contains(in_card), "card, {at}: {text}");
        assert_eq!(text.contains("Choose Again"), matches!(state, ObjectState::Chosen | ObjectState::Capturing | ObjectState::Lost), "{at}: {text}");
        let text = view(&mut app, &ctx, 1440.0, 900.0);
        assert!(text.contains(caption), "colour picture, {at}: {text}");
        let said = app.viewport_alert.as_ref().map(|a| a.text.clone()).or(app.viewport_pill.as_ref().map(|p| p.1.clone()));
        if let Some(pill) = pill {
            assert!(said.as_deref().is_some_and(|s| s.contains(pill)), "{at}: {said:?}");
        }
        // The alert leads on.
        let action = app.viewport_alert.as_ref().and_then(|a| a.action.as_ref().map(|(label, _)| label.as_str()));
        let wanted = match state {
            ObjectState::Lost => Some("Choose Again"),
            ObjectState::NotChosen if capture == Capture::Running => Some("Choose the Object"),
            _ => None,
        };
        assert_eq!(action, wanted, "{at}");
    }
    app.capture = Capture::Idle;
    // Without a stream the last word of the old one does not count.
    app.previewing = false;
    app.live_ai.reset();
    app.live_ai.publish_for_test(LivePhase::Tracking);
    assert_eq!(app.object_state(), ObjectState::NotChosen);
    assert!(card_text(&mut app).contains("Start Live Preview"));
    // Another stage's dialog: the setup that cannot do it.
    app.scan_config.color_texture = false;
    assert!(matches!(app.object_state(), ObjectState::Whole(_)));
    assert!(dock_text(&mut app).contains("AI Object will be off for this pass: colour is off for this scan"));
    app.shutdown();
}

/// A background warm-up that panicked is said on the card, the dock and the colour picture,
/// instead of "Getting the AI ready…" (the stuck flag) or "Looking for the object…" (that never
/// comes); while a new warm-up runs, "Getting the AI ready…" wins again.
#[test]
fn a_warm_up_that_panicked_is_said_until_a_new_one_runs() {
    let mut app = scanner();
    app.show_inset = true;
    asks_for_the_object(&mut app);
    // Chosen, and the worker waits for the AI's first answer (the review's scenario).
    app.previewing = false;
    app.capture = Capture::Running;
    app.live_ai.act(CLICK);
    app.live_ai.publish_for_test(LivePhase::NeedsClick);
    assert!(app.object_chosen());
    assert_eq!(app.object_state(), ObjectState::Finding, "without a failure, as before");
    // The warm-up panicked: the flag is clear, the failure is noted in plain words.
    let why = "AI Object could not be started: the model crashed".to_string();
    app.ai_engine.set_warm_up_state_for_tests(false, Some(why.clone()));
    assert_eq!(app.object_state(), ObjectState::Held(why.clone()));
    assert_eq!(app.object_phase_message(&LivePhase::NeedsClick).as_deref(), Some(why.as_str()));
    let text = dock_text(&mut app);
    assert!(text.contains("could not be started"), "dock: {text}");
    let text = card_text(&mut app);
    assert!(text.contains("could not be started"), "card: {text}");
    assert!(!text.contains("Getting the AI ready") && !text.contains("Looking for the object"), "card: {text}");
    let ctx = window();
    app.color_texture = Some(ctx.load_texture("colour", egui::ColorImage::filled([640, 512], egui::Color32::GRAY), TextureOptions::LINEAR));
    let text = view(&mut app, &ctx, 1440.0, 900.0);
    assert!(text.contains("could not be started"), "colour picture: {text}");
    // The same while the first answer is on its way (Locking).
    app.live_ai.publish_for_test(LivePhase::Locking);
    assert_eq!(app.object_state(), ObjectState::Held(why.clone()));
    assert_eq!(app.object_phase_message(&LivePhase::Locking).as_deref(), Some(why.as_str()));
    // While a new warm-up runs, the card says "Getting the AI ready…" again.
    app.ai_engine.set_warm_up_state_for_tests(true, None);
    app.live_ai.publish_for_test(LivePhase::NeedsClick);
    assert_eq!(app.object_state(), ObjectState::GettingReady);
    assert_eq!(app.object_phase_message(&LivePhase::NeedsClick).as_deref(), Some("Getting the AI ready…"));
    assert!(card_text(&mut app).contains("Getting the AI ready"));
    app.capture = Capture::Idle;
    app.shutdown();
}

/// Fault 1 of `docs/reports/2026-12-28-ai-panics.md`: after the panicking warm-up the worker's
/// helper loads the model itself (`with_live_segmenter_meta`); from then on the card, the dock
/// and the picture must not show the old failure although the AI works.
#[test]
fn a_load_by_the_worker_after_a_panicking_warm_up_clears_the_said_failure() {
    let mut app = scanner();
    app.show_inset = true;
    asks_for_the_object(&mut app);
    // Chosen, and the worker waits for the AI's first answer.
    app.previewing = false;
    app.capture = Capture::Running;
    app.live_ai.act(CLICK);
    app.live_ai.publish_for_test(LivePhase::NeedsClick);
    let why = "AI Object could not be started: the model crashed".to_string();
    app.ai_engine.set_warm_up_state_for_tests(false, Some(why.clone()));
    assert_eq!(app.object_state(), ObjectState::Held(why.clone()), "the panicking warm-up is said");
    // The worker's helper loads the model itself: the note is gone, and the card says what it
    // said before the warm-up ever panicked.
    app.ai_engine.load_live_slot_ok_for_tests();
    assert_eq!(app.ai_engine.live_warm_up_failure(), None, "the note survived the helper's load");
    assert_eq!(app.object_state(), ObjectState::Finding, "the stale failure is still shown");
    assert_eq!(app.object_phase_message(&LivePhase::NeedsClick).as_deref(), Some("Looking for the object…"));
    assert!(!dock_text(&mut app).contains("could not be started"), "dock still shows the old failure");
    app.capture = Capture::Idle;
    app.shutdown();
}

#[test]
fn the_alert_opens_the_picture_and_a_lost_object_is_still_looked_for() {
    let mut app = scanner();
    app.show_inset = true;
    asks_for_the_object(&mut app);
    app.previewing = false;
    app.capture = Capture::Running;
    app.live_ai.act(CLICK);
    app.live_ai.publish_for_test(LivePhase::Lost);
    let ctx = window();
    view(&mut app, &ctx, 1440.0, 900.0);
    let (_, button) = app.viewport_alert.as_ref().and_then(|a| a.action.clone()).expect("Choose Again");
    let at = button.center();
    view_frame(&mut app, &ctx, 1440.0, 900.0, vec![egui::Event::PointerMoved(at), press(at, egui::PointerButton::Primary, true)]);
    view_frame(&mut app, &ctx, 1440.0, 900.0, vec![press(at, egui::PointerButton::Primary, false)]);
    assert!(app.object_picture_open());
    assert!(app.object_chosen(), "until the next click the old object may still come back");
    app.capture = Capture::Idle;
    app.shutdown();
}

/// Choose Again on a lost object only opens the picture: it says so, and is not offered where it
/// would do nothing.
#[test]
fn choose_again_says_what_it_does_and_is_not_offered_where_it_does_nothing() {
    let mut app = scanner();
    asks_for_the_object(&mut app);
    app.previewing = false;
    app.capture = Capture::Running;
    app.live_ai.act(CLICK);
    app.live_ai.publish_for_test(LivePhase::Tracking);
    assert!(app.choose_again_tip().contains("Nothing is captured until then"));
    app.live_ai.publish_for_test(LivePhase::Lost);
    let tip = app.choose_again_tip();
    assert!(!tip.contains("Nothing is captured") && tip.contains("the lost object is captured again if it comes back"), "{tip}");

    assert!(!is_grey(&mut app, "Choose Again", card));
    click(&mut app, "Choose Again", card);
    assert!(app.object_picture_open() && app.object_chosen());
    assert!(is_grey(&mut app, "Choose Again", card), "the picture is open already");
    let ctx = window();
    app.color_texture = Some(ctx.load_texture("colour", egui::ColorImage::filled([640, 512], egui::Color32::GRAY), TextureOptions::LINEAR));
    let text = view(&mut app, &ctx, 1440.0, 900.0);
    assert!(text.contains("Object lost: mark it again") && text.contains("Done") && !text.contains("Choose Again"), "{text}");
    // Found again: now it forgets the object.
    app.live_ai.publish_for_test(LivePhase::Tracking);
    assert!(view(&mut app, &ctx, 1440.0, 900.0).contains("Choose Again") && !is_grey(&mut app, "Choose Again", card));
    click(&mut app, "Choose Again", card);
    assert!(!app.object_chosen());
    app.capture = Capture::Idle;
    app.shutdown();
}

/// Without the models too, a setup that cannot cut to the object captures everything.
#[test]
fn a_pass_that_is_captured_whole_says_so_also_without_the_models() {
    let mut app = scanner();
    app.ai_status = ai_not_installed();
    app.settings.live_ai_segment = true;
    app.sync_live_ai_setting();
    let said = |app: &mut ScanCraftApp| (card_text(app), dock_text(app));
    assert_eq!(app.object_state(), ObjectState::NoModels);
    let (card, dock) = said(&mut app);
    assert!(card.contains("Nothing is captured until the AI models are installed") && dock.contains("nothing is captured"), "{card} / {dock}");
    app.scan_config.color_texture = false;
    assert!(matches!(app.object_state(), ObjectState::Whole(_)));
    let (card, dock) = said(&mut app);
    assert!(card.contains("The next pass is captured whole · colour is off for this scan"), "{card}");
    assert!(dock.contains("AI Object will be off for this pass"), "{dock}");
    assert!(card.contains("The AI models are not installed"), "still said: {card}");
    for text in [card, dock] {
        assert!(!text.to_lowercase().contains("nothing is captured"), "{text}");
    }
    app.shutdown();
}

#[test]
fn the_scene_is_asked_only_where_the_object_may_be_turned_by_hand() {
    let mut app = pop4();
    asks_for_the_object(&mut app);
    for (light, turntable, shown) in [
        (LightSource::FullFieldHd, TurntableMode::HandheldFreeform, true),
        (LightSource::FullFieldHd, TurntableMode::TurntableContinuous, false),
        // Follows the object always: nothing to choose.
        (LightSource::HybridHd, TurntableMode::HandheldFreeform, false),
    ] {
        app.scan_config.light = light;
        app.scan_config.tracking = TrackingMode::Feature;
        app.scan_config.turntable_mode = turntable;
        let text = card_text(&mut app);
        assert_eq!(text.contains("Scene"), shown, "{light:?} {turntable:?}: {text}");
        assert!(!text.contains("Trim the object's edge"), "in the closed Details: {text}");
    }
    app.shutdown();
}

// ------------------------------------------------------------------------ what was left out

/// A capture in which the object is chosen, then lost for good; returns the pass.
fn capture_that_loses_the_object(app: &mut ScanCraftApp, ai: &fake::FakeBackend) -> u32 {
    app.settings.live_ai_segment = true;
    app.sync_live_ai_setting();
    app.start_scan();
    pump(app, LIMIT, "the capture", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    let held = |a: &ScanCraftApp| capture_of(a, id).lock().unwrap().record.total_frames().ai_held;
    pump(app, LIMIT, "frames before the click", &|a| held(a) >= 3);
    app.trigger_live_ai(CLICK);
    pump(app, LIMIT, "frames with the object", &|a| logged(a, id) >= 4);
    let before = held(app);
    let mut script = ai.script.lock().unwrap();
    let from = script.propagated;
    script.verdicts = (from..from + 2000).map(|n| (n, fake::Verdict::Lost)).collect();
    drop(script);
    pump(app, LIMIT, "frames without it", &|a| held(a) >= before + 8);
    id
}

fn stop(app: &mut ScanCraftApp, id: u32) {
    app.stop_scan();
    pump(app, LIMIT, "the stop", &|a| a.capture == Capture::Idle);
    settle_capture(app, id);
    pump(app, LIMIT, "a frame", &|_| true);
    app.poll_jobs();
}

#[test]
fn after_stop_the_status_and_the_strip_say_what_was_left_out_and_why() {
    let (mut app, ai) = on_scan(None);
    let id = capture_that_loses_the_object(&mut app, &ai);
    // Found again in the preview after it.
    ai.script.lock().unwrap().verdicts.clear();
    stop(&mut app, id);
    let segment = capture_of(&app, id).lock().unwrap().record.captures[0].clone();
    let reasons = segment.live_ai_summary.clone().unwrap().held_by_reason;
    assert!(app.status.starts_with("Capture stopped · ") && app.status.contains(&format!("{} frames left out: ", segment.frames.ai_held)), "{}", app.status);
    assert!(app.status.contains(&format!("{} while the object was lost", crate::app::only_object::frames_word(reasons.lost))), "{reasons:?}: {}", app.status);
    assert!(app.status.contains(&format!("{} before the object was found", crate::app::only_object::frames_word(reasons.needs_click))), "{reasons:?}: {}", app.status);
    let ctx = window();
    let strip = words(&frame(&ctx, (400.0, 900.0), vec![], &mut |ui| crate::ui_setup::pass_strip(&mut app, ui)));
    assert!(strip.contains(&format!("AI Object: {} frames left out", segment.frames.ai_held)) && strip.contains("while the object was lost"), "{strip}");
    // The card it stands on cuts lines that do not say otherwise: the reasons stand at the end.
    let card = frame(&ctx, (400.0, 900.0), vec![], &mut |ui| scancraft_ui::kit::scope(ui, |ui| crate::ui_setup::pass_strip(&mut app, ui)));
    let cut = card.shapes.iter().any(|c| cut_off(&c.shape, "AI Object: "));
    assert!(!cut, "{}", words(&card));
    // The next pass of the project goes on with the object.
    assert!(app.object_chosen() && app.same_object_as_last_pass());
    pump(&mut app, LIMIT, "the object in the preview after it", &|a| a.object_state() == ObjectState::Chosen);
    let text = once_it_says(&mut app, "Same object as the last pass", card_text);
    assert!(text.contains("Choose Again"), "{text}");
    once_it_says(&mut app, "Only the object · the same as in the last pass", dock_text);
    // Another status is never touched.
    app.say(Tone::Normal, "Deleted the mesh");
    app.poll_jobs();
    assert_eq!(app.status, "Deleted the mesh");
    app.shutdown();
}

#[test]
fn the_same_object_as_the_last_pass_needs_that_pass() {
    let mut app = scanner();
    app.choose_only_object(true);
    previewing(&mut app);
    app.trigger_live_ai(CLICK);
    // Paced (review finding): unpaced, the simulator free-runs and what the worker stores
    // depends on the load — this test failed in a busy run with its message lost. Paced by the
    // frames the worker has TAKEN, not by log rows: a frame the live AI holds writes no row
    // until the AI has answered a later picture, and that answer is collected on the later
    // frame, so a pace by rows would never send it (this test stalled that way). One frame
    // more than are taken, so none is dropped for a newer one at any load.
    let pace = MockPace::start(&app);
    app.start_scan();
    pump(&mut app, LIMIT, "the capture", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(&mut app, LIMIT, "frames", &|a| {
        let taken = received(a, id);
        if let Some(p) = &pace {
            p.go_on(taken, 1);
        }
        logged(a, id) >= 3
    });
    stop(&mut app, id);
    drop(pace);
    assert!(app.same_object_as_last_pass());
    let ways: [(&str, fn(&mut ScanCraftApp, u32)); 2] = [("Clear All", |app, _| app.clear_session()), ("Delete", |app, id| app.delete_pass(id))];
    for (way, remove) in ways {
        remove(&mut app, id);
        assert!(app.passes.is_empty(), "{way}: {}", app.status);
        assert!(app.object_chosen() && !app.same_object_as_last_pass(), "{way}");
        pump(&mut app, LIMIT, "the object in the preview", &|a| a.object_state() == ObjectState::Chosen);
        let card = once_it_says(&mut app, "Object chosen: press Start", card_text);
        let dock = once_it_says(&mut app, "Only the object · chosen", dock_text);
        assert!(!card.contains("the last pass") && !dock.contains("the last pass"), "{way}: {card} / {dock}");
        app.undo();
        assert!(app.same_object_as_last_pass(), "{way}: undo brings the pass back");
    }
    app.shutdown();
}

#[test]
fn a_pass_without_a_click_says_that_nothing_was_captured_and_why() {
    let (mut app, _) = on_scan(None);
    app.settings.live_ai_segment = true;
    app.sync_live_ai_setting();
    app.start_scan();
    pump(&mut app, LIMIT, "the capture", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(&mut app, LIMIT, "frames", &|a| capture_of(a, id).lock().unwrap().record.total_frames().ai_held >= 3);
    stop(&mut app, id);
    assert!(app.status.starts_with("Capture stopped · nothing captured: no object was chosen"), "{}", app.status);
    assert_eq!(app.tone, Tone::Warning);
    assert!(!app.same_object_as_last_pass());
    // With everything captured nothing was left out.
    app.choose_only_object(false);
    app.start_scan();
    pump(&mut app, LIMIT, "the second capture", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(&mut app, LIMIT, "frames", &|a| logged(a, id) >= 3);
    stop(&mut app, id);
    assert!(app.status.starts_with("Capture stopped · ") && !app.status.contains("left out"), "{}", app.status);
    assert_eq!(app.left_out_of_pass(id), None);
    app.shutdown();
}

// ------------------------------------------------------------------- the end of the choice

#[test]
fn the_object_is_forgotten_with_the_scanner_and_the_project_but_not_between_passes() {
    for end in ["disconnect", "new tab", "other tab"] {
        let mut app = scanner();
        app.choose_only_object(true);
        previewing(&mut app);
        app.trigger_live_ai(CLICK);
        assert!(app.object_chosen());
        match end {
            "disconnect" => app.disconnect(),
            "new tab" => app.new_tab(),
            _ => {
                app.new_tab();
                app.trigger_live_ai(CLICK);
                app.switch_tab(0);
            }
        }
        assert!(!app.object_chosen(), "{end}");
        assert!(app.settings.live_ai_segment, "{end}: the choice what to capture stays");
        app.shutdown();
    }
}

#[test]
fn a_disconnect_keeps_the_object_for_the_last_frames_of_the_running_capture() {
    let mut app = scanner();
    asks_for_the_object(&mut app);
    app.live_ai.act(CLICK);
    let workers = Arc::clone(&app.scan_workers);
    workers.begin(7);
    app.active_pass = Some(7);
    app.forget_chosen_object();
    assert!(!app.object_chosen(), "for the user it is gone");
    assert!(app.live_ai.holds_lock(), "the worker still cuts its last frames to it");
    app.step_only_object();
    assert!(app.live_ai.holds_lock());
    // Asked again meanwhile (another tab): it still waits.
    app.active_pass = None;
    app.forget_chosen_object();
    assert!(app.live_ai.holds_lock());
    workers.end(7);
    app.step_only_object();
    assert!(!app.live_ai.holds_lock());
    app.previewing = false;
    app.shutdown();
}

// ------------------------------------------------------------------------------- AI Models

fn installed(app: &mut ScanCraftApp) {
    app.spawn_engine_job("Downloading AI models", || JobResult::AiPackUpdated { ok: true, message: "AI models installed and checked".into(), status: ai_ready() });
}

#[test]
fn after_an_install_scan_goes_on_with_the_click_and_clean_with_its_tool() {
    let mut app = scanner();
    app.ai_status = ai_not_installed();
    app.press_ai_object();
    assert!(app.ai_pack_modal && !app.settings.live_ai_segment);
    installed(&mut app);
    // The dialog may be closed meanwhile.
    app.close_ai_models();
    finish_job(&mut app);
    assert!(app.settings.live_ai_segment && app.ai_mask_open && !app.ai_pack_modal, "{}", app.status);
    assert!(app.preview_starting || app.previewing);
    assert!(app.status.contains("choose the object in the picture"), "{}", app.status);
    previewing(&mut app);
    assert!(app.object_picture_open());
    app.choose_only_object(false);

    // Opened only to look at the models, given up, for the installer, or on another stage by now.
    for case in ["AI Models…", "closed before", "installer", "another stage"] {
        app.stage = Stage::Scan;
        app.open_ai_models((case != "AI Models…").then_some(Wanted::Scan));
        if case == "closed before" {
            app.close_ai_models();
        }
        app.stop_preview();
        app.stage = if case == "another stage" { Stage::Mesh } else { Stage::Scan };
        installed(&mut app);
        app.ai_startup_download = case == "installer";
        finish_job(&mut app);
        assert!(!app.settings.live_ai_segment, "{case}");
        assert!(app.status.contains("AI models installed"), "{case}: {}", app.status);
        app.close_ai_models();
    }
    app.shutdown();
}

/// The faster models are what a scan of only the object needs: their failure is not hidden behind
/// the good news.
#[test]
fn after_an_install_for_scan_missing_faster_models_are_still_said() {
    let mut app = scanner();
    for (what, error, faster, said) in [
        ("failed", Some("exit 6".to_string()), false, "the faster ones could not be downloaded"),
        ("not in the folder", None, false, "The faster models are missing"),
        ("all there", None, true, "AI models installed · choose the object in the picture"),
    ] {
        app.choose_only_object(false);
        app.ai_mask_open = false;
        app.ai_status = ai_not_installed();
        app.press_ai_object();
        assert!(app.ai_pack_modal, "{what}");
        let status = crate::ai_pack::AiPackStatus { live_models_error: error, live_models_ready: faster, ..ai_ready() };
        let (ok, message) = download_result_message(&status);
        app.spawn_engine_job("Downloading AI models", move || JobResult::AiPackUpdated { ok, message, status });
        finish_job(&mut app);
        assert!(app.settings.live_ai_segment && !app.ai_pack_modal, "{what}: it goes on: {}", app.status);
        assert!(app.status.contains(said), "{what}: {}", app.status);
        assert_eq!(app.tone == Tone::Warning, !faster, "{what}");
        // The preview starts without hiding it, and the card keeps saying it.
        previewing(&mut app);
        assert!(app.status.contains(said), "{what}: {}", app.status);
        assert_eq!(card_text(&mut app).contains("The faster models are missing"), !faster, "{what}");
    }
    app.shutdown();
}

#[test]
fn after_an_install_from_clean_the_dialog_makes_room_for_the_tool() {
    for wanted in [Some(Wanted::Clean), None] {
        let (mut app, finder) = super::ai_object_tests::clean_app(&[true, true]);
        app.ai_status = ai_not_installed();
        app.open_tool(Tool::AiSegment);
        assert!(app.ai_picking.is_none(), "it waits for the models");
        app.open_ai_models(wanted);
        installed(&mut app);
        finish_job(&mut app);
        assert_eq!(app.ai_pack_modal, wanted.is_none(), "a dialog opened to look at the models stays");
        assert!(app.ai_picking.is_some(), "the tool starts without another click");
        drop(finder);
    }
}

#[test]
fn an_install_stops_the_live_preview_for_itself_and_starts_it_again() {
    let mut app = scanner();
    app.start_preview();
    previewing(&mut app);
    app.run_ai_model_job(installed);
    assert!(!app.previewing && app.busy.is_some(), "the preview that runs by itself is in nobody's way: {}", app.status);
    finish_job(&mut app);
    previewing(&mut app);
    // A capture is not touched.
    app.previewing = false;
    app.capture = Capture::Running;
    assert_eq!(app.ai_models_blocked(), Some("Stop the capture first"));
    app.run_ai_model_job(|a| a.rebenchmark_live_ai());
    assert!(app.capture == Capture::Running && app.busy.is_none());
    app.capture = Capture::Idle;
    app.shutdown();
}

#[test]
fn both_cards_lead_to_the_models_and_removing_them_asks_first() {
    let mut app = scanner();
    app.ai_status.models_dir = std::env::temp_dir();
    click(&mut app, "AI Models…", card);
    assert!(app.ai_pack_modal);
    click(&mut app, "Remove", dialog);
    assert!(app.busy.is_none() && app.ai_object.scan.ask_remove, "nothing is deleted yet");
    let ctx = window();
    let mut text = String::new();
    for _ in 0..3 {
        text = words(&frame(&ctx, (900.0, 900.0), vec![], &mut |ui| dialog(&mut app, ui)));
    }
    assert!(text.contains("Remove AI Models") && text.contains("deleted from this PC") && text.contains("Your scans are not changed"), "{text}");
    click(&mut app, "Cancel", dialog);
    assert!(app.busy.is_none() && !app.ai_object.scan.ask_remove && app.ai_pack_modal);
    app.close_ai_models();
    // Clean's card.
    let (mut clean, _) = super::ai_object_tests::clean_app(&[true, true]);
    clean.open_tool(Tool::AiSegment);
    click(&mut clean, "AI Models…", crate::ui_ai::ai_segment_form);
    assert!(clean.ai_pack_modal && clean.tool == Some(Tool::AiSegment));
    app.shutdown();
}

#[test]
fn a_failed_model_job_says_so_in_plain_words_and_why_under_details() {
    let mut app = scanner();
    let raw = "ONNX Runtime 1.24.4: HTTP 503 from Hugging Face (512 px)";
    app.spawn_engine_job("Downloading AI models", move || JobResult::Failed(raw.into()));
    finish_job(&mut app);
    assert_eq!(app.status, "Downloading AI models failed · AI Models says why under Details");
    app.open_ai_models(None);
    let ctx = window();
    let shown = |app: &mut ScanCraftApp, ctx: &egui::Context| {
        frame(ctx, (900.0, 1200.0), vec![], &mut |ui| dialog(app, ui));
        words(&frame(ctx, (900.0, 1200.0), vec![], &mut |ui| dialog(app, ui)))
    };
    let text = shown(&mut app, &ctx);
    assert!(text.contains("the reason is under Details") && !text.contains("HTTP 503"), "{text}");
    // The next job starts clean.
    installed(&mut app);
    assert!(app.ai_object.scan.job_error.is_none());
    finish_job(&mut app);
    assert!(!shown(&mut app, &ctx).contains("the reason is under Details"));
    // Other jobs keep their own words.
    app.spawn_job("Merging", || JobResult::Failed("no passes".into()));
    finish_job(&mut app);
    assert_eq!(app.status, "no passes");
    app.shutdown();
}

#[test]
fn without_a_graphics_card_both_cards_say_what_to_expect() {
    let mut app = scanner();
    assert!(!card_text(&mut app).contains("graphics card"));
    app.ai_status.live_on_processor = true;
    let text = card_text(&mut app);
    assert!(text.contains("the AI runs on the processor") && text.contains("may capture nothing"), "{text}");
    app.ai_status.ready = false;
    assert!(!card_text(&mut app).contains("graphics card"), "not before the models are there");
    app.shutdown();
}

// ------------------------------------- F4 (2026-12-28): the choice switched during a pass

/// An app that records a simulated pass with the fake AI in lockstep, as
/// `ai_masked_pass_replays_identically` does. `on`: AI Object starts on.
fn switching_app(name: &str, on: bool) -> (std::path::PathBuf, std::path::PathBuf, ScanCraftApp) {
    let dir = temp_dir(name);
    let folder = dir.join("SwitchProj");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    app.record_simulator = true;
    app.min_free_to_record = (200 << 20, 100 << 20);
    simulator(&mut app, motion());
    app.live_ai = Arc::new(crate::worker::LiveAiState::with_backend(fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
    app.live_ai.set_lockstep(true);
    app.settings.live_ai_segment = on;
    app.sync_live_ai_setting();
    app.scan_config.color_texture = true;
    (dir, folder, app)
}

/// The frames of the pass held for the AI so far.
fn held(app: &ScanCraftApp, id: u32) -> u64 {
    capture_of(app, id).lock().unwrap().record.total_frames().ai_held
}

/// The `live_mask_switches` of the saved capture record's first session, as `(device ms, on)`.
/// Read as plain JSON: on a build without the field the key lands in `other` and the replay
/// ignores it — the old behaviour these tests pin down.
fn saved_switches(folder: &std::path::Path, id: u32) -> Vec<(u64, bool)> {
    let bytes = std::fs::read(folder.join(scancraft_io::capture::capture_path(id))).unwrap();
    let v: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
    v["captures"][0]["live_mask_switches"].as_array().map_or_else(Vec::new, |a| {
        a.iter().map(|e| (e[0].as_u64().unwrap(), e[1].as_bool().unwrap())).collect()
    })
}

/// The live pass's fused points (`fused_points` waits for the background fusion, as the
/// replay's tracker does).
fn live_points(app: &ScanCraftApp, id: u32) -> usize {
    app.passes.iter().find(|p| p.id == id).unwrap().tracker.lock().unwrap().fused_points().len()
}

/// Stops the capture, saves the project and replays the pass exactly (`ReplayFrames::Logged`);
/// the live row and point counts are read once the worker has ended.
fn stop_save_replay(app: &mut ScanCraftApp, folder: &std::path::Path, id: u32) -> (usize, usize, crate::replay::PassReplay) {
    app.stop_scan();
    pump(app, LIMIT, "capture stopped", &|a| a.capture == Capture::Idle);
    settle_capture(app, id);
    let live_rows = logged(app, id);
    let live_pts = live_points(app, id);
    app.save_project(folder.to_path_buf());
    wait_for_jobs(app, Duration::from_secs(300));
    release(app);
    let r = crate::replay::replay_pass(folder, id, crate::replay::ReplayFrames::Logged).unwrap();
    (live_rows, live_pts, r)
}

/// The exact-replay checks every switch test makes: every logged row replayed, none missing,
/// the poses the live ones, and as many points fused.
fn check_exact_replay(live_rows: usize, live_pts: usize, r: &crate::replay::PassReplay) {
    assert!(r.ai_masked_sessions.is_empty(), "live_mask.bin recorded so the replay is masked: {:?}", r.ai_masked_sessions);
    let c = r.comparison.expect("comparison available");
    assert_eq!((r.rows.len(), r.missing), (live_rows, 0), "{:?}", r.skipped);
    assert!(c.max_translation_mm < 0.05 && c.max_rotation_deg < 0.01 && c.state_differs == 0, "{c:?}");
    assert_eq!(r.tracker.fused_points().len(), live_pts, "the replay fused the live pass's points: {:?}", r.skipped);
}

#[test]
fn switching_to_only_the_object_mid_pass_replays_the_frames_before_it_unmasked() {
    // Everything, then Only the Object with a click: the frames before the switch have no gate
    // and no earlier mask. They were captured whole and must replay whole.
    let (dir, folder, mut app) = switching_app("switch-on", false);
    app.start_scan();
    pump(&mut app, LIMIT, "capture running", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(&mut app, LIMIT, "unmasked frames tracked", &|a| logged(a, id) >= 5);
    assert_eq!(app.object_choice_fixed(), None, "Full-field HD allows the switch mid-pass");
    app.choose_only_object(true);
    pump(&mut app, LIMIT, "frames held for the click", &|a| held(a, id) >= 2);
    app.trigger_live_ai(CLICK);
    pump(&mut app, LIMIT, "masked frames tracked", &|a| logged(a, id) >= 10);
    let (live_rows, live_pts, r) = stop_save_replay(&mut app, &folder, id);
    check_exact_replay(live_rows, live_pts, &r);
    let switches = saved_switches(&folder, id);
    assert_eq!(switches.len(), 1, "one switch recorded: {switches:?}");
    assert!(switches[0].1, "switched on: {switches:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn switching_back_to_everything_mid_pass_replays_the_frames_after_it_unmasked() {
    // Only the Object with a click, then Everything: the frames after the switch have no gate but
    // an earlier mask. They were captured whole and must replay whole, not cut with the old mask.
    let (dir, folder, mut app) = switching_app("switch-off", true);
    app.start_scan();
    pump(&mut app, LIMIT, "capture running", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(&mut app, LIMIT, "frames held for the click", &|a| held(a, id) >= 2);
    app.trigger_live_ai(CLICK);
    pump(&mut app, LIMIT, "masked frames tracked", &|a| logged(a, id) >= 5);
    let masked_pts = live_points(&app, id);
    assert_eq!(app.object_choice_fixed(), None, "Full-field HD allows the switch mid-pass");
    app.choose_only_object(false);
    pump(&mut app, LIMIT, "unmasked frames tracked again", &|a| logged(a, id) >= 10);
    let (live_rows, live_pts, r) = stop_save_replay(&mut app, &folder, id);
    assert!(live_pts > masked_pts, "the frames after the switch brought points outside the mask: {masked_pts} -> {live_pts}");
    check_exact_replay(live_rows, live_pts, &r);
    let switches = saved_switches(&folder, id);
    assert_eq!(switches.len(), 1, "one switch recorded: {switches:?}");
    assert!(!switches[0].1, "switched off: {switches:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn switching_off_and_on_again_mid_pass_replays_each_stretch_as_it_was_captured() {
    // On with a click, off, on again with a new click: the off stretch was captured whole, and
    // after the second switch to on the live worker dropped its mask and held until the new click.
    let (dir, folder, mut app) = switching_app("switch-on-off-on", true);
    app.start_scan();
    pump(&mut app, LIMIT, "capture running", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(&mut app, LIMIT, "frames held for the click", &|a| held(a, id) >= 2);
    app.trigger_live_ai(CLICK);
    pump(&mut app, LIMIT, "masked frames tracked", &|a| logged(a, id) >= 4);
    app.choose_only_object(false);
    pump(&mut app, LIMIT, "unmasked frames tracked", &|a| logged(a, id) >= 8);
    app.choose_only_object(true);
    let held_before = held(&app, id);
    pump(&mut app, LIMIT, "frames held after the second switch", &|a| held(a, id) >= held_before + 2);
    app.trigger_live_ai(CLICK);
    pump(&mut app, LIMIT, "masked frames tracked again", &|a| logged(a, id) >= 12);
    let (live_rows, live_pts, r) = stop_save_replay(&mut app, &folder, id);
    check_exact_replay(live_rows, live_pts, &r);
    let switches = saved_switches(&folder, id);
    assert_eq!(switches.len(), 2, "two switches recorded: {switches:?}");
    assert!(!switches[0].1 && switches[1].1, "off, then on: {switches:?}");
    assert!(switches[0].0 < switches[1].0, "in order: {switches:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn track_again_after_switching_to_only_the_object_without_a_click_keeps_the_earlier_points() {
    // Everything, then Only the Object with no click before Stop: the live pass holds the later
    // frames and keeps the earlier points. Track Again must find those points too, not none.
    let (dir, _folder, mut app) = switching_app("switch-no-click", false);
    app.start_scan();
    pump(&mut app, LIMIT, "capture running", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(&mut app, LIMIT, "unmasked frames tracked", &|a| logged(a, id) >= 5);
    let before = live_points(&app, id);
    assert!(before > 0, "the pass fused points before the switch");
    assert_eq!(app.object_choice_fixed(), None, "Full-field HD allows the switch mid-pass");
    app.choose_only_object(true);
    pump(&mut app, LIMIT, "frames held without a click", &|a| held(a, id) >= 3);
    app.stop_scan();
    pump(&mut app, LIMIT, "capture stopped", &|a| a.capture == Capture::Idle);
    settle_capture(&mut app, id);
    recorded(&app, id);
    app.open_track_again(id);
    assert!(app.track_again.is_some(), "the card opens: {}", app.status);
    app.run_track_again();
    wait_for_jobs(&mut app, Duration::from_secs(300));
    assert!(app.track_again_waits(), "a result waits: {}", app.status);
    let points = app.track_again.as_ref().unwrap().proposal.as_ref().unwrap().result.points.len();
    assert!(points >= before, "Track Again found the points from before the switch, not 0: {points} < {before}");
    app.reject_tracked();
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_pass_without_a_switch_records_no_live_mask_switches() {
    // Everything throughout, and Only the Object throughout: neither writes the field, so their
    // records stay as they were and a build without the field reads them as before.
    for (name, on) in [("switch-guard-off", false), ("switch-guard-on", true)] {
        let (dir, folder, mut app) = switching_app(name, on);
        app.start_scan();
        pump(&mut app, LIMIT, "capture running", &|a| a.capture == Capture::Running);
        let id = app.active_pass.unwrap();
        if on {
            pump(&mut app, LIMIT, "frames held for the click", &|a| held(a, id) >= 2);
            app.trigger_live_ai(CLICK);
        }
        pump(&mut app, LIMIT, "frames tracked", &|a| logged(a, id) >= 5);
        let (live_rows, _, r) = stop_save_replay(&mut app, &folder, id);
        assert_eq!((r.rows.len(), r.missing), (live_rows, 0), "{name}: {:?}", r.skipped);
        assert!(saved_switches(&folder, id).is_empty(), "{name}: no switch recorded");
        // The key is not written at all, not written as an empty list.
        let bytes = std::fs::read(folder.join(scancraft_io::capture::capture_path(id))).unwrap();
        let v: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert!(v["captures"][0].get("live_mask_switches").is_none(), "{name}: the key is not written");
        let _ = std::fs::remove_dir_all(&dir);
    }
}

#[test]
fn a_switch_during_a_pass_is_recorded_at_the_first_frame_of_the_new_state() {
    // Everything, then Only the Object (held, no click), then Everything again: the record names
    // each switch with the device time of the first frame processed in the new state.
    let (dir, folder, mut app) = switching_app("switch-record", false);
    app.start_scan();
    pump(&mut app, LIMIT, "capture running", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    pump(&mut app, LIMIT, "unmasked frames tracked", &|a| logged(a, id) >= 5);
    app.choose_only_object(true);
    pump(&mut app, LIMIT, "frames held after the switch", &|a| held(a, id) >= 2);
    app.choose_only_object(false);
    pump(&mut app, LIMIT, "unmasked frames tracked again", &|a| logged(a, id) >= 8);
    let row_times: Vec<u64> = capture_of(&app, id).lock().unwrap().rows.iter().map(|r| r.device_ms).collect();
    let (_, _, _r) = stop_save_replay(&mut app, &folder, id);
    let switches = saved_switches(&folder, id);
    assert_eq!(switches.len(), 2, "two switches recorded: {switches:?}");
    let ((t_on, on), (t_off, off)) = (switches[0], switches[1]);
    assert!(on && !off, "on, then off: {switches:?}");
    assert!(t_on < t_off, "in order: {switches:?}");
    // The first frame processed in the "on" state was held (no click): no row in [t_on, t_off).
    // The first frame processed back in the "off" state was tracked: its row is at t_off.
    assert!(row_times.iter().all(|&t| t < t_on || t >= t_off), "no row while held: {switches:?} vs {row_times:?}");
    assert!(row_times.contains(&t_off), "the first frame back was tracked at t_off: {switches:?} vs {row_times:?}");
    let _ = std::fs::remove_dir_all(&dir);
}
