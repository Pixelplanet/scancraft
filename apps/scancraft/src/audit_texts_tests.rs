// Tests of the second part of the audit fixes (docs/reports/2026-12-23-audit-user.md, ranks 4 to
// 14): what cards, hints and messages say, and which settings a scan starts with. Included by
// `audit_tests.rs`.

/// Runs `draw` in a headless window and returns the texts it paints.
fn painted(app: &mut ScanCraftApp, draw: impl Fn(&mut ScanCraftApp, &mut egui::Ui)) -> Vec<String> {
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let mut out = Vec::new();
    for _ in 0..2 {
        out = shape_texts(&crate::test_frame::run_ui(&ctx, screen(0.0, Vec::new()), |ui| draw(app, ui)));
    }
    out
}

fn screen(time: f64, events: Vec<egui::Event>) -> egui::RawInput {
    let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(420.0, 2000.0));
    egui::RawInput { screen_rect: Some(rect), time: Some(time), events, ..Default::default() }
}

/// Where the text `label` was painted.
fn text_at(out: &egui::FullOutput, label: &str) -> Option<egui::Pos2> {
    fn find(shape: &egui::Shape, label: &str) -> Option<egui::Pos2> {
        match shape {
            egui::Shape::Text(t) if t.galley.text() == label => Some(t.pos + t.galley.rect.center().to_vec2()),
            egui::Shape::Vec(v) => v.iter().find_map(|s| find(s, label)),
            _ => None,
        }
    }
    out.shapes.iter().find_map(|c| find(&c.shape, label))
}

/// What the tooltip says when the mouse rests on the text `label` that `draw` paints.
fn tooltip(app: &mut ScanCraftApp, label: &str, draw: impl Fn(&mut ScanCraftApp, &mut egui::Ui)) -> String {
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let mut frame = |time: f64, events: Vec<egui::Event>| crate::test_frame::run_ui(&ctx, screen(time, events), |ui| draw(app, ui));
    frame(0.0, Vec::new());
    let before = frame(0.1, Vec::new());
    let shown = shape_texts(&before);
    let at = text_at(&before, label).unwrap_or_else(|| panic!("{label:?} is not drawn: {shown:?}"));
    frame(0.2, vec![egui::Event::PointerMoved(at)]);
    let mut texts = Vec::new();
    for step in 0..8 {
        texts = shape_texts(&frame(1.0 + 0.5 * step as f64, Vec::new()));
    }
    for t in &shown {
        if let Some(i) = texts.iter().position(|x| x == t) {
            texts.remove(i);
        }
    }
    texts.join(" | ")
}

/// Opens a `kit::section` that starts closed.
fn details_open(ui: &egui::Ui, id: &str) {
    let id = ui.make_persistent_id(id);
    ui.ctx().data_mut(|d| d.insert_persisted(id, true));
}

fn card(app: &mut ScanCraftApp, tool: Tool) -> String {
    painted(app, |app, ui| crate::ui_panels::tool_form_for_test(app, ui, tool)).join(" | ")
}

// ------------------------------------------------------------------ rank 4: Make Solid's input

/// A marker on the block's top as a pass lists it.
fn top_marker() -> PassMarker {
    PassMarker { centre: Vec3::new(0.0, 0.0, 40.0), normal: Some(Vec3::Z), radius_mm: Some(3.0), matched: true }
}

#[test]
fn make_solid_names_the_passes_it_takes_and_leaves_out() {
    let mut app = app();
    add_fixed_pass(&mut app, 1, spherical_cap(), Transform::default());
    add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
    app.passes[1].meta.alignment = AlignState::Unaligned;
    show_only(&mut app, &[2]);
    // The view shows Scan 2; the solid is made of the hidden Scan 1.
    let text = card(&mut app, Tool::MakeSolid);
    assert!(text.contains("Input | Scan 1 (hidden) |"), "{text}");
    assert!(text.contains("Left out: Scan 2 (not aligned)"), "{text}");
    add_fixed_pass(&mut app, 3, table_and_block(), Transform::default());
    app.set_included(3, false);
    let text = card(&mut app, Tool::MakeSolid);
    assert!(text.contains("Left out: Scan 2 (not aligned), Scan 3 (left out of Merge)"), "{text}");
    // So does the status line of the result.
    app.settings.whole_scene = true;
    app.settings.solid_cell_mm = 0.6;
    run(&mut app, Tool::MakeSolid);
    assert!(app.status.starts_with("Solid of") && app.status.contains("Left out: Scan 2 (not aligned)"), "{}", app.status);
    // Every pass goes in and none is shown (after Merge): only the names.
    let mut app = three_sizes();
    app.passes[2].meta.alignment = AlignState::aligned(AlignMethod::Auto, None);
    show_only(&mut app, &[]);
    let text = card(&mut app, Tool::MakeSolid);
    assert!(text.contains("Input | Scan 1, Scan 2, Scan 3 |") && !text.contains("Left out"), "{text}");
}

#[test]
fn make_solid_says_that_the_cleaning_of_the_merged_model_is_not_used() {
    let dir = temp_dir("solid-cleaned");
    let warning = "The merged model was cleaned, but Make Solid uses the passes";
    let mut app = merged_and_meshed(&[]);
    let text = card(&mut app, Tool::MakeSolid);
    assert!(!text.contains(warning), "nothing was cleaned: {text}");
    let mut cloud = (*app.merged.as_ref().unwrap().layer.cloud).clone();
    cloud.points.truncate(500);
    app.apply_cleaned(Vec::new(), Some(cloud));
    let text = card(&mut app, Tool::MakeSolid);
    assert!(text.contains(warning), "{text}");
    // Also when the project is opened again.
    save_to(&mut app, &dir.join("Part"));
    release(&mut app);
    let mut again = opened(&dir.join("Part"));
    let text = card(&mut again, Tool::MakeSolid);
    assert!(text.contains(warning), "{text}");
    release(&mut again);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn reconstruct_removes_no_marker_sites_of_another_frame() {
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.passes[0].markers = vec![top_marker()];
    add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
    app.settings.whole_scene = true;
    app.settings.mc_cell_mm = 3.0;
    app.settings.mesh_auto_smooth = 0;
    app.settings.mesh_remove_markers = true;
    // Aligned: the listed marker is offered and removed.
    show_only(&mut app, &[1, 2]);
    assert!(card(&mut app, Tool::Reconstruct).contains("Remove marker stickers"));
    run(&mut app, Tool::Reconstruct);
    assert!(app.status.contains("1 marker removed"), "{}", app.status);
    // Scan 2 lies in a frame of its own: Scan 1's marker is no place on it.
    app.undo();
    app.passes[1].meta.alignment = AlignState::Unaligned;
    show_only(&mut app, &[2]);
    run(&mut app, Tool::Reconstruct);
    assert!(app.status.starts_with("Reconstructed") && !app.status.contains("removed"), "a site of another pass was cut: {}", app.status);
    show_only(&mut app, &[2]);
    let text = card(&mut app, Tool::Reconstruct);
    assert!(!text.contains("Remove marker stickers"), "{text}");
}

// ------------------------------------------------------------------ rank 5: the depth window

fn pick_light(app: &mut ScanCraftApp, light: scancraft_driver::LightSource) {
    app.choose_mode(crate::scan_modes::Field::Light, Choice { light, ..app.mode_choice() });
    assert_eq!(app.scan_config.light, light);
}

fn window(app: &ScanCraftApp) -> (f32, f32) {
    (app.settings.min_mm, app.settings.max_mm)
}

#[test]
fn an_untouched_depth_window_follows_the_scan_mode_and_says_so() {
    use scancraft_driver::LightSource::{CrossLines, FullFieldHd, VcselRapid};
    let mut app = pop4_app();
    pick_light(&mut app, CrossLines);
    assert_eq!(window(&app), (200.0, 350.0));
    pick_light(&mut app, VcselRapid);
    assert_eq!(window(&app), (200.0, 600.0), "Cross Lines' window cuts what VCSEL Rapid sees beyond 350 mm");
    let notice = app.setup_notice.clone().expect("it is said").text;
    assert!(notice.contains("Depth window set to 200–600 mm for VCSEL Rapid."), "{notice}");
    // Also when the user's exposure is kept.
    pick_light(&mut app, CrossLines);
    app.change_camera(scancraft_driver::DeviceParam::DepthExposure(4321));
    pick_light(&mut app, FullFieldHd);
    assert_eq!((window(&app), app.scan_config.depth_exposure_us), ((250.0, 500.0), 4321));
    let notice = app.setup_notice.clone().expect("it is said").text;
    assert!(notice.contains("Exposure kept") && notice.contains("Depth window set to 250–500 mm for Full-field HD."), "{notice}");
    // A window the user set stays where the new mode can use it.
    app.settings.min_mm = 260.0;
    app.settings.max_mm = 420.0;
    pick_light(&mut app, VcselRapid);
    assert_eq!(window(&app), (260.0, 420.0));
    assert!(app.setup_notice.as_ref().is_none_or(|n| !n.text.contains("Depth window")), "{:?}", app.setup_notice);
}

#[test]
fn a_new_pass_with_the_same_settings_takes_window_and_exposure_from_the_pass() {
    use scancraft_driver::{DeviceParam, LightSource};
    let last = |app: &ScanCraftApp, id: u32| {
        let p = app.passes.iter().find(|p| p.id == id).unwrap();
        let log = p.meta.capture.as_ref().unwrap().lock().unwrap();
        let c = log.record.captures.last().unwrap();
        let mm = |f: &str| c.settings[f].as_f64().unwrap();
        (c.scan_config["light"].clone(), mm("min_mm"), mm("max_mm"), c.scan_config["depth_exposure_us"].clone(), c.scan_config["depth_gain"].clone(), c.scan_config["camera_override"].clone())
    };
    let mut app = pop4_app();
    app.change_camera(DeviceParam::DepthExposure(2500));
    app.settings.max_mm = 480.0;
    let plain = plain();
    let first = capture_pass(&mut app, plain, 3);
    // The user looks at another mode and goes on with the strip's button.
    pick_light(&mut app, LightSource::CrossLines);
    app.apply_preset();
    app.change_camera(DeviceParam::DepthGain(7));
    app.new_pass_same_settings();
    pump(&mut app, Duration::from_secs(60), "the new pass", &|a| a.capture == Capture::Running);
    let second = app.active_pass.unwrap();
    assert_ne!(first, second);
    assert_eq!(last(&app, second), last(&app, first), "the new pass runs with other settings than the first");
    // What the user changes while a pass runs is the pass's too.
    app.change_camera(DeviceParam::DepthExposure(3700));
    pump(&mut app, Duration::from_secs(60), "frames", &|a| logged(a, second) >= 3);
    app.stop_scan();
    pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
    settle_capture(&mut app, second);
    let gain = app.scan_config.depth_gain;
    pick_light(&mut app, LightSource::CrossLines);
    app.change_camera(DeviceParam::DepthExposure(900));
    app.new_pass_other_settings();
    assert_eq!((app.scan_config.light, app.scan_config.depth_exposure_us, app.scan_config.depth_gain, window(&app)), (LightSource::FullFieldHd, 3700, gain, (250.0, 480.0)));
    app.shutdown();
}

#[test]
fn continue_says_which_settings_come_from_the_setup() {
    let mut app = pop4_app();
    add_pass(&mut app, 1, AlignState::Reference);
    app.passes[0].meta.scan_config = plain();
    app.selection = Some(Node::Pass(1));
    pick_light(&mut app, scancraft_driver::LightSource::VcselRapid);
    let tip = tooltip(&mut app, "Continue Pass", |app, ui| crate::ui_panels::selection_for_test(app, ui));
    assert!(tip.contains("Runs on this pass's scan mode, tracking, object, motion and detail"), "{tip}");
    assert!(tip.contains("exposure and depth window come from the setup"), "{tip}");
}

/// What a start sends (the scan settings given to the driver, and the depth window of the scan
/// worker) for a user who picks a mode and changes nothing else, for every combination of scan
/// mode, tracking and object, and on the way from every scan mode to every other.
fn start_settings() -> Vec<String> {
    let modes = scancraft_driver_revopoint::modes::pop4_modes();
    let line = |app: &ScanCraftApp, from: &str| {
        let c = app.capture_config();
        let w = app.worker_config(c.accuracy.point_pitch_mm());
        format!(
            "{from}{:?} {:?} {:?}: {} us gain {} kept {} · laser {} {:?} · {:?} {:?} colour {} · {:.0}-{:.0} mm",
            c.light, c.tracking, c.object, c.depth_exposure_us, c.depth_gain, c.camera_override, c.laser_power, c.laser_exposure_us, c.turntable_mode, c.accuracy, c.color_texture, w.min_mm, w.max_mm
        )
    };
    let mut choices = Vec::new();
    for (light, _) in &modes.light_sources {
        for (tracking, _) in &modes.tracking_modes {
            for (object, _) in &modes.object_types {
                if modes.can_scan(*light, *tracking, *object) {
                    choices.push(Choice { light: *light, tracking: *tracking, object: *object });
                }
            }
        }
    }
    let mut app = pop4_app();
    let start = app.mode_choice();
    let window = (app.settings.min_mm, app.settings.max_mm);
    let config = app.scan_config.clone();
    let reset = |app: &mut ScanCraftApp| {
        app.scan_config = config.clone();
        (app.settings.min_mm, app.settings.max_mm) = window;
    };
    let mut out = vec![line(&app, "connected: ")];
    assert_eq!(app.mode_choice(), start);
    for c in &choices {
        reset(&mut app);
        app.set_mode_choice(*c);
        out.push(line(&app, ""));
    }
    let mut lights: Vec<Choice> = Vec::new();
    for c in &choices {
        if !lights.iter().any(|l| l.light == c.light) {
            lights.push(*c);
        }
    }
    for from in &lights {
        for to in lights.iter().filter(|to| to.light != from.light) {
            reset(&mut app);
            app.set_mode_choice(*from);
            app.set_mode_choice(*to);
            out.push(line(&app, &format!("{:?} -> ", from.light)));
        }
    }
    out
}

/// The settings above as they were before these fixes (`audit_start_settings.txt`), but for the
/// depth window that now follows the mode (rank 5).
#[test]
fn a_user_who_changes_nothing_scans_with_the_same_settings_as_before() {
    let now = start_settings();
    if let Some(file) = std::env::var_os("SCANCRAFT_START_SETTINGS") {
        std::fs::write(file, now.join("\n") + "\n").unwrap();
    }
    let before: Vec<&str> = include_str!("audit_start_settings.txt").lines().collect();
    assert_eq!(now.len(), before.len());
    let changed: Vec<String> = before.iter().zip(&now).filter(|(b, n)| *b != n).map(|(b, n)| format!("{b} => {}", n.rsplit(" · ").next().unwrap())).collect();
    let same_but_window = before.iter().zip(&now).all(|(b, n)| b.rsplit_once(" · ").unwrap().0 == n.rsplit_once(" · ").unwrap().0);
    assert!(same_but_window, "{changed:#?}");
    // VCSEL Rapid used to keep the window of the mode before it.
    assert!(changed.iter().all(|c| c.contains("VcselRapid ") && c.ends_with(" => 200-600 mm")), "{changed:#?}");
    assert_eq!(changed.len(), 11, "{changed:#?}");
}

// ------------------------------------------------------------------ rank 6: the point limit

/// The limit is of the running pass alone, and only of its live view: Stop gives every point.
#[test]
fn the_point_limit_counts_the_running_pass_and_costs_it_no_point() {
    let mut app = pop4_app();
    let earlier: Vec<Point3D> = (0..8).flat_map(|_| table_and_block()).collect();
    add_fixed_pass(&mut app, 1, earlier, Transform::default());
    app.next_pass_id = 2;
    app.settings.point_budget = 60_000;
    assert!(app.passes[0].layer.len() > app.settings.point_budget, "the earlier pass alone is over the limit");
    app.scan_config.turntable_mode = plain().turntable_mode;
    app.start_scan();
    pump(&mut app, Duration::from_secs(60), "the capture to start", &|a| a.capture == Capture::Running);
    let id = app.active_pass.unwrap();
    let shown = |a: &ScanCraftApp| a.passes.iter().find(|p| p.id == id).map_or(0, |p| p.layer.len());
    pump(&mut app, Duration::from_secs(120), "the limit", &|a| a.budget_reached);
    let live = shown(&app);
    assert!(live > 0 && live <= 60_000, "earlier passes use up the live view of the new one: {live} points shown");
    assert_eq!(app.status, "Live view full at 60,000 points · the capture goes on, Stop shows every point");
    pump(&mut app, Duration::from_secs(120), "frames", &|a| logged(a, id) >= 8);
    app.stop_scan();
    pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
    settle_capture(&mut app, id);
    assert!(shown(&app) > 60_000, "every point after Stop: {}", shown(&app));
    app.setup_more_open = true;
    app.open_setup();
    let text = setup_dialog(&mut app);
    assert!(text.contains("Points shown live per pass; the pass keeps all."), "{text}");
    app.shutdown();
}

/// Every text of the Scan Setup dialog, its lower part scrolled into view as well.
fn setup_dialog(app: &mut ScanCraftApp) -> String {
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let size = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 2400.0));
    let mut texts = Vec::new();
    for scroll in [None, None, None, None, Some(200.0), Some(400.0), Some(600.0), Some(800.0)] {
        app.setup_scroll = scroll;
        let input = egui::RawInput { screen_rect: Some(size), ..Default::default() };
        texts.extend(shape_texts(&crate::test_frame::run_ui(&ctx, input, |ui| crate::ui_setup::scan_setup_modal(app, &ui.ctx().clone()))));
    }
    texts.join(" | ")
}

// ------------------------------------------------------------------ rank 7: moved passes

/// With a merged model and no mesh, every way to move or scale a pass deletes the model with a
/// message, and Undo brings it back (with a mesh: `a_moved_or_scaled_pass_says_…`).
#[test]
fn moving_or_scaling_a_pass_says_that_it_deletes_the_merged_model() {
    let quality = Quality { overlap: 0.5, rmse_mm: 0.2, visibility_conflict: 0.0, inliers: 1000, ..Quality::NONE };
    type Change = fn(&mut ScanCraftApp, Quality);
    fn shifted() -> Transform { scancraft_align::rigid(glam::Quat::IDENTITY, glam::Vec3::new(5.0, 0.0, 0.0)) }
    let changes: [(&str, Change); 4] = [
        ("Scan 2 was moved", |a, _| a.reset_alignment(2)),
        ("Scan 2 was aligned", |a, quality| {
            let g = a.generation();
            a.align_preview = Some(AlignPreview { pass: 2, method: AlignMethod::Auto, alignment: Alignment { transform: shifted(), quality }, check: None, placements: Vec::new(), shown: 0, hand: None, layer: CloudLayer::new(PointCloud::new(), g) });
            a.accept_preview();
        }),
        ("The alignment changed", |a, quality| {
            let refined = RefineOutcome { poses: vec![(2, shifted())], edges: Vec::new(), qualities: vec![(2, quality)], seconds: 0.0 };
            a.poses_preview = Some(crate::app::PosesPreview { proposal: crate::app::Proposal::Refine(Box::new(refined)), layers: Vec::new() });
            a.accept_poses();
        }),
        ("Scan 2 was scaled", |a, _| a.scale_pass(2, 2.0)),
    ];
    for (reason, change) in changes {
        let mut app = merged_and_meshed(&[]);
        app.mesh = None;
        change(&mut app, quality.clone());
        wait_for_jobs(&mut app, Duration::from_secs(60));
        assert_eq!(results(&app), (false, false), "{reason}: {}", app.status);
        let toast = app.current_toast().unwrap_or_default().to_string();
        assert!(toast.contains(&format!("{reason}: deleted the merged model, which no longer matches. Undo restores it.")), "{toast}");
        app.undo();
        assert_eq!(results(&app), (true, false));
    }
}

// ------------------------------------------------------------------ rank 8: export files

#[test]
fn a_point_cloud_and_a_mesh_have_their_own_file_names() {
    let mut app = with_results();
    app.project.name = "Bracket".into();
    app.set_export_format(ExportFormat::PlyMesh);
    app.refresh_export_defaults();
    let mesh = app.export_target();
    app.settings.export_format_chosen = true;
    app.set_export_format(ExportFormat::PlyCloud);
    app.refresh_export_defaults();
    let cloud = app.export_target();
    assert_ne!(cloud, mesh, "the second export replaces the first");
    assert_eq!((cloud.file_name().unwrap().to_str(), mesh.file_name().unwrap().to_str()), (Some("Bracket points.ply"), Some("Bracket.ply")));
}

#[test]
fn the_export_card_says_when_it_replaces_a_file() {
    let dir = temp_dir("export-replaces");
    let mut app = with_results();
    app.settings.export_format_chosen = true;
    app.set_export_format(ExportFormat::PlyCloud);
    app.settings.export_path = dir.join("cloud.ply").display().to_string();
    app.settings.export_path_chosen = true;
    let tool = Tool::Export(ExportFormat::PlyCloud);
    let text = card(&mut app, tool);
    assert!(!text.contains("Replaces"), "{text}");
    app.run_tool(tool);
    finish_job(&mut app);
    assert!(dir.join("cloud.ply").exists(), "{}", app.status);
    let text = card(&mut app, tool);
    assert!(text.contains("Replaces the existing file"), "{text}");
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------------------------------------ ranks 9 and 11: hints

/// The viewport's message and the status bar's tracking text.
fn hints(app: &ScanCraftApp) -> String {
    let pill = match crate::ui_viewport::viewport_notice(app, &scancraft_ui::Tokens::get()) {
        Some(crate::ui_viewport::Notice::Alert(_, text) | crate::ui_viewport::Notice::Pill(_, text)) => text,
        None => String::new(),
    };
    format!("{pill} | {}", crate::ui_shell::status_tracking_text_for_test(app))
}

/// A capture of pass 1 (scan mode `light`, tracking `tracking`) runs; the card shows another mode.
fn running(light: scancraft_driver::LightSource, tracking: scancraft_driver::TrackingMode, card: (scancraft_driver::LightSource, scancraft_driver::TrackingMode)) -> ScanCraftApp {
    let mut app = pop4_app();
    add_pass(&mut app, 1, AlignState::Reference);
    (app.passes[0].meta.scan_config.light, app.passes[0].meta.scan_config.tracking) = (light, tracking);
    (app.scan_config.light, app.scan_config.tracking) = card;
    (app.capture, app.active_pass, app.capture_mode) = (Capture::Running, Some(1), Some((light, tracking)));
    app
}

#[test]
fn a_continued_pass_gets_the_hints_of_its_own_mode() {
    use scancraft_driver::{LightSource::*, TrackingMode::*};
    use scancraft_slam::{TrackingState, TrackingStatus};
    let mut app = running(CrossLines, Marker, (FullFieldHd, Feature));
    app.tracking = Some(tracking_status(TrackingState::Lost));
    assert_eq!(hints(&app), "Tracking lost · aim back at the markers | Tracking lost");
    app.tracking = Some(tracking_status(TrackingState::Idle));
    assert_eq!(hints(&app), "Waiting for markers · aim at four or more | Waiting for markers");
    app.tracking = Some(TrackingStatus { laser_calibrating: true, ..tracking_status(TrackingState::Idle) });
    assert_eq!(hints(&app), "Calibrating the laser lines · sweep slowly over the markers | Calibrating the laser lines");
    // The other way round: no laser hint in a Full-field pass.
    let mut app = running(FullFieldHd, Feature, (CrossLines, Marker));
    app.tracking = Some(tracking_status(TrackingState::Idle));
    assert_eq!(hints(&app), " | Tracking idle");
    app.tracking = Some(tracking_status(TrackingState::Lost));
    assert_eq!(hints(&app), "Tracking lost · aim back at the scanned area | Tracking lost");
    // A Hybrid HD pass held because the object is too close.
    let mut app = running(HybridHd, Feature, (FullFieldHd, Feature));
    app.near_hold = true;
    app.tracking = Some(tracking_status(TrackingState::Lost));
    assert_eq!(hints(&app), "Move back · Object too close to scan | Too close · Move back");
    let mut app = running(FullFieldHd, Feature, (HybridHd, Feature));
    app.near_hold = true;
    assert!(!hints(&app).contains("ove back"));
    // Handheld markers that move as two groups, and the camera's settings, which are the card's.
    let mut app = running(FullFieldHd, Marker, (FullFieldHd, Feature));
    app.overlay = Some(scancraft_pipeline::ImageOverlay { two_groups: true, ..Default::default() });
    app.tracking = Some(tracking_status(TrackingState::Tracking));
    assert!(hints(&app).starts_with("Markers move in two groups"), "{}", hints(&app));
    app.overlay = None;
    app.tracking = Some(TrackingStatus { room_light: true, ..tracking_status(TrackingState::Tracking) });
    (app.scan_config.depth_exposure_us, app.scan_config.depth_gain) = (3000, 1);
    assert!(hints(&app).contains("room light"), "{}", hints(&app));
    app.scan_config.depth_gain = 8;
    assert_eq!(hints(&app), " | Tracking", "the raised gain brightens the picture by itself");
}

/// A stored map of a place the simulator does not show.
fn foreign_map() -> scancraft_markers::StoredMarkerMap {
    let at = |i: usize| (Vec3::new((i * i) as f32 * 7.0, (i % 5) as f32 * 31.0, (i % 3) as f32 * 11.0), 4.0);
    scancraft_markers::StoredMarkerMap::from_markers("Elsewhere", scancraft_markers::MapOrigin::Imported { file: "x".into() }, (0..12).map(at))
}

#[test]
fn a_pass_that_waits_for_its_marker_map_says_so_in_every_scan_mode() {
    use scancraft_driver::{LightSource::*, TrackingMode::*};
    use scancraft_slam::{TrackingState, TrackingStatus};
    let mut app = pop4_app();
    let map = foreign_map();
    let id = map.id.clone();
    app.marker_maps.maps.push(Arc::new(map));
    app.choose_mode(crate::scan_modes::Field::Tracking, Choice { tracking: GlobalMarker, ..app.mode_choice() });
    app.choose_marker_map(Some(id));
    app.scan_config.turntable_mode = plain().turntable_mode;
    app.start_scan();
    pump(&mut app, Duration::from_secs(120), "frames", &|a| a.active_pass.is_some_and(|id| logged(a, id) >= 4) && a.tracking.is_some());
    assert_eq!(app.tracking.as_ref().map(|t| t.state), Some(TrackingState::Idle));
    assert_eq!(app.scan_config.light, FullFieldHd);
    assert_eq!(hints(&app), "Waiting for the marker map · aim at four or more of its markers | Waiting for the marker map");
    // The laser modes say it too; what they wait for after that keeps its own words.
    let pass = app.passes.iter_mut().find(|p| Some(p.id) == app.active_pass).unwrap();
    assert!(pass.layer.len() == 0 && pass.meta.marker_map.is_some());
    pass.meta.scan_config.light = CrossLines;
    app.scan_config.light = CrossLines;
    assert_eq!(hints(&app), "Waiting for the marker map · aim at four or more of its markers | Waiting for the marker map");
    app.tracking = Some(TrackingStatus { pose_without_points: true, ..tracking_status(TrackingState::Idle) });
    assert!(hints(&app).contains("line points"), "{}", hints(&app));
    app.tracking = Some(TrackingStatus { locating: true, ..tracking_status(TrackingState::Idle) });
    assert!(hints(&app).starts_with("Locating"), "{}", hints(&app));
    // NEW-API-BEGIN
    app.tracking = Some(tracking_status(TrackingState::Idle));
    app.map_wait_since = Instant::now().checked_sub(Duration::from_secs(11));
    assert!(hints(&app).contains("of its markers or choose another map in Scan Setup"), "{}", hints(&app));
    app.note_marker_map_wait();
    assert!(app.map_wait_since.unwrap().elapsed() > Duration::from_secs(10), "it goes on counting");
    app.tracking = Some(tracking_status(TrackingState::Tracking));
    app.note_marker_map_wait();
    assert_eq!(app.map_wait_since, None);
    // NEW-API-END
    app.shutdown();
}

// ------------------------------------------------------------------ rank 10: Near and Far

#[test]
fn near_and_far_show_the_fixed_range_of_the_laser_modes() {
    use scancraft_driver::{LightSource::*, TrackingMode::*, TurntableMode};
    let mut app = pop4_app();
    app.stage = Stage::Scan;
    for light in [CrossLines, SingleLine] {
        app.setup_notice = None;
        pick_light(&mut app, light);
        assert_eq!(app.scan_config.tracking, Marker);
        assert_eq!(window(&app), (200.0, 350.0), "the settings themselves are as before");
        let notice = app.setup_notice.as_ref().map(|n| n.text.clone()).unwrap_or_default();
        assert!(!notice.contains("Depth window"), "{notice}");
        let camera = camera_control_texts(&mut app).into_iter().filter(|t| !t.is_empty()).collect::<Vec<_>>().join(" | ");
        assert!(camera.contains("Near | 150 mm") && camera.contains("Far | 450 mm"), "{camera}");
        let why = tooltip(&mut app, "450 mm", |a, ui| crate::ui_panels::camera_controls(a, ui));
        assert!(why.contains("The laser modes use a fixed range of 150–450 mm"), "{why}");
        let dock = dock_text_in(&mut app, &fonts_ctx(), 700.0, 300.0);
        assert!(dock.contains("Depth 150–450 mm"), "{dock}");
        assert!(crate::ui_setup::camera_summary(&app).ends_with("depth 150–450 mm"));
        app.capture = Capture::Running;
        let line = painted(&mut app, |a, ui| { crate::ui_panels::camera_controls_with(a, ui, true); }).join(" | ");
        assert!(line.contains("Depth window: 150–450 mm (locked during capture)"), "{line}");
        app.capture = Capture::Idle;
    }
    // Cross Lines + Color / Feature: by hand all dots count, whatever the window says. On a turntable the
    // window limits the dots: the sliders stay and say so.
    for tracking in [Color, Feature] {
        pick_light(&mut app, CrossLines);
        app.set_mode_choice(Choice { tracking, ..app.mode_choice() });
        app.scan_config.turntable_mode = TurntableMode::HandheldFreeform;
        let camera = camera_control_texts(&mut app).into_iter().filter(|t| !t.is_empty()).collect::<Vec<_>>().join(" | ");
        assert!(camera.contains("Near | 150 mm") && camera.contains("Far | 450 mm"), "{tracking:?} {camera}");
        app.scan_config.turntable_mode = TurntableMode::TurntableContinuous;
        let camera = camera_control_texts(&mut app).into_iter().filter(|t| !t.is_empty()).collect::<Vec<_>>().join(" | ");
        assert!(camera.contains("Near | 200 mm") && camera.contains("Far | 350 mm"), "{tracking:?} {camera}");
        let why = tooltip(&mut app, "350 mm", |a, ui| crate::ui_panels::camera_controls(a, ui));
        assert!(why.contains("Limits the dots the scan is tracked by") && why.contains("150–450 mm"), "{tracking:?} {why}");
    }
}

fn fonts_ctx() -> egui::Context {
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    ctx
}

// ------------------------------------------------------------------ rank 12: the strip

/// The strip refuses Continue after a change of the setup, and no longer says at the same time
/// what it "would use".
#[test]
fn the_strip_does_not_contradict_its_grey_continue_button() {
    use scancraft_driver::LightSource;
    let mut app = pop4_app();
    add_pass(&mut app, 1, AlignState::Reference);
    app.passes[0].meta.scan_config = app.scan_config.clone();
    app.last_capture = Some(LastCapture { pass: Some(1), map: None });
    pick_light(&mut app, LightSource::HybridHd);
    let strip = |a: &mut ScanCraftApp, ui: &mut egui::Ui| crate::ui_setup::pass_strip(a, ui);
    let text = painted(&mut app, strip).join(" | ");
    assert!(!text.contains("Continue would use"), "{text}");
    assert!(text.contains("Continue only if the object has not moved."), "{text}");
    // (As the button's tooltip.)
    assert!(text.contains("the setup's exposure and depth window"), "{text}");
    let why = tooltip(&mut app, "Continue This Pass", strip);
    assert!(why.contains("The setup differs from this pass's"), "{why}");
}

// ------------------------------------------------------------------ rank 13: grey buttons

type Draw = fn(&mut ScanCraftApp, &mut egui::Ui);

/// Every (button, reason) that does not say its reason when the mouse rests on it.
fn silent(app: &mut ScanCraftApp, draw: Draw, wanted: &[(&str, &str)]) -> Vec<String> {
    wanted
        .iter()
        .filter_map(|(label, why)| {
            let tip = tooltip(app, label, draw);
            (!tip.contains(why)).then(|| format!("{label}: {why:?} missing in {tip:?}"))
        })
        .collect()
}

/// The dock's capture buttons, the Scan strip and Scan Setup's marker map step.
#[test]
fn grey_buttons_of_a_capture_say_why() {
    let dock: Draw = |a, ui| {
        let room = ui.max_rect();
        crate::ui_dock::dock(a, ui, room);
    };
    let strip: Draw = |a, ui| crate::ui_setup::pass_strip(a, ui);
    let mut missing = Vec::new();
    let mut app = pop4_app();
    app.stage = Stage::Clean;
    app.capture = Capture::Starting;
    missing.extend(silent(&mut app, dock, &[("Pause", "The capture is still starting"), ("Stop", "End the pass (Space)")]));
    app.capture = Capture::Stopping;
    missing.extend(silent(&mut app, dock, &[("Pause", "The capture is stopping"), ("Stop", "The capture is stopping")]));

    let mut app = super::app();
    app.stage = Stage::Scan;
    let map = crate::app::MapResult { name: "Desk".into(), markers: 9, usable: true, rms_mm: None };
    app.last_capture = Some(LastCapture { pass: None, map: Some(map) });
    let blocked = app.start_blocked().unwrap();
    missing.extend(silent(&mut app, strip, &[("Scan the Object", &blocked), ("Capture Again", "Connect a scanner first")]));
    // The strip's own reasons were written but never shown.
    add_pass(&mut app, 1, AlignState::Reference);
    app.last_capture = Some(LastCapture { pass: Some(1), map: None });
    missing.extend(silent(&mut app, strip, &[("Continue This Pass", "Connect a scanner first"), ("New Pass, Same Settings", "Connect a scanner first")]));
    assert!(missing.is_empty(), "{missing:#?}");
}

/// Stop in the dock works while the capture starts, as it does in the ribbon.
#[test]
fn stop_in_the_dock_works_while_the_capture_starts() {
    let mut app = pop4_app();
    app.start_scan();
    app.stage = Stage::Clean;
    assert_eq!(app.capture, Capture::Starting);
    let ctx = fonts_ctx();
    let mut frame = |time: f64, events: Vec<egui::Event>| {
        crate::test_frame::run_ui(&ctx, screen(time, events), |ui| {
            let room = ui.max_rect();
            crate::ui_dock::dock(&mut app, ui, room);
        })
    };
    frame(0.0, Vec::new());
    let out = frame(0.1, Vec::new());
    let at = text_at(&out, "Stop").expect("the button");
    let press = |pressed| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    frame(0.2, vec![egui::Event::PointerMoved(at)]);
    frame(0.3, vec![press(true)]);
    frame(0.4, vec![press(false)]);
    assert_ne!(app.capture, Capture::Starting, "the click stops it");
    pump(&mut app, Duration::from_secs(60), "the stop", &|a| a.capture == Capture::Idle);
    app.shutdown();
}

/// Isolate Object open on a pass named by the user.
fn isolating() -> ScanCraftApp {
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.passes[0].name = "Lid, top".into();
    app.open_tool(Tool::IsolateObject);
    assert!(app.object_picking.is_some(), "{}", app.status);
    app
}

#[test]
fn grey_buttons_of_the_tools_say_why() {
    let mut missing = Vec::new();
    // Fill Holes.
    let fill: Draw = |a, ui| crate::ui_panels::tool_form_for_test(a, ui, Tool::FillHoles);
    let mut app = with_holes();
    app.open_tool(Tool::FillHoles);
    app.refresh_holes();
    app.fill_all_holes();
    missing.extend(silent(&mut app, fill, &[("Fill all", "Every hole is filled")]));
    app.keep_all_holes();
    missing.extend(silent(&mut app, fill, &[("Keep all", "Every hole is kept open")]));
    // Isolate Object.
    let isolate: Draw = |a, ui| crate::ui_panels::tool_form_for_test(a, ui, Tool::IsolateObject);
    let mut app = isolating();
    missing.extend(silent(&mut app, isolate, &[("Undo Last Pick", "No picks yet")]));
    // NEW-API-BEGIN
    let export: Draw = |a, ui| crate::ui_panels::tool_form_for_test(a, ui, Tool::Export(ExportFormat::PlyCloud));
    let mut app = with_results();
    app.picker.open_for_test();
    missing.extend(silent(&mut app, export, &[("Browse…", "A file window is already open")]));
    // NEW-API-END
    assert!(missing.is_empty(), "{missing:#?}");
}

#[test]
fn grey_buttons_of_the_ai_cards_say_why() {
    const BUSY: &str = "Another operation is running";
    let mut missing = Vec::new();
    let tool: Draw = |a, ui| crate::ui_ai::ai_segment_form(a, ui);
    let scan: Draw = |a, ui| crate::ui_ai::scan_live_ai_controls(a, ui);
    let install = "Install AI Models…";
    let mut app = app();
    let cloud = PointCloud::from_points(table_and_block());
    add_fixed_pass(&mut app, 1, cloud.points.clone(), Transform::default());
    app.passes[0].rgb_keyframes = (0..3).map(|k| picture(40, k)).collect();
    app.ai_status.ready = false;
    app.busy = Some("Merging".into());
    missing.extend(silent(&mut app, tool, &[(install, BUSY)]));
    let dialog: Draw = |a, ui| {
        a.ai_pack_modal = true;
        crate::ui_ai::ai_pack_modal(a, &ui.ctx().clone());
    };
    missing.extend(silent(&mut app, dialog, &[("Working…", BUSY), ("Install From Folder…", BUSY), ("Check Files", BUSY)]));
    app.busy = None;
    app.capture = Capture::Running;
    missing.extend(silent(&mut app, tool, &[(install, "Stop the capture first")]));
    missing.extend(silent(&mut app, scan, &[(install, "Stop the capture first")]));
    app.capture = Capture::Idle;
    // The tool itself, on a pass with three pictures.
    app.ai_status.ready = true;
    app.ai_status.live_models_ready = false;
    let frames = app.passes[0].rgb_keyframes.clone();
    app.ai_picking = Some(crate::ai_segment::AiPicking::from_pass(1, "Pass 1".into(), Arc::new(cloud), Transform::default(), &frames).unwrap());
    let opened: Draw = |a, ui| {
        details_open(ui, "ai_object_details");
        crate::ui_ai::ai_segment_form(a, ui)
    };
    missing.extend(silent(&mut app, opened, &[("Fast model (512 px)", "Download the faster models first"), ("Undo Last Click", "No box or click yet")]));
    // While it stops: Cancel was pressed already.
    let ai = app.ai_picking.as_mut().unwrap();
    ai.click(crate::ai_segment::ImagePick { x: 4.0, y: 4.0, positive: true, corner: None }).unwrap();
    ai.next = None;
    ai.start_run(true);
    ai.cancel();
    missing.extend(silent(&mut app, tool, &[("Cancel Search", "It stops after the picture it is looking at")]));
    assert!(missing.is_empty(), "{missing:#?}");
}

// ------------------------------------------------------------------ rank 14: labels

#[test]
fn isolate_object_names_the_pass_it_works_on() {
    let text = card(&mut isolating(), Tool::IsolateObject);
    assert!(text.contains("Input | Lid, top · "), "{text}");
}

#[test]
fn a_refused_save_gives_the_real_reason() {
    let dir = temp_dir("refused-save");
    let mut app = app();
    let refused = |app: &mut ScanCraftApp, target: std::path::PathBuf| {
        app.save_project_with(target, false);
        app.status.clone()
    };
    assert_eq!(refused(&mut app, dir.join("p")), "Not saved: nothing to save yet");
    add_pass(&mut app, 1, AlignState::Reference);
    app.busy = Some("Merging passes".into());
    assert_eq!(refused(&mut app, dir.join("p")), "Not saved: another operation is running");
    app.busy = None;
    app.capture = Capture::Running;
    assert_eq!(refused(&mut app, dir.join("p")), "Not saved: stop the capture first");
    app.capture = Capture::Idle;
    assert_eq!(refused(&mut app, std::path::PathBuf::new()), "Enter a folder or bundle file for the project");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_merged_model_names_its_passes_and_counts_one_right() {
    let mut app = merged_and_meshed(&[]);
    app.selection = Some(Node::Merged);
    app.passes.retain(|p| p.id != 2);
    let text = painted(&mut app, |a, ui| crate::ui_panels::selection_for_test(a, ui)).join(" | ");
    assert!(text.contains("From | Scan 1, deleted pass, Scan 3"), "{text}");
    // NEW-API-BEGIN
    app.passes[0].name = "Lid, top".into();
    let tip = tooltip(&mut app, "Merged model", crate::ui_panels::tree_for_test);
    assert!(tip.contains("From Lid, top, deleted pass, Scan 3"), "{tip}");
    // NEW-API-END
    let mut app = self::app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    app.merge_passes();
    finish_job(&mut app);
    assert!(app.status.starts_with("Merged 1 pass · "), "{}", app.status);
    app.clear_session();
    assert_eq!(app.history.undo_label(), Some("Clear All"));
}

/// SR-1 (2026-12-24 review): after a Track Again Replace, the "Pass finished" strip mixed two
/// runs — FRAMES was the new run's (p.frames) but the lost count came from the live capture
/// record. Now both come from old_counts, which takes tracked_again into account.
#[test]
fn pass_finished_strip_after_replace_shows_one_runs_numbers() {
    let dir = temp_dir("strip-after-replace");
    let mut app = recording_app(&dir);
    let id = capture_pass(&mut app, plain(), 20);
    recorded(&app, id);

    // Track Again and Replace: the pass now has the new run's frames and a tracked_again note.
    app.open_track_again(id);
    assert!(app.track_again.is_some(), "{}", app.status);
    app.run_track_again();
    wait_for_jobs(&mut app, Duration::from_secs(300));
    assert!(app.track_again_waits(), "{}", app.status);
    app.replace_with_tracked();
    wait_for_jobs(&mut app, Duration::from_secs(60));
    app.close_track_again();

    // Make the two runs' lost counts differ, so the strip's source is visible: the live record
    // says 7 lost, the tracked_again note says 3. (The simulator tracks cleanly, so both are
    // really 0; the note's numbers are what old_counts reads after a Replace.)
    {
        let p = app.passes.iter_mut().find(|p| p.id == id).unwrap();
        let ta = p.meta.tracked_again.as_mut().unwrap();
        ta.lost = 3;
        ta.frames = 17;
        // The live record keeps its own counts; make them clearly different.
        let mut log = p.meta.capture.as_ref().unwrap().lock().unwrap();
        for c in &mut log.record.captures {
            c.frames.lost = 7;
            c.frames.processed = 20;
        }
    }

    app.last_capture = Some(LastCapture { pass: Some(id), map: None });
    let text = painted(&mut app, |a, ui| crate::ui_setup::pass_strip(a, ui)).join(" | ");
    println!("strip: {text}");

    // The strip must show the tracked_again run's lost (3), not the live record's (7).
    assert!(
        text.contains("3 lost"),
        "the strip shows the new run's lost count: {text}"
    );
    assert!(
        !text.contains("7 lost"),
        "the strip must not show the live record's lost count: {text}"
    );
    // The Selected pass card counts the same way (it left out the frames without depth).
    app.selection = Some(Node::Pass(id));
    let text = painted(&mut app, |a, ui| crate::ui_panels::selection_for_test(a, ui)).join(" | ");
    assert!(text.contains("17 tracked · 3 lost of 20"), "{text}");
    let _ = std::fs::remove_dir_all(&dir);
}
