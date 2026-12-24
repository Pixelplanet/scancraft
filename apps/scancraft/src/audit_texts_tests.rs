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

/// What the tooltip says when the mouse rests on the text `label` that `draw` paints.
fn tooltip(app: &mut ScanCraftApp, label: &str, draw: impl Fn(&mut ScanCraftApp, &mut egui::Ui)) -> String {
    fn find(shape: &egui::Shape, label: &str) -> Option<egui::Pos2> {
        match shape {
            egui::Shape::Text(t) if t.galley.text() == label => Some(t.pos + t.galley.rect.center().to_vec2()),
            egui::Shape::Vec(v) => v.iter().find_map(|s| find(s, label)),
            _ => None,
        }
    }
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let mut frame = |time: f64, events: Vec<egui::Event>| crate::test_frame::run_ui(&ctx, screen(time, events), |ui| draw(app, ui));
    frame(0.0, Vec::new());
    let before = frame(0.1, Vec::new());
    let shown = shape_texts(&before);
    let at = before.shapes.iter().find_map(|c| find(&c.shape, label)).unwrap_or_else(|| panic!("{label:?} is not drawn: {shown:?}"));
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
