//! The Scan card's "Marker map" section (Global Marker tracking) and the question before a map
//! is deleted from the library. The workflow itself is in `app_marker_maps.rs`.

use eframe::egui;
use scancraft_driver::TrackingMode;
use scancraft_ui::kit::{self, Button};
use scancraft_ui::Tokens;

use crate::app::marker_map_ops::map_summary;
use crate::app::{Capture, ScanCraftApp};
use crate::file_picker::PickPurpose;

/// The label of "no stored map" in the map list.
pub const NO_MAP_LABEL: &str = "None · build one while capturing";

/// The Scan card's line about a marker map capture in progress (the controls are in the Scan
/// Setup dialog, `ui_setup.rs`).
pub fn marker_map_status(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    if app.marker_maps.capturing() {
        let t = Tokens::get();
        let n = app.overlay.as_ref().map_or(0, |o| o.map.len());
        let frames = app.marker_maps.captured_frames();
        kit::status_line(ui, &format!("Capturing the marker map · {n} markers in {frames} frames · Stop Capture refines and saves it"), t.accent);
    }
}

/// The marker map controls as one card section. Superseded by the Scan Setup dialog's Global
/// Marker part; kept for the layout tests of the controls.
#[allow(dead_code)]
pub fn marker_map_section(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    if app.scan_config.tracking != TrackingMode::GlobalMarker {
        return;
    }
    let t = Tokens::get();
    let live = app.capture != Capture::Idle;
    let connected = app.connection.is_some();
    kit::section(ui, "marker_map", "Marker map", true, |ui| {
        let maps = app.marker_maps.maps.clone();
        let mut labels: Vec<String> = vec![NO_MAP_LABEL.to_string()];
        labels.extend(maps.iter().map(|m| m.name.clone()));
        let label_refs: Vec<&str> = labels.iter().map(String::as_str).collect();
        let enabled: Vec<bool> = std::iter::once(true).chain(maps.iter().map(|m| m.usable())).map(|e| e && !live).collect();
        let too_few = format!("Fewer than {} markers", scancraft_markers::MIN_MAP_MARKERS);
        let reasons: Vec<Option<&str>> = std::iter::once(None).chain(maps.iter().map(|m| (!m.usable()).then_some(too_few.as_str()))).map(|r| if live { Some("Stop the capture first") } else { r }).collect();
        let chosen = app.marker_maps.chosen.clone();
        let mut index = chosen.as_ref().and_then(|id| maps.iter().position(|m| &m.id == id)).map_or(0, |i| i + 1);
        kit::row(ui, "Track against", |ui| {
            ui.add_enabled_ui(!live, |ui| {
                if kit::dropdown_with_reasons(ui, "marker_map_choice", &mut index, &label_refs, &enabled, &reasons) {
                    app.choose_marker_map(index.checked_sub(1).and_then(|i| maps.get(i)).map(|m| m.id.clone()));
                }
            });
        });
        match app.marker_maps.chosen_map().cloned() {
            Some(map) => {
                kit::note(ui, &format!("{} · passes captured now land in this map's frame, no alignment needed.", map_summary(&map)));
            }
            None => {
                kit::note(ui, "Step 1: capture only the markers around the work area. Step 2: capture the object; every pass lands in the map's frame.");
            }
        }
        if app.marker_maps.capturing() {
            let n = app.overlay.as_ref().map_or(0, |o| o.map.len());
            let frames = app.marker_maps.captured_frames();
            kit::status_line(ui, &format!("Capturing the marker map · {n} markers in {frames} frames · Stop Capture refines and saves it"), t.accent);
        }
        ui.add_space(t.space_4);
        ui.add_enabled_ui(!live, |ui| {
            kit::row(ui, "New map name", |ui| {
                let hint = (1..).map(|n| format!("Marker map {n}")).find(|name| !maps.iter().any(|m| &m.name == name)).unwrap_or_default();
                ui.add(egui::TextEdit::singleline(&mut app.marker_maps.next_name).hint_text(hint).desired_width(f32::INFINITY));
            });
        });
        let why_not = if !connected {
            Some("Connect a scanner first")
        } else if live {
            Some("Stop the capture first")
        } else {
            None
        };
        let r = kit::wide_button(ui, "Capture Marker Map", Button::Normal, why_not.is_none());
        let r = match why_not {
            Some(why) => r.on_disabled_hover_text(why),
            None => r.on_hover_text("Capture only the markers (no surface); the map is refined and saved in your marker map library when you stop"),
        };
        if r.clicked() {
            app.capture_marker_map();
        }
        let browsing = app.picker.is_open();
        let r = kit::wide_button(ui, "Import Revo Markers…", Button::Normal, !live && !browsing);
        let r = if live { r.on_disabled_hover_text("Stop the capture first") } else if browsing { r.on_disabled_hover_text("A file dialog is open") } else { r.on_hover_text("Revo Scan's marker file (marker_framework.mkf in a Revo project folder) as a marker map") };
        if r.clicked() {
            app.pick(&ui.ctx().clone(), PickPurpose::ImportMarkers);
        }
        if let Some(map) = app.marker_maps.chosen_map().cloned().filter(|m| app.marker_maps.in_library(m)) {
            let r = kit::wide_button(ui, "Delete Marker Map…", Button::Danger, !live);
            let r = if live { r.on_disabled_hover_text("Stop the capture first") } else { r.on_hover_text("Delete the chosen map from your library; passes tracked against it keep their copy") };
            if r.clicked() {
                app.marker_maps.confirm_delete = Some(map.id.clone());
            }
        }
    });
}

/// The question before Delete Marker Map (it cannot be undone).
pub fn delete_prompt(app: &mut ScanCraftApp, ctx: &egui::Context) {
    let Some(id) = app.marker_maps.confirm_delete.clone() else { return };
    let Some(map) = app.marker_maps.get(&id).cloned() else {
        app.marker_maps.confirm_delete = None;
        return;
    };
    let message = format!("{} ({}) is deleted from your marker map library. This cannot be undone. Passes already tracked against it keep their copy in their project.", map.name, map_summary(&map));
    let actions = kit::Actions { primary: None, cancel: Some("Cancel"), destructive: Some(("Delete", true)), ..Default::default() };
    match kit::confirm_modal(ctx, egui::Id::new("delete_marker_map"), crate::ui_shell::warning_icon(), "Delete Marker Map", &message, &actions) {
        Some(kit::Choice::Destructive) => {
            app.marker_maps.confirm_delete = None;
            app.delete_marker_map(&id);
        }
        Some(_) => app.marker_maps.confirm_delete = None,
        None => {}
    }
}
