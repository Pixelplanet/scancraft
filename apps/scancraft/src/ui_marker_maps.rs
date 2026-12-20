//! The question before a marker map is deleted from the library. The workflow itself is in `app_marker_maps.rs`.

use eframe::egui;
use scancraft_ui::kit;

use crate::app::marker_map_ops::map_summary;
use crate::app::ScanCraftApp;

/// The label of "no stored map" in the map list.
pub const NO_MAP_LABEL: &str = "None · build one while capturing";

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
