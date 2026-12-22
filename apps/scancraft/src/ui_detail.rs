//! Detail Areas: the tool card's list, the brush and the outlines in the 3D view.

use eframe::egui::{self, Rect};
use glam::Vec3;
use scancraft_ui::kit::{self, Button};
use scancraft_ui::Tokens;

use crate::app::ScanCraftApp;
use crate::model::{DetailArea, Tool};
use crate::ui_viewport::project;

pub fn areas_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let open = app.detail_areas.iter().filter(|a| !a.done).count();
    kit::row(ui, "To scan", |ui| kit::value_text(ui, &format!("{open} of {}", app.detail_areas.len()), false));
    kit::slider_row(ui, "Brush radius", &mut app.settings.detail_radius_mm, crate::app::DETAIL_RADIUS_MM, 0, "mm").on_hover_text("Radius of the brush that marks an area; a single click marks a circle of this size.");
    kit::checkbox(ui, "Drag on the scan paints", &mut app.detail_paint).on_hover_text("Off: a drag turns the view as usual, and only a click marks. Dragging beside the scan always turns the view.");
    let target = app.detail_target();
    let blocked = app.detail_place_blocked();
    if let Some(name) = target.map(|id| app.pass_name(id)) {
        kit::row(ui, "Detail pass", |ui| kit::value_text(ui, &name, false)).on_hover_text("Align Here places this pass: the selected one, or the next unaligned one.");
    }
    let (mut remove, mut done, mut place) = (None, None, None);
    for (i, area) in app.detail_areas.iter().enumerate() {
        ui.add_space(t.space_4);
        let mut on = area.done;
        if kit::checkbox(ui, &format!("{} · {:.0} mm across", area_label(i, area), 2.0 * area.bounds().1), &mut on).on_hover_text("Ticked: its detail scan is done.").clicked() {
            done = Some((i, on));
        }
        ui.horizontal(|ui| {
            let tip = blocked.unwrap_or("Find where the detail pass lies on the rough scan at this area; shown as a proposal");
            if kit::button(ui, "Align Here", Button::Normal, blocked.is_none()).on_hover_text(tip).on_disabled_hover_text(tip).clicked() {
                place = target.map(|id| (id, i));
            }
            if kit::button(ui, "Remove", Button::Normal, true).clicked() {
                remove = Some(i);
            }
        });
    }
    if let Some((i, on)) = done {
        app.set_detail_area_done(i, on);
    }
    if let Some(i) = remove {
        app.remove_detail_area(i);
    }
    if let Some((id, i)) = place {
        app.place_in_area(id, i);
    }
    ui.add_space(t.space_4);
    kit::note_with_tip(
        ui,
        "Paint on the rough scan where a detail scan is needed (a click marks a circle; start inside an area to extend it). Scan that area with a real scanner as a new pass, then press Align Here.",
        "The detail scan is only moved and turned, never scaled. Mark areas with edges or corners: on a flat or round area the scan fits in many places. Merge then uses the detail pass there and the rough scan everywhere else.",
    );
}

fn area_label(i: usize, area: &DetailArea) -> String {
    if area.name.is_empty() { format!("Area {}", i + 1) } else { format!("Area {} · {}", i + 1, area.name) }
}

/// The scanned point under `pos`: the nearest of those within 10 pt (a rough scan has gaps between
/// its points, so the reach is wider than for a click on a dense pass).
fn hit(app: &mut ScanCraftApp, view: Rect, pos: egui::Pos2) -> Option<(Vec3, Vec3)> {
    // Dropped when the points change: read again.
    if app.solid_picking.is_none() {
        app.start_solid_picking();
    }
    let vp = app.camera.view_projection();
    let p = app.solid_picking.as_ref()?;
    p.points
        .iter()
        .step_by(p.stride)
        .filter_map(|(q, n)| project(&vp, view, *q).filter(|(s, _)| s.distance(pos) <= 10.0).map(|(_, d)| (d, *q, *n)))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, q, n)| (q, n))
}

/// Marks areas while the tool is open: a click marks a circle, a left drag that starts on the
/// scan paints. Returns true while painting (the camera then stays).
pub fn area_paint(app: &mut ScanCraftApp, ui: &egui::Ui, response: &egui::Response, view: Rect) -> bool {
    if app.tool != Some(Tool::DetailAreas) || app.busy.is_some() {
        app.detail_stroke = None;
        return false;
    }
    let Some(pos) = response.interact_pointer_pos() else {
        app.detail_stroke = None;
        return false;
    };
    if response.clicked() {
        if let Some((q, n)) = hit(app, view, pos) {
            app.add_detail_area(q, n);
        }
        return false;
    }
    if response.drag_started_by(egui::PointerButton::Primary) && app.detail_paint {
        // Where the button went down, not where the drag was noticed.
        let from = ui.input(|i| i.pointer.press_origin()).unwrap_or(pos);
        if let Some((q, n)) = hit(app, view, from) {
            app.start_detail_stroke(q, n);
        }
    }
    if app.detail_stroke.is_none() {
        return false;
    }
    if let Some((q, n)) = hit(app, view, pos) {
        app.paint_detail(q, n);
    }
    if !response.dragged_by(egui::PointerButton::Primary) {
        app.detail_stroke = None;
    }
    true
}

/// The outline of what each area's spots cover together, while the tool is open or no other tool
/// is.
pub fn draw_areas(app: &ScanCraftApp, ui: &egui::Ui, response: &egui::Response, view: Rect) {
    const STEPS: usize = 32;
    let picking = app.tool == Some(Tool::DetailAreas);
    if app.tool.is_some() && !picking {
        return;
    }
    let vp = app.camera.view_projection();
    let t = Tokens::get();
    let painter = ui.painter().with_clip_rect(view);
    for (i, area) in app.detail_areas.iter().enumerate() {
        let colour = if area.done { t.agent_ok } else { t.accent };
        for (k, spot) in area.spots.iter().enumerate() {
            let (u, v) = spot.normal.any_orthonormal_pair();
            let at = |step: usize| {
                let a = step as f32 / STEPS as f32 * std::f32::consts::TAU;
                spot.centre + (u * a.cos() + v * a.sin()) * spot.radius_mm
            };
            // Only the part of the ring that no other spot covers is the area's outline.
            let edge = |p: Vec3| !area.spots.iter().enumerate().any(|(o, s)| o != k && s.centre.distance(p) < s.radius_mm * 0.99);
            for step in 0..STEPS {
                let (a, b) = (at(step), at(step + 1));
                if let (true, Some((a, _)), Some((b, _))) = (edge((a + b) / 2.0), project(&vp, view, a), project(&vp, view, b)) {
                    painter.line_segment([a, b], egui::Stroke::new(2.0, colour));
                }
            }
        }
        if let Some((s, _)) = area.spots.first().and_then(|s| project(&vp, view, s.centre)) {
            painter.circle_filled(s, 2.5, colour);
            let text = format!("{}{}", area_label(i, area), if area.done { " · done" } else { "" });
            painter.text(s + egui::vec2(8.0, -8.0), egui::Align2::LEFT_BOTTOM, text, egui::FontId::proportional(t.font_small), colour);
        }
    }
    if picking && response.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
    }
}
