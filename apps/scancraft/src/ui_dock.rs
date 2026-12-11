//! The context dock: the free right end of the ribbon card. It carries what the permanent right
//! sidebar used to say about the current stage (the setup summary and the reason Start is blocked,
//! the Align / Clean / Mesh summaries, the scanner's facts) in two or three short lines, plus the
//! few controls that belong with them (Next pass, Settings, Accept / Keep Whole Pass). Forms
//! stay in the tool card (`ui_panels::properties`), the selected pass in the inspector.
//!
//! The dock has a fixed height and never changes size when its content changes: warnings and the
//! reason Start is blocked wrap (never an ellipsis), the rest is cut with an ellipsis and complete
//! in its tooltip.

use eframe::egui::{self, Rect, RichText, vec2};
use scancraft_ui::{Tokens, fonts, kit};

use crate::app::{Capture, ScanCraftApp};
use crate::model::{Stage, thousands};
use crate::project::{AlignState, PassStart};
use crate::scan_modes;
use scancraft_driver::TrackingMode;

/// The least width the dock keeps; the ribbon's buttons give way (to the More menu) before it.
pub const DOCK_MIN_WIDTH: f32 = 420.0;
/// Width of the Next pass control column beside the setup lines (wide docks only).
const NEXT_COLUMN_W: f32 = 270.0;
/// Below this dock width the Next pass control moves under the setup lines.
const WIDE: f32 = 640.0;

/// One line, cut with an ellipsis; the whole text is its tooltip.
fn line(ui: &mut egui::Ui, text: impl Into<String>, color: egui::Color32, strong: bool) {
    let t = Tokens::get();
    let text: String = text.into();
    let rich = if strong { RichText::new(text.clone()).font(fonts::semibold(t.font_body)) } else { RichText::new(text.clone()).size(t.font_small) };
    ui.add(egui::Label::new(rich.color(color)).truncate()).on_hover_text(text);
}

/// A warning or a reason: wraps, never cut.
fn reason(ui: &mut egui::Ui, text: &str, color: egui::Color32) {
    let t = Tokens::get();
    ui.add(egui::Label::new(RichText::new(text).size(t.font_small).color(color)).wrap());
}

/// Draws the dock of the current stage into `ui` (a child of the ribbon card's free end).
pub fn dock(app: &mut ScanCraftApp, ui: &mut egui::Ui, room: Rect) {
    ui.spacing_mut().item_spacing = vec2(6.0, 2.0);
    ui.set_max_height(room.height());
    ui.set_clip_rect(room.intersect(ui.clip_rect()));
    // What does not fit the fixed height scrolls (a thin bar) instead of being cut off: the
    // reasons and warnings of the dock must stay reachable at any window size.
    egui::ScrollArea::vertical().id_salt("dock_scroll").auto_shrink([false, false]).max_height(room.height()).scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::VisibleWhenNeeded).show(ui, |ui| {
        ui.set_width(room.width());
        if app.capture != Capture::Idle && app.stage != Stage::Scan {
            // A capture keeps running when the stage tab is changed: its state and controls follow.
            scan_live(app, ui);
            capture_controls(app, ui);
            return;
        }
        match app.stage {
            Stage::Connect => connect(app, ui),
            Stage::Scan => scan(app, ui, room),
            Stage::Align => align(app, ui, room),
            Stage::Clean => clean(app, ui),
            Stage::Mesh => mesh(app, ui),
            Stage::Export => export(app, ui),
        }
    });
}

/// Pause / Resume and Stop for a capture seen from another stage's dock (the Scan ribbon has them too).
fn capture_controls(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    ui.horizontal(|ui| {
        let paused = app.capture == Capture::Paused;
        let can = matches!(app.capture, Capture::Running | Capture::Paused);
        if kit::button(ui, if paused { "Resume" } else { "Pause" }, kit::Button::Normal, can).clicked() {
            app.toggle_pause();
        }
        if kit::button(ui, "Stop", kit::Button::Normal, can).on_hover_text("End the pass (Space)").clicked() {
            app.stop_scan();
        }
    });
}

// ------------------------------------------------------------------------------------ Connect

fn connect(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let facts = app.connection.as_ref().map(|c| {
        (
            format!("{} · {}", c.info.model, c.info.active_transport.description()),
            format!("Firmware {} · range {:.0}–{:.0} mm · {}", c.info.firmware_version, c.info.recommended_distance_range_mm.0, c.info.recommended_distance_range_mm.1, if c.capabilities.has_rgb_camera { "colour camera" } else { "no colour camera" }),
        )
    });
    match facts {
        Some((head, detail)) => {
            line(ui, head, t.text, true);
            line(ui, detail, t.text_dim, false);
            ui.horizontal(|ui| {
                let open = app.scanner_card_open;
                if kit::button(ui, "Scanner details…", kit::Button::Normal, true).on_hover_text("Model, serial number, firmware, capabilities, the scanner's Wi-Fi settings and Disconnect").clicked() {
                    app.scanner_card_open = !open;
                }
            });
        }
        None => {
            let text = if app.connecting {
                "Connecting…".to_string()
            } else if app.discovering {
                "Searching for scanners…".to_string()
            } else if app.discovered.is_empty() {
                "No scanner connected".to_string()
            } else {
                format!("{} scanner{} found", app.discovered.len(), if app.discovered.len() == 1 { "" } else { "s" })
            };
            line(ui, text, t.text, true);
            reason(ui, "Next: Find Scanners, pick one in the list on the right and Connect (or Connect by IP, or the simulated scanner).", t.text_dim);
        }
    }
}

// ---------------------------------------------------------------------------------------- Scan

fn scan(app: &mut ScanCraftApp, ui: &mut egui::Ui, room: Rect) {
    let t = Tokens::get();
    if app.capture != Capture::Idle {
        scan_live(app, ui);
        return;
    }
    let summary = scan_modes::summary(&app.scan_config, app.modes(), app.record_colour().on);
    let next_pass = app.passes.iter().any(|p| p.meta.alignment.is_placed());
    let wide = room.width() >= WIDE;
    let blocked = app.start_blocked();
    let left_w = if next_pass && wide { room.width() - NEXT_COLUMN_W - 8.0 } else { room.width() };
    ui.horizontal_top(|ui| {
        ui.allocate_ui_with_layout(vec2(left_w, room.height()), egui::Layout::top_down(egui::Align::Min), |ui| {
            ui.set_width(left_w);
            let mut info = format!("Depth {:.0}–{:.0} mm · Recording raw: {}", app.settings.min_mm, app.settings.max_mm, if app.prefs.record_raw { "on" } else { "off" });
            if let Some(laser) = crate::ui_panels::laser_summary(app) {
                info = format!("{info} · laser {laser}");
            }
            if let Some(plan) = app.global_marker_plan() {
                info = format!("{info} · {plan}");
            }
            let compact = !wide && next_pass;
            // In the compact dock the info line gives way to the reason; it stays in the summary's tooltip.
            let tip = if compact { format!("{summary}\n{info}") } else { summary.clone() };
            ui.add(egui::Label::new(RichText::new(summary.clone()).font(fonts::semibold(t.font_body)).color(t.text)).truncate()).on_hover_text(tip);
            // The reason comes first and is never cut (the dock scrolls before it hides one).
            if let Some(why) = &blocked {
                reason(ui, why, t.warning);
            }
            if !compact || blocked.is_none() {
                line(ui, info.clone(), t.text_dim, false);
            }
            if blocked.is_none() && !compact {
                line(ui, "Next: Start (Space) captures a new pass with this setup.", t.text_dim, false);
            }
            if let Some((text, color)) = live_mask_state(app) {
                reason(ui, &text, if color { t.warning } else { t.text_dim });
            }
            // What the Scan Setup dialog moved by itself (it used to show on the Scan card).
            if let Some(note) = app.setup_notice.as_ref().filter(|_| !app.setup_open).map(|n| n.text.clone()) {
                reason(ui, &note, t.text_dim);
            }
            let colour = app.record_colour();
            if !colour.on {
                if let Some(why) = colour.fixed.as_ref().filter(|_| app.connection.is_some()) {
                    reason(ui, &format!("Colour off: {why}"), t.text_dim);
                }
            }
            if compact {
                next_pass_inline(app, ui);
            }
        });
        if next_pass && wide {
            ui.allocate_ui_with_layout(vec2(NEXT_COLUMN_W, room.height()), egui::Layout::top_down(egui::Align::Min), |ui| {
                ui.set_width(NEXT_COLUMN_W);
                next_pass_control(app, ui, true);
            });
        }
    });
}

/// What the live AI mask means for the next pass: the setting persists, so a mask left on says
/// so here even with the AI Mask card closed. The bool is true for a warning.
fn live_mask_state(app: &ScanCraftApp) -> Option<(String, bool)> {
    if !app.settings.live_ai_segment {
        return None;
    }
    if !app.ai_status.ready {
        return Some(("The live AI mask is on, but the AI models are not installed: nothing is captured. Open AI Mask to turn it off or install them.".into(), true));
    }
    match app.live_mask_line() {
        Some(why) => Some((format!("Live AI mask will be off for this pass: {why}"), true)),
        None => Some(("Live AI mask is on: nothing is captured until you click the object in the colour view (AI Mask in the ribbon).".into(), false)),
    }
}

fn scan_live(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let name = app.active_pass.and_then(|id| app.passes.iter().find(|p| p.id == id)).map(|p| (p.name.clone(), p.layer.len(), p.frames));
    let state = match app.capture {
        Capture::Paused => "Paused",
        Capture::Starting => "Starting",
        Capture::Stopping => "Stopping",
        _ => "Recording",
    };
    match name {
        Some((name, points, frames)) => {
            line(ui, format!("{state} · {name}"), if app.capture == Capture::Running { t.error } else { t.warning }, true);
            line(ui, format!("{} points · {} frames", thousands(points), thousands(frames as usize)), t.text_dim, false);
        }
        None => line(ui, state.to_string(), t.warning, true),
    }
    if app.marker_maps.capturing() {
        let n = app.overlay.as_ref().map_or(0, |o| o.map.len());
        let frames = app.marker_maps.captured_frames();
        reason(ui, &format!("Capturing the marker map · {n} markers in {frames} frames · Stop refines and saves it"), t.accent);
    }
    if let Some(s) = &app.tracking {
        line(ui, format!("Tracking {:?} · {:.2} mm RMS", s.state, s.rmse_mm), t.text_dim, false);
    }
    if let Some((text, warn)) = live_mask_state(app) {
        reason(ui, &text, if warn { t.warning } else { t.text_dim });
    }
    line(ui, "Setup locked while capturing · Stop (Space) ends the pass.", t.text_dim, false);
}

/// The compact form of the Next pass control: label and choice on one row, the consequence in the tooltip.
fn next_pass_inline(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let map_frame = app.scan_config.tracking == TrackingMode::GlobalMarker && app.marker_maps.chosen_map().is_some();
    if map_frame {
        line(ui, "Next pass: the marker map is the frame, no answer needed.", t.text_dim, false);
        return;
    }
    ui.horizontal(|ui| {
        ui.label(RichText::new("Next pass").font(fonts::semibold(t.font_small)).color(t.text));
        ui.add_enabled_ui(app.capture == Capture::Idle, |ui| {
            let mut start = if app.next_start == PassStart::SamePosition { 1 } else { 0 };
            let changed = kit::scope(ui, |ui| kit::segmented(ui, &mut start, &["Object moved", "Same position"], &[], &[]));
            if changed {
                app.next_start = if start == 1 { PassStart::SamePosition } else { PassStart::Moved };
            }
        })
        .response
        .on_hover_text(match app.next_start {
            PassStart::Moved => "The object was flipped or moved: the new pass is aligned afterwards on the Align tab.",
            PassStart::SamePosition => "Only if the object was not touched: the pass first finds its place on the scanned passes. Moved it? Choose Object moved.",
        });
    });
}

/// "Next pass: where is the object?" with its consequence in a few words.
fn next_pass_control(app: &mut ScanCraftApp, ui: &mut egui::Ui, column: bool) {
    let t = Tokens::get();
    let map_frame = app.scan_config.tracking == TrackingMode::GlobalMarker && app.marker_maps.chosen_map().is_some();
    ui.horizontal(|ui| {
        ui.label(RichText::new("Next pass").font(fonts::semibold(t.font_small)).color(t.text));
        if map_frame {
            ui.label(RichText::new("The marker map is the frame: no answer needed.").size(t.font_small).color(t.text_dim));
        }
    });
    if map_frame {
        return;
    }
    ui.add_enabled_ui(app.capture == Capture::Idle, |ui| {
        let mut start = if app.next_start == PassStart::SamePosition { 1 } else { 0 };
        let changed = kit::scope(ui, |ui| kit::segmented(ui, &mut start, &["Object moved", "Same position"], &[], &[]));
        if changed {
            app.next_start = if start == 1 { PassStart::SamePosition } else { PassStart::Moved };
        }
    });
    let (hint, tip) = match app.next_start {
        PassStart::Moved => ("→ aligned afterwards on the Align tab", "The object was flipped or moved: the new pass is aligned afterwards on the Align tab."),
        PassStart::SamePosition => ("→ finds its place on the scanned passes", "Only if the object was not touched: the pass first finds its place on the scanned passes. Moved it? Choose Object moved."),
    };
    if column {
        ui.add(egui::Label::new(RichText::new(hint).size(t.font_small).color(t.text_dim)).truncate()).on_hover_text(tip);
    } else {
        ui.label(RichText::new(hint).size(t.font_small).color(t.text_dim)).on_hover_text(tip);
    }
}

// --------------------------------------------------------------------------------------- Align

fn align(app: &mut ScanCraftApp, ui: &mut egui::Ui, room: Rect) {
    let t = Tokens::get();
    if app.align_preview.is_some() || app.poses_preview.is_some() || app.orient_preview.is_some() {
        line(ui, "A proposal is waiting for your decision", t.text, true);
        reason(ui, "Check it in the view and in the card on the right, then Accept or Reject. Nothing else changes until then.", t.text_dim);
        return;
    }
    let placed = app.passes.iter().filter(|p| p.meta.alignment.is_placed()).count();
    let reference = app.reference_pass().and_then(|id| app.passes.iter().find(|p| p.id == id)).map(|p| p.name.clone());
    let unaligned: Vec<String> = app.passes.iter().filter(|p| p.meta.alignment == AlignState::Unaligned).map(|p| p.name.clone()).collect();
    line(ui, format!("Reference {} · Aligned {placed} of {}", reference.unwrap_or_else(|| "—".into()), app.passes.len()), t.text, true);
    let next = if app.passes.len() < 2 {
        "Next: capture another pass (flip the object, or keep it in place and choose Same position).".to_string()
    } else if !unaligned.is_empty() {
        format!("To align: {} · Next: Align All previews every result before it is accepted.", unaligned.join(", "))
    } else if app.merged.is_none() {
        "All passes are aligned. Next: Refine All spreads the remaining errors, Merge fuses the included passes.".to_string()
    } else {
        "All passes are aligned and merged. Next: Clean or Mesh.".to_string()
    };
    line(ui, next, t.text_dim, false);
    let guesses: Vec<String> = app.passes.iter().filter(|p| p.meta.alignment.doubt().is_some()).map(|p| p.name.clone()).collect();
    if !guesses.is_empty() {
        reason(ui, &format!("Placed by a guess: {} · check before Merge", guesses.join(", ")), t.warning);
    }
    let _ = room;
    // Fixed ids: the lines above come and go, and a positional id would close the open popover.
    ui.push_id("dock_align_settings", |ui| {
        ui.horizontal(|ui| {
            let whole = app.settings.whole_scene;
            let default = !whole && app.settings.merge_outliers;
            let label = format!("Settings · {}{}", if whole { "whole scene" } else { "object only" }, if default { "" } else { " ●" });
            let resp = kit::button(ui, &label, kit::Button::Normal, true).on_hover_text("What Align and Merge use (object only or the whole scene) and Merge's outlier removal. A dot: not the defaults.");
            egui::Popup::menu(&resp).close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside).show(|ui| {
                ui.set_min_width(260.0);
                kit::scope(ui, |ui| {
                    let mut whole = app.settings.whole_scene;
                    if kit::checkbox(ui, "Use whole scene", &mut whole).on_hover_text("Turn on if the object itself is cut off. When off, no fit may push one pass below another's table.").changed() {
                        app.settings.whole_scene = whole;
                    }
                    kit::note(ui, if whole { "Alignment and Merge use everything the passes saw, the table included." } else { "Alignment and Merge use the object only, without the table and loose fragments." });
                    ui.add_space(Tokens::get().space_4);
                    kit::checkbox(ui, "Merge: remove outliers", &mut app.settings.merge_outliers);
                    ui.add_enabled_ui(app.settings.merge_outliers, |ui| {
                        kit::slider_row(ui, "σ threshold", &mut app.settings.merge_sigma, 1.0..=5.0, 1, "");
                    });
                    kit::note(ui, "Where passes overlap, the more accurate one wins (Laser > Full-field HD > VCSEL).");
                });
            });
        });
    });
}

// ---------------------------------------------------------------------------------------- Clean

fn clean(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    if let Some(id) = app.auto_isolation_pass() {
        let name = app.pass_name(id);
        let unsure = app.shown_proposal().and_then(|p| p.part(crate::model::CleanTarget::Pass(id))).is_some_and(|part| part.unsure);
        line(ui, format!("{name}: Merge uses the automatic object choice"), t.text, true);
        if unsure {
            reason(ui, "Not sure what the object is here, so its points keep the normal colours. Accept the choice, or keep the whole pass.", t.warning);
        } else {
            line(ui, "Red points are left out of Merge. Nothing happens unless you press one of these.", t.text_dim, false);
        }
        let why = app.edit_blocked();
        ui.horizontal(|ui| {
            if kit::button(ui, "Accept", kit::Button::Primary, why.is_none()).on_hover_text(why.unwrap_or("Make the automatic choice this pass's object: Merge takes exactly the points kept")).clicked() {
                app.accept_auto_isolation(id);
            }
            if kit::button(ui, "Keep Whole Pass", kit::Button::Normal, why.is_none()).on_hover_text(why.unwrap_or("The pass holds only the object: Merge takes every point")).clicked() {
                app.keep_whole_pass(id);
            }
        });
        return;
    }
    let targets = app.clean_targets();
    let cleaned = app.passes.iter().filter(|p| p.is_cleaned()).count();
    line(ui, format!("Works on {} · {} points", app.clean_targets_label(), thousands(app.clean_len())), if targets.is_empty() { t.text_dim } else { t.text }, true);
    line(ui, format!("Cleaned {cleaned} of {} passes", app.passes.len()), t.text_dim, false);
    reason(ui, "Tools work on each shown pass separately; hide the others (eye in the browser) to work on one. Next: Plane Cut, then Isolate Object.", t.text_dim);
}

// ----------------------------------------------------------------------------------------- Mesh

fn mesh(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    match app.mesh.as_ref().map(|m| m.analysis.clone()) {
        Some(a) => {
            line(
                ui,
                format!("{} triangles · {:.1} cm² · {}", thousands(a.triangle_count), a.surface_area_mm2 / 100.0, if a.is_watertight { "watertight".to_string() } else { format!("{} open edges", thousands(a.open_edges)) }),
                t.text,
                true,
            );
            line(
                ui,
                if a.is_watertight { format!("{} vertices · volume {:.1} cm³", thousands(a.vertex_count), a.volume_mm3 / 1000.0) } else { format!("{} vertices · open edges include the scan's border (Fill Holes / Make Solid close it)", thousands(a.vertex_count)) },
                t.text_dim,
                false,
            );
        }
        None => {
            line(ui, "No mesh yet", t.text_dim, true);
            reason(ui, "Next: Reconstruct builds a surface from the merged model when it is shown, else from the shown passes.", t.text_dim);
        }
    }
    if let Some(lines) = app.solid_offsets.clone() {
        let problems = lines.iter().filter(|l| l.problem).count();
        ui.push_id("dock_mesh_offsets", |ui| {
            let resp = kit::button(ui, &format!("Offsets ({}){}", lines.len(), if problems > 0 { " ●" } else { "" }), kit::Button::Normal, true).on_hover_text("The small moves Make Solid fitted to the passes");
            egui::Popup::menu(&resp).close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside).show(|ui| {
                ui.set_min_width(300.0);
                for l in &lines {
                    let r = ui.label(RichText::new(format!("{}: {}", l.label, l.text)).color(if l.problem { Tokens::get().warning } else { Tokens::get().text }));
                    if let Some(tip) = &l.tip {
                        r.on_hover_text(tip);
                    }
                }
            });
        });
    }
}

// --------------------------------------------------------------------------------------- Export

fn export(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let format = app.settings.export_format;
    let source = if format.needs_mesh() {
        app.mesh.as_ref().map(|m| format!("Mesh · {} triangles", thousands(m.analysis.triangle_count))).unwrap_or_else(|| "no mesh".into())
    } else {
        format!("{} · {} points", app.working_source(), thousands(app.working_len()))
    };
    line(ui, format!("{} → {}", source, format.label()), t.text, true);
    line(ui, format!("Saves to {}", app.export_target().display()), t.text_dim, false);
    reason(ui, "Next: pick the format with one of the buttons; its card sets the file name and exports.", t.text_dim);
}
