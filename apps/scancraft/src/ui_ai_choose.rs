//! "Capture: Everything / Only the Object" (Scan Setup and AI Object's card on Scan), and the large
//! colour picture the object is chosen in. What they do is in `app_only_object.rs`.

use eframe::egui::{self, Rect, Sense, pos2, vec2};
use scancraft_ui::kit::{self, Button, Surface};
use scancraft_ui::{Tokens, fonts};

use crate::app::only_object::ObjectState;
use crate::app::{Capture, FeedSet, InsetView, ScanCraftApp};
use crate::ui_panels::grey_because;

pub const EVERYTHING: &str = "Everything";
pub const ONLY_THE_OBJECT: &str = "Only the Object";

const CHOICE_TIP: &str = "Only the Object finds what you mark in the colour picture and leaves out the rest. Nothing is captured until it is found, or while it is lost. It works in passes with colour in Full-field HD, and in Hybrid HD by hand with Feature or Color tracking.";

/// The two segments. `locked`: why neither can be changed here.
pub fn choice(app: &mut ScanCraftApp, ui: &mut egui::Ui, locked: Option<&str>) {
    let on = app.settings.live_ai_segment;
    let only = app.only_object_blocked();
    let everything = locked.or(app.object_choice_fixed());
    let only = locked.or(only.as_deref());
    let mut i = usize::from(on);
    if kit::segmented(ui, &mut i, &[EVERYTHING, ONLY_THE_OBJECT], &[everything.is_none(), only.is_none()], &[everything, only]) && (i == 1) != on {
        if i == 1 {
            app.want_only_object();
        } else {
            app.choose_only_object(false);
        }
    }
}

/// Under the segments: why Only the Object does not work with this setup, and the button that
/// changes it. Returns whether there was a reason.
pub fn choice_problem(app: &mut ScanCraftApp, ui: &mut egui::Ui) -> bool {
    let t = Tokens::get();
    if app.connection.is_none() {
        return false;
    }
    let Some(why) = app.live_mask_off_reason() else { return false };
    let capturing = app.capture != Capture::Idle;
    if app.settings.live_ai_segment {
        let which = if capturing { "This pass is" } else { "The next pass is" };
        kit::status_line(ui, &format!("{which} captured whole · {why}"), t.warning);
    } else {
        kit::note(ui, &format!("Only the Object does not work with this setup · {why}"));
    }
    if let Some(fix) = app.only_object_fix() {
        ui.add_space(t.space_2);
        if kit::button(ui, fix.label(), Button::Normal, true).on_hover_text(fix.tip()).clicked() {
            app.apply_setup_fix(fix);
        }
    }
    true
}

/// The row "Capture" of the Scan Setup dialog, laid out as its Motion row.
pub fn setup_row(app: &mut ScanCraftApp, ui: &mut egui::Ui, locked: bool, label_w: f32) {
    let t = Tokens::get();
    let wide = ui.available_width() > 640.0;
    let hint = app.capture_choice_hint();
    ui.add_space(t.space_8);
    ui.horizontal(|ui| {
        ui.allocate_ui_with_layout(vec2(label_w, t.control_height), egui::Layout::left_to_right(egui::Align::Center), |ui| {
            ui.set_min_width(label_w);
            ui.label(egui::RichText::new("Capture").font(fonts::semibold(t.font_label)).color(t.form_ink)).on_hover_text(CHOICE_TIP);
        });
        ui.add_space(t.space_6);
        let w = if wide { 310.0 } else { ui.available_width().min(310.0).max(200.0) };
        ui.allocate_ui_with_layout(vec2(w, t.control_height), egui::Layout::top_down(egui::Align::Min), |ui| {
            ui.set_width(w);
            choice(app, ui, locked.then_some("Stop the capture first"));
        });
        if wide {
            ui.add_space(t.space_6);
            ui.add(egui::Label::new(egui::RichText::new(hint).size(t.font_small).color(t.form_dim)).wrap()).on_hover_text(CHOICE_TIP);
        }
    });
    if !wide {
        ui.add_space(t.space_2);
        ui.add(egui::Label::new(egui::RichText::new(hint).size(t.font_small).color(t.form_dim)).wrap()).on_hover_text(CHOICE_TIP);
    }
    choice_problem(app, ui);
}

/// The same choice at the top of the card: the label over the segments, which need its width.
pub fn card_row(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    ui.label(egui::RichText::new("Capture").size(t.font_label).color(t.dialog_label)).on_hover_text(CHOICE_TIP);
    ui.add_space(t.space_2);
    choice(app, ui, None);
    ui.add_space(t.space_2);
    if !choice_problem(app, ui) {
        kit::note_with_tip(ui, app.capture_choice_hint(), CHOICE_TIP);
    }
}

// ----------------------------------------------------------------------------- the large picture

/// Narrowest the large picture gets: its buttons in one row.
pub(crate) const MIN_W: f32 = 400.0;
const PAD: f32 = 8.0;

/// Where the large picture may be: over the 3D view, right of the camera column (`column_right`)
/// and left of the card or the triad (`right`), below the ribbon and an alert (`top`), above the
/// pill of the navigation bar (`bottom`). In a narrow window it goes over the camera column.
pub(crate) fn picture_room(view: Rect, column_right: f32, right: f32, top: f32, bottom: f32) -> Rect {
    let right = right.min(view.right() - kit::SHELL_GAP);
    let left = (column_right + kit::SHELL_GAP).min(right - MIN_W).max(view.left() + kit::SHELL_GAP);
    Rect::from_min_max(pos2(left, top), pos2(right, bottom.max(top + 120.0)))
}

/// The large colour picture to choose the object in ([`ScanCraftApp::object_picture_open`]).
/// Returns where the picture itself is.
pub fn object_picture(app: &mut ScanCraftApp, ctx: &egui::Context, room: Rect) -> Option<Rect> {
    let open = app.object_picture_open();
    app.live_ai.set_large_picture(open);
    if !open {
        return None;
    }
    // Its picture must be uploaded also with the Camera View closed or on another feed.
    app.feeds_shown.set(FeedSet { color: true, ..app.feeds_shown.get() });
    let t = Tokens::get();
    let tex = crate::ui_viewport::feed_texture(app, InsetView::Color).map(|tex| (tex.id(), tex.size_vec2()));
    let state = app.object_state();
    let (header_h, footer_h) = (t.form_header_height, t.form_button_height + 2.0 * PAD);
    // The camera's shape until its first picture is there.
    let size = tex.map_or(vec2(4.0, 3.0), |(_, s)| s.max(vec2(1.0, 1.0)));
    let scale = ((room.width() - 2.0 * PAD) / size.x).min((room.height() - header_h - footer_h - PAD) / size.y).max(0.0);
    let image = size * scale;
    let card = Rect::from_center_size(room.center(), vec2((image.x + 2.0 * PAD).max(MIN_W.min(room.width())), header_h + PAD + image.y + footer_h));
    let mut drawn = None;
    let mut act = None;
    let area = egui::Area::new(egui::Id::new("object_picture")).fixed_pos(card.min).order(egui::Order::Middle).constrain(false).show(ctx, |ui| {
        ui.set_clip_rect(card.expand(2.0));
        let (rect, _) = ui.allocate_exact_size(card.size(), Sense::click_and_drag());
        kit::paint_frame(ui.painter(), Surface::Feature, rect);
        // Header: what to do now, and ×.
        let close_rect = Rect::from_center_size(pos2(rect.right() - PAD - t.form_close_size / 2.0, rect.top() + header_h / 2.0), vec2(t.form_close_size, t.form_close_size));
        if kit::icon_button_at(ui, close_rect, "close", "Close", true).clicked() {
            act = Some(Act::Close);
        }
        let (text, colour) = headline(app, &state);
        let title = Rect::from_min_max(pos2(rect.left() + PAD + t.space_4, rect.top()), pos2(close_rect.left() - t.space_4, rect.top() + header_h));
        kit::paint_text(ui.painter(), title, &text, fonts::semibold(t.font_label), colour);
        let resp = ui.interact(title, ui.id().with("headline"), Sense::hover());
        resp.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Label, true, &text));
        resp.on_hover_text(crate::ui_viewport::OBJECT_GESTURES);

        // The picture, with the object in green.
        let slot = Rect::from_min_size(pos2(rect.center().x - image.x / 2.0, rect.top() + header_h + PAD), image);
        ui.painter().rect_filled(slot, 0.0, t.control_fill);
        match tex {
            Some((id, _)) => {
                ui.painter().image(id, slot, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), egui::Color32::WHITE);
                let resp = ui.interact(slot, ui.id().with("picture"), Sense::click_and_drag()).on_hover_cursor(egui::CursorIcon::Crosshair);
                // Only while an object is chosen: whatever forgets it takes the mode back
                // (`step_only_object`), and until that next app frame a click must choose anew,
                // as the switch shows.
                let exclude = app.ai_object.scan.click_excludes && app.object_chosen();
                crate::ui_viewport::live_mask_gestures(app, ui, &resp, slot, exclude);
                drawn = Some(slot);
            }
            None => {
                let galley = ui.painter().layout("Waiting for the colour picture…".to_string(), egui::FontId::proportional(t.font_body), t.text_dim, slot.width() - 16.0);
                ui.painter().galley(slot.center() - galley.size() * 0.5, galley, t.text_dim);
            }
        }

        let foot = Rect::from_min_max(pos2(rect.left() + PAD, rect.bottom() - footer_h + PAD), pos2(rect.right() - PAD, rect.bottom() - PAD));
        let mut foot = ui.new_child(egui::UiBuilder::new().max_rect(foot).layout(egui::Layout::right_to_left(egui::Align::Center)));
        if let Some(a) = footer(app, &mut foot, &state) {
            act = Some(a);
        }
    });
    // The pass inspector lies on the same ground in a narrow window.
    ctx.move_to_top(area.response.layer_id);
    match act {
        Some(Act::Close) => app.close_object_picture(),
        Some(Act::Everything) => app.choose_only_object(false),
        Some(Act::Again) => app.choose_object_again(),
        None => {}
    }
    drawn
}

enum Act {
    /// ×, and Done.
    Close,
    Everything,
    Again,
}

fn headline(app: &ScanCraftApp, state: &ObjectState) -> (String, egui::Color32) {
    let t = Tokens::get();
    if app.ai_object.scan.click_excludes && app.object_chosen() {
        return ("Click what does not belong to the object".into(), t.form_ink);
    }
    match state {
        ObjectState::GettingReady if app.object_chosen() => ("Getting the AI ready…".into(), t.agent_busy),
        ObjectState::Finding => ("Looking for the object…".into(), t.agent_busy),
        ObjectState::Chosen => ("The green object is captured: press Start, or mark another one".into(), t.agent_ok),
        ObjectState::Capturing => ("Object found: only the green part is captured".into(), t.agent_ok),
        ObjectState::Lost => ("Object lost: mark it again".into(), t.warning),
        ObjectState::Held(why) => (why.clone(), t.warning),
        _ => ("Drag a box round the object, or click it".into(), t.form_ink),
    }
}

/// The buttons, laid out from the right; what is left of the row is the switch for what a click
/// means.
fn footer(app: &mut ScanCraftApp, ui: &mut egui::Ui, state: &ObjectState) -> Option<Act> {
    let mut act = None;
    let chosen = app.object_chosen();
    if chosen || *state == ObjectState::Finding {
        if kit::button(ui, "Done", Button::Primary, true).on_hover_text("Close the picture; the object stays chosen").clicked() {
            act = Some(Act::Close);
        }
        // A lost object: the headline asks for the click, and nothing is forgotten before it.
        if *state != ObjectState::Lost && kit::button(ui, "Choose Again", Button::Normal, true).on_hover_text("Forget this object and choose another one").clicked() {
            act = Some(Act::Again);
        }
    } else {
        let why = app.object_choice_fixed();
        let r = kit::button(ui, "Capture Everything Instead", Button::Normal, why.is_none());
        let r = match why {
            Some(why) => grey_because(r, why),
            None => r.on_hover_text("Turn AI Object off: every surface in the depth range is captured"),
        };
        if r.clicked() {
            act = Some(Act::Everything);
        }
    }
    let mut i = usize::from(app.ai_object.scan.click_excludes && chosen);
    ui.allocate_ui_with_layout(vec2(ui.available_width().min(240.0), ui.available_height()), egui::Layout::left_to_right(egui::Align::Center), |ui| {
        if kit::segmented(ui, &mut i, &["Object", "Not the Object"], &[true, chosen], &[None, Some("Choose the object first")]) {
            app.ai_object.scan.click_excludes = i == 1;
        }
    });
    act
}
