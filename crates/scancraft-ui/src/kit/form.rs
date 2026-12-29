//! Dense form elements for feature cards.
//!
//! Ported from SolidCraft `crates/ui-egui/src/ui_kit/layout.rs` (`scope`, `sized_row_body`,
//! `section_heading`, `section_with_badge`), `choice.rs` (`segmented`), `checks.rs`
//! (`paint_box`, `checkbox_indeterminate`), `fields.rs` (`slider`, `dropdown`) and
//! `actions.rs` (`button_widget`).

use super::chrome::{dropdown_indicator, paint_text, paint_text_centered};
use crate::fonts;
use crate::theme::Tokens;
use egui::{Rect, Response, RichText, Sense, Ui, pos2, vec2};

/// Inherited dense-form styling: 28 pt controls, 5 pt row gap, control fill and border.
pub fn scope<R>(ui: &mut Ui, add: impl FnOnce(&mut Ui) -> R) -> R {
    ui.scope(|ui| {
        let t = Tokens::get();
        ui.spacing_mut().item_spacing = vec2(t.space_4, t.form_gap_y);
        ui.spacing_mut().interact_size.y = t.control_height;
        ui.spacing_mut().button_padding = vec2(t.space_8, t.space_4);
        ui.style_mut().text_styles.insert(egui::TextStyle::Body, egui::FontId::proportional(t.font_label));
        ui.style_mut().text_styles.insert(egui::TextStyle::Button, egui::FontId::proportional(t.font_label));
        ui.style_mut().text_styles.insert(egui::TextStyle::Monospace, egui::FontId::monospace(t.font_body));
        let visuals = ui.visuals_mut();
        visuals.weak_text_color = Some(t.form_dim);
        visuals.selection.stroke = egui::Stroke::new(1.0, t.form_primary);
        visuals.selection.bg_fill = t.selected_bg;
        visuals.widgets.noninteractive.bg_stroke = egui::Stroke::new(1.0, t.dialog_rule);
        for state in [&mut visuals.widgets.inactive, &mut visuals.widgets.hovered, &mut visuals.widgets.active, &mut visuals.widgets.open] {
            state.bg_fill = t.control_fill;
            state.weak_bg_fill = t.control_fill;
            state.bg_stroke = t.control_border_stroke(t.control_border);
            state.corner_radius = t.control_radius.into();
            state.expansion = 0.0;
            state.fg_stroke.color = t.form_ink;
        }
        visuals.widgets.hovered.bg_stroke = egui::Stroke::new(1.0, t.form_primary.gamma_multiply(0.7));
        visuals.widgets.active.bg_stroke = egui::Stroke::new(1.0, t.form_primary);
        ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
        add(ui)
    })
    .inner
}

/// A labelled row: the label column at the left (70 pt, or wider for a longer label), the control
/// filling the rest (`sized_row_body`).
pub fn row<R>(ui: &mut Ui, text: &str, control: impl FnOnce(&mut Ui) -> R) -> R {
    sized_row(ui, text, Tokens::get().control_height, control)
}

/// [`row`] at a given height.
pub fn sized_row<R>(ui: &mut Ui, text: &str, height: f32, control: impl FnOnce(&mut Ui) -> R) -> R {
    sized_row_with_response(ui, text, height, control).0
}

/// [`row`] that also returns the response of the whole row (label and control), so a tooltip
/// shows over the label too, not only over the control.
pub fn row_with_response<R>(ui: &mut Ui, text: &str, control: impl FnOnce(&mut Ui) -> R) -> (R, Response) {
    sized_row_with_response(ui, text, Tokens::get().control_height, control)
}

/// Label column floor of [`compact`] rows.
const COMPACT_LABEL_WIDTH: f32 = 54.0;

fn compact_id() -> egui::Id {
    egui::Id::new("kit_compact_rows")
}

fn is_compact(ui: &Ui) -> bool {
    ui.data(|d| d.get_temp::<bool>(compact_id())).unwrap_or(false)
}

/// Rows and sliders drawn inside `add` take less room: a 54 pt label column instead of 70 and a
/// value box sized for four digits and a unit, so a slider keeps a usable track in a narrow card
/// (the Camera View's settings column).
pub fn compact<R>(ui: &mut Ui, add: impl FnOnce(&mut Ui) -> R) -> R {
    let before = is_compact(ui);
    ui.data_mut(|d| d.insert_temp(compact_id(), true));
    let out = add(ui);
    ui.data_mut(|d| d.insert_temp(compact_id(), before));
    out
}

/// The label column's width for `text` in a row `width` wide: 70 pt, or wider for a longer label,
/// at most 45 % of the row; 0 without a label.
fn label_column(ui: &Ui, text: &str, width: f32) -> f32 {
    let t = Tokens::get();
    if text.is_empty() {
        return 0.0;
    }
    let floor = if is_compact(ui) { COMPACT_LABEL_WIDTH } else { t.form_label_width };
    let natural = ui.painter().layout_no_wrap(text.to_string(), egui::FontId::proportional(t.font_label), t.dialog_label).size().x.ceil();
    natural.max(floor).min(width * 0.45)
}

fn sized_row_with_response<R>(ui: &mut Ui, text: &str, height: f32, control: impl FnOnce(&mut Ui) -> R) -> (R, Response) {
    let t = Tokens::get();
    let width = ui.available_width();
    let (rect, response) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
    let label_width = label_column(ui, text, width);
    let label_rect = Rect::from_min_size(rect.min, vec2(label_width, rect.height()));
    if !text.is_empty() {
        paint_text(ui.painter(), label_rect, text, egui::FontId::proportional(t.font_label), t.dialog_label);
    }
    let gap = if text.is_empty() { 0.0 } else { t.space_8 };
    let control_rect = Rect::from_min_max(pos2((label_rect.right() + gap).min(rect.right()), rect.top()), rect.max);
    let inner = ui
        .scope_builder(egui::UiBuilder::new().id_salt(text).max_rect(control_rect).layout(egui::Layout::left_to_right(egui::Align::Center)), |ui| {
            ui.set_clip_rect(ui.clip_rect().intersect(control_rect.expand(2.0)));
            ui.spacing_mut().text_edit_width = control_rect.width();
            control(ui)
        })
        .inner;
    (inner, response)
}

/// A labelled row whose value is a [`status_line`] (dot and coloured text) that wraps: the row
/// grows to the wrapped text, where [`row`] keeps one control height and clips the lines after
/// the first. The label sits level with the first line. Returns the whole row's response, for a
/// tooltip over label and text.
pub fn status_row(ui: &mut Ui, text: &str, value: &str, color: egui::Color32) -> Response {
    let t = Tokens::get();
    let width = ui.available_width();
    let label_width = label_column(ui, text, width);
    let gap = if text.is_empty() { 0.0 } else { t.space_8 };
    let left = label_width + gap;
    let wrap = (width - left - t.space_14).max(10.0);
    let galley = ui.painter().layout(value.to_string(), egui::FontId::proportional(t.font_body), color, wrap);
    let line = galley.rows.first().map_or(t.font_body, |r| r.size.y);
    // The first line is centred in a control-high band, like a one-line row.
    let pad = ((t.control_height - line) / 2.0).max(0.0);
    let height = (galley.size().y + 2.0 * pad).max(t.control_height);
    let (rect, response) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
    if !text.is_empty() {
        let label_rect = Rect::from_min_size(rect.min, vec2(label_width, t.control_height));
        paint_text(ui.painter(), label_rect, text, egui::FontId::proportional(t.font_label), t.dialog_label);
    }
    let x = (rect.left() + left).min(rect.right());
    let top = rect.top() + pad;
    ui.painter().circle_filled(pos2(x + t.space_4, top + line / 2.0 + 1.0), t.space_3, color);
    ui.painter().galley(pos2(x + t.space_14, top), galley, color);
    response
}

/// The name of an item in a report list (a pass in the Align All card) on a full-width line of
/// its own, in the form ink: it wraps instead of being cut, so long names that differ only at the
/// end stay apart. Its details go under it, indented. Returns the line's response, for a tooltip.
pub fn item_heading(ui: &mut Ui, text: &str) -> Response {
    let t = Tokens::get();
    let width = ui.available_width();
    let galley = ui.painter().layout(text.to_string(), egui::FontId::proportional(t.font_label), t.form_ink, width.max(10.0));
    let (rect, response) = ui.allocate_exact_size(vec2(width, galley.size().y.max(t.space_16)), Sense::hover());
    ui.painter().galley(rect.min, galley, t.form_ink);
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Label, true, text));
    response
}

/// Upper-case semibold caption (`section_heading`).
pub fn section_heading(ui: &mut Ui, title: &str) {
    let t = Tokens::get();
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), t.space_16), Sense::hover());
    paint_text(ui.painter(), rect, &title.to_uppercase(), fonts::semibold(t.font_caption), t.form_dim);
}

/// A folding section: chevron, upper-case tracked caption and a rule to the right
/// (`section_with_badge`). Its open state persists.
pub fn section<R>(ui: &mut Ui, id: impl egui::AsIdSalt, title: &str, default_open: bool, add: impl FnOnce(&mut Ui) -> R) -> Option<R> {
    let t = Tokens::get();
    ui.add_space(t.space_2);
    let id = ui.make_persistent_id(id);
    let mut open = ui.ctx().data_mut(|data| data.get_persisted::<bool>(id)).unwrap_or(default_open);
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), t.control_height - t.space_4), Sense::click());
    if response.hovered() || response.has_focus() {
        ui.painter().rect_filled(rect.shrink2(vec2(0.0, 1.0)), t.radius_sm, t.hover);
    }
    let icon_rect = Rect::from_center_size(pos2(rect.left() + t.form_section_icon_size / 2.0, rect.center().y), vec2(t.form_section_icon_size, t.form_section_icon_size));
    super::chrome::disclosure(ui.painter(), icon_rect.center(), open, t.form_dim);
    let text_rect = Rect::from_min_max(pos2((icon_rect.right() + t.form_gap_y).min(rect.right()), rect.top()), rect.max);
    let caption = title.to_uppercase();
    let mut format = egui::TextFormat::simple(fonts::semibold(t.font_caption), t.form_dim);
    format.extra_letter_spacing = t.font_caption * t.font_section_tracking;
    let galley = ui.fonts_mut(|f| f.layout_job(egui::text::LayoutJob::single_section(caption, format)));
    let title_width = galley.size().x.ceil().min(text_rect.width());
    ui.painter().galley(pos2(text_rect.left(), text_rect.center().y - galley.size().y / 2.0), galley, t.form_dim);
    let rule_left = text_rect.left() + title_width + t.space_12;
    if rule_left < rect.right() {
        t.secondary_hline(ui.painter(), rule_left..=rect.right(), rect.center().y, t.dialog_rule);
    }
    response.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::CollapsingHeader, ui.is_enabled(), open, title));
    if response.clicked() {
        open = !open;
    }
    ui.ctx().data_mut(|data| data.insert_persisted(id, open));
    open.then(|| ui.push_id(id, |ui| add(ui)).inner)
}

/// The closed "Details" fold, the same in every card and dialog: figures, engine names and raw
/// error texts that only help when something is wrong. What the user needs stays outside it.
pub fn details<R>(ui: &mut Ui, id: impl egui::AsIdSalt, add: impl FnOnce(&mut Ui) -> R) -> Option<R> {
    section(ui, id, "Details", false, add)
}

/// Segments in one control (`segmented`); `enabled` may be shorter than `options` (missing
/// entries are enabled). `reasons` give disabled segments their tooltip. The shares are equal
/// unless a label does not fit its equal share (measured in the semibold the selected segment
/// uses, the widest a label gets): then the width follows the labels, so a long word like
/// "Rectangle" is not cut off at the card's normal width.
pub fn segmented(ui: &mut Ui, selected: &mut usize, options: &[&str], enabled: &[bool], reasons: &[Option<&str>]) -> bool {
    let t = Tokens::get();
    let font_size = t.font_label;
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), t.control_height), Sense::hover());
    ui.painter().rect_filled(rect, t.control_radius, t.control_fill);
    let n = options.len().max(1);
    let equal = rect.width() / n as f32;
    // What a segment needs for its label to show in full: the semibold galley plus the margin
    // `text_rect` keeps (`segment.width() - t.space_8`).
    let needed: Vec<f32> = options
        .iter()
        .map(|text| ui.painter().layout_no_wrap((*text).to_string(), fonts::semibold(font_size), t.form_ink).size().x + t.space_8)
        .collect();
    let shares: Vec<f32> = if options.is_empty() || needed.iter().all(|w| *w <= equal) {
        vec![equal; options.len()]
    } else {
        let sum: f32 = needed.iter().sum();
        if sum > 0.0 { needed.iter().map(|w| rect.width() * w / sum).collect() } else { vec![equal; options.len()] }
    };
    let mut clicked = false;
    let mut left = rect.left();
    for (index, text) in options.iter().enumerate() {
        let width = shares.get(index).copied().unwrap_or(equal);
        let segment = Rect::from_min_size(pos2(left, rect.top()), vec2(width, rect.height()));
        left += width;
        let segment_enabled = ui.is_enabled() && enabled.get(index).copied().unwrap_or(true);
        let id = ui.make_persistent_id(("segment", index, *text));
        let response = ui.interact(segment, id, if segment_enabled { Sense::click() } else { Sense::hover() });
        let on = *selected == index;
        let rounding = egui::CornerRadius {
            nw: if index == 0 { t.control_radius } else { 0 },
            sw: if index == 0 { t.control_radius } else { 0 },
            ne: if index + 1 == options.len() { t.control_radius } else { 0 },
            se: if index + 1 == options.len() { t.control_radius } else { 0 },
        };
        if on || (response.hovered() && segment_enabled) {
            ui.painter().rect_filled(segment, rounding, if on { t.selected_bg } else { t.hover });
        }
        if index > 0 {
            ui.painter().vline(segment.left(), segment.y_range(), t.control_border_stroke(t.control_border));
        }
        let font = if on { fonts::semibold(font_size) } else { egui::FontId::proportional(font_size) };
        let ink = if !segment_enabled {
            t.form_dim.gamma_multiply(0.6)
        } else if on {
            t.selected_ink
        } else {
            t.form_ink
        };
        let galley = ui.painter().layout_no_wrap((*text).to_string(), font.clone(), ink);
        let text_rect = Rect::from_center_size(segment.center(), vec2(galley.size().x.min(segment.width() - t.space_8), segment.height()));
        paint_text(ui.painter(), text_rect, text, font, ink);
        response.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Button, segment_enabled, on, *text));
        let response = match reasons.get(index).copied().flatten() {
            Some(reason) if !segment_enabled => response.on_hover_text(reason),
            _ => response.on_hover_text(*text),
        };
        if response.clicked() && segment_enabled {
            *selected = index;
            clicked = true;
        }
    }
    ui.painter().rect_stroke(rect, t.control_radius, t.control_border_stroke(t.control_border), egui::StrokeKind::Inside);
    clicked
}

fn paint_box(ui: &Ui, square: Rect, response: &Response, on: bool) {
    let t = Tokens::get();
    let border = if on || response.hovered() || response.has_focus() { t.form_primary } else { t.control_border };
    let fill = if on {
        t.form_primary_fill
    } else if response.hovered() {
        t.hover
    } else {
        t.control_fill
    };
    ui.painter().rect(square, t.radius_sm, fill, egui::Stroke::new(1.0, border), egui::StrokeKind::Inside);
    if on {
        let mark = square.shrink(t.space_3);
        let points = vec![mark.left_center(), mark.center_bottom(), mark.right_top()];
        ui.painter().add(egui::Shape::line(points, egui::Stroke::new(t.space_2, t.on_accent)));
    }
}

/// The kit checkbox (`checkbox_indeterminate` without the mixed state). A label too long for one
/// line wraps onto further lines (the box stays level with the first) instead of being cut.
pub fn checkbox(ui: &mut Ui, label: &str, value: &mut bool) -> Response {
    let t = Tokens::get();
    let font = egui::FontId::proportional(t.font_label);
    let gap = if label.is_empty() { 0.0 } else { t.space_6 };
    let text_width = (ui.available_width() - t.space_14 - gap).max(40.0);
    let galley = ui.painter().layout(label.to_owned(), font.clone(), t.form_ink, text_width);
    let height = t.form_checkbox_height.max(galley.size().y);
    let width = (t.space_14 + gap + galley.size().x).max(ui.spacing().interact_size.y).min(ui.available_width());
    let (rect, mut response) = ui.allocate_exact_size(vec2(width, height), Sense::click());
    if response.clicked() {
        *value = !*value;
        response.mark_changed();
    }
    let ppp = ui.ctx().pixels_per_point();
    let min = pos2(rect.left(), rect.top() + (t.form_checkbox_height - t.space_14) / 2.0);
    let square = Rect::from_min_size(pos2((min.x * ppp).round() / ppp, (min.y * ppp).round() / ppp), vec2(t.space_14, t.space_14));
    paint_box(ui, square, &response, *value);
    let ink = if ui.is_enabled() { t.form_ink } else { t.form_dim };
    let text_rect = Rect::from_min_max(pos2((square.right() + gap).min(rect.right()), rect.top()), rect.max);
    ui.painter().with_clip_rect(ui.clip_rect().intersect(text_rect)).galley(text_rect.min, galley, ink);
    response.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Checkbox, ui.is_enabled(), *value, label));
    response
}

/// The width a slider's value editor reserves: at least "0000.00 mm", so the sliders of a card
/// normally share one editor width and their tracks start and end at the same place. A range or
/// value wider than that sample widens the editor for that slider alone rather than cutting it
/// (the card's other sliders keep their width).
fn slider_editor_width(ui: &Ui, text_width: f32) -> f32 {
    let t = Tokens::get();
    let font = egui::TextStyle::Monospace.resolve(ui.style());
    let sample_text = if is_compact(ui) { "00.00 ms" } else { "0000.00 mm" };
    let sample = ui.painter().layout_no_wrap(sample_text.to_string(), font, t.form_ink).size().x.ceil();
    (sample.max(text_width) + ui.spacing().button_padding.x * 2.0).max(ui.spacing().interact_size.x)
}

/// The track length a slider gets in `ui` with a value editor `editor_width` wide.
fn slider_track_width(ui: &Ui, editor_width: f32) -> f32 {
    let t = Tokens::get();
    let reserved = (editor_width + ui.spacing().item_spacing.x).max(t.space_24 * 2.0 + t.space_4);
    (ui.available_width() - reserved).max(t.space_24)
}

/// The kit slider: a 4 pt track with the filled part in the primary colour and a ring thumb,
/// with egui's value editor at the right (`fields::slider`).
pub fn slider<T: egui::emath::Numeric>(ui: &mut Ui, value: &mut T, range: std::ops::RangeInclusive<T>, decimals: usize, suffix: &str) -> Response {
    scope(ui, |ui| {
        let t = Tokens::get();
        let limits = (range.start().to_f64(), range.end().to_f64());
        let font = egui::TextStyle::Monospace.resolve(ui.style());
        let fmt = |v: f64| if suffix.is_empty() { format!("{v:.decimals$}") } else { format!("{v:.decimals$} {suffix}") };
        let text_width = [limits.0, limits.1, value.to_f64()]
            .into_iter()
            .map(|v| ui.painter().layout_no_wrap(fmt(v), font.clone(), t.form_ink).size().x.ceil())
            .fold(0.0, f32::max);
        let editor_width = slider_editor_width(ui, text_width);
        ui.spacing_mut().slider_width = slider_track_width(ui, editor_width);
        // egui's value editor takes `interact_size` as its minimum: give it the reserved editor
        // width, so the card's tracks end at the same place and the value boxes line up.
        ui.spacing_mut().interact_size.x = editor_width;
        let suffix = suffix.to_string();
        let mut widget = egui::Slider::new(value, range)
            .handle_shape(egui::style::HandleShape::Circle)
            .custom_formatter(move |v, _| if suffix.is_empty() { format!("{v:.decimals$}") } else { format!("{v:.decimals$} {suffix}") })
            .custom_parser(|s| s.split_whitespace().next().and_then(|n| n.parse::<f64>().ok()));
        if decimals == 0 {
            widget = widget.integer();
        }
        ui.style_mut().drag_value_text_style = egui::TextStyle::Monospace;
        let response = ui.add(widget);
        let slider = Rect::from_min_size(response.rect.min, vec2(ui.spacing().slider_width, response.rect.height()));
        ui.painter().rect_filled(slider.with_min_x(slider.left() - 2.0).with_max_x(slider.right() + 1.0), 0.0, t.dialog_body);
        let input_radius = ui.text_style_height(&egui::TextStyle::Body).max(ui.spacing().interact_size.y) / 2.5;
        let track = Rect::from_center_size(slider.center(), vec2((slider.width() - input_radius * 2.0).max(0.0), t.space_4));
        let fraction = if limits.1 != limits.0 { ((value.to_f64() - limits.0) / (limits.1 - limits.0)).clamp(0.0, 1.0) as f32 } else { 0.0 };
        let primary = if ui.is_enabled() { t.form_primary } else { t.form_dim.gamma_multiply(0.6) };
        let center = pos2(egui::lerp(track.x_range(), fraction), track.center().y);
        ui.painter().rect_filled(track, t.control_radius, t.dialog_rule);
        ui.painter().rect_filled(Rect::from_min_max(track.min, pos2(center.x, track.bottom())), t.control_radius, primary);
        ui.painter().circle(center, t.space_8, t.control_fill, egui::Stroke::new(t.space_2, primary));
        response
    })
}

/// Form rows that a hardware control acts on now (the scanner's + / − buttons): with `on` they
/// get a soft highlight with a thin outline and an accent bar at the left edge (in the card's
/// side margin); without, they are drawn as they are. No tooltip of its own: a hover-only area on
/// top could take the hover from the row's controls. Returns the rows' rect.
pub fn marked<R>(ui: &mut Ui, on: bool, add: impl FnOnce(&mut Ui) -> R) -> (R, Rect) {
    let t = Tokens::get();
    let background = ui.painter().add(egui::Shape::Noop);
    let top = ui.cursor().top();
    let inner = add(ui);
    let rect = Rect::from_min_max(pos2(ui.max_rect().left(), top), pos2(ui.max_rect().right(), ui.min_rect().bottom()));
    if on {
        let band = rect.expand2(vec2(MARK_BAND_OUTSET, 1.0));
        ui.painter().set(background, egui::Shape::rect_filled(band, t.control_radius, t.selected_bg));
        // An outline on top as well: a slider covers its own track area with the card colour.
        ui.painter().rect_stroke(band, t.control_radius, egui::Stroke::new(1.0, t.form_primary.gamma_multiply(0.5)), egui::StrokeKind::Inside);
        ui.painter().rect_filled(Rect::from_min_max(band.min, pos2(band.left() + MARK_BAR_WIDTH, band.bottom())), 1.0, t.form_primary);
    }
    (inner, rect)
}

/// How far [`marked`]'s highlight reaches past the rows at each side, and its accent bar's width.
pub const MARK_BAND_OUTSET: f32 = 4.0;
pub const MARK_BAR_WIDTH: f32 = 2.0;

/// A labelled slider row.
pub fn slider_row<T: egui::emath::Numeric>(ui: &mut Ui, label: &str, value: &mut T, range: std::ops::RangeInclusive<T>, decimals: usize, suffix: &str) -> Response {
    row(ui, label, |ui| slider(ui, value, range, decimals, suffix))
}

/// Button kinds (`ui_kit::Button`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Button {
    Normal,
    Primary,
    Ghost,
    /// Destructive commands: red ink and border, filled red on hover.
    Danger,
}

fn label_width(ui: &Ui, label: &str) -> f32 {
    let t = Tokens::get();
    ui.painter().layout_no_wrap(label.to_string(), egui::FontId::proportional(t.font_label), t.form_ink).size().x
}

/// Paints a button's face into `rect`: fill, border and the centred label (ellipsised).
fn paint_button(ui: &Ui, rect: Rect, label: &str, kind: Button, enabled: bool, hovered: bool) {
    let t = Tokens::get();
    let hovered = enabled && hovered;
    let (fill, border, ink) = if !enabled {
        // Dimmed, but the kind stays recognisable (primary keeps its fill, danger its red).
        match kind {
            Button::Primary => (t.form_primary_fill.gamma_multiply(0.35), egui::Stroke::NONE, t.on_accent.gamma_multiply(0.5)),
            Button::Ghost => (egui::Color32::TRANSPARENT, egui::Stroke::NONE, t.text_dim.gamma_multiply(0.6)),
            Button::Normal => (
                t.control_fill.gamma_multiply(0.5),
                egui::Stroke::new(1.0, t.control_border.gamma_multiply(0.5)),
                t.text_dim.gamma_multiply(0.6),
            ),
            Button::Danger => (
                t.control_fill.gamma_multiply(0.5),
                egui::Stroke::new(1.0, t.form_error.gamma_multiply(0.4)),
                t.form_error.gamma_multiply(0.4),
            ),
        }
    } else {
        match kind {
            Button::Primary => (t.form_primary_fill, egui::Stroke::NONE, t.on_accent),
            Button::Ghost => (egui::Color32::TRANSPARENT, egui::Stroke::NONE, t.form_ink),
            Button::Normal => (t.control_fill, egui::Stroke::new(1.0, if hovered { t.form_primary.gamma_multiply(0.7) } else { t.control_border }), t.form_ink),
            Button::Danger => (
                if hovered { t.form_error_fill } else { t.control_fill },
                egui::Stroke::new(1.0, t.form_error.gamma_multiply(if hovered { 0.9 } else { 0.6 })),
                t.form_error,
            ),
        }
    };
    if fill != egui::Color32::TRANSPARENT || border != egui::Stroke::NONE {
        ui.painter().rect(rect, t.control_radius, fill, border, egui::StrokeKind::Inside);
    }
    paint_text_centered(ui.painter(), rect.shrink2(vec2(t.space_8, 0.0)), label, egui::FontId::proportional(t.font_label), ink);
}

/// Interacts with a fixed `rect` as a button and paints it (`button_widget`).
fn button_at(ui: &mut Ui, rect: Rect, label: &str, kind: Button, enabled: bool) -> Response {
    let t = Tokens::get();
    let enabled = enabled && ui.is_enabled();
    let id = ui.make_persistent_id(("kit_button", rect.min.x.to_bits(), rect.min.y.to_bits(), label));
    let response = ui.interact(rect, id, if enabled { Sense::click() } else { Sense::hover() });
    paint_button(ui, rect, label, kind, enabled, response.hovered());
    if response.has_focus() {
        ui.painter().rect_stroke(rect.expand(1.0), t.control_radius.saturating_add(1), egui::Stroke::new(1.0, t.form_primary), egui::StrokeKind::Inside);
    }
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, enabled, label));
    if enabled && response.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    response
}

/// The width [`button`] takes for `label`: the text plus the face's own inset on both sides
/// (`paint_button` ellipsises into the rect shrunk by `space_8`, so the padding must be that).
pub fn button_width(ui: &Ui, label: &str) -> f32 {
    let t = Tokens::get();
    (label_width(ui, label) + 2.0 * t.space_8).max(t.space_24 * 2.5)
}

/// The kit button (`button_widget`).
pub fn button(ui: &mut Ui, label: &str, kind: Button, enabled: bool) -> Response {
    let t = Tokens::get();
    let width = button_width(ui, label);
    let (rect, _) = ui.allocate_exact_size(vec2(width, t.form_button_height), Sense::hover());
    button_at(ui, rect, label, kind, enabled)
}

/// A full-width button (used for actions inside a section); its label is centred.
pub fn wide_button(ui: &mut Ui, label: &str, kind: Button, enabled: bool) -> Response {
    let t = Tokens::get();
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), t.form_button_height), Sense::hover());
    button_at(ui, rect, label, kind, enabled)
}

/// A read-only value in a row, drawn in a field-shaped well (SolidCraft's selection field look),
/// dim when `dim`.
pub fn value_field(ui: &mut Ui, text: &str, dim: bool) -> Response {
    let t = Tokens::get();
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), t.control_height), Sense::hover());
    ui.painter().rect(rect, t.control_radius, t.field, t.control_border_stroke(t.dialog_rule), egui::StrokeKind::Inside);
    let inner = rect.shrink2(vec2(t.form_inset, 0.0));
    paint_text(ui.painter(), inner, text, egui::FontId::proportional(t.font_label), if dim { t.form_dim } else { t.form_ink });
    response
}

/// Plain value text at the control column (no well): for read-outs in a properties list.
pub fn value_text(ui: &mut Ui, text: &str, dim: bool) -> Response {
    let t = Tokens::get();
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), t.control_height), Sense::hover());
    paint_text(ui.painter(), rect, text, egui::FontId::proportional(t.font_label), if dim { t.form_dim } else { t.form_ink });
    response
}

/// A single-line text field of a form: the form's control height, the text vertically centred,
/// egui's default inner margin (`Margin::symmetric(4, 2)`). Every text field of a card goes
/// through this, so two fields one above the other are the same height with the same margins
/// (a plain `TextEdit` is only as tall as its text).
pub fn text_edit<'t>(ui: &Ui, text: &'t mut dyn egui::TextBuffer) -> egui::TextEdit<'t> {
    egui::TextEdit::singleline(text)
        .font(egui::TextStyle::Body.resolve(ui.style()))
        .min_size(vec2(0.0, Tokens::get().control_height))
        .vertical_align(egui::Align::Center)
}

/// The kit dropdown: a control-shaped button with a chevron; options in a popup list.
pub fn dropdown(ui: &mut Ui, id: impl egui::AsIdSalt, selected: &mut usize, options: &[&str], enabled: &[bool]) -> bool {
    dropdown_with_reasons(ui, id, selected, options, enabled, &[])
}

/// [`dropdown`] whose disabled options say why under their label, in the list itself (SolidCraft's
/// drop-down rows carry their disabled reason the same way).
pub fn dropdown_with_reasons(ui: &mut Ui, id: impl egui::AsIdSalt, selected: &mut usize, options: &[&str], enabled: &[bool], reasons: &[Option<&str>]) -> bool {
    let t = Tokens::get();
    let current = options.get(*selected).copied().unwrap_or("—");
    let mut changed = false;
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), t.control_height), Sense::click());
    let popup_id = ui.make_persistent_id(id).with("popup");
    let open = egui::Popup::is_id_open(ui.ctx(), popup_id);
    let border = if response.hovered() || open { t.form_primary.gamma_multiply(0.7) } else { t.control_border };
    let fill = if ui.is_enabled() { t.control_fill } else { t.field };
    ui.painter().rect(rect, t.control_radius, fill, egui::Stroke::new(1.0, border), egui::StrokeKind::Inside);
    let chevron = Rect::from_center_size(pos2(rect.right() - t.form_inset - 5.0, rect.center().y), vec2(10.0, 10.0));
    dropdown_indicator(ui.painter(), chevron, t.text_dim);
    let text_rect = Rect::from_min_max(pos2(rect.left() + t.form_inset, rect.top()), pos2(chevron.left() - t.space_4, rect.bottom()));
    paint_text(ui.painter(), text_rect, current, egui::FontId::proportional(t.font_label), if ui.is_enabled() { t.form_ink } else { t.form_dim });
    let width = rect.width().max(220.0);
    egui::Popup::menu(&response).id(popup_id).close_behavior(egui::PopupCloseBehavior::CloseOnClick).show(|ui| {
        ui.set_min_width(width);
        ui.spacing_mut().item_spacing.y = 1.0;
        for (index, option) in options.iter().enumerate() {
            let ok = enabled.get(index).copied().unwrap_or(true);
            let reason = if ok { None } else { reasons.get(index).copied().flatten() };
            let reason_galley = reason.map(|r| ui.painter().layout(r.to_string(), egui::FontId::proportional(t.font_small), t.text_dim, width - 2.0 * t.space_8));
            let h = 24.0 + reason_galley.as_ref().map_or(0.0, |g| g.size().y + t.space_2);
            let (row, resp) = ui.allocate_exact_size(vec2(width, h), if ok { Sense::click() } else { Sense::hover() });
            let on = *selected == index;
            if on {
                ui.painter().rect_filled(row, t.radius_sm, t.selected_bg);
            } else if ok && resp.hovered() {
                ui.painter().rect_filled(row, t.radius_sm, t.hover);
            }
            let ink = if !ok { t.text_dim } else if on { t.selected_ink } else { t.form_ink };
            let font = if on { crate::fonts::semibold(t.font_label) } else { egui::FontId::proportional(t.font_label) };
            ui.painter().text(pos2(row.left() + t.space_8, row.top() + 12.0), egui::Align2::LEFT_CENTER, *option, font, ink);
            if let Some(g) = reason_galley {
                ui.painter().galley(pos2(row.left() + t.space_8, row.top() + 22.0), g, t.text_dim);
            }
            resp.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::SelectableLabel, ok, on, *option));
            if ok && resp.clicked() {
                *selected = index;
                changed = true;
            }
        }
    });
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::ComboBox, true, current));
    changed
}

/// A dim, wrapping note under the controls (`Text::Note`).
pub fn note(ui: &mut Ui, text: &str) -> Response {
    let t = Tokens::get();
    ui.add(egui::Label::new(RichText::new(text).size(t.font_small).color(t.text_dim)).wrap())
}

/// [`note`] that carries a tooltip; a dim marker after the text shows there is one (the "ⓘ"
/// glyph when the font has it, else the help icon when the icon set does, else no marker). The
/// marker is painted at the end of the last text row, so it never lands on a line of its own.
pub fn note_with_tip(ui: &mut Ui, text: &str, tip: &str) -> Response {
    let t = Tokens::get();
    let font = egui::FontId::proportional(t.font_small);
    let info_glyph = ui.ctx().fonts_mut(|f| f.has_glyph(&font, '\u{24D8}'));
    let help_icon = !info_glyph && crate::icons::exists("help");
    if !info_glyph && !help_icon {
        return note(ui, text).on_hover_text(tip);
    }
    let marker_w = t.space_4 + if help_icon { t.font_small + 2.0 } else { t.font_small };
    let wrap = (ui.available_width() - marker_w).max(40.0);
    let galley = ui.painter().layout(text.to_string(), font.clone(), t.text_dim, wrap);
    let height = galley.size().y.max(t.font_small + 2.0);
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), height), Sense::hover());
    ui.painter().galley(rect.min, galley.clone(), t.text_dim);
    if let Some(row) = galley.rows.last() {
        let x = rect.left() + row.rect_without_leading_space().right() + t.space_4;
        let y = rect.top() + row.pos.y + row.size.y / 2.0;
        if info_glyph {
            ui.painter().text(pos2(x, y), egui::Align2::LEFT_CENTER, "\u{24D8}", font, t.text_dim);
        } else {
            let size = t.font_small + 2.0;
            crate::icons::paint_ink(ui.painter(), Rect::from_center_size(pos2(x + size / 2.0, y), vec2(size, size)), "help", t.text_dim);
        }
    }
    response.on_hover_text(tip)
}

/// A coloured one-line status message with a dot (`status_line`).
pub fn status_line(ui: &mut Ui, text: &str, color: egui::Color32) {
    let t = Tokens::get();
    let galley = ui.painter().layout(text.to_string(), egui::FontId::proportional(t.font_body), color, (ui.available_width() - t.space_14).max(10.0));
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), galley.size().y.max(t.space_16)), Sense::hover());
    ui.painter().circle_filled(pos2(rect.left() + t.space_4, rect.top() + galley.size().y.min(t.space_16) / 2.0 + 1.0), t.space_3, color);
    ui.painter().galley(pos2(rect.left() + t.space_14, rect.top()), galley, color);
}

/// An entry in a context menu: closes the menu and returns true when clicked; a disabled entry
/// shows `disabled_reason` on hover; `Button::Danger` draws the label in the error ink.
pub fn menu_item(ui: &mut Ui, label: &str, kind: Button, enabled: bool, disabled_reason: &str) -> bool {
    let t = Tokens::get();
    let text = match kind {
        Button::Danger => RichText::new(label).color(t.form_error),
        _ => RichText::new(label),
    };
    let response = ui.add_enabled(enabled, egui::Button::new(text));
    let response = if disabled_reason.is_empty() { response } else { response.on_disabled_hover_text(disabled_reason) };
    if response.clicked() {
        ui.close();
        true
    } else {
        false
    }
}

/// The buttons a card or dialog offers for a decision.
#[derive(Clone, Copy)]
pub struct Actions<'a> {
    /// Label and enabled flag of the primary action at the bottom right.
    pub primary: Option<(&'a str, bool)>,
    /// Hover text for the primary, shown also when it is disabled (the blocked reason).
    pub primary_tip: Option<&'a str>,
    /// The button directly left of the primary: Cancel, or a secondary command.
    pub cancel: Option<&'a str>,
    /// The cancel button's enabled flag (default true).
    pub cancel_enabled: bool,
    /// A destructive action apart at the left (`Button::Danger`).
    pub destructive: Option<(&'a str, bool)>,
}

impl<'a> Default for Actions<'a> {
    fn default() -> Self {
        Self { primary: None, primary_tip: None, cancel: None, cancel_enabled: true, destructive: None }
    }
}

/// Which action button was clicked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Choice {
    Primary,
    Cancel,
    Destructive,
}

/// The buttons [`action_row`] / [`dialog_footer`] drew, and the click if any.
pub struct ActionsResponse {
    pub choice: Option<Choice>,
    pub primary: Option<Response>,
    pub cancel: Option<Response>,
    pub destructive: Option<Response>,
}

/// The action buttons inside `rect`: the destructive one at the left edge, the primary at the
/// right edge, cancel directly left of it with a `space_6` gap. When the row is too narrow the
/// primary and cancel keep their place and the destructive button shrinks (never overlaps).
fn actions_in(ui: &mut Ui, rect: Rect, actions: &Actions) -> ActionsResponse {
    let t = Tokens::get();
    let mut out = ActionsResponse { choice: None, primary: None, cancel: None, destructive: None };
    let mut child = ui.new_child(egui::UiBuilder::new().max_rect(rect));
    let y = rect.center().y - t.form_button_height / 2.0;
    let width = |ui: &Ui, label: &str| (label_width(ui, label) + 2.0 * t.space_16).max(t.space_24 * 2.5);
    let mut right = rect.right();
    if let Some((label, enabled)) = actions.primary {
        let w = width(&child, label).min(rect.width());
        let r = Rect::from_min_size(pos2(right - w, y), vec2(w, t.form_button_height));
        right = r.left() - t.space_6;
        let resp = button_at(&mut child, r, label, Button::Primary, enabled);
        let resp = match actions.primary_tip {
            Some(tip) => resp.on_hover_text(tip),
            None => resp,
        };
        if resp.clicked() {
            out.choice = Some(Choice::Primary);
        }
        out.primary = Some(resp);
    }
    if let Some(label) = actions.cancel {
        let w = width(&child, label).min(rect.width());
        let r = Rect::from_min_size(pos2((right - w).max(rect.left()), y), vec2(w, t.form_button_height));
        right = r.left() - t.space_6;
        let resp = button_at(&mut child, r, label, Button::Normal, actions.cancel_enabled);
        if resp.clicked() {
            out.choice = Some(Choice::Cancel);
        }
        out.cancel = Some(resp);
    }
    if let Some((label, enabled)) = actions.destructive {
        let w = width(&child, label).min(right.max(rect.left()) - rect.left());
        if w > 4.0 {
            let r = Rect::from_min_size(pos2(rect.left(), y), vec2(w, t.form_button_height));
            let resp = button_at(&mut child, r, label, Button::Danger, enabled);
            if resp.clicked() {
                out.choice = Some(Choice::Destructive);
            }
            out.destructive = Some(resp);
        }
    }
    out
}

/// One row of action buttons in a panel body, full available width, `form_button_height` high.
pub fn action_row(ui: &mut Ui, actions: &Actions) -> ActionsResponse {
    let t = Tokens::get();
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), t.form_button_height), Sense::hover());
    actions_in(ui, rect, actions)
}

/// A card or dialog's footer band: `form_footer_height` high, the row vertically centred, inset
/// `space_12` left and right.
pub fn dialog_footer(ui: &mut Ui, actions: &Actions) -> ActionsResponse {
    let t = Tokens::get();
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), t.form_footer_height), Sense::hover());
    actions_in(ui, rect.shrink2(vec2(t.space_12, 0.0)), actions)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Runs `add` in a fresh headless context and returns the layout row plus what it produced.
    fn run<R>(add: impl FnMut(&mut Ui) -> R) -> (Rect, R) {
        let ctx = egui::Context::default();
        let mut add = add;
        let mut out = None;
        let _ = crate::test_frame::run_ui(&ctx, egui::RawInput::default(), |ui| {
            let row = Rect::from_min_size(ui.cursor().min, vec2(ui.available_width(), Tokens::get().form_footer_height));
            out = Some((row, add(ui)));
        });
        out.unwrap()
    }

    #[test]
    fn segmented_gives_a_long_label_its_width_instead_of_cutting_it_off() {
        // The Select Points mode row at the card's normal width (240 pt): "Rectangle" used to be
        // ellipsized in its equal quarter. Now every label's segment is wide enough for the label
        // in the font the segment is painted with, and short labels keep equal shares.
        let ctx = egui::Context::default();
        fonts::install(&ctx);
        let t = Tokens::get();
        let run_row = |options: &[&str], selected: usize| -> (Vec<f32>, Vec<String>) {
            let mut sel = selected;
            let input = egui::RawInput { screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(240.0, 800.0))), ..Default::default() };
            let out = crate::test_frame::run_ui(&ctx, input, |ui| {
                segmented(ui, &mut sel, options, &[], &[]);
            });
            let mut seps: Vec<f32> = Vec::new();
            let mut texts: Vec<String> = Vec::new();
            fn walk(shape: &egui::Shape, seps: &mut Vec<f32>, texts: &mut Vec<String>) {
                match shape {
                    egui::Shape::LineSegment { points, .. } if (points[0].x - points[1].x).abs() < 0.01 => seps.push(points[0].x),
                    egui::Shape::Text(x) => texts.push(x.galley.text().to_string()),
                    egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, seps, texts)),
                    _ => {}
                }
            }
            for c in &out.shapes {
                walk(&c.shape, &mut seps, &mut texts);
            }
            (seps, texts)
        };
        // Short labels: equal shares (the one separator sits at the middle).
        let (seps, _) = run_row(&["On", "Off"], 0);
        assert_eq!(seps.len(), 1, "{seps:?}");
        assert!((seps[0] - 120.0).abs() < 0.5, "equal shares kept: {seps:?}");
        // The four mode names and the four action names: each label fits its segment in full.
        for options in [&["Brush", "Lasso", "Rectangle", "Piece"][..], &["Delete", "Flatten", "Smooth", "Fill Gap"][..]] {
            let selected = 2;
            let (seps, texts) = run_row(options, selected);
            let mut bounds: Vec<f32> = vec![0.0];
            bounds.extend(seps.iter().copied());
            bounds.push(240.0);
            assert_eq!(texts.len(), options.len(), "{options:?}: {texts:?}");
            for (i, text) in texts.iter().enumerate() {
                assert_eq!(text, options[i], "label order {options:?}");
                let font = if i == selected { fonts::semibold(t.font_label) } else { egui::FontId::proportional(t.font_label) };
                let need = ctx.fonts_mut(|f| f.layout_no_wrap(text.clone(), font, egui::Color32::WHITE).size().x);
                let seg_w = bounds[i + 1] - bounds[i];
                assert!(need <= seg_w - t.space_8 + 0.5, "{text:?} needs {need:.1} pt, its segment has {seg_w:.1} pt ({options:?}, bounds {bounds:?})");
            }
        }
    }

    #[test]
    fn details_start_closed_and_open_with_a_click() {
        let ctx = egui::Context::default();
        fonts::install(&ctx);
        let mut title = None;
        let mut frame = |events: Vec<egui::Event>| {
            let input = egui::RawInput { events, ..Default::default() };
            let mut shown = false;
            let _ = crate::test_frame::run_ui(&ctx, input, |ui| {
                title.get_or_insert(ui.cursor().min + vec2(30.0, 14.0));
                shown = details(ui, "engine", |ui| note(ui, "IoU 0.97")).is_some();
            });
            (shown, title.unwrap())
        };
        let (shown, at) = frame(Vec::new());
        assert!(!shown, "figures are out of sight until asked for");
        let button = |pressed| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        frame(vec![egui::Event::PointerMoved(at), button(true)]);
        frame(vec![button(false)]);
        assert!(frame(Vec::new()).0, "a click on the title opens them");
    }

    #[test]
    fn marked_rows_get_a_band_and_a_bar_behind_them_only_when_on() {
        let t = Tokens::get();
        for on in [false, true] {
            let ctx = egui::Context::default();
            let mut rows = None;
            let out = crate::test_frame::run_ui(&ctx, egui::RawInput::default(), |ui| {
                scope(ui, |ui| {
                    row(ui, "Before", |ui| value_text(ui, "x", true));
                    rows = Some(marked(ui, on, |ui| row(ui, "Marked", |ui| value_text(ui, "y", true))).1);
                    row(ui, "After", |ui| value_text(ui, "z", true));
                });
            });
            let rows = rows.unwrap();
            assert!((rows.height() - t.control_height).abs() < 0.5, "one row: {rows:?}");
            let mut bands = Vec::new();
            let mut bars = Vec::new();
            fn walk(shape: &egui::Shape, t: &Tokens, bands: &mut Vec<Rect>, bars: &mut Vec<Rect>) {
                match shape {
                    egui::Shape::Rect(r) if r.fill == t.selected_bg => bands.push(r.rect),
                    egui::Shape::Rect(r) if r.fill == t.form_primary && (r.rect.width() - MARK_BAR_WIDTH).abs() < 0.01 => bars.push(r.rect),
                    egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, t, bands, bars)),
                    _ => {}
                }
            }
            for c in &out.shapes {
                walk(&c.shape, &t, &mut bands, &mut bars);
            }
            if !on {
                assert!(bands.is_empty() && bars.is_empty(), "{bands:?} {bars:?}");
                continue;
            }
            assert_eq!(bands.len(), 1, "{bands:?}");
            assert!(bands[0].contains_rect(rows) && bands[0].height() < rows.height() + 3.0, "only the marked row: {:?} vs {rows:?}", bands[0]);
            assert_eq!(bars.len(), 1);
            assert!(bars[0].right() <= rows.left(), "the bar sits left of the label: {:?}", bars[0]);
            // The band is painted behind the row (its label comes later in the list).
            let order: Vec<bool> = out.shapes.iter().filter_map(|c| match &c.shape {
                egui::Shape::Rect(r) if r.fill == t.selected_bg => Some(true),
                egui::Shape::Text(x) if x.galley.text() == "Marked" => Some(false),
                _ => None,
            }).collect();
            assert_eq!(order, vec![true, false], "band first, then the label");
        }
    }

    #[test]
    fn action_row_places_primary_right_cancel_left_of_it_destructive_at_the_edge() {
        let t = Tokens::get();
        let (row, r) = run(|ui| {
            action_row(
                ui,
                &Actions {
                    primary: Some(("Apply", true)),
                    cancel: Some("Cancel"),
                    destructive: Some(("Delete", true)),
                    ..Default::default()
                },
            )
        });
        let primary = r.primary.unwrap();
        let cancel = r.cancel.unwrap();
        let destructive = r.destructive.unwrap();
        assert_eq!(primary.rect.right(), row.right());
        assert_eq!(cancel.rect.right(), primary.rect.left() - t.space_6);
        assert_eq!(destructive.rect.left(), row.left());
        assert_eq!(primary.rect.height(), cancel.rect.height());
        assert_eq!(primary.rect.height(), destructive.rect.height());
    }

    #[test]
    fn action_row_without_primary_puts_cancel_at_the_right_edge() {
        let (row, r) = run(|ui| action_row(ui, &Actions { cancel: Some("Cancel"), ..Default::default() }));
        assert_eq!(r.cancel.unwrap().rect.right(), row.right());
    }

    #[test]
    fn action_row_without_primary_allows_a_destructive_only_dialog() {
        let (row, r) = run(|ui| {
            action_row(ui, &Actions { cancel: Some("Cancel"), destructive: Some(("Quit Without Saving", true)), ..Default::default() })
        });
        assert_eq!(r.cancel.unwrap().rect.right(), row.right());
        assert_eq!(r.destructive.unwrap().rect.left(), row.left());
    }

    #[test]
    fn dialog_footer_insets_the_buttons_by_space_12() {
        let t = Tokens::get();
        let (row, r) = run(|ui| {
            dialog_footer(
                ui,
                &Actions {
                    primary: Some(("Save", true)),
                    cancel: Some("Cancel"),
                    destructive: Some(("Discard Changes", true)),
                    ..Default::default()
                },
            )
        });
        assert_eq!(r.primary.unwrap().rect.right(), row.right() - t.space_12);
        assert_eq!(r.destructive.unwrap().rect.left(), row.left() + t.space_12);
        assert_eq!(row.height(), t.form_footer_height);
    }

    #[test]
    fn a_narrow_row_shrinks_the_destructive_button_without_overlap() {
        let t = Tokens::get();
        let (_, r) = run(|ui| {
            let narrow = ui.available_width() * 0.35;
            let (rect, _) = ui.allocate_exact_size(vec2(narrow, t.form_button_height), Sense::hover());
            actions_in(
                ui,
                rect,
                &Actions {
                    primary: Some(("Save", true)),
                    cancel: Some("Cancel"),
                    destructive: Some(("Discard Changes", true)),
                    ..Default::default()
                },
            )
        });
        let primary = r.primary.unwrap();
        let cancel = r.cancel.unwrap();
        let destructive = r.destructive.unwrap();
        assert_eq!(cancel.rect.right(), primary.rect.left() - t.space_6);
        assert!(destructive.rect.right() <= cancel.rect.left() - t.space_6 + 0.01, "destructive overlapped cancel");
    }

    #[test]
    fn a_status_row_grows_to_its_wrapped_text_and_a_short_one_keeps_the_row_height() {
        let t = Tokens::get();
        let long = "Uncertain · RMS 0.31 mm · from a pass with a long name that has to wrap onto further lines";
        let (_, (short, wrapped, lines, text_height, plain)) = run(|ui| {
            ui.set_width(260.0);
            let short = status_row(ui, "Scan 2", "Good", t.agent_ok).rect;
            let wrapped = status_row(ui, "Scan 2", long, t.warning).rect;
            // The same text laid out at the row's text width (the label column, gap and dot off).
            let wrap = 260.0 - t.form_label_width - t.space_8 - t.space_14;
            let galley = ui.painter().layout(long.to_string(), egui::FontId::proportional(t.font_body), t.warning, wrap);
            // kit::row with the same long status line: the whole row's rect, not its control's.
            let plain = row_with_response(ui, "Scan 2", |ui| status_line(ui, long, t.warning)).1.rect;
            (short, wrapped, galley.rows.len(), galley.size().y, plain)
        });
        assert_eq!(short.height(), t.control_height, "one line: a row like any other");
        assert!(lines >= 3, "the test text wraps onto several lines: {lines}");
        assert!(wrapped.height() >= text_height, "the row holds every wrapped line: {wrapped:?} for {text_height}");
        assert!(wrapped.height() > short.height() + t.font_body, "the row grows past one control height: {wrapped:?}");
        assert_eq!(plain.height(), t.control_height, "kit::row keeps one control height (and clips), as before");
    }

    #[test]
    fn an_item_heading_wraps_a_long_name_instead_of_cutting_it() {
        let t = Tokens::get();
        let long = "plate_screws_bosses_ribs-pass-2 (2) with a few more words so that it has to wrap";
        let (_, (short, wrapped, text_height)) = run(|ui| {
            ui.set_width(200.0);
            let short = item_heading(ui, "Scan 2").rect;
            let wrapped = item_heading(ui, long).rect;
            let galley = ui.painter().layout(long.to_string(), egui::FontId::proportional(t.font_label), t.form_ink, 200.0);
            (short, wrapped, galley.size().y)
        });
        assert_eq!(short.width(), 200.0, "the name has the full width, no label column");
        assert!(text_height > t.font_label * 2.0, "the test name wraps: {text_height}");
        assert!(wrapped.height() >= text_height, "every wrapped line has room: {wrapped:?} for {text_height}");
    }

    #[test]
    fn row_with_response_covers_the_label_too() {
        let t = Tokens::get();
        let (_, (row, control)) = run(|ui| {
            ui.set_width(260.0);
            let (control, row) = row_with_response(ui, "Placement", |ui| value_text(ui, "1 of 2 · best", false).rect);
            (row.rect, control)
        });
        assert_eq!(row.height(), t.control_height);
        assert!(row.left() < control.left() - t.form_label_width + 1.0, "the response starts at the label: {row:?} / {control:?}");
        assert!(row.right() >= control.right() - 0.5);
    }

    #[test]
    fn sliders_with_different_suffixes_end_at_the_same_place() {
        // Exposure "20.00 ms" vs Gain "10": the value editor reserves one width for the card,
        // so both tracks and both value boxes line up. Laid out as real sliders, not only the
        // helpers: the widget must apply the width too.
        let (_, (a, b, c, d, e)) = run(|ui| {
            ui.set_width(300.0);
            let mut exposure = 20.0_f32;
            let mut gain = 10_i32;
            let mut near = 300.0_f32;
            let a = slider_row(ui, "Exposure", &mut exposure, 0.05..=20.0, 2, "ms").rect;
            let b = slider_row(ui, "Gain", &mut gain, 1..=10, 0, "").rect;
            // `decimals == 0` asks egui for an integer slider; its track must share the width.
            let c = slider_row(ui, "Near", &mut near, 50.0..=600.0, 0, "mm").rect;
            let d = slider(ui, &mut gain, 1..=10, 0, "").rect;
            let e = slider(ui, &mut exposure, 0.05..=20.0, 2, "ms").rect;
            (a, b, c, d, e)
        });
        assert!((a.right() - b.right()).abs() < 0.5, "the sliders end at the same place: {a:?} / {b:?}");
        assert!((a.width() - b.width()).abs() < 0.5, "and are one width: {a:?} / {b:?}");
        assert!((a.right() - c.right()).abs() < 0.5, "an integer slider ends where the others do: {a:?} / {c:?}");
        assert!((a.width() - c.width()).abs() < 0.5, "an integer slider is one width with the others: {a:?} / {c:?}");
        assert!((d.right() - e.right()).abs() < 0.5, "unlabelled integer slider: {d:?} / {e:?}");
    }

    #[test]
    fn a_long_checkbox_label_wraps_instead_of_being_cut() {
        let t = Tokens::get();
        let long = "Remove marker stickers (27 listed on the surface + found in the scan)";
        let (_, (short, wrapped, lines)) = run(|ui| {
            ui.set_width(220.0);
            let mut on = true;
            let short = checkbox(ui, "Find them", &mut on).rect;
            let wrapped = checkbox(ui, long, &mut on).rect;
            let galley = ui.painter().layout(long.to_string(), egui::FontId::proportional(t.font_label), t.form_ink, 220.0 - t.space_14 - t.space_6);
            (short, wrapped, galley.rows.len())
        });
        assert!(lines >= 2, "the test label wraps: {lines}");
        assert_eq!(short.height(), t.form_checkbox_height, "a short label stays one row high");
        assert!(wrapped.height() > short.height(), "the long label gets every line: {wrapped:?}");
    }

    #[test]
    fn a_focused_button_clicks_on_enter() {
        let ctx = egui::Context::default();
        let mut id = None;
        let _ = crate::test_frame::run_ui(&ctx, egui::RawInput::default(), |ui| {
            id = Some(button(ui, "Apply", Button::Primary, true).id);
        });
        ctx.memory_mut(|m| m.request_focus(id.unwrap()));
        let mut clicked = false;
        let _ = crate::test_frame::run_ui(&ctx,
            egui::RawInput {
                events: vec![egui::Event::Key { key: egui::Key::Enter, physical_key: Some(egui::Key::Enter), pressed: true, repeat: false, modifiers: egui::Modifiers::NONE }],
                ..Default::default()
            },
            |ui| {
                let r = button(ui, "Apply", Button::Primary, true);
                assert!(r.has_focus());
                clicked = r.clicked();
            },
        );
        assert!(clicked, "Enter on a focused kit button did not click it");
    }
}
