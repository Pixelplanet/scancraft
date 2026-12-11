//! The Scan Setup dialog and the pieces of the Scan card that go with it (the setup summary, the
//! pass strip): `docs/design/scan-setup/requirements.md`, mockups in
//! `docs/design/scan-setup/mockups/`.
//!
//! The dialog is a modal with large tiles in the order of the questions: **1 Tracking** (how frames
//! are joined), **2 Scan mode** (how the surface is measured), **3 What you scan**, **4 Detail and
//! Motion**, **5 Extras**. Every option that does not fit the rows above stays visible and says why
//! on the tile, with the one change that fixes it. What each option is for comes from the driver
//! (`ModeSupport::info`); nothing here knows the POP 4.

use std::sync::Arc;

use eframe::egui::{self, pos2, vec2, Align2, Color32, FontId, Rect, Sense};
use scancraft_driver::{AccuracyPreset, BadgeKind, LightSource, ModeSupport, ModeText, ObjectType, TrackingMode, TurntableMode};
use scancraft_ui::fonts;
use scancraft_ui::kit::{self, Button};
use scancraft_ui::theme::Tokens;

use crate::app::{Capture, ScanCraftApp};
use crate::file_picker::PickPurpose;
use crate::project::PassStart;
use crate::scan_modes::{self, Choice, Field, OptionState};
use crate::ui_marker_maps::NO_MAP_LABEL;

/// The narrowest a tile gets before the row wraps to fewer columns.
pub const TILE_MIN_WIDTH: f32 = 190.0;
const TILE_GAP: f32 = 8.0;

// ------------------------------------------------------------------------------------- tiles

/// One option as a tile.
#[derive(Clone, Debug, Default)]
pub struct TileSpec {
    pub id: String,
    pub icon: String,
    pub title: String,
    /// Chip text and kind (from the driver).
    pub badge: Option<(String, BadgeKind)>,
    /// Right of the title: the working distance.
    pub right: String,
    /// What it is for.
    pub body: String,
    /// "Needs: ..." (enabled tiles).
    pub needs: String,
    /// A greyed tile's reason, and the fix it offers.
    pub reason: Option<String>,
    pub fix: Option<String>,
    pub selected: bool,
    /// Tooltip: the long texts.
    pub tip: String,
    /// The setup cannot change (a capture runs): nothing is pickable, the reason is the tooltip.
    pub locked: bool,
}

/// What the user did to a tile.
#[derive(Clone, Copy, Debug, Default)]
pub struct TileClick {
    pub picked: bool,
    pub fix: bool,
}

/// A tile's text laid out for one width: everything is measured before anything is drawn, so a
/// tile never clips or overlaps (R5).
struct TileLayout {
    height: f32,
    title: Arc<egui::Galley>,
    right: Option<Arc<egui::Galley>>,
    badge: Option<(Arc<egui::Galley>, BadgeKind)>,
    badge_inline: bool,
    body: Option<Arc<egui::Galley>>,
    needs: Option<Arc<egui::Galley>>,
    reason: Option<Arc<egui::Galley>>,
    fix: Option<Arc<egui::Galley>>,
}

const PAD: f32 = 10.0;
const ICON: f32 = 16.0;
const BADGE_PAD: f32 = 5.0;

fn layout_tile(ui: &egui::Ui, spec: &TileSpec, width: f32, enabled: bool) -> TileLayout {
    let t = Tokens::get();
    let inner = (width - 2.0 * PAD).max(20.0);
    let ink = if enabled { t.form_ink } else { t.form_dim };
    let lay = |text: &str, font: FontId, color: Color32, wrap: f32| ui.painter().layout(text.to_string(), font, color, wrap);
    let title_x = if spec.icon.is_empty() { 0.0 } else { ICON + t.space_6 };
    let right = (!spec.right.is_empty()).then(|| lay(&spec.right, egui::FontId::monospace(t.font_small), t.form_dim, f32::INFINITY));
    let right_w = right.as_ref().map_or(0.0, |g| g.size().x + t.space_8);
    let title = lay(&spec.title, fonts::semibold(t.font_label), ink, (inner - title_x - right_w).max(20.0));
    let badge = spec.badge.as_ref().map(|(text, kind)| (lay(text, egui::FontId::proportional(t.font_micro), badge_ink(*kind), f32::INFINITY), *kind));
    // The chip sits in the title row when it fits beside a one-line title and no distance; else
    // under the title.
    let badge_inline = badge.as_ref().is_some_and(|(g, _)| right.is_none() && title.size().y < t.font_label * 1.8 && title_x + title.size().x + t.space_8 + g.size().x + 2.0 * BADGE_PAD <= inner);
    let small = egui::FontId::proportional(t.font_small);
    let body = (!spec.body.is_empty()).then(|| lay(&spec.body, small.clone(), if enabled { t.form_dim } else { t.form_dim.gamma_multiply(0.8) }, inner));
    let needs_text = if spec.reason.is_none() && !spec.needs.is_empty() { format!("Needs: {}", spec.needs) } else { String::new() };
    let needs = (!needs_text.is_empty()).then(|| lay(&needs_text, small.clone(), t.form_dim, inner));
    let reason = spec.reason.as_ref().map(|r| lay(r, small.clone(), t.warning, inner));
    let fix = spec.fix.as_ref().map(|f| lay(&format!("→ {f}"), fonts::semibold(t.font_small), t.form_primary, inner));
    let mut h = PAD + title.size().y.max(ICON);
    if badge.is_some() && !badge_inline {
        h += t.space_3 + t.font_micro + 2.0 * 2.0;
    }
    for g in [&body, &needs, &reason, &fix].into_iter().flatten() {
        h += t.space_4 + g.size().y;
    }
    TileLayout { height: h + PAD, title, right, badge, badge_inline, body, needs, reason, fix }
}

fn badge_ink(kind: BadgeKind) -> Color32 {
    let t = Tokens::get();
    match kind {
        BadgeKind::Good => t.form_success,
        BadgeKind::Caution => t.warning,
        BadgeKind::Note => t.form_dim,
    }
}

fn paint_badge(painter: &egui::Painter, pos: egui::Pos2, galley: &Arc<egui::Galley>, kind: BadgeKind) -> Rect {
    let t = Tokens::get();
    let size = vec2(galley.size().x + 2.0 * BADGE_PAD, t.font_micro + 4.0);
    let rect = Rect::from_min_size(pos, size);
    let ink = badge_ink(kind);
    painter.rect(rect, 3, ink.gamma_multiply(0.14), egui::Stroke::new(1.0, ink.gamma_multiply(0.55)), egui::StrokeKind::Inside);
    painter.galley(pos2(rect.left() + BADGE_PAD, rect.center().y - galley.size().y / 2.0), galley.clone(), ink);
    rect
}

/// Draws one tile in `rect` (its height from [`layout_tile`] or larger) and reports the click.
fn paint_tile(ui: &mut egui::Ui, rect: Rect, spec: &TileSpec, layout: &TileLayout, enabled: bool) -> TileClick {
    let t = Tokens::get();
    let id = egui::Id::new(("scan_setup_tile", &spec.id));
    let sense = if spec.locked || !enabled { Sense::hover() } else { Sense::click() };
    let response = ui.interact(rect, id, sense);
    let hovered = response.hovered() && enabled && !spec.locked;
    let painter = ui.painter();
    let (fill, stroke) = if spec.selected {
        (t.selected_bg, egui::Stroke::new(1.5, t.form_primary))
    } else if hovered {
        (t.control_fill, egui::Stroke::new(1.0, t.form_primary.gamma_multiply(0.7)))
    } else {
        (t.control_fill, egui::Stroke::new(1.0, t.control_border))
    };
    painter.rect(rect, t.radius_md, if enabled || spec.selected { fill } else { fill.gamma_multiply(0.7) }, stroke, egui::StrokeKind::Inside);
    let left = rect.left() + PAD;
    let mut y = rect.top() + PAD;
    let title_x = if spec.icon.is_empty() { left } else { left + ICON + t.space_6 };
    if !spec.icon.is_empty() {
        let icon_rect = Rect::from_min_size(pos2(left, y), vec2(ICON, ICON));
        scancraft_ui::icons::paint_icon(painter, icon_rect, &spec.icon, if enabled { 1.0 } else { 0.5 });
    }
    let title_h = layout.title.size().y.max(ICON);
    let title_pos = pos2(title_x, y + (title_h - layout.title.size().y) / 2.0);
    let title_ink = if spec.selected { t.selected_ink } else if enabled { t.form_ink } else { t.form_dim };
    painter.galley(title_pos, layout.title.clone(), title_ink);
    if let Some(g) = &layout.right {
        painter.galley(pos2(rect.right() - PAD - g.size().x, y + (title_h - g.size().y) / 2.0), g.clone(), t.form_dim);
    }
    if let Some((g, kind)) = &layout.badge {
        if layout.badge_inline {
            let x = rect.right() - PAD - g.size().x - 2.0 * BADGE_PAD;
            paint_badge(painter, pos2(x, y + (title_h - (t.font_micro + 4.0)) / 2.0), g, *kind);
        }
    }
    y += title_h;
    if let Some((g, kind)) = &layout.badge {
        if !layout.badge_inline {
            y += t.space_3;
            paint_badge(painter, pos2(title_x, y), g, *kind);
            y += t.font_micro + 4.0;
        }
    }
    for g in [&layout.body, &layout.needs, &layout.reason].into_iter().flatten() {
        y += t.space_4;
        painter.galley(pos2(left, y), g.clone(), Color32::WHITE);
        y += g.size().y;
    }
    let mut click = TileClick::default();
    if let Some(g) = &layout.fix {
        y += t.space_4;
        let fix_rect = Rect::from_min_size(pos2(left, y), g.size()).expand2(vec2(0.0, 2.0));
        let r = ui.interact(fix_rect, id.with("fix"), if spec.locked { Sense::hover() } else { Sense::click() });
        let ink_hover = r.hovered();
        let painter = ui.painter();
        painter.galley(pos2(left, y), g.clone(), if ink_hover { t.form_ink } else { t.form_primary });
        if ink_hover {
            painter.hline(left..=left + g.size().x, y + g.size().y, egui::Stroke::new(1.0, t.form_ink));
            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        }
        click.fix = r.clicked();
    }
    if hovered {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    let label = spec.title.clone();
    response.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::RadioButton, enabled, spec.selected, &label));
    if !spec.tip.is_empty() {
        response.clone().on_hover_text(&spec.tip);
    }
    click.picked = enabled && !spec.locked && response.clicked() && !click.fix;
    click
}

/// How many columns a row of tiles gets in `width`: as many as fit, at most `n`.
/// The rows are balanced: 6 tiles in room for 5 columns go 3 + 3, not 5 + 1.
pub fn tile_columns(width: f32, n: usize) -> usize {
    let n = n.max(1);
    let max = (((width + TILE_GAP) / (TILE_MIN_WIDTH + TILE_GAP)).floor() as usize).clamp(1, n);
    let rows = n.div_ceil(max);
    n.div_ceil(rows)
}

/// The rectangles of `n` tiles of equal width in `cols` columns starting at `origin`, each row as
/// tall as its tallest tile: what [`tile_grid`] draws, kept apart so a test can check that no two
/// overlap.
pub fn grid_rects(origin: egui::Pos2, width: f32, cols: usize, heights: &[f32]) -> Vec<Rect> {
    let cols = cols.clamp(1, heights.len().max(1));
    let w = (width - TILE_GAP * (cols as f32 - 1.0)) / cols as f32;
    let mut out = Vec::with_capacity(heights.len());
    let mut y = origin.y;
    for row in heights.chunks(cols) {
        let h = row.iter().copied().fold(0.0, f32::max);
        for (i, _) in row.iter().enumerate() {
            out.push(Rect::from_min_size(pos2(origin.x + i as f32 * (w + TILE_GAP), y), vec2(w, h)));
        }
        y += h + TILE_GAP;
    }
    out
}

/// A wrapping grid of tiles; the clicks in order.
pub fn tile_grid(ui: &mut egui::Ui, specs: &[TileSpec], enabled: &[bool]) -> Vec<TileClick> {
    if specs.is_empty() {
        return Vec::new();
    }
    let width = ui.available_width();
    let cols = tile_columns(width, specs.len());
    let w = (width - TILE_GAP * (cols as f32 - 1.0)) / cols as f32;
    let layouts: Vec<TileLayout> = specs.iter().zip(enabled).map(|(s, &e)| layout_tile(ui, s, w, e)).collect();
    let heights: Vec<f32> = layouts.iter().map(|l| l.height).collect();
    let origin = ui.cursor().min;
    let rects = grid_rects(origin, width, cols, &heights);
    let total = rects.iter().fold(Rect::NOTHING, |a, r| a.union(*r));
    ui.allocate_rect(Rect::from_min_max(origin, pos2(origin.x + width, total.bottom().max(origin.y))), Sense::hover());
    specs.iter().zip(&layouts).zip(&rects).zip(enabled).map(|(((s, l), r), &e)| paint_tile(ui, *r, s, l, e)).collect()
}

// ------------------------------------------------------------------------------ tile contents

fn tip_of(text: Option<&ModeText>, reason: Option<&str>) -> String {
    let mut lines = Vec::new();
    if let Some(r) = reason {
        lines.push(r.to_string());
    }
    if let Some(t) = text {
        if !t.avoid_when.is_empty() {
            lines.push(format!("Avoid when: {}", t.avoid_when));
        }
        if !t.status.is_empty() {
            lines.push(format!("Status: {}", t.status));
        }
        if !t.source.is_empty() {
            lines.push(format!("Source: {}", t.source));
        }
    }
    lines.join("\n")
}

fn range_text(t: Option<&ModeText>) -> String {
    t.and_then(|t| t.distance_mm).map(|(a, b)| format!("{a}–{b} mm")).unwrap_or_default()
}

fn badge_of(t: Option<&ModeText>) -> Option<(String, BadgeKind)> {
    t.and_then(|t| t.badge.as_ref()).map(|b| (b.text.clone(), b.kind))
}

fn tracking_icon(t: TrackingMode) -> &'static str {
    match t {
        TrackingMode::Feature => "box",
        TrackingMode::Marker => "point",
        TrackingMode::GlobalMarker => "reach",
        TrackingMode::Color => "style",
    }
}

fn light_icon(l: LightSource) -> &'static str {
    match l {
        LightSource::FullFieldHd => "grid",
        LightSource::VcselRapid => "point",
        LightSource::HybridHd => "combine",
        LightSource::CrossLines => "measure",
        LightSource::SingleLine => "section",
        LightSource::Turntable | LightSource::ParallelLines => "spin",
    }
}

pub fn tracking_tiles(m: Option<&ModeSupport>, opts: &[OptionState<TrackingMode>], current: TrackingMode, locked: bool) -> Vec<TileSpec> {
    opts.iter()
        .map(|o| {
            let text = m.and_then(|m| m.info.tracking(o.value));
            TileSpec {
                id: format!("tracking:{:?}", o.value),
                icon: if scancraft_ui::icons::exists(tracking_icon(o.value)) { tracking_icon(o.value).into() } else { String::new() },
                title: o.label.clone(),
                badge: badge_of(text),
                body: text.map(|t| t.use_for.clone()).filter(|s| !s.is_empty()).unwrap_or_else(|| scan_modes::tracking_generic(o.value).to_string()),
                needs: text.map(|t| t.needs.clone()).unwrap_or_default(),
                reason: o.disabled.clone(),
                fix: o.fix.clone(),
                selected: o.value == current,
                tip: tip_of(text, o.disabled.as_deref()),
                locked,
                ..Default::default()
            }
        })
        .collect()
}

pub fn light_tiles(m: Option<&ModeSupport>, opts: &[OptionState<LightSource>], current: LightSource, locked: bool) -> Vec<TileSpec> {
    opts.iter()
        .map(|o| {
            let text = m.and_then(|m| m.info.light(o.value));
            TileSpec {
                id: format!("light:{:?}", o.value),
                icon: light_icon(o.value).into(),
                title: o.label.clone(),
                badge: badge_of(text),
                right: range_text(text),
                body: text.map(|t| t.use_for.clone()).unwrap_or_default(),
                needs: text.map(|t| t.needs.clone()).unwrap_or_default(),
                reason: o.disabled.clone(),
                fix: o.fix.clone(),
                selected: o.value == current,
                tip: tip_of(text, o.disabled.as_deref()),
                locked,
            }
        })
        .collect()
}

pub fn object_tiles(m: Option<&ModeSupport>, opts: &[OptionState<ObjectType>], current: ObjectType, locked: bool) -> Vec<TileSpec> {
    opts.iter()
        .map(|o| {
            let text = m.and_then(|m| m.info.object(o.value));
            TileSpec {
                id: format!("object:{:?}", o.value),
                title: o.label.clone(),
                badge: badge_of(text),
                body: text.map(|t| t.use_for.clone()).unwrap_or_default(),
                needs: text.map(|t| t.needs.clone()).unwrap_or_default(),
                reason: o.disabled.clone(),
                fix: o.fix.clone(),
                selected: o.value == current,
                tip: tip_of(text, o.disabled.as_deref()),
                locked,
                ..Default::default()
            }
        })
        .collect()
}

// ----------------------------------------------------------------------------------- the dialog

/// Section heading: a numbered dot, the title and a hint.
fn section_title(ui: &mut egui::Ui, n: u8, title: &str, hint: &str) {
    let t = Tokens::get();
    ui.add_space(t.space_8);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 20.0), Sense::hover());
    let c = pos2(rect.left() + 9.0, rect.center().y);
    ui.painter().circle(c, 9.0, t.selected_bg, egui::Stroke::new(1.0, t.form_primary.gamma_multiply(0.7)));
    ui.painter().text(c, Align2::CENTER_CENTER, n.to_string(), fonts::semibold(t.font_small), t.selected_ink);
    let title_galley = ui.painter().layout_no_wrap(title.to_string(), fonts::semibold(t.font_heading), t.form_ink);
    let x = rect.left() + 24.0;
    ui.painter().galley(pos2(x, rect.center().y - title_galley.size().y / 2.0), title_galley.clone(), t.form_ink);
    if !hint.is_empty() {
        let hx = x + title_galley.size().x + t.space_8;
        let g = ui.painter().layout(hint.to_string(), egui::FontId::proportional(t.font_small), t.form_dim, (rect.right() - hx).max(20.0));
        ui.painter().galley(pos2(hx, rect.center().y - g.size().y.min(14.0) / 2.0), g, t.form_dim);
    }
    ui.add_space(t.space_4);
}

/// `n` equal columns side by side, each its own top-aligned layout (`ui.columns` justifies, which
/// spreads wrapped text across the column).
fn columns(ui: &mut egui::Ui, n: usize, weights: &[f32], mut add: impl FnMut(usize, &mut egui::Ui)) {
    let gap = Tokens::get().space_8;
    let total: f32 = weights.iter().take(n).sum::<f32>().max(0.001);
    let room = ui.available_width() - gap * (n as f32 - 1.0);
    let top = ui.cursor().min;
    let mut x = top.x;
    let mut bottom = top.y;
    for i in 0..n {
        let w = room * weights.get(i).copied().unwrap_or(1.0) / total;
        let rect = Rect::from_min_size(pos2(x, top.y), vec2(w, 0.0));
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(Rect::from_min_size(rect.min, vec2(w, 10_000.0))).layout(egui::Layout::top_down(egui::Align::Min)));
        child.set_width(w);
        add(i, &mut child);
        bottom = bottom.max(child.min_rect().bottom());
        x += w + gap;
    }
    ui.allocate_rect(Rect::from_min_max(top, pos2(top.x + ui.available_width(), bottom)), Sense::hover());
}

/// A bordered panel with the dialog's inset.
fn panel<R>(ui: &mut egui::Ui, accent: Option<Color32>, add: impl FnOnce(&mut egui::Ui) -> R) -> R {
    let t = Tokens::get();
    let stroke = egui::Stroke::new(1.0, accent.unwrap_or(t.control_border));
    egui::Frame::NONE
        .fill(accent.map_or(t.control_fill, |a| a.gamma_multiply(0.10)))
        .stroke(stroke)
        .corner_radius(t.radius_md)
        .inner_margin(egui::Margin::same(PAD as i8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            add(ui)
        })
        .inner
}

fn dim(ui: &mut egui::Ui, text: &str) {
    let t = Tokens::get();
    if !text.is_empty() {
        ui.add(egui::Label::new(egui::RichText::new(text).size(t.font_small).color(t.form_dim)).wrap());
    }
}

fn caption(ui: &mut egui::Ui, label: &str, text: &str) {
    let t = Tokens::get();
    if text.is_empty() {
        return;
    }
    let mut job = egui::text::LayoutJob::default();
    job.wrap.max_width = ui.available_width();
    job.append(&format!("{label}  "), 0.0, egui::TextFormat::simple(fonts::semibold(t.font_small), t.form_dim));
    job.append(text, 0.0, egui::TextFormat::simple(egui::FontId::proportional(t.font_small), t.form_ink));
    ui.add(egui::Label::new(job).wrap());
}

/// A labelled three-step scale: "Speed ●●○ About 13 fps".
fn meter(ui: &mut egui::Ui, label: &str, level: u8, text: &str) {
    let t = Tokens::get();
    let label_g = ui.painter().layout_no_wrap(label.to_string(), fonts::semibold(t.font_small), t.form_dim);
    let dots_w = 38.0;
    let left = 54.0;
    let text_w = (ui.available_width() - left - dots_w).max(40.0);
    let text_g = (!text.is_empty()).then(|| ui.painter().layout(text.to_string(), egui::FontId::proportional(t.font_small), t.form_ink, text_w));
    let h = text_g.as_ref().map_or(0.0, |g| g.size().y).max(14.0);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), h + 2.0), Sense::hover());
    ui.painter().galley(pos2(rect.left(), rect.top() + 1.0), label_g, t.form_dim);
    if level > 0 {
        for i in 0..3 {
            let c = pos2(rect.left() + left + 6.0 + i as f32 * 12.0, rect.top() + 8.0);
            ui.painter().circle_filled(c, 3.5, if (i as u8) < level { t.form_primary } else { t.control_border });
        }
    }
    if let Some(g) = text_g {
        ui.painter().galley(pos2(rect.left() + left + dots_w, rect.top() + 1.0), g, t.form_ink);
    }
}

/// "About this mode": the long fields of the chosen scan mode (R8a).
fn about_mode(ui: &mut egui::Ui, title: &str, text: &ModeText) {
    let t = Tokens::get();
    panel(ui, None, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(format!("About this mode — {title}")).font(fonts::semibold(t.font_label)).color(t.form_ink));
        });
        let wide = ui.available_width() > 640.0;
        let right = |ui: &mut egui::Ui| {
            if text.speed_level > 0 || !text.speed.is_empty() {
                meter(ui, "Speed", text.speed_level, &text.speed);
            }
            if text.detail_level > 0 || !text.detail.is_empty() {
                meter(ui, "Detail", text.detail_level, &text.detail);
            }
            if let Some((a, b)) = text.distance_mm {
                caption(ui, "Distance", &format!("{a}–{b} mm"));
                dim(ui, &text.distance_note);
            }
        };
        let left = |ui: &mut egui::Ui| {
            caption(ui, "Use for", &text.use_for);
            caption(ui, "Needs", &text.needs);
            caption(ui, "Avoid when", &text.avoid_when);
            caption(ui, "Status", &text.status);
        };
        if wide {
            columns(ui, 2, &[1.7, 1.0], |i, ui| if i == 0 { left(ui) } else { right(ui) });
        } else {
            left(ui);
            right(ui);
        }
    });
}

/// The two steps of Global Marker (Q12): capture or import a marker map, then scan the object
/// against a chosen one, or build one while capturing.
fn global_marker_panel(app: &mut ScanCraftApp, ui: &mut egui::Ui, locked: bool) {
    let t = Tokens::get();
    let connected = app.connection.is_some();
    let wide = ui.available_width() > 640.0;
    let maps = app.marker_maps.maps.clone();
    let chosen = app.marker_maps.chosen.clone();
    let step1 = |app: &mut ScanCraftApp, ui: &mut egui::Ui| {
        ui.label(egui::RichText::new("Step 1 · Capture or Import Marker Map").font(fonts::semibold(t.font_label)).color(t.form_ink));
        dim(ui, "Sweep the markers first to build a reusable reference frame. Records no raw stream and adds no pass.");
        ui.add_enabled_ui(!locked, |ui| {
            kit::row(ui, "New map", |ui| {
                let hint = (1..).map(|n| format!("Marker map {n}")).find(|name| !maps.iter().any(|m| &m.name == name)).unwrap_or_default();
                ui.add(egui::TextEdit::singleline(&mut app.marker_maps.next_name).hint_text(hint).desired_width(f32::INFINITY));
            });
        });
        let why_not = if !connected { Some("Connect a scanner first") } else if locked { Some("Stop the capture first") } else { None };
        ui.horizontal_wrapped(|ui| {
            let r = kit::button(ui, "Capture Marker Map", Button::Normal, why_not.is_none());
            let r = match why_not {
                Some(why) => r.on_disabled_hover_text(why),
                None => r.on_hover_text("Capture only the markers (no surface); the map is refined and saved in your marker map library when you stop"),
            };
            if r.clicked() {
                app.close_setup();
                app.capture_marker_map();
            }
            let browsing = app.picker.is_open();
            let r = kit::button(ui, "Import Revo Markers…", Button::Normal, !locked && !browsing);
            let r = if locked { r.on_disabled_hover_text("Stop the capture first") } else if browsing { r.on_disabled_hover_text("A file dialog is open") } else { r.on_hover_text("Revo Scan's marker file (marker_framework.mkf in a Revo project folder) as a marker map") };
            if r.clicked() {
                app.pick(&ui.ctx().clone(), PickPurpose::ImportMarkers);
            }
            if let Some(map) = app.marker_maps.chosen_map().cloned().filter(|m| app.marker_maps.in_library(m)) {
                let r = kit::button(ui, "Delete Marker Map…", Button::Danger, !locked);
                let r = if locked { r.on_disabled_hover_text("Stop the capture first") } else { r.on_hover_text("Delete the chosen map from your library; passes tracked against it keep their copy") };
                if r.clicked() {
                    app.marker_maps.confirm_delete = Some(map.id.clone());
                }
            }
        });
    };
    let step2 = |app: &mut ScanCraftApp, ui: &mut egui::Ui| {
        ui.label(egui::RichText::new("Step 2 · Scan the Object (Track against)").font(fonts::semibold(t.font_label)).color(t.form_ink));
        let mut pick: Option<Option<String>> = None;
        let mut entry = |ui: &mut egui::Ui, id: Option<&str>, title: &str, note: &str, usable: bool| {
            let selected = chosen.as_deref() == id;
            let r = ui.add_enabled(usable && !locked, egui::RadioButton::new(selected, egui::RichText::new(title).size(t.font_body).color(t.form_ink)));
            if r.clicked() && !selected {
                pick = Some(id.map(str::to_string));
            }
            ui.indent(("map_note", title), |ui| dim(ui, note));
        };
        for m in &maps {
            let usable = m.usable();
            let note = if usable { format!("{} · two-step: tracks against this saved map", crate::app::marker_map_ops::map_summary(m)) } else { format!("Fewer than {} markers: cannot be used", scancraft_markers::MIN_MAP_MARKERS) };
            entry(ui, Some(&m.id), &m.name, &note, usable);
        }
        entry(ui, None, NO_MAP_LABEL, "One-step: the map grows while you scan.", true);
        // What has been verified is the driver's to say; the tile's About panel above shows it.
        if let Some(p) = pick {
            app.choose_marker_map(p);
        }
    };
    if wide {
        columns(ui, 2, &[1.0, 1.0], |i, ui| {
            panel(ui, None, |ui| if i == 0 { step1(app, ui) } else { step2(app, ui) });
        });
    } else {
        panel(ui, None, |ui| step1(app, ui));
        ui.add_space(t.space_6);
        panel(ui, None, |ui| step2(app, ui));
    }
}

/// Detail and Motion, Record colour (R9, R11).
fn detail_and_motion(app: &mut ScanCraftApp, ui: &mut egui::Ui, locked: bool) {
    let t = Tokens::get();
    let accuracies = [AccuracyPreset::HighDetail, AccuracyPreset::Standard, AccuracyPreset::FastPreview];
    let motions = [TurntableMode::HandheldFreeform, TurntableMode::TurntableContinuous, TurntableMode::TurntableStep];
    let colour = app.record_colour();
    ui.add_enabled_ui(!locked, |ui| {
        let wide = ui.available_width() > 760.0;
        let detail = |app: &mut ScanCraftApp, ui: &mut egui::Ui| {
            ui.label(egui::RichText::new("Detail (point pitch)").font(fonts::semibold(t.font_label)).color(t.form_ink));
            let mut i = accuracies.iter().position(|a| *a == app.scan_config.accuracy).unwrap_or(1);
            if kit::segmented(ui, &mut i, &["0.3 mm", "0.5 mm", "1.0 mm"], &[], &[]) {
                app.scan_config.accuracy = accuracies[i];
            }
            dim(
                ui,
                match app.scan_config.accuracy {
                    AccuracyPreset::HighDetail => "Finest. More points and memory, slower to process. The sensor's own noise is about 0.25 mm, so finer would only add noise.",
                    AccuracyPreset::Standard => "Balanced (default).",
                    AccuracyPreset::FastPreview => "Fast preview of the shape.",
                },
            );
        };
        let motion = |app: &mut ScanCraftApp, ui: &mut egui::Ui| {
            ui.label(egui::RichText::new("Motion").font(fonts::semibold(t.font_label)).color(t.form_ink));
            let mut i = motions.iter().position(|m| *m == app.scan_config.turntable_mode).unwrap_or(0);
            if kit::segmented(ui, &mut i, &["Handheld", "Turntable, cont.", "Turntable, step"], &[], &[]) {
                app.scan_config.turntable_mode = motions[i];
            }
            dim(
                ui,
                match app.scan_config.turntable_mode {
                    TurntableMode::HandheldFreeform => "You move the scanner around the object.",
                    _ => "The object turns in front of the fixed scanner; the table and background are removed before tracking, and tracking follows the object. Put the markers on the turntable. This is a manual turntable, not the scanner's own Auto Turntable scan mode.",
                },
            );
        };
        let colour_card = |app: &mut ScanCraftApp, ui: &mut egui::Ui| {
            let mut on = colour.on;
            ui.add_enabled_ui(colour.fixed.is_none(), |ui| {
                if kit::checkbox(ui, "Record colour", &mut on).changed() {
                    app.set_record_colour(on);
                }
            });
            match &colour.fixed {
                Some(why) => {
                    ui.label(egui::RichText::new(why).size(t.font_small).color(if colour.on { t.form_dim } else { t.warning }));
                }
                None => dim(ui, "Records the colour image for the surface texture. Changes nothing else."),
            }
        };
        if wide {
            columns(ui, 3, &[1.0, 1.15, 1.0], |i, ui| {
                panel(ui, None, |ui| match i {
                    0 => detail(app, ui),
                    1 => motion(app, ui),
                    _ => colour_card(app, ui),
                });
            });
        } else {
            panel(ui, None, |ui| detail(app, ui));
            ui.add_space(t.space_4);
            panel(ui, None, |ui| motion(app, ui));
            ui.add_space(t.space_4);
            panel(ui, None, |ui| colour_card(app, ui));
        }
    });
}

/// Extras: where the camera, the AI mask and the density live, with their state.
fn extras(app: &mut ScanCraftApp, ui: &mut egui::Ui, locked: bool) {
    let t = Tokens::get();
    kit::section(ui, "setup_extras", "Camera, AI Mask, Density", false, |ui| {
        kit::row(ui, "Camera", |ui| kit::value_text(ui, &camera_summary(app), true));
        dim(ui, "Exposure, gain, the laser and the depth window are set in the Camera View while you aim.");
        let ai = if app.live_ai.is_enabled() { "On" } else { "Off" };
        kit::row(ui, "AI Mask", |ui| kit::value_text(ui, ai, true));
        if let Some(why) = app.live_mask_line() {
            ui.label(egui::RichText::new(format!("Live AI mask will be off for this pass: {why}")).size(t.font_small).color(t.warning));
        }
        dim(ui, "Experimental. Install and trim it in the Scan card's AI Mask section.");
        ui.add_enabled_ui(!locked, |ui| {
            let mut budget_m = app.settings.point_budget as f32 / 1e6;
            if kit::slider_row(ui, "Density", &mut budget_m, 0.5..=10.0, 1, "M pts").changed() {
                app.settings.point_budget = (budget_m * 1e6) as usize;
            }
        });
        kit::row(ui, "Recording raw", |ui| kit::value_text(ui, if app.prefs.record_raw { "On" } else { "Off" }, true));
    });
}

/// "3.00 ms, gain 1 · depth 200–350 mm" (with "· laser 0.95 ms" while lasers capture), the
/// camera values at a glance, in the Scan card's words.
pub fn camera_summary(app: &ScanCraftApp) -> String {
    let exposure = match app.connection.as_ref().map(|c| c.capabilities.manual_exposure) {
        Some(false) => "automatic".to_string(),
        _ if matches!(app.camera_control(), scancraft_driver::CameraControl::Preset { .. }) => "preset".to_string(),
        _ => format!("{:.2} ms, gain {}", app.scan_config.depth_exposure_us as f32 / 1000.0, app.scan_config.depth_gain),
    };
    let laser = crate::ui_panels::laser_summary(app).map(|l| format!(" · laser {l}")).unwrap_or_default();
    format!("{exposure}{laser} · depth {:.0}–{:.0} mm", app.settings.min_mm, app.settings.max_mm)
}

/// The Scan Setup dialog. Choices apply as they are clicked; Close keeps them.
pub fn scan_setup_modal(app: &mut ScanCraftApp, ctx: &egui::Context) {
    if !app.setup_open {
        return;
    }
    let t = Tokens::get();
    let window = ctx.content_rect();
    let width = (window.width() - 80.0).clamp(520.0, 1060.0);
    let locked = app.capture != Capture::Idle;
    let blocked = app.start_blocked();
    let mut start = false;
    let mut close = false;
    let modal = egui::Modal::new(egui::Id::new("scan_setup_modal")).frame(egui::Frame::NONE.fill(t.dialog_footer).corner_radius(t.radius_xl)).show(ctx, |ui| {
        ui.set_width(width);
        // The header and footer take their height off the room the body may use.
        let footer_reserve = 2.0 * t.form_footer_height;
        let body_max = (window.height() - 2.0 * 24.0 - t.form_header_height - footer_reserve).max(160.0);
        egui::Frame::NONE.fill(t.dialog_bg).corner_radius(egui::CornerRadius { nw: t.radius_xl, ne: t.radius_xl, sw: 0, se: 0 }).show(ui, |ui| {
            if setup_header(app, ui) {
                close = true;
            }
            let mut area = egui::ScrollArea::vertical().id_salt("scan_setup_scroll").max_height(body_max).auto_shrink([false, true]);
            if let Some(y) = app.setup_scroll.take() {
                area = area.vertical_scroll_offset(y);
            }
            area.show(ui, |ui| {
                egui::Frame::NONE.inner_margin(egui::Margin { left: 12, right: 12, top: 4, bottom: 10 }).show(ui, |ui| kit::scope(ui, |ui| setup_body(app, ui, locked)));
            });
        });
        let primary_tip = blocked.clone();
        match setup_footer(app, ui, blocked.is_none(), primary_tip.as_deref()) {
            Some(kit::Choice::Primary) => start = true,
            Some(kit::Choice::Cancel) => close = true,
            _ => {}
        }
    });
    if modal.should_close() {
        close = true;
    }
    if start {
        app.close_setup();
        app.start_scan();
    } else if close {
        app.close_setup();
    }
}

fn setup_header(app: &ScanCraftApp, ui: &mut egui::Ui) -> bool {
    let t = Tokens::get();
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), t.form_header_height), Sense::hover());
    let close_rect = Rect::from_center_size(pos2(rect.right() - t.space_8 - t.form_close_size / 2.0, rect.center().y), vec2(t.form_close_size, t.form_close_size));
    let closed = kit::icon_button_at(ui, close_rect, "close", "Close", true).clicked();
    let painter = ui.painter();
    let title = painter.layout_no_wrap("Scan Setup".to_string(), fonts::semibold(t.font_heading), t.form_ink);
    let mut x = rect.left() + t.space_12;
    painter.galley(pos2(x, rect.center().y - title.size().y / 2.0), title.clone(), t.form_ink);
    x += title.size().x + t.space_10;
    let chip = match &app.connection {
        Some(c) => format!("{} · {}", c.info.model, c.info.active_transport.description()),
        None => "No scanner connected".to_string(),
    };
    let ink = if app.connection.is_some() { t.form_dim } else { t.warning };
    let g = painter.layout_no_wrap(chip, egui::FontId::proportional(t.font_small), ink);
    let chip_rect = Rect::from_min_size(pos2(x, rect.center().y - 10.0), vec2(g.size().x + 12.0, 20.0));
    painter.rect(chip_rect, 4, t.control_fill, egui::Stroke::new(1.0, if app.connection.is_some() { t.control_border } else { t.warning.gamma_multiply(0.6) }), egui::StrokeKind::Inside);
    painter.galley(pos2(chip_rect.left() + 6.0, chip_rect.center().y - g.size().y / 2.0), g, ink);
    x = chip_rect.right() + t.space_10;
    let hint = if app.connection.is_some() { "Choose how frames are joined, then how the surface is measured" } else { "Options are not judged until a scanner connects" };
    let room = (close_rect.left() - x - t.space_8).max(0.0);
    if room > 120.0 {
        kit::paint_text(painter, Rect::from_min_size(pos2(x, rect.top()), vec2(room, rect.height())), hint, egui::FontId::proportional(t.font_small), t.form_dim);
    }
    t.secondary_hline(painter, rect.x_range(), rect.bottom(), t.dialog_rule);
    closed
}

fn notice_row(ui: &mut egui::Ui, tag: &str, text: &str, color: Color32, action: Option<(&str, &mut bool)>) {
    let t = Tokens::get();
    panel(ui, Some(color), |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(tag).font(fonts::semibold(t.font_small)).color(color));
            ui.label(egui::RichText::new(text).size(t.font_small).color(t.form_ink));
            if let Some((label, flag)) = action {
                if kit::button(ui, label, Button::Normal, true).clicked() {
                    *flag = true;
                }
            }
        });
    });
    ui.add_space(t.space_4);
}

fn setup_body(app: &mut ScanCraftApp, ui: &mut egui::Ui, locked: bool) {
    let t = Tokens::get();
    let choice = app.mode_choice();
    let connected = app.connection.is_some();
    // The state of the options is computed once for this frame from the table of the scanner.
    let modes: Option<ModeSupport> = app.modes().cloned();
    let m = modes.as_ref();
    let opts = scan_modes::options(m, choice);
    let mut next = choice;
    let mut changed: Option<Field> = None;
    let mut reset_camera = false;

    if !connected {
        let mut go = false;
        notice_row(ui, "No scanner", "Connect a scanner to see what it offers. The tiles below are shown unjudged until a scanner connects.", t.warning, Some(("Go to Connect", &mut go)));
        if go {
            app.close_setup();
            app.stage = crate::model::Stage::Connect;
        }
    }
    if locked {
        notice_row(ui, "Capturing", "The setup is locked while a capture runs. Stop the capture to change it.", t.warning, None);
    }
    if let Some(n) = app.setup_notice.clone() {
        let mut reset = false;
        notice_row(ui, "Adjusted", &n.text, t.form_primary, n.reset.then_some(("Reset", &mut reset)));
        reset_camera = reset;
    }
    if reset_camera {
        app.reset_to_preset();
        app.setup_notice = None;
    }

    // The driver's recommended start, when it has one.
    if let Some(r) = m.and_then(|m| m.info.recommended.clone()) {
        let current = Choice { light: r.light, tracking: r.tracking, object: r.object } == choice;
        panel(ui, Some(t.form_primary), |ui| {
            ui.horizontal(|ui| {
                let button_w = kit::button_width(ui, "Use Recommended");
                let text_w = (ui.available_width() - button_w - t.space_12).max(100.0);
                ui.allocate_ui_with_layout(vec2(text_w, 0.0), egui::Layout::top_down(egui::Align::Min), |ui| {
                    ui.set_width(text_w);
                    ui.horizontal_wrapped(|ui| {
                        ui.label(egui::RichText::new("RECOMMENDED START").font(fonts::semibold(t.font_small)).color(t.form_primary));
                        ui.label(egui::RichText::new(format!("{} · {} · {}", r.tracking.label(), r.light.label(), scan_modes::object_name(m, r.object))).font(fonts::semibold(t.font_label)).color(t.form_ink));
                    });
                    dim(ui, &r.why);
                });
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let b = kit::button(ui, if current { "Selected" } else { "Use Recommended" }, Button::Normal, !current && !locked);
                    if b.clicked() {
                        next = Choice { light: r.light, tracking: r.tracking, object: r.object };
                        changed = Some(Field::Tracking);
                    }
                });
            });
        });
        ui.add_space(t.space_4);
    }

    // 1 Tracking.
    section_title(ui, 1, "Tracking", "How frames are joined — choose one first");
    let specs = tracking_tiles(m, &opts.tracking, choice.tracking, locked);
    let enabled: Vec<bool> = opts.tracking.iter().map(|o| o.enabled()).collect();
    for (o, c) in opts.tracking.iter().zip(tile_grid(ui, &specs, &enabled)) {
        if c.picked || (c.fix && o.enabled()) {
            next.tracking = o.value;
            changed = Some(Field::Tracking);
        }
    }
    if let Some(text) = m.and_then(|m| m.info.tracking(choice.tracking)).filter(|t| !t.avoid_when.is_empty() || !t.status.is_empty()) {
        ui.add_space(t.space_4);
        panel(ui, None, |ui| {
            caption(ui, &format!("About {}:", choice.tracking.label()), "");
            caption(ui, "Avoid when", &text.avoid_when);
            caption(ui, "Status", &text.status);
        });
    }
    if choice.tracking == TrackingMode::GlobalMarker {
        ui.add_space(t.space_6);
        global_marker_panel(app, ui, locked);
    }

    // 2 Scan mode.
    let fitting = opts.lights.iter().filter(|o| o.enabled()).count();
    section_title(ui, 2, "Scan mode", &if connected { format!("How the surface is measured — {fitting} fit {} tracking", choice.tracking.label()) } else { "How the surface is measured".to_string() });
    if connected && opts.lights.is_empty() {
        dim(ui, "This scanner reports no scan modes.");
    }
    let specs = light_tiles(m, &opts.lights, choice.light, locked);
    let enabled: Vec<bool> = opts.lights.iter().map(|o| o.enabled()).collect();
    for (o, c) in opts.lights.iter().zip(tile_grid(ui, &specs, &enabled)) {
        if c.picked || (c.fix && o.fix.is_some()) {
            next.light = o.value;
            changed = Some(Field::Light);
        }
    }
    if let Some(text) = m.and_then(|m| m.info.light(choice.light)) {
        ui.add_space(t.space_4);
        about_mode(ui, choice.light.label(), text);
    }

    // 3 What you scan.
    section_title(ui, 3, "What you scan", "Surface preset — sets exposure, gain and depth window");
    let specs = object_tiles(m, &opts.objects, choice.object, locked);
    let enabled: Vec<bool> = opts.objects.iter().map(|o| o.enabled()).collect();
    for (o, c) in opts.objects.iter().zip(tile_grid(ui, &specs, &enabled)) {
        if c.picked || (c.fix && o.fix.is_some()) {
            next.object = o.value;
            changed = Some(Field::Object);
        }
    }

    // 4 Detail and Motion.
    section_title(ui, 4, "Detail and Motion", "Host-side fusion and filtering");
    detail_and_motion(app, ui, locked);

    // 5 Extras.
    section_title(ui, 5, "Extras", "");
    extras(app, ui, locked);

    if let Some(field) = changed {
        if next != choice {
            app.choose_mode(field, next);
        }
    }
}

/// The footer: the summary (and for Global Marker what Start Capture will do) on the left, Close
/// and Start Capture on the right.
fn setup_footer(app: &ScanCraftApp, ui: &mut egui::Ui, can_start: bool, why_not: Option<&str>) -> Option<kit::Choice> {
    let t = Tokens::get();
    let width = ui.available_width();
    let actions = kit::Actions { primary: Some(("Start Capture", can_start)), primary_tip: Some(why_not.unwrap_or("Close this window and start a new pass with this setup (Space)")), cancel: Some("Close"), ..Default::default() };
    let buttons_w = 250.0;
    let text_w = (width - buttons_w - 3.0 * t.space_12).max(120.0);
    let m = app.modes();
    let summary = scan_modes::summary(&app.scan_config, m, app.record_colour().on);
    let plan = app.global_marker_plan();
    let status = why_not.map(|s| s.to_string()).or_else(|| plan.clone());
    let summary_g = ui.painter().layout("".to_string(), egui::FontId::proportional(t.font_body), t.form_ink, text_w);
    let _ = summary_g;
    let mut job = egui::text::LayoutJob::default();
    job.wrap.max_width = text_w;
    job.append("SETUP  ", 0.0, egui::TextFormat::simple(fonts::semibold(t.font_small), t.form_dim));
    job.append(&summary, 0.0, egui::TextFormat::simple(fonts::semibold(t.font_body), t.form_ink));
    let galley = ui.painter().layout_job(job);
    let status_g = status.as_ref().map(|s| ui.painter().layout(s.clone(), egui::FontId::proportional(t.font_small), if why_not.is_some() { t.warning } else { t.form_primary }, text_w));
    let h = (t.space_8 * 2.0 + galley.size().y + status_g.as_ref().map_or(0.0, |g| g.size().y + t.space_2)).max(t.form_footer_height);
    let (rect, _) = ui.allocate_exact_size(vec2(width, h), Sense::hover());
    ui.painter().rect_filled(rect, egui::CornerRadius { nw: 0, ne: 0, sw: t.radius_xl, se: t.radius_xl }, t.dialog_footer);
    t.secondary_hline(ui.painter(), rect.x_range(), rect.top(), t.dialog_rule);
    let mut y = rect.top() + t.space_8;
    let gh = galley.size().y;
    ui.painter().galley(pos2(rect.left() + t.space_12, y), galley, t.form_ink);
    y += gh + t.space_2;
    if let Some(g) = status_g {
        ui.painter().galley(pos2(rect.left() + t.space_12, y), g, t.form_primary);
    }
    let button_rect = Rect::from_min_size(pos2(rect.right() - buttons_w - t.space_12, rect.center().y - t.form_footer_height / 2.0), vec2(buttons_w, t.form_footer_height));
    let mut child = ui.new_child(egui::UiBuilder::new().max_rect(button_rect));
    kit::action_row(&mut child, &actions).choice
}

// ------------------------------------------------------------------------------- the Scan card

/// The setup summary of the Scan card (R6, R15): the summary line, the depth window and raw
/// recording, what a Global Marker start will do, and the button that opens the dialog.
pub fn summary_block(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let live = app.capture != Capture::Idle;
    let from_pass = app.strip_pass().map(|p| p.name.clone());
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new("Scan Setup").font(fonts::semibold(t.font_label)).color(t.form_ink));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let (text, color) = if live {
                ("Locked".to_string(), t.form_dim)
            } else if let Some(name) = from_pass.filter(|_| app.last_capture.as_ref().is_some_and(|l| l.pass.is_some())) {
                (format!("From {name}"), t.form_dim)
            } else {
                (String::new(), t.form_dim)
            };
            ui.label(egui::RichText::new(text).size(t.font_small).color(color));
        });
    });
    let summary = scan_modes::summary(&app.scan_config, app.modes(), app.record_colour().on);
    panel(ui, None, |ui| {
        ui.add(egui::Label::new(egui::RichText::new(summary).font(fonts::semibold(t.font_body)).color(t.form_ink)).wrap());
        dim(ui, &format!("Depth {:.0}–{:.0} mm · Recording raw: {}", app.settings.min_mm, app.settings.max_mm, if app.prefs.record_raw { "on" } else { "off" }));
        if let Some(plan) = app.global_marker_plan() {
            ui.label(egui::RichText::new(plan).size(t.font_small).color(t.form_primary));
        }
        if let Some(why) = app.live_mask_line() {
            ui.label(egui::RichText::new(format!("Live AI mask will be off for this pass: {why}")).size(t.font_small).color(t.warning));
        }
        let colour = app.record_colour();
        if !colour.on {
            if let Some(why) = colour.fixed.as_ref().filter(|_| app.connection.is_some()) {
                dim(ui, &format!("Colour off: {why}"));
            }
        }
    });
    ui.add_space(t.space_4);
    let first = app.passes.is_empty() && app.last_capture.is_none();
    let label = if first { "Scan Setup…" } else { "Change Setup…" };
    let r = kit::wide_button(ui, label, Button::Normal, !live);
    let r = if live { r.on_disabled_hover_text("Stop the capture first") } else { r.on_hover_text("Choose how the next pass is captured") };
    if r.clicked() {
        app.open_setup();
    }
    if let Some(note) = app.setup_notice.as_ref().map(|n| n.text.clone()).filter(|_| !app.setup_open) {
        ui.add_space(t.space_4);
        dim(ui, &note);
    }
    ui.add_space(t.space_6);
}

/// "Next pass: where is the object?" (R17, Q5).
pub fn next_pass_row(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let live = app.capture != Capture::Idle;
    if !app.passes.iter().any(|p| p.meta.alignment.is_placed()) {
        return;
    }
    let map_frame = app.scan_config.tracking == TrackingMode::GlobalMarker && app.marker_maps.chosen_map().is_some();
    ui.label(egui::RichText::new("Next pass: where is the object?").font(fonts::semibold(t.font_small)).color(t.form_ink));
    if map_frame {
        dim(ui, "The marker map is the frame: the new pass needs no answer here.");
        return;
    }
    ui.add_enabled_ui(!live, |ui| {
        let mut start = if app.next_start == PassStart::SamePosition { 1 } else { 0 };
        if kit::segmented(ui, &mut start, &["Object moved", "Same position"], &[], &[]) {
            app.next_start = if start == 1 { PassStart::SamePosition } else { PassStart::Moved };
        }
    });
    dim(
        ui,
        match app.next_start {
            PassStart::Moved => "The object was flipped or moved: the new pass is aligned afterwards on the Align tab.",
            PassStart::SamePosition => "Only if the object was not touched: the pass first finds its place on the scanned passes. Moved it? Choose Object moved.",
        },
    );
    // Same position cannot always start (an unaligned Object-moved set-up, too few markers for a
    // marker-placed mode): say why here, not only in a toast after Start.
    if app.next_start == PassStart::SamePosition {
        if let Some(why) = app.locate_blocked(None) {
            ui.label(egui::RichText::new(why).size(t.font_small).color(t.warning));
        }
    }
    ui.add_space(t.space_6);
}

/// The strip after a Stop (R16, R18): the pass just captured and the three ways on; after a
/// marker map capture the map (R13).
pub fn pass_strip(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let Some(last) = app.last_capture.clone() else { return };
    if app.capture != Capture::Idle {
        return;
    }
    if let Some(map) = &last.map {
        map_strip(app, ui, map);
        return;
    }
    let Some(id) = last.pass else { return };
    let Some(p) = app.passes.iter().find(|p| p.id == id) else { return };
    let (name, frames, points, keyframes) = (p.name.clone(), p.frames, p.layer.len(), p.kept_keyframes());
    let lost = p.meta.capture.as_ref().and_then(|c| c.lock().ok()).map(|l| {
        let f = l.record.total_frames();
        (f.lost, f.processed)
    });
    let placement = match (p.meta.alignment.label(), p.meta.start) {
        (label, _) if label.starts_with("Reference") => "Reference".to_string(),
        (label, PassStart::SamePosition) if label.starts_with("Unaligned") => "Not placed: Align it".to_string(),
        (_, PassStart::SamePosition) => "Same position".to_string(),
        (label, _) => label.to_string(),
    };
    let own = app.setup_differs_from_pass(id);
    let refusal = app.continue_refusal(id);
    let mixed = app.mixed_settings(id);
    panel(ui, Some(t.form_primary), |ui| {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new(format!("{name} finished")).font(fonts::semibold(t.font_label)).color(t.form_ink));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(egui::RichText::new(&placement).size(t.font_small).color(if placement.starts_with("Not placed") { t.warning } else { t.form_success }));
            });
        });
        let pass_config = app.passes.iter().find(|p| p.id == id).map(|p| p.meta.scan_config.clone()).unwrap_or_default();
        let summary = scan_modes::summary(&pass_config, app.modes(), app.pass_has_colour(&pass_config));
        dim(ui, &summary);
        ui.horizontal(|ui| {
            stat(ui, "FRAMES", &thousands(frames as usize), &lost.filter(|(l, _)| *l > 0).map(|(l, n)| format!("{l} lost ({:.1}%)", 100.0 * l as f32 / n.max(1) as f32)).unwrap_or_else(|| "none lost".into()));
            stat(ui, "POINTS", &thousands(points), &format!("{keyframes} keyframes"));
        });
        if let Some(lines) = &mixed {
            ui.label(egui::RichText::new("Mixed settings (captured before 2026-12)").size(t.font_small).color(t.warning));
            for l in lines {
                dim(ui, l);
            }
        }
        let busy = app.capture != Capture::Idle;
        let blocked = refusal.clone();
        // A continue with changed fixed settings is refused here (R18, Q4): it would run on the
        // pass's own settings while the card shows others.
        let continue_why = match (&blocked, &own) {
            (Some(why), _) => Some(why.clone()),
            (None, Some(own)) => Some(format!("The setup differs from this pass's ({own}). A pass keeps one scan mode: use New Pass, Other Settings… or set the setup back")),
            _ => None,
        };
        let r = kit::wide_button(ui, "Continue This Pass", Button::Normal, continue_why.is_none() && !busy);
        let r = match &continue_why {
            Some(why) => r.on_disabled_hover_text(why.as_str()),
            None => r.on_hover_text(crate::ui_panels::CONTINUE_HELP),
        };
        if r.clicked() {
            app.continue_last();
        }
        let start_why = app.start_blocked_for_new_pass(id);
        let r = kit::wide_button(ui, "New Pass, Same Settings", Button::Primary, start_why.is_none());
        let r = match &start_why {
            Some(why) => r.on_disabled_hover_text(why.as_str()),
            None => r.on_hover_text("Start a new pass with this pass's settings"),
        };
        if r.clicked() {
            app.new_pass_same_settings();
        }
        let r = kit::wide_button(ui, "New Pass, Other Settings…", Button::Normal, true).on_hover_text("Open Scan Setup, starting from this pass's settings");
        if r.clicked() {
            app.new_pass_other_settings();
        }
        dim(ui, &format!("Continue uses {name}'s own settings. Continue only if the object has not moved."));
        if let Some(own) = &own {
            dim(ui, &format!("The setup now differs: Continue would use {own}."));
        }
    });
    ui.add_space(t.space_6);
}

fn stat(ui: &mut egui::Ui, label: &str, value: &str, note: &str) {
    let t = Tokens::get();
    egui::Frame::NONE.fill(t.dialog_footer).corner_radius(t.radius_md).inner_margin(egui::Margin::same(6)).show(ui, |ui| {
        ui.set_min_width((ui.available_width() / 2.0 - 12.0).max(60.0));
        ui.vertical(|ui| {
            ui.label(egui::RichText::new(label).size(t.font_micro).color(t.form_dim));
            ui.label(egui::RichText::new(value).font(egui::FontId::monospace(t.font_label)).color(t.form_ink));
            ui.label(egui::RichText::new(note).size(t.font_micro).color(t.form_dim));
        });
    });
}

fn map_strip(app: &mut ScanCraftApp, ui: &mut egui::Ui, map: &crate::app::MapResult) {
    let t = Tokens::get();
    panel(ui, Some(if map.usable { t.form_primary } else { t.warning }), |ui| {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new(if map.usable { "Marker map saved" } else { "No marker map kept" }).font(fonts::semibold(t.font_label)).color(t.form_ink));
        });
        dim(ui, &map.name);
        ui.horizontal(|ui| {
            stat(ui, "MARKERS KEPT", &map.markers.to_string(), if map.usable { "" } else { "too few" });
            if let Some((before, after)) = map.rms_mm {
                stat(ui, "REFINE RMS", &format!("{after:.2} mm"), &format!("was {before:.2} mm"));
            }
        });
        if map.usable {
            if kit::wide_button(ui, "Scan the Object", Button::Primary, app.start_blocked().is_none()).clicked() {
                app.start_scan();
            }
        }
        if kit::wide_button(ui, "Capture Again", Button::Normal, app.connection.is_some()).clicked() {
            app.capture_marker_map();
        }
        dim(ui, if map.usable { "No pass was added and no raw stream was recorded. Global Marker passes will align straight into this map's frame." } else { "Capture again and move more slowly, with more markers in view." });
    });
    ui.add_space(t.space_6);
}

fn thousands(n: usize) -> String {
    let s = n.to_string();
    let mut out = String::new();
    for (i, c) in s.chars().rev().enumerate() {
        if i > 0 && i % 3 == 0 {
            out.push(',');
        }
        out.push(c);
    }
    out.chars().rev().collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_driver_revopoint::modes::pop4_modes;

    /// Every choice worth laying out: the default, each tracking mode with each scan mode, and
    /// the shiny / dark presets (so greyed tiles with a reason and a fix are all there).
    fn choices(m: &ModeSupport) -> Vec<Choice> {
        let mut out = Vec::new();
        for l in m.light_sources.iter().map(|(l, _)| *l) {
            for t in m.tracking_modes.iter().map(|(t, _)| *t) {
                for o in m.object_types.iter().map(|(o, _)| *o) {
                    out.push(Choice { light: l, tracking: t, object: o });
                }
            }
        }
        out
    }

    fn all_specs(m: &ModeSupport, c: Choice, locked: bool) -> Vec<Vec<TileSpec>> {
        let o = scan_modes::options(Some(m), c);
        vec![tracking_tiles(Some(m), &o.tracking, c.tracking, locked), light_tiles(Some(m), &o.lights, c.light, locked), object_tiles(Some(m), &o.objects, c.object, locked)]
    }

    fn ctx() -> egui::Context {
        let ctx = egui::Context::default();
        fonts::install(&ctx);
        ctx
    }

    #[test]
    fn tiles_never_clip_or_overlap_at_the_smallest_and_largest_dialog() {
        let m = pop4_modes();
        let ctx = ctx();
        // The body's width: the dialog is window - 80 (at most 1060), less the card margins.
        // 1100 x 680 -> 1020 - 24, 1440 x 900 -> 1060 - 24, the narrowest dialog 520 - 24.
        let widths = [496.0_f32, 700.0, 996.0, 1036.0];
        let mut worst_h = 0.0_f32;
        let mut n = 0;
        for _ in 0..2 {
            crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(1440.0, 900.0))), ..Default::default() }, |ui| {
                for c in choices(&m) {
                    for specs in all_specs(&m, c, false) {
                        for &width in &widths {
                            let cols = tile_columns(width, specs.len());
                            let w = (width - TILE_GAP * (cols as f32 - 1.0)) / cols as f32;
                            let layouts: Vec<TileLayout> = specs.iter().map(|s| layout_tile(ui, s, w, s.reason.is_none())).collect();
                            let heights: Vec<f32> = layouts.iter().map(|l| l.height).collect();
                            let rects = grid_rects(pos2(0.0, 0.0), width, cols, &heights);
                            for (i, a) in rects.iter().enumerate() {
                                assert!(a.width() >= 20.0 && a.right() <= width + 0.01, "tile {i} leaves the row: {a:?} in {width}");
                                for b in &rects[i + 1..] {
                                    assert!(!a.intersects(*b), "tiles overlap at {width}: {a:?} {b:?}");
                                }
                            }
                            let inner = w - 2.0 * PAD;
                            for (s, l) in specs.iter().zip(&layouts) {
                                // Each text is wrapped to the tile's inner width, and the tile is as tall as all of them.
                                for g in [Some(&l.title), l.body.as_ref(), l.needs.as_ref(), l.reason.as_ref(), l.fix.as_ref()].into_iter().flatten() {
                                    assert!(g.size().x <= inner + 0.5, "{} is {} wide in {inner}: {:?}", s.title, g.size().x, g.text());
                                }
                                let texts: f32 = [Some(&l.title), l.body.as_ref(), l.needs.as_ref(), l.reason.as_ref(), l.fix.as_ref()].into_iter().flatten().map(|g| g.size().y).sum();
                                assert!(l.height >= texts + 2.0 * PAD, "{} is clipped: {} < {}", s.title, l.height, texts + 2.0 * PAD);
                                worst_h = worst_h.max(l.height);
                                n += 1;
                            }
                        }
                    }
                }
            });
        }
        assert!(n > 1000, "laid out {n} tiles");
        assert!(worst_h < 330.0, "a tile is {worst_h} tall: the dialog would not show a row");
    }

    #[test]
    fn a_tile_grid_is_drawn_in_the_room_it_has() {
        let m = pop4_modes();
        let ctx = ctx();
        let c = Choice { light: LightSource::CrossLines, tracking: TrackingMode::Marker, object: ObjectType::Reflective };
        for width in [496.0_f32, 1036.0] {
            for specs in all_specs(&m, c, false) {
                let enabled: Vec<bool> = specs.iter().map(|s| s.reason.is_none()).collect();
                let mut below = 0.0;
                crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(1440.0, 900.0))), ..Default::default() }, |ui| {
                    ui.set_width(width);
                    let before = ui.cursor().min.y;
                    let clicks = tile_grid(ui, &specs, &enabled);
                    assert_eq!(clicks.len(), specs.len());
                    below = ui.cursor().min.y - before;
                });
                assert!(below > 0.0);
            }
        }
    }

    #[test]
    fn the_tile_texts_use_the_users_words() {
        // No wire or firmware jargon on a tile, tooltip, reason or fix; a pass is never a "scan".
        let m = pop4_modes();
        let banned = ["fmt", "dsp", "firmware", "cgi", "register", "0x", "frame time"];
        for c in choices(&m) {
            for specs in all_specs(&m, c, false) {
                for s in specs {
                    for text in [&s.title, &s.body, &s.needs, &s.tip, &s.right].into_iter().chain(s.reason.iter()).chain(s.fix.iter()).chain(s.badge.as_ref().map(|(t, _)| t)) {
                        let low = text.to_lowercase();
                        for w in banned {
                            assert!(!low.contains(w), "{:?} contains {w:?}: {text}", s.id);
                        }
                    }
                }
            }
        }
    }
}
