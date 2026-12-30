//! The Scan Setup dialog and the pieces of the Scan card that go with it (the setup summary, the
//! pass strip): `docs/reports/scan-setup-redesign/proposal.md` (superseding the original tile-wall
//! layout of `docs/design/scan-setup/requirements.md`).
//!
//! Layout: **Scan mode** (primary decision, balanced 3-column grid, link-unavailable modes in a
//! compact strip below), then quieter **Tracking**, **What you scan** (fixed-slot chips), inline
//! **Motion**, and a folded **More settings** bar (Detail, Record colour, Density) with a labelled
//! live summary. Incompatible Tracking / What you scan options stay in their fixed slots, dimmed,
//! and reconcile on click with an `Adjusted` strip attached above the sticky footer (no layout
//! jump under the pointer).

use std::sync::Arc;

use eframe::egui::{self, pos2, vec2, Color32, FontId, Rect, Sense};
use scancraft_driver::{AccuracyPreset, BadgeKind, LightSource, ModeSupport, ModeText, ObjectType, TrackingMode, TurntableMode};
use scancraft_ui::fonts;
use scancraft_ui::kit::{self, Button};
use scancraft_ui::theme::Tokens;

use crate::app::{Capture, ScanCraftApp};
use crate::file_picker::PickPurpose;
use crate::scan_modes::{self, Choice, Field, OptionState};
use crate::ui_marker_maps::NO_MAP_LABEL;
use crate::ui_panels::grey_because;

/// The narrowest a tile gets before the row wraps to fewer columns.
pub const TILE_MIN_WIDTH: f32 = 190.0;
/// Minimum width for primary Scan mode tiles so 5 modes lay out 3 + 2 instead of 5 narrow columns.
pub const SCAN_TILE_MIN_WIDTH: f32 = 250.0;
const TILE_GAP: f32 = 8.0;

// ------------------------------------------------------------------------------------- tiles

/// One option as a tile.
#[derive(Clone, Debug, Default)]
pub struct TileSpec {
    pub id: String,
    pub icon: String,
    pub title: String,
    /// Chip text and kind (from the driver or a quiet `Default` cue).
    pub badge: Option<(String, BadgeKind)>,
    /// Right of the title: the working distance.
    pub right: String,
    /// What it is for.
    pub body: String,
    /// "Needs: ..." (enabled tiles).
    pub needs: String,
    /// A dimmed tile's short reason, and the fix it offers.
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
}

const PAD: f32 = 9.0;
const ICON: f32 = 15.0;
const BADGE_PAD: f32 = 5.0;

fn layout_tile(ui: &egui::Ui, spec: &TileSpec, width: f32, enabled: bool) -> TileLayout {
    let t = Tokens::get();
    let inner = (width - 2.0 * PAD).max(20.0);
    let ink = if enabled { t.form_ink } else { t.form_dim };
    let lay = |text: &str, font: FontId, color: Color32, wrap: f32| ui.painter().layout(text.to_string(), font, color, wrap);
    let title_x = if spec.icon.is_empty() { 0.0 } else { ICON + t.space_6 };
    let right = (!spec.right.is_empty()).then(|| lay(&spec.right, egui::FontId::monospace(t.font_small), t.form_dim, f32::INFINITY));
    let right_w = right.as_ref().map_or(0.0, |g| g.size().x + t.space_6);
    let title = lay(&spec.title, fonts::semibold(t.font_label), ink, (inner - title_x - right_w).max(20.0));
    let badge = spec.badge.as_ref().map(|(text, kind)| (lay(text, egui::FontId::proportional(t.font_micro), badge_ink(*kind), f32::INFINITY), *kind));
    let badge_inline = badge.as_ref().is_some_and(|(g, _)| {
        let used = title_x + title.size().x + t.space_6 + g.size().x + 2.0 * BADGE_PAD + right_w;
        title.size().y < t.font_label * 1.8 && used <= inner
    });
    let small = egui::FontId::proportional(t.font_small);
    let body = (!spec.body.is_empty()).then(|| lay(&spec.body, small.clone(), if enabled { t.form_dim } else { t.form_dim.gamma_multiply(0.75) }, inner));
    let needs_text = if spec.reason.is_none() && !spec.needs.is_empty() { format!("Needs: {}", spec.needs) } else { String::new() };
    let needs = (!needs_text.is_empty()).then(|| lay(&needs_text, small.clone(), t.form_dim, inner));
    let reason = spec.reason.as_ref().map(|r| lay(r, small.clone(), t.form_dim, inner));
    let mut h = PAD + title.size().y.max(ICON);
    if badge.is_some() && !badge_inline {
        h += t.space_3 + t.font_micro + 2.0 * 2.0;
    }
    for g in [&body, &needs, &reason].into_iter().flatten() {
        h += t.space_3 + g.size().y;
    }
    TileLayout { height: h + PAD, title, right, badge, badge_inline, body, needs, reason }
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
/// A dimmed tile with a `fix` is clickable and reports `click.fix = true` so clicking reconciles.
fn paint_tile(ui: &mut egui::Ui, rect: Rect, spec: &TileSpec, layout: &TileLayout, enabled: bool) -> TileClick {
    let t = Tokens::get();
    let id = egui::Id::new(("scan_setup_tile", &spec.id));
    let clickable = !spec.locked && (enabled || spec.fix.is_some());
    let sense = if clickable { Sense::click() } else { Sense::hover() };
    let response = ui.interact(rect, id, sense);
    let hovered = response.hovered() && clickable;
    let painter = ui.painter();
    let (fill, stroke) = if spec.selected {
        (t.selected_bg, egui::Stroke::new(1.5, t.form_primary))
    } else if hovered {
        (t.control_fill, egui::Stroke::new(1.0, t.form_primary.gamma_multiply(if enabled { 0.7 } else { 0.45 })))
    } else {
        (t.control_fill, egui::Stroke::new(1.0, t.control_border))
    };
    painter.rect(rect, t.radius_md, if enabled || spec.selected { fill } else { fill.gamma_multiply(0.65) }, stroke, egui::StrokeKind::Inside);
    let left = rect.left() + PAD;
    let mut y = rect.top() + PAD;
    let title_x = if spec.icon.is_empty() { left } else { left + ICON + t.space_6 };
    if !spec.icon.is_empty() {
        let icon_rect = Rect::from_min_size(pos2(left, y), vec2(ICON, ICON));
        scancraft_ui::icons::paint_icon(painter, icon_rect, &spec.icon, if enabled { 1.0 } else { 0.45 });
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
            let x = if layout.right.is_some() {
                title_x + layout.title.size().x + t.space_6
            } else {
                rect.right() - PAD - g.size().x - 2.0 * BADGE_PAD
            };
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
        y += t.space_3;
        painter.galley(pos2(left, y), g.clone(), Color32::WHITE);
        y += g.size().y;
    }
    if hovered {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    let label = spec.title.clone();
    response.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::RadioButton, enabled, spec.selected, &label));
    if !spec.tip.is_empty() {
        response.clone().on_hover_text(&spec.tip);
    }
    let mut click = TileClick::default();
    if response.clicked() && clickable {
        if enabled {
            click.picked = true;
        } else if spec.fix.is_some() {
            click.fix = true;
        }
    }
    click
}

/// How many columns a row of tiles gets in `width`: as many as fit, at most `n`.
/// The rows are balanced: 6 tiles in room for 5 columns go 3 + 3, not 5 + 1.
pub fn tile_columns(width: f32, n: usize) -> usize {
    tile_columns_with_min(width, n, TILE_MIN_WIDTH, n)
}

/// Primary Scan mode grid columns: capped at 3 so 5 modes lay out 3 + 2 cleanly (~325 pt wide).
pub fn scan_tile_columns(width: f32, n: usize) -> usize {
    tile_columns_with_min(width, n, SCAN_TILE_MIN_WIDTH, 3)
}

fn tile_columns_with_min(width: f32, n: usize, min_w: f32, max_cols: usize) -> usize {
    let n = n.max(1);
    let cap = max_cols.clamp(1, n);
    let max = (((width + TILE_GAP) / (min_w + TILE_GAP)).floor() as usize).clamp(1, cap);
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
    tile_grid_cols(ui, specs, enabled, tile_columns(ui.available_width(), specs.len()))
}

fn tile_grid_cols(ui: &mut egui::Ui, specs: &[TileSpec], enabled: &[bool], cols: usize) -> Vec<TileClick> {
    if specs.is_empty() {
        return Vec::new();
    }
    let width = ui.available_width();
    let cols = cols.clamp(1, specs.len());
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

/// User-facing tooltip text (no internal `Source: docs/...` file paths).
fn tip_of(text: Option<&ModeText>, reason: Option<&str>, fix: Option<&str>) -> String {
    let mut lines = Vec::new();
    if let Some(r) = reason {
        lines.push(r.to_string());
    }
    if let Some(f) = fix {
        lines.push(format!("Click to {f}."));
    }
    if let Some(t) = text {
        if !t.use_for.is_empty() {
            lines.push(t.use_for.clone());
        }
        if !t.needs.is_empty() {
            lines.push(format!("Needs: {}", t.needs));
        }
        if !t.avoid_when.is_empty() {
            lines.push(format!("Avoid when: {}", t.avoid_when));
        }
        if !t.speed.is_empty() || !t.detail.is_empty() {
            let mut parts = Vec::new();
            if !t.speed.is_empty() {
                parts.push(format!("Speed: {}", t.speed));
            }
            if !t.detail.is_empty() {
                parts.push(format!("Detail: {}", t.detail));
            }
            lines.push(parts.join(" · "));
        }
        if !t.status.is_empty() {
            lines.push(format!("Note: {}", t.status));
        }
    }
    lines.join("\n")
}

fn range_text(t: Option<&ModeText>) -> String {
    t.and_then(|t| t.distance_mm).map(|(a, b)| format!("{a}–{b} mm")).unwrap_or_default()
}

/// True when `t` carries the "Handheld untested" caution badge (consolidated into one quiet
/// caption instead of plastered on every tile, M1).
fn is_handheld_untested(t: Option<&ModeText>) -> bool {
    t.and_then(|t| t.badge.as_ref()).is_some_and(|b| b.text.eq_ignore_ascii_case("Handheld untested"))
}

/// Caution badge kept visible on tiles/chips (`Simulator only`, `Unverified`), filtering out
/// `"Handheld untested"` (M1) and `"Start here"` (replaced by quiet `Default`, H1).
fn visible_caution_badge(t: Option<&ModeText>) -> Option<(String, BadgeKind)> {
    let b = t.and_then(|t| t.badge.as_ref())?;
    if b.kind == BadgeKind::Caution && !b.text.eq_ignore_ascii_case("Handheld untested") {
        Some((b.text.clone(), b.kind))
    } else {
        None
    }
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

/// Shortens a `needs` sentence for compact Tracking cards (first clause, capped cleanly).
fn short_needs(s: &str) -> String {
    let first = s.split(';').next().unwrap_or(s).trim().trim_end_matches('.');
    // Drop parenthetical clarifications in the card face (the full text stays in the tooltip).
    let mut out = String::with_capacity(first.len());
    let mut depth = 0usize;
    for ch in first.chars() {
        match ch {
            '(' => depth += 1,
            ')' => depth = depth.saturating_sub(1),
            _ if depth == 0 => out.push(ch),
            _ => {}
        }
    }
    let cleaned = out.split_whitespace().collect::<Vec<_>>().join(" ");
    if cleaned.chars().count() > 54 {
        format!("{}…", cleaned.chars().take(53).collect::<String>().trim_end())
    } else {
        cleaned
    }
}

pub fn tracking_tiles(m: Option<&ModeSupport>, opts: &[OptionState<TrackingMode>], current: TrackingMode, locked: bool) -> Vec<TileSpec> {
    let rec = m.and_then(|m| m.info.recommended.as_ref()).map(|r| r.tracking);
    opts.iter()
        .map(|o| {
            let text = m.and_then(|m| m.info.tracking(o.value));
            let badge = visible_caution_badge(text).or_else(|| (rec == Some(o.value)).then(|| ("Default".to_string(), BadgeKind::Note)));
            let full_body = text.map(|t| t.use_for.clone()).filter(|s| !s.is_empty()).unwrap_or_else(|| scan_modes::tracking_generic(o.value).to_string());
            let (body, needs) = if o.enabled() {
                // Keep first sentence on the card face; full text is in the tooltip.
                let first = full_body.split('.').next().map(|s| format!("{}.", s.trim())).unwrap_or(full_body);
                let n = text.map(|t| short_needs(&t.needs)).unwrap_or_default();
                (first, n)
            } else {
                (String::new(), String::new())
            };
            TileSpec {
                id: format!("tracking:{:?}", o.value),
                icon: if scancraft_ui::icons::exists(tracking_icon(o.value)) { tracking_icon(o.value).into() } else { String::new() },
                title: o.label.clone(),
                badge,
                body,
                needs,
                reason: o.disabled.clone(),
                fix: o.fix.clone(),
                selected: o.value == current,
                tip: tip_of(text, o.disabled.as_deref(), o.fix.as_deref()),
                locked,
                ..Default::default()
            }
        })
        .collect()
}

pub fn light_tiles(m: Option<&ModeSupport>, opts: &[OptionState<LightSource>], current: LightSource, locked: bool) -> Vec<TileSpec> {
    let rec = m.and_then(|m| m.info.recommended.as_ref()).map(|r| r.light);
    opts.iter()
        .map(|o| {
            let text = m.and_then(|m| m.info.light(o.value));
            let badge = visible_caution_badge(text).or_else(|| (rec == Some(o.value)).then(|| ("Default".to_string(), BadgeKind::Note)));
            TileSpec {
                id: format!("light:{:?}", o.value),
                icon: light_icon(o.value).into(),
                title: o.label.clone(),
                badge,
                right: range_text(text),
                body: text.map(|t| t.use_for.clone()).unwrap_or_default(),
                needs: String::new(),
                reason: o.disabled.clone(),
                fix: o.fix.clone(),
                selected: o.value == current,
                tip: tip_of(text, o.disabled.as_deref(), o.fix.as_deref()),
                locked,
            }
        })
        .collect()
}

#[cfg(test)]
pub fn object_tiles(m: Option<&ModeSupport>, opts: &[OptionState<ObjectType>], current: ObjectType, locked: bool) -> Vec<TileSpec> {
    opts.iter()
        .map(|o| {
            let text = m.and_then(|m| m.info.object(o.value));
            TileSpec {
                id: format!("object:{:?}", o.value),
                title: o.label.clone(),
                badge: visible_caution_badge(text),
                body: text.map(|t| t.use_for.clone()).unwrap_or_default(),
                needs: String::new(),
                reason: o.disabled.clone(),
                fix: o.fix.clone(),
                selected: o.value == current,
                tip: tip_of(text, o.disabled.as_deref(), o.fix.as_deref()),
                locked,
                ..Default::default()
            }
        })
        .collect()
}

// ----------------------------------------------------------------------------------- the dialog

/// Primary section heading (Scan mode). Fixed minimum height so toggling `Adjusted` causes zero shift (H3).
fn primary_heading(ui: &mut egui::Ui, title: &str, adjusted: bool) {
    let t = Tokens::get();
    ui.add_space(t.space_4);
    ui.horizontal(|ui| {
        ui.set_min_height(t.font_heading + 6.0);
        ui.label(egui::RichText::new(title).font(fonts::semibold(t.font_heading)).color(t.form_ink));
        if adjusted {
            adjusted_tag(ui);
        }
    });
    ui.add_space(t.space_4);
}

/// Secondary ("adjust if needed") section heading: quieter than Scan mode, with a short hint.
/// Fixed minimum height so toggling `Adjusted` causes zero vertical shift (H3).
fn secondary_heading(ui: &mut egui::Ui, title: &str, hint: &str, adjusted: bool) {
    let t = Tokens::get();
    ui.add_space(t.space_8);
    ui.horizontal_wrapped(|ui| {
        ui.set_min_height(t.font_label + 6.0);
        ui.label(egui::RichText::new(title).font(fonts::semibold(t.font_label)).color(t.form_ink));
        if adjusted {
            adjusted_tag(ui);
        } else if !hint.is_empty() {
            ui.label(egui::RichText::new(hint).size(t.font_small).color(t.form_dim));
        }
    });
    ui.add_space(t.space_3);
}

fn adjusted_tag(ui: &mut egui::Ui) {
    let t = Tokens::get();
    egui::Frame::NONE
        .fill(t.form_primary.gamma_multiply(0.14))
        .stroke(egui::Stroke::new(1.0, t.form_primary.gamma_multiply(0.55)))
        .corner_radius(3)
        .inner_margin(egui::Margin::symmetric(5, 1))
        .show(ui, |ui| {
            ui.label(egui::RichText::new("Adjusted").size(t.font_micro).color(t.form_primary));
        });
}

/// `n` columns side by side, each its own top-aligned layout (`ui.columns` justifies, which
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

/// Labelled 1-line disclosure for the selected scan mode's details (M4).
fn mode_details_bar(ui: &mut egui::Ui, title: &str, text: &ModeText, open: &mut bool) {
    let t = Tokens::get();
    let mut parts = vec![title.to_string()];
    if !text.speed.is_empty() {
        parts.push(text.speed.clone());
    }
    if !text.detail.is_empty() {
        parts.push(format!("Detail: {}", text.detail.split(':').next().unwrap_or(&text.detail).trim()));
    }
    if !text.avoid_when.is_empty() {
        let first = text.avoid_when.split(';').next().unwrap_or(&text.avoid_when).trim().trim_end_matches('.');
        parts.push(format!("Avoid: {first}"));
    }
    let line = parts.join(" · ");
    let row_resp = ui.horizontal(|ui| {
        let (icon_rect, _) = ui.allocate_exact_size(vec2(12.0, 16.0), Sense::hover());
        kit::disclosure(ui.painter(), icon_rect.center(), *open, t.form_dim);
        // Single-line truncated summary keeps row height invariant across modes (H3).
        ui.add(egui::Label::new(egui::RichText::new(&line).size(t.font_small).color(t.form_dim)).truncate());
    }).response;
    let bar_rect = Rect::from_min_max(row_resp.rect.min, pos2(ui.max_rect().right().max(row_resp.rect.right()), row_resp.rect.bottom()));
    let resp = ui.interact(bar_rect, egui::Id::new("setup_mode_details_toggle"), Sense::click());
    resp.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::CollapsingHeader, true, *open, &line));
    if resp.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    resp.clone().on_hover_text(&line);
    if resp.clicked() {
        *open = !*open;
    }
    if *open {
        ui.add_space(t.space_4);
        panel(ui, None, |ui| {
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
                caption(ui, "Note", &text.status);
            };
            if wide {
                columns(ui, 2, &[1.7, 1.0], |i, ui| if i == 0 { left(ui) } else { right(ui) });
            } else {
                left(ui);
                right(ui);
            }
        });
    }
}

/// Truncates a long driver reason to one concise line; the full reason stays in the hover tooltip (L1).
fn short_reason(reason: &str) -> String {
    let trimmed = reason.strip_prefix("Not available yet: ").unwrap_or(reason).trim();
    if trimmed.chars().count() <= 84 {
        trimmed.to_string()
    } else {
        let cut: String = trimmed.chars().take(83).collect();
        format!("{}…", cut.trim_end())
    }
}

/// Compact muted strip for link-unavailable and unbuilt scan modes, grouped by reason (L1, L2).
fn unavailable_modes_strip(ui: &mut egui::Ui, unavailable: &[&OptionState<LightSource>]) {
    if unavailable.is_empty() {
        return;
    }
    let t = Tokens::get();
    // Group modes sharing the exact same reason (e.g. Cross Lines + Single Line without HID).
    let mut groups: Vec<(Vec<&str>, &str)> = Vec::new();
    for o in unavailable {
        let why = o.disabled.as_deref().unwrap_or("Unavailable");
        if let Some((names, _)) = groups.iter_mut().find(|(_, r)| *r == why) {
            names.push(&o.label);
        } else {
            groups.push((vec![&o.label], why));
        }
    }
    ui.add_space(t.space_3);
    for (names, full_reason) in groups {
        let short = short_reason(full_reason);
        let line = format!("Unavailable: {} — {}", names.join(", "), short);
        let r = ui.add(egui::Label::new(egui::RichText::new(line).size(t.font_small).color(t.form_dim)).wrap());
        if short != full_reason {
            r.on_hover_text(full_reason);
        }
    }
}

/// Fixed-slot row of compact chips for "What you scan" (H2). Clicking a dimmed chip reconciles.
fn object_chips(ui: &mut egui::Ui, m: Option<&ModeSupport>, opts: &[OptionState<ObjectType>], current: ObjectType, locked: bool) -> Option<ObjectType> {
    let t = Tokens::get();
    let mut picked = None;
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = vec2(t.space_6, t.space_6);
        for o in opts {
            let text = m.and_then(|m| m.info.object(o.value));
            let selected = o.value == current;
            let enabled = o.enabled();
            let clickable = !locked && (enabled || o.fix.is_some());
            let badge = visible_caution_badge(text);
            let title_ink = if selected {
                t.selected_ink
            } else if enabled {
                t.form_ink
            } else {
                t.form_dim
            };
            let title_g = ui.painter().layout_no_wrap(o.label.clone(), fonts::semibold(t.font_label), title_ink);
            let badge_g = badge.as_ref().map(|(txt, kind)| (ui.painter().layout_no_wrap(txt.clone(), egui::FontId::proportional(t.font_micro), badge_ink(*kind)), *kind));
            let pad_x = 10.0;
            let h = 28.0;
            let badge_w = badge_g.as_ref().map_or(0.0, |(g, _)| t.space_6 + g.size().x + 2.0 * BADGE_PAD);
            let w = pad_x * 2.0 + title_g.size().x + badge_w;
            let (rect, response) = ui.allocate_exact_size(vec2(w, h), if clickable { Sense::click() } else { Sense::hover() });
            let hovered = response.hovered() && clickable;
            let (fill, stroke) = if selected {
                (t.selected_bg, egui::Stroke::new(1.5, t.form_primary))
            } else if hovered {
                (t.control_fill, egui::Stroke::new(1.0, t.form_primary.gamma_multiply(if enabled { 0.7 } else { 0.45 })))
            } else {
                (t.control_fill, egui::Stroke::new(1.0, t.control_border))
            };
            ui.painter().rect(rect, t.radius_md, if enabled || selected { fill } else { fill.gamma_multiply(0.6) }, stroke, egui::StrokeKind::Inside);
            ui.painter().galley(pos2(rect.left() + pad_x, rect.center().y - title_g.size().y / 2.0), title_g.clone(), title_ink);
            if let Some((g, kind)) = &badge_g {
                let bx = rect.left() + pad_x + title_g.size().x + t.space_6;
                paint_badge(ui.painter(), pos2(bx, rect.center().y - (t.font_micro + 4.0) / 2.0), g, *kind);
            }
            if hovered {
                ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
            }
            let chip_label = o.label.clone();
            response.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::RadioButton, enabled, selected, &chip_label));
            let tip = tip_of(text, o.disabled.as_deref(), o.fix.as_deref());
            if !tip.is_empty() {
                response.clone().on_hover_text(tip);
            }
            if response.clicked() && clickable {
                picked = Some(o.value);
            }
        }
    });
    // One compact derived line explaining excluded presets (H2, H4: never hard-coded).
    let mut groups: Vec<(Vec<&str>, &str)> = Vec::new();
    let mut any_fixable = false;
    for o in opts {
        if let Some(why) = o.disabled.as_deref() {
            if o.fix.is_some() {
                any_fixable = true;
            }
            if let Some((names, _)) = groups.iter_mut().find(|(_, r)| *r == why) {
                names.push(&o.label);
            } else {
                groups.push((vec![&o.label], why));
            }
        }
    }
    if !groups.is_empty() {
        let lower_first = |s: &str| {
            let mut chars = s.chars();
            match chars.next() {
                Some(c) => format!("{}{}", c.to_lowercase(), chars.as_str()),
                None => String::new(),
            }
        };
        let summary: Vec<String> = groups
            .into_iter()
            .map(|(names, why)| format!("{}: {}", names.join(", "), lower_first(why)))
            .collect();
        ui.add_space(t.space_2);
        let suffix = if any_fixable { " (click a preset to switch)." } else { "." };
        dim(ui, &format!("{}{}", summary.join(" · "), suffix));
    }
    picked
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
                Some(why) => grey_because(r, why),
                None => r.on_hover_text("Capture only the markers (no surface); the map is refined and saved in your marker map library when you stop"),
            };
            if r.clicked() {
                app.close_setup();
                app.capture_marker_map();
            }
            let browsing = app.picker.is_open();
            let r = kit::button(ui, "Import Revo Markers…", Button::Normal, !locked && !browsing);
            let r = if locked { grey_because(r, "Stop the capture first") } else if browsing { grey_because(r, "A file window is already open") } else { r.on_hover_text("Revo Scan's marker file (marker_framework.mkf in a Revo project folder) as a marker map") };
            if r.clicked() {
                app.pick(&ui.ctx().clone(), PickPurpose::ImportMarkers);
            }
            if let Some(map) = app.marker_maps.chosen_map().cloned().filter(|m| app.marker_maps.in_library(m)) {
                let r = kit::button(ui, "Delete Marker Map…", Button::Danger, !locked);
                let r = if locked { grey_because(r, "Stop the capture first") } else { r.on_hover_text("Delete the chosen map from your library; passes tracked against it keep their copy") };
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

/// Label width of the Motion and Capture rows, so their controls start on one line.
const ROW_LABEL_W: f32 = 52.0;

/// Inline Motion row (M2): always visible because Turntable changes tracking & table removal.
/// Stacks cleanly on narrow dialogs (<= 640 pt) and hosts the single quiet "Handheld use is not
/// tested with this mode." caption (M1) below all selection rows so switching modes never shifts
/// tiles above (H3).
fn motion_row(app: &mut ScanCraftApp, ui: &mut egui::Ui, locked: bool, handheld_untested: bool) {
    let t = Tokens::get();
    let marker = matches!(app.scan_config.tracking, TrackingMode::Marker | TrackingMode::GlobalMarker);
    let modes = [TurntableMode::Auto, TurntableMode::HandheldFreeform, TurntableMode::TurntableContinuous, TurntableMode::TurntableStep];
    let labels = ["Auto", "Handheld", "Turntable", "Step"];
    let start = usize::from(!marker);
    let motions = &modes[start..];
    ui.add_space(t.space_8);
    let note = match app.scan_config.turntable_mode {
        TurntableMode::Auto => "Starts handheld. When markers turn relative to the table, this capture restarts in Turntable mode.",
        TurntableMode::HandheldFreeform => "Move the scanner around the object.",
        _ => "Follow the rotating object and remove the table and background.",
    };
    let tip = "Auto looks for separate stickers on the rotating object and the stationary table. When detected, it drops the handheld points from this capture. Use Turntable from the start if only the object has stickers. Turntable modes remove the table and background before tracking and follow the object. Put marker stickers on the turntable top, in an irregular pattern. Markers on the table around it may stay: they are recognised as fixed and kept out of the object's pose (shown as blue squares in the camera view). This is a manual turntable, not the scanner's own Bluetooth Auto Turntable mode.";
    let wide = ui.available_width() > 640.0;
    ui.add_enabled_ui(!locked, |ui| {
        ui.horizontal(|ui| {
            ui.allocate_ui_with_layout(vec2(ROW_LABEL_W, t.control_height), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                ui.set_min_width(ROW_LABEL_W);
                ui.label(egui::RichText::new("Motion").font(fonts::semibold(t.font_label)).color(t.form_ink)).on_hover_text(tip);
            });
            ui.add_space(t.space_6);
            let mut i = motions.iter().position(|m| *m == app.scan_config.turntable_mode).unwrap_or(0);
            let seg_w = if wide { 310.0 } else { ui.available_width().min(310.0).max(200.0) };
            ui.allocate_ui_with_layout(vec2(seg_w, t.control_height), egui::Layout::top_down(egui::Align::Min), |ui| {
                ui.set_width(seg_w);
                if kit::segmented(ui, &mut i, &labels[start..], &[], &[]) {
                    app.set_motion(motions[i]);
                }
            });
            if wide {
                ui.add_space(t.space_6);
                ui.add(egui::Label::new(egui::RichText::new(note).size(t.font_small).color(t.form_dim)).wrap()).on_hover_text(tip);
            }
        });
        if !wide {
            ui.add_space(t.space_2);
            ui.add(egui::Label::new(egui::RichText::new(note).size(t.font_small).color(t.form_dim)).wrap()).on_hover_text(tip);
        }
    });
    if scancraft_pipeline::leave_out_still_default(&app.scan_config) {
        ui.add_space(t.space_2);
        ui.add_enabled_ui(!locked, |ui| {
            kit::checkbox(ui, "Leave out what stands still", &mut app.settings.leave_out_still).on_hover_text(
                "For a turntable the scanner cannot see, such as a black one: what stands beside or behind it does not turn with the object and is left out of the scan. The frames keep it: Track Again with this off brings it back.",
            );
        });
    }
    if handheld_untested && app.scan_config.turntable_mode == TurntableMode::HandheldFreeform {
        ui.add_space(t.space_2);
        dim(ui, "Handheld use is not tested with this mode.");
    }
}

/// Collapsible "More settings" bar (M2): Detail (point pitch), Record colour, and Density.
fn more_settings_drawer(app: &mut ScanCraftApp, ui: &mut egui::Ui, locked: bool) {
    let t = Tokens::get();
    let accuracies = [AccuracyPreset::HighDetail, AccuracyPreset::Standard, AccuracyPreset::FastPreview];
    let colour = app.record_colour();
    // What else keeps AI Object off is said in the Capture row above.
    let ai_off = app.live_mask_line().filter(|_| !colour.on);
    let colour_forced_off = !colour.on && colour.fixed.is_some() && app.connection.is_some();
    let warning_active = colour_forced_off || ai_off.is_some();

    let pitch_text = format!("Detail {:.1} mm", app.scan_config.accuracy.point_pitch_mm());
    let colour_text = if colour.on {
        "Colour on".to_string()
    } else if colour_forced_off {
        "Colour off (not sent on this link)".to_string()
    } else {
        "Colour off".to_string()
    };
    let density_text = format!("Density {:.1} M pts", app.settings.point_budget as f32 / 1e6);

    ui.add_space(t.space_8);
    let accent = warning_active.then_some(t.warning);
    panel(ui, accent, |ui| {
        let header_resp = ui.horizontal_wrapped(|ui| {
            let (icon_rect, _) = ui.allocate_exact_size(vec2(12.0, 14.0), Sense::hover());
            kit::disclosure(ui.painter(), icon_rect.center(), app.setup_more_open, t.form_dim);
            ui.label(egui::RichText::new("More settings").font(fonts::semibold(t.font_label)).color(t.form_ink));
            ui.add_space(t.space_8);
            ui.label(egui::RichText::new(&pitch_text).size(t.font_small).color(t.form_dim));
            ui.label(egui::RichText::new("·").size(t.font_small).color(t.form_dim));
            ui.label(egui::RichText::new(&colour_text).size(t.font_small).color(if colour_forced_off { t.warning } else { t.form_dim }));
            ui.label(egui::RichText::new("·").size(t.font_small).color(t.form_dim));
            ui.label(egui::RichText::new(&density_text).size(t.font_small).color(t.form_dim));
            if let Some(why) = &ai_off {
                ui.label(egui::RichText::new("·").size(t.font_small).color(t.form_dim));
                ui.add(egui::Label::new(egui::RichText::new(format!("AI Object is off: {why}")).size(t.font_small).color(t.warning)).wrap());
            }
        }).response;
        let bar_rect = Rect::from_min_max(header_resp.rect.min, pos2(ui.max_rect().right().max(header_resp.rect.right()), header_resp.rect.bottom()));
        let toggle = ui.interact(bar_rect, egui::Id::new("setup_more_toggle"), Sense::click());
        toggle.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::CollapsingHeader, true, app.setup_more_open, "More settings"));
        if toggle.hovered() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        }
        if toggle.clicked() {
            app.setup_more_open = !app.setup_more_open;
        }

        if app.setup_more_open {
            ui.add_space(t.space_8);
            ui.add_enabled_ui(!locked, |ui| {
                let wide = ui.available_width() > 640.0;
                let detail = |app: &mut ScanCraftApp, ui: &mut egui::Ui| {
                    let tip = "Point spacing of host-side fusion. The sensor's own noise is about 0.25 mm, so finer than 0.3 mm would only add noise.";
                    ui.label(egui::RichText::new("Detail (point pitch)").font(fonts::semibold(t.font_small)).color(t.form_ink)).on_hover_text(tip);
                    let mut i = accuracies.iter().position(|a| *a == app.scan_config.accuracy).unwrap_or(1);
                    if kit::segmented(ui, &mut i, &["0.3 mm", "0.5 mm", "1.0 mm"], &[], &[]) {
                        app.scan_config.accuracy = accuracies[i];
                    }
                    dim(
                        ui,
                        match app.scan_config.accuracy {
                            AccuracyPreset::HighDetail => "Finest (more points and memory).",
                            AccuracyPreset::Standard => "Balanced (default).",
                            AccuracyPreset::FastPreview => "Fast preview of the shape.",
                        },
                    );
                };
                let colour_block = |app: &mut ScanCraftApp, ui: &mut egui::Ui| {
                    let mut on = colour.on;
                    ui.add_enabled_ui(colour.fixed.is_none(), |ui| {
                        if kit::checkbox(ui, "Record colour", &mut on).changed() {
                            app.set_record_colour(on);
                        }
                    });
                    match &colour.fixed {
                        Some(why) => {
                            ui.add(egui::Label::new(egui::RichText::new(why).size(t.font_small).color(if colour.on { t.form_dim } else { t.warning })).wrap());
                        }
                        None if scancraft_pipeline::feature_with_pictures(&scancraft_driver::ScanConfig { color_texture: true, ..app.scan_config.clone() }) => {
                            dim(ui, "Records the colour image for surface texture. Its pictures also help to follow the turntable.")
                        }
                        None => dim(ui, "Records the colour image for surface texture."),
                    }
                    if let Some(note) = app.not_continuable() {
                        ui.add(egui::Label::new(egui::RichText::new(note).size(t.font_small).color(t.warning)).wrap());
                    }
                    if let Some(why) = &ai_off {
                        ui.add(egui::Label::new(egui::RichText::new(format!("AI Object will be off for this pass: {why}")).size(t.font_small).color(t.warning)).wrap());
                    }
                };
                let density_block = |app: &mut ScanCraftApp, ui: &mut egui::Ui| {
                    let mut budget_m = app.settings.point_budget as f32 / 1e6;
                    if kit::slider_row(ui, "Density", &mut budget_m, 0.5..=10.0, 1, "M pts").changed() {
                        app.settings.point_budget = (budget_m * 1e6) as usize;
                    }
                    dim(ui, "Points shown live per pass; the pass keeps all.");
                };
                if wide {
                    columns(ui, 3, &[1.05, 1.0, 1.05], |i, ui| match i {
                        0 => detail(app, ui),
                        1 => colour_block(app, ui),
                        _ => density_block(app, ui),
                    });
                } else {
                    detail(app, ui);
                    ui.add_space(t.space_6);
                    colour_block(app, ui);
                    ui.add_space(t.space_6);
                    density_block(app, ui);
                }
            });
        }
    });
}

/// "3.00 ms, gain 1 · depth 200–350 mm" (with "· laser 0.95 ms" while lasers capture), the
/// camera values at a glance, in the Scan card's words.
#[cfg(test)]
pub fn camera_summary(app: &ScanCraftApp) -> String {
    let exposure = match app.connection.as_ref().map(|c| c.capabilities.manual_exposure) {
        Some(false) => "automatic".to_string(),
        _ if matches!(app.camera_control(), scancraft_driver::CameraControl::Preset { .. }) => "preset".to_string(),
        _ => format!("{:.2} ms, gain {}", app.scan_config.depth_exposure_us as f32 / 1000.0, app.scan_config.depth_gain),
    };
    let laser = crate::ui_panels::laser_summary(app).map(|l| format!(" · laser {l}")).unwrap_or_default();
    let (near, far) = app.shown_window();
    format!("{exposure}{laser} · depth {near:.0}–{far:.0} mm")
}

/// The Scan Setup dialog. Choices apply as they are clicked; Close keeps them.
pub fn scan_setup_modal(app: &mut ScanCraftApp, ctx: &egui::Context) {
    if !app.setup_open {
        return;
    }
    let t = Tokens::get();
    let window = ctx.content_rect();
    let width = (window.width() - 80.0).clamp(520.0, 1040.0);
    let locked = app.capture != Capture::Idle;
    let blocked = app.start_blocked();
    let mut start = false;
    let mut close = false;
    let mut reset_defaults = false;
    // Anchor at CENTER_TOP with a top offset derived solely from window height (H3):
    // when the footer-attached Adjusted strip or collapsible sections appear, the dialog grows
    // downward only and never re-centres or shifts tiles under the user's pointer.
    let top_offset = ((window.height() - 760.0) * 0.5).clamp(20.0, 64.0);
    let modal_id = egui::Id::new("scan_setup_modal");
    let area = egui::Modal::default_area(modal_id).anchor(egui::Align2::CENTER_TOP, vec2(0.0, top_offset));
    let modal = egui::Modal::new(modal_id).area(area).frame(egui::Frame::NONE.fill(t.dialog_footer).corner_radius(t.radius_xl)).show(ctx, |ui| {
        ui.set_width(width);
        let notice_reserve = if app.setup_notice.is_some() { 38.0 } else { 0.0 };
        let footer_reserve = if width >= 760.0 { t.form_footer_height + 12.0 } else { t.form_footer_height + 42.0 } + notice_reserve;
        let body_max = (window.height() - top_offset - 20.0 - t.form_header_height - footer_reserve).max(160.0);
        egui::Frame::NONE.fill(t.dialog_bg).corner_radius(egui::CornerRadius { nw: t.radius_xl, ne: t.radius_xl, sw: 0, se: 0 }).show(ui, |ui| {
            if setup_header(app, ui) {
                close = true;
            }
            let mut area = egui::ScrollArea::vertical().id_salt("scan_setup_scroll").max_height(body_max).auto_shrink([false, true]);
            if let Some(y) = app.setup_scroll.take() {
                area = area.vertical_scroll_offset(y);
            }
            area.show(ui, |ui| {
                egui::Frame::NONE.inner_margin(egui::Margin { left: 12, right: 12, top: 6, bottom: 10 }).show(ui, |ui| kit::scope(ui, |ui| setup_body(app, ui, locked)));
            });
            // Footer-attached Adjusted notice (H3): never shifts tiles above under the cursor.
            setup_notice_strip(app, ui);
        });
        let primary_tip = blocked.clone();
        match setup_footer(app, ui, blocked.is_none(), primary_tip.as_deref(), locked) {
            FooterAction::Start => start = true,
            FooterAction::Close => close = true,
            FooterAction::ResetDefaults => reset_defaults = true,
            FooterAction::None => {}
        }
    });
    if modal.should_close() {
        close = true;
    }
    if reset_defaults {
        if let Some(r) = app.modes().and_then(|m| m.info.recommended.clone()) {
            app.choose_mode(Field::Light, Choice { light: r.light, tracking: r.tracking, object: r.object });
            app.setup_adjusted_fields = [false; 3];
            app.setup_notice = None;
        }
    }
    if start {
        // Not `close_setup`: the capture needs no live preview to choose the object in.
        app.setup_open = false;
        app.setup_closed(true);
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
    t.secondary_hline(painter, rect.x_range(), rect.bottom(), t.dialog_rule);
    closed
}

fn notice_row(ui: &mut egui::Ui, tag: &str, text: &str, color: Color32, action: Option<(&str, &mut bool)>) {
    let t = Tokens::get();
    panel(ui, Some(color), |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(tag).font(fonts::semibold(t.font_small)).color(color));
            ui.add(egui::Label::new(egui::RichText::new(text).size(t.font_small).color(t.form_ink)).wrap());
            if let Some((label, flag)) = action {
                if kit::button(ui, label, Button::Normal, true).clicked() {
                    *flag = true;
                }
            }
        });
    });
    ui.add_space(t.space_4);
}

/// Footer-attached Adjusted notice strip (H3): stays below the scroll body so tiles never shift.
fn setup_notice_strip(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let Some(n) = app.setup_notice.clone() else { return };
    let t = Tokens::get();
    let mut reset = false;
    let frame_resp = egui::Frame::NONE
        .fill(t.form_primary.gamma_multiply(0.10))
        .inner_margin(egui::Margin::symmetric(12, 6))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal_wrapped(|ui| {
                ui.label(egui::RichText::new("Adjusted").font(fonts::semibold(t.font_small)).color(t.form_primary));
                ui.add(egui::Label::new(egui::RichText::new(&n.text).size(t.font_small).color(t.form_ink)).wrap());
                if n.reset && kit::button(ui, "Reset", Button::Normal, true).clicked() {
                    reset = true;
                }
            });
        });
    t.secondary_hline(ui.painter(), frame_resp.response.rect.x_range(), frame_resp.response.rect.top(), t.form_primary.gamma_multiply(0.35));
    if reset {
        app.reset_to_preset();
        app.setup_notice = None;
    }
}

fn setup_body(app: &mut ScanCraftApp, ui: &mut egui::Ui, locked: bool) {
    let t = Tokens::get();
    let choice = app.mode_choice();
    let connected = app.connection.is_some();
    let modes: Option<ModeSupport> = app.modes().cloned();
    let m = modes.as_ref();
    let opts = scan_modes::options_scan_first(m, choice);
    let mut next = choice;
    let mut changed: Option<Field> = None;

    if !connected {
        let mut go = false;
        notice_row(ui, "No scanner", "Connect a scanner to see what it offers. The options below are shown unjudged until a scanner connects.", t.warning, Some(("Go to Connect", &mut go)));
        if go {
            app.close_setup();
            app.stage = crate::model::Stage::Connect;
        }
    }
    if locked {
        notice_row(ui, "Capturing", "The setup is locked while a capture runs. Stop the capture to change it.", t.warning, None);
    }

    // 1. Scan mode (primary decision, balanced 3-column grid).
    primary_heading(ui, "Scan mode", app.setup_adjusted_fields[0]);
    if connected && opts.lights.is_empty() {
        dim(ui, "This scanner reports no scan modes.");
    }
    let available_lights: Vec<OptionState<LightSource>> = opts.lights.iter().filter(|o| o.enabled()).cloned().collect();
    let unavailable_lights: Vec<&OptionState<LightSource>> = opts.lights.iter().filter(|o| !o.enabled()).collect();
    let specs = light_tiles(m, &available_lights, choice.light, locked);
    let enabled: Vec<bool> = vec![true; available_lights.len()];
    let cols = scan_tile_columns(ui.available_width(), specs.len());
    for (o, c) in available_lights.iter().zip(tile_grid_cols(ui, &specs, &enabled, cols)) {
        if c.picked {
            next.light = o.value;
            changed = Some(Field::Light);
        }
    }
    if let Some(text) = m.and_then(|m| m.info.light(choice.light)) {
        ui.add_space(t.space_4);
        mode_details_bar(ui, choice.light.label(), text, &mut app.setup_details_open);
    }
    unavailable_modes_strip(ui, &unavailable_lights);

    // 2. Tracking (quieter secondary row, fixed slots, dimmed cards reconcile on click).
    let rec_track = m.and_then(|m| m.info.recommended.as_ref()).map(|r| r.tracking.label()).unwrap_or("Feature");
    secondary_heading(ui, "Tracking", &format!("Adjust if needed — {rec_track} fits most objects"), app.setup_adjusted_fields[1]);
    let specs = tracking_tiles(m, &opts.tracking, choice.tracking, locked);
    let enabled: Vec<bool> = opts.tracking.iter().map(|o| o.enabled()).collect();
    for (o, c) in opts.tracking.iter().zip(tile_grid(ui, &specs, &enabled)) {
        if c.picked || (c.fix && o.fix.is_some()) {
            next.tracking = o.value;
            changed = Some(Field::Tracking);
        }
    }
    if choice.tracking == TrackingMode::GlobalMarker {
        ui.add_space(t.space_6);
        global_marker_panel(app, ui, locked);
    }

    // 3. What you scan (quieter fixed-slot chip row; dimmed chips reconcile on click).
    let rec_obj = m.and_then(|m| m.info.recommended.as_ref()).map(|r| scan_modes::object_name(m, r.object)).unwrap_or_else(|| "Everyday object".to_string());
    secondary_heading(ui, "What you scan", &format!("{rec_obj} fits most scans"), app.setup_adjusted_fields[2]);
    if let Some(obj) = object_chips(ui, m, &opts.objects, choice.object, locked) {
        next.object = obj;
        changed = Some(Field::Object);
    }

    // 4. Motion (inline row, M2) + single quiet handheld-untested caption (M1, below selection rows for H3).
    let selected_untested = is_handheld_untested(m.and_then(|m| m.info.light(choice.light)))
        || is_handheld_untested(m.and_then(|m| m.info.tracking(choice.tracking)));
    motion_row(app, ui, locked, selected_untested);
    crate::ui_ai_choose::setup_row(app, ui, locked, ROW_LABEL_W);

    // 5. More settings (collapsed drawer with labelled summary: Detail, Record colour, Density).
    more_settings_drawer(app, ui, locked);

    if let Some(field) = changed {
        if next != choice {
            app.choose_mode(field, next);
        }
    }
}

enum FooterAction {
    None,
    Start,
    Close,
    ResetDefaults,
}

/// The footer: single-row on wide dialogs (`>= 760` pt: Reset to Defaults · SETUP summary · Close /
/// Start Capture), and stacked on narrow dialogs (`< 760` pt: full-width summary on top, button
/// row below) so buttons and summary never overlap even at the 520 pt minimum width (H1, M6).
fn setup_footer(app: &ScanCraftApp, ui: &mut egui::Ui, can_start: bool, why_not: Option<&str>, locked: bool) -> FooterAction {
    let t = Tokens::get();
    let width = ui.available_width();
    let stacked = width < 760.0;
    let actions = kit::Actions {
        primary: Some(("Start Capture", can_start)),
        primary_tip: Some(why_not.unwrap_or("Close this window and start a new pass with this setup (Space)")),
        cancel: Some("Close"),
        ..Default::default()
    };
    let buttons_w = 240.0;
    let rec = app.modes().and_then(|m| m.info.recommended.as_ref());
    let reset_w = if rec.is_some() { kit::button_width(ui, "Reset to Defaults") + t.space_8 } else { 0.0 };
    let text_w = if stacked {
        (width - 2.0 * t.space_12).max(120.0)
    } else {
        (width - buttons_w - reset_w - 3.0 * t.space_12).max(120.0)
    };
    let m = app.modes();
    let summary = app.setup_summary();
    let plan = app.global_marker_plan();
    let status = why_not.map(|s| s.to_string()).or_else(|| plan.clone());
    let mut job = egui::text::LayoutJob::default();
    job.wrap.max_width = text_w;
    job.append("SETUP  ", 0.0, egui::TextFormat::simple(fonts::semibold(t.font_small), t.form_dim));
    job.append(&summary, 0.0, egui::TextFormat::simple(fonts::semibold(t.font_body), t.form_ink));
    let galley = ui.painter().layout_job(job);
    let status_g = status.as_ref().map(|s| ui.painter().layout(s.clone(), egui::FontId::proportional(t.font_small), if why_not.is_some() { t.warning } else { t.form_primary }, text_w));
    let text_h = galley.size().y + status_g.as_ref().map_or(0.0, |g| g.size().y + t.space_2);
    let h = if stacked {
        t.space_8 + text_h + t.space_4 + t.form_footer_height
    } else {
        (t.space_8 * 2.0 + text_h).max(t.form_footer_height)
    };
    let (rect, summary_resp) = ui.allocate_exact_size(vec2(width, h), Sense::hover());
    if app.connection.is_some() {
        let buttons = match app.step_target() {
            Some(target) => format!("Scanner + / − change: {}", target.label()),
            None => "Scanner + / −: none in this mode".to_string(),
        };
        summary_resp.on_hover_text(buttons);
    }
    ui.painter().rect_filled(rect, egui::CornerRadius { nw: 0, ne: 0, sw: t.radius_xl, se: t.radius_xl }, t.dialog_footer);
    t.secondary_hline(ui.painter(), rect.x_range(), rect.top(), t.dialog_rule);

    let mut out = FooterAction::None;
    let btn_row_center_y = if stacked {
        rect.bottom() - t.form_footer_height / 2.0
    } else {
        rect.center().y
    };
    let mut text_x = rect.left() + t.space_12;
    if let Some(r) = rec {
        let at_default = app.mode_choice() == Choice { light: r.light, tracking: r.tracking, object: r.object };
        let btn_rect = Rect::from_min_size(pos2(rect.left() + t.space_12, btn_row_center_y - t.form_button_height / 2.0), vec2(reset_w - t.space_8, t.form_button_height));
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(btn_rect));
        let btn = kit::button(&mut child, "Reset to Defaults", Button::Ghost, !at_default && !locked);
        let btn = if locked {
            grey_because(btn, "Stop the capture first")
        } else if at_default {
            grey_because(btn, "Already the defaults")
        } else {
            btn.on_hover_text(format!("Back to {} · {} tracking · {}", r.light.label(), r.tracking.label(), scan_modes::object_name(m, r.object)))
        };
        if btn.clicked() {
            out = FooterAction::ResetDefaults;
        }
        if !stacked {
            text_x += reset_w;
        }
    }

    // Beside the buttons the text is centred on their line; stacked, it stands above them.
    let mut y = if stacked { rect.top() + t.space_8 } else { rect.center().y - text_h / 2.0 };
    let gh = galley.size().y;
    ui.painter().galley(pos2(text_x, y), galley, t.form_ink);
    y += gh + t.space_2;
    if let Some(g) = status_g {
        ui.painter().galley(pos2(text_x, y), g, t.form_primary);
    }
    let button_rect = Rect::from_min_size(pos2(rect.right() - buttons_w - t.space_12, btn_row_center_y - t.form_button_height / 2.0), vec2(buttons_w, t.form_button_height));
    let mut child = ui.new_child(egui::UiBuilder::new().max_rect(button_rect));
    match kit::action_row(&mut child, &actions).choice {
        Some(kit::Choice::Primary) => out = FooterAction::Start,
        Some(kit::Choice::Cancel) => out = FooterAction::Close,
        _ => {}
    }
    out
}

// ------------------------------------------------------------------------------- the Scan card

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
    // SR-1 (2026-12-24 review): after a Track Again Replace, p.frames is the new run's but the
    // lost count came from the live capture record. old_counts takes tracked_again into account,
    // so both numbers are the same run's.
    let lost = p.meta.capture.as_ref().and_then(|c| c.lock().ok()).map(|l| {
        let c = crate::track_again::old_counts(&p.meta, &l, points);
        (c.lost as u64, (c.used + c.lost) as u64)
    });
    let placement = match p.meta.alignment.label() {
        label if label.starts_with("Reference") => "Reference".to_string(),
        label => label.to_string(),
    };
    let own = app.setup_differs_from_pass(id);
    let refusal = app.continue_refusal(id);
    let mixed = app.mixed_settings(id);
    let left_out = app.left_out_of_pass(id);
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
        if let Some(left_out) = &left_out {
            ui.add(egui::Label::new(egui::RichText::new(format!("AI Object: {left_out}")).size(t.font_small).color(if points == 0 { t.warning } else { t.form_dim })).wrap());
        }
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
            Some(why) => grey_because(r, why),
            None => r.on_hover_text(crate::ui_panels::CONTINUE_HELP),
        };
        if r.clicked() {
            app.continue_last();
        }
        let start_why = app.start_blocked_for_new_pass(id);
        let r = kit::wide_button(ui, "New Pass, Same Settings", Button::Primary, start_why.is_none());
        let r = match &start_why {
            Some(why) => grey_because(r, why),
            None => r.on_hover_text("Start a new pass with this pass's settings"),
        };
        if r.clicked() {
            app.new_pass_same_settings();
        }
        let r = kit::wide_button(ui, "New Pass, Other Settings…", Button::Normal, true).on_hover_text("Open Scan Setup, starting from this pass's settings");
        if r.clicked() {
            app.new_pass_other_settings();
        }
        dim(ui, &format!("Continue uses {name}'s own settings with the setup's exposure and depth window. Continue only if the object has not moved."));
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
            let why = app.start_blocked();
            let r = kit::wide_button(ui, "Scan the Object", Button::Primary, why.is_none());
            if why.iter().fold(r, |r, why| grey_because(r, why)).clicked() {
                app.start_scan();
            }
        }
        let r = kit::wide_button(ui, "Capture Again", Button::Normal, app.connection.is_some());
        let r = if app.connection.is_some() { r } else { grey_because(r, "Connect a scanner first") };
        if r.clicked() {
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
        let o = scan_modes::options_scan_first(Some(m), c);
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
        // The body's width: the dialog is window - 80 (at most 1040), less the card margins.
        // 1100 x 680 -> 1020 - 24, 1440 x 900 -> 1040 - 24, the narrowest dialog 520 - 24.
        let widths = [496.0_f32, 700.0, 996.0, 1016.0];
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
                                for g in [Some(&l.title), l.body.as_ref(), l.needs.as_ref(), l.reason.as_ref()].into_iter().flatten() {
                                    assert!(g.size().x <= inner + 0.5, "{} is {} wide in {inner}: {:?}", s.title, g.size().x, g.text());
                                }
                                let texts: f32 = [Some(&l.title), l.body.as_ref(), l.needs.as_ref(), l.reason.as_ref()].into_iter().flatten().map(|g| g.size().y).sum();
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
        assert!(worst_h < 240.0, "a tile is {worst_h} tall: tiles should stay compact");
    }

    #[test]
    fn scan_mode_grid_is_capped_at_three_columns() {
        assert_eq!(scan_tile_columns(996.0, 5), 3, "5 modes lay out 3 + 2, not 5 narrow columns");
        assert_eq!(scan_tile_columns(996.0, 4), 2, "4 USB modes lay out 2 + 2");
        assert_eq!(scan_tile_columns(996.0, 2), 2);
        assert_eq!(scan_tile_columns(496.0, 5), 1);
    }

    #[test]
    fn a_tile_grid_is_drawn_in_the_room_it_has() {
        let m = pop4_modes();
        let ctx = ctx();
        let c = Choice { light: LightSource::CrossLines, tracking: TrackingMode::Marker, object: ObjectType::Reflective };
        for width in [496.0_f32, 1016.0] {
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
    fn the_tile_texts_use_the_users_words_and_hide_internal_sources_and_handheld_badge_noise() {
        // No wire/firmware jargon or internal doc paths on a tile or tooltip; Handheld untested is
        // consolidated into one caption rather than shown as an amber badge on every tile;
        // Simulator only and Unverified stay visible.
        let m = pop4_modes();
        let banned = ["fmt", "dsp", "firmware", "cgi", "register", "0x", "frame time", "source:", "docs/"];
        for c in choices(&m) {
            for specs in all_specs(&m, c, false) {
                for s in specs {
                    assert!(s.badge.as_ref().is_none_or(|(t, _)| !t.eq_ignore_ascii_case("Handheld untested")), "Handheld untested badge on {:?}", s.id);
                    for text in [&s.title, &s.body, &s.needs, &s.tip, &s.right].into_iter().chain(s.reason.iter()).chain(s.fix.iter()).chain(s.badge.as_ref().map(|(t, _)| t)) {
                        let low = text.to_lowercase();
                        for w in banned {
                            assert!(!low.contains(w), "{:?} contains {w:?}: {text}", s.id);
                        }
                    }
                }
            }
        }
        let o = scan_modes::options_scan_first(Some(&m), Choice { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, object: ObjectType::General });
        let gm = tracking_tiles(Some(&m), &o.tracking, TrackingMode::Feature, false).into_iter().find(|t| t.id == "tracking:GlobalMarker").unwrap();
        assert_eq!(gm.badge.as_ref().map(|(t, _)| t.as_str()), Some("Simulator only"));
        let face = object_tiles(Some(&m), &o.objects, ObjectType::General, false).into_iter().find(|t| t.id == "object:Face").unwrap();
        assert_eq!(face.badge.as_ref().map(|(t, _)| t.as_str()), Some("Unverified"));
    }

    fn connected_pop4_app() -> ScanCraftApp {
        let rt = Arc::new(tokio::runtime::Runtime::new().unwrap());
        let mut app = ScanCraftApp::new(rt, crate::app::StartConnection::Mock, Some(pop4_modes()));
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while app.connection.is_none() && std::time::Instant::now() < deadline {
            app.poll_device_events();
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert!(app.connection.is_some(), "mock POP 4 scanner did not connect");
        app
    }

    #[test]
    fn modal_top_does_not_shift_when_adjusted_strip_appears() {
        let mut app = connected_pop4_app();
        app.open_setup();
        let ctx = ctx();
        let screen = Rect::from_min_size(pos2(0.0, 0.0), vec2(1440.0, 900.0));
        let render = |app: &mut ScanCraftApp| -> Rect {
            for _ in 0..2 {
                crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
                    scan_setup_modal(app, ui.ctx());
                });
            }
            ctx.memory(|m| m.area_rect(egui::Id::new("scan_setup_modal"))).expect("modal area rect")
        };
        let before = render(&mut app);
        assert!(app.setup_notice.is_none());
        // Switching to Cross Lines triggers reconciliation (Feature -> Marker, review F2
        // 2026-12-27), setup_notice, Adjusted heading tag, and handheld-untested caption.
        app.choose_mode(Field::Light, Choice { light: LightSource::CrossLines, tracking: TrackingMode::Feature, object: ObjectType::General });
        assert!(app.setup_notice.is_some());
        let after = render(&mut app);
        assert!(
            (before.top() - after.top()).abs() < 0.5,
            "modal top shifted when Adjusted strip appeared: before={} after={}",
            before.top(),
            after.top()
        );
        app.disconnect();
    }

    /// Seen on Windows (2026-12-25): Close and Start Capture stood 10 pt above Reset to Defaults.
    #[test]
    fn the_wide_footer_has_its_buttons_and_summary_on_one_line() {
        fn texts(shape: &egui::Shape, out: &mut Vec<(String, Rect)>) {
            match shape {
                egui::Shape::Text(t) => out.push((t.galley.text().to_string(), t.galley.rect.translate(t.pos.to_vec2()))),
                egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
                _ => {}
            }
        }
        let mut app = connected_pop4_app();
        app.open_setup();
        let ctx = ctx();
        let screen = Rect::from_min_size(pos2(0.0, 0.0), vec2(1440.0, 900.0));
        let mut found = Vec::new();
        for _ in 0..3 {
            found.clear();
            let out = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
                scan_setup_modal(&mut app, ui.ctx());
            });
            out.shapes.iter().for_each(|c| texts(&c.shape, &mut found));
        }
        let middle = |label: &str| found.iter().rev().find(|(t, _)| t.starts_with(label)).unwrap_or_else(|| panic!("{label} is not drawn")).1.center().y;
        let start = middle("Start Capture");
        for label in ["Close", "Reset to Defaults", "SETUP"] {
            assert!((middle(label) - start).abs() <= 1.5, "{label} at {}, Start Capture at {start}", middle(label));
        }
        app.disconnect();
    }

    #[test]
    fn narrow_dialog_renders_motion_and_stacked_footer_inside_viewport() {
        let mut app = connected_pop4_app();
        app.open_setup();
        app.choose_mode(Field::Light, Choice { light: LightSource::CrossLines, tracking: TrackingMode::Feature, object: ObjectType::General });
        let ctx = ctx();
        let screen = Rect::from_min_size(pos2(0.0, 0.0), vec2(600.0, 680.0));
        for _ in 0..2 {
            crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
                scan_setup_modal(&mut app, ui.ctx());
            });
        }
        let rect = ctx.memory(|m| m.area_rect(egui::Id::new("scan_setup_modal"))).expect("modal area rect");
        assert!(rect.width() <= 600.0 + 1.0, "narrow modal wider than viewport: {rect:?}");
        assert!(rect.bottom() <= 680.0 + 1.0, "narrow modal taller than viewport: {rect:?}");
        app.disconnect();
    }

    /// Seen on Windows (2026-12-27): "Without colour, Continue Pass will not work for this pass: the s…".
    /// The three columns of More settings cut their notes instead of wrapping them.
    #[test]
    fn no_note_in_the_setup_is_cut_off() {
        fn cut(shape: &egui::Shape, out: &mut Vec<(String, bool)>) {
            match shape {
                egui::Shape::Text(t) => out.push((t.galley.text().to_string(), t.galley.elided)),
                egui::Shape::Vec(v) => v.iter().for_each(|s| cut(s, out)),
                _ => {}
            }
        }
        let mut app = connected_pop4_app();
        app.open_setup();
        app.setup_more_open = true;
        let ctx = ctx();
        for light in [LightSource::CrossLines, LightSource::HybridHd, LightSource::SingleLine] {
            app.choose_mode(Field::Light, Choice { light, tracking: TrackingMode::Feature, object: ObjectType::General });
            app.choose_mode(Field::Tracking, Choice { light, tracking: if light == LightSource::SingleLine { TrackingMode::Marker } else { TrackingMode::Feature }, object: ObjectType::General });
            app.set_record_colour(false);
            for width in [1440.0, 1100.0, 600.0] {
                let screen = Rect::from_min_size(pos2(0.0, 0.0), vec2(width, 900.0));
                let mut found = Vec::new();
                // Lines scrolled out of sight are not drawn: look at all of it, part by part.
                for scroll in [0.0, 300.0, 600.0, 900.0, 1200.0, 3000.0] {
                    app.setup_scroll = Some(scroll);
                    for settled in [false, false, true] {
                        let out = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| scan_setup_modal(&mut app, ui.ctx()));
                        if settled {
                            out.shapes.iter().for_each(|c| cut(&c.shape, &mut found));
                        }
                    }
                }
                assert_eq!(found.iter().any(|(t, _)| t.starts_with("Without colour, Continue Pass")), light == LightSource::CrossLines, "{light:?} at {width}: {found:?}");
                // The mode's summary is one line on purpose: a click opens all of it (`mode_details_bar`).
                let summary = format!("{} · ", light.label());
                let short: Vec<_> = found.iter().filter(|(t, elided)| *elided && !t.starts_with(&summary)).collect();
                assert!(short.is_empty(), "{light:?} at {width}: {short:?}");
            }
        }
        app.disconnect();
    }
}
