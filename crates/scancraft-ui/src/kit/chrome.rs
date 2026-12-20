//! Card frames, headers, disclosure arrows and icon buttons.
//!
//! Ported from SolidCraft `crates/ui-egui/src/ui_kit/container.rs` (`Container::frame` for the
//! floating Panel/Feature/Navigation/ViewportStatus surfaces), `ui_kit/panel.rs`
//! (`panel_header_hover`, `header_actions`), `ui_kit/disclosure.rs`, `ui_kit/actions.rs`
//! (`icon_button_presentation`) and `browser.rs` (`browser_header`, `CARD_INSET`, `HEADER_H`).

use crate::fonts;
use crate::icons;
use crate::theme::Tokens;
use egui::{Align2, Color32, FontId, Frame, Painter, Pos2, Rect, Response, Sense, Ui, pos2, vec2};

/// The gap from the viewport edge to the floating cards and between the cards (`SHELL_GAP`).
pub const SHELL_GAP: f32 = 7.0;
/// The floating browser card's inner margin (`browser::CARD_INSET`).
pub const CARD_INSET: f32 = 4.0;
/// The browser card's header row (`browser::HEADER_H`).
pub const HEADER_H: f32 = 26.0;
/// Application bar height (`toolbar::APP_BAR_HEIGHT`).
pub const APP_BAR_HEIGHT: f32 = 34.0;
/// Status bar height (`status_bar::HEIGHT`).
pub const STATUS_BAR_HEIGHT: f32 = 24.0;

/// Which floating surface a frame is for (`ui_kit::Surface`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Surface {
    /// Browser, ribbon and workspace cards.
    Panel,
    /// Feature dialogs (the right-hand properties card).
    Feature,
    /// The viewport navigation bar.
    Navigation,
    /// The pill over the viewport saying what is running.
    ViewportStatus,
    /// Tooltips and toasts.
    Toast,
}

/// Tokenised outer chrome of a floating surface (`Container::frame`).
pub fn frame(surface: Surface) -> Frame {
    let t = Tokens::get();
    let flat = Frame::NONE.fill(t.panel);
    match surface {
        Surface::Feature => flat.fill(t.dialog_body).stroke(t.primary_border(t.dialog_border)).corner_radius(t.radius_xl).shadow(t.shell_shadow()),
        Surface::Panel => flat.stroke(t.primary_border(t.border)).corner_radius(t.radius_lg).shadow(t.shell_shadow()),
        Surface::Navigation => flat.fill(t.dialog_body.gamma_multiply(0.97)).stroke(t.primary_border(t.dialog_border)).corner_radius(10),
        Surface::ViewportStatus => flat.fill(t.overlay).stroke(t.primary_border(t.border)).corner_radius((t.control_height / 2.0 + t.space_4) as u8),
        Surface::Toast => flat.stroke(t.primary_border(t.border)).corner_radius(t.radius_md).shadow(t.shell_shadow()),
    }
}

/// Paint a surface's frame into an already-placed rect.
pub fn paint_frame(painter: &Painter, surface: Surface, rect: Rect) {
    painter.add(frame(surface).paint(rect));
}

/// The soft accent behind a hovered card header (`panel_header_hover`).
pub fn panel_header_hover(painter: &Painter, rect: Rect) {
    let t = Tokens::get();
    painter.rect_filled(rect, t.radius_lg.saturating_sub(t.space_4 as u8), t.accent_soft);
}

/// Content visible: down. Content hidden: right (`ui_kit::disclosure`).
pub fn disclosure(painter: &Painter, center: Pos2, open: bool, ink: Color32) {
    let size = Tokens::get().form_section_icon_size;
    let rect = Rect::from_center_size(center, vec2(size, size));
    icons::paint_ink(painter, rect, if open { "chevron" } else { "chevron_right" }, ink);
}

/// Dropdown chevron (always down).
pub fn dropdown_indicator(painter: &Painter, rect: Rect, ink: Color32) {
    icons::paint_ink(painter, rect, "chevron", ink);
}

/// A small inline close (×) button painting the "close" icon — the "✕" glyph is not in the font.
pub fn close_button(ui: &mut Ui, tip: &str) -> Response {
    let t = Tokens::get();
    let (rect, _) = ui.allocate_exact_size(vec2(t.form_close_size, t.form_close_size), Sense::hover());
    icon_button_at(ui, rect, "close", tip, true)
}

/// A square icon button: hover fill, ink icon, tooltip (`icon_button_presentation`).
pub fn icon_button_at(ui: &mut Ui, rect: Rect, icon: &str, label: &str, enabled: bool) -> Response {
    let t = Tokens::get();
    let response = ui.interact(rect, ui.make_persistent_id(("icon_button", icon, label)), if enabled { Sense::click() } else { Sense::hover() });
    if enabled && response.hovered() {
        ui.painter().rect_filled(rect, t.control_radius, t.hover);
    }
    let ink = if !enabled {
        t.form_dim.gamma_multiply(0.45)
    } else if response.hovered() || response.has_focus() {
        t.form_ink
    } else {
        t.form_dim
    };
    icons::paint_ink(ui.painter(), rect.shrink(t.form_icon_inset), icon, ink);
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, enabled, label));
    if enabled {
        response.on_hover_cursor(egui::CursorIcon::PointingHand).on_hover_text(label)
    } else {
        response.on_hover_text(label)
    }
}

/// The browser card's title row: semibold title at the left, a dim count at the right.
pub fn browser_header(ui: &mut Ui, title: &str, count: &str) -> Response {
    let t = Tokens::get();
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), HEADER_H), Sense::hover());
    let response = ui.interact(rect, ui.id().with(("browser_header", title)), Sense::click());
    if response.hovered() {
        panel_header_hover(ui.painter(), rect);
    }
    let galley = ui.painter().layout_no_wrap(title.to_string(), fonts::semibold(t.font_heading), t.text);
    ui.painter().galley(pos2(rect.left() + t.space_6, rect.center().y - galley.size().y / 2.0), galley, t.text);
    let right = rect.right() - t.space_6;
    let galley = ui.painter().layout_no_wrap(count.to_string(), FontId::proportional(t.font_body), t.text_dim);
    ui.painter().galley(pos2(right - galley.size().x, rect.center().y - galley.size().y / 2.0), galley, t.text_dim);
    response
}

/// A feature card's title band: 12 pt inset, 19 pt icon, semibold title, close target and a
/// rule below (`header_actions`). Returns whether close was clicked.
pub fn dialog_header(ui: &mut Ui, icon: &str, title: &str, closeable: bool) -> bool {
    let t = Tokens::get();
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), t.form_header_height), Sense::hover());
    let icon_rect = Rect::from_center_size(pos2(rect.left() + t.space_12 + t.form_icon_size / 2.0, rect.center().y), vec2(t.form_icon_size, t.form_icon_size));
    if icon.is_empty() {
        ui.painter().circle_filled(icon_rect.center(), t.space_3, t.selected_ink);
    } else {
        icons::paint_icon(ui.painter(), icon_rect, icon, 1.0);
    }
    let close_rect =
        Rect::from_center_size(pos2((rect.right() - t.space_8 - t.form_close_size / 2.0).max(rect.left()), rect.center().y), vec2(t.form_close_size, t.form_close_size));
    let mut closed = false;
    let right = if closeable {
        closed = icon_button_at(ui, close_rect, "close", "Close", true).clicked();
        close_rect.left()
    } else {
        rect.right() - t.space_8
    };
    let left = (icon_rect.right() + t.space_8).min(right);
    let title_rect = Rect::from_min_max(pos2(left, rect.top()), pos2(right.max(left), rect.bottom()));
    paint_text(ui.painter(), title_rect, title, fonts::semibold(if icon.is_empty() { t.font_label } else { t.font_heading }), t.form_ink);
    t.secondary_hline(ui.painter(), rect.x_range(), rect.bottom(), t.dialog_rule);
    closed
}

/// One line of text, vertically centred and cut with an ellipsis to its rect (`text::paint_text`).
pub fn paint_text(painter: &Painter, rect: Rect, text: &str, font: FontId, color: Color32) {
    paint_text_at(painter, rect, text, font, color, false);
}

/// [`paint_text`] centred horizontally in `rect` (button labels).
pub fn paint_text_centered(painter: &Painter, rect: Rect, text: &str, font: FontId, color: Color32) {
    paint_text_at(painter, rect, text, font, color, true);
}

fn paint_text_at(painter: &Painter, rect: Rect, text: &str, font: FontId, color: Color32, centred: bool) {
    let mut job = egui::text::LayoutJob::simple(text.to_string(), font, color, rect.width().max(0.0));
    job.wrap.max_rows = 1;
    job.wrap.break_anywhere = true;
    job.wrap.overflow_character = Some('\u{2026}');
    let galley = painter.layout_job(job);
    let x = if centred { rect.center().x - galley.size().x / 2.0 } else { rect.left() };
    painter.with_clip_rect(painter.clip_rect().intersect(rect.expand(1.0))).galley(pos2(x, rect.center().y - galley.size().y / 2.0), galley, color);
}

/// Centred text pixel-snapped at `at` (`toolbar::ribbon_galley`).
pub fn centred_text(painter: &Painter, at: Pos2, text: &str, font: FontId, color: Color32) -> Rect {
    let galley = painter.layout_no_wrap(text.to_string(), font, color);
    let origin = at - galley.size() / 2.0;
    let ppp = painter.ctx().pixels_per_point().max(0.5);
    let origin = pos2((origin.x * ppp).round() / ppp, (origin.y * ppp).round() / ppp);
    let rect = Rect::from_min_size(origin, galley.size());
    painter.galley(origin, galley, color);
    rect
}

/// The application mark, the "laser-scanned cube" of the app icon, drawn in code (SolidCraft
/// draws its own mark the same way in `icons::glyphs::brand_mark`): a solid lower half in faceted
/// blues, a cyan wireframe upper half and the scan line across. Geometry and colours follow the
/// small-size master `packaging/icons/svg/scancraft-small.svg` (512 units, cube 356 units tall);
/// `size` is the cube's height in points, the scan line reaches about 0.13 `size` beyond each side.
pub fn brand_mark(painter: &Painter, center: Pos2, size: f32) {
    let s = size / 356.0;
    let p = |x: f32, y: f32| pos2(center.x + (x - 256.0) * s, center.y + (y - 256.0) * s);
    // Strokes never thinner than about one physical pixel, so the mark survives small sizes.
    let px = 1.0 / painter.ctx().pixels_per_point().max(0.5);
    let w = |units: f32| (units * s).max(px);
    let none = egui::Stroke::NONE;
    let faces: [([(f32, f32); 3], Color32); 4] = [
        ([(101.8, 256.0), (256.0, 256.0), (256.0, 434.0)], Color32::from_rgb(0x4A, 0x8A, 0xE0)),
        ([(101.8, 256.0), (101.8, 345.0), (256.0, 434.0)], Color32::from_rgb(0x2E, 0x62, 0xB2)),
        ([(256.0, 256.0), (410.2, 256.0), (256.0, 434.0)], Color32::from_rgb(0x3C, 0x7E, 0xDA)),
        ([(410.2, 256.0), (410.2, 345.0), (256.0, 434.0)], Color32::from_rgb(0x26, 0x54, 0xA2)),
    ];
    for (pts, fill) in faces {
        painter.add(egui::Shape::convex_polygon(pts.iter().map(|&(x, y)| p(x, y)).collect(), fill, none));
    }
    painter.line_segment([p(256.0, 256.0), p(256.0, 434.0)], egui::Stroke::new(w(8.0), Color32::from_rgb(0x60, 0x9E, 0xEC)));
    let wire = egui::Stroke::new(w(13.3), Color32::from_rgb(0x5E, 0xE0, 0xF6));
    let outline = [(101.8, 256.0), (101.8, 167.0), (256.0, 78.0), (410.2, 167.0), (410.2, 256.0)];
    painter.add(egui::Shape::line(outline.iter().map(|&(x, y)| p(x, y)).collect(), wire));
    painter.add(egui::Shape::line(vec![p(101.8, 167.0), p(256.0, 256.0), p(410.2, 167.0)], wire));
    for (x, y) in [(256.0, 78.0), (101.8, 167.0), (410.2, 167.0)] {
        painter.circle_filled(p(x, y), w(15.1), Color32::from_rgb(0xBA, 0xFA, 0xFF));
    }
    painter.line_segment([p(55.6, 256.0), p(456.4, 256.0)], egui::Stroke::new(w(16.9), Color32::from_rgb(0x22, 0xD3, 0xEE)));
    painter.line_segment([p(62.3, 256.0), p(449.7, 256.0)], egui::Stroke::new(w(8.0), Color32::from_rgb(0xBA, 0xFA, 0xFF)));
}

/// A vertical separator in the application bar (`toolbar::app_bar_separator`).
pub fn app_bar_separator(painter: &Painter, bar: Rect, x: f32) {
    let t = Tokens::get();
    painter.vline(x, (bar.top() + 9.0)..=(bar.bottom() - 9.0), egui::Stroke::new(1.0, t.app_bar.lerp_to_gamma(t.app_bar_separator, 0.4)));
}

/// A flat icon button in the application bar (home, save, undo, redo).
pub fn app_bar_button(ui: &mut Ui, rect: Rect, icon: &str, label: &str, enabled: bool) -> Response {
    let t = Tokens::get();
    let response = ui.interact(rect, ui.make_persistent_id(("appbar", icon)), if enabled { Sense::click() } else { Sense::hover() });
    if enabled && (response.hovered() || response.has_focus()) {
        ui.painter().rect_filled(rect.shrink(3.0), t.radius_sm, t.app_bar_hover_button);
    }
    icons::paint_ink(ui.painter(), rect.shrink(8.0), icon, t.app_bar_text.gamma_multiply(if enabled { 1.0 } else { 0.35 }));
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, enabled, label));
    response.on_hover_text(label)
}

/// A status pill in the application bar: a coloured dot and a label (SolidCraft's
/// "Agent connected" chip in the bar).
pub fn app_bar_pill(ui: &mut Ui, right: f32, bar: Rect, dot: Color32, text: &str) -> Response {
    let t = Tokens::get();
    let galley = ui.painter().layout_no_wrap(text.to_string(), fonts::medium(t.font_body), t.app_bar_text);
    let width = t.space_10 + t.space_8 + t.space_6 + galley.size().x + t.space_10;
    let rect = Rect::from_min_max(pos2(right - width, bar.center().y - 11.0), pos2(right, bar.center().y + 11.0));
    let response = ui.interact(rect, ui.id().with("appbar_pill"), Sense::click());
    let fill = if response.hovered() { t.app_bar_hover_button } else { Color32::TRANSPARENT };
    ui.painter().rect(rect, 11, fill, egui::Stroke::new(1.0, t.app_bar.lerp_to_gamma(t.app_bar_separator, 0.35)), egui::StrokeKind::Inside);
    ui.painter().circle_filled(pos2(rect.left() + t.space_10 + t.space_4, rect.center().y), t.space_4, dot);
    ui.painter().galley(pos2(rect.left() + t.space_10 + t.space_8 + t.space_6, rect.center().y - galley.size().y / 2.0), galley, t.app_bar_text);
    response
}

/// A one-line message over the viewport in its rounded pill (`Surface::ViewportStatus`).
pub fn viewport_status(painter: &Painter, center_bottom: Pos2, dot: Option<Color32>, text: &str) -> Rect {
    let t = Tokens::get();
    let galley = painter.layout_no_wrap(text.to_string(), fonts::medium(t.font_body), t.text);
    let dot_w = if dot.is_some() { t.space_8 + t.space_6 } else { 0.0 };
    let size = vec2(galley.size().x + dot_w + 2.0 * t.space_12, t.control_height);
    let rect = Rect::from_min_size(pos2(center_bottom.x - size.x / 2.0, center_bottom.y - size.y), size);
    paint_frame(painter, Surface::ViewportStatus, rect);
    let mut x = rect.left() + t.space_12;
    if let Some(dot) = dot {
        painter.circle_filled(pos2(x + t.space_4, rect.center().y), t.space_4, dot);
        x += dot_w;
    }
    painter.galley(pos2(x, rect.center().y - galley.size().y / 2.0), galley, t.text);
    rect
}

/// How urgent a viewport alert is: red (the capture adds nothing now) or amber (do something
/// soon).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AlertLevel {
    Error,
    Warning,
}

impl AlertLevel {
    /// The level's colour (banner fill, border, dot).
    pub fn colour(self) -> Color32 {
        let t = Tokens::get();
        match self {
            AlertLevel::Error => t.error,
            AlertLevel::Warning => t.warning,
        }
    }

    /// The banner's fill: amber as it is (dark text), red darkened so white text reads well.
    fn fill(self) -> Color32 {
        match self {
            AlertLevel::Error => self.colour().lerp_to_gamma(Color32::BLACK, 0.38),
            AlertLevel::Warning => self.colour(),
        }
    }

    /// Text colour readable on [`AlertLevel::fill`].
    fn ink(self) -> Color32 {
        match self {
            AlertLevel::Error => Color32::WHITE,
            AlertLevel::Warning => Color32::from_rgb(28, 20, 0),
        }
    }
}

/// Height of a one-line [`viewport_alert`].
pub const VIEWPORT_ALERT_H: f32 = 34.0;

/// The banner over the top centre of the 3D view for what the user must act on now (tracking
/// lost, slow down, no turntable found): a solid red or amber fill, a dot and the message, which
/// wraps at `max_width` and then grows downwards. Returns its rectangle.
pub fn viewport_alert(painter: &Painter, centre_top: Pos2, max_width: f32, level: AlertLevel, text: &str) -> Rect {
    let t = Tokens::get();
    let pad = t.space_12;
    let dot_w = t.space_8 + t.space_6;
    let wrap = (max_width - dot_w - 2.0 * pad).max(120.0);
    let galley = painter.layout(text.to_string(), fonts::semibold(t.font_body), level.ink(), wrap);
    let size = vec2(galley.size().x + dot_w + 2.0 * pad, VIEWPORT_ALERT_H.max(galley.size().y + 2.0 * t.space_8));
    let rect = Rect::from_min_size(pos2(centre_top.x - size.x / 2.0, centre_top.y), size);
    painter.rect(rect, t.radius_xl, level.fill(), egui::Stroke::new(1.5, level.colour()), egui::StrokeKind::Inside);
    painter.circle_filled(pos2(rect.left() + pad + t.space_4, rect.center().y), t.space_4, level.ink());
    painter.galley(pos2(rect.left() + pad + dot_w, rect.center().y - galley.size().y / 2.0), galley, level.ink());
    rect
}

/// The thin frame round the 3D view that goes with a [`viewport_alert`]: 3 pt, one steady colour
/// (it never flashes), inside `rect`.
pub fn viewport_border(painter: &Painter, rect: Rect, level: AlertLevel) -> Rect {
    painter.rect_stroke(rect, 4, egui::Stroke::new(VIEWPORT_BORDER_W, level.colour().gamma_multiply(0.9)), egui::StrokeKind::Inside);
    rect
}

/// Width of the [`viewport_border`] stroke.
pub const VIEWPORT_BORDER_W: f32 = 3.0;

/// [`viewport_status`] for something the user waits for: a turning arc in place of the dot
/// ("Starting the capture · Opening the camera stream… · 3 s"). `time` is the frame time in
/// seconds (`ctx.input(|i| i.time)`); the caller keeps repainting while it shows.
/// The text wraps to stay within `max_width` (a long step or pass name must not run under the
/// cards); the pill then grows upwards.
pub fn viewport_progress(painter: &Painter, center_bottom: Pos2, color: Color32, text: &str, time: f64, max_width: f32) -> Rect {
    let t = Tokens::get();
    let spin_w = t.space_12 + t.space_6;
    let wrap = (max_width - spin_w - 2.0 * t.space_12).max(120.0);
    let galley = painter.layout(text.to_string(), fonts::medium(t.font_body), t.text, wrap);
    let size = vec2(galley.size().x + spin_w + 2.0 * t.space_12, t.control_height.max(galley.size().y + 2.0 * t.space_6));
    let rect = Rect::from_min_size(pos2(center_bottom.x - size.x / 2.0, center_bottom.y - size.y), size);
    paint_frame(painter, Surface::ViewportStatus, rect);
    let center = pos2(rect.left() + t.space_12 + t.space_6, rect.center().y);
    let radius = t.space_6;
    let start = (time * 4.0) as f32;
    let points: Vec<Pos2> = (0..=24)
        .map(|i| {
            let a = start + i as f32 / 24.0 * std::f32::consts::TAU * 0.75;
            center + vec2(a.cos(), a.sin()) * radius
        })
        .collect();
    painter.add(egui::Shape::line(points, egui::Stroke::new(2.0, color)));
    painter.galley(pos2(rect.left() + t.space_12 + spin_w, rect.center().y - galley.size().y / 2.0), galley, t.text);
    rect
}

/// Status bar item helper: a dot (optional), a label, right-aligned against `right`; returns the
/// item's left edge. A rule separates it from the item on its right (`status_bar::paint`).
pub fn status_item(painter: &Painter, bar: Rect, right: f32, dot: Option<Color32>, text: &str, color: Color32, rule: bool) -> f32 {
    let t = Tokens::get();
    let galley = painter.layout_no_wrap(text.to_string(), FontId::proportional(t.font_body), color);
    let dot_width = if dot.is_some() { t.space_8 + t.space_6 } else { 0.0 };
    let width = dot_width + galley.size().x;
    let mut right = right;
    if rule {
        let x = right - t.space_6;
        t.secondary_vline(painter, x, (bar.top() + t.space_6)..=(bar.bottom() - t.space_6), t.border);
        right = x - t.space_6;
    }
    let item = Rect::from_min_max(pos2(right - width, bar.top()), pos2(right, bar.bottom()));
    if let Some(dot) = dot {
        painter.circle_filled(pos2(item.left() + t.space_4, item.center().y), t.space_3 + 0.5, dot);
    }
    painter.galley(pos2(item.left() + dot_width, item.center().y - galley.size().y / 2.0), galley, color);
    item.left()
}

/// The width a [`status_item`] takes: its text, its dot and the rule.
pub fn status_item_width(painter: &Painter, dot: bool, text: &str, rule: bool) -> f32 {
    let t = Tokens::get();
    let galley = painter.layout_no_wrap(text.to_string(), FontId::proportional(t.font_body), Color32::WHITE);
    let dot_width = if dot { t.space_8 + t.space_6 } else { 0.0 };
    dot_width + galley.size().x + if rule { 2.0 * t.space_6 } else { 0.0 }
}

/// A status bar message laid out for `width`: up to three rows, so a long result (Make Solid's
/// summary and its corrections) is read whole instead of cut; beyond three rows it ends in "…".
pub fn status_message_galley(painter: &Painter, width: f32, text: &str, color: Color32) -> std::sync::Arc<egui::Galley> {
    let t = Tokens::get();
    let mut job = egui::text::LayoutJob::simple(text.to_string(), FontId::proportional(t.font_body), color, width.max(0.0));
    job.wrap.max_rows = 3;
    job.wrap.break_anywhere = false;
    job.wrap.overflow_character = Some('\u{2026}');
    painter.layout_job(job)
}

/// Left-aligned status bar message, vertically centred in the bar.
pub fn status_message(painter: &Painter, bar: Rect, max_right: f32, text: &str, color: Color32) {
    let t = Tokens::get();
    let rect = Rect::from_min_max(pos2(bar.left() + t.space_8, bar.top()), pos2(max_right - t.space_8, bar.bottom()));
    let galley = status_message_galley(painter, rect.width(), text, color);
    painter.with_clip_rect(painter.clip_rect().intersect(rect)).galley(pos2(rect.left(), rect.center().y - galley.size().y / 2.0), galley, color);
}

/// Text anchored at `pos` with the given alignment in the theme's body font.
pub fn label_at(painter: &Painter, pos: Pos2, align: Align2, text: &str, size: f32, color: Color32) -> Rect {
    painter.text(pos, align, text, FontId::proportional(size), color)
}

/// A modal asking for a decision: a `dialog_header` with the icon and a close ×, the message in
/// body text, then the action buttons in a `dialog_footer`. Header ×, a click outside the modal
/// and Esc all answer `Choice::Cancel`.
pub fn confirm_modal(ctx: &egui::Context, id: egui::Id, icon: &str, title: &str, message: &str, actions: &super::form::Actions) -> Option<super::form::Choice> {
    modal_with_body(ctx, id, icon, title, actions, |ui| {
        body_text(ui, message);
    })
}

/// The tallest a [`confirm_modal_list`] list gets, however much room the window has.
pub const MODAL_LIST_MAX_HEIGHT: f32 = 320.0;

/// [`confirm_modal`] whose message has a list between its first and last paragraph (`intro`,
/// one entry per item, `outro`; either paragraph may be empty). The list scrolls once it is
/// taller than the room the window leaves (at most [`MODAL_LIST_MAX_HEIGHT`]), so the title,
/// both paragraphs and the buttons stay on screen however many entries there are.
#[allow(clippy::too_many_arguments)]
pub fn confirm_modal_list(ctx: &egui::Context, id: egui::Id, icon: &str, title: &str, intro: &str, items: &[String], outro: &str, actions: &super::form::Actions) -> Option<super::form::Choice> {
    let window = ctx.content_rect().height();
    modal_with_body(ctx, id, icon, title, actions, |ui| {
        let t = Tokens::get();
        let gap = ui.spacing().item_spacing.y;
        let height = |ui: &Ui, text: &str| {
            if text.is_empty() {
                0.0
            } else {
                ui.painter().layout(text.to_string(), FontId::proportional(t.font_body), t.form_ink, ui.available_width()).size().y + gap
            }
        };
        // What the modal needs besides the list: header, footer, the body's margins, both
        // paragraphs and a margin to the window's edges.
        let rest = t.form_header_height + t.form_footer_height + 2.0 * t.space_10 + 2.0 * t.space_12 + height(ui, intro) + height(ui, outro) + gap;
        let min = 3.0 * t.font_body * 1.4;
        let max = (window - rest).clamp(min, MODAL_LIST_MAX_HEIGHT.max(min));
        if !intro.is_empty() {
            body_text(ui, intro);
        }
        egui::ScrollArea::vertical().id_salt("modal_list").max_height(max).auto_shrink([false, true]).show(ui, |ui| {
            for item in items {
                body_text(ui, item);
            }
        });
        if !outro.is_empty() {
            body_text(ui, outro);
        }
    })
}

/// One wrapped paragraph of a modal's message.
fn body_text(ui: &mut Ui, text: &str) {
    let t = Tokens::get();
    ui.add(egui::Label::new(egui::RichText::new(text).size(t.font_body).color(t.form_ink)).wrap());
}

/// The frame of [`confirm_modal`]: header, `body` in the message area, footer.
fn modal_with_body(ctx: &egui::Context, id: egui::Id, icon: &str, title: &str, actions: &super::form::Actions, body: impl FnOnce(&mut Ui)) -> Option<super::form::Choice> {
    use super::form::Choice;
    let t = Tokens::get();
    let mut choice = None;
    let modal = egui::Modal::new(id).frame(Frame::NONE.fill(t.dialog_footer).corner_radius(t.radius_xl)).show(ctx, |ui| {
        ui.set_width(420.0);
        Frame::NONE.fill(t.dialog_bg).corner_radius(egui::CornerRadius { nw: t.radius_xl, ne: t.radius_xl, sw: 0, se: 0 }).show(ui, |ui| {
            if dialog_header(ui, icon, title, true) {
                choice = Some(Choice::Cancel);
            }
            Frame::NONE.inner_margin(egui::Margin::symmetric(t.space_12 as i8, t.space_10 as i8)).show(ui, body);
        });
        if let Some(c) = super::form::dialog_footer(ui, actions).choice {
            choice = Some(c);
        }
    });
    if modal.should_close() && choice.is_none() {
        choice = Some(Choice::Cancel);
    }
    choice
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_status_item_takes_the_width_its_measurement_reports() {
        // The status bar lays the message out in the room `status_item_width` leaves; the two
        // must agree with what `status_item` actually draws.
        let ctx = egui::Context::default();
        let _ = crate::test_frame::run_ui(&ctx, egui::RawInput::default(), |ui| {
            let painter = ui.painter();
            let bar = Rect::from_min_max(pos2(0.0, 0.0), pos2(400.0, 24.0));
            for (dot, rule) in [(false, false), (false, true), (true, true)] {
                let right = 390.0;
                let left = status_item(painter, bar, right, dot.then_some(Color32::RED), "Distance 250 mm", Color32::WHITE, rule);
                let measured = status_item_width(painter, dot, "Distance 250 mm", rule);
                assert!((right - left - measured).abs() < 0.01, "dot {dot}, rule {rule}: drawn {} vs measured {measured}", right - left);
            }
        });
    }
}
