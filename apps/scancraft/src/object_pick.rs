//! Choosing the object Track Again follows ([`crate::object_masks`]): the recorded pictures in the
//! middle of the window, a box drawn on one of them, and what the AI takes for the object there.

use std::sync::Arc;
use std::sync::mpsc::{Receiver, TryRecvError, channel};

use eframe::egui::{self, Color32, Rect, Sense, pos2, vec2};
use scancraft_segment::Mask2D;
use scancraft_ui::Tokens;
use scancraft_ui::kit;

use crate::live_ai::{LiveAction, LiveBackend, action_from_gesture};
use crate::object_masks::{self, ObjectPick, Picture, Pictures};

/// Pictures to choose from.
const CHOICE: usize = 48;

/// What the AI sees in the box, once it has answered.
type Seen = Result<Mask2D, String>;

/// The choice in the open Track Again card.
pub struct ObjectChoice {
    /// Why this pass has no such choice.
    pub blocked: Option<&'static str>,
    pub on: bool,
    source: Result<Pictures, String>,
    ai: Arc<dyn LiveBackend>,
    reading: Option<Receiver<Result<Vec<Picture>, String>>>,
    pictures: Vec<Picture>,
    error: Option<String>,
    shown: usize,
    /// The box, on the picture that is shown.
    area: Option<[f32; 4]>,
    /// The box the AI is looking at or has answered, and its answer.
    asked: Option<(usize, [f32; 4])>,
    looking: Option<Receiver<Seen>>,
    seen: Option<Seen>,
    /// The picture as drawn: which one, with which answer.
    drawn: Option<((usize, bool), egui::TextureHandle)>,
    /// The choice of an earlier run, until the pictures are there.
    wanted: Option<ObjectPick>,
    /// The threads stop when it is gone.
    alive: Arc<()>,
}

impl ObjectChoice {
    pub fn new(source: Result<Pictures, String>, blocked: Option<&'static str>, wanted: Option<ObjectPick>, ai: Arc<dyn LiveBackend>) -> Self {
        Self { blocked, on: false, source, ai, reading: None, pictures: Vec::new(), error: None, shown: 0, area: None, asked: None, looking: None, seen: None, drawn: None, wanted, alive: Arc::default() }
    }

    #[cfg(test)]
    pub fn set_ai(&mut self, ai: Arc<dyn LiveBackend>) {
        self.ai = ai;
    }

    pub fn ai(&self) -> Arc<dyn LiveBackend> {
        self.ai.clone()
    }

    /// Whether the chosen tracking allows it, and why not.
    pub fn block(&mut self, why: Option<&'static str>) {
        self.blocked = why;
        if why.is_some() {
            self.on = false;
        }
    }

    /// Switches it on or off. The pictures are read the first time.
    pub fn set_on(&mut self, on: bool) {
        self.on = on && self.blocked.is_none();
        if !self.on || self.reading.is_some() || !self.pictures.is_empty() {
            return;
        }
        let source = match &self.source {
            Ok(s) => s.clone(),
            Err(e) => {
                self.error = Some(e.clone());
                return;
            }
        };
        let (tx, rx) = channel();
        (self.reading, self.error) = (Some(rx), None);
        let (alive, wanted) = (Arc::downgrade(&self.alive), self.wanted.map(|w| w.picture_ms));
        std::thread::spawn(move || {
            let mut chosen = None;
            let some = source.some(CHOICE, || alive.strong_count() > 0).map(|mut some| {
                // The picture of an earlier run is not lost between two others.
                if let Some(ms) = wanted.filter(|ms| some.iter().all(|p| p.ms != *ms)) {
                    let _ = source.each(|p| {
                        let found = p.ms == ms;
                        if found {
                            chosen = Some(p);
                        }
                        !found && alive.strong_count() > 0
                    });
                    some.extend(chosen.take());
                    some.sort_by_key(|p| p.ms);
                }
                some
            });
            let _ = tx.send(some);
        });
    }

    /// Takes in what the threads have found, and sends the newest box to the AI. `true` while
    /// something is under way.
    pub fn poll(&mut self) -> bool {
        match self.reading.as_ref().map(|r| r.try_recv()) {
            Some(Ok(read)) => {
                self.reading = None;
                match read {
                    Ok(p) if p.is_empty() => self.error = Some("The colour recording holds no pictures".into()),
                    Ok(p) => self.pictures = p,
                    Err(e) => self.error = Some(e),
                }
                if let Some((w, i)) = self.wanted.take().and_then(|w| Some((w, self.pictures.iter().position(|p| p.ms == w.picture_ms)?))) {
                    (self.shown, self.area) = (i, Some(w.area));
                }
            }
            Some(Err(TryRecvError::Disconnected)) => {
                (self.reading, self.error) = (None, Some("The colour recording could not be read".into()));
            }
            _ => {}
        }
        match self.looking.as_ref().map(|r| r.try_recv()) {
            Some(Ok(seen)) => (self.looking, self.seen) = (None, Some(seen)),
            Some(Err(TryRecvError::Disconnected)) => (self.looking, self.seen) = (None, Some(Err("the AI stopped (see the app log)".into()))),
            _ => {}
        }
        let now = self.area.map(|a| (self.shown, a));
        if self.looking.is_none() && self.on && now != self.asked {
            (self.asked, self.seen) = (now, None);
            if let Some((picture, area)) = now.and_then(|(i, a)| Some((self.pictures.get(i)?.clone(), a))) {
                let (tx, rx) = channel();
                let ai = self.ai.clone();
                self.looking = Some(rx);
                std::thread::spawn(move || drop(tx.send(object_masks::look(&picture, area, &*ai))));
            }
        }
        self.reading.is_some() || self.looking.is_some()
    }

    /// The object, once the AI has found it in the box that is drawn now.
    pub fn pick(&self) -> Option<ObjectPick> {
        let (shown, area) = self.area.map(|a| (self.shown, a)).filter(|now| Some(*now) == self.asked)?;
        matches!(self.seen, Some(Ok(_))).then_some(())?;
        Some(ObjectPick { picture_ms: self.pictures.get(shown)?.ms, area })
    }

    pub fn show(&mut self, picture: usize) {
        let picture = picture.min(self.pictures.len().saturating_sub(1));
        if picture != self.shown {
            (self.shown, self.area) = (picture, None);
        }
    }

    /// `left, top, right, bottom` in fractions of the picture.
    pub fn draw_box(&mut self, area: [f32; 4]) {
        let [x0, y0, x1, y1] = area.map(|v| v.clamp(0.0, 1.0));
        self.area = Some([x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)]);
    }

    /// Scripts and tests: `on`, `picture` (from 1), `box`.
    pub fn set(&mut self, what: &str, value: &str) -> bool {
        let numbers: Vec<f32> = value.split(',').filter_map(|v| v.trim().parse().ok()).collect();
        match (what, &numbers[..]) {
            ("object", _) => self.set_on(value != "off"),
            ("picture", [n]) => self.show((*n as usize).saturating_sub(1)),
            ("box", &[x0, y0, x1, y1]) => self.draw_box([x0, y0, x1, y1]),
            _ => return false,
        }
        self.on || value == "off"
    }

    /// What is missing before the run can start (a line for the card, and the button's reason).
    pub fn missing(&self) -> Option<String> {
        if !self.on {
            return None;
        }
        Some(match (&self.error, &self.seen) {
            (Some(e), _) => e.clone(),
            _ if self.reading.is_some() => "Reading the pictures…".into(),
            _ if self.area.is_none() => "Drag a box round the object on the picture".into(),
            _ if self.pick().is_some() => return None,
            (_, Some(Err(e))) if self.looking.is_none() => capitalised(e),
            _ => "Looking for the object…".into(),
        })
    }

    /// The rows in the card.
    pub fn rows(&mut self, ui: &mut egui::Ui, enabled: bool) {
        let t = Tokens::get();
        let mut on = self.on;
        ui.add_enabled_ui(enabled && self.blocked.is_none(), |ui| {
            let r = kit::checkbox(ui, "Track only the object", &mut on);
            r.on_hover_text("For an object that was turned by hand in front of the scanner: the AI finds it in every picture, and the rest is left out.")
                .on_disabled_hover_text(self.blocked.unwrap_or("Another operation is running"));
        });
        if on != self.on {
            self.set_on(on);
        }
        if !self.on {
            return;
        }
        if self.pictures.len() > 1 {
            let mut n = self.shown + 1;
            kit::slider_row(ui, "Picture", &mut n, 1..=self.pictures.len(), 0, &format!("of {}", self.pictures.len()));
            self.show(n - 1);
        }
        match self.missing() {
            Some(why) => kit::status_line(ui, &why, if self.error.is_some() || matches!(self.seen, Some(Err(_))) { t.warning } else { t.text }),
            None => {
                kit::status_line(ui, "Only the green part is tracked", t.form_success);
                kit::note(ui, "The object can leave the picture for a moment. Choose a picture that shows it well.");
                kit::note(ui, crate::live_ai::ROUND_OBJECT_HINT);
            }
        }
    }

    /// The picture to draw the box on, in the middle of the window.
    pub fn pane(&mut self, ui: &mut egui::Ui, rect: Rect) {
        let t = Tokens::get();
        ui.painter().rect_filled(rect, 0.0, t.viewport_bottom);
        let Some(picture) = self.pictures.get(self.shown) else { return };
        let mask = self.seen.as_ref().and_then(|s| s.as_ref().ok()).filter(|_| self.asked == self.area.map(|a| (self.shown, a)));
        let key = (self.shown, mask.is_some());
        if self.drawn.as_ref().is_none_or(|(k, _)| *k != key) {
            let Ok(image) = picture.image() else { return };
            let drawn = match mask {
                Some(mask) => crate::ai_segment::build_overlay_image(&image, mask, &[]),
                None => egui::ColorImage::from_rgb([image.width as usize, image.height as usize], &image.data),
            };
            self.drawn = Some((key, ui.ctx().load_texture("track_again_object", drawn, egui::TextureOptions::LINEAR)));
        }
        let Some((_, texture)) = &self.drawn else { return };
        let size = texture.size_vec2();
        let room = rect.shrink(t.space_12);
        let at = Rect::from_center_size(room.center(), size * (room.width() / size.x).min(room.height() / size.y));
        ui.painter().image(texture.id(), at, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), Color32::WHITE);
        let drag = ui.allocate_rect(at, Sense::drag());
        let on_picture = |a: [f32; 4]| Rect::from_min_max(at.min + vec2(a[0], a[1]) * at.size(), at.min + vec2(a[2], a[3]) * at.size());
        let mut outline = self.area.map(on_picture);
        if let (Some(start), Some(end)) = (ui.input(|i| i.pointer.press_origin()), drag.interact_pointer_pos()) {
            if drag.dragged() {
                outline = Some(Rect::from_two_pos(start, end).intersect(at));
            } else if drag.drag_stopped() {
                if let Some(LiveAction::Box { nx0, ny0, nx1, ny1 }) = action_from_gesture(at, start, end, false, false) {
                    self.draw_box([nx0, ny0, nx1, ny1]);
                }
            }
        }
        if let Some(outline) = outline {
            ui.painter().rect_stroke(outline, 0.0, egui::Stroke::new(2.0, t.accent), egui::StrokeKind::Middle);
        }
        if drag.hovered() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
        }
    }
}

fn capitalised(text: &str) -> String {
    let mut chars = text.chars();
    chars.next().map_or(String::new(), |c| c.to_uppercase().chain(chars).collect())
}
