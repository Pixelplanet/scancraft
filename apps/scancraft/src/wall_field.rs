//! "Wall thickness" on the Align card: a thickness measured on the part (a caliper reading) for passes
//! placed through a wall ([`scancraft_align::ThroughWall`]), and placing them again with it. Also the
//! words for how sure the thickness is.
//!
//! The faces of a gently bent wall fit nearly as well a millimetre nearer or farther, so the scans often
//! allow a wide range of thicknesses; the measured one decides it.

use eframe::egui;
use scancraft_align::quality::{WALL_MAX_MM, WALL_MIN_MM};
use scancraft_align::ThroughWall;
use scancraft_ui::kit::{self, Button};
use scancraft_ui::Tokens;

use crate::app::{Proposal, ScanCraftApp};
use crate::project::{AlignMethod, AlignState};

/// Which placement the field belongs to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WallOf {
    /// The proposed alignment of one pass.
    Proposal(u32),
    /// The proposal of Align All.
    AllPasses,
    /// A placed pass (the inspector).
    Pass(u32),
}

/// What is typed, and what it is typed for: another placement starts from its own thickness.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct WallField {
    of: Option<(WallOf, Option<f32>)>,
    text: String,
}

const OUT_OF_RANGE: &str = "Type a thickness from 0.8 to 8 mm";

impl WallField {
    /// The field for the placement `of`, which was made with the thickness `given`.
    fn show(&mut self, of: WallOf, given: Option<f32>) {
        if self.of != Some((of, given)) {
            *self = WallField { of: Some((of, given)), text: given.map(|t| format!("{}", (t * 100.0).round() / 100.0)).unwrap_or_default() };
        }
    }

    /// The thickness typed, mm: `None` for an empty field (Align finds it).
    fn typed(&self) -> Result<Option<f32>, &'static str> {
        let text = self.text.trim().trim_end_matches("mm").trim().replace(',', ".");
        if text.is_empty() {
            return Ok(None);
        }
        match text.parse::<f32>() {
            Ok(t) if (WALL_MIN_MM..=WALL_MAX_MM).contains(&t) => Ok(Some(t)),
            _ => Err(OUT_OF_RANGE),
        }
    }

    /// Why Place Again has nothing to do.
    fn nothing_to_do(&self) -> Option<&'static str> {
        let given = self.of.and_then(|(_, given)| given);
        match (self.typed(), given) {
            (Err(why), _) => Some(why),
            (Ok(None), None) => Some("Type the wall's thickness first"),
            (Ok(Some(t)), Some(g)) if (t - g).abs() < 0.005 => Some("Placed with this thickness already"),
            _ => None,
        }
    }
}

impl ScanCraftApp {
    /// The thickness the user gave for the wall pass `id` was placed through; for `None` the one given
    /// for any pass (a part has one wall as far as Align All goes; two different ones are no answer).
    pub(crate) fn given_wall(&self, id: Option<u32>) -> Option<f32> {
        let mut given = self.passes.iter().filter(|p| id.is_none_or(|id| p.id == id)).filter_map(|p| p.meta.alignment.wall()?.given_mm);
        let first = given.next()?;
        given.all(|g| (g - first).abs() < 0.05).then_some(first)
    }

    /// Whether another placed pass than the reference is in the way of placing pass `id` alone: those may
    /// hang on it, and would hold it where it is.
    fn others_hang_on(&self, id: u32) -> bool {
        self.passes.iter().any(|p| p.id != id && matches!(p.meta.alignment, AlignState::Aligned { .. }))
    }

    /// Why the placement cannot be made again with what is typed in `field`.
    fn wall_again_blocked(&self, field: &WallField, of: WallOf) -> Option<&'static str> {
        let run = match of {
            WallOf::Proposal(id) => self.align_blocked(Some(id)),
            WallOf::AllPasses => self.align_all_blocked_by(false),
            WallOf::Pass(id) if self.others_hang_on(id) => self.align_all_blocked(),
            WallOf::Pass(id) => self.align_blocked(Some(id)).or_else(|| self.proposal_blocks()),
        };
        field.nothing_to_do().or(run)
    }

    /// Places the pass (or, for Align All and a pass others hang on, all passes) again with the
    /// thickness typed; with an empty field Align finds it again.
    pub(crate) fn place_wall_again(&mut self, of: WallOf) {
        if self.wall_again_blocked(&self.wall_field, of).is_some() {
            return;
        }
        let Ok(typed) = self.wall_field.typed() else { return };
        match of {
            WallOf::Proposal(id) => self.align_auto_with(id, typed),
            WallOf::Pass(id) if !self.others_hang_on(id) => self.align_auto_with(id, typed),
            WallOf::AllPasses | WallOf::Pass(_) => self.align_all_with(typed),
        }
    }

    /// The placement through a wall the field stands for now, with the thickness given for it.
    pub(crate) fn wall_shown(&self) -> Option<(WallOf, Option<f32>)> {
        if self.hand_open() {
            return None;
        }
        if let Some(p) = &self.poses_preview {
            let Proposal::AlignAll(o) = &p.proposal else { return None };
            let mut walls = o.moved().filter_map(|p| p.shown_wall()).peekable();
            walls.peek()?;
            return Some((WallOf::AllPasses, walls.find_map(|w| w.given_mm)));
        }
        if let Some(p) = &self.align_preview {
            // Two Sides has the thickness on its own card, and Place Again would throw away where the user
            // put the pass (by hand or with point pairs).
            let wall = p.check.and_then(|c| c.through_wall).filter(|_| p.hand.is_none() && p.method != AlignMethod::PointPairs)?;
            return Some((WallOf::Proposal(p.pass), wall.given_mm));
        }
        let Some(crate::model::Node::Pass(id)) = self.selection else { return None };
        let wall = self.passes.iter().find(|p| p.id == id)?.meta.alignment.wall()?;
        Some((WallOf::Pass(id), wall.given_mm))
    }

    /// Types `mm` into the field shown and presses Place Again (`--auto` step `wallthickness`, tests).
    pub(crate) fn type_wall_thickness(&mut self, text: &str) -> Result<(), &'static str> {
        let (of, given) = self.wall_shown().ok_or("No placement through a wall is shown")?;
        self.wall_field.show(of, given);
        self.wall_field.text = text.to_string();
        if let Some(why) = self.wall_again_blocked(&self.wall_field, of) {
            return Err(why);
        }
        self.place_wall_again(of);
        Ok(())
    }
}

/// The field and its button, where `app` shows a placement through a wall. `field` is the app's own, taken
/// out for the time it is drawn. Returns whether to place again.
pub fn wall_thickness_form(app: &ScanCraftApp, field: &mut WallField, ui: &mut egui::Ui) -> bool {
    let Some((of, given)) = app.wall_shown() else { return false };
    field.show(of, given);
    let edit = kit::row(ui, "Wall thickness", |ui| ui.add(egui::TextEdit::singleline(&mut field.text).hint_text("mm, found by Align").desired_width(f32::INFINITY)))
        .on_hover_text("The thickness of the wall between the two passes, measured on the part, in mm. Empty: Align finds it from the scans.");
    let all = matches!(of, WallOf::AllPasses) || matches!(of, WallOf::Pass(id) if app.others_hang_on(id));
    let why = app.wall_again_blocked(field, of);
    let what = match (field.typed().ok().flatten(), all) {
        (Some(_), true) => "Align all passes again with this thickness for the wall between them",
        (Some(_), false) => "Align the pass again with this thickness",
        (None, true) => "Align all passes again and let the scans decide the thickness",
        (None, false) => "Align the pass again and let the scans decide the thickness",
    };
    let clicked = kit::wide_button(ui, "Place Again", Button::Normal, why.is_none()).on_hover_text(why.unwrap_or(what)).clicked();
    clicked || (why.is_none() && edit.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)))
}

/// The thickness in a few words: "3.7 mm wall", or with the range when the scans leave it open.
pub fn wall_words(w: &ThroughWall) -> String {
    match open_range(w) {
        Some((low, high)) => format!("wall of about {:.1} mm, {low:.1} to {high:.1} mm possible", w.thickness_mm),
        None => format!("{:.1} mm wall", w.thickness_mm),
    }
}

/// The range the scans allow, where it leaves the thickness open and nobody gave it.
pub fn open_range(w: &ThroughWall) -> Option<(f32, f32)> {
    w.range_mm.filter(|_| w.given_mm.is_none() && !w.decided())
}

/// "Placed as the other side of a 3.7 mm wall": the line for a pass placed through a wall.
pub fn through_wall_line(w: &ThroughWall) -> String {
    let mm = w.thickness_mm;
    if let Some((low, high)) = w.contradicts_given() {
        return format!("Placed as the other side of a {mm:.1} mm wall, your thickness · the scans fit {low:.1} to {high:.1} mm");
    }
    if let Some((low, high)) = open_range(w) {
        return format!("Placed as the other side of a wall, about {mm:.1} mm · the scans allow {low:.1} to {high:.1} mm");
    }
    let yours = if w.given_mm.is_some() { ", your thickness" } else { "" };
    format!("Placed as the other side of a {mm:.1} mm wall{yours}")
}

/// The line is left out where the place along the wall is surer than this, mm.
const SIDEWAYS_TOLD_MM: f32 = 0.7;

/// "Along the wall the place is known to about 1.4 mm": told where the faces hardly hold the pass that way,
/// whatever is known about the thickness.
pub fn sideways_line(w: &ThroughWall) -> Option<String> {
    w.sideways_mm.filter(|mm| *mm >= SIDEWAYS_TOLD_MM).map(|mm| format!("Along the wall the place is known to about {mm:.1} mm"))
}

/// The tooltip of that line.
pub const SIDEWAYS_TIP: &str = "The part slides nearly freely on its own shape, so the two faces hardly say where along the wall the pass belongs, also when the thickness is right. \
                                The number is what a scan's usual shape error can do (95 of 100 placements lie closer). Check the rim and the openings in the view. \
                                Steps, folds and openings seen by both passes hold a pass; so does a third pass that shares surface with both.";

/// The lines of a pass placed through a wall, with their tooltips.
pub fn through_wall_lines(ui: &mut egui::Ui, w: &ThroughWall) {
    let text = Tokens::get().text;
    ui.scope(|ui| kit::status_line(ui, &through_wall_line(w), text)).response.on_hover_text(through_wall_tip(w));
    if let Some(line) = sideways_line(w) {
        ui.scope(|ui| kit::status_line(ui, &line, text)).response.on_hover_text(SIDEWAYS_TIP);
    }
}

/// The tooltip of [`through_wall_line`]: what it means and how well it is established.
pub fn through_wall_tip(w: &ThroughWall) -> String {
    let between = w.between_mm.map(|(a, b)| format!("You gave {a:.1} to {b:.1} mm; ")).unwrap_or_default();
    let thickness = match (w.range_mm, w.given_mm) {
        (Some((low, high)), Some(_)) if w.decided() => format!("You gave the thickness; the scans allow {low:.1} to {high:.1} mm. "),
        (Some((low, high)), Some(_)) => format!(
            "You gave the thickness, but the scans allow only {low:.1} to {high:.1} mm if the wall is equally thick everywhere: check the reading, and that this is the wall between the two passes. A formed part is often thinner on its steep sides; then your reading can be the right one. "
        ),
        (Some((low, high)), None) if !between.is_empty() => format!("{between}within that the scans allow {low:.1} to {high:.1} mm. "),
        (Some((low, high)), None) if w.decided() => format!(
            "The shape of the part tells the thickness, {low:.1} to {high:.1} mm, if the wall is equally thick everywhere. A formed part is often thinner on its steep sides, and then this can be off by more than a millimetre: measure the wall and type it under Wall thickness. "
        ),
        (Some((low, high)), None) => format!(
            "The part is bent too gently to tell the thickness: with any from {low:.1} to {high:.1} mm the faces fit about as well, and the pass lies that much nearer or farther. Measure the wall and type it under Wall thickness. "
        ),
        (None, _) => "How sure the thickness is was not measured; Align Pass or Align All does. ".to_string(),
    };
    let found = match w.tried {
        0 => "it was fitted from where you put it".to_string(),
        tried => format!("{} of {tried} thicknesses tried found this placement", w.supporting),
    };
    format!(
        "The two passes share no surface: one shows one face of a thin wall, the other the opposite face. {thickness}\
         The faces lie {:.2} mm apart (spread {:.2} mm) and {:.0} % of the pass has the other face behind it ({:.0} % the other way round); {found}. \
         The rim of a thin wall is barely scanned, so check the result in the view; Point Pairs places the pass by hand.",
        w.thickness_mm,
        w.spread_mm,
        w.fraction * 100.0,
        w.reverse_fraction * 100.0
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    const WALL: ThroughWall = ThroughWall { thickness_mm: 3.7, spread_mm: 0.1, fraction: 0.99, reverse_fraction: 0.98, supporting: 3, tried: 3, range_mm: Some((3.3, 4.1)), given_mm: None, between_mm: None, sideways_mm: None };

    /// What the tooltip claims about the thickness, and where it comes from.
    #[test]
    fn the_tooltip_names_what_the_thickness_rests_on() {
        let tip = |w: ThroughWall| through_wall_tip(&w);
        // Read from the shape: right only for an even wall.
        let read = tip(WALL);
        assert!(read.contains("The shape of the part tells the thickness, 3.3 to 4.1 mm, if the wall is equally thick everywhere") && read.contains("thinner on its steep sides"), "{read}");
        // The scans against the caliper: an uneven wall is a reason too.
        let against = tip(ThroughWall { thickness_mm: 6.5, given_mm: Some(6.5), ..WALL });
        assert!(against.contains("allow only 3.3 to 4.1 mm if the wall is equally thick everywhere") && against.contains("your reading can be the right one"), "{against}");
        // A range the user typed is not the shape's.
        let typed = tip(ThroughWall { between_mm: Some((3.2, 4.2)), ..WALL });
        assert!(typed.contains("You gave 3.2 to 4.2 mm; within that the scans allow 3.3 to 4.1 mm") && !typed.contains("tells the thickness"), "{typed}");
        // Put there by hand: no thicknesses were tried.
        let by_hand = tip(ThroughWall { supporting: 0, tried: 0, ..WALL });
        assert!(by_hand.contains("it was fitted from where you put it") && !by_hand.contains("thicknesses tried"), "{by_hand}");
    }

    #[test]
    fn a_place_the_faces_hardly_hold_is_told() {
        let line = |mm: Option<f32>| sideways_line(&ThroughWall { sideways_mm: mm, given_mm: Some(3.7), ..WALL });
        assert_eq!((line(None), line(Some(0.4))), (None, None));
        assert_eq!(line(Some(1.84)), Some("Along the wall the place is known to about 1.8 mm".to_string()));
    }

    /// Review finding 9 (2026-12-25): the typed thickness leaked into another tab, because the
    /// field lived on the app and was keyed only on the placement. It belongs to the project, like
    /// the other per-tab state.
    #[test]
    fn a_typed_thickness_stays_in_its_own_tab() {
        let mut app = crate::app::tests::app();
        // Tab 1: pass 2 placed through a wall, thickness still open; the user types one.
        app.wall_field.show(WallOf::Pass(2), None);
        app.wall_field.text = "3.5".to_string();
        // Tab 2 shows the same key (its pass 2 through a wall, thickness open): its own field.
        app.new_tab();
        app.wall_field.show(WallOf::Pass(2), None);
        assert_eq!(app.wall_field.text, "", "tab 2 starts from its own empty field");
        // Back in tab 1 the typed thickness is still there.
        app.switch_tab(0);
        app.wall_field.show(WallOf::Pass(2), None);
        assert_eq!(app.wall_field.text, "3.5", "tab 1 keeps its typed thickness");
    }
}
