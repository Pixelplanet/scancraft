//! Placing a pass by hand on the Align stage: Flip (half a turn about one of the pass's own
//! axes), Move / Turn (numbers and arrow keys) and Two Sides (the two faces of a wall of a known
//! thickness). The math is `scancraft_align::manual`; this module holds what the open card
//! has set, shows the pass there while it changes, and runs the fit as a job.
//!
//! While a card is open the pass is shown through `align_preview` as a **draft**
//! ([`HandResult::Draft`]), which nothing accepts. Apply measures or fits the placement and turns
//! it into an ordinary proposal with Accept / Reject.

use std::time::{Duration, Instant};

use glam::Vec3;
use scancraft_align::{Alignment, Candidate, HandFitConfig, HandOutcome, LeftBecause, PassAxes, Quality, TwoSidesConfig, Verdict, WallThickness};
use scancraft_core::{PointCloud, Transform};

use super::project_ops::{guessed_walls, pass_input, placed, preview_doubt, project_model, project_passes, rests_on_guess, ON_GUESS};
use super::*;
use crate::project::PlacementDoubt;

/// How a proposal came from a hand tool ([`AlignPreview::hand`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HandResult {
    /// The live preview of an open card: never accepted.
    Draft,
    /// Where the user put the pass; no fit holds it there.
    Placed,
    /// Fitted from where the user put it. `doubt`: the pass ended where it already was, and the
    /// doubt it had there stays, because fitting it again does not decide between its placements.
    Fitted { doubt: Option<PlacementDoubt> },
    /// Fitted as the other side of a wall; `weak`: a guess (little evidence for the wall, or
    /// the scans fit another thickness than the one typed, `misfit`).
    Wall { weak: bool, misfit: Option<ThicknessMisfit> },
}

/// How the wall Two Sides found differs from the thickness the user gave.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ThicknessMisfit {
    /// The scans fit this thickness better, mm.
    Better(f32),
    /// The wall measures this, outside what the user gave, mm.
    Outside(f32),
    /// The wall is as thick (or thin) as the given range allows, mm.
    AtEnd(f32),
}

impl ThicknessMisfit {
    pub fn text(self) -> String {
        match self {
            ThicknessMisfit::Better(mm) => format!("the scans fit {mm:.1} mm better than the thickness you gave"),
            ThicknessMisfit::Outside(mm) => format!("the scans give {mm:.1} mm, not the thickness you gave"),
            ThicknessMisfit::AtEnd(mm) => format!("{mm:.1} mm is at the end of the thickness you gave"),
        }
    }
}

/// Where the pass stood when the card opened.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HandStart {
    /// At its own placement.
    Own,
    /// At the placement an open proposal showed.
    Proposal,
    /// It was not aligned: the middle of its box on the middle of the model's.
    Centred,
}

/// What an open Flip, Move / Turn or Two Sides card has set.
pub struct HandPlacing {
    pub pass: u32,
    /// Which opening of a card this is: a job that comes back for an earlier one is dropped.
    token: u64,
    start: Transform,
    pub from: HandStart,
    /// The proposal the card was opened on, put back by Cancel.
    earlier: Option<Box<AlignPreview>>,
    /// The pass's box in its own frame, once worked out.
    pub axes: Option<PassAxes>,
    /// Flip: which of the axes, 0 = the longest.
    pub flip_axis: usize,
    pub move_mm: [f32; 3],
    pub turn_deg: [f32; 3],
    /// The arrow keys turn instead of move.
    pub keys_turn: bool,
    /// Fit the surfaces from the placement on Apply.
    pub fit: bool,
    /// Two Sides: the pass on the other side of the wall.
    pub onto: Option<u32>,
    pub wall_range: bool,
    pub wall_mm: f32,
    pub wall_from_mm: f32,
    pub wall_to_mm: f32,
    /// The pose the preview layer was built for, and whether with every point.
    drawn: Option<(Transform, bool)>,
    changed: Instant,
}

/// A pass with more points is drawn thinned to about this many while the numbers change (moving
/// and colouring every point of a 680 000 point pass takes longer than a frame).
const DRAFT_POINTS: usize = 150_000;
/// The numbers count as at rest after this long: then every point is drawn.
const DRAFT_REST: Duration = Duration::from_millis(200);

/// What to do in an open card, said once it is measured and taken back when it closes
/// ([`ScanCraftApp::end_hand`]).
const FLIP_HINT: &str = "Pick the axis to turn the pass over, then Apply";
const MOVE_HINT: &str = "Type or use the arrow keys to move the pass, then Apply";
const WALL_HINT: &str = "Give the wall's thickness, then Apply";

/// A pass that a fit moved less than this is where it was.
const SAME_DEG: f32 = 1.5;
const SAME_MM: f32 = 2.0;

/// The project axis (index, sign) that moves a pass right, up and towards the viewer on screen:
/// the axis nearest to the view's right, of the other two the one nearest to its up, and the one
/// left. `view` is the camera's world-to-view matrix.
pub fn arrow_axes(view: &glam::Mat4) -> [(usize, f32); 3] {
    let (right, up, back) = (view.row(0).truncate(), view.row(1).truncate(), view.row(2).truncate());
    let sign = |v: f32| if v < 0.0 { -1.0 } else { 1.0 };
    let nearest = |v: Vec3, not: Option<usize>| (0..3).filter(|i| Some(*i) != not).max_by(|a, b| v[*a].abs().total_cmp(&v[*b].abs())).unwrap_or(0);
    let r = nearest(right, None);
    let u = nearest(up, Some(r));
    let b = 3 - r - u;
    [(r, sign(right[r])), (u, sign(up[u])), (b, sign(back[b]))]
}

/// mm or degrees one press of an arrow key moves or turns the pass.
pub fn arrow_step(shift: bool) -> f32 {
    if shift { 10.0 } else { 1.0 }
}

impl HandPlacing {
    /// Project <- pass as the card has it, once what it needs is known.
    fn pose(&self, tool: Tool) -> Option<Transform> {
        if self.from == HandStart::Centred && self.axes.is_none() {
            return None;
        }
        Some(match (tool, &self.axes) {
            (Tool::Flip(_), Some(a)) => scancraft_align::half_turn(&self.start, a.axes[self.flip_axis.min(2)], a.centre),
            (Tool::MoveTurn(_), Some(a)) => scancraft_align::nudge(&self.start, a.centre, Vec3::from(self.move_mm), Vec3::from(self.turn_deg)),
            _ => self.start,
        })
    }

    pub fn wall(&self) -> WallThickness {
        if self.wall_range { WallThickness::Between(self.wall_from_mm, self.wall_to_mm) } else { WallThickness::About(self.wall_mm) }
    }

    fn untouched(&self) -> bool {
        self.move_mm == [0.0; 3] && self.turn_deg == [0.0; 3]
    }
}

/// What is known about a placement a hand tool made: how it looks from the other pass. No search
/// ran, so there are no runs and no direction check to report.
pub(super) fn hand_check(c: &Candidate, object_only: bool, ambiguity: Option<AlignAmbiguity>) -> AlignCheck {
    AlignCheck { reverse: c.reverse, agreement: None, consistency: scancraft_align::Consistency::NotChecked, reverse_check: None, consistent: false, runs: 0, agreeing: 0, object_only, ambiguity, through_wall: c.through_wall, on_guess: false }
}

/// " as the other side of a 3.7 mm wall", for the message of a pass the user placed.
pub(super) fn as_a_wall(wall: Option<&scancraft_align::ThroughWall>) -> String {
    wall.map(|w| format!(" as the other side of a {}", crate::wall_field::wall_words(w))).unwrap_or_default()
}

/// A placement as the proposal steps through it.
fn option(c: &Candidate, object_only: bool, ambiguity: Option<AlignAmbiguity>, score_ratio: f32) -> AlignOption {
    AlignOption { alignment: c.alignment, check: hand_check(c, object_only, ambiguity), score_ratio, symmetry: None }
}

fn ambiguity_of(a: &scancraft_align::Ambiguity, before: bool) -> AlignAmbiguity {
    AlignAmbiguity { ratio: a.ratio, rival: a.rival.alignment, agreement: a.agreement, before }
}

/// With this share of the pass left out of a fit the message says so.
const LEFT_OUT_SHARE: f32 = 0.05;

/// The job behind Apply of Flip and Move / Turn: the result, its placements (best first, then its
/// rivals) and the message. `flip`: the tool turned the pass over (a flip's fit: wider limits,
/// extra starts). `wall_mm`: the thickness of the wall to the other passes, when the user gave it.
#[allow(clippy::too_many_arguments)]
fn fit_job(name: &str, source: &scancraft_align::PassCloud, targets: &[scancraft_align::PassCloud], start: &Transform, before: Option<&Transform>, flip: bool, fit: bool, wall_mm: Option<f32>, object_only: bool) -> Result<(HandResult, Vec<AlignOption>, String), String> {
    let t0 = Instant::now();
    let config = HandFitConfig { known_mm: wall_mm, ..if flip { HandFitConfig::flipped() } else { HandFitConfig::moved() } };
    let failed = |e: scancraft_align::AlignError| format!("Could not place {name}: {e}");
    if !fit {
        let c = scancraft_align::measure_placement(source, targets, start, &config).map_err(failed)?;
        return Ok((HandResult::Placed, vec![option(&c, object_only, None, 1.0)], format!("{name} is where you put it, not fitted · check it, then Accept")));
    }
    let r = scancraft_align::fit_from(source, targets, start, before, &config).map_err(failed)?;
    let left_out = if r.left_out >= LEFT_OUT_SHARE { format!(" · {:.0} % of the pass was left out as things on the table", r.left_out * 100.0) } else { String::new() };
    if let Some(c) = r.fitted {
        let moved = r.moved.map(|m| format!(", {:.1}° and {:.1} mm from there", m.rotation_deg, m.offset_mm)).unwrap_or_default();
        let ambiguity = r.ambiguity.as_ref().map(|a| ambiguity_of(a, r.rival_is_before()));
        let mut placements = vec![option(&c, object_only, ambiguity, 1.0)];
        // All of them, the strongest first: the place the pass came from can hide the one that is right.
        placements.extend(r.rivals.iter().map(|o| option(&o.found.rival, object_only, ambiguity, o.found.ratio)));
        let rival = match (&ambiguity, c.alignment.quality.faces) {
            (Some(a), _) => format!(", but {}", a.words()),
            (None, Some(d)) => format!(", but it {}", crate::project::face_doubt_words(d)),
            (None, None) => String::new(),
        };
        return Ok((HandResult::Fitted { doubt: None }, placements, format!("Fitted {name}{} from where you put it in {:.1} s{moved}{rival}{left_out} · check it, then Accept", as_a_wall(c.through_wall.as_ref()), t0.elapsed().as_secs_f32())));
    }
    let why = match r.outcome {
        HandOutcome::LeftPlacement(LeftBecause::SlidBack) => format!("The fit slid back to the old placement, so {name} stays where you put it"),
        HandOutcome::LeftPlacement(LeftBecause::TooFar) => format!("The fit moved too far from where you put {name}, so it stays there"),
        HandOutcome::LeftPlacement(LeftBecause::Worse) => format!("The scans match worse where the fit went than where you put {name}, so it stays there"),
        _ => format!("No surface near there holds {name}, so it stays where you put it"),
    };
    Ok((HandResult::Placed, vec![option(&r.hand, object_only, None, 1.0)], format!("{why}{left_out} · check it, then Accept")))
}

/// The job behind Apply of Two Sides.
fn two_sides_job(name: &str, source: &scancraft_align::PassCloud, target: &scancraft_align::PassCloud, wall: WallThickness, object_only: bool) -> Result<(HandResult, Vec<AlignOption>, String), String> {
    let t0 = Instant::now();
    let r = scancraft_align::align_two_sides(source, target, wall, &TwoSidesConfig::default()).map_err(|e| format!("Could not place {name} as the other side of a wall: {e}. Try another thickness, or Point Pairs."))?;
    let ambiguity = r.ambiguity.as_ref().map(|a| ambiguity_of(a, false));
    let mut placements = vec![option(&r.best, object_only, ambiguity, 1.0)];
    placements.extend(r.ambiguity.map(|a| option(&a.rival, object_only, ambiguity, a.ratio)));
    let thickness = r.wall().thickness_mm;
    let mut message = format!("Placed {name} as the other side of a {thickness:.1} mm wall in {:.1} s", t0.elapsed().as_secs_f32());
    let misfit = r.better_thickness().map(|better| {
        let (from, to) = wall.search().1;
        if (better - r.fitted_mm).abs() > 0.1 {
            ThicknessMisfit::Better(better)
        } else if thickness < from - 0.1 || thickness > to + 0.1 {
            ThicknessMisfit::Outside(thickness)
        } else {
            ThicknessMisfit::AtEnd(thickness)
        }
    });
    if let Some(m) = misfit {
        message.push_str(&format!(", but {}: a guess", m.text()));
    } else if r.ambiguity.is_some() {
        message.push_str(", but another placement fits almost as well");
    } else if r.weak() {
        message.push_str(" on weak evidence: a guess");
    }
    message.push_str(" · check it, then Accept");
    Ok((HandResult::Wall { weak: r.weak(), misfit }, placements, message))
}

/// Move / Turn: the arrow keys follow the view, Page Up / Page Down take the axis towards the viewer
/// (Shift: ten times the step). Not while a text or number field has the keyboard.
pub fn arrow_keys(app: &mut ScanCraftApp, ctx: &eframe::egui::Context) {
    use eframe::egui::Key;
    if !matches!(app.tool, Some(Tool::MoveTurn(_))) || ctx.egui_wants_keyboard_input() {
        return;
    }
    let step = arrow_step(ctx.input(|i| i.modifiers.shift));
    for (key, which, sign) in [(Key::ArrowRight, 0, 1.0), (Key::ArrowLeft, 0, -1.0), (Key::ArrowUp, 1, 1.0), (Key::ArrowDown, 1, -1.0), (Key::PageUp, 2, 1.0), (Key::PageDown, 2, -1.0)] {
        if ctx.input(|i| i.key_pressed(key)) {
            app.hand_key(which, sign * step);
        }
    }
}

impl ScanCraftApp {
    /// The pass a hand tool acts on: the selected one, also when it is the reference (which is then
    /// refused with its reason, not silently swapped for another pass); with no pass selected
    /// the first unaligned one.
    pub fn hand_target(&self) -> Option<u32> {
        match self.selection {
            Some(Node::Pass(id)) | Some(Node::Frame(id, _)) => Some(id),
            _ => self.align_target(),
        }
    }

    /// Why pass `id` cannot be placed by hand now.
    pub fn hand_blocked(&self, id: Option<u32>) -> Option<&'static str> {
        let blocked = self.align_blocked(id);
        if blocked.is_some() {
            return if id.is_none() && self.can_edit() { Some("Select the pass to place") } else { blocked };
        }
        // Behind an open card is the proposal it was opened on.
        let proposal = match &self.hand {
            Some(h) => h.earlier.as_deref(),
            None => self.align_preview.as_ref(),
        };
        let other = proposal.is_some_and(|p| Some(p.pass) != id);
        if other && self.hand.is_some() {
            return Some("Apply or cancel the open tool first");
        }
        (other || self.poses_preview.is_some() || self.orient_preview.is_some()).then_some("Accept or reject the proposed alignment first")
    }

    /// Why a command that starts an alignment of its own has to wait: a hand tool's card is open,
    /// or a proposal waits for a decision.
    pub fn proposal_blocks(&self) -> Option<&'static str> {
        if self.hand_open() {
            Some("Apply or cancel the open tool first")
        } else if self.align_preview.is_some() || self.poses_preview.is_some() {
            Some("Accept or reject the proposed alignment first")
        } else if let Some(why) = self.result_first() {
            Some(why)
        } else {
            None
        }
    }

    /// A hand tool's card is open (its live preview, if any, is a draft).
    pub fn hand_open(&self) -> bool {
        self.hand.is_some() || self.align_preview.as_ref().is_some_and(|p| p.hand == Some(HandResult::Draft))
    }

    /// Opens Flip, Move / Turn or Two Sides on its pass.
    pub(super) fn start_hand(&mut self, tool: Tool) -> bool {
        let Some(id) = tool.hand_pass() else { return false };
        if let Some(why) = self.hand_blocked(Some(id)) {
            self.say(Tone::Warning, why);
            return false;
        }
        let Some(p) = self.passes.iter().find(|p| p.id == id) else { return false };
        let aligned = p.meta.alignment.is_placed();
        let (own, source, mask) = (p.meta.transform, p.source(), p.mask.clone());
        let proposed = self.align_preview.as_ref().and_then(|_| self.shown_transform(id));
        let (start, from) = match proposed {
            Some(t) => (t, HandStart::Proposal),
            None if aligned => (own, HandStart::Own),
            None => (own, HandStart::Centred),
        };
        let onto = self.reference_pass().filter(|r| *r != id).or_else(|| self.passes.iter().find(|q| q.id != id && q.meta.alignment.is_placed()).map(|q| q.id));
        self.hand_token += 1;
        let token = self.hand_token;
        self.hand = Some(HandPlacing {
            pass: id,
            token,
            start,
            from,
            earlier: self.align_preview.take().map(Box::new),
            axes: None,
            flip_axis: 0,
            move_mm: [0.0; 3],
            turn_deg: [0.0; 3],
            keys_turn: false,
            fit: true,
            onto,
            wall_range: false,
            wall_mm: 3.0,
            wall_from_mm: 2.0,
            wall_to_mm: 4.0,
            drawn: None,
            changed: Instant::now(),
        });
        self.picking = None;
        self.selection = Some(Node::Pass(id));
        // Every card measures the pass's box: Two Sides turns about nothing, but `fit_stayed`
        // needs the box to see when a result is where the pass already stood. Only a pass that
        // was not aligned is also put at the middle of the model.
        {
            let targets = placed(self, Some(id));
            let whole_scene = self.settings.whole_scene;
            let name = self.pass_name(id);
            self.spawn_job(&format!("Measuring {name}"), move || {
                let axes = || -> Result<(PassAxes, Option<Vec3>), String> {
                    let few = || "The pass has too few points".to_string();
                    let own = scancraft_align::pass_axes(&pass_input(&source, &mask, whole_scene)?).ok_or_else(few)?;
                    let onto = if from == HandStart::Centred { Some(scancraft_align::model_axes(&project_passes(&targets, whole_scene)?).ok_or_else(few)?.centre) } else { None };
                    Ok((own, onto))
                };
                match axes() {
                    Ok((axes, onto)) => JobResult::HandAxes { token, axes, onto },
                    Err(e) => JobResult::Failed(format!("Could not measure {name}: {e}")),
                }
            });
        }
        true
    }

    /// The box of the pass (and the middle of the model) are known: the card can place it.
    pub(super) fn hand_axes_ready(&mut self, token: u64, axes: PassAxes, onto: Option<Vec3>) {
        let Some(h) = self.hand.as_mut().filter(|h| h.token == token) else { return };
        if let Some(onto) = onto {
            h.start.translation += onto - h.start.transform_point3(axes.centre);
        }
        h.axes = Some(axes);
        let message = match self.tool {
            Some(Tool::Flip(_)) => FLIP_HINT,
            Some(Tool::MoveTurn(_)) => MOVE_HINT,
            _ => WALL_HINT,
        };
        self.say(Tone::Normal, message);
        self.refresh_hand();
    }

    /// Closes the open hand tool: its draft goes, and the proposal it was opened on comes back.
    pub(super) fn end_hand(&mut self) {
        if let Some(h) = self.hand.take() {
            self.align_preview = h.earlier.map(|p| *p);
        } else if self.hand_open() {
            self.align_preview = None;
        }
        if self.tool.and_then(Tool::hand_pass).is_some() {
            self.tool = None;
        }
        // What to do next in the card is no longer true (a note behind it stays).
        if let Some(rest) = [FLIP_HINT, MOVE_HINT, WALL_HINT].iter().find_map(|hint| self.status.strip_prefix(hint)) {
            let note = rest.trim_start_matches(" · ").to_string();
            if note.is_empty() {
                self.tone = Tone::Normal;
                self.status = "Ready".to_string();
            } else {
                self.status = note;
            }
        }
    }

    /// Ends the hand tool when its card is no longer open: several places close a tool by
    /// clearing `tool` or change the stage, and a draft must not outlive its card. Called
    /// wherever a proposal is read or shown.
    pub fn sync_hand(&mut self) {
        let open = self.tool.and_then(Tool::hand_pass);
        let live = self.stage == Stage::Align && self.hand.as_ref().is_some_and(|h| open == Some(h.pass) && self.passes.iter().any(|p| p.id == h.pass));
        if !live && (self.hand_open() || open.is_some()) {
            // A tool that replaced the card stays open.
            self.end_hand();
        }
    }

    /// Project <- pass as the open card has it.
    pub fn hand_pose(&self) -> Option<Transform> {
        self.hand.as_ref()?.pose(self.tool?)
    }

    /// Shows the pass where the open card puts it. Rebuilds the layer only when the pose changed;
    /// returns whether it has to be called again soon (a thinned layer waits for the numbers to
    /// rest).
    pub fn refresh_hand(&mut self) -> bool {
        self.sync_hand();
        let Some(pose) = self.hand_pose() else { return false };
        let Some(h) = self.hand.as_mut() else { return false };
        let pass = h.pass;
        let moved = h.drawn.is_none_or(|(t, _)| t != pose);
        if moved && h.drawn.is_some() {
            h.changed = Instant::now();
        }
        let changing = h.drawn.is_some() && h.changed.elapsed() < DRAFT_REST;
        if !moved && (h.drawn.is_some_and(|(_, full)| full) || changing) {
            return changing && h.drawn.is_some_and(|(_, full)| !full);
        }
        let points = self.passes.iter().find(|p| p.id == pass).map_or(0, |p| p.layer.len());
        let every = if changing { points.div_ceil(DRAFT_POINTS).max(1) } else { 1 };
        let Some(layer) = self.placed_layer(pass, &pose, every) else { return false };
        if let Some(h) = self.hand.as_mut() {
            h.drawn = Some((pose, every == 1));
        }
        self.align_preview = Some(AlignPreview { pass, method: AlignMethod::ByHand, alignment: Alignment { transform: pose, quality: Quality::NONE }, check: None, placements: Vec::new(), shown: 0, layer, hand: Some(HandResult::Draft) });
        every > 1
    }

    /// Why Apply of the open hand tool cannot run (besides [`tool_blocked`](Self::tool_blocked)).
    pub fn hand_apply_blocked(&self) -> Option<&'static str> {
        let tool = self.tool?;
        tool.hand_pass()?;
        let Some(h) = &self.hand else { return Some("Open the tool again") };
        if h.axes.is_none() && (h.from == HandStart::Centred || !matches!(tool, Tool::TwoSides(_))) {
            return Some("The pass could not be measured");
        }
        match tool {
            Tool::MoveTurn(_) if !h.fit && h.from == HandStart::Own && h.untouched() => Some("Move or turn the pass first, or switch Fit from here on"),
            Tool::TwoSides(_) if !self.passes.iter().any(|p| Some(p.id) == h.onto && p.id != h.pass && p.meta.alignment.is_placed()) => Some("Choose the pass on the other side"),
            _ => None,
        }
    }

    /// Apply: measures or fits the placement of the open hand tool, then shows it as a proposal. A
    /// failure leaves the card and its numbers.
    pub(super) fn apply_hand(&mut self) {
        self.refresh_hand();
        if let Some(why) = self.hand_apply_blocked() {
            self.say(Tone::Warning, why);
            return;
        }
        let (Some(tool), Some(h), Some(pose)) = (self.tool, &self.hand, self.hand_pose()) else { return };
        let (id, token, fit, wall, onto) = (h.pass, h.token, h.fit, h.wall(), h.onto);
        // Where the pass stood when the card opened. A flip turns it over, and so does a typed
        // half turn or more: the old placement is then a rival the fit must beat (a part can look
        // alike both ways), and the fit must not slide back to it. An unaligned pass came from
        // nowhere, so its start is no rival. Only a flip is fitted the way a flip is (a typed
        // pose is meant as typed).
        let turned = scancraft_align::rotation_angle(h.start.rotation, pose.rotation).to_degrees() >= 45.0;
        let before = match tool {
            Tool::Flip(_) => Some(h.start),
            Tool::MoveTurn(_) if turned && h.from != HandStart::Centred => Some(h.start),
            _ => None,
        };
        let flip = matches!(tool, Tool::Flip(_));
        let two_sides = matches!(tool, Tool::TwoSides(_));
        let Some((pass_source, mask)) = self.passes.iter().find(|p| p.id == id).map(|p| (p.source(), p.mask.clone())) else { return };
        let (targets, guessed): (Vec<_>, Vec<bool>) = if two_sides {
            self.passes.iter().filter(|p| Some(p.id) == onto).map(|p| ((p.meta.transform, p.source(), p.mask.clone()), p.meta.alignment.doubt().is_some_and(|d| d.weak_wall))).unzip()
        } else {
            (placed(self, Some(id)), guessed_walls(self, Some(id)))
        };
        // The thickness the user gave for the wall this pass was placed through still holds.
        let wall_mm = h.earlier.as_deref().and_then(|p| p.check?.through_wall?.given_mm).or_else(|| self.given_wall(Some(id)));
        let name = self.pass_name(id);
        let whole_scene = self.settings.whole_scene;
        self.spawn_job(&format!("Placing {name}"), move || {
            let run = || -> Result<JobResult, String> {
                let source = pass_input(&pass_source, &mask, whole_scene)?;
                let (hand, mut placements, mut message) = if two_sides {
                    two_sides_job(&name, &source, &project_model(&targets, whole_scene)?, wall, !whole_scene)?
                } else {
                    fit_job(&name, &source, &project_passes(&targets, whole_scene)?, &pose, before.as_ref(), flip, fit, wall_mm, !whole_scene)?
                };
                let best = &mut placements[0];
                best.check.on_guess = rests_on_guess(&source, &best.alignment.transform, best.check.through_wall.as_ref(), &targets, &guessed, whole_scene)?;
                if best.check.on_guess {
                    message = message.replacen(" · check it, then Accept", &format!(" · {ON_GUESS} · check both, then Accept"), 1);
                }
                Ok(JobResult::Placed { token, hand, alignment: placements[0].alignment, check: placements[0].check, placements, message })
            };
            run().unwrap_or_else(JobResult::Failed)
        });
    }

    /// A placement came back from its job: the card closes and it waits for Accept / Reject.
    pub(super) fn show_hand_result(&mut self, token: u64, mut hand: HandResult, mut alignment: Alignment, check: AlignCheck, mut placements: Vec<AlignOption>, mut message: String) {
        self.sync_hand();
        // A fit that ends where the pass was measures nothing new: a weak hold stays weak
        // (Refine All keeps the flag for the same reason), or the pass would read Good at the
        // same pose. A weak hold is kept also while the fit only slid within Move / Turn's own
        // limits (20° / 25 mm): a hand fit says nothing against a weak hold there either, only
        // Align All measures that again.
        let moved = scancraft_align::HandLimits::MOVED;
        if self.fit_stayed(&alignment.transform, moved.turn_deg, moved.move_mm) && self.weak_that_stays() {
            alignment.quality.weak = true;
            if let Some(best) = placements.first_mut() {
                best.alignment.quality.weak = true;
            }
            message = if self.fit_stayed(&alignment.transform, SAME_DEG, SAME_MM) {
                format!("{message} · it is where it was, so it stays weakly held")
            } else {
                format!("{message} · it was weakly held, and only Align All measures that again")
            };
        }
        if let HandResult::Fitted { doubt } = &mut hand {
            *doubt = self.doubt_that_stays(&alignment.transform, check.through_wall.as_ref());
            if doubt.is_some() {
                message = format!("{message} · it is where it was, so its warning stays");
            }
        }
        let Some(pass) = self.hand.as_ref().filter(|h| h.token == token).map(|h| h.pass) else {
            self.say(Tone::Normal, "The tool was closed: nothing was placed");
            return;
        };
        self.hand = None;
        self.tool = None;
        self.align_preview = None;
        self.show_preview(pass, AlignMethod::ByHand, alignment, Some(check), placements, message.clone());
        if let Some(p) = self.align_preview.as_mut() {
            p.hand = Some(hand);
            let tone = if p.verdict() == Verdict::Good { Tone::Success } else { Tone::Warning };
            self.say(tone, message);
        }
    }

    /// Whether a fit that ended at `fitted` is where the open card started (within `deg` and `mm`
    /// over the pass's box): a fit that ends where it began measures nothing new. The doubt over
    /// an ambiguous placement keeps the tight `SAME_DEG` / `SAME_MM`; a weak hold is kept within
    /// Move / Turn's own limits.
    fn fit_stayed(&self, fitted: &Transform, deg: f32, mm: f32) -> bool {
        let Some(h) = self.hand.as_ref() else { return false };
        let Some(a) = h.axes else { return false };
        let corners: Vec<Vec3> = (0..8).map(|k| (0..3).fold(a.centre, |p, i| p + a.axes[i] * a.size_mm[i] * if k >> i & 1 == 0 { -0.5 } else { 0.5 })).collect();
        scancraft_align::Agreement::between(&h.start, fitted, &corners).within(deg, mm)
    }

    /// The weak-hold flag of the placement the open card started from: the pass's own, or the
    /// proposal's it was opened on.
    fn weak_that_stays(&self) -> bool {
        let Some(h) = self.hand.as_ref() else { return false };
        match h.from {
            HandStart::Own => self.passes.iter().find(|p| p.id == h.pass).is_some_and(|p| p.meta.alignment.quality().is_some_and(|q| q.weak)),
            HandStart::Proposal => h.earlier.as_deref().is_some_and(|p| p.alignment.quality.weak),
            HandStart::Centred => false,
        }
    }

    /// The doubt of the placement the open card started from, when a fit that ended at `fitted` says
    /// nothing against it: the pass is where it was, and another fit from there does not decide between
    /// the placements of an ambiguous one (Refine All keeps the doubt for the same reason). A pass
    /// that was only put there by hand is confirmed by the fit. And a doubt over the thickness of a wall
    /// gives way to what the fit read of it (`wall`).
    fn doubt_that_stays(&self, fitted: &Transform, wall: Option<&scancraft_align::ThroughWall>) -> Option<PlacementDoubt> {
        let h = self.hand.as_ref()?;
        let (doubt, before) = match h.from {
            HandStart::Own => self.passes.iter().find(|p| p.id == h.pass).map(|p| (p.meta.alignment.doubt(), p.meta.alignment.wall()))?,
            HandStart::Proposal => h.earlier.as_deref().map(|p| (preview_doubt(p), p.check.and_then(|c| c.through_wall)))?,
            HandStart::Centred => (None, None),
        };
        let read_again = wall.is_some_and(|w| w.range_mm.is_some()) && before.is_some_and(|w| w.solid());
        let doubt = doubt.filter(|d| !(d.weak_wall && read_again));
        doubt.filter(|d| !d.by_hand && self.fit_stayed(fitted, SAME_DEG, SAME_MM))
    }

    /// One press of an arrow key (or Page Up / Page Down) in Move / Turn: `key` 0 is right, 1 up,
    /// 2 towards the viewer; `step` is signed, mm or degrees.
    pub fn hand_key(&mut self, key: usize, step: f32) {
        self.sync_hand();
        let (axis, sign) = arrow_axes(&self.camera.view_matrix())[key.min(2)];
        if !matches!(self.tool, Some(Tool::MoveTurn(_))) || self.busy.is_some() {
            return;
        }
        if let Some(h) = self.hand.as_mut() {
            let field = if h.keys_turn { &mut h.turn_deg[axis] } else { &mut h.move_mm[axis] };
            *field += sign * step;
        }
    }

    /// `pass` moved by the project <- pass `transform`, in its colour, as a preview layer; every
    /// `every`-th point of it.
    pub(super) fn placed_layer(&mut self, pass: u32, transform: &Transform, every: usize) -> Option<CloudLayer> {
        let g = self.preview_generation();
        let colour = self.pass_colour(pass);
        let p = self.passes.iter().find(|p| p.id == pass)?;
        let delta = scancraft_align::compose(transform, &p.meta.transform.inverse());
        let points = &p.layer.cloud.points;
        let points = if every > 1 { points.iter().step_by(every).cloned().collect() } else { points.clone() };
        let mut layer = CloudLayer::new(PointCloud::from_points(project::place(points, &delta)), g);
        layer.gpu = Arc::new(tinted_points(&layer.cloud, colour));
        Some(layer)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use eframe::egui;
    use glam::Quat;
    use scancraft_align::synthetic::{object, pass, ring};
    use scancraft_core::Point3D;

    use super::super::tests::{add_fixed_pass, app, app_with_placements, finish_job, pass_state, release, temp_dir};
    use super::*;
    use crate::project::PlacementDoubt;

    const BY_HAND: PlacementDoubt = PlacementDoubt { ratio: None, alternative: false, weak_wall: false, by_hand: true, contested: false, uncertain_pair: false };

    fn at(rotation: Quat, translation: Vec3) -> Transform {
        Transform { rotation, translation, ..Transform::default() }
    }

    fn points(p: &scancraft_align::PassCloud) -> Vec<Point3D> {
        p.points.iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect()
    }

    /// Scan 1 (reference) and Scan 2 of one part, seen from two sides; Scan 2 stands `off`
    /// (project frame) from its true pose. Returns the app and the true pose.
    fn two_scans(off: Transform) -> (ScanCraftApp, Transform) {
        two_thinned_scans(off, 1)
    }

    /// The same with every `step`-th point only: a fit takes a fraction of the time.
    fn two_thinned_scans(off: Transform, step: usize) -> (ScanCraftApp, Transform) {
        let part = object(1.0);
        let pose = at(Quat::from_euler(glam::EulerRot::XYZ, 0.7, 0.3, -1.1), Vec3::new(60.0, 25.0, -40.0));
        let first = pass(&part, &Transform::default(), &ring(Vec3::ZERO, 0.7, 0.0, 3.6, 5, 320.0), 0.05, 1.0, 3);
        let second = pass(&part, &pose, &ring(pose.translation, 0.6, 1.8, 5.6, 5, 320.0), 0.05, 1.0, 4);
        let mut app = app();
        app.settings.whole_scene = true;
        add_fixed_pass(&mut app, 1, thinned(points(&first), step), Transform::default());
        let truth = pose.inverse();
        add_fixed_pass(&mut app, 2, thinned(points(&second), step), scancraft_align::compose(&off, &truth));
        app.stage = Stage::Align;
        app.selection = Some(Node::Pass(2));
        (app, truth)
    }

    /// Every `step`-th point only: the fits of a test that is not about their accuracy.
    fn thinned(mut points: Vec<Point3D>, step: usize) -> Vec<Point3D> {
        let mut i = 0;
        points.retain(|_| { i += 1; i % step == 1 % step });
        points
    }

    /// The card of `tool` open on Scan 2, its box measured.
    fn open(app: &mut ScanCraftApp, tool: Tool) {
        app.open_tool(tool);
        assert_eq!(app.tool, Some(tool), "{}", app.status);
        finish_job(app);
        app.refresh_hand();
    }

    /// One fit at a time: each can use every core, and a fit that waits behind a dozen others for
    /// a free one runs into the limit of `finish_job` on a loaded machine.
    fn apply(app: &mut ScanCraftApp) {
        static ONE_FIT: std::sync::Mutex<()> = std::sync::Mutex::new(());
        let _one = ONE_FIT.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        app.run_tool(app.tool.expect("a card is open"));
        finish_job(app);
    }

    fn close(a: &Transform, b: &Transform, mm: f32) -> bool {
        [Vec3::ZERO, Vec3::X * 50.0, Vec3::Y * 50.0, Vec3::Z * 50.0].iter().all(|p| a.transform_point3(*p).distance(b.transform_point3(*p)) < mm)
    }

    fn own(app: &ScanCraftApp) -> Transform {
        app.passes.iter().find(|p| p.id == 2).expect("Scan 2").meta.transform
    }

    /// The preview shows Scan 2 at `pose`: its first point is where `pose` puts it.
    fn shown_at(app: &ScanCraftApp, pose: &Transform) -> bool {
        let p = app.align_preview.as_ref().expect("a preview");
        let first = Vec3::from(app.passes[1].surface.as_ref().expect("points").points[0].position);
        Vec3::from(p.layer.cloud.points[0].position).distance(pose.transform_point3(first)) < 0.01 && close(&p.alignment.transform, pose, 1e-3)
    }

    /// Item 1 for Flip and Move / Turn with the fit off, so every pose is known exactly.
    #[test]
    fn a_placement_by_hand_is_previewed_rejected_accepted_undone_and_redone() {
        for tool in [Tool::Flip(2), Tool::MoveTurn(2)] {
            let (mut app, _) = two_scans(Transform::default());
            app.save_project(temp_dir("steps").join("project"));
            finish_job(&mut app);
            assert!(!app.dirty(), "premise: saved, {}", app.status);
            app.stage = Stage::Align;
            let before = own(&app);
            let state = pass_state(&app, 2);
            open(&mut app, tool);
            let axes = app.hand.as_ref().unwrap().axes.expect("measured");
            let h = app.hand.as_mut().unwrap();
            h.fit = false;
            let expected = if tool == Tool::Flip(2) {
                h.flip_axis = 1;
                scancraft_align::half_turn(&before, axes.axes[1], axes.centre)
            } else {
                (h.move_mm, h.turn_deg) = ([5.0, 0.0, -2.0], [0.0, 30.0, 0.0]);
                scancraft_align::nudge(&before, axes.centre, Vec3::new(5.0, 0.0, -2.0), Vec3::new(0.0, 30.0, 0.0))
            };
            app.refresh_hand();
            assert!(shown_at(&app, &expected), "{tool:?}: the draft follows the card");
            apply(&mut app);
            assert_eq!(app.tool, None, "{tool:?}: the card closes: {}", app.status);
            assert!(shown_at(&app, &expected));
            assert_eq!(app.align_preview.as_ref().unwrap().hand, Some(HandResult::Placed));
            assert!(own(&app) == before && !app.dirty(), "{tool:?}: a proposal changes nothing");
            app.discard_preview();
            assert!(app.align_preview.is_none() && own(&app) == before && pass_state(&app, 2) == state, "{tool:?}: Reject");
            // Again, and accepted.
            open(&mut app, tool);
            let h = app.hand.as_mut().unwrap();
            assert_eq!((h.move_mm, h.flip_axis), ([0.0; 3], 0), "a card opens fresh");
            h.fit = false;
            (h.flip_axis, h.move_mm, h.turn_deg) = (1, [5.0, 0.0, -2.0], [0.0, 30.0, 0.0]);
            apply(&mut app);
            app.accept_preview();
            assert!(close(&own(&app), &expected, 1e-3) && app.align_preview.is_none(), "{tool:?}: Accept moves it");
            assert_eq!(pass_state(&app, 2).doubt(), Some(BY_HAND));
            app.undo();
            assert!(own(&app) == before && pass_state(&app, 2) == state, "{tool:?}: one undo");
            app.redo();
            assert!(close(&own(&app), &expected, 1e-3) && pass_state(&app, 2).doubt() == Some(BY_HAND), "{tool:?}: redo");
        }
    }

    /// Item 1 with the fit: a rough Move / Turn ends on the true pose, Good and without a doubt.
    #[test]
    fn move_turn_fits_the_surfaces_from_where_the_user_put_the_pass() {
        let (mut app, truth) = two_scans(at(Quat::from_rotation_z(0.6), Vec3::new(30.0, -10.0, 0.0)));
        open(&mut app, Tool::MoveTurn(2));
        let start = own(&app);
        assert!(!close(&start, &truth, 10.0), "premise: Scan 2 is far off");
        // Turned back by hand, 3 degrees short, and moved so the middles are 4 mm apart.
        let centre = app.hand.as_ref().unwrap().axes.unwrap().centre;
        let back = scancraft_align::nudge(&start, centre, Vec3::ZERO, Vec3::new(0.0, 0.0, -0.6f32.to_degrees() + 3.0));
        let to = truth.transform_point3(centre) - back.transform_point3(centre) + Vec3::new(4.0, 0.0, 0.0);
        let h = app.hand.as_mut().unwrap();
        (h.move_mm, h.turn_deg) = (to.to_array(), [0.0, 0.0, -0.6f32.to_degrees() + 3.0]);
        apply(&mut app);
        let p = app.align_preview.as_ref().expect("a proposal");
        assert_eq!(p.hand, Some(HandResult::Fitted { doubt: None }), "{}", app.status);
        assert!(close(&p.alignment.transform, &truth, 0.5), "{}", app.status);
        assert_eq!(p.verdict(), Verdict::Good);
        assert_eq!(app.tone, Tone::Success);
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert_eq!((state.verdict(), state.doubt()), (Some(Verdict::Good), None));
        assert!(matches!(state, AlignState::Aligned { method: AlignMethod::ByHand, .. }));
    }

    /// Two passes on the two faces of a 3.7 mm sheet.
    fn sheet_app() -> (ScanCraftApp, Transform) {
        sheet_app_with(3)
    }

    /// The same with one point of `step` kept.
    fn sheet_app_with(step: usize) -> (ScanCraftApp, Transform) {
        let (top, bottom, pose) = scancraft_align::synthetic::thin_sheet_passes(scancraft_align::synthetic::SheetKind::Dome, 3.7, 0.06, 4.0, 12);
        let mut app = app();
        app.settings.whole_scene = true;
        add_fixed_pass(&mut app, 1, thinned(points(&top), step), Transform::default());
        add_fixed_pass(&mut app, 2, thinned(points(&bottom), step), Transform::default());
        app.passes[1].meta.alignment = AlignState::Unaligned;
        app.stage = Stage::Align;
        app.selection = Some(Node::Pass(2));
        (app, pose.inverse())
    }

    /// Items 1 and 5 for Two Sides: proposed, accepted with its wall, undone, saved and reopened. And
    /// with a wrong thickness it is a guess, never Good.
    #[test]
    fn two_sides_places_the_other_face_and_a_wrong_thickness_is_a_guess() {
        let (mut app, truth) = sheet_app();
        for (mm, good) in [(6.4, false), (3.7, true)] {
            open(&mut app, Tool::TwoSides(2));
            assert!(app.align_preview.as_ref().is_some_and(|p| p.hand == Some(HandResult::Draft)), "the pass is shown on the model");
            app.hand.as_mut().unwrap().wall_mm = mm;
            apply(&mut app);
            let Some(p) = app.align_preview.as_ref().filter(|p| p.hand != Some(HandResult::Draft)) else {
                assert!(!good && app.tool == Some(Tool::TwoSides(2)), "{}", app.status);
                app.close_tool();
                continue;
            };
            assert_eq!(p.verdict() == Verdict::Good, good, "typed {mm}: {}", app.status);
            assert!(matches!(p.hand, Some(HandResult::Wall { weak, misfit }) if weak != good && misfit.is_some() != good), "typed {mm}: {:?} {}", p.hand, app.status);
            let card = card_text(&mut app);
            // The pass lies at the thickness typed; what the scans fit better is named.
            assert_eq!(card.contains("A guess: the scans fit 3.") && card.contains("better than the thickness you gave"), !good, "typed {mm}, the card says: {card}");
            if !good {
                assert!(app.status.contains("better than the thickness you gave: a guess") && app.tone == Tone::Warning, "{}", app.status);
                app.discard_preview();
            }
        }
        assert_eq!(pass_state(&app, 2), AlignState::Unaligned);
        app.accept_preview();
        assert!(close(&own(&app), &truth, 0.8), "{}", app.status);
        let state = pass_state(&app, 2);
        assert!(state.wall().is_some_and(|w| (w.thickness_mm - 3.7).abs() < 0.2) && state.doubt().is_none(), "{state:?}");
        app.undo();
        assert_eq!(pass_state(&app, 2), AlignState::Unaligned);
        app.redo();
        assert_eq!(pass_state(&app, 2), state);
        let back = reopened(&mut app, "sheet");
        assert_eq!((pass_state(&back, 2).wall(), pass_state(&back, 2).doubt()), (state.wall(), None));
        assert!(matches!(pass_state(&back, 2), AlignState::Aligned { method: AlignMethod::ByHand, .. }));
    }

    /// A pass placed through a wall whose thickness the scans leave open: the inspector has a field for the
    /// measured one, which places the pass again with it, settles the guess and is saved with the pass.
    #[test]
    fn a_measured_wall_thickness_places_the_pass_again_and_is_saved_with_it() {
        use crate::wall_field::WallOf;
        let (mut app, truth) = sheet_app_with(7);
        let nearer = at(Quat::IDENTITY, Vec3::new(0.0, 0.0, -1.5));
        let open = scancraft_align::ThroughWall { thickness_mm: 2.2, spread_mm: 0.1, fraction: 0.99, reverse_fraction: 0.99, supporting: 3, tried: 3, range_mm: Some((0.8, 6.7)), given_mm: None, between_mm: None, sideways_mm: None };
        let doubt = PlacementDoubt { ratio: None, alternative: false, weak_wall: true, by_hand: false, contested: false, uncertain_pair: false };
        app.passes[1].meta.alignment = AlignState::Aligned { method: AlignMethod::Auto, quality: None, doubt: Some(doubt), check: None, wall: Some(open) };
        app.passes[1].meta.transform = scancraft_align::compose(&nearer, &truth);
        app.inspector_open = true;
        assert_eq!(app.wall_shown(), Some((WallOf::Pass(2), None)));
        let card = card_text(&mut app);
        for text in ["Wall thickness", "Place Again", "about 2.2 mm · the scans allow 0.8 to 6.7 mm", "The scans leave the wall's thickness open"] {
            assert!(card.contains(text), "no \"{text}\" on: {card}");
        }
        // What cannot be done says why and does nothing.
        for (typed, why) in [("", "Type the wall's thickness first"), ("thick", "Type a thickness from 0.8 to 8 mm"), ("37", "Type a thickness from 0.8 to 8 mm")] {
            assert_eq!(app.type_wall_thickness(typed), Err(why));
            assert!(app.busy.is_none() && app.align_preview.is_none());
        }
        assert_eq!(app.type_wall_thickness("3,7 mm"), Ok(()));
        finish_job(&mut app);
        let p = app.align_preview.as_ref().unwrap_or_else(|| panic!("no proposal: {}", app.status));
        let wall = p.check.and_then(|c| c.through_wall).unwrap_or_else(|| panic!("not through the wall: {}", app.status));
        assert_eq!((wall.given_mm, p.verdict()), (Some(3.7), Verdict::Good), "{wall:?} {}", app.status);
        assert!((wall.thickness_mm - 3.7).abs() < 0.1, "{wall:?}");
        assert!(card_text(&mut app).contains("Placed as the other side of a 3.7 mm wall, your thickness"));
        // The field holds what it was placed with.
        assert_eq!(app.type_wall_thickness("3.70"), Err("Placed with this thickness already"));
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert!(state.doubt().is_none() && state.wall() == Some(wall), "{state:?}");
        assert!(close(&own(&app), &truth, 0.8), "{}", app.status);
        let back = reopened(&mut app, "wall-thickness");
        assert_eq!((pass_state(&back, 2).wall(), pass_state(&back, 2).doubt()), (Some(wall), None));
        assert_eq!((back.given_wall(Some(2)), back.given_wall(None)), (Some(3.7), Some(3.7)), "Align Pass and Align All keep to it");
    }

    /// Move / Turn with its fit, on a pass placed at the thickness the user measured: it stays there, and
    /// the card, the pass and its saved project say so. Without a measured one the fit is as open as Align.
    #[test]
    fn a_fit_by_hand_keeps_the_measured_wall_thickness() {
        let (top, bottom, pose) = scancraft_align::synthetic::thin_sheet_passes(scancraft_align::synthetic::SheetKind::Dome, 3.7, 0.06, 4.0, 11);
        let truth = pose.inverse();
        let given = scancraft_align::ThroughWall { thickness_mm: 3.7, spread_mm: 0.1, fraction: 0.99, reverse_fraction: 0.99, supporting: 3, tried: 3, range_mm: Some((2.8, 7.7)), given_mm: Some(3.7), between_mm: None, sideways_mm: None };
        for measured in [true, false] {
            let mut app = app();
            app.settings.whole_scene = true;
            add_fixed_pass(&mut app, 1, thinned(points(&top), 5), Transform::default());
            add_fixed_pass(&mut app, 2, thinned(points(&bottom), 5), truth);
            let wall = if measured { given } else { scancraft_align::ThroughWall { given_mm: None, ..given } };
            app.passes[1].meta.alignment = AlignState::Aligned { method: AlignMethod::Auto, quality: None, doubt: None, check: None, wall: Some(wall) };
            app.stage = Stage::Align;
            app.selection = Some(Node::Pass(2));
            app.inspector_open = true;
            open(&mut app, Tool::MoveTurn(2));
            app.hand.as_mut().unwrap().move_mm = [1.0, -1.0, 0.5];
            apply(&mut app);
            let p = app.align_preview.as_ref().unwrap_or_else(|| panic!("no proposal: {}", app.status));
            assert!(matches!(p.hand, Some(HandResult::Fitted { .. })), "{:?} {}", p.hand, app.status);
            let wall = p.check.and_then(|c| c.through_wall).unwrap_or_else(|| panic!("the card does not say it lies through a wall: {}", app.status));
            assert_eq!((wall.given_mm, p.verdict() == Verdict::Good), (measured.then_some(3.7), measured), "{wall:?} {}", app.status);
            assert_eq!(app.status.contains("as the other side of a 3.7 mm wall"), measured, "{}", app.status);
            assert!(!measured || (wall.thickness_mm - 3.7).abs() < 0.1, "{wall:?}");
            app.accept_preview();
            let state = pass_state(&app, 2);
            assert_eq!((state.wall(), state.doubt().is_some_and(|d| d.weak_wall)), (Some(wall), !measured), "{state:?}");
            let back = reopened(&mut app, "hand-wall");
            assert_eq!((pass_state(&back, 2).wall(), pass_state(&back, 2).doubt()), (Some(wall), state.doubt()));
        }
    }

    /// Point pairs that put a pass on the other side of a wall: the thickness is as open as Align finds it.
    #[test]
    fn point_pairs_through_a_wall_tell_how_open_its_thickness_is() {
        let (mut app, truth) = sheet_app_with(7);
        assert!(app.start_picking(2), "{}", app.status);
        let own: Vec<Vec3> = app.passes[1].surface.as_ref().expect("points").points.iter().step_by(1500).map(|p| Vec3::from(p.position)).collect();
        app.picking.as_mut().expect("picking").pairs = own.iter().map(|p| (Some(truth.transform_point3(*p)), Some(*p))).collect();
        app.align_point_pairs(2);
        finish_job(&mut app);
        let p = app.align_preview.as_ref().unwrap_or_else(|| panic!("no proposal: {}", app.status));
        let wall = p.check.and_then(|c| c.through_wall).unwrap_or_else(|| panic!("not said to lie through a wall: {}", app.status));
        let (low, high) = wall.range_mm.expect("read");
        assert!(low <= 3.7 && 3.7 <= high && !wall.settled() && p.verdict() != Verdict::Good, "{wall:?} {}", app.status);
        assert!(card_text(&mut app).contains("The scans leave the wall's thickness open"));
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert!(matches!(state, AlignState::Aligned { method: AlignMethod::PointPairs, .. }) && state.wall() == Some(wall) && state.doubt().is_some_and(|d| d.weak_wall), "{state:?}");
    }

    /// Align Pass onto a pass whose wall is a guess: it lies on that pass and is off with it, however well it
    /// fits. A third pass that is sure holds it.
    #[test]
    fn a_pass_aligned_onto_a_guessed_wall_is_a_guess_too() {
        let guess = scancraft_align::ThroughWall { thickness_mm: 2.2, spread_mm: 0.1, fraction: 0.99, reverse_fraction: 0.99, supporting: 3, tried: 3, range_mm: Some((0.8, 6.7)), given_mm: None, between_mm: None, sideways_mm: None };
        let doubt = PlacementDoubt { ratio: None, alternative: false, weak_wall: true, by_hand: false, contested: false, uncertain_pair: false };
        let (mut app, truth) = sheet_app_with(5);
        // Scans 2 and 3 show the back, Scan 2 on the front through a wall 1.5 mm too thin.
        let (_, again, _) = scancraft_align::synthetic::thin_sheet_passes(scancraft_align::synthetic::SheetKind::Dome, 3.7, 0.06, 4.0, 23);
        add_fixed_pass(&mut app, 3, thinned(points(&again), 5), Transform::default());
        app.passes[1].meta.alignment = AlignState::Aligned { method: AlignMethod::Auto, quality: None, doubt: Some(doubt), check: None, wall: Some(guess) };
        app.passes[1].meta.transform = scancraft_align::compose(&at(Quat::IDENTITY, Vec3::new(0.0, 0.0, 1.5)), &truth);
        app.passes[2].meta.alignment = AlignState::Unaligned;
        app.align_auto(3);
        finish_job(&mut app);
        let p = app.align_preview.as_ref().unwrap_or_else(|| panic!("no proposal: {}", app.status));
        assert!(p.verdict() != Verdict::Good && preview_doubt(p) == Some(doubt), "{:?} {}", p.verdict(), app.status);
        assert!(app.status.contains("it hangs on a pass placed through a wall on weak evidence"), "{}", app.status);
        app.accept_preview();
        assert_eq!(pass_state(&app, 3).doubt(), Some(doubt), "{}", app.status);
        assert!(app.tone == Tone::Warning && app.status.contains("hangs on"), "{}", app.status);
        app.refine_all();
        finish_job(&mut app);
        app.accept_poses();
        assert_eq!(pass_state(&app, 3).doubt(), Some(doubt), "after Refine All: {}", app.status);
        let back = reopened(&mut app, "on-a-guess");
        assert_eq!(pass_state(&back, 3).doubt(), Some(doubt));
        // Scan 2 settled: nothing is left to hang on.
        app.passes[1].meta.alignment = AlignState::Aligned { method: AlignMethod::Auto, quality: None, doubt: None, check: None, wall: Some(scancraft_align::ThroughWall { given_mm: Some(3.7), range_mm: Some((2.8, 7.7)), ..guess }) };
        app.align_auto(3);
        finish_job(&mut app);
        let p = app.align_preview.as_ref().unwrap_or_else(|| panic!("no proposal: {}", app.status));
        assert_eq!(preview_doubt(p), None, "{}", app.status);
    }

    /// `app`'s project saved and opened in another app.
    fn reopened(app: &mut ScanCraftApp, name: &str) -> ScanCraftApp {
        let dir = temp_dir(name).join("project");
        app.save_project(dir.clone());
        finish_job(app);
        release(app);
        let mut back = super::super::tests::app();
        back.open_project(dir);
        finish_job(&mut back);
        assert_eq!(back.passes.len(), app.passes.len(), "{}", back.status);
        back
    }

    /// Item 2.
    #[test]
    fn a_card_opened_on_a_proposal_starts_there_and_cancel_brings_it_back() {
        let (mut app, poses) = app_with_placements();
        app.settings.whole_scene = true;
        app.stage = Stage::Align;
        app.selection = Some(Node::Pass(2));
        app.next_placement();
        app.open_tool(Tool::Flip(2));
        finish_job(&mut app);
        let h = app.hand.as_ref().expect("open");
        assert_eq!(h.from, HandStart::Proposal);
        let axes = h.axes.unwrap();
        let expected = scancraft_align::half_turn(&poses[1], axes.axes[0], axes.centre);
        app.refresh_hand();
        assert!(close(&app.align_preview.as_ref().unwrap().alignment.transform, &expected, 1e-2), "flipped from the shown placement");
        app.close_tool();
        let p = app.align_preview.as_ref().expect("the proposal is back");
        assert_eq!((p.hand, p.shown, p.placements.len()), (None, 1, 3));
        assert!(app.hand.is_none() && !app.hand_open());
        app.accept_preview();
        assert!(close(&own(&app), &poses[1], 1e-3), "and can be accepted");
    }

    /// Item 3.
    #[test]
    fn the_reference_is_refused_and_an_unaligned_pass_starts_on_the_model() {
        let (mut app, _) = two_scans(Transform::default());
        app.selection = Some(Node::Pass(1));
        assert_eq!(app.hand_target(), Some(1), "not swapped for another pass");
        let why = app.hand_blocked(Some(1)).expect("blocked");
        assert!(why.to_lowercase().contains("reference"), "{why}");
        for tool in [Tool::Flip(1), Tool::MoveTurn(1), Tool::TwoSides(1)] {
            app.open_tool(tool);
            assert!(app.tool.is_none() && app.hand.is_none() && app.align_preview.is_none());
            assert!(app.status.to_lowercase().contains("reference"), "{}", app.status);
        }
        // Scan 2 not aligned, half a metre away.
        let far = at(Quat::from_rotation_y(1.0), Vec3::new(500.0, 0.0, 300.0));
        app.passes[1].meta.transform = far;
        app.passes[1].meta.alignment = AlignState::Unaligned;
        app.selection = Some(Node::Pass(2));
        open(&mut app, Tool::MoveTurn(2));
        let h = app.hand.as_ref().unwrap();
        assert_eq!(h.from, HandStart::Centred);
        let centre = h.axes.unwrap().centre;
        let whole = |app: &ScanCraftApp, i: usize| -> Vec<scancraft_align::Oriented> { app.passes[i].surface.as_ref().unwrap().points.iter().map(|p| (Vec3::from(p.position), Vec3::Z)).collect() };
        let onto = scancraft_align::pass_axes(&scancraft_align::PassCloud { points: whole(&app, 0), ..Default::default() }).unwrap().centre;
        let pose = app.hand_pose().unwrap();
        assert!(pose.transform_point3(centre).distance(onto) < 0.5, "{:?} against {onto:?}", pose.transform_point3(centre));
        assert!(pose.rotation.dot(far.rotation).abs() > 0.9999, "not turned");
    }

    /// Item 4: with the fit off nothing calls it Good, whatever the surfaces say (Scan 2 is at its true pose).
    #[test]
    fn an_unfitted_placement_is_never_good() {
        let (mut app, _) = two_scans(at(Quat::IDENTITY, Vec3::new(20.0, 0.0, 0.0)));
        open(&mut app, Tool::MoveTurn(2));
        let h = app.hand.as_mut().unwrap();
        (h.fit, h.move_mm) = (false, [-20.0, 0.0, 0.0]);
        apply(&mut app);
        let p = app.align_preview.as_ref().unwrap();
        assert_eq!(p.alignment.quality.verdict(), Verdict::Good, "premise: the surfaces fit there");
        assert_eq!(p.verdict(), Verdict::Fair);
        assert_eq!(app.tone, Tone::Warning);
        app.accept_preview();
        let check = |app: &ScanCraftApp, when: &str| {
            let state = pass_state(app, 2);
            assert_eq!(state.doubt(), Some(BY_HAND), "{when}: {state:?}");
            assert_ne!(state.verdict(), Some(Verdict::Good), "{when}");
            let guesses = app.guesses_status().unwrap_or_default();
            assert!(guesses.contains("Scan 2 is placed by hand") && !guesses.contains("another placement"), "{when}: {guesses}");
        };
        check(&app, "after Accept");
        let mut back = reopened(&mut app, "unfitted");
        check(&back, "after reopening");
        back.settings.whole_scene = true;
        back.stage = Stage::Align;
        back.refine_all();
        finish_job(&mut back);
        assert!(back.poses_preview.is_some(), "{}", back.status);
        back.accept_poses();
        check(&back, "after Refine All");
        // The control: the same pose fitted is Good.
        let mut fitted = two_scans(at(Quat::IDENTITY, Vec3::new(20.0, 0.0, 0.0))).0;
        open(&mut fitted, Tool::MoveTurn(2));
        fitted.hand.as_mut().unwrap().move_mm = [-20.0, 0.0, 0.0];
        apply(&mut fitted);
        fitted.accept_preview();
        assert_eq!(pass_state(&reopened(&mut fitted, "fitted"), 2).verdict(), Some(Verdict::Good));
    }

    /// Item 4: a fit that looks Good from this pass but that the other pass contradicts.
    #[test]
    fn a_fit_the_other_pass_contradicts_is_not_good_after_accept() {
        let (mut app, poses) = app_with_placements();
        app.stage = Stage::Align;
        let p = app.align_preview.as_mut().unwrap();
        p.placements.clear();
        p.method = AlignMethod::ByHand;
        p.hand = Some(HandResult::Fitted { doubt: None });
        let check = p.check.as_mut().unwrap();
        check.ambiguity = None;
        check.consistency = scancraft_align::Consistency::NotChecked;
        assert_eq!(p.verdict(), Verdict::Good, "premise: not contradicted, it is Good");
        p.check.as_mut().unwrap().reverse = Quality { overlap: 0.5, rmse_mm: 0.3, visibility_conflict: 0.9, inliers: 5000, ..Quality::NONE };
        assert!(p.check.unwrap().reverse.contradicted());
        assert_eq!(p.verdict(), Verdict::Poor, "on the card");
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert!(close(&own(&app), &poses[0], 1e-3) && state.doubt() == Some(BY_HAND), "{state:?}");
        assert_eq!(state.verdict(), Some(Verdict::Poor), "accepted");
        let back = reopened(&mut app, "contradicted");
        assert_eq!((pass_state(&back, 2).verdict(), pass_state(&back, 2).doubt()), (Some(Verdict::Poor), Some(BY_HAND)), "reopened");
    }

    /// Nothing speaks against the fit but that the two scans scatter too much for one surface: the card
    /// says so, Accept is no success, and it is no "weakly held" of Align All. Refine All measures it again.
    #[test]
    fn a_doubt_over_the_faces_says_why_and_is_measured_again_by_refine_all() {
        use scancraft_align::FaceDoubt;
        for (faces, line, status) in [
            (FaceDoubt::Differ(0.41), "The scans differ by 0.4 mm where they overlap", "Aligned Scan 2; it differs by 0.4 mm where it overlaps, so it may show a different face · check it before Merge. Next: Scan 3"),
            (FaceDoubt::TooLittle, "The scans share too little surface to tell the faces apart", "Aligned Scan 2; it shares too little surface with the others to tell the faces apart · check it before Merge. Next: Scan 3"),
        ] {
            let (mut app, truth) = two_scans(Transform::default());
            let third = app.passes[1].surface.as_ref().expect("points").points.clone();
            add_fixed_pass(&mut app, 3, third, Transform::default());
            app.passes[2].meta.alignment = AlignState::Unaligned;
            open(&mut app, Tool::MoveTurn(2));
            apply(&mut app);
            let p = app.align_preview.as_mut().expect("a proposal");
            assert_eq!((p.verdict(), p.alignment.quality.faces), (Verdict::Good, None), "premise: {}", app.status);
            p.alignment.quality.faces = Some(faces);
            p.placements.clear();
            assert_eq!(p.verdict(), Verdict::Fair);
            let card = card_text(&mut app);
            assert!(card.contains(line) && !card.contains("Weakly held"), "the card gives the reason: {card}");
            app.accept_preview();
            assert_eq!((app.status.as_str(), app.tone), (status, Tone::Warning));
            app.inspector_open = true;
            app.selection = Some(Node::Pass(2));
            let card = card_text(&mut app);
            assert!(card.contains(line) && !card.contains("Weakly held"), "so does the selected pass: {card}");
            assert!(app.guesses_status().is_some_and(|g| g.starts_with("Scan 2 ") && !g.contains("held only weakly")), "{:?}", app.guesses_status());
            let mut back = reopened(&mut app, "faces");
            assert_eq!((pass_state(&back, 2).quality().unwrap().faces, pass_state(&back, 2).verdict()), (Some(faces), Some(Verdict::Fair)), "reopened");
            back.settings.whole_scene = true;
            back.stage = Stage::Align;
            back.refine_all();
            finish_job(&mut back);
            assert!(back.poses_preview.is_some(), "{}", back.status);
            back.accept_poses();
            let state = pass_state(&back, 2);
            assert!(close(&own(&back), &truth, 0.5) && state.quality().unwrap().faces.is_none() && state.verdict() == Some(Verdict::Good), "the scans show the same surface there: {state:?}");
        }
        // Where they do not, Refine All keeps the pass in doubt: the two faces of a sheet, turned over.
        let (mut app, truth) = sheet_app();
        let q = Quality { overlap: 0.6, rmse_mm: 0.2, visibility_conflict: 0.01, inliers: 5000, faces: Some(FaceDoubt::Differ(0.41)), ..Quality::NONE };
        app.passes[1].meta.transform = truth;
        app.passes[1].meta.alignment = AlignState::Aligned { method: AlignMethod::ByHand, quality: Some(q), doubt: None, check: None, wall: None };
        app.refine_all();
        finish_job(&mut app);
        assert!(app.poses_preview.is_some(), "{}", app.status);
        app.accept_poses();
        let state = pass_state(&app, 2);
        assert_eq!(state.quality().unwrap().faces, Some(FaceDoubt::TooLittle), "{state:?}");
        assert_ne!(state.verdict(), Some(Verdict::Good));
        assert_eq!(app.tone, Tone::Warning, "{}", app.status);
    }

    /// A pass that stood right, turned over by mistake: the message and the card name the place it had.
    #[test]
    fn a_flip_of_a_pass_that_stood_right_says_it_fitted_where_it_was() {
        // A flat bar seen from above: turned half round in its plane it looks nearly the same.
        let bar = |seed: u64| -> Vec<Point3D> {
            let mut rng = scancraft_align::cloud::Rng::new(seed);
            let mut out: Vec<Point3D> = Vec::new();
            for _ in 0..12_000 {
                let (x, y) = (120.0 * rng.unit() - 60.0, 44.0 * rng.unit() - 22.0);
                let (angle, slope) = (x / 4.0, 0.15 / 4.0);
                out.push(Point3D::new([x, y, 0.15 * angle.sin() + 0.03 * rng.normal()]).with_normal(Vec3::new(-slope * angle.cos(), 0.0, 1.0).normalize().to_array()));
            }
            for _ in 0..3_000 {
                let (t, z) = (rng.unit() - 0.5, -8.0 * rng.unit());
                for (n, half, along) in [(Vec3::X, 60.0, Vec3::Y * 44.0), (-Vec3::X, 60.0, Vec3::Y * 44.0), (Vec3::Y, 22.0, Vec3::X * 120.0), (-Vec3::Y, 22.0, Vec3::X * 120.0)] {
                    out.push(Point3D::new((n * half + along * t + Vec3::Z * z).to_array()).with_normal(n.to_array()));
                }
            }
            out
        };
        let mut app = app();
        app.settings.whole_scene = true;
        add_fixed_pass(&mut app, 1, bar(1), Transform::default());
        add_fixed_pass(&mut app, 2, bar(2), Transform::default());
        app.stage = Stage::Align;
        app.selection = Some(Node::Pass(2));
        open(&mut app, Tool::Flip(2));
        app.hand.as_mut().unwrap().flip_axis = 2;
        apply(&mut app);
        let p = app.align_preview.as_ref().expect("a proposal");
        assert!(matches!(p.hand, Some(HandResult::Fitted { .. })) && !close(&p.alignment.transform, &Transform::default(), 50.0), "premise: turned over, {}", app.status);
        assert_ne!(p.verdict(), Verdict::Good);
        assert!(app.status.contains("where it was") && app.tone == Tone::Warning, "{}", app.status);
        assert!(card_text(&mut app).contains("where it was"));
        // Next Placement goes back there.
        app.next_placement();
        assert!(close(&app.align_preview.as_ref().unwrap().alignment.transform, &Transform::default(), 1.0));
    }

    /// Item 5: a project written before the new key.
    #[test]
    fn a_project_without_the_by_hand_key_opens_as_before() {
        let (mut app, _) = two_scans(Transform::default());
        open(&mut app, Tool::Flip(2));
        app.hand.as_mut().unwrap().fit = false;
        apply(&mut app);
        app.accept_preview();
        let dir = temp_dir("oldkey").join("project");
        app.save_project(dir.clone());
        finish_job(&mut app);
        release(&mut app);
        let file = std::fs::read_dir(&dir).unwrap().filter_map(|e| e.ok()).map(|e| e.path()).find(|p| p.extension().is_some_and(|e| e == "scancraft")).expect("the project file");
        let text = std::fs::read_to_string(&file).unwrap();
        let mut json: serde_json::Value = serde_json::from_str(&text).unwrap();
        fn drop_key(v: &mut serde_json::Value, found: &mut usize) {
            match v {
                serde_json::Value::Object(o) => {
                    *found += usize::from(o.remove("by_hand").is_some());
                    if o.get("method").is_some_and(|m| m == "by_hand") {
                        o.insert("method".into(), "auto".into());
                    }
                    o.values_mut().for_each(|v| drop_key(v, found));
                }
                serde_json::Value::Array(a) => a.iter_mut().for_each(|v| drop_key(v, found)),
                _ => {}
            }
        }
        let mut found = 0;
        drop_key(&mut json, &mut found);
        assert_eq!(found, 1, "the doubt is saved with its key");
        std::fs::write(&file, serde_json::to_vec_pretty(&json).unwrap()).unwrap();
        let mut back = super::super::tests::app();
        back.open_project(dir);
        finish_job(&mut back);
        assert!(close(&own(&back), &own(&app), 1e-3), "{}", back.status);
        // Still a guess, only without the reason.
        let state = pass_state(&back, 2);
        assert_eq!(state.doubt(), Some(PlacementDoubt { by_hand: false, ..BY_HAND }));
        assert!(matches!(state, AlignState::Aligned { method: AlignMethod::Auto, .. }) && state.verdict() == Some(Verdict::Fair), "{state:?}");
    }

    /// Item 5: the other doubts of an older project come back as they were.
    #[test]
    fn the_doubts_of_an_older_project_open_unchanged() {
        for doubt in [AMBIGUOUS, PlacementDoubt { ratio: Some(0.8), alternative: true, ..AMBIGUOUS }, PlacementDoubt { ratio: None, weak_wall: true, ..AMBIGUOUS }] {
            let (mut app, _) = two_scans(Transform::default());
            set_doubt(&mut app, doubt);
            let dir = temp_dir("olddoubt").join("project");
            app.save_project(dir.clone());
            finish_job(&mut app);
            release(&mut app);
            let file = std::fs::read_dir(&dir).unwrap().filter_map(|e| e.ok()).map(|e| e.path()).find(|p| p.extension().is_some_and(|e| e == "scancraft")).expect("the project file");
            let text = std::fs::read_to_string(&file).unwrap();
            assert!(text.contains("\"by_hand\""), "premise: the key is there to take away");
            std::fs::write(&file, text.replace("\"by_hand\"", "\"not_known_then\"")).unwrap();
            let mut back = super::super::tests::app();
            back.open_project(dir);
            finish_job(&mut back);
            assert_eq!(pass_state(&back, 2).doubt(), Some(doubt), "{}", back.status);
            assert_ne!(pass_state(&back, 2).verdict(), Some(Verdict::Good));
        }
    }

    const AMBIGUOUS: PlacementDoubt = PlacementDoubt { ratio: Some(0.95), alternative: false, weak_wall: false, by_hand: false, contested: false, uncertain_pair: false };

    fn set_doubt(app: &mut ScanCraftApp, d: PlacementDoubt) {
        let q = Quality { overlap: 0.6, rmse_mm: 0.2, visibility_conflict: 0.01, inliers: 5000, ..Quality::NONE };
        app.passes[1].meta.alignment = AlignState::Aligned { method: AlignMethod::Auto, quality: Some(q), doubt: Some(d), check: None, wall: None };
    }

    /// Everything the Align card and the open tool's card say.
    fn card_text(app: &mut ScanCraftApp) -> String {
        frames(app, &[vec![], vec![], vec![]]).into_iter().map(|(t, _)| t + "\n").collect()
    }

    /// The panels after these frames of input: each text and its place.
    fn frames(app: &mut ScanCraftApp, input: &[Vec<egui::Event>]) -> Vec<(String, egui::Rect)> {
        fn walk(s: &egui::Shape, out: &mut Vec<(String, egui::Rect)>) {
            match s {
                egui::Shape::Text(t) => out.push((t.galley.text().to_string(), t.visual_bounding_rect())),
                egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, out)),
                _ => {}
            }
        }
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 1600.0));
        let mut text = Vec::new();
        for events in input {
            let out = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), events: events.clone(), ..Default::default() }, |ui| {
                let c = ui.ctx().clone();
                crate::ui_panels::properties(app, &c, screen);
                crate::ui_panels::inspector(app, &c, screen);
            });
            text.clear();
            out.shapes.iter().for_each(|s| walk(&s.shape, &mut text));
        }
        text
    }

    /// A click on the text `label` of a card.
    fn click(app: &mut ScanCraftApp, label: &str) {
        let texts = frames(app, &[vec![], vec![], vec![]]);
        let at = texts.iter().find(|(t, _)| t.starts_with(label)).unwrap_or_else(|| panic!("no {label} in {texts:?}")).1.center();
        let button = |pressed| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        frames(app, &[vec![], vec![], vec![egui::Event::PointerMoved(at)], vec![button(true)], vec![button(false)], vec![]]);
    }

    /// A fit that ends where the pass already was says nothing against the other placements of an
    /// ambiguous one; it does confirm a placement by hand.
    #[test]
    fn a_fit_that_moves_nothing_keeps_the_doubt_of_an_ambiguous_placement() {
        let weak = PlacementDoubt { ratio: None, weak_wall: true, ..AMBIGUOUS };
        for (doubt, after) in [(AMBIGUOUS, Some(AMBIGUOUS)), (weak, Some(weak)), (BY_HAND, None)] {
            let (mut app, _) = two_thinned_scans(Transform::default(), 3);
            set_doubt(&mut app, doubt);
            open(&mut app, Tool::MoveTurn(2));
            apply(&mut app);
            let p = app.align_preview.as_ref().expect("a proposal");
            assert_eq!(p.hand, Some(HandResult::Fitted { doubt: after }), "{}", app.status);
            assert_eq!(p.verdict() == Verdict::Good, after.is_none(), "{doubt:?}: on the card");
            assert_eq!(app.tone == Tone::Success, after.is_none(), "{}", app.status);
            app.accept_preview();
            assert_eq!(pass_state(&app, 2).doubt(), after);
            assert_eq!(pass_state(&app, 2).verdict() == Some(Verdict::Good), after.is_none(), "{doubt:?}: accepted");
        }
        // Put somewhere else and fitted there, the old doubt is gone.
        let (mut app, truth) = two_scans(at(Quat::IDENTITY, Vec3::new(20.0, 0.0, 0.0)));
        set_doubt(&mut app, AMBIGUOUS);
        open(&mut app, Tool::MoveTurn(2));
        app.hand.as_mut().unwrap().move_mm = [-18.0, 0.0, 0.0];
        apply(&mut app);
        app.accept_preview();
        assert!(close(&own(&app), &truth, 0.5) && pass_state(&app, 2).doubt().is_none(), "{:?}", pass_state(&app, 2));
        // The same for a card opened on an ambiguous proposal.
        let (mut app, _) = two_thinned_scans(Transform::default(), 3);
        let (shown, q) = (own(&app), Quality { overlap: 0.6, rmse_mm: 0.2, visibility_conflict: 0.01, inliers: 5000, ..Quality::NONE });
        let alignment = Alignment { transform: shown, quality: q };
        let (other, _) = app_with_placements();
        let check = other.align_preview.unwrap().check.unwrap();
        app.show_preview(2, AlignMethod::Auto, alignment, Some(check), vec![AlignOption { alignment, check, score_ratio: 1.0, symmetry: None }], "found".into());
        open(&mut app, Tool::MoveTurn(2));
        assert_eq!(app.hand.as_ref().unwrap().from, HandStart::Proposal);
        apply(&mut app);
        app.accept_preview();
        assert_eq!(pass_state(&app, 2).doubt().map(|d| (d.ratio, d.by_hand)), Some((Some(0.9), false)), "{}", app.status);
    }

    /// Finding 5 of the joint review: a fit that ends where a weakly held pass was must keep the
    /// weak hold (it measured nothing new), or the pass reads Good at the same pose.
    #[test]
    fn a_fit_that_ends_where_it_began_keeps_the_weak_hold() {
        let t = scancraft_ui::Tokens::get();
        let (mut app, _) = two_thinned_scans(Transform::default(), 3);
        let q = Quality { weak: true, ..Quality { overlap: 0.6, rmse_mm: 0.2, visibility_conflict: 0.01, inliers: 5000, ..Quality::NONE } };
        app.passes[1].meta.alignment = AlignState::Aligned { method: AlignMethod::AllPasses, quality: Some(q), doubt: None, check: None, wall: None };
        let before = own(&app);
        assert_eq!(pass_state(&app, 2).verdict(), Some(Verdict::Fair), "premise: weakly held is never Good");
        assert_eq!(crate::ui_panels::align_colour(pass_state(&app, 2), &t), t.warning, "premise: the dot is amber");
        open(&mut app, Tool::MoveTurn(2));
        apply(&mut app);
        let p = app.align_preview.as_ref().expect("a proposal");
        assert!(close(&p.alignment.transform, &before, 2.0), "premise: the fit ended where the pass was");
        assert!(p.alignment.quality.weak, "the fit dropped the weak hold at the same pose: {}", app.status);
        assert_eq!(p.verdict(), Verdict::Fair, "the card reads Good at the same pose");
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert!(state.quality().is_some_and(|q| q.weak), "Accept dropped the weak hold: {state:?}");
        assert_eq!(state.verdict(), Some(Verdict::Fair), "{state:?}");
        assert_eq!(crate::ui_panels::align_colour(state, &t), t.warning, "the dot turned green at the same pose");
        assert_eq!(app.tone, Tone::Warning, "{}", app.status);
        assert!(close(&own(&app), &before, 2.0), "the pass moved");
        release(&mut app);
    }

    /// align-2: a weakly held pass turned Good when the fit ended 3 mm further along the same
    /// slide, because the flag stayed only within 2 mm. Two passes that share only surfaces
    /// parallel to x (a straight prismatic bar): nothing in them says where along x the pass
    /// lies, so the fit keeps the 3 mm the user typed.
    #[test]
    fn a_weakly_held_pass_keeps_the_weak_hold_while_the_fit_slides_within_the_limits() {
        let bar = |x0: f32, x1: f32| -> Vec<Point3D> {
            let (pitch, y_half, z_top) = (0.5f32, 10.0f32, 14.0);
            let mut out: Vec<Point3D> = Vec::new();
            let mut grid = |a: f32, b: f32, na: usize, nb: usize, f: &dyn Fn(f32, f32) -> (Vec3, Vec3)| {
                for i in 0..na {
                    for j in 0..nb {
                        let (p, nrm) = f(a + i as f32 * pitch, b + j as f32 * pitch);
                        out.push(Point3D::new(p.to_array()).with_normal(nrm.to_array()));
                    }
                }
            };
            let nx = ((x1 - x0) / pitch) as usize + 1;
            let ny = (2.0 * y_half / pitch) as usize + 1;
            let nz = (z_top / pitch) as usize + 1;
            grid(x0, -y_half, nx, ny, &|x, y| (Vec3::new(x, y, z_top), Vec3::Z)); // top
            grid(x0, 0.0, nx, nz, &|x, z| (Vec3::new(x, -y_half, z), -Vec3::Y)); // front wall
            grid(x0, 0.0, nx, nz, &|x, z| (Vec3::new(x, y_half, z), Vec3::Y)); // back wall
            out
        };
        let mut app = app();
        app.settings.whole_scene = true;
        add_fixed_pass(&mut app, 1, bar(-60.0, 60.0), Transform::default());
        add_fixed_pass(&mut app, 2, bar(-35.0, 35.0), Transform::default());
        // Scan 2 is weakly held where it stands.
        let q = Quality { weak: true, ..Quality { overlap: 0.6, rmse_mm: 0.2, visibility_conflict: 0.01, inliers: 5000, ..Quality::NONE } };
        app.passes[1].meta.alignment = AlignState::Aligned { method: AlignMethod::AllPasses, quality: Some(q), doubt: None, check: None, wall: None };
        app.stage = Stage::Align;
        app.selection = Some(Node::Pass(2));
        open(&mut app, Tool::MoveTurn(2));
        let start = own(&app);
        app.hand.as_mut().unwrap().move_mm = [3.0, 0.0, 0.0];
        apply(&mut app);
        let p = app.align_preview.as_ref().expect("a proposal");
        assert_eq!(p.hand, Some(HandResult::Fitted { doubt: None }), "{}", app.status);
        assert!(!close(&p.alignment.transform, &start, 2.0), "premise: the fit ended more than 2 mm from the start");
        assert!(p.alignment.quality.weak, "the weak hold was dropped although the fit stayed within Move / Turn's limits: {}", app.status);
        assert!(app.status.contains("only Align All measures that again"), "{}", app.status);
        assert_eq!(p.verdict(), Verdict::Fair, "{}", app.status);
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert!(state.quality().is_some_and(|q| q.weak) && state.verdict() == Some(Verdict::Fair), "Accept dropped the weak hold: {state:?}");
        release(&mut app);
    }

    /// align-3, the weak half: Two Sides did not measure the pass's box, so `fit_stayed` never
    /// worked there and a weakly held pass read Good at the pose it already stood at.
    #[test]
    fn two_sides_keeps_the_weak_hold_of_a_pass_that_stood_there() {
        let (mut app, truth) = sheet_app();
        // Scan 2 stands at the pose Two Sides finds, weakly held.
        app.passes[1].meta.transform = truth;
        let q = Quality { weak: true, ..Quality { overlap: 0.6, rmse_mm: 0.2, visibility_conflict: 0.01, inliers: 5000, ..Quality::NONE } };
        app.passes[1].meta.alignment = AlignState::Aligned { method: AlignMethod::AllPasses, quality: Some(q), doubt: None, check: None, wall: None };
        open(&mut app, Tool::TwoSides(2));
        app.hand.as_mut().unwrap().wall_mm = 3.7;
        apply(&mut app);
        let p = app.align_preview.as_ref().expect("a proposal");
        assert!(close(&p.alignment.transform, &truth, 2.0), "premise: Two Sides finds the pose the pass stood at: {}", app.status);
        assert!(p.alignment.quality.weak, "the weak hold was dropped at the same pose: {}", app.status);
        assert!(app.status.contains("weakly held"), "{}", app.status);
        assert_eq!(p.verdict(), Verdict::Fair, "{}", app.status);
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert!(state.quality().is_some_and(|q| q.weak) && state.verdict() == Some(Verdict::Fair), "Accept dropped the weak hold: {state:?}");
        release(&mut app);
    }

    /// align-1: Move / Turn passed no `before` to the fit, so a pass turned half round by numbers
    /// got no rivals and could read Good on a part that looks alike both ways. The bar of
    /// `a_flip_of_a_pass_that_stood_right_says_it_fitted_where_it_was`, with a relief so shallow
    /// that the fit cannot tell the two ways round apart.
    #[test]
    fn move_turn_half_round_by_numbers_offers_where_the_pass_stood() {
        let bar = |seed: u64| -> Vec<Point3D> {
            let mut rng = scancraft_align::cloud::Rng::new(seed);
            let mut out: Vec<Point3D> = Vec::new();
            for _ in 0..12_000 {
                let (x, y) = (120.0 * rng.unit() - 60.0, 44.0 * rng.unit() - 22.0);
                let (angle, slope) = (x / 4.0, 0.08 / 4.0);
                out.push(Point3D::new([x, y, 0.08 * angle.sin() + 0.03 * rng.normal()]).with_normal(Vec3::new(-slope * angle.cos(), 0.0, 1.0).normalize().to_array()));
            }
            for _ in 0..3_000 {
                let (t, z) = (rng.unit() - 0.5, -8.0 * rng.unit());
                for (n, half, along) in [(Vec3::X, 60.0, Vec3::Y * 44.0), (-Vec3::X, 60.0, Vec3::Y * 44.0), (Vec3::Y, 22.0, Vec3::X * 120.0), (-Vec3::Y, 22.0, Vec3::X * 120.0)] {
                    out.push(Point3D::new((n * half + along * t + Vec3::Z * z).to_array()).with_normal(n.to_array()));
                }
            }
            out
        };
        let mut app = app();
        app.settings.whole_scene = true;
        add_fixed_pass(&mut app, 1, bar(1), Transform::default());
        add_fixed_pass(&mut app, 2, bar(2), Transform::default());
        app.stage = Stage::Align;
        app.selection = Some(Node::Pass(2));
        let start = own(&app);
        open(&mut app, Tool::MoveTurn(2));
        app.hand.as_mut().unwrap().turn_deg = [0.0, 0.0, 180.0];
        apply(&mut app);
        let p = app.align_preview.as_ref().expect("a proposal");
        assert_eq!(p.hand, Some(HandResult::Fitted { doubt: None }), "{}", app.status);
        assert_ne!(p.verdict(), Verdict::Good, "a half turn by numbers on a part that looks alike both ways: {}", app.status);
        assert!(p.placements.iter().any(|o| close(&o.alignment.transform, &start, 1.0)), "a placement within 1 mm of the start is offered");
        // A small turn keeps the result it had: no rival at the start, and Good.
        app.discard_preview();
        open(&mut app, Tool::MoveTurn(2));
        app.hand.as_mut().unwrap().turn_deg = [0.0, 0.0, 10.0];
        apply(&mut app);
        let p = app.align_preview.as_ref().expect("a proposal");
        assert_eq!(p.verdict(), Verdict::Good, "{}", app.status);
        assert!(!p.placements.iter().any(|o| close(&o.alignment.transform, &start, 1.0)), "the start is no rival after a small turn");
        release(&mut app);
    }

    /// A nearly square block, flipped the right way up but a quarter turn off: nothing contradicts the
    /// fit there, so the card says that another placement fits, and Next Placement shows it.
    #[test]
    fn a_flip_that_ends_a_quarter_turn_off_offers_the_other_placement() {
        let block = |shift: f32| -> Vec<Point3D> {
            let mut out = Vec::new();
            let mut add = |p: Vec3, n: Vec3| out.push(Point3D::new(p.to_array()).with_normal(n.to_array()));
            for i in 0..150 {
                for j in 0..149 {
                    let (x, y) = (-29.8 + 0.4 * i as f32 + shift, -29.6 + 0.4 * j as f32 + shift);
                    let proud = [(-20.0f32, 12.0f32), (15.0, 18.0)].iter().any(|&(a, b)| (x - a).hypot(y - b) < 4.0);
                    add(Vec3::new(x, y, if proud { 0.5 } else { 0.0 }), Vec3::Z);
                }
            }
            for i in 0..75 {
                for k in 0..37 {
                    let (t, z) = (-29.6 + 0.8 * i as f32 + shift, -0.4 - 0.8 * k as f32 + shift);
                    for (n, half, along) in [(Vec3::X, 30.0, Vec3::Y), (-Vec3::X, 30.0, Vec3::Y), (Vec3::Y, 29.7, Vec3::X), (-Vec3::Y, 29.7, Vec3::X)] {
                        add(n * half + along * t + Vec3::Z * z, n);
                    }
                }
            }
            out
        };
        let mut app = app();
        app.settings.whole_scene = true;
        add_fixed_pass(&mut app, 1, block(0.0), Transform::default());
        let hand = at(Quat::from_rotation_z(88f32.to_radians()), Vec3::new(1.0, -1.0, 0.5));
        let second = block(0.17);
        let axes = scancraft_align::pass_axes(&scancraft_align::PassCloud { points: second.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).collect(), ..Default::default() }).unwrap();
        add_fixed_pass(&mut app, 2, second, scancraft_align::half_turn(&hand, axes.axes[0], axes.centre));
        app.stage = Stage::Align;
        app.selection = Some(Node::Pass(2));
        open(&mut app, Tool::Flip(2));
        apply(&mut app);
        let p = app.align_preview.as_ref().expect("a proposal");
        assert_eq!(p.hand, Some(HandResult::Fitted { doubt: None }), "{}", app.status);
        assert_ne!(p.alignment.quality.verdict(), Verdict::Poor, "premise: a quarter turn off, and nothing contradicts it");
        assert!(!close(&p.alignment.transform, &Transform::default(), 20.0) && p.verdict() != Verdict::Good);
        // Every rival is offered, the strongest first.
        let (n, ratios) = (p.placements.len(), p.placements[1..].iter().map(|o| o.score_ratio).collect::<Vec<_>>());
        assert!(n >= 2 && ratios.windows(2).all(|w| w[0] >= w[1]) && ratios.iter().all(|r| *r >= 0.7), "{ratios:?}");
        eprintln!("{ratios:?}");
        assert!(app.status.contains("another placement fits") && app.tone == Tone::Warning, "{}", app.status);
        let text = card_text(&mut app);
        assert!(text.contains("Ambiguous · another placement fits") && text.contains(&format!("1 of {n} · nearest to yours")), "{text}");
        app.next_placement();
        let p = app.align_preview.as_ref().unwrap();
        assert!(close(&p.alignment.transform, &Transform::default(), 0.5) && p.verdict() != Verdict::Good, "{}", app.status);
        assert!(card_text(&mut app).contains("Another place that fits"));
        for _ in 1..n {
            app.next_placement();
        }
        assert_eq!(app.align_preview.as_ref().unwrap().shown, 0);
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert!(state.doubt().is_some_and(|d| !d.by_hand && d.ratio.is_some()) && state.verdict() != Some(Verdict::Good), "{state:?}");
    }

    /// How a rival's score is worded: never more than 100 %.
    #[test]
    fn a_rival_that_scores_higher_has_no_percentage() {
        use crate::project::{rival_words, share_words};
        assert_eq!([rival_words(Some(0.84)), rival_words(Some(1.0)), rival_words(Some(1.24)), rival_words(None)], ["fits almost as well (84 %)", "fits almost as well (100 %)", "fits better", "fits almost as well"]);
        assert_eq!([share_words(0.84), share_words(117.0)], ["84 %", "scores higher"]);
        assert_eq!(PlacementDoubt { ratio: Some(9.4), alternative: true, ..AMBIGUOUS }.headline(), "Alternative placement (it scores higher) · not a confident result");
    }

    /// Merge would take the pass where it was, not where the card shows it.
    #[test]
    fn merge_waits_for_an_open_card() {
        let (mut app, _) = two_scans(Transform::default());
        assert_eq!(app.merge_blocked(), None, "premise");
        open(&mut app, Tool::MoveTurn(2));
        assert_eq!(app.merge_blocked(), Some("Apply or cancel the open tool first"));
        app.merge_passes();
        assert!(app.busy.is_none() && app.merged.is_none());
        app.close_tool();
        assert_eq!(app.merge_blocked(), None);
    }

    /// The same for a fitted placement that waits for Accept or Reject, also behind a card opened
    /// on it.
    #[test]
    fn merge_waits_for_a_proposal() {
        let (mut app, _) = two_scans(Transform::default());
        open(&mut app, Tool::MoveTurn(2));
        app.hand.as_mut().unwrap().move_mm = [3.0, 0.0, 0.0];
        apply(&mut app);
        assert!(app.align_preview.is_some() && !app.hand_open(), "premise: a proposal waits, no card is open");
        let waits = Some("Accept or reject the proposed alignment first");
        assert_eq!(app.merge_blocked(), waits);
        app.merge_passes();
        assert!(app.busy.is_none() && app.merged.is_none());
        open(&mut app, Tool::MoveTurn(2));
        app.close_tool();
        assert_eq!(app.merge_blocked(), waits, "Cancel brings the proposal back");
        app.discard_preview();
        assert_eq!(app.merge_blocked(), None);
    }

    /// The hint of a card goes with the card; any other message stays.
    #[test]
    fn the_hint_of_a_card_ends_with_it() {
        for (tool, hint) in [(Tool::Flip(2), FLIP_HINT), (Tool::MoveTurn(2), MOVE_HINT)] {
            // Closed with Cancel, and by a tool that replaces it.
            for replace in [false, true] {
                let (mut app, _) = two_scans(Transform::default());
                open(&mut app, tool);
                assert_eq!(app.status, hint);
                if replace {
                    app.open_tool(Tool::SaveProject);
                } else {
                    app.close_tool();
                }
                assert_eq!(app.status, "Ready", "{tool:?}, replaced: {replace}");
            }
            let (mut app, _) = two_scans(Transform::default());
            open(&mut app, tool);
            app.say(Tone::Warning, "Something else");
            app.close_tool();
            assert_eq!((app.status.as_str(), app.tone), ("Something else", Tone::Warning));
            open(&mut app, tool);
            app.status = format!("{hint} · a note");
            app.close_tool();
            assert_eq!(app.status, "a note");
        }
    }

    /// The fit uses the numbers it was started with, so the card cannot be changed under it.
    #[test]
    fn a_card_cannot_be_changed_while_its_fit_runs() {
        let (mut app, _) = two_thinned_scans(Transform::default(), 6);
        open(&mut app, Tool::Flip(2));
        let axis = |app: &ScanCraftApp| app.hand.as_ref().map(|h| h.flip_axis);
        click(&mut app, "Short axis");
        assert_eq!(axis(&app), Some(2), "premise: the click picks the axis");
        app.run_tool(Tool::Flip(2));
        assert!(app.busy.is_some());
        click(&mut app, "Long axis");
        assert_eq!(axis(&app), Some(2));
        finish_job(&mut app);
    }

    /// With the proposal it was opened on behind it, a card is what stands in the way of another
    /// pass: there is no Accept or Reject to press.
    #[test]
    fn another_pass_waits_for_the_card_not_for_the_proposal_behind_it() {
        let (mut app, _) = app_with_placements();
        app.settings.whole_scene = true;
        app.stage = Stage::Align;
        let third = app.passes[0].surface.as_ref().unwrap().points.clone();
        add_fixed_pass(&mut app, 3, third, Transform::default());
        assert_eq!(app.hand_blocked(Some(3)), Some("Accept or reject the proposed alignment first"));
        app.selection = Some(Node::Pass(2));
        open(&mut app, Tool::Flip(2));
        assert_eq!(app.hand_blocked(Some(3)), Some("Apply or cancel the open tool first"));
        assert_eq!(app.hand_blocked(Some(2)), None);
    }

    /// A pass without enough points: the job says why, and the card does not go on measuring.
    #[test]
    fn a_pass_that_cannot_be_measured_says_so() {
        for tool in [Tool::Flip(2), Tool::MoveTurn(2)] {
            let (mut app, _) = two_scans(Transform::default());
            app.open_tool(tool);
            assert!(!card_text(&mut app).contains("could not be measured"), "still measuring");
            finish_job(&mut app);
            app.hand.as_mut().unwrap().axes = None;
            let text = card_text(&mut app);
            assert!(text.contains("could not be measured") && !text.contains("Working out") && !text.contains("Measuring"), "{text}");
        }
    }

    /// The arrow keys move the pass, but not while a field has the keyboard.
    #[test]
    fn the_arrow_keys_leave_a_field_its_keys() {
        for in_field in [false, true] {
            let (mut app, _) = two_scans(Transform::default());
            open(&mut app, Tool::MoveTurn(2));
            let ctx = egui::Context::default();
            let mut text = String::from("12");
            for (k, shift) in [(egui::Key::A, false), (egui::Key::ArrowRight, false), (egui::Key::ArrowRight, true), (egui::Key::PageUp, false)] {
                let modifiers = egui::Modifiers { shift, ..Default::default() };
                let events = vec![egui::Event::ModifiersChanged(modifiers), egui::Event::Key { key: k, physical_key: None, pressed: true, repeat: false, modifiers }];
                let _ = crate::test_frame::run_ui(&ctx, egui::RawInput { events, ..Default::default() }, |ui| {
                    let field = ui.text_edit_singleline(&mut text);
                    if in_field {
                        field.request_focus();
                    }
                    let c = ui.ctx().clone();
                    arrow_keys(&mut app, &c);
                });
            }
            let moved = app.hand.as_ref().unwrap().move_mm;
            if in_field {
                assert_eq!(moved, [0.0; 3]);
            } else {
                let [(right, a), _, (near, b)] = arrow_axes(&app.camera.view_matrix());
                let mut expected = [0.0; 3];
                (expected[right], expected[near]) = (11.0 * a, b);
                assert_eq!(moved, expected, "1 mm and 10 mm to the right, 1 mm towards the viewer");
            }
        }
    }

    /// Item 6: whatever closes or hides the card, the live preview is never accepted.
    #[test]
    fn a_draft_is_never_accepted() {
        let ways: [(&str, fn(&mut ScanCraftApp)); 5] = [
            ("the card open", |_| {}),
            ("Clean and back", |app| {
                app.stage = Stage::Clean;
                app.tool = None;
                app.sync_hand();
                app.stage = Stage::Align;
            }),
            ("another stage", |app| app.stage = Stage::Clean),
            ("Save Project open", |app| app.open_tool(Tool::SaveProject)),
            ("the tool cleared", |app| app.tool = None),
        ];
        for (name, way) in ways {
            let (mut app, _) = two_scans(Transform::default());
            open(&mut app, Tool::Flip(2));
            assert!(app.align_preview.is_some(), "premise: a draft is shown");
            let before = own(&app);
            way(&mut app);
            app.accept_preview();
            assert!(own(&app) == before && pass_state(&app, 2).doubt().is_none(), "{name}: the draft was accepted");
            assert!(app.history.undo_label().is_none(), "{name}: nothing was recorded");
            if name != "the card open" {
                assert!(app.align_preview.is_none() && app.hand.is_none(), "{name}: the draft stayed");
            }
        }
    }

    /// Item 6 with a proposal behind the card: that one may come back, the draft is never accepted.
    #[test]
    fn a_draft_over_a_proposal_is_never_accepted() {
        let ways: [(&str, fn(&mut ScanCraftApp)); 7] = [
            ("the card open", |_| {}),
            ("another tab and back", |app| {
                app.new_tab();
                app.switch_tab(0);
            }),
            ("Clean and back", |app| {
                app.stage = Stage::Clean;
                app.tool = None;
                app.sync_hand();
                app.stage = Stage::Align;
            }),
            ("Save Project open", |app| app.open_tool(Tool::SaveProject)),
            ("the tool cleared", |app| app.tool = None),
            ("undo", |app| app.undo()),
            ("undo and redo", |app| {
                app.undo();
                app.redo();
            }),
        ];
        for (name, way) in ways {
            let (mut app, poses) = app_with_placements();
            app.settings.whole_scene = true;
            app.stage = Stage::Align;
            app.rename_pass(2, "Back");
            app.next_placement();
            app.selection = Some(Node::Pass(2));
            open(&mut app, Tool::Flip(2));
            let (before, draft) = (own(&app), app.hand_pose().expect("measured"));
            assert!(!close(&draft, &poses[1], 5.0) && shown_at(&app, &draft), "premise: the draft is shown");
            way(&mut app);
            app.accept_preview();
            let now = own(&app);
            assert!(!close(&now, &draft, 1.0), "{name}: the draft was accepted");
            assert!(now == before || close(&now, &poses[1], 1e-3), "{name}: neither where it was nor the proposal");
            if name == "the card open" || name == "another tab and back" {
                assert!(now == before && app.hand_open(), "{name}: the card is still open");
            }
        }
    }

    /// Item 7.
    #[test]
    fn an_open_card_does_not_outlive_what_it_was_opened_for() {
        // Undo.
        let (mut app, _) = two_scans(Transform::default());
        app.rename_pass(2, "Back");
        open(&mut app, Tool::MoveTurn(2));
        app.undo();
        assert!(app.hand.is_none() && app.align_preview.is_none() && app.tool.is_none(), "after undo");
        // Deleting the pass, and the one it fits against.
        for gone in [2, 1] {
            let (mut app, _) = two_scans(Transform::default());
            open(&mut app, Tool::TwoSides(2));
            app.delete_pass(gone);
            assert!(app.hand.is_none() && !app.hand_open() && app.tool.is_none(), "after deleting Scan {gone}");
        }
        // A move of the project frame. Auto Orient itself waits.
        let (mut app, _) = two_scans(Transform::default());
        open(&mut app, Tool::Flip(2));
        assert_eq!(app.orient_blocked(), Some("Apply or cancel the open tool first"));
        assert_eq!(app.align_all_blocked(), Some("Apply or cancel the open tool first"));
        app.move_project_frame(at(Quat::from_rotation_z(0.4), Vec3::ZERO), "Move");
        assert!(app.hand.is_none() && app.align_preview.is_none() && app.tool.is_none(), "after a frame move");
        // A tab keeps its own.
        let (mut app, _) = two_scans(Transform::default());
        open(&mut app, Tool::MoveTurn(2));
        app.hand.as_mut().unwrap().move_mm = [7.0, 0.0, 0.0];
        app.new_tab();
        assert!(app.hand.is_none() && app.align_preview.is_none(), "the new tab has none");
        app.switch_tab(0);
        assert_eq!(app.hand.as_ref().map(|h| h.move_mm), Some([7.0, 0.0, 0.0]));
        app.refresh_hand();
        assert!(app.align_preview.is_some() && app.tool == Some(Tool::MoveTurn(2)));
    }

    /// Item 8.
    #[test]
    fn a_failed_fit_keeps_the_card_and_its_numbers() {
        let (mut app, _) = two_scans(Transform::default());
        open(&mut app, Tool::MoveTurn(2));
        app.hand.as_mut().unwrap().move_mm = [3.0, 2.0, 1.0];
        // Scan 1 has lost its points meanwhile.
        let few: Vec<Point3D> = app.passes[0].surface.as_ref().unwrap().points[..20].to_vec();
        app.passes[0].surface = Some(Arc::new(PointCloud::from_points(few)));
        apply(&mut app);
        assert_eq!(app.tone, Tone::Error, "{}", app.status);
        assert_eq!(app.tool, Some(Tool::MoveTurn(2)));
        assert_eq!(app.hand.as_ref().map(|h| h.move_mm), Some([3.0, 2.0, 1.0]));
        assert!(app.align_preview.as_ref().is_some_and(|p| p.hand == Some(HandResult::Draft)), "the live preview stays");
    }

    /// Item 9: right on the screen is right in the view, for any camera.
    #[test]
    fn the_arrow_keys_move_along_the_axis_nearest_to_the_screen() {
        let view = |eye: Vec3, up: Vec3| glam::Mat4::look_at_rh(eye, Vec3::ZERO, up);
        // From the front (-Y), the back, the right, and straight down with +Y up.
        assert_eq!(arrow_axes(&view(-Vec3::Y * 300.0, Vec3::Z)), [(0, 1.0), (2, 1.0), (1, -1.0)]);
        assert_eq!(arrow_axes(&view(Vec3::Y * 300.0, Vec3::Z)), [(0, -1.0), (2, 1.0), (1, 1.0)]);
        assert_eq!(arrow_axes(&view(Vec3::X * 300.0, Vec3::Z)), [(1, 1.0), (2, 1.0), (0, 1.0)]);
        assert_eq!(arrow_axes(&view(Vec3::Z * 300.0, Vec3::Y)), [(0, 1.0), (1, 1.0), (2, 1.0)]);
        assert_eq!(arrow_axes(&view(-Vec3::Z * 300.0, Vec3::Y)), [(0, -1.0), (1, 1.0), (2, -1.0)]);
        for (x, y, z) in [(200.0, -250.0, 120.0), (-90.0, -30.0, 280.0), (150.0, 151.0, 149.0)] {
            let v = view(Vec3::new(x, y, z), Vec3::Z);
            let axes = arrow_axes(&v);
            let mut used: Vec<usize> = axes.iter().map(|a| a.0).collect();
            used.sort();
            assert_eq!(used, [0, 1, 2], "each key has an axis of its own");
            for (k, (axis, sign)) in axes.iter().enumerate() {
                let moved = v.transform_vector3([Vec3::X, Vec3::Y, Vec3::Z][*axis] * *sign);
                assert!(moved[k] >= 0.0, "key {k} moves the pass the other way");
            }
        }
        // Through the app: the step goes into the field of that axis, turning when chosen.
        let (mut app, _) = two_scans(Transform::default());
        open(&mut app, Tool::MoveTurn(2));
        let [(right, sign), _, _] = arrow_axes(&app.camera.view_matrix());
        app.hand_key(0, arrow_step(false));
        app.hand_key(0, arrow_step(true));
        assert!((app.hand.as_ref().unwrap().move_mm[right] - 11.0 * sign).abs() < 1e-5, "1 mm, with Shift 10");
        app.hand.as_mut().unwrap().keys_turn = true;
        app.hand_key(0, -1.0);
        let h = app.hand.as_ref().unwrap();
        assert!((h.turn_deg[right] + sign).abs() < 1e-5 && (h.move_mm[right] - 11.0 * sign).abs() < 1e-5);
    }

    /// Item 10: the `--auto` steps, through the script.
    #[test]
    fn the_script_steps_place_a_pass_by_hand() {
        let run = |app: &mut ScanCraftApp, steps: &str| {
            let ctx = egui::Context::default();
            let mut script = crate::dev::Script::new(steps);
            let t0 = Instant::now();
            while script.active() && t0.elapsed() < Duration::from_secs(600) {
                script.skip_cooldown();
                script.tick(app, &ctx);
                app.poll_jobs();
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(!script.active(), "the script hangs: {}", app.status);
            finish_job(app);
        };
        let (mut app, _) = two_scans(Transform::default());
        let before = own(&app);
        run(&mut app, "tool:flip,flipaxis:short,handfit:off");
        let h = app.hand.as_ref().expect("open");
        assert_eq!((app.tool, h.flip_axis, h.fit), (Some(Tool::Flip(2)), 2, false));
        run(&mut app, "toolapply");
        assert_eq!(app.align_preview.as_ref().and_then(|p| p.hand), Some(HandResult::Placed), "{}", app.status);
        run(&mut app, "reject");
        assert!(app.align_preview.is_none() && own(&app) == before);
        run(&mut app, "tool:moveturn,moveby:1,-2,3.5,turnby:0,10,-5,handfit:off");
        let h = app.hand.as_ref().expect("open");
        assert_eq!((h.move_mm, h.turn_deg, h.fit), ([1.0, -2.0, 3.5], [0.0, 10.0, -5.0], false));
        run(&mut app, "toolapply,accept");
        assert!(own(&app) != before && pass_state(&app, 2).doubt() == Some(BY_HAND), "{}", app.status);
        run(&mut app, "tool:twosides,wallonto:1,wallrange:1.5,2.5");
        let h = app.hand.as_ref().expect("open");
        assert_eq!((h.onto, h.wall()), (Some(1), WallThickness::Between(1.5, 2.5)));
        run(&mut app, "wallmm:3.2");
        assert_eq!(app.hand.as_ref().unwrap().wall(), WallThickness::About(3.2));
        run(&mut app, "closetool");
        assert!(app.hand.is_none() && app.align_preview.is_none());
    }

    /// Item 11: each card draws, open and before its pass was measured.
    #[test]
    fn the_cards_draw_headless() {
        for tool in [Tool::Flip(2), Tool::MoveTurn(2), Tool::TwoSides(2)] {
            let (mut app, _) = two_scans(Transform::default());
            app.open_tool(tool);
            for measured in [false, true] {
                if measured {
                    finish_job(&mut app);
                    app.refresh_hand();
                }
                let ctx = egui::Context::default();
                scancraft_ui::fonts::install(&ctx);
                let width = crate::ui_panels::PROPERTIES_WIDTH - 26.0;
                let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(width + 80.0, 1600.0));
                let out = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
                    ui.set_width(width);
                    scancraft_ui::kit::scope(ui, |ui| crate::ui_panels::tool_form_for_test(&mut app, ui, tool));
                    assert!(ui.min_rect().width() <= width + 1.0, "{tool:?} is {} wide in {width}", ui.min_rect().width());
                });
                assert!(out.shapes.len() > 3, "{tool:?} measured {measured}: {} shapes", out.shapes.len());
            }
        }
    }

    /// How long the live preview takes for a pass of 680 000 points, thinned and whole.
    /// `cargo test --release -p scancraft -- --ignored --nocapture live_preview_rebuild`
    #[test]
    #[ignore = "a measurement"]
    fn live_preview_rebuild_time() {
        let mut app = app();
        let mut rng = scancraft_align::cloud::Rng::new(1);
        let cloud: Vec<Point3D> = (0..680_000).map(|_| Point3D::new([100.0 * rng.unit(), 80.0 * rng.unit(), 30.0 * rng.unit()]).with_normal([0.0, 0.0, 1.0])).collect();
        add_fixed_pass(&mut app, 1, cloud[..1000].to_vec(), Transform::default());
        add_fixed_pass(&mut app, 2, cloud, Transform::default());
        for every in [1, 680_000usize.div_ceil(DRAFT_POINTS)] {
            let mut ms: Vec<f32> = (0..15)
                .map(|i| {
                    let t = Instant::now();
                    let layer = app.placed_layer(2, &at(Quat::from_rotation_z(0.01 * i as f32), Vec3::ZERO), every).unwrap();
                    assert!(layer.len() * every >= 680_000);
                    t.elapsed().as_secs_f32() * 1000.0
                })
                .collect();
            ms.sort_by(f32::total_cmp);
            eprintln!("every {every}: median {:.1} ms, slowest {:.1} ms", ms[7], ms[14]);
        }
    }
}
