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

use super::project_ops::{pass_input, placed, project_model};
use super::*;

/// How a proposal came from a hand tool ([`AlignPreview::hand`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HandResult {
    /// The live preview of an open card: never accepted.
    Draft,
    /// Where the user put the pass; no fit holds it there.
    Placed,
    /// Fitted from where the user put it.
    Fitted,
    /// Fitted as the other side of a wall; `weak`: a guess (little evidence for the wall, or
    /// the scans fit another thickness than the one typed).
    Wall { weak: bool },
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
fn hand_check(c: &Candidate, object_only: bool, ambiguity: Option<AlignAmbiguity>) -> AlignCheck {
    AlignCheck { reverse: c.reverse, agreement: None, consistency: scancraft_align::Consistency::NotChecked, reverse_check: None, consistent: false, runs: 0, agreeing: 0, object_only, ambiguity, through_wall: c.through_wall }
}

/// The job behind Apply of Flip and Move / Turn.
fn fit_job(name: &str, source: &scancraft_align::PassCloud, target: &scancraft_align::PassCloud, start: &Transform, before: Option<&Transform>, fit: bool) -> Result<(HandResult, Candidate, String), String> {
    let t0 = Instant::now();
    let config = if before.is_some() { HandFitConfig::flipped() } else { HandFitConfig::moved() };
    let failed = |e: scancraft_align::AlignError| format!("Could not place {name}: {e}");
    if !fit {
        let c = scancraft_align::measure_placement(source, target, start, &config).map_err(failed)?;
        return Ok((HandResult::Placed, c, format!("{name} is where you put it, not fitted · check it, then Accept")));
    }
    let r = scancraft_align::fit_from(source, target, start, before, &config).map_err(failed)?;
    if let Some(c) = r.fitted {
        let moved = r.moved.map(|m| format!(", {:.1}° and {:.1} mm from there", m.rotation_deg, m.offset_mm)).unwrap_or_default();
        return Ok((HandResult::Fitted, c, format!("Fitted {name} from where you put it in {:.1} s{moved} · check it, then Accept", t0.elapsed().as_secs_f32())));
    }
    let why = match r.outcome {
        HandOutcome::LeftPlacement(LeftBecause::SlidBack) => format!("The fit slid back to the old placement, so {name} stays where you put it"),
        HandOutcome::LeftPlacement(LeftBecause::TooFar) => format!("The fit moved too far from where you put {name}, so it stays there"),
        _ => format!("No surface near there holds {name}, so it stays where you put it"),
    };
    Ok((HandResult::Placed, r.hand, format!("{why} · check it, then Accept")))
}

/// The job behind Apply of Two Sides.
fn two_sides_job(name: &str, source: &scancraft_align::PassCloud, target: &scancraft_align::PassCloud, wall: WallThickness, object_only: bool) -> Result<(HandResult, Vec<AlignOption>, String), String> {
    let t0 = Instant::now();
    let r = scancraft_align::align_two_sides(source, target, wall, &TwoSidesConfig::default()).map_err(|e| format!("Could not place {name} as the other side of a wall: {e}. Try another thickness, or Point Pairs."))?;
    let ambiguity = r.ambiguity.map(|a| AlignAmbiguity { ratio: a.ratio, rival: a.rival.alignment, agreement: a.agreement });
    let option = |c: &Candidate, score_ratio: f32| AlignOption { alignment: c.alignment, check: hand_check(c, object_only, ambiguity), score_ratio, symmetry: None };
    let mut placements = vec![option(&r.best, 1.0)];
    placements.extend(r.ambiguity.map(|a| option(&a.rival, a.ratio)));
    let thickness = r.wall().thickness_mm;
    let mut message = format!("Placed {name} as the other side of a {thickness:.1} mm wall in {:.1} s", t0.elapsed().as_secs_f32());
    if let Some(better) = r.better_thickness() {
        let (from, to) = wall.search().1;
        message.push_str(&if (better - r.fitted_mm).abs() > 0.1 {
            format!(", but the scans fit {better:.1} mm better")
        } else if thickness < from - 0.1 || thickness > to + 0.1 {
            ", not the thickness you gave".to_string()
        } else {
            ", at the end of the thickness you gave".to_string()
        });
        message.push_str(": a guess");
    } else if r.ambiguity.is_some() {
        message.push_str(", but another placement fits almost as well");
    } else if r.weak() {
        message.push_str(" on weak evidence: a guess");
    }
    message.push_str(" · check it, then Accept");
    Ok((HandResult::Wall { weak: r.weak() }, placements, message))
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
        (other || self.poses_preview.is_some() || self.orient_preview.is_some()).then_some("Accept or reject the proposed alignment first")
    }

    /// Why a command that starts an alignment of its own has to wait: a hand tool's card is open,
    /// or a proposal waits for a decision.
    pub fn proposal_blocks(&self) -> Option<&'static str> {
        if self.hand_open() {
            Some("Apply or cancel the open tool first")
        } else if self.align_preview.is_some() || self.poses_preview.is_some() {
            Some("Accept or reject the proposed alignment first")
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
        // Two Sides turns about nothing: it needs the box only to put an unaligned pass somewhere.
        if from == HandStart::Centred || !matches!(tool, Tool::TwoSides(_)) {
            let targets = placed(self, Some(id));
            let whole_scene = self.settings.whole_scene;
            let name = self.pass_name(id);
            self.spawn_job(&format!("Measuring {name}"), move || {
                let axes = || -> Result<(PassAxes, Option<Vec3>), String> {
                    let few = || "The pass has too few points".to_string();
                    let own = scancraft_align::pass_axes(&pass_input(&source, &mask, whole_scene)?.points).ok_or_else(few)?;
                    let onto = if from == HandStart::Centred { Some(scancraft_align::pass_axes(&project_model(&targets, whole_scene)?.points).ok_or_else(few)?.centre) } else { None };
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
            Some(Tool::Flip(_)) => "Pick the axis to turn the pass over, then Apply",
            Some(Tool::MoveTurn(_)) => "Type or use the arrow keys to move the pass, then Apply",
            _ => "Give the wall's thickness, then Apply",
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
        let before = matches!(tool, Tool::Flip(_)).then_some(h.start);
        let two_sides = matches!(tool, Tool::TwoSides(_));
        let Some((pass_source, mask)) = self.passes.iter().find(|p| p.id == id).map(|p| (p.source(), p.mask.clone())) else { return };
        let targets = if two_sides {
            self.passes.iter().filter(|p| Some(p.id) == onto).map(|p| (p.meta.transform, p.source(), p.mask.clone())).collect()
        } else {
            placed(self, Some(id))
        };
        let name = self.pass_name(id);
        let whole_scene = self.settings.whole_scene;
        self.spawn_job(&format!("Placing {name}"), move || {
            let run = || -> Result<JobResult, String> {
                let source = pass_input(&pass_source, &mask, whole_scene)?;
                let target = project_model(&targets, whole_scene)?;
                Ok(if two_sides {
                    let (hand, placements, message) = two_sides_job(&name, &source, &target, wall, !whole_scene)?;
                    JobResult::Placed { token, hand, alignment: placements[0].alignment, check: placements[0].check, placements, message }
                } else {
                    let (hand, c, message) = fit_job(&name, &source, &target, &pose, before.as_ref(), fit)?;
                    JobResult::Placed { token, hand, alignment: c.alignment, check: hand_check(&c, !whole_scene, None), placements: Vec::new(), message }
                })
            };
            run().unwrap_or_else(JobResult::Failed)
        });
    }

    /// A placement came back from its job: the card closes and it waits for Accept / Reject.
    pub(super) fn show_hand_result(&mut self, token: u64, hand: HandResult, alignment: Alignment, check: AlignCheck, placements: Vec<AlignOption>, message: String) {
        self.sync_hand();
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

    const BY_HAND: PlacementDoubt = PlacementDoubt { ratio: None, alternative: false, weak_wall: false, by_hand: true };

    fn at(rotation: Quat, translation: Vec3) -> Transform {
        Transform { rotation, translation, ..Transform::default() }
    }

    fn points(p: &scancraft_align::PassCloud) -> Vec<Point3D> {
        p.points.iter().map(|(p, n)| Point3D::new(p.to_array()).with_normal(n.to_array())).collect()
    }

    /// Scan 1 (reference) and Scan 2 of one part, seen from two sides; Scan 2 stands `off`
    /// (project frame) from its true pose. Returns the app and the true pose.
    fn two_scans(off: Transform) -> (ScanCraftApp, Transform) {
        let part = object(1.0);
        let pose = at(Quat::from_euler(glam::EulerRot::XYZ, 0.7, 0.3, -1.1), Vec3::new(60.0, 25.0, -40.0));
        let first = pass(&part, &Transform::default(), &ring(Vec3::ZERO, 0.7, 0.0, 3.6, 5, 320.0), 0.05, 1.0, 3);
        let second = pass(&part, &pose, &ring(pose.translation, 0.6, 1.8, 5.6, 5, 320.0), 0.05, 1.0, 4);
        let mut app = app();
        app.settings.whole_scene = true;
        add_fixed_pass(&mut app, 1, points(&first), Transform::default());
        let truth = pose.inverse();
        add_fixed_pass(&mut app, 2, points(&second), scancraft_align::compose(&off, &truth));
        app.stage = Stage::Align;
        app.selection = Some(Node::Pass(2));
        (app, truth)
    }

    /// The card of `tool` open on Scan 2, its box measured.
    fn open(app: &mut ScanCraftApp, tool: Tool) {
        app.open_tool(tool);
        assert_eq!(app.tool, Some(tool), "{}", app.status);
        finish_job(app);
        app.refresh_hand();
    }

    fn apply(app: &mut ScanCraftApp) {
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
        assert_eq!(p.hand, Some(HandResult::Fitted), "{}", app.status);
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
        let (top, bottom, pose) = scancraft_align::synthetic::thin_sheet_passes(scancraft_align::synthetic::SheetKind::Dome, 3.7, 0.06, 4.0, 12);
        let mut app = app();
        app.settings.whole_scene = true;
        add_fixed_pass(&mut app, 1, points(&top), Transform::default());
        add_fixed_pass(&mut app, 2, points(&bottom), Transform::default());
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
            assert_eq!(p.hand, Some(HandResult::Wall { weak: !good }), "typed {mm}: {}", app.status);
            if !good {
                assert!(app.status.contains("not the thickness you gave: a guess") && app.tone == Tone::Warning, "{}", app.status);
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
        let onto = scancraft_align::pass_axes(&whole(&app, 0)).unwrap().centre;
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
        p.hand = Some(HandResult::Fitted);
        let check = p.check.as_mut().unwrap();
        check.ambiguity = None;
        check.consistency = scancraft_align::Consistency::NotChecked;
        assert_eq!(p.verdict(), Verdict::Good, "premise: not contradicted, it is Good");
        p.check.as_mut().unwrap().reverse = Quality { overlap: 0.5, rmse_mm: 0.3, visibility_conflict: 0.9, inliers: 5000, ..Quality::NONE };
        assert!(p.check.unwrap().reverse.contradicted());
        assert_ne!(p.verdict(), Verdict::Good);
        app.accept_preview();
        let state = pass_state(&app, 2);
        assert!(close(&own(&app), &poses[0], 1e-3) && state.doubt() == Some(BY_HAND) && state.verdict() != Some(Verdict::Good), "{state:?}");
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
        assert!(pass_state(&back, 2).doubt().is_none_or(|d| !d.by_hand));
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
