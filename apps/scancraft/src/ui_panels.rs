//! The floating browser card (left) and the properties card (right).

use eframe::egui::{self, Margin, Rect, pos2, vec2};
use scancraft_driver::{CameraControl, DeviceParam, LaserSetting};
use crate::scanner_buttons::{self, StepTarget};
use scancraft_ui::kit::{self, Button, Mark, Row, Surface};
use scancraft_ui::Tokens;

use crate::alignment::{self, EdgeKind};
use crate::app::{Capture, Proposal, ScanCraftApp};
use crate::project::{AlignState, WallDoubt};
use crate::wall_field::{through_wall_line, through_wall_lines, through_wall_tip, wall_thickness_form, WallOf};
use crate::scan_modes;
use crate::file_picker::PickPurpose;
use crate::model::{AlignCheck, ExportFormat, Node, Quality, Stage, Tool, thousands};

/// Status-dot colour of a pass's alignment: the colour of its [`AlignState::verdict`], so the dot
/// never shows the green of a confident placement where the verdict is Fair or Poor.
pub(crate) fn align_colour(state: AlignState, t: &Tokens) -> egui::Color32 {
    match state {
        AlignState::Reference => t.accent,
        AlignState::Unaligned => t.warning,
        AlignState::Aligned { .. } => match state.verdict() {
            Some(scancraft_align::Verdict::Poor) => t.error,
            Some(scancraft_align::Verdict::Fair) => t.warning,
            _ => t.agent_ok,
        },
    }
}

/// What a pass's status dot means (hovering the dot): the same verdict as the dot's colour.
pub(crate) fn align_dot_tip(state: AlignState) -> &'static str {
    match state {
        AlignState::Reference => "This pass defines the project frame: it does not move",
        AlignState::Unaligned => "Not aligned yet: Align Pass or Align All places it",
        AlignState::Aligned { .. } => match state.verdict() {
            Some(scancraft_align::Verdict::Poor) => {
                if state.check().is_some_and(|c| c.reverse.contradicted()) {
                    "Aligned, but seen from the other pass it contradicts what was measured: check it before Merge"
                } else {
                    "Aligned, but the overlap contradicts what was measured: check it before Merge"
                }
            }
            Some(scancraft_align::Verdict::Fair) => {
                if state.doubt().is_some() {
                    "Aligned, but the placement is a guess: check it before Merge"
                } else if state.quality().is_some_and(|q| q.faces.is_some()) {
                    "Aligned, but the overlap does not show the same surface in both scans: check it before Merge"
                } else if state.quality().is_some_and(|q| q.weak) {
                    "Aligned, but the overlap holds the pass weakly: check it before Merge"
                } else {
                    "Aligned, but aligning the other way round found a different fit: check it before Merge"
                }
            }
            _ => "Aligned: placed relative to the other passes",
        },
    }
}

/// The tooltip of the line about the faces ([`crate::project::face_doubt_line`]).
const FACES_TIP: &str = "Two scans of the same surface lie on each other as closely as the scanner measures. These do not, or they have too little surface in common to say. \
                         It looks like this when the front of a flat part lies on its back, and also when a scan is noisy. Check in the view that the right face is up; Flip or Point Pairs places the pass another way. \
                         Refine All measures it again.";

/// The tooltip of a "Weakly held" line.
const WEAK_TIP: &str = "The pass meets the other passes only in a narrow band (a rim), and the same surfaces fit as well millimetres along it: the overlap does not say where the pass belongs. \
                        Align All re-fitted it against the other passes and never shows it as Good. Check it in the view before Merge; if it is wrong, Point Pairs places it by hand.";

fn verdict_colour(v: scancraft_align::Verdict, t: &Tokens) -> egui::Color32 {
    match v {
        scancraft_align::Verdict::Good => t.agent_ok,
        scancraft_align::Verdict::Fair => t.warning,
        scancraft_align::Verdict::Poor => t.error,
    }
}

/// The closing advice of the doubt tips that end in it.
const DOUBT_TIP_END: &str = "Check it in the view before Merge. If it is wrong, Align Pass on this pass steps through the placements (Next Placement), or Point Pairs places it by hand. Accepting Point Pairs or an Align Pass result that is not ambiguous clears this warning; Refine All keeps it.";

/// Why a proposal is ambiguous, for its tooltip. `before`: the strongest rival is where the pass
/// was before the user flipped it, or turned it by numbers (about any axis, so not always "over").
fn ambiguity_why(before: bool) -> &'static str {
    if before {
        "The pass fits as well where it was before you turned it, so it may have been right. "
    } else {
        "The part looks the same from more than one side (a plate, a box, a repeated pattern), so the best placement is a guess between them. "
    }
}

/// The tooltip of a selected pass's "Ambiguous" line: what it means and how to decide it.
fn doubt_tip(d: crate::project::PlacementDoubt, wall: Option<&scancraft_align::ThroughWall>) -> String {
    // The user moved the pass off its measured pose: that is the doubt now, whatever the measured
    // pose was contested or placed unsurely for.
    if d.alternative {
        return format!("An alternative to the best placement was accepted for this pass (or for a pass it was placed through): a guess, however well it fits. {DOUBT_TIP_END}");
    }
    if d.contested {
        return "Another pair of scans says this pass lies elsewhere: a pair that fitted well both ways was thrown out because it contradicts where the pass was placed. \
                Check the pass in the view and place it again (Align Pass, Point Pairs or by hand); Refine All keeps this warning."
            .to_string();
    }
    if d.uncertain_pair {
        return "The pair of scans that placed this pass was itself not sure of the pose (its verdict was Uncertain), and the other passes fit it well either way. \
                Check the pass in the view and place it again (Align Pass, Point Pairs or by hand); Refine All keeps this warning."
            .to_string();
    }
    if d.by_hand {
        return "The pass is where you put it, and no fit confirms it: Fit from here was off, the fit left your placement, no surface near there holds the pass, or the other pass contradicts it. \
                Check it in the view before Merge. Flip, Move / Turn or Point Pairs with a fit that holds, or an Align Pass result that is not ambiguous, clears this warning; Refine All keeps it."
            .to_string();
    }
    let wall_doubt = crate::project::WallDoubt::of(wall);
    if d.weak_wall && matches!(wall_doubt, WallDoubt::Open | WallDoubt::Unread | WallDoubt::NotAsGiven) {
        return match wall_doubt {
            WallDoubt::Unread => {
                "The two faces of the wall belong together, but how sure the thickness is was not worked out: an older version placed the pass, or the scans show too little of both faces. \
                 The pass may lie millimetres nearer or farther than shown. Align Pass or Align All reads the thickness; or measure the wall (a caliper), type it under Wall thickness and press Place Again. \
                 Refine All keeps this warning."
            }
            WallDoubt::Open => {
                "The two faces of the wall belong together, but the part is bent too gently to tell how thick it is: the pass may lie millimetres nearer or farther than shown. \
                 Measure the wall (a caliper), type it under Wall thickness and press Place Again; that clears this warning. Refine All keeps it."
            }
            _ => {
                "With the thickness you gave the faces do not fit as closely as with the ones the scans allow. Check the reading, and that you measured the wall between these two passes. \
                 A wall that is not equally thick everywhere (a formed part is thinner on its steep sides) misleads the scans too. Another Wall thickness, or an empty field, and Place Again places the pass anew; Refine All keeps this warning."
            }
        }
        .to_string();
    }
    let what = if d.weak_wall && wall_doubt == WallDoubt::Inherited {
        "This pass hangs on a pass that was placed as the other side of a thin wall on weak evidence: where it is rests on that placement, a guess however well this pass itself fits."
    } else if d.weak_wall {
        "The pass was placed as the other side of a thin wall it shares no surface with, but on weak evidence: few of the wall thicknesses tried found this placement, or little of the passes lies on either side of the wall, or the scans fit another thickness than the one you gave, or the fit is not Good."
    } else {
        "The part looks the same from more than one side (a plate, a box, a repeated pattern): another placement fits almost as well, so this one is a guess."
    };
    format!("{what} {DOUBT_TIP_END}")
}

/// Quality read-outs of an alignment, under `verdict` (the quality's own, or one the caller
/// checked further). Wall thickness and piercing show where an inside meets an outside scan.
fn quality_rows(ui: &mut egui::Ui, q: &scancraft_align::Quality, verdict: scancraft_align::Verdict) {
    let t = Tokens::get();
    kit::row(ui, "Verdict", |ui| kit::status_line(ui, verdict.label(), verdict_colour(verdict, &t)));
    kit::row(ui, "Overlap", |ui| kit::value_text(ui, &format!("{:.0} % of the pass", q.overlap * 100.0), false));
    let rms = if q.rmse_mm.is_finite() { format!("{:.2} mm", q.rmse_mm) } else { "—".to_string() };
    kit::row(ui, "RMS error", |ui| kit::value_text(ui, &rms, false));
    if let Some(s) = q.shell.filter(|s| s.significant()) {
        let wall = if s.is_wall() { format!("{:.2} mm (spread {:.2})", s.thickness_mm(), s.iqr_mm) } else { format!("{:.1} mm, uneven (spread {:.1})", s.thickness_mm(), s.iqr_mm) };
        kit::row(ui, "Wall", |ui| kit::value_text(ui, &wall, !s.is_wall()));
        kit::row(ui, "Piercing", |ui| kit::value_text(ui, &format!("{:.1} % pokes through", s.piercing * 100.0), false));
    }
    kit::row(ui, "See-through", |ui| kit::value_text(ui, &format!("{:.1} %", q.visibility_conflict * 100.0), false));
    if q.below_support > 0.005 {
        kit::row(ui, "Under table", |ui| kit::value_text(ui, &format!("{:.1} % of the object", q.below_support * 100.0), false));
    }
    if let Some(d) = q.faces {
        ui.scope(|ui| kit::status_line(ui, &crate::project::face_doubt_line(d), t.warning)).response.on_hover_text(FACES_TIP);
    }
    if q.sliding() {
        kit::status_line(ui, &format!("May slide: the surfaces do not pin the fit down in one direction (about {:.0} mm of play)", q.slide_mm.min(999.0)), t.warning);
    }
}

/// One line on a fit under `verdict` (the fit's own, or one the caller checked further: an
/// ambiguous placement is never Good), then the measure that matters (wall or RMS).
fn quality_summary_as(q: &scancraft_align::Quality, verdict: scancraft_align::Verdict) -> String {
    let mut parts = vec![verdict.label().to_string()];
    if let Some(w) = q.wall() {
        parts.push(format!("wall {:.2} mm", w.thickness_mm()));
    }
    if q.inliers >= 100 && q.rmse_mm.is_finite() {
        parts.push(format!("RMS {:.2} mm", q.rmse_mm));
    }
    if q.sliding() {
        parts.push("may slide".into());
    }
    parts.join(" · ")
}

pub const BROWSER_WIDTH: f32 = 248.0;
pub const PROPERTIES_WIDTH: f32 = 280.0;

fn dash(v: Option<String>) -> String {
    v.unwrap_or_else(|| "—".to_string())
}

/// The Align card's "Both ways" value: how the direction check came out, with the numbers that
/// decided it. A seeded reverse ICP confirmed the fit although the unseeded runs the other way
/// round disagreed, so the check's own numbers are shown then: `agreement` holds the disagreeing
/// unseeded runs and would contradict the "Yes".
pub(crate) fn both_ways_text(c: &AlignCheck) -> String {
    if c.consistency == scancraft_align::Consistency::ReverseIcp {
        return match c.reverse_check {
            Some(a) => format!("Yes · confirmed by a fit from the other pass, {:.1}°, {:.1} mm", a.rotation_deg, a.offset_mm),
            None => "Yes · confirmed by a fit from the other pass".to_string(),
        };
    }
    match c.agreement {
        Some(a) if c.consistent => format!("Yes · {:.1}°, {:.1} mm apart", a.rotation_deg, a.offset_mm),
        Some(a) => format!("No · {:.0}°, {:.0} mm apart", a.rotation_deg, a.offset_mm),
        None => "Not found the other way".to_string(),
    }
}

/// The Align All note about how the pair came out the other way round, when there is one. On a
/// reverse-ICP edge the unseeded `agreement` disagrees by construction, so the seeded check's
/// numbers are shown instead.
pub(crate) fn other_way_note(e: &alignment::EdgeReport) -> Option<String> {
    if !matches!(e.kind, EdgeKind::Placed | EdgeKind::Confirmed) {
        return None;
    }
    if e.consistency == scancraft_align::Consistency::ReverseIcp {
        return e.reverse_check.map(|a| format!("Confirmed by a fit from the other pass: {:.1}°, {:.1} mm apart", a.rotation_deg, a.offset_mm));
    }
    e.agreement.map(|a| format!("The other way round: {:.1}°, {:.1} mm apart", a.rotation_deg, a.offset_mm))
}

/// The browser: session tree of scanner, passes and results (`browser::browser`).
pub fn browser(app: &mut ScanCraftApp, ctx: &egui::Context, bounds: Rect) -> Rect {
    let width = bounds.width().max(BROWSER_WIDTH);
    let t = Tokens::get();
    let frame = kit::frame(Surface::Panel).inner_margin(kit::CARD_INSET as i8);
    let inner_w = width - 2.0 * (kit::CARD_INSET + 1.0);
    let max_h = (bounds.height() - 2.0 * (kit::CARD_INSET + 1.0)).max(60.0);
    let resp = egui::Area::new(egui::Id::new("browser_card")).fixed_pos(bounds.min).order(egui::Order::Middle).show(ctx, |ui| {
        frame.show(ui, |ui| {
            ui.set_width(inner_w);
            ui.set_max_height(max_h);
            ui.spacing_mut().item_spacing.y = 0.0;
            let count = format!("{} points", thousands(app.total_points()));
            kit::browser_header(ui, "Browser", &count);
            ui.add_space(t.space_3);
            egui::ScrollArea::vertical().auto_shrink([false, true]).max_height(max_h - kit::HEADER_H - t.space_3).show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                tree(app, ui);
            });
        });
    });
    resp.response.rect
}

/// The Browser while a capture runs: one line at the top left, "Browser · N passes" and a Peek
/// toggle that opens the full list as an overlay (`ScanCraftApp::browser_peek`). The full list
/// comes back by itself when the capture ends. Returns the chip's rectangle.
pub fn browser_chip(app: &mut ScanCraftApp, ctx: &egui::Context, pos: egui::Pos2) -> Rect {
    let t = Tokens::get();
    let frame = kit::frame(Surface::Panel).inner_margin(kit::CARD_INSET as i8);
    let inner_w = BROWSER_WIDTH - 2.0 * (kit::CARD_INSET + 1.0);
    let inner_h = crate::ui_viewport::BROWSER_CHIP_H - 2.0 * (kit::CARD_INSET + 1.0);
    let count = app.passes.len();
    let label = format!("Browser · {count} {}", if count == 1 { "pass" } else { "passes" });
    let tip = format!("{label} · {} points\nThe full list comes back when the capture stops; Peek shows it over the 3D view meanwhile.", thousands(app.total_points()));
    let resp = egui::Area::new(egui::Id::new("browser_chip")).fixed_pos(pos).order(egui::Order::Middle).show(ctx, |ui| {
        frame.show(ui, |ui| {
            ui.spacing_mut().item_spacing = egui::vec2(0.0, 0.0);
            let (row, resp) = ui.allocate_exact_size(egui::vec2(inner_w, inner_h), egui::Sense::hover());
            ui.painter().text(egui::pos2(row.left() + t.space_6, row.center().y), egui::Align2::LEFT_CENTER, label.clone(), scancraft_ui::fonts::semibold(t.font_label), t.text);
            let peek = Rect::from_min_max(egui::pos2(row.right() - 52.0, row.top()), row.right_bottom());
            let hit = ui.interact(peek, ui.id().with("browser_peek"), egui::Sense::click());
            let on = app.browser_peek;
            ui.painter().rect(peek, t.control_radius, if on { t.selected_bg } else if hit.hovered() { t.hover } else { t.control_fill }, egui::Stroke::new(1.0, t.control_border), egui::StrokeKind::Inside);
            ui.painter().text(peek.center(), egui::Align2::CENTER_CENTER, if on { "Hide" } else { "Peek" }, scancraft_ui::fonts::medium(t.font_label), if on { t.selected_ink } else { t.text });
            if hit.on_hover_text(if on { "Hide the pass list" } else { "Show the pass list over the 3D view" }).clicked() {
                app.browser_peek = !app.browser_peek;
            }
            resp.on_hover_text(&tip);
        });
    });
    resp.response.rect
}

fn tree(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let sel = app.selection;
    let branch = |inside: bool| if inside { Mark::Branch } else { Mark::None };

    // Scanner.
    let (device_label, device_status, device_tip) = match &app.connection {
        Some(c) => (c.info.model.clone(), Some(t.agent_ok), format!("{} · {}", c.info.active_transport.description(), c.info.serial_number)),
        None if app.connecting => ("Connecting…".to_string(), Some(t.agent_busy), "Connecting".to_string()),
        None => ("No scanner".to_string(), None, "Not connected".to_string()),
    };
    let live = match app.capture {
        Capture::Running => "recording",
        Capture::Paused => "paused",
        Capture::Starting => "starting",
        Capture::Stopping => "stopping",
        Capture::Idle if app.previewing => "preview",
        Capture::Idle => "",
    };
    let r = kit::tree_row(
        ui,
        egui::Id::new("row_device"),
        &Row {
            depth: 0,
            icon: "camera",
            label: &device_label,
            selected: sel == Some(Node::Device),
            dim: app.connection.is_none(),
            status: device_status,
            status_tip: Some(match (&app.connection, app.connecting) {
                (Some(_), _) => "Connected to the scanner",
                (None, true) => "Connecting to the scanner…",
                (None, false) => "No scanner is connected",
            }),
            count: live,
            tip: Some(&device_tip),
            mark: if sel == Some(Node::Device) { Mark::Here } else { Mark::None },
            ..Default::default()
        },
    );
    if r.clicked {
        app.selection = Some(Node::Device);
        if app.connection.is_none() {
            app.stage = Stage::Connect;
        }
    }

    // Scan passes.
    let open = app.folded("passes", true);
    let pass_count = app.passes.len().to_string();
    let in_passes = matches!(sel, Some(Node::Pass(_) | Node::Frame(..)));
    let r = kit::tree_row(
        ui,
        egui::Id::new("row_passes"),
        &Row { depth: 0, fold: Some(open), eye: Some(app.passes.iter().any(|p| p.layer.visible)), icon: "folder", label: "Scan passes", count: &pass_count, mark: branch(in_passes), dim: app.passes.is_empty(), ..Default::default() },
    );
    if r.fold || r.double {
        app.folds.insert("passes".into(), !open);
    }
    if r.eye {
        let any = app.passes.iter().any(|p| p.layer.visible);
        for p in &mut app.passes {
            p.layer.visible = !any;
        }
    }
    if open {
        if app.passes.is_empty() {
            empty_row(ui, "No passes yet");
        }
        let limits = scancraft_slam::TrackerConfig::default();
        let can_frames = app.can_edit_frames();
        let mut actions: Vec<BrowserAction> = Vec::new();
        for p in &app.passes {
            let imported = p.meta.origin.is_imported();
            // Imported passes say so where the point count would be (the name needs the room).
            let count = if imported { "imported".to_string() } else { thousands(p.layer.len()) };
            let recording = app.active_pass == Some(p.id) && app.capture == Capture::Running;
            let pass_key = format!("pass:{}", p.id);
            // A fixed surface has no frames to list.
            let pass_open = !p.is_fixed() && app.folded(&pass_key, false);
            let left_out = format!("{}{}", if p.is_cleaned() { " · cleaned" } else { "" }, if p.meta.included { "" } else { " · left out of Merge" });
            let tip = if p.is_fixed() {
                format!("{} · {}{left_out}\n{} points · a fixed surface: no frames, not continued", p.meta.alignment.label(), p.meta.origin.label(), thousands(p.layer.len()))
            } else {
                format!(
                    "{} · {}{left_out}{}\n{} frames captured · {} keyframes stored{}",
                    p.meta.alignment.label(),
                    crate::scan_modes::summary(&p.meta.scan_config, app.modes(), app.pass_has_colour(&p.meta.scan_config)),
                    if imported { format!("\n{}", p.meta.origin.label()) } else { String::new() },
                    p.frames,
                    p.shown_frames().count(),
                    if app.mixed_settings(p.id).is_some() { "\nMixed settings: sessions of this pass differ" } else { "" }
                )
            };
            let frame_selected = matches!(sel, Some(Node::Frame(id, _)) if id == p.id);
            let r = kit::tree_row(
                ui,
                egui::Id::new(("row_pass", p.id)),
                &Row {
                    depth: 1,
                    fold: (!p.is_fixed()).then_some(pass_open),
                    eye: Some(p.layer.visible),
                    icon: if imported { "import" } else { "capture" },
                    label: &p.name,
                    count: &count,
                    selected: sel == Some(Node::Pass(p.id)),
                    dim: !p.layer.visible,
                    status: Some(if recording { t.error } else { align_colour(p.meta.alignment, &t) }),
                    status_tip: Some(if recording { "Capturing into this pass now" } else { align_dot_tip(p.meta.alignment) }),
                    mark: if sel == Some(Node::Pass(p.id)) { Mark::Here } else { branch(frame_selected) },
                    tip: Some(&tip),
                },
            );
            if r.clicked {
                actions.push(BrowserAction::Select(Node::Pass(p.id)));
            }
            if r.eye {
                actions.push(BrowserAction::TogglePass(p.id));
            }
            if r.double {
                actions.push(BrowserAction::Rename(p.id));
            }
            if r.fold {
                actions.push(BrowserAction::Fold(pass_key.clone(), !pass_open));
            }
            if let Some(resp) = r.response {
                resp.context_menu(|ui| {
                    if kit::menu_item(ui, "Rename Pass", Button::Normal, app.can_edit(), app.edit_blocked().unwrap_or("")) {
                        actions.push(BrowserAction::Rename(p.id));
                    }
                    let refusal = app.continue_refusal(p.id);
                    if kit::menu_item(ui, "Continue Pass", Button::Normal, refusal.is_none(), refusal.as_deref().unwrap_or("")) {
                        actions.push(BrowserAction::Continue(p.id));
                    }
                    let refusal = app.track_again_refusal(p.id);
                    if kit::menu_item(ui, "Track Again…", Button::Normal, refusal.is_none(), refusal.as_deref().unwrap_or("")) {
                        actions.push(BrowserAction::TrackAgain(p.id));
                    }
                    let refusal = app.check_pass_refusal(p.id);
                    if kit::menu_item(ui, "Check Pass…", Button::Normal, refusal.is_none(), refusal.as_deref().unwrap_or("")) {
                        actions.push(BrowserAction::CheckPass(p.id));
                    }
                    let reset_why = if !p.has_cleaning_to_reset() { "Not cleaned" } else { app.edit_blocked().unwrap_or("") };
                    if kit::menu_item(ui, "Reset Cleaning", Button::Normal, app.can_edit() && p.has_cleaning_to_reset(), reset_why) {
                        actions.push(BrowserAction::ResetCleaning(p.id));
                    }
                    ui.separator();
                    let align_why = app
                        .align_blocked(Some(p.id))
                        .or(if app.poses_preview.is_some() && !app.hand_open() { None } else { app.proposal_blocks() })
                        .unwrap_or("");
                    let align_ok = align_why.is_empty();
                    if kit::menu_item(ui, "Align Pass", Button::Normal, align_ok, align_why) {
                        actions.push(BrowserAction::AlignAuto(p.id));
                    }
                    if kit::menu_item(ui, "Point Pairs…", Button::Normal, align_ok, align_why) {
                        actions.push(BrowserAction::AlignPairs(p.id));
                    }
                    // Placing by hand starts from an open proposal for this pass, so it is not blocked by it.
                    let hand_why = app.hand_blocked(Some(p.id)).unwrap_or("");
                    for (label, tool) in [("Flip…", Tool::Flip(p.id)), ("Move / Turn…", Tool::MoveTurn(p.id)), ("Two Sides…", Tool::TwoSides(p.id))] {
                        if kit::menu_item(ui, label, Button::Normal, hand_why.is_empty(), hand_why) {
                            actions.push(BrowserAction::PlaceByHand(tool));
                        }
                    }
                    let aligned = matches!(p.meta.alignment, AlignState::Aligned { .. });
                    let ref_why = if !aligned { "Only an aligned pass can define the project frame" } else { app.edit_blocked().unwrap_or("") };
                    let reset_why = if !aligned { "Not aligned" } else { app.edit_blocked().unwrap_or("") };
                    if kit::menu_item(ui, "Make Reference", Button::Normal, app.can_edit() && aligned, ref_why) {
                        actions.push(BrowserAction::Reference(p.id));
                    }
                    if kit::menu_item(ui, "Reset Alignment", Button::Normal, app.can_edit() && aligned, reset_why) {
                        actions.push(BrowserAction::ResetAlign(p.id));
                    }
                    if kit::menu_item(ui, "Details…", Button::Normal, true, "") {
                        actions.push(BrowserAction::Details(Node::Pass(p.id)));
                    }
                    let include = if p.meta.included { "Leave Out of Merge" } else { "Include in Merge" };
                    let include_why = app.edit_blocked();
                    if kit::menu_item(ui, include, Button::Normal, include_why.is_none(), include_why.unwrap_or("")) {
                        actions.push(BrowserAction::Include(p.id, !p.meta.included));
                    }
                    ui.separator();
                    let delete_why = if recording { "Stop the capture first" } else { app.edit_blocked().unwrap_or("") };
                    if kit::menu_item(ui, "Delete Pass", Button::Danger, app.can_edit() && !recording, delete_why) {
                        actions.push(BrowserAction::DeletePass(p.id));
                    }
                });
            }
            if !pass_open {
                continue;
            }
            // Its stored keyframes.
            let frames_key = format!("frames:{}", p.id);
            let frames_open = app.folded(&frames_key, false);
            let total = p.shown_frames().count();
            let kept = p.kept_keyframes();
            let frames_label = format!("Frames ({total})");
            let frames_count = if kept == total { String::new() } else { format!("{kept} kept") };
            let r = kit::tree_row(
                ui,
                egui::Id::new(("row_frames", p.id)),
                &Row {
                    depth: 2,
                    fold: Some(frames_open),
                    icon: "list",
                    label: &frames_label,
                    count: &frames_count,
                    dim: total == 0,
                    mark: branch(frame_selected),
                    tip: Some("Frames the tracker stored as it moved. Select one to see where it landed; discard frames that landed wrong."),
                    ..Default::default()
                },
            );
            if r.fold || r.double || r.clicked {
                actions.push(BrowserAction::Fold(frames_key.clone(), !frames_open));
            }
            if !frames_open {
                continue;
            }
            if total == 0 {
                empty_row_at(ui, 3, "No keyframes stored yet");
            }
            for k in p.shown_frames() {
                let node = Node::Frame(p.id, k.id);
                let quality = k.quality(limits.max_rmse_mm, limits.max_visibility_conflict);
                let dot = if k.discarded {
                    t.text_dim.gamma_multiply(0.5)
                } else {
                    match quality {
                        Quality::Good => t.agent_ok,
                        Quality::Fair => t.warning,
                        Quality::Poor => t.error,
                    }
                };
                let label = format!("Frame {}", k.id);
                let count = if k.discarded { "discarded".to_string() } else { format!("+{}", thousands(k.new_points)) };
                let tip = format!(
                    "{} · RMS {:.2} mm · {:.0} % seen through known surface\n{} points, {} new when fused",
                    quality.label(),
                    k.rmse_mm,
                    k.visibility_conflict * 100.0,
                    thousands(k.points),
                    thousands(k.new_points)
                );
                let r = kit::tree_row(
                    ui,
                    egui::Id::new(("row_frame", p.id, k.id)),
                    &Row {
                        depth: 3,
                        icon: "point",
                        label: &label,
                        count: &count,
                        selected: sel == Some(node),
                        dim: k.discarded,
                        status: Some(dot),
                        status_tip: Some(if k.discarded { "Discarded frame: not fused" } else { quality.label() }),
                        mark: if sel == Some(node) { Mark::Here } else { Mark::None },
                        tip: Some(&tip),
                        ..Default::default()
                    },
                );
                if r.clicked {
                    actions.push(BrowserAction::Select(node));
                }
                if r.double && can_frames {
                    actions.push(BrowserAction::Discard(p.id, k.id, !k.discarded));
                }
                if let Some(resp) = r.response {
                    resp.context_menu(|ui| {
                        let frames_why = if app.busy.is_some() { "Another operation is running" } else { "Pause or stop the capture first" };
                        let label = if k.discarded { "Restore Frame" } else { "Discard Frame" };
                        if kit::menu_item(ui, label, Button::Normal, can_frames, if can_frames { "" } else { frames_why }) {
                            actions.push(BrowserAction::Discard(p.id, k.id, !k.discarded));
                        }
                        if kit::menu_item(ui, "Discard This and Later Frames", Button::Normal, can_frames, if can_frames { "" } else { frames_why }) {
                            actions.push(BrowserAction::DiscardFrom(p.id, k.id));
                        }
                    });
                }
            }
        }
        for action in actions {
            match action {
                BrowserAction::Rename(id) => app.begin_pass_rename(id),
                BrowserAction::Select(node) => {
                    if matches!(node, Node::Frame(..)) {
                        app.inspector_open = true;
                    }
                    app.selection = Some(node);
                }
                BrowserAction::TogglePass(id) => {
                    if let Some(p) = app.passes.iter_mut().find(|p| p.id == id) {
                        p.layer.visible = !p.layer.visible;
                    }
                }
                BrowserAction::Fold(key, open) => {
                    app.folds.insert(key, open);
                }
                BrowserAction::TrackAgain(id) => app.open_track_again(id),
                BrowserAction::CheckPass(id) => app.open_check_pass(id),
                BrowserAction::ResetCleaning(id) => app.reset_cleaning_of(&[id]),
                BrowserAction::Continue(id) => {
                    app.stage = Stage::Scan;
                    app.continue_scan(id);
                }
                BrowserAction::DeletePass(id) => app.delete_pass(id),
                BrowserAction::Discard(pass, frame, discarded) => {
                    app.selection = Some(Node::Frame(pass, frame));
                    app.set_frame_discarded(pass, frame, discarded);
                }
                BrowserAction::DiscardFrom(pass, frame) => {
                    app.selection = Some(Node::Frame(pass, frame));
                    app.discard_frames_from(pass, frame);
                }
                BrowserAction::AlignAuto(id) => {
                    app.stage = Stage::Align;
                    app.selection = Some(Node::Pass(id));
                    app.align_auto(id);
                }
                BrowserAction::AlignPairs(id) => {
                    app.selection = Some(Node::Pass(id));
                    app.open_tool(Tool::PointPairs(id));
                }
                BrowserAction::PlaceByHand(tool) => {
                    app.selection = tool.hand_pass().map(Node::Pass);
                    app.open_tool(tool);
                }
                BrowserAction::Reference(id) => app.set_reference(id),
                BrowserAction::ResetAlign(id) => app.reset_alignment(id),
                BrowserAction::Include(id, on) => app.set_included(id, on),
                BrowserAction::Details(node) => {
                    app.selection = Some(node);
                    app.inspector_open = true;
                }
            }
        }
    }

    // Results.
    let open = app.folded("results", true);
    let in_results = matches!(sel, Some(Node::Merged | Node::Mesh));
    let n = app.merged.is_some() as usize + app.mesh.is_some() as usize;
    let n_label = n.to_string();
    let r = kit::tree_row(ui, egui::Id::new("row_results"), &Row { depth: 0, fold: Some(open), icon: "folder", label: "Results", count: &n_label, mark: branch(in_results), dim: n == 0, ..Default::default() });
    if r.fold || r.double {
        app.folds.insert("results".into(), !open);
    }
    if open {
        if n == 0 {
            empty_row(ui, "Merge or mesh to add results");
        }
        if let Some(m) = &app.merged {
            let count = thousands(m.layer.len());
            let tip = format!("{}\nFrom {}", m.summary, app.merged_from(m));
            let r = kit::tree_row(
                ui,
                egui::Id::new("row_merged"),
                &Row {
                    depth: 1,
                    eye: Some(m.layer.visible),
                    icon: "combine",
                    label: "Merged model",
                    count: &count,
                    selected: sel == Some(Node::Merged),
                    dim: !m.layer.visible,
                    mark: if sel == Some(Node::Merged) { Mark::Here } else { Mark::None },
                    tip: Some(&tip),
                    ..Default::default()
                },
            );
            if r.clicked {
                app.selection = Some(Node::Merged);
            }
            if r.double {
                app.selection = Some(Node::Merged);
                app.inspector_open = true;
            }
            if r.eye {
                if let Some(m) = &mut app.merged {
                    m.layer.visible = !m.layer.visible;
                }
            }
            let mut discard = false;
            if let Some(resp) = r.response {
                resp.context_menu(|ui| {
                    if kit::menu_item(ui, "Details…", Button::Normal, true, "") {
                        app.selection = Some(Node::Merged);
                        app.inspector_open = true;
                    }
                    if kit::menu_item(ui, "Delete Merged Model", Button::Danger, app.can_edit(), app.edit_blocked().unwrap_or("")) {
                        discard = true;
                    }
                });
            }
            if discard {
                app.discard_merged();
            }
        }
        if let Some(m) = &app.mesh {
            let count = format!("{} tris", thousands(m.analysis.triangle_count));
            let r = kit::tree_row(
                ui,
                egui::Id::new("row_mesh"),
                &Row {
                    depth: 1,
                    eye: Some(m.visible),
                    icon: "mesh_body",
                    label: "Mesh",
                    count: &count,
                    selected: sel == Some(Node::Mesh),
                    dim: !m.visible,
                    mark: if sel == Some(Node::Mesh) { Mark::Here } else { Mark::None },
                    ..Default::default()
                },
            );
            if r.clicked {
                app.selection = Some(Node::Mesh);
            }
            if r.eye {
                if let Some(m) = &mut app.mesh {
                    m.visible = !m.visible;
                }
            }
            let mut discard = false;
            if let Some(resp) = r.response {
                resp.context_menu(|ui| {
                    if kit::menu_item(ui, "Delete Mesh", Button::Danger, app.can_edit(), app.edit_blocked().unwrap_or("")) {
                        discard = true;
                    }
                });
            }
            if discard {
                app.discard_mesh();
            }
        }
    }
}

/// What a click in the browser asked for, applied after the rows are drawn.
enum BrowserAction {
    Rename(u32),
    Select(Node),
    TogglePass(u32),
    Fold(String, bool),
    Continue(u32),
    TrackAgain(u32),
    CheckPass(u32),
    ResetCleaning(u32),
    DeletePass(u32),
    Discard(u32, u64, bool),
    DiscardFrom(u32, u64),
    AlignAuto(u32),
    AlignPairs(u32),
    PlaceByHand(Tool),
    Reference(u32),
    ResetAlign(u32),
    Include(u32, bool),
    Details(Node),
}

fn empty_row(ui: &mut egui::Ui, text: &str) {
    empty_row_at(ui, 1, text);
}

/// A dim placeholder line where rows at `depth` would start.
fn empty_row_at(ui: &mut egui::Ui, depth: usize, text: &str) {
    let t = Tokens::get();
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), kit::TREE_ROW_HEIGHT), egui::Sense::hover());
    let x = rect.left() + 2.0 + depth as f32 * 14.0 + 14.0 + 18.0;
    ui.painter().text(pos2(x, rect.center().y), egui::Align2::LEFT_CENTER, text, egui::FontId::proportional(t.font_body), t.text_dim);
}

/// Icon and title of the Scan stage's card. The Pass finished strip comes first in the card, so its
/// title; × dismisses that part first, then AI Object.
pub(crate) fn scan_card_title(app: &ScanCraftApp) -> (&'static str, &'static str) {
    if app.ai_mask_open && !scan_strip_visible(app) { (crate::ai_object::ICON, crate::ai_object::NAME) } else { ("capture", "Pass finished") }
}

/// The properties card: the open tool's parameters, else the stage's settings, then the
/// selection's facts.
pub fn properties(app: &mut ScanCraftApp, ctx: &egui::Context, bounds: Rect) -> Rect {
    // Save Project is a centred modal (save_project_modal), not a card on the right.
    app.sync_hand();
    if app.tool == Some(Tool::SaveProject) {
        return Rect::NOTHING;
    }
    // Track Again's card stands in for the others until it is decided (also on another stage).
    app.sync_track_again();
    app.sync_check_pass();
    if app.recovering.is_some() {
        return crate::ui_track_again::recovery_card(app, ctx, bounds);
    }
    if app.track_again.is_some() && !app.tool.is_some_and(Tool::is_file) {
        return crate::ui_track_again::card(app, ctx, bounds);
    }
    if app.check_pass.is_some() && !app.tool.is_some_and(Tool::is_file) {
        return crate::ui_check_pass::card(app, ctx, bounds);
    }
    let t = Tokens::get();
    let x = bounds.right() - PROPERTIES_WIDTH;
    let max_h = bounds.height().max(80.0);
    let tool = app.tool;
    // The card exists only while it has something to say: a tool, a proposal waiting for a
    // decision, the Scan stage's Pass finished / AI Object card, the Connect stage's scanner card.
    // (A selected pass or frame is the inspector's, `inspector`.)
    let pending = app.align_preview.is_some() || app.poses_preview.is_some() || app.orient_preview.is_some();
    let scan_card = tool.is_none() && app.stage == Stage::Scan && (app.ai_mask_open || scan_strip_visible(app));
    let connect_card = tool.is_none() && app.stage == Stage::Connect && (app.connection.is_none() || app.scanner_card_open);
    let decision_card = tool.is_none() && app.stage == Stage::Align && pending;
    if tool.is_none() && !scan_card && !connect_card && !decision_card {
        return Rect::NOTHING;
    }
    let (icon, title) = match tool {
        Some(tool) => (tool.icon(), tool.title().to_string()),
        None => match app.stage {
            Stage::Connect => ("drive", "Scanner".to_string()),
            Stage::Scan => {
                let (icon, title) = scan_card_title(app);
                (icon, title.to_string())
            }
            Stage::Align => ("align", "Alignment".to_string()),
            Stage::Clean => ("filter", "Cleaning".to_string()),
            Stage::Mesh => ("mesh_body", "Mesh".to_string()),
            Stage::Export => ("export", "Export".to_string()),
        },
    };
    let resp = egui::Area::new(egui::Id::new("properties_card")).fixed_pos(pos2(x, bounds.top())).order(egui::Order::Middle).show(ctx, |ui| {
        kit::frame(Surface::Feature).show(ui, |ui| {
            ui.set_width(PROPERTIES_WIDTH - 2.0);
            ui.set_max_height(max_h);
            ui.spacing_mut().item_spacing.y = 0.0;
            if kit::dialog_header(ui, icon, &title, tool.is_some() || scan_card || (connect_card && app.connection.is_some())) {
                if tool.is_some() {
                    app.close_tool();
                } else if scan_card {
                    close_scan_card(app);
                } else if connect_card {
                    app.scanner_card_open = false;
                }
            }
            // A pending alignment decision gets the footer too (the Accept/Reject rule).
            let decision = tool.is_none() && app.stage == Stage::Align && (app.poses_preview.is_some() || app.align_preview.is_some() || app.orient_preview.is_some());
            let footer_h = if tool.is_some() || decision { t.form_footer_height } else { 0.0 };
            // A short card shrinks to its content (footer and all); a body taller than the room
            // left scrolls, which keeps the footer and the card's edge in the window.
            let mut area = egui::ScrollArea::vertical().id_salt("properties_card_scroll").auto_shrink([false, true]).max_height((max_h - t.form_header_height - footer_h - 2.0).max(40.0));
            if let Some(y) = app.card_scroll.take() {
                area = area.vertical_scroll_offset(y);
            }
            area.show(ui, |ui| {
                egui::Frame::NONE.inner_margin(Margin { left: 12, right: 12, top: 8, bottom: 10 }).show(ui, |ui| {
                    kit::scope(ui, |ui| match tool {
                        Some(tool) => tool_body(app, ui, tool),
                        None => stage_body(app, ui),
                    });
                });
            });
            if tool.is_some() || decision {
                let pairs_err = if matches!(tool, Some(Tool::PointPairs(_))) && app.picked_pairs().len() >= 3 {
                    scancraft_align::fit_pairs(&app.picked_pairs()).err().map(|e| e.to_string())
                } else {
                    None
                };
                let ai_warning = if tool == Some(Tool::AiSegment) { app.keep_object_warning() } else { None };
                let datum_why = if tool == Some(Tool::Datums) { app.datum_apply_blocked() } else { None };
                let actions = if let Some(tool) = tool {
                    let blocked = app.tool_blocked(tool);
                    let bad_ip = tool == Tool::ConnectIp && !app.ip_valid();
                    let few_pairs = matches!(tool, Tool::PointPairs(_)) && app.picked_pairs().len() < 3;
                    let scale_why = if matches!(tool, Tool::Scale(_)) { app.scale_apply_blocked() } else { None };
                    let ai_why = if tool == Tool::AiSegment { app.keep_object_blocked() } else { None };
                    let plane_why = if tool == Tool::PlaneCut { app.plane_apply_blocked() } else { None };
                    let proposal_why = app.proposal_apply_blocked(tool).or(app.hand_apply_blocked());
                    let label = match tool {
                        Tool::ConnectIp => "Connect",
                        Tool::Export(_) => "Export",
                        Tool::PointPairs(_) => "Align",
                        Tool::AiSegment => "Keep Object",
                        _ => "Apply",
                    };
                    kit::Actions {
                        primary: Some((label, blocked.is_none() && !bad_ip && !few_pairs && ai_why.is_none() && pairs_err.is_none() && datum_why.is_none() && scale_why.is_none() && plane_why.is_none() && proposal_why.is_none())),
                        primary_tip: ai_why
                            .or(blocked)
                            .or(bad_ip.then_some("Enter a valid address"))
                            .or(few_pairs.then_some("Pick at least 3 pairs"))
                            .or(pairs_err.as_deref())
                            .or(datum_why.as_deref())
                            .or(scale_why)
                            .or(plane_why)
                            .or(proposal_why)
                            .or(ai_warning.as_deref()),
                        cancel: Some("Cancel"),
                        ..Default::default()
                    }
                } else {
                    // Align All that placed nothing is a report: nothing to accept, Close it.
                    let blocked = if app.poses_preview.is_some() { app.accept_poses_blocked() } else { app.edit_blocked() };
                    let nothing = app.poses_preview.is_some() && app.can_edit() && blocked.is_some();
                    kit::Actions { primary: Some(("Accept", blocked.is_none())), primary_tip: blocked, cancel: Some(if nothing { "Close" } else { "Reject" }), ..Default::default() }
                };
                let rule = ui.cursor().top();
                t.secondary_hline(ui.painter(), ui.max_rect().x_range(), rule, t.dialog_rule);
                let r = egui::Frame::NONE.fill(t.dialog_footer).corner_radius(egui::CornerRadius { nw: 0, ne: 0, sw: t.radius_xl, se: t.radius_xl }).show(ui, |ui| kit::dialog_footer(ui, &actions)).inner;
                match r.choice {
                    Some(kit::Choice::Cancel) => {
                        if tool.is_some() {
                            app.close_tool();
                        } else if app.poses_preview.is_some() {
                            app.reject_poses();
                        } else if app.orient_preview.is_some() {
                            app.reject_orient();
                        } else {
                            app.discard_preview();
                        }
                    }
                    Some(kit::Choice::Primary) => {
                        if let Some(tool) = tool {
                            app.run_tool(tool);
                        } else if app.poses_preview.is_some() {
                            app.accept_poses();
                        } else if app.orient_preview.is_some() {
                            app.accept_orient();
                        } else {
                            app.accept_preview();
                        }
                    }
                    _ => {}
                }
            }
        });
    });
    resp.response.rect
}

/// The × of the Scan stage's right card: one part per press, the one the title names. Closing
/// AI Object must not drop the Pass finished choices (Continue, New Pass), and the other way
/// round; the mask itself is a setting and stays on (the dock says so).
pub(crate) fn close_scan_card(app: &mut ScanCraftApp) {
    if scan_strip_visible(app) {
        app.strip_dismissed = true;
    } else {
        app.ai_mask_open = false;
    }
}

/// Whether the Scan stage's Pass finished card has a strip to show (the pass just captured, or
/// the marker map just recorded) and was not closed.
pub(crate) fn scan_strip_visible(app: &ScanCraftApp) -> bool {
    if app.strip_dismissed || app.capture != Capture::Idle {
        return false;
    }
    let Some(last) = &app.last_capture else { return false };
    last.map.is_some() || last.pass.is_some_and(|id| app.passes.iter().any(|p| p.id == id))
}

/// Width of the inspector card.
pub const INSPECTOR_WIDTH: f32 = 280.0;

/// The inspector card: the selected pass, the merged model or a selected keyframe, floating next
/// to the left column. It opens on request (Details… in the browser, a frame row) and by itself
/// only on the Align stage for a pass with a problem (a guess, weakly held); never over a tool.
pub fn inspector(app: &mut ScanCraftApp, ctx: &egui::Context, bounds: Rect) -> Rect {
    if app.stage == Stage::Align && app.tool.is_none() && app.inspector_auto_for != app.selection {
        if let Some(Node::Pass(id)) = app.selection {
            let problem = app.passes.iter().find(|p| p.id == id).is_some_and(|p| p.meta.alignment.doubt().is_some() || p.meta.alignment.quality().is_some_and(|q| q.weak || q.faces.is_some()));
            if problem {
                app.inspector_open = true;
                app.inspector_auto_for = app.selection;
            }
        }
    }
    let node = match app.selection {
        Some(n @ (Node::Pass(_) | Node::Merged | Node::Frame(..))) => n,
        _ => {
            // A selection with no inspector (results, mesh, device) ends the request: the card must
            // not come back by itself for the next pass that is selected.
            app.inspector_open = false;
            return Rect::NOTHING;
        }
    };
    if !app.inspector_open || app.tool.is_some() {
        return Rect::NOTHING;
    }
    let t = Tokens::get();
    let max_h = bounds.height().max(80.0);
    let (icon, title) = match node {
        Node::Frame(_, id) => ("point", format!("Frame {id}")),
        Node::Merged => ("combine", "Merged model".to_string()),
        _ => ("capture", "Selected pass".to_string()),
    };
    let resp = egui::Area::new(egui::Id::new("inspector_card")).fixed_pos(bounds.min).order(egui::Order::Middle).show(ctx, |ui| {
        kit::frame(Surface::Feature).show(ui, |ui| {
            ui.set_width(INSPECTOR_WIDTH - 2.0);
            ui.set_max_height(max_h);
            ui.spacing_mut().item_spacing.y = 0.0;
            if kit::dialog_header(ui, icon, &title, true) {
                app.inspector_open = false;
            }
            egui::ScrollArea::vertical().auto_shrink([false, true]).max_height((max_h - t.form_header_height - 2.0).max(40.0)).show(ui, |ui| {
                egui::Frame::NONE.inner_margin(Margin { left: 12, right: 12, top: 8, bottom: 10 }).show(ui, |ui| {
                    kit::scope(ui, |ui| match node {
                        Node::Frame(pass, id) => frame_body(app, ui, pass, id),
                        _ => selection_section(app, ui),
                    });
                });
            });
        });
    });
    resp.response.rect
}

/// A selected keyframe: how well it fitted, and discard / restore.
fn frame_body(app: &mut ScanCraftApp, ui: &mut egui::Ui, pass: u32, id: u64) {
    let t = Tokens::get();
    let Some(p) = app.passes.iter().find(|p| p.id == pass) else { return };
    let Some(k) = p.keyframes.iter().find(|k| k.id == id).cloned() else {
        kit::note(ui, "This frame is no longer stored.");
        return;
    };
    let pass_name = p.name.clone();
    let later = p.keyframes.iter().filter(|f| f.id > id && !f.discarded).count();
    let limits = scancraft_slam::TrackerConfig::default();
    let quality = k.quality(limits.max_rmse_mm, limits.max_visibility_conflict);
    let colour = match quality {
        Quality::Good => t.agent_ok,
        Quality::Fair => t.warning,
        Quality::Poor => t.error,
    };
    kit::row(ui, "Pass", |ui| kit::value_text(ui, &pass_name, false));
    kit::row(ui, "State", |ui| kit::value_text(ui, if k.discarded { "Discarded" } else { "Kept" }, k.discarded));
    kit::row(ui, "Fit", |ui| {
        kit::status_line(ui, quality.label(), if k.discarded { t.text_dim } else { colour });
    });
    kit::row(ui, "RMS error", |ui| kit::value_text(ui, &format!("{:.2} mm (limit {:.1})", k.rmse_mm, limits.max_rmse_mm), false));
    kit::row(ui, "See-through", |ui| kit::value_text(ui, &format!("{:.1} % (limit {:.0} %)", k.visibility_conflict * 100.0, limits.max_visibility_conflict * 100.0), false));
    kit::row(ui, "Points", |ui| kit::value_text(ui, &thousands(k.points), false));
    kit::row(ui, "New points", |ui| kit::value_text(ui, &thousands(k.new_points), false));
    ui.add_space(t.space_6);
    kit::note_with_tip(ui, "Its points are highlighted in the view.", "Discard a frame that landed in the wrong place; the pass is rebuilt from the frames that are kept.");
    ui.add_space(t.space_8);
    let can = app.can_edit_frames();
    let why = if can { "" } else if app.busy.is_some() { "Another operation is running" } else { "Pause or stop the capture first" };
    let main = if k.discarded { "Restore Frame" } else { "Discard Frame" };
    if kit::wide_button(ui, main, if k.discarded { Button::Primary } else { Button::Normal }, can).on_hover_text(if can { "" } else { why }).clicked() {
        app.set_frame_discarded(pass, id, !k.discarded);
    }
    ui.add_space(t.space_4);
    let from = if later > 0 { format!("Discard This and {later} Later Frame{}", if later == 1 { "" } else { "s" }) } else { "Discard This and All Later Frames".to_string() };
    if kit::wide_button(ui, &from, Button::Normal, can && (!k.discarded || later > 0)).on_hover_text(if can { "" } else { why }).clicked() {
        app.discard_frames_from(pass, id);
    }
    if !can {
        ui.add_space(t.space_4);
        kit::note(ui, if app.busy.is_some() { "Another operation is running." } else { "Pause or stop the capture first." });
    }
}

fn tool_body(app: &mut ScanCraftApp, ui: &mut egui::Ui, tool: Tool) {
    let t = Tokens::get();
    let input = thousands(app.working_len());
    let source = app.working_label();
    let input_warning = matches!(tool, Tool::Reconstruct).then(|| app.working_warning()).flatten();
    let marker_count = (matches!(tool, Tool::Reconstruct) && app.working_has_pass_markers()).then(|| app.solid_marker_count());
    if matches!(tool, Tool::Reconstruct) {
        app.follow_mesh_detail_defaults();
    }
    if let Some(reason) = app.tool_blocked(tool) {
        kit::status_line(ui, reason, t.warning);
        ui.add_space(t.space_6);
    }
    let s = &mut app.settings;
    match tool {
        Tool::ConnectIp => {
            kit::row(ui, "Address", |ui| {
                // One value with the Settings window (Settings > Scanning): both read and write
                // the stored preference.
                let mut ip = app.prefs.scanner_ip.clone();
                if ui.add(egui::TextEdit::singleline(&mut ip).hint_text("192.168.1.20").desired_width(f32::INFINITY)).changed() {
                    app.set_scanner_ip(&ip);
                }
            });
            kit::note(ui, "The scanner joins the network from its own Wi-Fi settings; its address is shown by your router. The address is kept for the next start (Settings > Scanning).");
        }
        Tool::PlaneCut => plane_cut_form(app, ui),
        Tool::Outliers => {
            let shown = format!("{} · {} points", app.clean_targets_label(), thousands(app.clean_len()));
            let s = &mut app.settings;
            kit::row(ui, "Input", |ui| kit::value_field(ui, &shown, true));
            kit::slider_row(ui, "Neighbours", &mut s.sor_neighbors, 4..=48, 0, "").on_hover_text("Each point's mean distance to this many nearest points is compared with the rest of the surface. Merge uses 12.");
            kit::slider_row(ui, "Threshold", &mut s.sor_std_dev, 0.5..=5.0, 1, "σ").on_hover_text("Deletes points whose mean distance is this many standard deviations above the average. Merge uses 3; low values eat open edges and hole rims.");
            proposal_rows(app, ui, tool);
            kit::note(ui, "Red points are deleted: far from their neighbours compared with the rest of the surface.");
        }
        Tool::Strays => {
            let shown = format!("{} · {} points", app.clean_targets_label(), thousands(app.clean_len()));
            let s = &mut app.settings;
            kit::row(ui, "Input", |ui| kit::value_field(ui, &shown, true));
            kit::checkbox(ui, "Laser-line passes only", &mut s.strays_laser_only).on_hover_text(
                "Only passes scanned with laser lines carry these strays; imported scans are taken too (their mode is not known). Turn off to run on full-field passes as well.",
            );
            proposal_rows(app, ui, tool);
            kit::note_with_tip(
                ui,
                "Red points are deleted: lines of points about a millimetre behind the surface the same pass sees.",
                "Make Solid's laser-stray test, run on each shown pass's own points: at least 6 points of the pass 0.4-1.6 mm in front within 2 mm across, an empty gap between, and not a face of its own.",
            );
        }
        Tool::Downsample => {
            let shown = format!("{} · {} points", app.clean_targets_label(), thousands(app.clean_len()));
            let warning = app.downsample_warning();
            let s = &mut app.settings;
            kit::row(ui, "Input", |ui| kit::value_field(ui, &shown, true));
            kit::slider_row(ui, "Voxel size", &mut s.voxel_mm, 0.2..=5.0, 1, "mm");
            proposal_rows(app, ui, tool);
            if let Some(w) = warning {
                kit::status_line(ui, &w, t.warning);
            }
            kit::note(ui, "Averages the points in each voxel. Merge resamples on its own; this only makes the pass smaller.");
        }
        Tool::Crop => {
            let shown = format!("{} · {} points", app.clean_targets_label(), thousands(app.clean_len()));
            let s = &mut app.settings;
            kit::row(ui, "Input", |ui| kit::value_field(ui, &shown, true));
            kit::section_heading(ui, "Minimum");
            for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
                kit::row(ui, axis, |ui| {
                    ui.add(egui::DragValue::new(&mut s.crop_min[i]).speed(1.0).suffix(" mm").range(-2000.0..=2000.0));
                });
            }
            kit::section_heading(ui, "Maximum");
            for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
                kit::row(ui, axis, |ui| {
                    ui.add(egui::DragValue::new(&mut s.crop_max[i]).speed(1.0).suffix(" mm").range(-2000.0..=2000.0));
                });
            }
            proposal_rows(app, ui, tool);
            kit::note_with_tip(ui, "Drag the dots on the box faces; red points are outside and are deleted.", "The box starts at the bounds of the shown points (project frame). Crop decides the object: Merge, Align and Make Solid then take the pass as it is.");
        }
        Tool::SelectPoints => select_form(app, ui, tool),
        Tool::Reconstruct => {
            let shown = format!("{source} · {input} points");
            kit::row(ui, "Input", |ui| kit::value_field(ui, &shown, true)).on_hover_text(&shown);
            if let Some(warning) = &input_warning {
                kit::status_line(ui, warning, t.warning);
            }
            if kit::slider_row(ui, "Triangle size", &mut s.mc_cell_mm, 0.3..=3.0, 1, "mm").on_hover_text("Smaller keeps finer detail, takes longer and makes a bigger file. Starts at 0.35 mm for High Detail laser passes, else 0.7 mm.").changed() {
                s.mesh_detail_chosen = true;
            }
            kit::slider_row(ui, "Smoothness", &mut s.mesh_smoothness, 2.0..=6.0, 1, "").on_hover_text(
                "How far the surface averages over neighbouring points, in point spacings. More hides noise and small misalignment between passes; less keeps fine detail. A rough scan is averaged further than set here, up to about twice; the message after Reconstruct says how far.",
            );
            if kit::slider_row(ui, "Then smooth", &mut s.mesh_auto_smooth, 0..=10, 0, "").on_hover_text("Edge-preserving smoothing steps right after reconstruction (0 = off). Starts at 2 for High Detail laser passes, else 4.").changed() {
                s.mesh_detail_chosen = true;
            }
            kit::slider_row(ui, "Keep edges", &mut s.smooth_keep_edges, 0.0..=1.0, 2, "").on_hover_text("High keeps edges and ribs sharp; low rounds everything like a plain smoothing filter.");
            kit::checkbox(ui, "Suppress scan artefacts", &mut s.mesh_suppress_artefacts).on_hover_text(
                "Drops stray points before meshing: the line patterns a cross-line laser leaves just behind a thin wall, and single points off the surface. Also trims mesh that curls under at open rims. Turn off for parts with engraving finer than about a millimetre.",
            );
            if let Some((markers, exact)) = marker_count.filter(|m| m.0 > 0) {
                let label = if exact { format!("Remove marker stickers ({markers} listed)") } else { format!("Remove marker stickers (up to {markers} listed)") };
                kit::checkbox(ui, &label, &mut s.mesh_remove_markers).on_hover_text("Cuts each listed sticker out and fills it from the surface around it, so the site ends flush. Only listed markers: Make Solid also finds unlisted ones.");
            }
            kit::note(ui, "Open areas stay open; Fill Holes closes them.");
        }
        Tool::Smooth => {
            kit::slider_row(ui, "Strength", &mut s.smooth_iterations, 1..=15, 0, "").on_hover_text("Number of smoothing steps.");
            kit::slider_row(ui, "Keep edges", &mut s.smooth_keep_edges, 0.0..=1.0, 2, "").on_hover_text("High keeps edges and ribs sharp; low rounds everything like a plain smoothing filter.");
            kit::note(ui, "Folded spots from bad scan data are relaxed first.");
        }
        Tool::FillHoles => fill_holes_form(app, ui),
        Tool::MakeSolid => {
            // The placed passes go in as separate scans; without any, the working cloud.
            let placed: Vec<(String, f32)> = app.passes.iter().filter(|p| p.meta.included && p.meta.alignment.is_placed()).map(|p| (p.name.clone(), p.meta.weight)).collect();
            let input = app.solid_input_label().unwrap_or_else(|| format!("{} · {} points", app.working_label(), thousands(app.working_len())));
            let left_out = app.solid_left_out();
            let cleaned = app.solid_ignores_cleaning();
            let weights_differ = placed.iter().any(|p| (p.1 - placed[0].1).abs() > 1e-6);
            let top = placed.iter().max_by(|a, b| a.1.total_cmp(&b.1)).map(|p| p.0.clone());
            let listed: usize = app.passes.iter().filter(|p| p.meta.included && p.meta.alignment.is_placed()).map(|p| p.markers.len()).sum();
            let (markers, exact) = app.solid_marker_count();
            let warning = placed.is_empty().then(|| app.working_warning()).flatten();
            let s = &mut app.settings;
            kit::row(ui, "Input", |ui| kit::value_field(ui, &input, true)).on_hover_text(&input);
            if let Some(warning) = &warning {
                kit::status_line(ui, warning, t.warning);
            }
            if let Some((left_out, unaligned)) = &left_out {
                kit::status_line(ui, left_out, if *unaligned { t.warning } else { t.text_dim });
            }
            if cleaned {
                kit::status_line(ui, "The merged model was cleaned, but Make Solid uses the passes: clean them instead, or use Reconstruct.", t.warning);
            }
            kit::note_with_tip(
                ui,
                "Make Solid uses the placed passes as separate scans and corrects offsets between them; the merged model feeds Reconstruct and Export.",
                "Each placed pass keeps its own density and trust (merge weight), so Make Solid can take the best scan of every surface. The merged model is one cloud put together from the passes: Reconstruct and Export work from it, Make Solid does not, nor does it see what was deleted from it.",
            );
            if !placed.is_empty() {
                let order = if weights_differ { "the higher merge weight wins where passes overlap" } else { "equal merge weights: overlapping passes are averaged" };
                kit::note_with_tip(ui, &format!("Each pass is a scan of its own: {order}."), "Set a pass's merge weight in its Selected Pass panel. The solid keeps one layer per surface, from the most trusted pass covering it.");
            }
            kit::slider_row(ui, "Cell size", &mut s.solid_cell_mm, 0.25..=1.5, 2, "mm").on_hover_text("The wall should be at least 6 cells thick. Smaller cells keep finer detail and take longer.");
            let tip = format!(
                "{listed} marker{} listed in the passes. Make Solid uses those on each pass's surface{} and finds the other stickers in the scan.",
                if listed == 1 { "" } else { "s" },
                if s.whole_scene { "" } else { " of the object" }
            );
            kit::checkbox(ui, &solid_marker_label(markers, exact), &mut s.solid_remove_markers).on_hover_text(tip);
            if weights_differ {
                if let Some(top) = top {
                    kit::checkbox(ui, &format!("Sharp edges from {top}"), &mut s.solid_sharp_top).on_hover_text("Treat the most trusted pass as clean and dense: a narrower kernel keeps its edges sharp. Leave off for noisy scans (thin plates can open slits).");
                }
            }
            kit::checkbox(ui, crate::app::CLOSE_TUNNELS_LABEL, &mut s.solid_close_tunnels).on_hover_text(
                "Cuts and caps narrow tunnels through regions the scanner never saw (the lip at a rim, the flank of a boss). Off by default: it can also close openings of the part that were scanned from one side only. Turn it on when the solid has tunnels that are not in the part. Takes longer.",
            );
            solid_keep_section(app, ui);
            kit::note_with_tip(
                ui,
                "Builds a closed, watertight solid of a thin-walled part and replaces the mesh. Takes longer than Reconstruct.",
                "Both faces of the wall, the rim between them, enclosed holes filled and the unscanned side of the wall completed at the measured thickness. For printing or CAD.",
            );
            offsets_section(app, ui);
        }
        Tool::Decimate => {
            let tris = app.mesh.as_ref().map(|m| m.analysis.triangle_count);
            let s = &mut app.settings;
            kit::row(ui, "Triangles", |ui| kit::value_field(ui, &dash(tris.map(thousands)), true));
            kit::slider_row(ui, "Keep", &mut s.decimate_ratio, 0.05..=0.95, 2, "");
            if let Some(n) = tris {
                kit::row(ui, "Result", |ui| kit::value_field(ui, &format!("≈ {}", thousands((n as f32 * s.decimate_ratio) as usize)), true));
            }
        }
        Tool::Export(_) => export_form(app, ui),
        Tool::PointPairs(id) => pairs_form(app, ui, id),
        // While the fit runs the card shows what it was started with and cannot be changed.
        Tool::Flip(_) | Tool::MoveTurn(_) | Tool::TwoSides(_) => {
            ui.add_enabled_ui(app.busy.is_none(), |ui| match tool {
                Tool::Flip(_) => flip_form(app, ui),
                Tool::MoveTurn(_) => move_turn_form(app, ui),
                _ => two_sides_form(app, ui),
            });
        }
        Tool::Datums => crate::ui_orient::datums_form(app, ui),
        Tool::Scale(id) => crate::ui_orient::scale_form(app, ui, id),
        Tool::IsolateObject => isolate_form(app, ui),
        Tool::AiSegment => crate::ui_ai::ai_segment_form(app, ui),
        Tool::SaveProject => {
            save_project_form(app, ui);
        }
    }
}

/// What a captured pass recorded about itself (`crate::capture`): raw stream size, frames tracked
/// and lost, the app version that captured it.
fn capture_rows(app: &ScanCraftApp, ui: &mut egui::Ui, p: &crate::model::ScanPass) {
    let Some(capture) = p.meta.capture.as_ref() else { return };
    let Ok(log) = capture.lock() else { return };
    let t = Tokens::get();
    let bytes = log.raw_bytes();
    let dropped = log.dropped_records();
    let raw = match (&log.record.raw_main, bytes) {
        (None, _) => "Not recorded".to_string(),
        (Some(_), 0) => "Recording…".to_string(),
        (Some(_), b) => scancraft_io::fsutil::format_bytes(b),
    };
    let tip = match &log.record.raw_main {
        Some(f) => format!("Raw stream ({f}{}): replay with scancraft --replay-pass <project> {}", log.record.raw_rgb.as_deref().map(|r| format!(", {r}")).unwrap_or_default(), p.id),
        None => "The raw stream was not recorded (see Record raw streams in the Save Project card)".into(),
    };
    kit::row(ui, "Raw stream", |ui| kit::value_text(ui, &raw, log.record.raw_main.is_none())).on_hover_text(tip);
    if dropped > 0 {
        kit::status_line(ui, &format!("{} frames not recorded (disk too slow)", thousands(dropped as usize)), t.warning);
    }
    let f = log.record.total_frames();
    if f.processed > 0 {
        // Counted as in the Pass finished and Track Again cards.
        let n = crate::track_again::old_counts(&p.meta, &log, 0);
        let all = n.used + n.lost + n.waited + n.thrown_away + n.held;
        let text = format!("{} tracked · {} lost of {}", thousands(n.used), thousands(n.lost), thousands(all));
        kit::row(ui, "Tracking", |ui| kit::value_text(ui, &text, true)).on_hover_text(format!(
            "Frames the tracker processed in {} capture{} ({} received; {} skipped for newer ones). Per frame: pass-{}/tracking.csv",
            log.record.captures.len(),
            if log.record.captures.len() == 1 { "" } else { "s" },
            thousands(f.received as usize),
            thousands(f.skipped_for_newer as usize),
            p.id
        ));
    }
    if let Some(fw) = log.record.device.get("firmware_version").and_then(|v| v.as_str()).filter(|v| !v.is_empty() && *v != "—") {
        kit::row(ui, "Firmware", |ui| kit::value_text(ui, fw, true));
    }
    let short: String = log.record.app.git_commit.chars().take(7).collect();
    kit::row(ui, "Software", |ui| kit::value_text(ui, &format!("ScanCraft {} ({short})", log.record.app.version), true));
    let _ = app;
}

/// The project's notes and raw-stream recording, at the top of the Save Project card.
fn notes_and_recording(app: &mut ScanCraftApp, ui: &mut egui::Ui, as_bundle: bool) {
    let t = Tokens::get();
    kit::sized_row(ui, "Notes", t.control_height * 3.0, |ui| {
        let mut notes = app.project.notes.clone();
        let edit = egui::TextEdit::multiline(&mut notes).desired_rows(3).desired_width(ui.available_width()).hint_text("Part, material, spray, setup… (saved with the project)");
        if ui.add(edit).changed() {
            app.set_notes(notes);
        }
    });
    let mut record = app.prefs.record_raw;
    if kit::checkbox(ui, "Record raw streams of real scanners", &mut record)
        .on_hover_text("Writes each pass's raw scanner stream into the project (pass-<id>/raw.bin, raw_rgb.bin), so the scan can be replayed and processed again later. Several MB per second; a slow disk drops frames from the recording, never from the scan.")
        .changed()
    {
        app.prefs.record_raw = record;
        app.save_prefs();
    }
    let bytes = app.project_raw_bytes();
    if bytes > 0 {
        kit::row(ui, "Recorded", |ui| kit::value_text(ui, &scancraft_io::fsutil::format_bytes(bytes), true));
        if as_bundle && !app.prefs.bundle_contents.raw_recordings {
            kit::status_line(ui, "This project has raw recordings, but the bundle leaves them out (tick Raw stream recordings, or save a project folder)", t.warning);
        }
    }
    ui.add_space(t.space_4);
}

/// Takes a text typed or pasted into Name or Save in that ends in `.scancraftz` apart: its name,
/// its folder (only when it has one) and Bundle as the form. Whether it was one.
fn take_bundle_path(app: &mut ScanCraftApp, text: &str) -> bool {
    let Some((folder, stem)) = crate::storage::split_bundle_path(text) else { return false };
    if !folder.as_os_str().is_empty() {
        app.settings.save_folder = folder.display().to_string();
    }
    app.settings.save_name = stem;
    app.settings.save_bundle = true;
    true
}

/// The Save Project card: the name, the folder to save in and the form (a project folder or a
/// bundle file), then the passes, notes, recording and what a bundle takes. The target is made
/// from the three fields by `crate::storage::save_target` — the same function the direct save and
/// close / quit use. The disk is asked only by the background check
/// ([`crate::storage::SaveFolderCheck`]), never while the card draws (project-app-1). Returns
/// whether Enter was pressed in the Name field (the modal saves then).
fn save_project_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) -> bool {
    use scancraft_io::bundle::Item;
    let t = Tokens::get();
    let as_bundle = app.settings.save_bundle;
    let is_bundle_tab = app.project.store.is_bundle();
    let name_reason = crate::storage::name_problem(&app.settings.save_name);
    let folder_reason = crate::storage::folder_text_problem(&app.settings.save_folder);
    let checked = app.refresh_save_check(app.settings.save_folder.clone(), app.settings.save_name.clone(), as_bundle, ui.ctx());
    let mut save_now = false;

    // 1. Name: the project's name, full width. A project the user has not named yet gets the
    // keyboard with the text selected, so typing replaces it.
    kit::row(ui, "Name", |ui| {
        let id = ui.id().with("save_project_name");
        let mut name = app.settings.save_name.clone();
        // The same kit field as Save in below: same height, same inner margins.
        let out = kit::text_edit(ui, &mut name).id(id).desired_width(ui.available_width()).show(ui);
        if name != app.settings.save_name {
            if !take_bundle_path(app, &name) {
                app.settings.save_name = name;
            }
        }
        if app.save_name_focus {
            out.response.request_focus();
            // Select all, so typing replaces the name.
            let mut state = out.state;
            let n = app.settings.save_name.chars().count();
            state.cursor.set_char_range(Some(egui::text::CCursorRange::two(egui::text::CCursor::new(0), egui::text::CCursor::new(n))));
            state.store(ui.ctx(), id);
            app.save_name_focus = false;
        }
        // (egui has taken the keyboard from the field when Enter is seen here.)
        if out.response.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
            save_now = true;
        }
    });
    if let Some(why) = name_reason {
        kit::status_line(ui, why, t.warning);
    }

    // 2. Save in: the folder only, full width, Browse… at the right end. A path too long for the
    // field shows its end; the tooltip shows all of it.
    kit::row(ui, "Save in", |ui| {
        ui.horizontal(|ui| {
            let browsing = app.picker.is_open();
            let button_w = kit::button_width(ui, "Browse…") + ui.spacing().item_spacing.x;
            let w = (ui.available_width() - button_w).max(40.0);
            let id = ui.id().with("save_project_folder");
            let mut folder = app.settings.save_folder.clone();
            let font = egui::TextStyle::Body.resolve(ui.style());
            let tip = path_tooltip(ui.painter(), &folder, font, w);
            let response = end_field(ui, id, &mut folder, w);
            if folder != app.settings.save_folder {
                if !take_bundle_path(app, &folder) {
                    app.settings.save_folder = folder;
                }
            }
            let response = match tip {
                Some(tip) => response.on_hover_text(tip),
                None => response,
            };
            let _ = response;
            let button = ui.add_enabled(!browsing, egui::Button::new("Browse…")).on_hover_text("Choose the folder with the Windows file browser").on_disabled_hover_text("A file window is already open");
            if button.clicked() {
                app.pick(&ui.ctx().clone(), PickPurpose::SaveFolder);
            }
        });
    });
    if let Some(why) = &folder_reason {
        kit::status_line(ui, why, t.warning);
    } else {
        // The disk rules are answered by the background check; while none is there the card says
        // so and Save stays enabled.
        match &checked {
            Some(a) => {
                if let Some(why) = &a.why {
                    kit::status_line(ui, why, t.warning);
                }
            }
            None => kit::status_line(ui, "Checking the folder…", t.text_dim),
        }
    }

    // 3. Save as: the form. Switching it changes neither name nor folder.
    let mut index = usize::from(app.settings.save_bundle);
    kit::row(ui, "Save as", |ui| {
        if kit::dropdown(ui, "save_project_form", &mut index, &["Project folder", "Bundle (one file)"], &[true, true]) {
            app.settings.save_bundle = index == 1;
        }
    });

    // 4. The full resulting place, wrapped, never cut; a warning when something else is there
    // (answered by the background check with the disk rules above).
    if name_reason.is_none() && folder_reason.is_none() {
        let target = app.save_target_field();
        let own = app.project.path.as_ref().is_some_and(|p| crate::storage::same_path(p, &target));
        ui.add_space(t.space_4);
        let verb = if own { "Saves into" } else { "Creates" };
        ui.add(egui::Label::new(format!("{verb} {}", target.display())).wrap());
        if !own {
            if let Some(what) = checked.as_ref().and_then(|a| a.holds.as_ref()) {
                kit::status_line(ui, what, t.warning);
            }
        }
    }

    let n = app.passes.len();
    kit::row(ui, "Passes", |ui| kit::value_field(ui, &format!("{n} pass{}{}", if n == 1 { "" } else { "es" }, if app.merged.is_some() || app.mesh.is_some() { " + results" } else { "" }), true));
    notes_and_recording(app, ui, as_bundle);
    if !as_bundle {
        ui.add_space(t.space_4);
        let note = if is_bundle_tab {
            "Saves the project file (<name>.scancraft) and each pass's data into the folder; the tab then works on the folder instead of the bundle."
        } else {
            "Saves the project file (<name>.scancraft) and each pass's data into the folder (created if needed). Saving again overwrites it."
        };
        kit::note(ui, note);
        return save_now;
    }
    ui.add_space(t.space_6);
    kit::section_heading(ui, "Bundle contents");
    let mut core = true;
    ui.add_enabled_ui(false, |ui| kit::checkbox(ui, Item::Core.label(), &mut core)).response.on_disabled_hover_text(format!("Always in a bundle. Needed for: {}", Item::Core.needed_for()));
    let mut changed = false;
    for item in Item::ALL.into_iter().filter(|i| *i != Item::Core) {
        let mut on = app.prefs.bundle_contents.includes(item);
        if kit::checkbox(ui, item.label(), &mut on).on_hover_text(format!("Needed for: {}", item.needed_for())).changed() {
            app.prefs.bundle_contents.set(item, on);
            changed = true;
        }
    }
    if changed {
        app.save_prefs();
    }
    ui.add_space(t.space_6);
    let root = app.prefs.work_root();
    let free = checked.as_ref().and_then(|a| a.free);
    let browsing = app.picker.is_open();
    let tip = format!(
        "Where an opened bundle is unpacked while its tab is open (it needs room for the whole bundle). Pick a big drive for large scans.{}",
        free.map(|f| format!(" {} free there now.", scancraft_io::fsutil::format_bytes(f))).unwrap_or_default()
    );
    kit::row(ui, "Unpack into", |ui| {
        ui.horizontal(|ui| {
            let button = ui.add_enabled(!browsing, egui::Button::new("Browse…")).on_hover_text("Choose the folder with the Windows file browser").on_disabled_hover_text("A file window is already open");
            let w = (ui.available_width() - button.rect.width() - ui.spacing().item_spacing.x).max(40.0);
            ui.allocate_ui(vec2(w, t.control_height), |ui| kit::value_field(ui, &root.display().to_string(), true)).inner.on_hover_text(&tip);
            if button.clicked() {
                app.pick(&ui.ctx().clone(), PickPurpose::WorkRoot);
            }
        });
    });
    ui.add_space(t.space_4);
    kit::note(ui, "Writes one .scancraftz file with the ticked contents (hover an item: what it is needed for). These choices are kept and are also in Settings.");
    save_now
}

/// The Save Project modal: the Save card's contents (name, folder, form, and what a bundle takes)
/// in a centred window, like the close and quit questions. Header ×, a click outside and Esc
/// cancel (as the card's Cancel did: a close or quit waiting for the save stops too).
pub fn save_project_modal(app: &mut ScanCraftApp, ctx: &egui::Context) {
    if app.tool != Some(Tool::SaveProject) {
        return;
    }
    let t = Tokens::get();
    // The background check first, so this frame's answer is there for the footer and the form.
    let checked = app.refresh_save_check(app.settings.save_folder.clone(), app.settings.save_name.clone(), app.settings.save_bundle, ctx);
    // Save stays disabled while a field breaks a rule (the reason stands under the field) or the
    // app is busy; the tooltip says why. The disk rules come from the same background check the
    // card uses (project-app-1); while none is there, Save stays enabled.
    let why_not = |app: &ScanCraftApp| {
        let field = || {
            crate::storage::name_problem(&app.settings.save_name)
                .map(str::to_string)
                .or_else(|| crate::storage::folder_text_problem(&app.settings.save_folder))
                .or_else(|| checked.as_ref().and_then(|a| a.why.clone()))
        };
        app.tool_blocked(Tool::SaveProject).map(str::to_string).or_else(field)
    };
    let blocked = why_not(app);
    let actions = kit::Actions { primary: Some(("Save", blocked.is_none())), primary_tip: blocked.as_deref(), cancel: Some("Cancel"), ..Default::default() };
    let mut choice = None;
    let mut save_now = false;
    let max_content = (ctx.input(|i| i.content_rect().height()) * 0.7).max(200.0);
    let modal = egui::Modal::new(egui::Id::new("save_project_modal")).frame(egui::Frame::NONE.fill(t.dialog_footer).corner_radius(t.radius_xl)).show(ctx, |ui| {
        // Wide enough for ordinary paths, less in a small window.
        let w = (ctx.input(|i| i.content_rect().width()) - 48.0).clamp(320.0, 560.0);
        ui.set_width(w);
        egui::Frame::NONE.fill(t.dialog_bg).corner_radius(egui::CornerRadius { nw: t.radius_xl, ne: t.radius_xl, sw: 0, se: 0 }).show(ui, |ui| {
            if kit::dialog_header(ui, Tool::SaveProject.icon(), Tool::SaveProject.title(), true) {
                choice = Some(kit::Choice::Cancel);
            }
            egui::ScrollArea::vertical().max_height(max_content).show(ui, |ui| {
                egui::Frame::NONE.inner_margin(Margin { left: 12, right: 12, top: 6, bottom: 10 }).show(ui, |ui| kit::scope(ui, |ui| save_now = save_project_form(app, ui)));
            });
        });
        if let Some(c) = kit::dialog_footer(ui, &actions).choice {
            choice = Some(c);
        }
    });
    if modal.should_close() && choice.is_none() {
        choice = Some(kit::Choice::Cancel);
    }
    match choice {
        Some(kit::Choice::Primary) => app.run_tool(Tool::SaveProject),
        Some(kit::Choice::Cancel) => app.close_tool(),
        // Enter in the Name field saves, when Save is allowed for what stands there now (this
        // frame's typing included). A refused name gets the keyboard back.
        _ if save_now => {
            if why_not(app).is_none() {
                app.run_tool(Tool::SaveProject);
            } else {
                app.save_name_focus = crate::storage::name_problem(&app.settings.save_name).is_some();
            }
        }
        _ => {}
    }
}

pub fn rename_pass_modal(app: &mut ScanCraftApp, ctx: &egui::Context) {
    let Some((id, mut name, focus)) = app.pass_rename.take() else { return };
    let t = Tokens::get();
    let mut choice = None;
    let modal = egui::Modal::new(egui::Id::new("rename_pass")).show(ctx, |ui| {
        ui.set_width(320.0);
        if kit::dialog_header(ui, "capture", "Rename Pass", true) {
            choice = Some(kit::Choice::Cancel);
        }
        let field = ui.add(egui::TextEdit::singleline(&mut name).desired_width(f32::INFINITY));
        if focus {
            field.request_focus();
        }
        let blocked = app.rename_blocked(id, &name);
        if let Some(reason) = blocked {
            ui.colored_label(t.error, reason);
        }
        if blocked.is_none() && field.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
            choice = Some(kit::Choice::Primary);
        }
        let actions = kit::Actions { primary: Some(("Rename", blocked.is_none())), primary_tip: blocked, cancel: Some("Cancel"), ..Default::default() };
        if let Some(c) = kit::dialog_footer(ui, &actions).choice {
            choice = Some(c);
        }
    });
    match choice {
        Some(kit::Choice::Primary) => app.rename_pass(id, &name),
        None if !modal.should_close() => app.pass_rename = Some((id, name, false)),
        _ => {}
    }
}

/// The point-pair card: the picked pairs and how to pick.
fn pairs_form(app: &mut ScanCraftApp, ui: &mut egui::Ui, id: u32) {
    let t = Tokens::get();
    let name = app.passes.iter().find(|p| p.id == id).map(|p| p.name.clone()).unwrap_or_default();
    kit::row(ui, "Moving", |ui| kit::value_text(ui, &name, false));
    kit::row(ui, "Onto", |ui| kit::value_text(ui, "Project model", false));
    ui.add_space(t.space_4);
    kit::note_with_tip(
        ui,
        "Click a spot on the model (left), then the same spot on the pass (right). Three or more pairs, spread over the object.",
        "Picks need only be close: the surfaces are fitted afterwards.",
    );
    ui.add_space(t.space_6);
    let mut remove = None;
    if let Some(p) = &app.picking {
        if p.pairs.is_empty() {
            kit::note(ui, "No pairs yet.");
        }
        for (i, (a, b)) in p.pairs.iter().enumerate() {
            let state = match (a, b) {
                (Some(_), Some(_)) => "model + pass",
                (Some(_), None) => "model · now click the pass",
                (None, Some(_)) => "pass · now click the model",
                (None, None) => "—",
            };
            ui.horizontal(|ui| {
                kit::value_text(ui, &format!("{}  {state}", i + 1), a.is_none() || b.is_none());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if kit::close_button(ui, "Remove this pair").clicked() {
                        remove = Some(i);
                    }
                });
            });
        }
    }
    if let (Some(i), Some(p)) = (remove, app.picking.as_mut()) {
        p.pairs.remove(i);
    }
    let complete = app.picked_pairs().len();
    ui.add_space(t.space_4);
    kit::row(ui, "Pairs", |ui| kit::value_text(ui, &format!("{complete} complete (3 needed)"), complete < 3));
    if complete >= 3 {
        match scancraft_align::fit_pairs(&app.picked_pairs()) {
            Ok(fit) => {
                kit::row(ui, "Pick fit", |ui| kit::value_text(ui, &format!("{:.1} mm RMS", fit.rms_mm), false))
                    .on_hover_text("How well the picked pairs agree before the surfaces are fitted. A few mm is normal.");
                if fit.spread.nearly_collinear() {
                    kit::status_line(ui, "The picked points are nearly on a line: add a pair well off that line", t.warning);
                }
            }
            Err(e) => kit::status_line(ui, &e.to_string(), t.error),
        }
    }
}

/// The Isolate Object card: the result so far and the picks.
/// A Clean preview's count ("Deletes 12.3 k of 94 k points", summed over the shown passes) and
/// the shown targets the tool leaves alone.
fn proposal_rows(app: &ScanCraftApp, ui: &mut egui::Ui, tool: Tool) {
    let t = Tokens::get();
    let Some(summary) = app.proposal_summary(tool) else { return };
    let counting = summary == "Counting…";
    kit::status_row(ui, "Preview", &summary, if counting { t.form_dim } else { t.form_ink });
    if let Some(p) = app.tool_spec(tool).and_then(|s| app.current_proposal(&s)) {
        if p.parts.len() > 1 {
            let per: Vec<String> = p.parts.iter().map(|part| format!("{} {}", part.name, thousands(part.removed))).collect();
            // status_row wraps; value_text ellipsized long pass lists ("Pass 2 (flip…") with no tooltip.
            kit::status_row(ui, "Per pass", &per.join(" · "), t.form_dim);
        }
        if !p.skipped.is_empty() {
            kit::status_line(ui, &format!("Left as it is: {}", p.skipped.join(", ")), t.text_dim);
        }
    }
    ui.add_space(t.space_4);
}

fn isolate_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let Some(o) = &app.object_picking else { return };
    let source = app.target_name(o.target);
    kit::row(ui, "Input", |ui| kit::value_field(ui, &format!("{source} · {} points", thousands(o.input.len())), true));
    if let Some(note) = app.plane_scope_note("Isolate Object") {
        kit::status_line(ui, &note, t.warning);
    }
    let (object, table) = match &o.result {
        Some((seg, _)) => (
            format!("{} points · deletes {}", thousands(seg.count(scancraft_fusion::SegmentLabel::Object)), thousands(o.input.len() - seg.count(scancraft_fusion::SegmentLabel::Object))),
            if seg.support.is_some() { format!("found · {} points", thousands(seg.count(scancraft_fusion::SegmentLabel::Support))) } else { "none found".to_string() },
        ),
        None => ("…".to_string(), "…".to_string()),
    };
    kit::row(ui, "Object", |ui| kit::value_text(ui, &object, !o.current()));
    kit::row(ui, "Table", |ui| kit::value_text(ui, &table, !o.current()));
    ui.add_space(t.space_4);
    kit::note(ui, "Red points are deleted: the table and what is left out. Click a cluster in the view to keep it; Shift+click one to leave it out.");
    if app.ai_object_may_help() {
        ui.add_space(t.space_4);
        kit::status_line(ui, "The shape does not say clearly what the object is. AI Object finds it in the colour pictures.", t.warning);
        let why = app.tool_blocked(Tool::AiSegment);
        let r = kit::wide_button(ui, "Use AI Object", Button::Normal, why.is_none());
        let r = match why {
            Some(why) => grey_because(r, why),
            None => r.on_hover_text("Close this tool and choose the object in a colour picture instead"),
        };
        if r.clicked() {
            app.open_tool(Tool::AiSegment);
            return;
        }
    }
    ui.add_space(t.space_6);
    let mut remove = None;
    if o.picks.is_empty() {
        kit::note(ui, "No picks: the largest object is kept (the one standing on the table, if a table was found).");
    }
    for (i, (_, keep)) in o.picks.iter().enumerate() {
        ui.horizontal(|ui| {
            kit::value_text(ui, &format!("{}  {}", i + 1, if *keep { "keep this cluster" } else { "leave this cluster out" }), false);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if kit::close_button(ui, "Remove this pick").clicked() {
                    remove = Some(i);
                }
            });
        });
    }
    let can_undo = !o.picks.is_empty();
    if let Some(i) = remove {
        app.remove_object_pick(i);
    }
    ui.add_space(t.space_4);
    let r = kit::wide_button(ui, "Undo Last Pick", Button::Normal, can_undo);
    let r = if can_undo { r } else { grey_because(r, "No picks yet") };
    if r.clicked() {
        app.undo_object_pick();
    }
}

/// The Plane Cut card: where the plane starts, how it is moved and turned, what it deletes.
/// The Select Points card: how to mark, what goes, the mark buttons and the shared preview count.
fn select_form(app: &mut ScanCraftApp, ui: &mut egui::Ui, tool: Tool) {
    let t = Tokens::get();
    // Names only: with the point count the row ellipsizes, and the count is in the Preview row.
    let shown = app.clean_targets_label();
    kit::row(ui, "Input", |ui| kit::value_field(ui, &shown, true));
    if let Some(why) = app.select_waiting_reason() {
        kit::status_line(ui, why, t.form_dim);
    }
    if let Some(error) = app.select.as_ref().and_then(|s| s.error.clone()) {
        kit::status_line(ui, &error, t.warning);
    }
    // How to mark.
    let mut mode = app.select.as_ref().map_or(0, |s| crate::app_select::MarkMode::ALL.iter().position(|m| *m == s.mode).unwrap_or(0));
    let mode_names: Vec<&str> = crate::app_select::MarkMode::ALL.iter().map(|m| m.name()).collect();
    if kit::segmented(ui, &mut mode, &mode_names, &[], &[]) {
        if let Some(s) = app.select.as_mut() {
            s.mode = crate::app_select::MarkMode::ALL[mode.min(3)];
        }
    }
    let mode_now = app.select.as_ref().map(|s| s.mode);
    if mode_now == Some(crate::app_select::MarkMode::Brush) {
        let mut brush = app.select.as_ref().map_or(app.select_brush_px, |s| s.brush_px);
        if kit::slider_row(ui, "Size", &mut brush, 4.0..=100.0, 0, "px").changed() {
            app.set_select_brush_px(brush);
        }
    }
    let mut front_only = app.select.as_ref().map_or(true, |s| s.front_only);
    if kit::checkbox(ui, "Front only", &mut front_only)
        .on_hover_text("On: a stroke marks a point only when nothing shown lies clearly in front of it in the picture, so the back side does not shine through. Off (Through): hidden points are marked too. Piece always marks the whole connected piece.")
        .changed()
    {
        if let Some(s) = app.select.as_mut() {
            s.front_only = front_only;
        }
    }
    if front_only {
        let mut depth = app.select.as_ref().map_or(crate::select::LAYER_MM, |s| s.depth_mm);
        if kit::slider_row(ui, "Depth", &mut depth, crate::select::LAYER_RANGE_MM, 1, "mm")
            .on_hover_text("How deep the front surface is taken. A scanned surface is a layer of points 1 to 3 mm deep. Set it low to take specks that float close to a surface and leave the surface; the far side of a thin wall always stays.")
            .changed()
        {
            if let Some(s) = app.select.as_mut() {
                s.depth_mm = depth;
            }
        }
    }
    // What the tool does with the marks.
    let action = app.select.as_ref().map_or(crate::removal::SelectAction::Delete, |s| s.action);
    let mut action_index = crate::removal::SelectAction::ALL.iter().position(|a| *a == action).unwrap_or(0);
    let action_names: Vec<&str> = crate::removal::SelectAction::ALL.iter().map(|a| a.name()).collect();
    if kit::segmented(ui, &mut action_index, &action_names, &[], &[]) {
        if let Some(s) = app.select.as_mut() {
            s.action = crate::removal::SelectAction::ALL[action_index.min(3)];
        }
    }
    match app.select.as_ref().map(|s| s.action).unwrap_or(crate::removal::SelectAction::Delete) {
        crate::removal::SelectAction::Delete => {
            // What goes.
            let goes = app.select.as_ref().map(|s| s.goes);
            let mut goes_index = if goes == Some(crate::removal::Goes::EverythingElse) { 1 } else { 0 };
            if kit::segmented(ui, &mut goes_index, &["The marked points", "Everything else"], &[], &[]) {
                if let Some(s) = app.select.as_mut() {
                    s.goes = if goes_index == 1 { crate::removal::Goes::EverythingElse } else { crate::removal::Goes::Marked };
                }
            }
        }
        crate::removal::SelectAction::Flatten => {
            let surface = app.select.as_ref().map(|s| s.surface);
            let mut surf_index = match surface {
                Some(scancraft_align::repair::FlatSurface::Plane) => 1,
                Some(scancraft_align::repair::FlatSurface::Cylinder) => 2,
                _ => 0,
            };
            if kit::segmented(ui, &mut surf_index, &["Auto", "Plane", "Cylinder"], &[], &[]) {
                if let Some(s) = app.select.as_mut() {
                    s.surface = match surf_index {
                        1 => scancraft_align::repair::FlatSurface::Plane,
                        2 => scancraft_align::repair::FlatSurface::Cylinder,
                        _ => scancraft_align::repair::FlatSurface::Auto,
                    };
                }
            }
        }
        crate::removal::SelectAction::Smooth => {
            let mut strength = app.select.as_ref().map_or(3, |s| s.strength);
            if kit::slider_row(ui, "Strength", &mut strength, 1..=6, 0, "")
                .on_hover_text("How wide the neighbourhood each point is smoothed over: higher takes out more noise and rounds real edges more.")
                .changed()
            {
                if let Some(s) = app.select.as_mut() {
                    s.strength = strength;
                }
            }
        }
        crate::removal::SelectAction::Fill => {
            let mut widest = app.select.as_ref().map_or(20.0, |s| s.widest_mm);
            if kit::slider_row(ui, "Widest gap", &mut widest, 1.0..=30.0, 0, "mm")
                .on_hover_text("The widest gap between the marks on the two sides of a cell that still fills. Mark all round the gap.")
                .changed()
            {
                if let Some(s) = app.select.as_mut() {
                    s.widest_mm = widest;
                }
            }
        }
    }
    let marked = app.select.as_ref().map_or(0, |s| s.marked());
    kit::row(ui, "Marked", |ui| kit::value_field(ui, &format!("{} points", thousands(marked)), true));
    // The mark buttons.
    ui.horizontal(|ui| {
        if kit::button(ui, "Grow", kit::Button::Normal, marked > 0).clicked() {
            app.select_grow();
        }
        if kit::button(ui, "Shrink", kit::Button::Normal, marked > 0).clicked() {
            app.select_shrink();
        }
        if kit::button(ui, "Invert", kit::Button::Normal, true).clicked() {
            app.select_invert();
        }
        if kit::button(ui, "Clear", kit::Button::Normal, marked > 0).clicked() {
            app.select_clear();
        }
    });
    let strokes = app.select.as_ref().map_or(0, |s| s.strokes.len());
    if kit::button(ui, "Undo last stroke", kit::Button::Normal, strokes > 0).on_hover_text("Ctrl+Z takes back the last stroke while this tool is open; after that Undo works as before.").clicked() {
        app.select_undo_stroke();
    }
    proposal_rows(app, ui, tool);
    kit::note(ui, "Drag marks · Shift+drag erases · Ctrl+drag turns the view · right drag pans · wheel zooms.");
    kit::note_with_tip(
        ui,
        "Red points are deleted · orange marks are repaired, brighter by how far they move · teal is filled. Leaving the tool drops the marks; they also go when the shown passes change.",
        "Delete removes the marked points (or everything else). Flatten moves them onto a fitted plane or cylinder, Smooth takes the noise out along the normals, Fill Gap fills the gap inside the marks with new points. Only Delete with Everything else sets the passes' object (object set by you). Piece marks the connected piece under the click, points linked within 1.5 mm, without the table.",
    );
}

fn plane_cut_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {    use crate::plane_cut::{OFFSET_LIMIT_MM, TILT_LIMIT_DEG};
    let t = Tokens::get();
    let scope = app.plane_targets();
    let scope_points: usize = scope.iter().map(|t| app.target_cloud(*t).map_or(0, |c| c.len())).sum();
    let scope_names = scope.iter().map(|t| app.target_name(*t)).collect::<Vec<_>>().join(", ");
    let input = format!("{} · {} points", if scope.len() > 3 { format!("{} passes", scope.len()) } else { scope_names }, thousands(scope_points));
    kit::row(ui, "Input", |ui| kit::value_field(ui, &input, true));
    if let Some(note) = app.plane_scope_note("Plane Cut") {
        kit::status_line(ui, &note, t.warning);
    }
    let busy = app.busy.is_some();
    let Some(state) = app.plane_cut.as_ref() else {
        ui.add_space(t.space_4);
        let text = if busy || scope_points > 0 { "Finding the table…" } else { "Nothing shown: show the passes to work on" };
        kit::status_line(ui, text, t.text_dim);
        return;
    };
    let source = state.source;
    let face_refused = state.face_refused;
    let start = match (source, state.fit_rms_mm) {
        (crate::plane_cut::PlaneSource::Table | crate::plane_cut::PlaneSource::Lowest, Some(rms)) => format!("{} ({rms:.2} mm RMS)", source.label()),
        (crate::plane_cut::PlaneSource::Grid, _) if face_refused => "Grid (not a table)".to_string(),
        _ => source.label().to_string(),
    };
    let (mut offset, mut tilt_x, mut tilt_y, mut flipped, mut picking) = (state.offset_mm, state.tilt_x_deg, state.tilt_y_deg, state.flipped, state.picking);
    let (edge_x, edge_y) = (crate::plane_cut::Basis::axis_name(state.base.u), crate::plane_cut::Basis::axis_name(state.base.v));
    let different = state.different_tables();
    kit::row(ui, "Start", |ui| kit::value_text(ui, &start, false));
    let why_busy = "Another operation is running";
    let mut find = false;
    kit::row(ui, "", |ui| {
        find = kit::button(ui, "Find Table", Button::Normal, !busy).on_hover_text(if busy { why_busy } else { "Fit the plane to the table again" }).clicked();
    });
    ui.add_enabled_ui(!busy, |ui| {
        kit::checkbox(ui, "Pick surface in the view", &mut picking).on_hover_text("Click a flat spot in the view to put the plane on it").on_disabled_hover_text(why_busy);
    });
    let offset_tip = "Moves the plane along the arrow; + deletes more. Up and Down arrow keys move it 0.1 mm, with Shift 1 mm";
    kit::row(ui, "Offset", |ui| ui.add(egui::DragValue::new(&mut offset).speed(0.05).range(-OFFSET_LIMIT_MM..=OFFSET_LIMIT_MM).fixed_decimals(2).suffix(" mm"))).on_hover_text(offset_tip);
    let tilt = |edge: &str| format!("Raises the plane's +{edge} edge, where the ring marked {edge} is");
    kit::row(ui, &format!("Tilt {edge_x}"), |ui| ui.add(egui::DragValue::new(&mut tilt_x).speed(0.05).range(-TILT_LIMIT_DEG..=TILT_LIMIT_DEG).fixed_decimals(2).suffix(" °"))).on_hover_text(tilt(&edge_x));
    kit::row(ui, &format!("Tilt {edge_y}"), |ui| ui.add(egui::DragValue::new(&mut tilt_y).speed(0.05).range(-TILT_LIMIT_DEG..=TILT_LIMIT_DEG).fixed_decimals(2).suffix(" °"))).on_hover_text(tilt(&edge_y));
    let margin_before = app.settings.plane_margin_mm;
    kit::slider_row(ui, "Margin", &mut app.settings.plane_margin_mm, 0.0..=3.0, 1, "mm").on_hover_text("Also deletes this much above the plane, so what stood on the table comes apart from it");
    kit::checkbox(ui, "Flip", &mut flipped).on_hover_text("Delete what is above the plane instead");
    kit::checkbox(ui, "Then isolate the object", &mut app.settings.plane_isolate).on_hover_text("Keeps the largest piece near the middle; marker blocks and other objects go");
    let mut changed = (app.settings.plane_margin_mm - margin_before).abs() > 0.0;
    if let Some(s) = app.plane_cut.as_mut() {
        if flipped != s.flipped {
            s.flip();
            changed = true;
        } else if offset != s.offset_mm || tilt_x != s.tilt_x_deg || tilt_y != s.tilt_y_deg {
            (s.offset_mm, s.tilt_x_deg, s.tilt_y_deg) = (offset, tilt_x, tilt_y);
            changed = true;
        }
        s.picking = picking && !busy;
    }
    if changed {
        app.refresh_plane_count();
    }
    if let Some((removed, total, estimated)) = app.plane_counts() {
        let text = format!("{}{} of {} points", if estimated { "≈ " } else { "" }, compact(removed), compact(total));
        kit::status_row(ui, "Deletes", &text, t.error);
    }
    if different {
        kit::status_line(ui, "The shown passes stand on different tables. Show one pass at a time.", t.warning);
    } else if source == crate::plane_cut::PlaneSource::Grid {
        let text = if face_refused {
            "The cut would delete most of the scan: the plane starts at the grid instead"
        } else {
            "No table found: the plane starts at the grid"
        };
        kit::status_line(ui, text, t.warning);
    }
    ui.add_space(t.space_4);
    kit::note(ui, "Red points are deleted. Drag the arrow to move the plane, the rings to tilt it.");
    if find {
        app.plane_find_table();
    }
}

/// A point count in short form: 1 234, 12.3 k, 1.2 M.
fn compact(n: usize) -> String {
    match n {
        0..=9_999 => thousands(n),
        10_000..=999_999 => format!("{:.1} k", n as f64 / 1e3),
        _ => format!("{:.1} M", n as f64 / 1e6),
    }
}

/// A path that can be typed, with a Browse button that opens the native dialog. A path too long
/// for the field is cut by the single-line edit (without an ellipsis), so it carries the whole
/// path in a tooltip.
fn path_field(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let browsing = app.picker.is_open();
    ui.horizontal(|ui| {
        let button = ui.add_enabled(!browsing, egui::Button::new("Browse…")).on_hover_text("Choose with the Windows file browser").on_disabled_hover_text("A file window is already open");
        let text = &mut app.settings.export_path;
        // The button is already placed: what is left of the row is the text box's, in full
        // (a long file name is not cut by a narrower default field).
        let width = ui.available_width().max(40.0);
        let height = Tokens::get().control_height;
        let full = text.clone();
        // A single-line edit resolves `FontSelection::Default` to `TextStyle::Body` (egui's
        // `text_edit::builder`); the same font is given to the edit, so measuring and drawing
        // cannot drift apart.
        let font = egui::TextStyle::Body.resolve(ui.style());
        let tooltip = path_tooltip(ui.painter(), &full, font.clone(), width);
        let response = ui.add_sized(vec2(width, height), egui::TextEdit::singleline(text).font(font));
        let response = match tooltip {
            Some(tip) => response.on_hover_text(tip),
            None => response,
        };
        if response.changed() {
            app.settings.export_path_chosen = true;
        }
        if button.clicked() {
            app.pick(&ui.ctx().clone(), PickPurpose::ExportFile);
        }
    });
}

/// A single-line text field that shows the END of a text too long for it (egui's TextEdit shows
/// the start while it does not have the keyboard): unfocused it paints the text clipped at the
/// right end; a click turns it into a real edit with the cursor at the end. The caller adds the
/// tooltip with the whole text.
fn end_field(ui: &mut egui::Ui, id: egui::Id, text: &mut String, width: f32) -> egui::Response {
    let t = Tokens::get();
    let focused = ui.memory(|m| m.has_focus(id));
    if focused {
        // The same kit field as every other text field of the card: the control height, so
        // clicking into the field does not change its height.
        return kit::text_edit(ui, text).id(id).cursor_at_end(true).desired_width(width).show(ui).response.response;
    }
    let (rect, response) = ui.allocate_exact_size(vec2(width, t.control_height), egui::Sense::click());
    let visuals = ui.style().visuals.widgets.inactive;
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, visuals.corner_radius, visuals.bg_fill);
    painter.rect_stroke(rect, visuals.corner_radius, visuals.bg_stroke, egui::StrokeKind::Inside);
    // The text, clipped to the field's inner rect, shifted left so its end shows.
    let inner = rect.shrink2(vec2(4.0, 2.0));
    let font = egui::TextStyle::Body.resolve(ui.style());
    let galley = painter.layout_no_wrap(text.clone(), font, visuals.fg_stroke.color);
    let x = inner.left() + (inner.width() - galley.size().x).min(0.0);
    let y = inner.center().y - galley.size().y / 2.0;
    ui.painter_at(inner).galley(pos2(x, y), galley, visuals.fg_stroke.color);
    // The Tab key reaches this stand-in too: it hands the keyboard on to the real edit.
    if response.clicked() || response.gained_focus() {
        ui.memory_mut(|m| m.request_focus(id));
    }
    response
}

/// The tooltip a path field needs: the whole path when it does not fit the field (a single-line
/// edit cuts it without an ellipsis).
fn path_tooltip(painter: &egui::Painter, full: &str, font: egui::FontId, field_width: f32) -> Option<String> {
    let ink = Tokens::get().form_ink;
    // The edit's inner margin (`Margin::symmetric(4, 2)`, egui's text edit), so a path that
    // just fits gets no tooltip.
    let room = field_width - 2.0 * 4.0;
    (painter.layout_no_wrap(full.to_string(), font, ink).size().x > room).then(|| full.to_string())
}

/// The Make Solid marker option: `markers` listed markers on the passes' surfaces (an upper
/// bound unless `exact`: a pass not yet isolated still counts its table and blocks).
pub(crate) fn solid_marker_label(markers: usize, exact: bool) -> String {
    match (markers, exact) {
        (0, _) => "Find and remove marker stickers".to_string(),
        (n, true) => format!("Remove marker stickers ({n} listed on the surface + found)"),
        (n, false) => format!("Remove marker stickers (up to {n} listed on the surface + found)"),
    }
}

/// Make Solid's kept-open places: the click tool, the radius of a new marker, and the list with
/// a remove button each.
fn solid_keep_section(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let n = app.solid_keep.len();
    kit::row(ui, "Keep open", |ui| kit::value_text(ui, &format!("{n} place{}", if n == 1 { "" } else { "s" }), false));
    kit::slider_row(ui, "Opening radius", &mut app.settings.solid_keep_radius_mm, 0.0..=10.0, 1, "mm").on_hover_text(
        "Radius of an opening you mark. At 0 it is measured from the scanned hole round the click (the gap in the points), which suits a screw hole. The smallest opening is 1 mm across.",
    );
    // A radius under 1 mm would silently be raised to 1 when the place is marked.
    if app.settings.solid_keep_radius_mm > 0.0 && app.settings.solid_keep_radius_mm < 1.0 {
        app.settings.solid_keep_radius_mm = 1.0;
    }
    let mut remove = None;
    if n > 0 {
        ui.add_space(t.space_4);
        for (i, site) in app.solid_keep.iter().enumerate() {
            ui.horizontal(|ui| {
                kit::value_text(ui, &format!("Opening {} · {:.1} mm radius", i + 1, site.radius_mm), false);
                if kit::button(ui, "Remove", Button::Normal, true).clicked() {
                    remove = Some(i);
                }
            });
        }
    }
    if let Some(i) = remove {
        app.remove_keep_open_site(i);
    }
    ui.add_space(t.space_4);
    kit::note_with_tip(
        ui,
        "Click the points in the view where a hole must stay open (a bracket screw hole): Make Solid cuts a round opening through the wall there.",
        "Without a mark, Make Solid closes a hole it never saw the inside of. A kept opening is cut through the wall at the marked place with the estimated (or your) radius; the solid stays watertight.",
    );
}

/// Fill Holes lists this many holes at most (the largest first); the rest are counted.
const MAX_HOLE_ROWS: usize = 200;

fn fill_holes_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    app.refresh_holes();
    let s = &mut app.settings;
    // Slider in boundary length: the starting choice, until holes are picked by hand.
    kit::slider_row(ui, "Max. size", &mut s.fill_max_mm, 5.0..=1000.0, 0, "mm").on_hover_text("Holes up to this size (measured around their rim) start out chosen. Picking holes by hand replaces the choice.");
    kit::checkbox(ui, "Keep the largest opening", &mut s.fill_keep_largest).on_hover_text("The largest opening of every separate piece is usually its open border, not a hole.");
    let Some(h) = &app.holes else { return };
    let (fill, skip) = h.split();
    let n = h.holes.len();
    kit::row(ui, "To fill", |ui| kit::value_text(ui, &format!("{fill} of {n} hole{}", if n == 1 { "" } else { "s" }), false));
    let border = n > 0 && h.keeps_a_border();
    kit::row(ui, "Left open", |ui| kit::value_text(ui, &if border && skip > 0 { format!("{skip} · incl. the border") } else { format!("{skip}") }, false));
    if let Some(big) = h.holes.first() {
        kit::row(ui, "Largest", |ui| kit::value_text(ui, &format!("{:.0} mm rim · {:.0} mm across", big.perimeter_mm, big.diameter_mm), false));
    }
    ui.add_space(t.space_4);
    let mut fill_all = false;
    let mut keep_all = false;
    ui.horizontal(|ui| {
        let r = kit::button(ui, "Fill all", Button::Normal, fill < n);
        let r = if fill < n { r } else { grey_because(r, "Every hole is filled") };
        if r.clicked() {
            fill_all = true;
        }
        let r = kit::button(ui, "Keep all", Button::Normal, fill > 0);
        let r = if fill > 0 { r } else { grey_because(r, "Every hole is kept open") };
        if r.clicked() {
            keep_all = true;
        }
    });
    if fill_all {
        app.fill_all_holes();
    }
    if keep_all {
        app.keep_all_holes();
    }
    let mut toggle = None;
    if n > 0 {
        egui::ScrollArea::vertical().id_salt("fill_hole_rows").max_height(180.0).show(ui, |ui| {
            let Some(h) = &app.holes else { return };
            for (i, hole) in h.holes.iter().enumerate().take(MAX_HOLE_ROWS) {
                let mut on = h.fills(i);
                let label = format!("Hole {} · {:.0} mm rim · {:.1} mm across", i + 1, hole.perimeter_mm, hole.diameter_mm);
                if kit::checkbox(ui, &label, &mut on).clicked() {
                    toggle = Some(i);
                }
            }
            if n > MAX_HOLE_ROWS {
                kit::note(ui, &format!("… and {} smaller holes (not listed)", n - MAX_HOLE_ROWS));
            }
        });
    }
    if let Some(i) = toggle {
        app.toggle_hole(i);
    }
    ui.add_space(t.space_4);
    kit::note_with_tip(
        ui,
        "Click a hole in the view (or its row) to fill it or keep it open.",
        "Chosen holes are outlined in orange in the view, the others in grey. Each filled hole is closed with triangles of the surrounding size and shaped to continue the surface around it.",
    );
}

fn export_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    app.refresh_export_defaults();
    let labels: Vec<&str> = ExportFormat::ALL.iter().map(|f| f.label()).collect();
    let enabled: Vec<bool> = ExportFormat::ALL.iter().map(|f| app.tool_blocked(Tool::Export(*f)).is_none()).collect();
    let mut index = ExportFormat::ALL.iter().position(|f| *f == app.settings.export_format).unwrap_or(0);
    kit::row(ui, "Format", |ui| {
        if kit::dropdown(ui, "export_format", &mut index, &labels, &enabled) {
            app.settings.export_format_chosen = true;
            app.set_export_format(ExportFormat::ALL[index]);
            if app.tool.is_some_and(|t| matches!(t, Tool::Export(_))) {
                app.tool = Some(Tool::Export(ExportFormat::ALL[index]));
            }
        }
    });
    kit::row(ui, "File", |ui| path_field(app, ui));
    let warning = (!app.settings.export_format.needs_mesh()).then(|| app.working_warning()).flatten();
    let source = if app.settings.export_format.needs_mesh() {
        app.mesh.as_ref().map(|m| format!("Mesh · {} triangles", thousands(m.analysis.triangle_count))).unwrap_or_else(|| "—".into())
    } else {
        format!("{} · {} points", app.working_label(), thousands(app.working_len()))
    };
    kit::row(ui, "Source", |ui| kit::value_field(ui, &source, true)).on_hover_text(&source);
    if let Some(warning) = &warning {
        kit::status_line(ui, warning, Tokens::get().warning);
    }
    if app.mesh.is_some() && !app.settings.export_format.needs_mesh() {
        kit::note(ui, "The mesh is not in this export. Choose a mesh format (STL, OBJ, PLY) to export it.");
    }
    let target = app.export_target();
    if target.is_file() {
        kit::status_line(ui, "Replaces the existing file", Tokens::get().warning);
    }
    kit::note(ui, &format!("Saves to {}", target.display()));
}

/// The tool card's body when no tool is open: the Connect stage's scanner card, the Scan stage's
/// Pass finished card (and AI Object's section when its ribbon button is on), or an Align
/// proposal waiting for a decision. Everything else the stage says is in the context dock.
fn stage_body(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    match app.stage {
        Stage::Connect => connect_body(app, ui),
        Stage::Scan => {
            crate::ui_setup::pass_strip(app, ui);
            if app.ai_mask_open {
                crate::ui_ai::scan_live_ai_controls(app, ui);
            }
        }
        Stage::Align => align_body(app, ui),
        Stage::Clean | Stage::Mesh | Stage::Export => {}
    }
}

fn connect_body(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    if let Some(c) = &app.connection {
        let info = c.info.clone();
        let caps = c.capabilities.clone();
        kit::row(ui, "Model", |ui| kit::value_text(ui, &info.model, false));
        kit::row(ui, "Vendor", |ui| kit::value_text(ui, &info.vendor, false));
        kit::row(ui, "Serial", |ui| kit::value_text(ui, &info.serial_number, false));
        kit::row(ui, "Firmware", |ui| kit::value_text(ui, &info.firmware_version, false));
        kit::row(ui, "Link", |ui| kit::value_text(ui, &info.active_transport.description(), false));
        kit::row(ui, "Depth", |ui| kit::value_text(ui, &format!("{} × {}", info.depth_resolution.0, info.depth_resolution.1), false));
        kit::row(ui, "Range", |ui| kit::value_text(ui, &format!("{:.0}–{:.0} mm", info.recommended_distance_range_mm.0, info.recommended_distance_range_mm.1), false));
        kit::section(ui, "caps", "Capabilities", false, |ui| {
            let yn = |b: bool| if b { "Yes" } else { "No" };
            kit::row(ui, "IMU", |ui| kit::value_text(ui, yn(caps.has_imu), true));
            kit::row(ui, "RGB camera", |ui| kit::value_text(ui, yn(caps.has_rgb_camera), true));
            kit::row(ui, "Turntable", |ui| kit::value_text(ui, yn(caps.has_hardware_turntable_control), true));
            kit::row(ui, "Markers", |ui| kit::value_text(ui, yn(caps.supports_marker_tracking), true));
        });
        crate::scanner_wifi::wifi_section(app, ui);
        ui.add_space(t.space_8);
        if kit::wide_button(ui, "Disconnect", Button::Normal, true).clicked() {
            app.disconnect();
        }
        return;
    }
    kit::section_heading(ui, "Found scanners");
    ui.add_space(t.space_4);
    if app.discovered.is_empty() {
        let text = if app.discovering { "Searching…" } else { "None yet. Use Find Scanners or Connect by IP." };
        kit::note(ui, text);
    } else {
        let mut pick = None;
        let mut connect = false;
        for (i, d) in app.discovered.iter().enumerate() {
            let label = format!("{} · {}", d.model_name, d.selected_transport.description());
            let r = kit::tree_row(ui, egui::Id::new(("found", i)), &Row { icon: if d.driver_id == "mock" { "box" } else { "camera" }, label: &label, selected: app.selected_discovered == i, tip: Some(&d.serial_number), ..Default::default() });
            if r.clicked {
                pick = Some(i);
            }
            if r.double {
                pick = Some(i);
                connect = true;
            }
        }
        if let Some(i) = pick {
            app.selected_discovered = i;
        }
        if connect {
            app.connect_discovered();
        }
    }
    ui.add_space(t.space_8);
    let tip = if app.connecting { "Connecting…" } else if app.discovered.is_empty() { "Find scanners first" } else { "Connect to the selected scanner" };
    let r = kit::action_row(
        ui,
        &kit::Actions {
            primary: Some(("Connect", !app.discovered.is_empty() && !app.connecting)),
            primary_tip: Some(tip),
            cancel: Some(if app.discovering { "Searching…" } else { "Find Scanners" }),
            cancel_enabled: !app.discovering,
            ..Default::default()
        },
    );
    match r.choice {
        Some(kit::Choice::Primary) => app.connect_discovered(),
        Some(kit::Choice::Cancel) => app.discover(),
        _ => {}
    }
}

/// The reason a grey control gives in its tooltip. A kit button is drawn grey but is not disabled
/// for egui, which then shows only `on_hover_text`; an egui widget shows only the other one.
pub(crate) fn grey_because(r: egui::Response, why: &str) -> egui::Response {
    r.on_hover_text(why).on_disabled_hover_text(why)
}

/// Hover text of Continue Pass: it is for an object that has not moved.
pub(crate) const CONTINUE_HELP: &str =
    "Capture more into this pass. Only if the object has not moved: the scanner first finds its place on the scanned part (nothing is added until it does). If you moved the object, start a new pass: it is a fresh scan.";

/// The name of pass `id`, for reports.
fn pass_name(app: &ScanCraftApp, id: u32) -> String {
    app.passes.iter().find(|p| p.id == id).map(|p| p.name.clone()).unwrap_or_else(|| format!("Pass {id}"))
}

/// The tooltip of an "Ambiguous" line in the Align All report: what is wrong and what to do.
/// `step` names where the card's Next Placement button for this rival is ("below", "under
/// Scan 2"); without one, Align Pass is the way to step through the placements.
fn ambiguity_tip(app: &ScanCraftApp, a: &alignment::PairAmbiguity, step: Option<&str>) -> String {
    let rival = a.agreement.map(|g| format!(" The strongest rival is {:.0}° and {:.0} mm away.", g.rotation_deg, g.offset_mm)).unwrap_or_default();
    let how = match step {
        Some(at) => format!("Next Placement {at} shows the other placement (the passes placed through it move along), and Accept takes what is shown"),
        None => "Align Pass steps through the placements of one pass".to_string(),
    };
    format!(
        "The part looks the same from more than one side (a plate, a box, a repeated pattern), so the placement through {} ↔ {} is a guess between them.{rival} \
         Markers or a table cue (a pass scanned on the same table) decide it. {how}; Point Pairs places a pass by hand.",
        pass_name(app, a.pair.0),
        pass_name(app, a.pair.1)
    )
}

/// The pass of `pair` that was placed from the other one and has its rival to step to (its
/// Next Placement button is in the card).
fn rival_owner(o: &alignment::AlignAllOutcome, pair: (u32, u32)) -> Option<&alignment::Placement> {
    o.placements.iter().find(|p| p.rival.is_some() && ((p.id, p.parent) == (pair.0, Some(pair.1)) || (p.id, p.parent) == (pair.1, Some(pair.0))))
}

/// The pass whose Next Placement button in the Align All card decides `a`, the ambiguity `p` was
/// placed through: `p` itself when it is the pass's own pair with its parent, else the pass of
/// that pair further up the tree. `None` when no button in the card steps that pair.
pub(crate) fn ambiguity_step_owner(o: &alignment::AlignAllOutcome, a: &alignment::PairAmbiguity) -> Option<u32> {
    rival_owner(o, a.pair).map(|q| q.id)
}

/// The verdict the Refine All preview shows for a refined pass: the verdict the pass has after
/// Accept. Refine All keeps the doubt, the weak flag and the direction check of the pass, so the
/// preview must not show Good where Accept would not.
pub(crate) fn refined_verdict(app: &ScanCraftApp, id: u32, q: &scancraft_align::Quality) -> scancraft_align::Verdict {
    let pass = app.passes.iter().find(|p| p.id == id);
    let doubt = pass.and_then(|p| p.meta.alignment.doubt());
    let weak = q.weak || pass.and_then(|p| p.meta.alignment.quality()).is_some_and(|q| q.weak);
    AlignState::Aligned {
        method: crate::project::AlignMethod::Refined,
        quality: Some(scancraft_align::Quality { weak, ..*q }),
        doubt,
        check: pass.and_then(|p| p.meta.alignment.check()),
        wall: pass.and_then(|p| p.meta.alignment.wall()),
    }
    .verdict()
    .unwrap_or(scancraft_align::Verdict::Good)
}

/// Lines that belong to the line above: indented by the width of a status line's dot.
fn indented<R>(ui: &mut egui::Ui, add: impl FnOnce(&mut egui::Ui) -> R) -> R {
    let t = Tokens::get();
    egui::Frame::NONE.inner_margin(Margin { left: t.space_14 as i8, ..Margin::ZERO }).show(ui, add).inner
}


/// Align All or Refine All waiting for a decision: per pass and per pair, then Accept / Reject.
/// Whether the Align All card shows a doubt line under a pass: every doubt but a plain ambiguity
/// (that one has its own line) and but an alternative (the pass reads "placed" then), so a
/// contested or unsurely placed pass says why before Accept.
fn doubt_line(d: &crate::project::PlacementDoubt) -> bool {
    d.weak_wall || d.contested || d.uncertain_pair
}

/// The colour of a measured pair in the Pairs list: never the green of a clear one when the pair
/// is a guess or its verdict is not Good.
fn pair_colour(e: &alignment::EdgeReport, t: &Tokens) -> egui::Color32 {
    if e.is_guess() || e.verdict != Some(scancraft_align::Verdict::Good) { t.warning } else { t.agent_ok }
}

pub(crate) fn poses_preview_body(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let mut field = std::mem::take(&mut app.wall_field);
    let mut again = false;
    let Some(preview) = &app.poses_preview else { return };
    let mut switch: Option<u32> = None;
    match &preview.proposal {
        Proposal::AlignAll(o) => {
            kit::section_heading(ui, "Align All");
            let reference = o.placements.iter().find(|p| p.reference).map(|p| pass_name(app, p.id));
            kit::row_with_response(ui, "Reference", |ui| kit::value_text(ui, &dash(reference), false)).1.on_hover_text(
                "The pass the other placements are relative to; it does not move. Make Reference in a pass's context menu changes it.",
            );
            let note = if o.moved().next().is_none() {
                "Every pass was aligned against every other; none could be placed."
            } else {
                "Every pass was aligned against every other; the passes are shown in their colours where they would go."
            };
            kit::note(ui, note);
            ui.add_space(t.space_4);
            for (i, p) in o.placements.iter().enumerate() {
                let name = pass_name(app, p.id);
                if i > 0 {
                    ui.add_space(t.space_4);
                }
                let (text, colour) = match (p.reference, p.pose, p.quality) {
                    (true, _, _) => ("reference".to_string(), t.accent),
                    (false, None, _) => ("could not be placed".to_string(), t.error),
                    (false, Some(_), q) => {
                        let from = p.parent.map(|id| format!(" · from {}", pass_name(app, id))).unwrap_or_default();
                        // A pass placed through a pair that was not measured but composed along the
                        // tree: its RMS says so, or the figure reads as a direct measurement.
                        let composed = p.parent.and_then(|parent| {
                            o.edges.iter().find_map(|e| match &e.kind {
                                EdgeKind::Composed { via } if (e.from, e.to) == (p.id, parent) || (e.from, e.to) == (parent, p.id) => {
                                    Some(via.iter().map(|id| pass_name(app, *id)).collect::<Vec<_>>().join(" → "))
                                }
                                _ => None,
                            })
                        });
                        let composed = composed.map(|via| format!(" · composed via {via}")).unwrap_or_default();
                        // A rival placement is shown for this pass or one it hangs from: nothing measured it here.
                        let q = if p.moved_from_measured() { None } else { q };
                        match q {
                            Some(q) => {
                                let verdict = o.verdict_of(p).unwrap_or(q.verdict());
                                (format!("{}{from}{composed}", quality_summary_as(&q, verdict)), verdict_colour(verdict, &t))
                            }
                            None => (format!("placed{from}{composed}"), t.warning),
                        }
                    }
                };
                // The pass name on a full-width line of its own (passes named alike differ only
                // at the end, which a label column cuts off); everything about the pass goes under
                // it, indented, so the verdict, the Ambiguous line and the Placement controls never
                // read as the next pass's, and the verdict wraps across the card's width.
                kit::item_heading(ui, &name);
                indented(ui, |ui| {
                    kit::status_line(ui, &text, colour);
                    if let Some(d) = crate::app::project_ops::align_all_doubt(o, p).filter(doubt_line) {
                        let wall = p.shown_wall();
                        ui.scope(|ui| kit::status_line(ui, &d.headline_for(wall.as_ref()), t.warning)).response.on_hover_text(doubt_tip(d, wall.as_ref()));
                    }
                    if let Some(a) = p.ambiguity {
                        // "below" only when the ambiguous pair is this pass's own (its button is right here).
                        let step = ambiguity_step_owner(o, &a).map(|owner| if owner == p.id { "below".to_string() } else { format!("under {}", pass_name(app, owner)) });
                        let tip = ambiguity_tip(app, &a, step.as_deref());
                        ui.scope(|ui| kit::status_line(ui, &format!("Ambiguous · another placement fits almost as well ({:.0} %)", a.ratio * 100.0), t.warning)).response.on_hover_text(tip);
                    }
                    if let Some(w) = p.shown_wall() {
                        through_wall_lines(ui, &w);
                    }
                    if let Some(mm) = p.weak {
                        ui.scope(|ui| kit::status_line(ui, &format!("Weakly held · a rim-only overlap lets it slide; re-fitted {mm:.1} mm against the other passes"), t.warning)).response.on_hover_text(WEAK_TIP);
                    }
                    // Its own pair has a rival: step to it (the passes hanging from this one move along).
                    if let Some(r) = p.rival {
                        let which = if r.chosen { format!("2 of 2 · {:.0} %", r.ratio * 100.0) } else { "1 of 2 · best".to_string() };
                        let parent = p.parent.map(|id| pass_name(app, id)).unwrap_or_else(|| "the pass it was placed from".to_string());
                        kit::row_with_response(ui, "Placement", |ui| kit::value_text(ui, &which, false)).1.on_hover_text(format!(
                            "The placement of {name} against {parent}. The percentage is the rival's score over the best placement's (judged the way the Ambiguous line is); the rival is never shown as Good."
                        ));
                        if kit::wide_button(ui, "Next Placement", Button::Normal, true).on_hover_text(format!("Show the other placement of {name}; the passes placed through it move along. Accept takes what is shown.")).clicked() {
                            switch = Some(p.id);
                        }
                    }
                });
            }
            let unplaced: Vec<String> = o.placements.iter().filter(|p| !p.reference && p.pose.is_none()).map(|p| pass_name(app, p.id)).collect();
            if o.moved().next().is_none() {
                kit::status_line(ui, "No pass could be placed, so there is nothing to accept: the pairs below say why. Try Align Pass on each pass, or Point Pairs.", t.error);
            } else if !unplaced.is_empty() {
                let it = if unplaced.len() == 1 { "it" } else { "them" };
                kit::status_line(ui, &format!("{} could not be placed: after Accept, use Align Pass or Point Pairs for {it}.", unplaced.join(", ")), t.warning);
            }
            again = wall_thickness_form(app, &mut field, ui);
            kit::section(ui, "align_all_pairs", "Pairs", true, |ui| {
                for e in &o.edges {
                    let pair = format!("{} ↔ {}", pass_name(app, e.from), pass_name(app, e.to));
                    let fit = e.quality.map(|q| format!(" · {}", quality_summary_as(&q, e.shown_verdict().unwrap_or(q.verdict())))).unwrap_or_default();
                    let (text, colour) = match &e.kind {
                        // A pair with a rival, or through a wall of unknown thickness, is a guess: never the green of a clear one.
                        EdgeKind::Placed => (format!("{pair}: measured, places a pass{fit}"), pair_colour(e, &t)),
                        EdgeKind::Confirmed => (format!("{pair}: measured, agrees{fit}"), pair_colour(e, &t)),
                        EdgeKind::Composed { via } => {
                            let via: Vec<String> = via.iter().map(|id| pass_name(app, *id)).collect();
                            (format!("{pair}: composed via {}{fit}", via.join(" → ")), e.shown_verdict().map_or(t.text_dim, |v| verdict_colour(v, &t)))
                        }
                        EdgeKind::Rejected(reason) => (format!("{pair}: rejected, {reason}"), t.error),
                    };
                    kit::status_line(ui, &text, colour);
                    if let Some(w) = e.through_wall {
                        indented(ui, |ui| ui.scope(|ui| kit::status_line(ui, &through_wall_line(&w), t.text)).response.on_hover_text(through_wall_tip(&w)));
                    }
                    if let Some(a) = e.ambiguity {
                        let step = rival_owner(o, a.pair).map(|q| format!("under {}", pass_name(app, q.id)));
                        let tip = ambiguity_tip(app, &a, step.as_deref());
                        let text = match e.kind {
                            EdgeKind::Composed { .. } => format!("Ambiguous · placed through a pair with a rival ({:.0} %)", a.ratio * 100.0),
                            _ => format!("Ambiguous · another placement fits almost as well ({:.0} %)", a.ratio * 100.0),
                        };
                        indented(ui, |ui| ui.scope(|ui| kit::status_line(ui, &text, t.warning)).response.on_hover_text(tip));
                    }
                    // Next Placement showed the pair's rival: the fit above is the best one's.
                    if let Some(r) = rival_owner(o, (e.from, e.to)).and_then(|q| q.rival).filter(|r| r.chosen && matches!(e.kind, EdgeKind::Placed)) {
                        indented(ui, |ui| kit::status_line(ui, &format!("Shown: the other placement ({:.0} %), not measured · the fit above is the best one's", r.ratio * 100.0), t.warning));
                    }
                    if let Some(note) = other_way_note(e) {
                        indented(ui, |ui| kit::note(ui, &note));
                    }
                }
                if let Some(r) = o.refine {
                    let mm = |v: Option<f32>| v.map_or("—".to_string(), |v| format!("{v:.2} mm"));
                    let text = if r.kept {
                        format!("Refined together: median pair error {} → {}", mm(r.before_mm), mm(r.after_mm))
                    } else {
                        format!("Joint refinement skipped: it made the fit worse ({} → {})", mm(r.before_mm), mm(r.after_mm))
                    };
                    ui.add_space(t.space_4);
                    kit::note(ui, &text);
                }
            });
        }
        Proposal::Refine(r) => {
            kit::section_heading(ui, "Proposed refinement");
            let mm = |v: Option<f32>| v.map_or("—".to_string(), |v| format!("{v:.2} mm"));
            kit::row(ui, "Pair error", |ui| kit::value_text(ui, &format!("{} → {} (median)", mm(r.median_before()), mm(r.median_after())), false));
            kit::section(ui, "refine_pairs", "Pairs", true, |ui| {
                for e in &r.edges {
                    let (b, a) = (e.error_before(), e.error_after());
                    let colour = if a <= b + 0.005 { t.agent_ok } else { t.warning };
                    let fmt = |v: f32| if v.is_finite() { format!("{v:.2}") } else { "—".into() };
                    let wall = e.thickness_mm.map(|w| format!(" · wall {w:.2} mm")).unwrap_or_default();
                    kit::status_line(ui, &format!("{} ↔ {}: {} → {} mm{wall}", pass_name(app, e.a), pass_name(app, e.b), fmt(b), fmt(a)), colour);
                }
            });
            kit::section(ui, "refine_passes", "Passes after", true, |ui| {
                for (id, q) in &r.qualities {
                    // A guess stays a guess after refining: the verdict the pass gets on Accept.
                    let v = refined_verdict(app, *id, q);
                    // Like the Align All rows: the full name on its own line, the verdict under it.
                    kit::item_heading(ui, &pass_name(app, *id));
                    indented(ui, |ui| {
                        kit::status_line(ui, &quality_summary_as(q, v), verdict_colour(v, &t));
                        if let Some((d, wall)) = app.passes.iter().find(|p| p.id == *id).and_then(|p| p.meta.alignment.doubt().map(|d| (d, p.meta.alignment.wall()))) {
                            ui.scope(|ui| kit::status_line(ui, &d.headline_for(wall.as_ref()), t.warning)).response.on_hover_text(doubt_tip(d, wall.as_ref()));
                        }
                    });
                }
            });
        }
    }
    app.wall_field = field;
    if again {
        app.place_wall_again(WallOf::AllPasses);
        return;
    }
    if let Some(id) = switch {
        app.switch_align_all_placement(id);
    }
}

/// The checkbox Flip and Move / Turn share.
fn fit_checkbox(ui: &mut egui::Ui, fit: &mut bool) {
    kit::checkbox(ui, "Fit from here", fit).on_hover_text("On: Apply fits the surfaces from where the pass is now, and keeps your placement when the fit leaves it. Off: the pass goes exactly where it is shown, and is never shown as Good. \
         A part that looks the same from several sides, or repeats, can also fit a quarter turn or one feature off: check the result in the view.");
}

/// Which pass a hand tool moves, and where it started from.
fn hand_head(ui: &mut egui::Ui, name: &str, from: crate::app::HandStart) {
    let t = Tokens::get();
    kit::row(ui, "Pass", |ui| kit::value_text(ui, name, false).on_hover_text(name));
    match from {
        crate::app::HandStart::Own => {}
        crate::app::HandStart::Proposal => kit::status_line(ui, "Starts from the proposed placement", t.text_dim),
        crate::app::HandStart::Centred => kit::status_line(ui, "Not aligned yet: starts in the middle of the model", t.warning),
    }
}

/// The job that measures the pass when a card opens has failed (the status line says why).
const NOT_MEASURED: &str = "The pass could not be measured. Cancel, then open the tool again.";

/// Flip: half a turn about one of the pass's own axes.
fn flip_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let measuring = app.busy.is_some();
    let Some(name) = app.hand.as_ref().map(|h| app.pass_name(h.pass)) else { return };
    let Some(h) = app.hand.as_mut() else { return };
    let t = Tokens::get();
    hand_head(ui, &name, h.from);
    let Some(axes) = h.axes else {
        kit::note(ui, if measuring { "Working out the pass's axes…" } else { NOT_MEASURED });
        return;
    };
    ui.add_space(t.space_4);
    for (i, name) in ["Long axis", "Middle axis", "Short axis"].into_iter().enumerate() {
        let label = format!("{name} · {:.0} mm", axes.size_mm[i]);
        let kind = if h.flip_axis == i { Button::Primary } else { Button::Normal };
        if kit::wide_button(ui, &label, kind, true).on_hover_text("Turn the pass half way round about this axis of its own box").clicked() {
            h.flip_axis = i;
        }
    }
    ui.add_space(t.space_4);
    fit_checkbox(ui, &mut h.fit);
    ui.add_space(t.space_4);
    kit::note(ui, "The pass is shown turned over: pick the axis that looks right, then Apply. If things from the table are still in the pass, clean it first.");
}

/// Move / Turn: along and about the project axes, by numbers or arrow keys.
fn move_turn_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let measuring = app.busy.is_some();
    let Some(name) = app.hand.as_ref().map(|h| app.pass_name(h.pass)) else { return };
    let axes = crate::app::place_ops::arrow_axes(&app.camera.view_matrix());
    let Some(h) = app.hand.as_mut() else { return };
    let t = Tokens::get();
    hand_head(ui, &name, h.from);
    if h.axes.is_none() {
        kit::note(ui, if measuring { "Measuring the pass…" } else { NOT_MEASURED });
        return;
    }
    const NAMES: [&str; 3] = ["X", "Y", "Z"];
    kit::section_heading(ui, "Move");
    for (name, v) in NAMES.iter().zip(&mut h.move_mm) {
        kit::row(ui, name, |ui| ui.add(egui::DragValue::new(v).speed(0.1).range(-5000.0..=5000.0).max_decimals(2).suffix(" mm")));
    }
    kit::section_heading(ui, "Turn");
    for (name, v) in NAMES.iter().zip(&mut h.turn_deg) {
        kit::row(ui, name, |ui| ui.add(egui::DragValue::new(v).speed(0.2).range(-360.0..=360.0).max_decimals(2).suffix(" °")));
    }
    let mut keys = usize::from(h.keys_turn);
    let sign = |s: f32| if s < 0.0 { "-" } else { "+" };
    let tip = format!(
        "Arrow keys: 1 mm or 1° a press, with Shift 10. In this view Right is {}{}, Up is {}{} and Page Up (towards you) is {}{}.",
        sign(axes[0].1),
        NAMES[axes[0].0],
        sign(axes[1].1),
        NAMES[axes[1].0],
        sign(axes[2].1),
        NAMES[axes[2].0]
    );
    ui.scope(|ui| {
        kit::row(ui, "Arrow keys", |ui| {
            if kit::segmented(ui, &mut keys, &["Move", "Turn"], &[], &[]) {
                h.keys_turn = keys == 1;
            }
        })
    })
    .response
    .on_hover_text(tip);
    let changed = h.move_mm != [0.0; 3] || h.turn_deg != [0.0; 3];
    if kit::wide_button(ui, "Reset Numbers", Button::Normal, changed).on_hover_text(if changed { "Back to where the pass was when the tool opened" } else { "Nothing was changed yet" }).clicked() {
        h.move_mm = [0.0; 3];
        h.turn_deg = [0.0; 3];
    }
    ui.add_space(t.space_4);
    fit_checkbox(ui, &mut h.fit);
    ui.add_space(t.space_4);
    kit::note(ui, "Turns are about the middle of the pass, along the project's axes: X first, then Y, then Z.");
}

/// Two Sides: the pass on the other face of a wall.
fn two_sides_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let Some(pass) = app.hand.as_ref().map(|h| h.pass) else { return };
    let name = app.pass_name(pass);
    let others: Vec<(u32, String)> = app.passes.iter().filter(|p| p.id != pass && p.meta.alignment.is_placed()).map(|p| (p.id, p.name.clone())).collect();
    let Some(h) = app.hand.as_mut() else { return };
    let t = Tokens::get();
    hand_head(ui, &name, h.from);
    let options: Vec<&str> = others.iter().map(|(_, n)| n.as_str()).collect();
    let mut chosen = others.iter().position(|(id, _)| Some(*id) == h.onto).unwrap_or(0);
    kit::row(ui, "Other side", |ui| {
        if kit::dropdown(ui, "two_sides_onto", &mut chosen, &options, &[]) {
            h.onto = others.get(chosen).map(|(id, _)| *id);
        }
    });
    let mut range = usize::from(h.wall_range);
    kit::row(ui, "Thickness", |ui| {
        if kit::segmented(ui, &mut range, &["About", "From - to"], &[], &[]) {
            h.wall_range = range == 1;
        }
    });
    let field = |ui: &mut egui::Ui, label: &str, v: &mut f32| {
        kit::row(ui, label, |ui| ui.add(egui::DragValue::new(v).speed(0.05).range(scancraft_align::quality::WALL_MIN_MM..=scancraft_align::quality::WALL_MAX_MM).max_decimals(2).suffix(" mm")));
    };
    if h.wall_range {
        field(ui, "From", &mut h.wall_from_mm);
        field(ui, "To", &mut h.wall_to_mm);
    } else {
        field(ui, "Wall", &mut h.wall_mm);
    }
    ui.add_space(t.space_4);
    kit::note_with_tip(
        ui,
        "For two passes that saw the two faces of one wall and share no surface.",
        "Apply searches for the placement that puts them back to back at this distance. About allows 0.8 mm more or less; the result says when the scans fit another thickness better.",
    );
}

fn align_body(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    if app.orient_preview.is_some() {
        crate::ui_orient::orient_preview_body(app, ui);
        return;
    }
    if app.poses_preview.is_some() {
        poses_preview_body(app, ui);
        return;
    }
    // A proposed alignment waits for a decision.
    if let Some(preview) = &app.align_preview {
        let name = app.passes.iter().find(|p| p.id == preview.pass).map(|p| p.name.clone()).unwrap_or_default();
        let q = preview.alignment.quality;
        let check = preview.check;
        let verdict = preview.verdict();
        let hand = preview.hand;
        let pass = preview.pass;
        let method = preview.method.label();
        let by_pairs = preview.method == crate::project::AlignMethod::PointPairs;
        kit::section_heading(ui, "Proposed alignment");
        kit::row(ui, "Pass", |ui| kit::value_text(ui, &name, false));
        kit::row(ui, "Method", |ui| kit::value_text(ui, method, false));
        quality_rows(ui, &q, verdict);
        if let Some(c) = check {
            // No search ran for a placement by hand or from point pairs: there is no other direction and
            // there are no runs to report.
            let searched = hand.is_none() && preview.method != crate::project::AlignMethod::PointPairs;
            if searched {
                let both = both_ways_text(&c);
                kit::row(ui, "Both ways", |ui| kit::value_text(ui, &both, !c.consistent));
            }
            let symmetry = (preview.placements.len() > 1).then(|| preview.placements[preview.shown.min(preview.placements.len() - 1)].symmetry).flatten();
            if let Some(w) = c.through_wall.filter(|w| w.tried > 0) {
                // The feature runs found nothing to agree with: the wall search did.
                kit::row(ui, "Found by", |ui| kit::value_text(ui, "Through the wall", false)).on_hover_text(through_wall_tip(&w));
            } else if symmetry.is_some() {
                // Feature runs do not produce this placement, so "0 of 6 agree" would read as a failure.
                kit::row(ui, "Found by", |ui| kit::value_text(ui, "Symmetry search", false)).on_hover_text(format!(
                    "This placement comes from the symmetry search, not from the feature runs ({} of {} runs agree with it): {}.",
                    c.agreeing,
                    c.runs,
                    alignment::placement_how(symmetry, None)
                ));
            } else if let Some(h) = hand {
                let how = match h {
                    _ if preview.shown > 0 => "Another place that fits",
                    crate::app::HandResult::Fitted { .. } => "Fitted from where you put it",
                    _ => "Where you put it",
                };
                kit::row(ui, "Placed", |ui| kit::value_text(ui, how, false));
            } else if searched {
                kit::row(ui, "Runs", |ui| kit::value_text(ui, &format!("{} of {} agree", c.agreeing, c.runs), true));
            }
            if c.reverse.contradicted() {
                kit::status_line(ui, "Seen from the other pass this fit contradicts what was measured.", t.error);
            }
            if let Some(w) = c.through_wall {
                through_wall_lines(ui, &w);
            }
            if let Some(crate::app::HandResult::Wall { misfit: Some(m), .. }) = hand.filter(|_| preview.shown == 0) {
                kit::status_line(ui, &format!("A guess: {}", m.text()), t.warning);
            }
            if let Some(a) = c.ambiguity {
                // The headline says what is wrong; the tooltip what to do about it.
                let rival_rms = if a.rival.quality.rmse_mm.is_finite() { format!(", RMS {:.2} mm", a.rival.quality.rmse_mm) } else { String::new() };
                let why = ambiguity_why(a.before);
                let tip = format!(
                    "{why}\
                     The strongest rival is {:.0}° and {:.0} mm away{rival_rms}. Step through the placements and check each in the view. \
                     Markers or a table cue (a pass scanned on the same table) decide it; Point Pairs places the pass by hand.",
                    a.agreement.rotation_deg, a.agreement.offset_mm
                );
                ui.scope(|ui| kit::status_line(ui, &format!("Ambiguous · {}", a.words()), t.warning)).response.on_hover_text(tip);
            }
            if verdict != scancraft_align::Verdict::Good {
                let shown = |d: &crate::project::PlacementDoubt| d.weak_wall || (hand.is_some() && (d.by_hand || (c.ambiguity.is_none() && preview.shown == 0)));
                if let Some(d) = crate::app::project_ops::preview_doubt(preview).filter(shown) {
                    ui.scope(|ui| kit::status_line(ui, &d.headline_for(c.through_wall.as_ref()), t.warning)).response.on_hover_text(doubt_tip(d, c.through_wall.as_ref()));
                }
            }
            if !c.object_only {
                kit::note(ui, "Aligned with the whole scene (table included).");
            }
        }
        let mut step = false;
        if preview.placements.len() > 1 {
            let shown = &preview.placements[preview.shown.min(preview.placements.len() - 1)];
            let n = preview.placements.len();
            let first = preview.first_placement();
            let which = if preview.shown == 0 { format!("{} of {n} · {first}", preview.shown + 1) } else { format!("{} of {n} · {}", preview.shown + 1, crate::project::share_words(shown.score_ratio)) };
            kit::row(ui, "Placement", |ui| kit::value_text(ui, &which, false)).on_hover_text(format!("{}: {}. The percentage is its score over the first placement's; an alternative is never shown as Good.", if preview.shown > 0 { "Alternative placement" } else if first == "best" { "Best placement" } else { "The fit nearest to where you put the pass" }, alignment::placement_how(shown.symmetry, shown.check.through_wall.as_ref())));
            step = kit::wide_button(ui, "Next Placement", Button::Normal, true).on_hover_text("Show the next placement the search found; after the last the first one is shown again. Accept takes the one shown.").clicked();
        }
        let mut field = std::mem::take(&mut app.wall_field);
        let again = wall_thickness_form(app, &mut field, ui);
        app.wall_field = field;
        if again {
            app.place_wall_again(WallOf::Proposal(pass));
            return;
        }
        ui.add_space(t.space_4);
        match verdict {
            scancraft_align::Verdict::Good => {
                kit::note(ui, "The pass is shown in its colour where it would go. It fits closely and hides nothing that was measured.");
            }
            scancraft_align::Verdict::Fair => {
                kit::note_with_tip(
                    ui,
                    "Check the fit in the view before accepting.",
                    if hand.is_some() {
                        "The overlap is small, the surfaces do not agree everywhere, or no fit confirms the placement."
                    } else {
                        "The overlap is small, the surfaces do not agree everywhere, aligning the other way round gives another result, or the thickness of the wall is not certain."
                    },
                );
            }
            scancraft_align::Verdict::Poor => {
                kit::note_with_tip(
                    ui,
                    if by_pairs { "This looks wrong; check the picked pairs or pick others." } else { "This looks wrong; try Point Pairs instead." },
                    "Little overlap, it puts surface where the scanner saw through, below the table or through the other surface.",
                );
            }
        }
        if step {
            app.next_placement();
        }
        return;
    }
}

/// Make Solid's offset summary, one short line per item with the full reason in a tooltip (the
/// tool card, and the Mesh card while the mesh is Make Solid's result). Nothing without a summary.
pub(crate) fn offsets_section(app: &ScanCraftApp, ui: &mut egui::Ui) {
    let Some(lines) = &app.solid_offsets else { return };
    let t = Tokens::get();
    ui.add_space(t.space_6);
    kit::section_heading(ui, "Offsets");
    for line in lines {
        let row = kit::status_row(ui, &line.label, &line.text, if line.problem { t.warning } else { t.form_success });
        if let Some(tip) = &line.tip {
            row.on_hover_text(tip);
        }
    }
}

/// Facts about the browser selection, below the stage settings.
fn selection_section(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let Some(node) = app.selection else { return };
    let title = match node {
        Node::Device | Node::Frame(..) => return,
        Node::Pass(_) => "Selected pass",
        Node::Merged => "Merged model",
        Node::Mesh => return,
    };
    let mut continue_pass = None;
    let mut weight_change = None;
    let mut include_change = None;
    let mut scale = None;
    let mut scale_tool = None;
    let mut reset = None;
    let mut keep_whole = None;
    let mut again = None;
    let mut field = std::mem::take(&mut app.wall_field);
    kit::section(ui, "selection", title, true, |ui| match node {
        Node::Pass(id) => {
            let Some(p) = app.passes.iter().find(|p| p.id == id) else { return };
            kit::row(ui, "Name", |ui| kit::value_text(ui, &p.name, false));
            // Every pass says where it came from (a captured pass used to have no row at all).
            let source = match (&p.meta.origin, &p.meta.device) {
                (crate::project::PassOrigin::Captured, Some(d)) => format!("Captured with {}", d.model),
                (origin, _) => origin.label(),
            };
            // The row cuts a long source path: the whole label is in its tooltip.
            kit::row(ui, "Source", |ui| kit::value_text(ui, &source, false).on_hover_text(&source));
            kit::row(ui, "Points", |ui| kit::value_text(ui, &thousands(p.layer.len()), false));
            let b = p.layer.cloud.bbox;
            let size = if b.is_empty() { "—".to_string() } else { let e = b.max - b.min; format!("{:.0} × {:.0} × {:.0} mm", e.x, e.y, e.z) };
            let precise = if b.is_empty() { size.clone() } else { let e = b.max - b.min; format!("{:.3} × {:.3} × {:.3}", e.x, e.y, e.z) };
            if let Some(surface) = &p.surface {
                let tiny = crate::imports::largest_extent(surface) < crate::imports::METRES_MAX_EXTENT;
                kit::row(ui, "Size", |ui| kit::value_text(ui, if tiny { &precise } else { &size }, false));
                if tiny {
                    kit::status_line(ui, "Under 2 units across: probably in metres", Tokens::get().warning);
                    let why = app.edit_blocked();
                    if kit::wide_button(ui, "Convert Metres to mm", Button::Primary, why.is_none()).on_hover_text(why.unwrap_or("Multiply the coordinates by 1000")).clicked() {
                        scale = Some(id);
                    }
                    ui.add_space(Tokens::get().space_4);
                }
                let why = app.scale_blocked(Some(id));
                if kit::wide_button(ui, "Scale from Lengths…", Button::Normal, why.is_none()).on_hover_text(why.unwrap_or("Pick lengths on the pass, then type their true distances")).clicked() {
                    scale_tool = Some(id);
                }
            } else {
                kit::row(ui, "Size", |ui| kit::value_text(ui, &size, false));
                kit::row(ui, "Frames", |ui| kit::value_text(ui, &thousands(p.frames as usize), false));
                let kept = p.kept_keyframes();
                let stored = p.shown_frames().count();
                kit::row(ui, "Keyframes", |ui| kit::value_text(ui, &if kept == stored { thousands(stored) } else { format!("{} of {} kept", thousands(kept), thousands(stored)) }, false));
                let setup = crate::scan_modes::summary(&p.meta.scan_config, app.modes(), app.pass_has_colour(&p.meta.scan_config));
                kit::row(ui, "Setup", |ui| kit::value_text(ui, &setup, false)).on_hover_text("The settings this pass was captured with");
                if let Some(lines) = app.mixed_settings(p.id) {
                    kit::row(ui, "Mixed settings", |ui| kit::value_text(ui, &format!("{} sessions differ", lines.len()), false)).on_hover_text(lines.join("\n"));
                }
                capture_rows(app, ui, p);
                if let Some(again) = &p.meta.tracked_again {
                    let text = format!("{} frames, {} before", thousands(again.frames as usize), thousands(again.frames_before as usize));
                    kit::row(ui, "Tracked again", |ui| kit::value_text(ui, &text, false)).on_hover_text(again.words());
                }
                if let Some(checked) = &p.meta.pass_checked {
                    let text = format!("{} moved, {} set aside", thousands(checked.moved as usize), thousands(checked.set_aside as usize));
                    kit::row(ui, "Checked", |ui| kit::value_text(ui, &text, false)).on_hover_text(checked.words());
                }
            }
            let t = Tokens::get();
            // The doubt has its own line below: the label does not say it twice.
            kit::status_row(ui, "Alignment", &p.meta.alignment.label_without_doubt(), align_colour(p.meta.alignment, &t));
            match (p.meta.alignment, p.meta.alignment.verdict()) {
                (AlignState::Aligned { quality: Some(q), .. }, Some(v)) => quality_rows(ui, &q, v),
                // A rival accepted in Align All: nothing measured the pass where it is.
                (_, Some(v)) => {
                    kit::status_row(ui, "Verdict", &format!("{} · not measured at this placement", v.label()), verdict_colour(v, &t));
                }
                _ => {}
            }
            if p.meta.tracked_again.as_ref().is_some_and(|a| a.quality_is_old(p.meta.alignment.quality())) {
                kit::note(ui, "Measured before Track Again, on the old surface. Align or refine to measure it again.");
            }
            if p.meta.alignment.quality().is_some_and(|q| q.weak) {
                ui.scope(|ui| kit::status_line(ui, "Weakly held · the overlap does not pin this pass; it is never shown as Good", t.warning)).response.on_hover_text(WEAK_TIP);
            }
            if let Some(w) = p.meta.alignment.wall() {
                through_wall_lines(ui, &w);
            }
            if let Some(d) = p.meta.alignment.doubt() {
                let wall = p.meta.alignment.wall();
                ui.scope(|ui| kit::status_line(ui, &d.headline_for(wall.as_ref()), t.warning)).response.on_hover_text(doubt_tip(d, wall.as_ref()));
            }
            // While a proposal waits, its card has the field.
            if app.align_preview.is_none() && app.poses_preview.is_none() && wall_thickness_form(app, &mut field, ui) {
                again = Some(id);
            }
            // A placement by hand or from point pairs had no search, so no other direction to compare with.
            let by_hand = matches!(p.meta.alignment, AlignState::Aligned { method: crate::project::AlignMethod::ByHand | crate::project::AlignMethod::PointPairs, .. });
            // The contradiction the preview showed stays on the card after Accept, for every method.
            if p.meta.alignment.check().is_some_and(|c| c.reverse.contradicted()) {
                kit::status_line(ui, "Seen from the other pass this placement contradicts what was measured.", t.error);
            }
            if let Some(c) = p.meta.alignment.check().filter(|_| !by_hand) {
                // Kept with the accepted pose (Align Pass): the check the card showed before Accept.
                let text = both_ways_text(&c);
                kit::row(ui, "Both ways", |ui| kit::value_text(ui, &text, !c.consistent)).on_hover_text(
                    "Whether aligning the other way round lands on this placement. \
                     \"Confirmed by a fit from the other pass\" is a seeded fit of the other pass onto this one, settling back on the same pose.",
                );
            }
            if p.meta.object_set {
                kit::row(ui, "Object", |ui| kit::value_text(ui, "Set by you: Merge takes the pass as it is", false));
            } else if let Some(m) = crate::isolation::cached_matching(&p.mask) {
                let text = crate::isolation::describe(&m);
                kit::status_row(ui, "Object", &text, Tokens::get().form_dim);
                // The choice may be wrong: say why, and let the user keep the pass as it is.
                if let Some(note) = crate::isolation::unsure_note(&m).filter(|_| !m.fallback) {
                    kit::status_line(ui, note, Tokens::get().warning);
                    let why = app.edit_blocked();
                    if kit::wide_button(ui, "Keep Whole Pass", Button::Normal, why.is_none()).on_hover_text(why.unwrap_or("The pass holds only the object: Merge takes every point")).clicked() {
                        keep_whole = Some(id);
                    }
                }
            } else {
                // No row used to appear until Clean's preview happened to compute the choice.
                kit::row(ui, "Object", |ui| kit::value_text(ui, "Not worked out yet", true))
                    .on_hover_text("Clean works out which points are the object, and so do Merge, Align and Make Solid when they need it.");
            }
            kit::row(ui, "Cleaning", |ui| kit::value_text(ui, if p.is_cleaned() { "Cleaned" } else { "As scanned" }, !p.is_cleaned()));
            let why = app.edit_blocked();
            // Also for a pass whose object was accepted whole: resetting takes that choice back.
            if p.has_cleaning_to_reset() && kit::wide_button(ui, "Reset Cleaning", Button::Normal, why.is_none()).on_hover_text(why.unwrap_or("Take the pass back to how it was scanned or imported")).clicked() {
                reset = Some(id);
            }
            let (mut weight, mut included) = (p.meta.weight, p.meta.included);
            let changes = ui.add_enabled_ui(why.is_none(), |ui| {
                if kit::slider_row(ui, "Merge weight", &mut weight, 0.5..=5.0, 1, "").changed() {
                    weight_change = Some((id, weight));
                }
                if kit::checkbox(ui, "Include in Merge", &mut included).changed() {
                    include_change = Some((id, included));
                }
            });
            if let Some(why) = why {
                changes.response.on_disabled_hover_text(why);
            }
            ui.add_space(Tokens::get().space_4);
            if !p.is_fixed() {
                let refusal = app.continue_refusal(id);
                // A continue runs on the pass's own settings: say so when the card shows others.
                let hover = refusal.clone().unwrap_or_else(|| match app.setup_differs_from_pass(id) {
                    Some(own) => format!("{CONTINUE_HELP}\n\nRuns on this pass's scan mode, tracking, object, motion and detail ({own}); exposure and depth window come from the setup."),
                    None => CONTINUE_HELP.to_string(),
                });
                if kit::wide_button(ui, "Continue Pass", Button::Normal, refusal.is_none()).on_hover_text(hover).clicked() {
                    continue_pass = Some(id);
                }
            }
            // Deleting a pass is in its context menu in the browser, where passes are managed.
        }
        Node::Merged => {
            let Some(m) = &app.merged else { return };
            kit::row(ui, "Points", |ui| kit::value_text(ui, &thousands(m.layer.len()), false));
            let from = app.merged_from(m);
            kit::row(ui, "From", |ui| kit::value_text(ui, &from, false));
            kit::note(ui, &m.summary);
        }
        _ => {}
    });
    app.wall_field = field;
    if let Some(id) = again {
        app.place_wall_again(WallOf::Pass(id));
    }
    if let Some(id) = scale {
        app.scale_pass(id, 1000.0);
    }
    if let Some(id) = scale_tool {
        app.open_tool(Tool::Scale(id));
    }
    if let Some(id) = keep_whole {
        app.keep_whole_pass(id);
    }
    if let Some(id) = reset {
        app.reset_cleaning_of(&[id]);
    }
    if let Some((id, w)) = weight_change {
        app.set_weight(id, w);
    }
    if let Some((id, on)) = include_change {
        app.set_included(id, on);
    }
    if let Some(id) = continue_pass {
        app.stage = Stage::Scan;
        app.continue_scan(id);
    }
}

/// The laser settings in a few words for the summaries (Scan card, Scan Setup) while lasers
/// capture: "0.95 ms" (laser exposure), "automatic", "power 6", or "preset" where the scanner
/// offers no laser setting; `None` in the other modes.
pub fn laser_summary(app: &ScanCraftApp) -> Option<String> {
    if !scanner_buttons::is_laser_light(app.settings_light()) {
        return None;
    }
    let parts: Vec<String> = app
        .laser_settings()
        .into_iter()
        .map(|(setting, control)| match (setting, control) {
            (_, CameraControl::Preset { .. }) => "preset".to_string(),
            (LaserSetting::Power, _) => format!("power {}", app.scan_config.laser_power),
            (LaserSetting::Exposure { .. }, _) => app.step_value_text(StepTarget::LaserExposure),
        })
        .collect();
    Some(if parts.is_empty() { "preset".to_string() } else { parts.join(", ") })
}

/// The camera view's settings, always shown above the image: exposure and gain (or why they do
/// nothing in this mode), the laser settings while lasers capture, and the depth range. The row
/// that the scanner's + and − change now is marked ([`kit::marked`]); M moves the mark.
#[cfg_attr(not(test), allow(dead_code))]
pub fn camera_controls(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    camera_controls_with(app, ui, false);
}

/// [`camera_controls`]; with `lock_line` (Capture Focus) the depth window, which cannot change
/// while capturing, is one line of text instead of two disabled sliders. Returns that line's
/// rectangle.
pub fn camera_controls_with(app: &mut ScanCraftApp, ui: &mut egui::Ui, lock_line: bool) -> Option<Rect> {
    let live = app.capture != Capture::Idle;
    let mut line = None;
    let control = app.camera_control();
    let laser_light = scanner_buttons::is_laser_light(app.settings_light());
    let target = app.step_target();
    // Compact rows: the settings column is 228 pt wide and every slider still needs a track.
    kit::compact(ui, |ui| kit::scope(ui, |ui| {
        if app.camera_adjustable() {
            let mut exposure_ms = app.scan_config.depth_exposure_us as f32 / 1000.0;
            let (changed, _) = kit::marked(ui, target == Some(StepTarget::Exposure), |ui| kit::slider_row(ui, "Exposure", &mut exposure_ms, 0.05..=20.0, 2, "ms").changed());
            if changed {
                app.change_camera(DeviceParam::DepthExposure((exposure_ms * 1000.0).round() as u32));
            }
            let mut gain = app.scan_config.depth_gain.clamp(1, 10);
            let (changed, _) = kit::marked(ui, target == Some(StepTarget::Gain), |ui| kit::slider_row(ui, "Gain", &mut gain, 1..=10, 0, "").changed());
            if changed {
                app.change_camera(DeviceParam::DepthGain(gain));
            }
            if live && control == CameraControl::NextStart {
                kit::note_with_tip(
                    ui,
                    "Exposure and gain apply when the next scan starts.",
                    "Over USB the scanner takes no settings while it streams: a change during a scan can stop the scanner.",
                );
            }
        } else if let CameraControl::Preset { why } = &control {
            // In the laser modes the laser rows below say what counts; the camera's preset
            // exposure is only a line there.
            kit::row(ui, "Exposure", |ui| kit::value_field(ui, "Preset", true)).on_hover_text(why.as_str());
            if !laser_light {
                kit::note(ui, why);
            }
        } else {
            kit::row(ui, "Exposure", |ui| kit::value_field(ui, "Automatic", true))
                .on_hover_text("This scanner sets exposure and gain itself in this mode; values sent to it have no effect.");
            kit::note(ui, "Exposed automatically by the scanner in this mode.");
        }
        if laser_light {
            laser_rows(app, ui, target);
        }
        if live && lock_line {
            let (near, far) = app.shown_window();
            let text = format!("Depth window: {near:.0}–{far:.0} mm (locked during capture)");
            let why = app.fixed_range_reason().unwrap_or_else(|| "The depth window (Near and Far) is set before capturing; stop to change it.".into());
            let r = kit::note_with_tip(ui, &text, &why);
            line = Some(r.rect);
        } else if let (Some((mut near, mut far)), Some(why)) = (app.fixed_range(), app.fixed_range_reason()) {
            // The laser lines take no window: the sliders show the range they really have.
            ui.add_enabled_ui(false, |ui| {
                kit::slider_row(ui, "Near", &mut near, 50.0..=600.0, 0, "mm").on_disabled_hover_text(why.as_str());
                kit::slider_row(ui, "Far", &mut far, 100.0..=1500.0, 0, "mm").on_disabled_hover_text(why.as_str());
            });
        } else {
        // Cross Lines + Color / Feature on a turntable: the lines have their fixed range, the window is the dots'.
        let dots = laser_light.then(|| app.dots_window_reason());
        ui.add_enabled_ui(!live, |ui| {
            let s = &mut app.settings;
            for (label, value, range) in [("Near", &mut s.min_mm, 50.0..=600.0), ("Far", &mut s.max_mm, 100.0..=1500.0)] {
                let r = kit::slider_row(ui, label, value, range, 0, "mm").on_disabled_hover_text("Set the depth range before capturing");
                if let Some(dots) = &dots {
                    r.on_hover_text(dots.as_str());
                }
            }
            if s.max_mm < s.min_mm + 20.0 {
                s.max_mm = s.min_mm + 20.0;
            }
        });
        }
        let camera_changed = app.camera_adjustable() && !app.camera_from_preset && scan_modes::preset(app.scan_config.light, app.scan_config.object).is_some();
        let laser_changed = laser_light && app.scan_config.laser_exposure_us.is_some();
        // During a capture that took the laser exposure live the scanner keeps it to the end:
        // Reset leaves it (and says so) instead of showing a value the scanner does not hold.
        let laser_kept = if laser_changed { app.laser_reset_blocked() } else { None };
        if camera_changed || laser_changed {
            ui.horizontal(|ui| {
                kit::note(ui, "Changed from the preset.");
                if let (false, Some(why)) = (camera_changed, laser_kept) {
                    ui.add_enabled(false, egui::Button::new("Reset").small()).on_disabled_hover_text(why);
                    return;
                }
                let tip = match (camera_changed, laser_changed && laser_kept.is_none()) {
                    (false, _) => "Back to the preset's laser exposure",
                    (true, true) => "Back to the preset's exposure, gain, laser exposure and depth range",
                    (true, false) if laser_kept.is_some() => "Back to the preset's exposure, gain and depth range; the laser exposure stays until this capture ends",
                    (true, false) => "Back to the preset's exposure, gain and depth range",
                };
                if ui.small_button("Reset").on_hover_text(tip).clicked() {
                    app.reset_to_preset();
                }
            });
        }
    }));
    line
}

/// The laser rows of the camera view: one per laser setting the scanner offers in this mode
/// (laser power 1-10, laser exposure in ms), read-only with the reason where it keeps the preset,
/// and a read-only "Preset" row where the scanner offers none.
fn laser_rows(app: &mut ScanCraftApp, ui: &mut egui::Ui, target: Option<StepTarget>) {
    let live = app.capture != Capture::Idle;
    let settings = app.laser_settings();
    if settings.is_empty() {
        kit::row(ui, "Laser", |ui| kit::value_field(ui, "Preset", true)).on_hover_text("This scanner offers no laser setting in this mode: the lasers run at the mode's preset.");
        return;
    }
    let mut next_start = false;
    for (setting, control) in settings {
        // "Laser" is the laser exposure (in ms; the tooltip names it); the power is "Power" (a
        // label wider than the compact rows' 54 pt would shorten its slider; the tooltip says
        // "Laser power").
        let label = match setting {
            LaserSetting::Power => "Power",
            LaserSetting::Exposure { .. } => "Laser",
        };
        if let CameraControl::Preset { why } = &control {
            kit::row(ui, label, |ui| kit::value_field(ui, "Preset", true)).on_hover_text(why.as_str());
            continue;
        }
        next_start |= live && control == CameraControl::NextStart;
        match setting {
            LaserSetting::Power => {
                let mut power = app.scan_config.laser_power.clamp(1, 10);
                let (changed, _) = kit::marked(ui, target == Some(StepTarget::LaserPower), |ui| kit::slider_row(ui, label, &mut power, 1..=10, 0, "").on_hover_text("Laser power (1-10)").changed());
                if changed {
                    app.change_laser(DeviceParam::LaserPower(power));
                }
            }
            LaserSetting::Exposure { min_us, max_us } => {
                let automatic = app.laser_exposure_automatic();
                let mut ms = app.laser_exposure_shown() as f32 / 1000.0;
                let hover = if automatic {
                    "Laser exposure: how long the laser lines are lit in each frame. The scanner adjusts it during the capture until you change it."
                } else {
                    "Laser exposure: how long the laser lines are lit in each frame."
                };
                let (changed, _) = kit::marked(ui, target == Some(StepTarget::LaserExposure), |ui| {
                    kit::slider_row(ui, label, &mut ms, min_us as f32 / 1000.0..=max_us as f32 / 1000.0, 2, "ms").on_hover_text(hover).changed()
                });
                if changed {
                    app.change_laser(DeviceParam::LaserExposure((ms * 1000.0).round() as u32));
                } else if automatic {
                    kit::note_with_tip(ui, "Adjusted by the scanner until you change it.", hover);
                }
            }
        }
    }
    if next_start {
        kit::note_with_tip(
            ui,
            "The laser setting applies when the next scan starts.",
            "In this mode the scanner takes the laser setting only when a scan starts (over USB a change during a scan can stop the scanner).",
        );
    }
}

#[cfg(test)]
pub(crate) fn offsets_card_for_test(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    offsets_section(app, ui);
}

/// A tool's form, drawn headless for layout tests.
#[cfg(test)]
pub(crate) fn tool_form_for_test(app: &mut ScanCraftApp, ui: &mut egui::Ui, tool: crate::model::Tool) {
    tool_body(app, ui, tool);
}

/// The browser's tree, drawn headless.
#[cfg(test)]
pub(crate) fn tree_for_test(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    tree(app, ui);
}

/// The selected pass's rows, drawn headless for layout tests.
#[cfg(test)]
pub(crate) fn selection_for_test(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    selection_section(app, ui);
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_align::{Agreement, Consistency, Quality};

    /// A typed half turn about the vertical turns nothing over, and leads to the same sentence as
    /// a flip: it must hold for both.
    #[test]
    fn the_rival_where_the_pass_was_is_not_called_turned_over() {
        let why = ambiguity_why(true);
        assert!(why.contains("where it was before you turned it,"), "{why}");
        assert!(!why.contains("turned it over"), "{why}");
        assert!(!ambiguity_why(false).contains("before you"));
    }

    fn check(agreement: Option<Agreement>, consistency: Consistency, reverse_check: Option<Agreement>) -> AlignCheck {
        AlignCheck {
            reverse: Quality::NONE,
            agreement,
            consistency,
            reverse_check,
            consistent: matches!(consistency, Consistency::BothDirections | Consistency::ReverseIcp),
            runs: 6,
            agreeing: 6,
            object_only: true,
            ambiguity: None,
            through_wall: None,
            on_guess: false,
        }
    }

    #[test]
    fn a_reverse_icp_confirmation_shows_the_seeded_check_not_the_disagreeing_runs() {
        // The unseeded runs the other way round disagree by construction (the align-consistency
        // case measures 4°/14 mm on the real pair); the seeded reverse ICP settled back on the
        // fit (0.3°/2.1 mm). The "Yes" must be followed by the numbers that confirmed it.
        let c = check(Some(Agreement { rotation_deg: 178.0, offset_mm: 41.3 }), Consistency::ReverseIcp, Some(Agreement { rotation_deg: 0.3, offset_mm: 2.1 }));
        let text = both_ways_text(&c);
        assert_eq!(text, "Yes · confirmed by a fit from the other pass, 0.3°, 2.1 mm");
        assert!(!text.contains("178"), "the disagreeing unseeded runs are not shown: {text}");
    }

    #[test]
    fn the_both_ways_row_follows_the_unseeded_check_when_that_decided_it() {
        let agree = Some(Agreement { rotation_deg: 0.2, offset_mm: 1.0 });
        assert_eq!(both_ways_text(&check(agree, Consistency::BothDirections, None)), "Yes · 0.2°, 1.0 mm apart");
        assert_eq!(both_ways_text(&check(Some(Agreement { rotation_deg: 40.0, offset_mm: 12.0 }), Consistency::Unconfirmed, None)), "No · 40°, 12 mm apart");
        assert_eq!(both_ways_text(&check(None, Consistency::NotChecked, None)), "Not found the other way");
    }

    fn edge(kind: EdgeKind, agreement: Option<Agreement>, consistency: Consistency, reverse_check: Option<Agreement>) -> alignment::EdgeReport {
        alignment::EdgeReport { from: 1, to: 2, kind, quality: None, verdict: None, agreement, consistency, reverse_check, ambiguity: None, through_wall: None }
    }

    #[test]
    fn the_align_all_note_uses_the_seeded_check_on_a_reverse_icp_edge() {
        let e = edge(EdgeKind::Placed, Some(Agreement { rotation_deg: 178.0, offset_mm: 41.3 }), Consistency::ReverseIcp, Some(Agreement { rotation_deg: 0.34, offset_mm: 2.07 }));
        let note = other_way_note(&e).expect("a note");
        assert_eq!(note, "Confirmed by a fit from the other pass: 0.3°, 2.1 mm apart");
        assert!(!note.contains("178"), "{note}");
        // The unseeded check when that decided the edge.
        let e = edge(EdgeKind::Confirmed, Some(Agreement { rotation_deg: 0.4, offset_mm: 1.5 }), Consistency::BothDirections, None);
        assert_eq!(other_way_note(&e).as_deref(), Some("The other way round: 0.4°, 1.5 mm apart"));
        // No claim on a composed pair.
        assert_eq!(other_way_note(&edge(EdgeKind::Composed { via: vec![1, 2] }, Some(Agreement { rotation_deg: 1.0, offset_mm: 1.0 }), Consistency::NotChecked, None)), None);
    }

    #[test]
    fn a_long_export_path_carries_its_whole_text_in_the_tooltip() {
        // The file name field is a single-line edit: a path wider than the field is cut without
        // an ellipsis, so it gets the whole path as its tooltip.
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let long = r"C:\Users\someone\Documents\Scans\Bracket final\scan.ply";
        let mut out = None;
        let _ = crate::test_frame::run_ui(&ctx, egui::RawInput::default(), |ui| {
            let font = egui::TextStyle::Body.resolve(ui.style());
            out = Some((path_tooltip(ui.painter(), "scan.ply", font.clone(), 200.0), path_tooltip(ui.painter(), long, font.clone(), 200.0), path_tooltip(ui.painter(), long, font, 1200.0)));
        });
        let (short, narrow, roomy) = out.unwrap();
        assert_eq!(short, None, "a short name needs no tooltip");
        assert_eq!(narrow.as_deref(), Some(long), "a path wider than the field shows all of it on hover");
        assert_eq!(roomy, None, "a field that fits the path needs no tooltip");
    }

    #[test]
    fn the_align_all_card_shows_a_doubt_line_for_a_contested_or_unsurely_placed_pass() {
        let d = |weak_wall: bool, contested: bool, uncertain_pair: bool| crate::project::PlacementDoubt { ratio: None, alternative: false, weak_wall, by_hand: false, contested, uncertain_pair };
        assert!(doubt_line(&d(true, false, false)), "a wall guess keeps its line");
        assert!(doubt_line(&d(false, true, false)), "a contested pass says why before Accept");
        assert!(doubt_line(&d(false, false, true)), "a pass placed through an unsure pair says why before Accept");
        assert!(!doubt_line(&d(false, false, false)), "a plain ambiguity has its own line");
    }

    #[test]
    fn a_measured_pair_that_is_not_good_is_never_green_in_the_pairs_list() {
        let t = scancraft_ui::Tokens::get();
        let e = |verdict: Option<scancraft_align::Verdict>, ambiguity: bool| alignment::EdgeReport {
            from: 1,
            to: 2,
            kind: EdgeKind::Placed,
            quality: None,
            verdict,
            agreement: None,
            consistency: Consistency::BothDirections,
            reverse_check: None,
            ambiguity: ambiguity.then_some(alignment::PairAmbiguity { ratio: 0.9, agreement: None, pair: (1, 2) }),
            through_wall: None,
        };
        assert_eq!(pair_colour(&e(Some(scancraft_align::Verdict::Good), false), &t), t.agent_ok, "a clear Good pair is green");
        assert_eq!(pair_colour(&e(Some(scancraft_align::Verdict::Good), true), &t), t.warning, "a pair with a rival is a guess");
        assert_eq!(pair_colour(&e(Some(scancraft_align::Verdict::Fair), false), &t), t.warning, "a Fair pair is not the green of a clear one");
        assert_eq!(pair_colour(&e(Some(scancraft_align::Verdict::Poor), false), &t), t.warning, "a Poor pair is not green either");
    }

    /// Save in: the Tab key from the Name line has to reach the folder field like a click does,
    /// and what is typed then lands in it.
    #[test]
    fn the_tab_key_starts_editing_the_folder_field() {
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let id = egui::Id::new("folder");
        let mut folder = "Scans".to_string();
        let mut frame = |events: Vec<egui::Event>| {
            let input = egui::RawInput { events, focused: true, ..Default::default() };
            let _ = crate::test_frame::run_ui(&ctx, input, |ui| {
                end_field(ui, id, &mut folder, 200.0);
            });
        };
        let tab = egui::Event::Key { key: egui::Key::Tab, physical_key: None, pressed: true, repeat: false, modifiers: Default::default() };
        frame(vec![]);
        frame(vec![tab]);
        frame(vec![]);
        frame(vec![]);
        frame(vec![egui::Event::Text("2".into())]);
        assert!(ctx.memory(|m| m.has_focus(id)), "the real edit has the keyboard");
        assert_eq!(folder, "Scans2", "typed at the end");
    }
}
