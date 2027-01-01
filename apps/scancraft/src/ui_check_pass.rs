//! The Check Pass card: what the check does, its progress, and the answer with the decision.

use eframe::egui::{self, Margin, Rect, pos2};
use scancraft_ui::Tokens;
use scancraft_ui::kit::{self, Surface};
use scancraft_refine::Decision;

use crate::app::{CheckView, ScanCraftApp};
use crate::model::thousands;
use crate::ui_panels::PROPERTIES_WIDTH;

/// What was pressed in the card.
enum Press {
    Run,
    Cancel,
    Close,
    Show(CheckView),
    Use,
    Reject,
}

pub fn card(app: &mut ScanCraftApp, ctx: &egui::Context, bounds: Rect) -> Rect {
    let t = Tokens::get();
    let x = bounds.right() - PROPERTIES_WIDTH;
    let max_h = bounds.height().max(80.0);
    let mut press = None;
    let resp = egui::Area::new(egui::Id::new("check_pass_card"))
        .fixed_pos(pos2(x, bounds.top()))
        .order(egui::Order::Middle)
        .show(ctx, |ui| {
            kit::frame(Surface::Feature).show(ui, |ui| {
                ui.set_width(PROPERTIES_WIDTH - 2.0);
                ui.set_max_height(max_h);
                ui.spacing_mut().item_spacing.y = 0.0;
                let waits = app.check_pass_waits();
                // A waiting result closes only by a decision; an unchanged answer by Close.
                if kit::dialog_header(ui, "capture", "Check Pass", !waits) {
                    press = Some(Press::Close);
                }
                let footer_h = t.form_footer_height;
                egui::ScrollArea::vertical()
                    .auto_shrink([false, true])
                    .max_height((max_h - t.form_header_height - footer_h - 2.0).max(40.0))
                    .show(ui, |ui| {
                        egui::Frame::NONE
                            .inner_margin(Margin { left: 12, right: 12, top: 8, bottom: 10 })
                            .show(ui, |ui| {
                                kit::scope(ui, |ui| {
                                    if let Some(p) = body(app, ui) {
                                        press = Some(p);
                                    }
                                });
                            });
                    });
                let running = app.check_pass.as_ref().is_some_and(|c| c.run.is_some());
                let cancelling = app
                    .check_pass
                    .as_ref()
                    .and_then(|c| c.run.as_ref())
                    .is_some_and(|r| r.cancelled());
                let answered = app
                    .check_pass
                    .as_ref()
                    .is_some_and(|c| c.proposal.is_some());
                let blocked = app.use_check_blocked();
                let actions = if waits {
                    kit::Actions {
                        primary: Some(("Use the Result", blocked.is_none())),
                        primary_tip: Some(blocked.unwrap_or(
                            "The checked frames take the pass's place. One undo step; the pass keeps its coordinates.",
                        )),
                        cancel: Some("Reject"),
                        ..Default::default()
                    }
                } else if answered {
                    // Nothing changed: one sentence why, and only Close.
                    kit::Actions {
                        primary: Some(("Close", true)),
                        ..Default::default()
                    }
                } else if running {
                    kit::Actions {
                        cancel: Some("Cancel"),
                        cancel_enabled: !cancelling,
                        ..Default::default()
                    }
                } else {
                    let why = app.edit_blocked();
                    kit::Actions {
                        primary: Some(("Check Pass", why.is_none())),
                        primary_tip: why,
                        cancel: Some("Cancel"),
                        ..Default::default()
                    }
                };
                t.secondary_hline(ui.painter(), ui.max_rect().x_range(), ui.cursor().top(), t.dialog_rule);
                let r = egui::Frame::NONE
                    .fill(t.dialog_footer)
                    .corner_radius(egui::CornerRadius { nw: 0, ne: 0, sw: t.radius_xl, se: t.radius_xl })
                    .show(ui, |ui| kit::dialog_footer(ui, &actions))
                    .inner;
                match r.choice {
                    Some(kit::Choice::Primary) => {
                        press = Some(if waits {
                            Press::Use
                        } else if answered {
                            Press::Close
                        } else {
                            Press::Run
                        })
                    }
                    Some(kit::Choice::Cancel) => {
                        press = Some(if waits {
                            Press::Reject
                        } else if running {
                            Press::Cancel
                        } else {
                            Press::Close
                        })
                    }
                    _ => {}
                }
            });
        });
    match press {
        Some(Press::Run) => app.run_check_pass(),
        Some(Press::Cancel) => app.cancel_check_pass(),
        Some(Press::Close) => app.close_check_pass(),
        Some(Press::Show(view)) => app.set_check_view(view),
        Some(Press::Use) => app.use_check_result(),
        Some(Press::Reject) => app.reject_check(),
        None => {}
    }
    resp.response.rect
}

fn body(app: &mut ScanCraftApp, ui: &mut egui::Ui) -> Option<Press> {
    let name = app.check_pass.as_ref().map(|c| app.pass_name(c.pass))?;
    kit::row(ui, "Pass", |ui| kit::value_text(ui, &name, false));
    // Copied out, so no borrow of the app is held across the mutable calls below.
    let state = app
        .check_pass
        .as_ref()
        .map(|c| (c.run.is_some(), c.proposal.as_ref().map(|p| p.outcome.changed())));
    match state {
        Some((_, Some(true))) => comparison(app, ui),
        Some((_, Some(false))) => {
            answer(app, ui);
            None
        }
        Some((true, None)) => {
            progress(app, ui);
            kit::note(ui, "The pass stays as it is until you decide.");
            None
        }
        _ => {
            before(app, ui);
            None
        }
    }
}

/// Before the run: what the check looks at, and that it changes nothing by itself.
fn before(app: &ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let Some(card) = app.check_pass.as_ref() else {
        return;
    };
    let frames = app
        .passes
        .iter()
        .find(|p| p.id == card.pass)
        .map_or(0, |p| p.keyframes.len());
    kit::row(ui, "Frames", |ui| {
        kit::value_text(ui, &format!("{} stored", thousands(frames)), false)
    })
    .on_hover_text("Every frame the pass stored, with the place it was fused at.");
    ui.add_space(t.space_6);
    kit::note(
        ui,
        "The check compares shapes first. If the pass has colour pictures, it also looks for drift where the scan came back to the same side. It works on a copy. Nothing changes until you say so.",
    );
    if let Some(why) = app.check_pass_refusal(card.pass) {
        kit::status_line(ui, &why, t.warning);
    }
}

fn progress(app: &ScanCraftApp, ui: &mut egui::Ui) {
    let Some(run) = app.check_pass_run() else {
        return;
    };
    let t = Tokens::get();
    let line = if run.cancelled() {
        "Cancelling…".to_string()
    } else {
        // The stage names the app's own last tenth too: "Building the new surface" while the
        // result is applied and the surface built, not the library's "Done" at 100 %.
        format!("{:.0} % · {}", run.share() * 100.0, run.stage())
    };
    kit::status_line(ui, &line, t.text);
    let bar = egui::ProgressBar::new(run.share())
        .desired_height(6.0)
        .fill(t.form_primary);
    ui.add(bar);
    ui.ctx()
        .request_repaint_after(std::time::Duration::from_millis(100));
}

/// Nothing changed: whether the pass was found good or could not be judged, and why.
fn answer(app: &ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let Some(prop) = app
        .check_pass
        .as_ref()
        .and_then(|c| c.proposal.as_ref())
    else {
        return;
    };
    let report = &prop.outcome.report;
    ui.add_space(t.space_6);
    // Never say "good" for a pass that was refused or only partly judged.
    if report.found_good() && prop.outcome.returns.is_some() {
        kit::status_line(ui, "The shapes fit together. Nothing changed.", t.form_success);
    } else if report.found_good() {
        kit::status_line(ui, "The pass was found good: nothing to change", t.form_success);
    } else if !report.judged() {
        kit::status_line(ui, "The pass could not be judged", t.warning);
    } else if report.partly_judged() {
        kit::status_line(ui, "The pass was only partly checked: nothing changed", t.warning);
    } else {
        kit::status_line(ui, "Nothing changed", t.text);
    }
    if let Decision::Unchanged(why) = &report.decision {
        kit::note(ui, why);
    }
    if let Some(summary) = prop.outcome.colour_summary() {
        kit::note(ui, &summary);
    }
    let frames = prop.outcome.frame_count;
    kit::row(ui, "Frames looked at", |ui| {
        kit::value_text(ui, &thousands(frames), false)
    });
}

/// The changed result: what moved, what was left out, and the decision.
fn comparison(app: &mut ScanCraftApp, ui: &mut egui::Ui) -> Option<Press> {
    let mut press = None;
    let card = app.check_pass.as_ref()?;
    let prop = card.proposal.as_ref()?;
    let outcome = &prop.outcome;
    let report = &outcome.report;
    let t = Tokens::get();
    let mut i = match prop.view {
        CheckView::New => 0,
        CheckView::Before => 1,
        CheckView::Both => 2,
    };
    if kit::segmented(ui, &mut i, &["New", "Before", "Both"], &[true, true, true], &[None, None, None]) {
        press = Some(Press::Show(
            [CheckView::New, CheckView::Before, CheckView::Both][i],
        ));
    }
    if prop.view == CheckView::Both {
        kit::note(ui, "Before in orange, new in blue.");
    }
    ui.add_space(t.space_6);
    kit::section_heading(ui, "The check's answer");
    let (moved, median_mm, largest_mm, _median_deg, largest_deg) = outcome.moved;
    // One set of numbers, the app's own: a frame counts as moved from 0.05 mm on its own
    // surface, while the library's summary counts every pose change, however small — the card
    // must not show two different counts of the same thing.
    let mut sentence = if moved > 0 {
        // "Moved", not "moved to a better place": the check moves what its evidence condemns,
        // and a stretch it could not judge (a slip between two frames, say) stays as it was.
        format!("Changed. {} frames moved", thousands(moved))
    } else {
        "Changed. No kept frame moved 0.05 mm or more".to_string()
    };
    if outcome.set_aside > 0 {
        sentence += &format!(", {} set aside as wrong", thousands(outcome.set_aside));
    }
    if outcome.not_checked > 0 {
        sentence += &format!(", {} could not be checked", thousands(outcome.not_checked));
    }
    if outcome.stayed > 0 {
        sentence += &format!(", {} left where they were stored", thousands(outcome.stayed));
    }
    sentence.push('.');
    kit::note(ui, &sentence);
    if let Some(summary) = outcome.colour_summary() {
        if let Decision::Unchanged(why) = &report.decision {
            // Shape gave no correction of its own: say why, not only that it gave none. The
            // colour step does not judge what shape could not judge either, so the reason
            // stays true after a colour correction.
            kit::note(ui, "Shape alone gave no correction.");
            kit::note(ui, why);
        }
        kit::note(ui, &summary);
    }
    let turn = (largest_deg >= 0.5)
        .then(|| format!(", largest turn {largest_deg:.1}°"))
        .unwrap_or_default();
    kit::row(ui, "Frames moved", |ui| {
        kit::value_text(ui, &thousands(moved), false)
    })
    .on_hover_text(format!(
        "Frames whose own surface moved 0.05 mm or more: median {median_mm:.2} mm, largest {largest_mm:.2} mm{turn}. In plain words, the millimetres say how far a moved frame's own surface points moved (the largest over its points), not how far the scanner moved."
    ));
    kit::row(ui, "Median move", |ui| {
        kit::value_text(ui, &format!("{median_mm:.2} mm"), false)
    })
    .on_hover_text("Half of the moved frames' surfaces moved less, half more; each measured as the largest move over its own points.");
    kit::row(ui, "Largest move", |ui| {
        kit::value_text(ui, &format!("{largest_mm:.2} mm"), false)
    })
    .on_hover_text("The moved frame whose own surface moved most, measured over its points (over the corners of their bounding box for very large frames).");
    if largest_deg >= 0.5 {
        kit::row(ui, "Largest turn", |ui| {
            kit::value_text(ui, &format!("{largest_deg:.1}°"), false)
        })
        .on_hover_text("How far the most-turned moved frame turned.");
    }
    if outcome.set_aside > 0 {
        kit::row(ui, "Left out as wrong", |ui| {
            kit::value_text(ui, &format!("{} frames", thousands(outcome.set_aside)), true)
        })
        .on_hover_text(
            "Set aside: marked as discarded, so they add nothing to the surface. Bring single ones back in the frame list. A restored frame comes back at its old place, which may lie beside the corrected surface.",
        );
    }
    if outcome.not_checked > 0 {
        kit::row(ui, "Not checked", |ui| {
            kit::value_text(ui, &format!("{} frames", thousands(outcome.not_checked)), false)
        })
        .on_hover_text("Frames the evidence says nothing about; they move with the part they were stored against, not to a place of their own.");
    }
    if outcome.stayed > 0 {
        kit::row(ui, "Kept their place", |ui| {
            kit::value_text(ui, &format!("{} frames", thousands(outcome.stayed)), false)
        })
        .on_hover_text("They keep their stored place bit for bit: it fits best, or the pictures did not confirm a move.");
    }
    if !report.left_why.is_empty() && outcome.return_gap().is_none() {
        kit::note(ui, &report.left_why);
    }
    for line in &report.free {
        kit::status_line(ui, line, t.warning);
    }
    if let Some(why) = app.use_check_blocked() {
        kit::status_line(ui, why, t.warning);
    }
    ui.add_space(t.space_6);
    kit::note(
        ui,
        "Use the Result puts the checked frames in the pass, as one undo step: Undo brings the old pass back while the step is in the history. The pass keeps its coordinates; a cleaning made on the old surface is taken back.",
    );
    press
}
