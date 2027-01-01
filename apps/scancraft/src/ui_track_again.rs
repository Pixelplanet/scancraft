//! The Track Again card: what to change, the progress, and the comparison with the decision.

use eframe::egui::{self, Margin, Rect, pos2};
use scancraft_ui::Tokens;
use scancraft_ui::kit::{self, Button, Surface};
use std::sync::atomic::Ordering::Relaxed;

use crate::app::{DETAILS, ScanCraftApp, TrackView};
use crate::model::thousands;
use crate::track_again::{Link, UNCOVERED_WARN};
use crate::ui_panels::PROPERTIES_WIDTH;
use scancraft_driver::TrackingMode;

/// What was pressed in the card.
enum Press {
    Run,
    Cancel,
    Close,
    Show(TrackView),
    Replace,
    KeepBoth,
    Reject,
}

pub fn card(app: &mut ScanCraftApp, ctx: &egui::Context, bounds: Rect) -> Rect {
    let t = Tokens::get();
    let x = bounds.right() - PROPERTIES_WIDTH;
    let max_h = bounds.height().max(80.0);
    let mut press = None;
    let resp = egui::Area::new(egui::Id::new("track_again_card")).fixed_pos(pos2(x, bounds.top())).order(egui::Order::Middle).show(ctx, |ui| {
        kit::frame(Surface::Feature).show(ui, |ui| {
            ui.set_width(PROPERTIES_WIDTH - 2.0);
            ui.set_max_height(max_h);
            ui.spacing_mut().item_spacing.y = 0.0;
            let waits = app.track_again_waits();
            // A waiting result closes only by a decision.
            if kit::dialog_header(ui, "capture", "Track Again", !waits) {
                press = Some(Press::Close);
            }
            let footer_h = t.form_footer_height;
            egui::ScrollArea::vertical().auto_shrink([false, true]).max_height((max_h - t.form_header_height - footer_h - 2.0).max(40.0)).show(ui, |ui| {
                egui::Frame::NONE.inner_margin(Margin { left: 12, right: 12, top: 8, bottom: 10 }).show(ui, |ui| {
                    kit::scope(ui, |ui| {
                        if let Some(p) = body(app, ui) {
                            press = Some(p);
                        }
                    });
                });
            });
            let running = app.track_again.as_ref().is_some_and(|c| c.run.is_some());
            let cancelling = app.track_again.as_ref().and_then(|c| c.run.as_ref()).is_some_and(|r| r.cancelled());
            let replace = app.replace_blocked();
            let why = app.edit_blocked().map(str::to_string).or_else(|| app.object_missing());
            let actions = if waits {
                // Keep Both is in the card's body.
                kit::Actions {
                    primary: Some(("Replace", replace.is_none())),
                    primary_tip: Some(replace.as_deref().unwrap_or("The new result takes the pass's place, name and alignment. One undo step.")),
                    cancel: Some("Reject"),
                    ..Default::default()
                }
            } else if running {
                kit::Actions { cancel: Some("Cancel"), cancel_enabled: !cancelling, ..Default::default() }
            } else {
                kit::Actions { primary: Some(("Track Again", why.is_none())), primary_tip: why.as_deref(), cancel: Some("Cancel"), ..Default::default() }
            };
            t.secondary_hline(ui.painter(), ui.max_rect().x_range(), ui.cursor().top(), t.dialog_rule);
            let r = egui::Frame::NONE.fill(t.dialog_footer).corner_radius(egui::CornerRadius { nw: 0, ne: 0, sw: t.radius_xl, se: t.radius_xl }).show(ui, |ui| kit::dialog_footer(ui, &actions)).inner;
            match r.choice {
                Some(kit::Choice::Primary) => press = Some(if waits { Press::Replace } else { Press::Run }),
                Some(kit::Choice::Cancel) => press = Some(if waits { Press::Reject } else if running { Press::Cancel } else { Press::Close }),
                _ => {}
            }
        });
    });
    match press {
        Some(Press::Run) => app.run_track_again(),
        Some(Press::Cancel) => app.cancel_track_again(),
        Some(Press::Close) => app.close_track_again(),
        Some(Press::Show(view)) => app.set_track_view(view),
        Some(Press::Replace) => app.replace_with_tracked(),
        Some(Press::KeepBoth) => app.keep_both_tracked(),
        Some(Press::Reject) => app.reject_tracked(),
        None => {}
    }
    resp.response.rect
}

fn body(app: &mut ScanCraftApp, ui: &mut egui::Ui) -> Option<Press> {
    let name = app.track_again.as_ref().map(|c| app.pass_name(c.pass))?;
    kit::row(ui, "Pass", |ui| kit::value_text(ui, &name, false));
    if app.track_again_waits() {
        return comparison(app, ui);
    }
    if app.track_again.as_ref().is_some_and(|c| c.run.is_some()) {
        progress(app, ui);
        kit::note(ui, "The pass stays as it is until you decide.");
    } else {
        options(app, ui);
    }
    None
}

/// The card while recordings of a crash are made into passes.
pub fn recovery_card(app: &mut ScanCraftApp, ctx: &egui::Context, bounds: Rect) -> Rect {
    let t = Tokens::get();
    let mut cancel = false;
    let resp = egui::Area::new(egui::Id::new("recovery_card"))
        .fixed_pos(pos2(bounds.right() - PROPERTIES_WIDTH, bounds.top()))
        .order(egui::Order::Middle)
        .show(ctx, |ui| {
            kit::frame(Surface::Feature).show(ui, |ui| {
                ui.set_width(PROPERTIES_WIDTH - 2.0);
                ui.spacing_mut().item_spacing.y = 0.0;
                kit::dialog_header(ui, "capture", "Recovering", false);
                egui::Frame::NONE
                    .inner_margin(Margin {
                        left: 12,
                        right: 12,
                        top: 8,
                        bottom: 10,
                    })
                    .show(ui, |ui| {
                        kit::scope(ui, |ui| {
                            if let Some(r) = &app.recovering {
                                kit::row(ui, "Pass", |ui| {
                                    kit::value_text(
                                        ui,
                                        &format!("{} · {} in this folder", r.current, r.total),
                                        false,
                                    )
                                });
                            }
                            progress(app, ui);
                            kit::note(ui, "A recording that gives no pass stays where it is.");
                        });
                    });
                let cancelling = app.recovering.as_ref().is_some_and(|r| r.run.cancelled());
                let actions = kit::Actions {
                    cancel: Some("Cancel"),
                    cancel_enabled: !cancelling,
                    ..Default::default()
                };
                t.secondary_hline(
                    ui.painter(),
                    ui.max_rect().x_range(),
                    ui.cursor().top(),
                    t.dialog_rule,
                );
                let r = egui::Frame::NONE
                    .fill(t.dialog_footer)
                    .corner_radius(egui::CornerRadius {
                        nw: 0,
                        ne: 0,
                        sw: t.radius_xl,
                        se: t.radius_xl,
                    })
                    .show(ui, |ui| kit::dialog_footer(ui, &actions))
                    .inner;
                cancel = r.choice == Some(kit::Choice::Cancel);
            });
        });
    if cancel {
        app.cancel_track_again();
    }
    resp.response.rect
}

fn progress(app: &ScanCraftApp, ui: &mut egui::Ui) {
    let Some(run) = app.track_again_run() else {
        return;
    };
    let t = Tokens::get();
    let line = if run.cancelled() {
        "Cancelling…".to_string()
    } else if run.building.load(Relaxed) {
        "Building the surface…".to_string()
    } else if let Some((done, of)) = run.following() {
        format!("Finding the object · picture {} of {}", thousands(done), thousands(of))
    } else {
        format!(
            "{:.0} % · {} frames",
            run.share() * 100.0,
            thousands(run.frames.load(Relaxed))
        )
    };
    kit::status_line(ui, &line, t.text);
    let bar = egui::ProgressBar::new(if run.building.load(Relaxed) {
        1.0
    } else if let Some((done, of)) = run.following() {
        done as f32 / of as f32
    } else {
        run.share()
    })
    .desired_height(6.0)
    .fill(t.form_primary);
    ui.add(bar);
    ui.ctx()
        .request_repaint_after(std::time::Duration::from_millis(100));
}

fn options(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let blocked = app.edit_blocked().is_some();
    let fixed = app.track_again_fixed_range();
    let models = app.ai_status.ready;
    let mut install = false;
    let Some(card) = app.track_again.as_mut() else {
        return;
    };
    let t = Tokens::get();
    kit::section_heading(ui, "Recorded");
    let used =
        card.live.used + card.live.lost + card.live.waited + card.live.thrown_away + card.live.held;
    // A crash recording has no count of the frames received.
    let received = (card.received as usize).max(used);
    kit::row(ui, "Frames", |ui| kit::value_text(ui, &format!("{} of {} looked at live", thousands(used), thousands(received)), false)).on_hover_text("The live scan leaves out frames when the computer cannot keep up. Track Again looks at every recorded one.");
    kit::row(ui, "Tracked", |ui| {
        kit::value_text(
            ui,
            &format!(
                "{} · {} lost",
                thousands(card.live.used),
                thousands(card.live.lost)
            ),
            false,
        )
    });
    kit::row(ui, "Points", |ui| {
        kit::value_text(ui, &thousands(card.live.points), false)
    });

    ui.add_space(t.space_6);
    kit::section_heading(ui, "Settings");
    if card.tracking.len() > 1 {
        let labels: Vec<&str> = card.tracking.iter().map(|m| m.label()).collect();
        let mut i = card
            .tracking
            .iter()
            .position(|m| *m == card.options.tracking)
            .unwrap_or(0);
        kit::row(ui, "Tracking", |ui| {
            if kit::dropdown(
                ui,
                "track_again_tracking",
                &mut i,
                &labels,
                &vec![!blocked; labels.len()],
            ) {
                card.set_tracking(card.tracking[i]);
            }
        });
    } else {
        kit::row(ui, "Tracking", |ui| {
            kit::value_text(ui, card.recorded.tracking.label(), false)
        })
        .on_hover_text("This recording can only be tracked the way it was captured.");
    }
    if card.pictures_help && card.options.tracking == TrackingMode::Feature && !card.object.on {
        let mut on = !card.options.shape_alone;
        ui.add_enabled_ui(!blocked, |ui| {
            kit::checkbox(ui, "Use the colour pictures", &mut on)
                .on_hover_text("The pictures help to follow the turntable where the shape could slide unnoticed. Off: the shape alone.");
        });
        card.options.shape_alone = !on;
    }
    if let Some(why) = card.no_colour {
        kit::note(ui, why);
    }
    if card.object.poll() {
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(100));
    }
    card.object.rows(ui, !blocked);
    if card.object.on && !models {
        kit::status_line(ui, "The AI models are not installed", t.warning);
        install = kit::wide_button(ui, "Install AI Models…", Button::Primary, !blocked).clicked();
    }
    let labels = DETAILS.map(|d| d.label());
    let mut i = DETAILS
        .iter()
        .position(|d| *d == card.options.accuracy)
        .unwrap_or(1);
    kit::row(ui, "Detail", |ui| {
        if kit::dropdown(ui, "track_again_detail", &mut i, &labels, &[!blocked; 3]) {
            card.options.accuracy = DETAILS[i];
        }
    });
    if let Some((mut near, mut far)) = fixed {
        // As in the Camera View: the laser lines take no window.
        ui.add_enabled_ui(false, |ui| {
            kit::slider_row(ui, "Near", &mut near, 50.0..=1000.0, 0, "mm");
            kit::slider_row(ui, "Far", &mut far, 60.0..=1500.0, 0, "mm");
        });
        kit::note(ui, &crate::app::scan_window::fixed_range_text((near, far)));
    } else {
        let (near, far) = &mut card.window;
        kit::slider_row(ui, "Near", near, 50.0..=1000.0, 0, "mm");
        kit::slider_row(ui, "Far", far, 60.0..=1500.0, 0, "mm");
        *far = far.max(*near + 10.0);
    }
    if card.options.tracking != card.recorded.tracking
        || card.options.shape_alone != card.recorded.shape_alone
        || card.options.accuracy != card.recorded.accuracy
        || card.window != card.recorded_window
    {
        if kit::wide_button(ui, "As Recorded", Button::Normal, !blocked).clicked() {
            card.options = card.recorded;
            card.window = card.recorded_window;
        }
    }
    ui.add_space(t.space_6);
    for (i, why) in &card.recordings.cut {
        kit::status_line(ui, &format!("Session {}: {why}", i + 1), t.warning);
    }
    if !card.recordings.missing.is_empty() {
        kit::status_line(
            ui,
            "A session has no recording: only Keep Both will be offered",
            t.warning,
        );
    }
    for n in &card.notes {
        kit::note(ui, n);
    }
    if install {
        app.ai_pack_modal = true;
    }
}

fn comparison(app: &mut ScanCraftApp, ui: &mut egui::Ui) -> Option<Press> {
    let mut press = None;
    let keep = app.keep_both_blocked();
    let replace = app.replace_blocked();
    let card = app.track_again.as_ref()?;
    let prop = card.proposal.as_ref()?;
    let r = &prop.result;
    let t = Tokens::get();
    let linked = r.link.transform().is_some();
    let mut i = match prop.view {
        TrackView::New => 0,
        TrackView::Old => 1,
        TrackView::Both => 2,
    };
    if kit::segmented(
        ui,
        &mut i,
        &["New", "Old", "Both"],
        &[true, true, linked],
        &[
            None,
            None,
            (!linked).then_some("The new result has no known place beside the old pass"),
        ],
    ) {
        press = Some(Press::Show(
            [TrackView::New, TrackView::Old, TrackView::Both][i],
        ));
    }
    if prop.view == TrackView::Both {
        kit::note(ui, "Old in orange, new in blue.");
    }
    ui.add_space(t.space_6);
    kit::section_heading(ui, "Old and new");
    let pair = |ui: &mut egui::Ui, label: &str, old: usize, new: usize, worse: bool| {
        kit::status_row(
            ui,
            label,
            &format!("{} → {}", thousands(old), thousands(new)),
            if worse { t.warning } else { t.form_success },
        );
    };
    // The old frames and points are of all that was in view.
    let object = r.object_found;
    pair(
        ui,
        "Frames used",
        r.old.used,
        r.new.used,
        r.new.used < r.old.used && object.is_none(),
    );
    pair(ui, "Lost", r.old.lost, r.new.lost, r.new.lost > r.old.lost && object.is_none());
    if r.still_background_frames > 0 {
        let distance = r.still_background_distance_mm.map_or(String::new(), |d| format!(" The last held frame stood {d:.0} mm away."));
        kit::status_row(
            ui,
            "Only background",
            &format!("{} frames", thousands(r.still_background_frames)),
            t.warning,
        )
        .on_hover_text(format!(
            "The still-background notice held these frames in the new run: the pictures changed steadily while the moving surface had no depth in the scan's range, or the poses did not turn with the part, so the pass followed the still background.{distance} {} keyframes were taken out of the new result (restorable in the Browser).",
            thousands(r.still_background_discarded)
        ));
    }
    if r.old.waited + r.new.waited > 0 {
        let text = format!("{} → {}", thousands(r.old.waited), thousands(r.new.waited));
        kit::row(ui, "Before start", |ui| kit::value_text(ui, &text, false)).on_hover_text(
            "Frames before the first one with a place, for example until enough markers were seen.",
        );
    }
    if r.old.thrown_away + r.new.thrown_away > 0 {
        let text = format!(
            "{} → {}",
            thousands(r.old.thrown_away),
            thousands(r.new.thrown_away)
        );
        kit::row(ui, "Started over", |ui| kit::value_text(ui, &text, false)).on_hover_text(
            "Frames before Auto found the turntable. The capture starts over there, so they are not used.",
        );
    }
    if r.old.held + r.new.held > 0 {
        let text = format!("{} → {}", thousands(r.old.held), thousands(r.new.held));
        kit::row(ui, "Too near", |ui| kit::value_text(ui, &text, false)).on_hover_text(
            "Frames held for being too near: followed, but not added to the surface.",
        );
    }
    pair(
        ui,
        "Points",
        r.old.points,
        r.new.points,
        r.new.points < r.old.points && object.is_none(),
    );
    if let Some((found, of)) = object {
        kit::status_row(ui, "Object found", &format!("{} of {} pictures", thousands(found), thousands(of)), if found == of { t.form_success } else { t.warning });
    }
    let skipped: usize = r.skipped.values().sum();
    if skipped > 0 {
        let list: Vec<String> = r
            .skipped
            .iter()
            .map(|(why, n)| format!("{}: {why}", thousands(*n)))
            .collect();
        kit::row(ui, "Left out", |ui| {
            kit::value_text(ui, &format!("{} frames", thousands(skipped)), true)
        })
        .on_hover_text(list.join("\n"));
    }
    match &r.link {
        Link::Held { report, .. } => {
            let text = format!("{:.2} mm, 95 % < {:.2}", report.median_mm, report.p95_mm);
            kit::row(ui, "Poses moved", |ui| kit::value_text(ui, &text, false)).on_hover_text(format!(
                "How far the poses moved between the live scan and the new result, over the {} frames both have ({:.2}°, 95 % under {:.2}°). {} of them agree on where the new result lies.",
                thousands(report.shared), report.median_deg, report.p95_deg, thousands(report.agreeing)
            ));
        }
        Link::None { .. } if object.is_some() => {
            kit::note(ui, "The old result followed what stood still, the new one the object: the two have no place beside each other.");
        }
        Link::None { why, .. } => {
            kit::status_line(ui, "Place against the old pass not known", t.warning);
            kit::note(ui, why);
        }
    }
    if let Some(c) = r.coverage {
        let bad = c.share() > UNCOVERED_WARN;
        let cleaned = app
            .passes
            .iter()
            .any(|p| p.id == card.pass && p.is_cleaned());
        kit::status_row(
            ui,
            "Surface gone",
            &format!("{:.1} %", c.share() * 100.0),
            if bad { t.warning } else { t.form_success },
        )
        .on_hover_text(format!(
            "{} of {} points of the old {} have no new surface within 2 mm.",
            thousands(c.uncovered),
            thousands(c.old_points),
            if cleaned {
                "pass as you cleaned it"
            } else {
                "pass"
            }
        ));
        if bad {
            kit::status_line(
                ui,
                "Part of the old surface is missing in the new result: compare in the view",
                t.warning,
            );
        }
    }
    let old_markers = app
        .passes
        .iter()
        .find(|p| p.id == card.pass)
        .map_or(0, |p| p.markers.len());
    if linked && r.markers.is_empty() && old_markers > 0 {
        kit::note(
            ui,
            &format!("The new result has no markers of its own: the {old_markers} old ones stay."),
        );
    }
    if let Some(why) = &replace {
        kit::status_line(ui, why, t.warning);
    }
    ui.add_space(t.space_6);
    if kit::wide_button(
        ui,
        "Keep Both",
        if replace.is_some() && keep.is_none() {
            Button::Primary
        } else {
            Button::Normal
        },
        keep.is_none(),
    )
    .on_hover_text(keep.unwrap_or(
        "The new result becomes a pass of its own, left out of Merge; the old one stays.",
    ))
    .clicked()
    {
        press = Some(Press::KeepBoth);
    }
    kit::note(
        ui,
        "After Replace, Undo brings the old pass back while the step is in the history. Keep Both keeps it for good.",
    );
    press
}
