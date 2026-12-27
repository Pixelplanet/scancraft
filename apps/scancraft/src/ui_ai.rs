//! The AI Models dialog and AI Object's cards (Clean and Scan) and picture view.

use eframe::egui::{self, Align, Layout, Margin, Rect, Sense, pos2, vec2};
use scancraft_segment::manifest::{DIRECTML_VERSION_PIN, ORT_VERSION_PIN, SAM21_TINY_HF_REPO};
use scancraft_segment::{ModelVariant, PostprocessConfig};
use scancraft_ui::kit::{self, Button, Surface};
use scancraft_ui::Tokens;

use crate::ai_pack::{
    DOWNLOAD_SENTENCE, ESTIMATED_MODELS_MB, ESTIMATED_RUNTIME_MB, LIVE_512_ESTIMATED_MB,
    PURPOSE_SENTENCE,
};
use crate::ai_object::NOTHING_THERE;
use crate::ai_segment::{AiPicking, AiState, ImagePick, RunEnd};
use crate::app::only_object::{FASTER_MODELS_MISSING, ObjectState, Wanted};
use crate::app::{Capture, ScanCraftApp};
use crate::file_picker::PickPurpose;
use crate::live_ai::LiveAction;
use crate::model::thousands;
use crate::ui_panels::grey_because;

/// Modal dialog for installing, consenting to licences, inspecting, or removing the AI Pack.
pub fn ai_pack_modal(app: &mut ScanCraftApp, ctx: &egui::Context) {
    if !app.ai_pack_modal {
        return;
    }
    if app.ai_object.scan.ask_remove {
        ask_remove(app, ctx);
        return;
    }
    let t = Tokens::get();
    let status = app.ai_status.clone();
    let job_error = app.ai_object.scan.job_error.clone();
    // The reason every button of the dialog gives while it is grey.
    let blocked = app.ai_models_blocked();
    let busy = blocked.is_some();
    let downloading = app.busy.as_deref().is_some_and(|b| b.starts_with("Downloading"));
    let mut close = false;
    let mut action_download = false;
    let mut action_download_512 = false;
    let mut action_download_mem4 = false;
    let mut action_install_folder = false;
    let mut action_remove = false;
    let mut action_refresh = false;
    let mut action_rebenchmark = false;
    let mut selected_override: Option<Option<ModelVariant>> = None;

    // A modal like every other dialog: egui stacks modals and Esc closes the top one first.
    // A Window clamps itself to the screen; a Modal does not, so the width is clamped here:
    // 580 pt outside as before, less in a small window, or its edges are clipped away.
    let frame = kit::frame(Surface::Feature).inner_margin(Margin::same(t.space_16 as i8));
    let margin_x = frame.total_margin().sum().x;
    let width = (580.0 - margin_x).min((ctx.content_rect().width() - margin_x).max(240.0));
    let response = egui::Modal::new(egui::Id::new("ai-pack-dialog"))
        .backdrop_color(egui::Color32::from_black_alpha(150))
        .frame(frame)
        .show(ctx, |ui| {
            ui.set_width(width);
            kit::scope(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("AI Models").size(15.0).strong().color(t.text));
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if kit::close_button(ui, "Close").clicked() {
                            close = true;
                        }
                    });
                });
                ui.add_space(t.space_8);
                kit::note(ui, PURPOSE_SENTENCE);
                kit::note(ui, DOWNLOAD_SENTENCE);
                if app.ai_startup_download {
                    ui.add_space(t.space_4);
                    kit::status_line(ui, "Downloading the models you asked the installer for…", t.agent_busy);
                }
                ui.add_space(t.space_8);

                kit::frame(Surface::Panel).inner_margin(Margin::same(t.space_8 as i8)).show(ui, |ui| {
                    kit::row(ui, "Status", |ui| {
                        let msg = if status.ready {
                            format!("Installed ({:.0} MB)", status.total_mb())
                        } else if downloading {
                            "Downloading…".to_string()
                        } else {
                            "Not installed".to_string()
                        };
                        kit::status_line(ui, &msg, if status.ready { t.agent_ok } else { t.warning });
                    });
                    if status.ready && !status.live_models_ready {
                        kit::status_line(ui, FASTER_MODELS_MISSING, t.warning);
                    }
                    if job_error.is_some() {
                        kit::status_line(ui, "The last download or installation failed: the reason is under Details", t.error);
                    }
                    kit::details(ui, "ai_models_details", |ui| {
                        if let Some(why) = &job_error {
                            kit::note(ui, why);
                        }
                        kit::row(ui, "In Clean", |ui| kit::value_text(ui, &status.provider_summary, !status.ready));
                        kit::row(ui, "While scanning", |ui| kit::value_text(ui, &status.live_variant_summary, !status.live_models_ready));
                        if let Some(why) = &status.live_models_error {
                            kit::note(ui, &format!("Faster models missing: {why}"));
                        }
                        if let Some(why) = &status.optional_models_error {
                            kit::note(ui, &format!("Models with the longer memory missing: {why}"));
                        }
                        if status.ready {
                            kit::row(ui, "Model for scanning", |ui| {
                                let selected_label = match status.live_variant_override {
                                    Some(v) => v.display_name().to_string(),
                                    None => match status.active_live_variant {
                                        Some(v) => format!("Auto ({})", v.display_name()),
                                        None => "Auto (fastest)".to_string(),
                                    },
                                };
                                ui.add_enabled_ui(!busy, |ui| {
                                    egui::ComboBox::from_id_salt("ai_live_variant_override")
                                        .selected_text(selected_label)
                                        .show_ui(ui, |ui| {
                                            if ui.selectable_label(status.live_variant_override.is_none(), "Auto (fastest)").clicked() {
                                                selected_override = Some(None);
                                            }
                                            for &v in &status.installed_live_variants {
                                                if ui.selectable_label(status.live_variant_override == Some(v), v.display_name()).clicked() {
                                                    selected_override = Some(Some(v));
                                                }
                                            }
                                            if status.models_ready {
                                                let v = ModelVariant::Sam21Tiny1024Fp32;
                                                if ui.selectable_label(status.live_variant_override == Some(v), v.display_name()).clicked() {
                                                    selected_override = Some(Some(v));
                                                }
                                            }
                                        })
                                        .response
                                        .on_disabled_hover_text(blocked.unwrap_or_default());
                                });
                            });
                        }
                        kit::row(ui, "Models", |ui| {
                            kit::value_text(
                                ui,
                                &if status.models_ready {
                                    format!("Checked · {}", status.models_dir.display())
                                } else {
                                    format!("Missing (~{ESTIMATED_MODELS_MB:.0} MB) · {}", status.models_dir.display())
                                },
                                !status.models_ready,
                            );
                        });
                        kit::row(ui, "Runtime", |ui| {
                            kit::value_text(
                                ui,
                                &if status.runtime_ready {
                                    format!("Checked · ONNX Runtime {ORT_VERSION_PIN} + DirectML {DIRECTML_VERSION_PIN}")
                                } else {
                                    format!("Missing (~{ESTIMATED_RUNTIME_MB:.0} MB) · {}", status.runtime_dir.display())
                                },
                                !status.runtime_ready,
                            );
                        });
                        if status.ready {
                            ui.horizontal(|ui| {
                                if kit::button(ui, "Test Speed Again", Button::Normal, !busy)
                                    .on_hover_text(blocked.unwrap_or("Compare the installed models on this PC's graphics card and choose the fastest for scanning"))
                                    .clicked()
                                {
                                    action_rebenchmark = true;
                                }
                                if status.live_models_ready && !status.mem4_models_ready {
                                    let label = format!("Install Longer Memory (about {LIVE_512_ESTIMATED_MB:.0} MB)");
                                    if kit::button(ui, &label, Button::Normal, !busy)
                                        .on_hover_text(blocked.unwrap_or("Optional faster models that remember four pictures instead of two (mem4, 512 px)"))
                                        .clicked()
                                    {
                                        action_download_mem4 = true;
                                    }
                                }
                            });
                        }
                    });
                });

                ui.add_space(t.space_8);
                kit::note(
                    ui,
                    "Before downloading (about 600 MB from GitHub & NuGet, with Hugging Face fallback for 1024 px, verified by SHA-256), please review the bundled third-party terms:",
                );
                ui.add_space(t.space_4);
                kit::frame(Surface::Panel).inner_margin(Margin::same(t.space_8 as i8)).show(ui, |ui| {
                    kit::note(ui, &format!("• SAM 2.1 Hiera-Tiny ONNX ({SAM21_TINY_HF_REPO} & 512 px export from facebook/sam2.1-hiera-tiny): Apache-2.0 licence. Never uses Revo Scan's proprietary encrypted models."));
                    kit::note(ui, &format!("• ONNX Runtime {ORT_VERSION_PIN} (Microsoft.ML.OnnxRuntime.DirectML): MIT licence + ThirdPartyNotices."));
                    kit::note(ui, &format!("• DirectML {DIRECTML_VERSION_PIN} (Microsoft.AI.DirectML): Microsoft Software License — Windows/Xbox only, app-bundled only, includes Microsoft diagnostic/error telemetry notice."));
                });

                ui.add_space(t.space_12);
                ui.horizontal(|ui| {
                    if !status.ready {
                        if kit::button(
                            ui,
                            if app.busy.is_some() { "Working…" } else { "Download AI Models (about 600 MB)" },
                            Button::Primary,
                            !busy,
                        )
                        .on_hover_text(blocked.unwrap_or("Download the models and the runtime they need, then check them"))
                        .clicked()
                        {
                            action_download = true;
                        }
                    } else if !status.live_models_ready {
                        let dl_label = format!("Download Faster Models (about {LIVE_512_ESTIMATED_MB:.0} MB)");
                        if kit::button(
                            ui,
                            if app.busy.is_some() { "Working…" } else { &dl_label },
                            Button::Primary,
                            !busy && status.live_download_available,
                        )
                        .on_hover_text(blocked.unwrap_or("Smaller models that keep up with a running scan"))
                        .clicked()
                        {
                            action_download_512 = true;
                        }
                    }
                    if kit::button(ui, "Install From Folder…", Button::Normal, !busy)
                        .on_hover_text(blocked.unwrap_or("Copy the files from a folder on this PC and check them"))
                        .clicked()
                    {
                        action_install_folder = true;
                    }
                    if status.models_dir.exists() || status.runtime_dir.exists() {
                        if kit::button(ui, "Remove", Button::Danger, !busy).on_hover_text(blocked.unwrap_or("Delete the models and the runtime from this PC")).clicked() {
                            action_remove = true;
                        }
                    }
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if kit::button(ui, "Check Files", Button::Normal, !busy).on_hover_text(blocked.unwrap_or("Check the installed files again")).clicked() {
                            action_refresh = true;
                        }
                    });
                });
            });
        });
    if response.should_close() {
        close = true;
    }

    if close {
        app.close_ai_models();
    }
    if action_refresh {
        app.refresh_ai_status();
    }
    if action_install_folder {
        app.pick(ctx, PickPurpose::AiPackFolder);
    }
    if action_download {
        app.run_ai_model_job(ScanCraftApp::download_ai_pack);
    }
    if action_download_512 {
        app.run_ai_model_job(ScanCraftApp::download_live_512_pack);
    }
    if action_download_mem4 {
        app.run_ai_model_job(ScanCraftApp::download_mem4_live_pack);
    }
    if action_rebenchmark {
        app.run_ai_model_job(ScanCraftApp::rebenchmark_live_ai);
    }
    if let Some(choice) = selected_override {
        app.run_ai_model_job(|a| a.set_live_ai_variant(choice));
    }
    if action_remove {
        app.ai_object.scan.ask_remove = true;
    }
}

/// The question before the models are deleted, in place of the dialog.
fn ask_remove(app: &mut ScanCraftApp, ctx: &egui::Context) {
    let message = format!("The AI models ({:.0} MB) are deleted from this PC. AI Object works again only after a new download. Your scans are not changed.", app.ai_status.total_mb());
    let actions = kit::Actions { cancel: Some("Cancel"), destructive: Some(("Remove", app.ai_models_blocked().is_none())), ..Default::default() };
    match kit::confirm_modal(ctx, egui::Id::new("remove_ai_models"), crate::ui_shell::warning_icon(), "Remove AI Models", &message, &actions) {
        Some(kit::Choice::Destructive) => {
            app.ai_object.scan.ask_remove = false;
            app.run_ai_model_job(ScanCraftApp::remove_ai_pack);
        }
        Some(_) => app.ai_object.scan.ask_remove = false,
        None => {}
    }
}

/// Interactive split view for `Tool::AiSegment`: the selected colour picture with the object on the
/// left, the pass's points on the right (rendered inside `central` viewport pane).
pub fn ai_segment_panes(
    app: &mut ScanCraftApp,
    ctx: &egui::Context,
    ui: &mut egui::Ui,
    rect: Rect,
    render_3d: &mut dyn FnMut(&mut ScanCraftApp, &egui::Context, &mut egui::Ui, Rect),
) {
    let t = Tokens::get();
    let mid = rect.center().x;
    let gap = 1.0;
    let left_rect = Rect::from_min_max(rect.min, pos2(mid - gap, rect.max.y));
    let right_rect = Rect::from_min_max(pos2(mid + gap, rect.min.y), rect.max);

    ui.painter().line_segment([pos2(mid, rect.min.y), pos2(mid, rect.max.y)], egui::Stroke::new(1.0, t.border));

    let mut left_ui = ui.new_child(egui::UiBuilder::new().max_rect(left_rect));
    left_ui.painter().rect_filled(left_rect, 0.0, t.viewport_bottom);
    let inner = left_rect.shrink(t.space_12);
    let mut click_pick: Option<ImagePick> = None;

    if let Some(ai) = app.ai_picking.as_mut() {
        let caption = picture_caption(ai);
        let caption = left_ui.painter().layout(caption, egui::FontId::proportional(t.font_body), t.text, inner.width().max(10.0));
        let room = Rect::from_min_max(pos2(inner.left(), inner.top() + caption.size().y + t.space_8), inner.max);
        left_ui.painter().galley(inner.min, caption, t.text);
        let tex_id = ai.texture(ctx).id();
        let (raw_w, raw_h) = ai.current_dimensions();
        let (iw, ih) = (raw_w as f32, raw_h as f32);
        let scale = (room.width() / iw.max(1.0)).min(room.height() / ih.max(1.0)).max(0.0);
        let size = vec2(iw * scale, ih * scale);
        let img_rect = Rect::from_center_size(room.center(), size);
        left_ui.painter().image(
            tex_id,
            img_rect,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            egui::Color32::WHITE,
        );
        let resp = left_ui.allocate_rect(img_rect, Sense::click_and_drag()).on_hover_cursor(egui::CursorIcon::Crosshair);
        let at = |nx: f32, ny: f32| ((nx * iw).clamp(0.0, iw - 1.0), (ny * ih).clamp(0.0, ih - 1.0));
        click_pick = crate::ui_viewport::object_gesture(&left_ui, &resp, img_rect, false).map(|action| {
            let ((x, y), positive, corner) = match action {
                LiveAction::Include { nx, ny } => (at(nx, ny), true, None),
                LiveAction::Exclude { nx, ny } => (at(nx, ny), false, None),
                LiveAction::Box { nx0, ny0, nx1, ny1 } => (at(nx0, ny0), true, Some(at(nx1, ny1).into())),
            };
            ImagePick { x, y, positive, corner }
        });
    }

    if let Some(pick) = click_pick {
        app.add_ai_pick(pick);
    }

    // Right pane: the pass, with what Keep Object deletes in red.
    render_3d(app, ctx, ui, right_rect);
}

/// The line over the picture: which one, what is in it and what a click does.
fn picture_caption(ai: &AiPicking) -> String {
    let which = format!("Picture {} of {}", ai.selected + 1, ai.keyframe_count());
    if ai.found.is_some() && ai.current_mask().is_none_or(|m| m.status.is_lost()) {
        return format!("{which} · object not found here, so this picture is not used");
    }
    format!("{which} · {}", crate::ui_viewport::OBJECT_GESTURES)
}

/// Install AI Models…, grey with the reason during a capture and for `busy`. Whether it was clicked.
fn install_button(ui: &mut egui::Ui, kind: Button, why: Option<&str>) -> bool {
    let r = kit::wide_button(ui, "Install AI Models…", kind, why.is_none());
    why.into_iter().fold(r, grey_because).clicked()
}

/// Right-hand property card form when `Tool::AiSegment` is open.
pub fn ai_segment_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    if app.ai_picking.is_none() {
        // Why it cannot work here comes before any download.
        if let Some(why) = app.ai_object_blocked() {
            kit::status_line(ui, why, t.warning);
        } else if !app.ai_status.ready {
            kit::status_line(ui, "The AI models are not installed", t.warning);
            kit::note(ui, &format!("{PURPOSE_SENTENCE} {DOWNLOAD_SENTENCE}"));
            if install_button(ui, Button::Primary, app.ai_install_blocked()) {
                app.open_ai_models(Some(Wanted::Clean));
            }
        } else {
            // Opens by itself as soon as the app is free (`step_ai_object`).
            kit::status_line(ui, "Opening the pictures…", t.agent_busy);
        }
        return;
    }
    let scope = app.ai_object_scope_note();
    let fast_ready = app.ai_status.live_models_ready;
    let warning = app.keep_object_warning();
    let Some(ai) = app.ai_picking.as_mut() else { return };

    kit::row(ui, "Pass", |ui| kit::value_text(ui, &ai.pass_name, false));
    if let Some(note) = scope {
        kit::note(ui, note);
    }
    let mut picture = ai.selected + 1;
    if ai.keyframe_count() > 1 {
        kit::slider_row(ui, "Picture", &mut picture, 1..=ai.keyframe_count(), 0, &format!("of {}", ai.keyframe_count()));
    }
    ui.add_space(t.space_4);

    let (mut cancel, mut again, mut undo) = (false, false, false);
    if ai.nothing_there {
        kit::status_line(ui, NOTHING_THERE, t.warning);
    }
    let state = ai.state();
    match &state {
        AiState::NeedsClick if !ai.nothing_there => kit::status_line(ui, "Drag a box round the object in the picture", t.text),
        AiState::NeedsClick => {}
        AiState::Looking => kit::status_line(ui, "Looking for the object…", t.agent_busy),
        AiState::Checking { done, total } => kit::status_line(ui, &format!("Checking all pictures: {done} of {total}"), t.agent_busy),
        AiState::Marking => kit::status_line(ui, "Marking the points…", t.agent_busy),
        AiState::Stopping => kit::status_line(ui, "Stopping…", t.agent_busy),
        AiState::Stopped(why) => kit::status_line(ui, why.message(), if *why == RunEnd::Cancelled { t.text } else { t.warning }),
        AiState::Found => kit::status_line(ui, "Object found: Keep Object deletes the red points", t.agent_ok),
    }
    if matches!(state, AiState::Looking | AiState::Checking { .. } | AiState::Marking | AiState::Stopping) {
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(100));
        let stopping = state == AiState::Stopping;
        let r = kit::wide_button(ui, "Cancel Search", Button::Normal, !stopping);
        let r = if stopping { grey_because(r, "It stops after the picture it is looking at") } else { r.on_hover_text("Stop looking; the box and the clicks stay and nothing is changed") };
        cancel = r.clicked();
    }
    if matches!(state, AiState::Stopped(_)) {
        again = kit::wide_button(ui, "Try Again", Button::Primary, true).on_hover_text("Find the object in all pictures with the box and the clicks made so far").clicked();
    }
    let can_undo = ai.can_undo_click();
    let r = kit::wide_button(ui, if ai.last_is_box() { "Undo Last Box" } else { "Undo Last Click" }, Button::Normal, can_undo);
    let r = if can_undo { r.on_hover_text("Take it back and look again") } else { grey_because(r, "No box or click yet") };
    if r.clicked() {
        undo = true;
    }
    ui.add_space(t.space_4);
    kit::note_with_tip(
        ui,
        "Drag a box round the whole object. Then click a part that is missing, or Shift or right click what does not belong to it.",
        "One box is enough: the object is then found in all pictures of the pass. A click alone works for an object of one colour; of one with several colours it often finds only a part. Boxes and clicks can be made in any picture. Nothing is deleted before Keep Object.",
    );

    let mut fast = ai.fast_512 && fast_ready;
    kit::details(ui, "ai_object_details", |ui| {
        if let Some(m) = ai.current_mask() {
            kit::row(ui, "Match", |ui| {
                let status = match m.status {
                    scancraft_segment::TrackingStatus::Tracked => "good",
                    scancraft_segment::TrackingStatus::LowConfidence => "unsure",
                    scancraft_segment::TrackingStatus::Lost { .. } => "lost",
                };
                kit::value_text(ui, &format!("{status} · IoU {:.2} · stability {:.2}", m.iou_score, m.stability_score), m.status.is_lost());
            });
        }
        if let Some(found) = ai.found.as_ref().filter(|f| !f.provider.is_empty()) {
            kit::row(ui, "Runs on", |ui| kit::value_text(ui, &found.provider, false)).on_hover_text(&found.provider);
        }
        if let AiState::Stopped(why) = &state {
            if !why.detail().is_empty() {
                kit::note(ui, why.detail());
            }
        }
        ui.add_enabled_ui(fast_ready, |ui| {
            kit::checkbox(ui, "Fast model (512 px)", &mut fast)
                .on_hover_text("About three times faster; the exact model (1024 px) follows fine edges a little better. Changing it works the pass out again.")
                .on_disabled_hover_text("Download the faster models first");
        });
    });

    if let Some(found) = &ai.found {
        ui.add_space(t.space_4);
        kit::row(ui, "Keeps", |ui| kit::value_text(ui, &format!("{} of {} points", thousands(found.kept), thousands(found.labels.len())), found.kept == 0));
        kit::row(ui, "Deletes", |ui| kit::value_text(ui, &format!("{} points (red)", thousands(found.deleted())), false));
        if found.unseen > 0 {
            kit::note_with_tip(ui, &format!("{} of them are in no picture with the object", thousands(found.unseen)), "No picture shows whether they belong to the object: they are hidden or outside in every picture it was found in. They are deleted with the rest.");
        }
        kit::row(ui, "Found in", |ui| kit::value_text(ui, &format!("{} of {} pictures", thousands(found.found_in), thousands(found.pictures)), false))
            .on_hover_text("Pictures without the object are not used");
        if found.found_in == 0 {
            kit::status_line(ui, "The object was not found in any picture: choose another picture and draw a box round it there", t.warning);
        }
        if let Some(w) = &warning {
            kit::status_line(ui, w, t.warning);
        }
    }

    let selected = ai.selected + 1;
    if app.clean_ai_on_processor() {
        kit::status_line(ui, NO_GRAPHICS_CARD_CLEAN, t.warning);
    }
    ui.add_space(t.space_4);
    models_button(app, ui);

    if picture != selected {
        app.select_ai_picture(picture - 1);
    }
    if fast_ready && app.ai_picking.as_ref().is_some_and(|ai| ai.fast_512 != fast) {
        app.set_ai_fast(fast);
    }
    if cancel {
        app.cancel_ai_run();
    } else if again {
        app.try_ai_again();
    } else if undo {
        app.undo_ai_pick();
    }
}

/// "AI Models…" at the end of both cards: the dialog to install, check and remove them.
fn models_button(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    if kit::wide_button(ui, "AI Models…", Button::Ghost, true).on_hover_text("What is installed, its licences and its speed; install or remove the models").clicked() {
        app.open_ai_models(None);
    }
}

/// AI Object on the Scan stage: the choice what is captured, and where the object stands: to be
/// chosen, chosen, or lost.
pub fn scan_live_ai_controls(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    // Below the Pass finished strip the card holds two things; alone, its title says it.
    if crate::ui_panels::scan_strip_visible(app) {
        kit::section_heading(ui, crate::ai_object::NAME);
        ui.add_space(t.space_4);
    }
    crate::ui_ai_choose::card_row(app, ui);
    let state = app.object_state();
    let no_colour_camera = app.connection.as_ref().is_some_and(|c| !c.capabilities.has_rgb_camera);
    if !app.ai_status.ready {
        ui.add_space(t.space_4);
        if state == ObjectState::NoModels {
            kit::status_line(ui, "Nothing is captured until the AI models are installed, or Everything is chosen", t.warning);
        } else {
            kit::status_line(ui, "The AI models are not installed", t.warning);
        }
        kit::note(ui, &format!("{PURPOSE_SENTENCE} {DOWNLOAD_SENTENCE}"));
        // Why it cannot work here comes before any download.
        let why = if app.capture != Capture::Idle { Some("Stop the capture first") } else { no_colour_camera.then_some("This scanner has no colour camera, which AI Object needs") };
        if install_button(ui, Button::Normal, why.or(app.ai_install_blocked())) {
            app.open_ai_models(Some(Wanted::Scan));
        }
        return;
    }
    if state != ObjectState::Off {
        ui.add_space(t.space_6);
        object_state_rows(app, ui, &state);
        live_details(app, ui);
    }
    if app.live_ai_on_processor() {
        kit::status_line(ui, NO_GRAPHICS_CARD_SCAN, t.warning);
    } else if !matches!(state, ObjectState::Off | ObjectState::Whole(_)) && !app.ai_status.live_models_ready {
        kit::status_line(ui, FASTER_MODELS_MISSING, t.warning);
    }
    ui.add_space(t.space_4);
    models_button(app, ui);
}

/// W5: what the user has to expect on a computer without a graphics card the AI can use.
const NO_GRAPHICS_CARD_SCAN: &str = "No suitable graphics card: the AI runs on the processor and may be too slow to follow the object, so a scan of only the object may capture nothing";
const NO_GRAPHICS_CARD_CLEAN: &str = "No suitable graphics card: the AI runs on the processor, so a long pass can take several minutes";

/// Where the object stands, and the button that goes on from there.
fn object_state_rows(app: &mut ScanCraftApp, ui: &mut egui::Ui, state: &ObjectState) {
    let t = Tokens::get();
    let mut again = false;
    match state {
        ObjectState::Off | ObjectState::NoModels => {}
        ObjectState::NoScanner => kit::status_line(ui, "Choose the object once a scanner is connected", t.text_dim),
        ObjectState::Whole(_) => {
            if app.object_chosen() {
                kit::note(ui, "The object stays chosen for the next pass that can use it.");
            }
        }
        ObjectState::NotChosen => {
            kit::status_line(ui, "Choose the object", if app.capture == Capture::Idle { t.text } else { t.warning });
            kit::note(ui, "Nothing is captured until you drag a box round it in the colour picture, or click it.");
            if app.live_stream_running() {
                let open = app.object_picture_open();
                let r = kit::wide_button(ui, "Choose the Object", Button::Primary, !open);
                let r = if open { grey_because(r, "Click it in the picture beside this card") } else { r.on_hover_text("Open the colour picture large") };
                if r.clicked() {
                    app.open_object_picture();
                }
            } else {
                let why = app.preview_for_choosing_blocked();
                let r = kit::wide_button(ui, "Start Live Preview", Button::Primary, why.is_none());
                let r = why.map_or_else(|| r.clone().on_hover_text("Show the colour picture to choose the object in"), |why| grey_because(r.clone(), why));
                if r.clicked() {
                    app.open_object_picture();
                }
            }
        }
        ObjectState::GettingReady => kit::status_line(ui, "Getting the AI ready…", t.agent_busy),
        ObjectState::Finding => kit::status_line(ui, "Looking for the object…", t.agent_busy),
        ObjectState::Chosen => {
            let text = if app.same_object_as_last_pass() { "Same object as the last pass" } else { "Object chosen: press Start" };
            kit::status_line(ui, text, t.agent_ok);
            again = true;
        }
        ObjectState::Capturing => {
            kit::status_line(ui, "Object found: only it is captured", t.agent_ok);
            again = true;
        }
        ObjectState::Lost => {
            kit::status_line(ui, "Object lost: nothing is captured", t.warning);
            kit::note(ui, "Show it to the camera, or choose it again.");
            again = true;
        }
        ObjectState::Held(why) => {
            kit::status_line(ui, why, t.warning);
            again = app.object_chosen();
        }
    }
    let held = app.live_ai.hud().held_frames;
    if app.capture != Capture::Idle && held > 0 {
        kit::row(ui, "Left out", |ui| kit::value_text(ui, &format!("{} frame{}", thousands(held as usize), if held == 1 { "" } else { "s" }), true)).on_hover_text("Frames of this capture without the object");
    }
    if again {
        // A lost object is not forgotten before the next click: with the picture open the button
        // would do nothing.
        let open = *state == ObjectState::Lost && app.object_picture_open();
        let r = kit::wide_button(ui, "Choose Again", Button::Normal, !open);
        let r = if open { grey_because(r, "Click it in the picture beside this card") } else { r.on_hover_text(app.choose_again_tip()) };
        if r.clicked() {
            app.choose_object_again();
        }
    }
    if !matches!(state, ObjectState::Whole(_)) {
        if app.live_mask_follows_object() {
            kit::note_with_tip(
                ui,
                crate::live_ai::ROUND_OBJECT_HINT,
                "Only the object is tracked in this mode, not what stands still behind it: turn it by hand, or move the scanner round it. The capture runs about a quarter of a second behind, because each frame waits for the AI.",
            );
        } else if scancraft_pipeline::can_follow_object(&app.hint_config()) {
            // The one choice a hand-held scan may need: whether the object is turned.
            scene_choice_rows(app, ui);
        }
    }
}

/// Figures and rare settings.
fn live_details(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let hud = app.live_ai.hud();
    let follows = app.live_mask_follows_object();
    let scene_shown = scancraft_pipeline::can_follow_object(&app.hint_config());
    kit::details(ui, "live_ai_details", |ui| {
        if !follows {
            let mut erode = app.settings.live_ai_erode;
            if kit::checkbox(ui, "Trim the object's edge", &mut erode)
                .on_hover_text("Leaves out a thin rim of the object (about 5 % of its points) to keep background points out; turn off to keep every edge point")
                .changed()
            {
                app.settings.live_ai_erode = erode;
                app.sync_live_ai_setting();
            }
            if !scene_shown {
                scene_choice_rows(app, ui);
            }
        }
        if let crate::live_ai::LivePhase::Unavailable(why) = &hud.phase {
            kit::note(ui, why);
        }
        if let Some(iou) = hud.iou {
            kit::row(ui, "Match", |ui| {
                let unstable = iou < PostprocessConfig::default().min_iou;
                let provider = hud.provider.as_deref().unwrap_or("");
                let speed = hud.sam_ms.map(|ms| format!(" · ~{ms:.0} ms/f")).unwrap_or_default();
                kit::value_text(ui, &format!("IoU {iou:.2} · {provider}{speed}"), unstable);
            });
        }
        if hud.mask_age_frames.is_some() || hud.mask_age_ms.is_some() {
            kit::row(ui, "AI delay", |ui| {
                let lag = match (hud.mask_age_ms, hud.mask_age_frames) {
                    (Some(ms), Some(f)) => format!("{ms} ms ({f} f)"),
                    (None, Some(f)) => format!("{f} frames"),
                    (Some(ms), None) => format!("{ms} ms"),
                    (None, None) => unreachable!(),
                };
                let lagging = hud.phase == crate::live_ai::LivePhase::Lagging;
                let suffix = (hud.erode_px > 0).then(|| format!(" · trimmed {} px", hud.erode_px)).unwrap_or_default();
                kit::value_text(ui, &format!("{lag}{suffix}"), lagging);
            });
        }
        if hud.iou.is_none() && hud.mask_age_frames.is_none() && hud.mask_age_ms.is_none() {
            kit::note(ui, "Figures of the AI appear here while it follows the object.");
        }
    });
}

/// "Scene": what the tracker registers while AI Object is on (`scene_basis.rs`), and what it is
/// registering now.
fn scene_choice_rows(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    use crate::live_ai::SceneChoice;
    let current = app.live_ai.scene_choice();
    let mut chosen = current;
    kit::row(ui, "Scene", |ui| {
        egui::ComboBox::from_id_salt("live_ai_scene")
            .selected_text(current.label())
            .show_ui(ui, |ui| {
                for c in SceneChoice::ALL {
                    ui.selectable_value(&mut chosen, c, c.label()).on_hover_text(scene_choice_tip(c));
                }
            })
            .response
            .on_hover_text(scene_choice_tip(current));
    });
    if chosen != current {
        app.live_ai.set_scene_choice(chosen);
    }
    let hud = app.live_ai.hud();
    if let Some(basis) = hud.basis {
        kit::row(ui, "Tracking on", |ui| {
            let auto = if hud.basis_auto { " (automatic)" } else { "" };
            kit::value_text(ui, &format!("{}{auto}", crate::live_ai::basis_label(basis)), false);
        });
    }
}

fn scene_choice_tip(choice: crate::live_ai::SceneChoice) -> &'static str {
    use crate::live_ai::SceneChoice;
    match choice {
        SceneChoice::ScannerMoves => "The scanner moves around a still object: the whole scene (desk, wall) keeps the position steady, and only the object is captured. Not available with a turntable scan mode (that follows the object). A pass whose model was made on the object (it began there, or the object was turned and followed) stays on it: its model has no background to hold on to, and the Tracking on line says so.",
        SceneChoice::ObjectMoves => "The object moves in front of a still background (a turntable): the scanner follows the object only, so the still background cannot hold it in place.",
        SceneChoice::Automatic => "Starts as the scan settings say (a turntable mode: the object moves) and switches when the object and the rest of the picture move differently (this takes about ten frames). If you turn the object by hand, choose Object moves from the start.",
    }
}
