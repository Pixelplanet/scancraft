//! AI Pack settings/consent modal and AI Object Segmentation tool UI.

use eframe::egui::{self, Align, Layout, Margin, Rect, Sense, pos2, vec2};
use scancraft_segment::manifest::{DIRECTML_VERSION_PIN, ORT_VERSION_PIN, SAM21_TINY_HF_REPO};
use scancraft_segment::{ModelVariant, PostprocessConfig};
use scancraft_ui::kit::{self, Button, Surface};
use scancraft_ui::Tokens;

use crate::ai_pack::{
    DOWNLOAD_SENTENCE, ESTIMATED_MODELS_MB, ESTIMATED_RUNTIME_MB, LIVE_512_ESTIMATED_MB,
    PURPOSE_SENTENCE,
};
use crate::ai_segment::ImagePick;
use crate::app::{Capture, ScanCraftApp};
use crate::file_picker::PickPurpose;
use crate::model::thousands;
use crate::ui_panels::grey_because;

/// Modal dialog for installing, consenting to licences, inspecting, or removing the AI Pack.
pub fn ai_pack_modal(app: &mut ScanCraftApp, ctx: &egui::Context) {
    if !app.ai_pack_modal {
        return;
    }
    let t = Tokens::get();
    let status = app.ai_status.clone();
    let busy = app.busy.is_some();
    let mut close = false;
    let mut action_download = false;
    let mut action_download_512 = false;
    let mut action_download_mem4 = false;
    let mut action_install_folder = false;
    let mut action_remove = false;
    let mut action_refresh = false;
    let mut action_rebenchmark = false;
    let mut selected_override: Option<Option<ModelVariant>> = None;

    egui::Area::new(egui::Id::new("ai-pack-backdrop"))
        .fixed_pos(pos2(0.0, 0.0))
        .order(egui::Order::Foreground)
        .show(ctx, |ui| {
            let screen = ctx.content_rect();
            ui.allocate_rect(screen, Sense::click());
            ui.painter().rect_filled(screen, 0.0, egui::Color32::from_black_alpha(150));
        });

    egui::Window::new("ai-pack-dialog")
        .title_bar(false)
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, vec2(0.0, 0.0))
        .fixed_size(vec2(580.0, 0.0))
        .order(egui::Order::Foreground)
        .frame(kit::frame(Surface::Feature).inner_margin(Margin::same(t.space_16 as i8)))
        .show(ctx, |ui| {
            kit::scope(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("AI Object Segmentation (SAM 2.1 + DirectML)").size(15.0).strong().color(t.text));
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
                        } else if busy {
                            "Downloading…".to_string()
                        } else {
                            "Not installed".to_string()
                        };
                        kit::status_line(ui, &msg, if status.ready { t.agent_ok } else { t.warning });
                    });
                    kit::row(ui, "Backend", |ui| kit::value_text(ui, &status.provider_summary, !status.ready));
                    kit::row(ui, "Live tracking", |ui| kit::value_text(ui, &status.live_variant_summary, !status.live_models_ready));
                    if let Some(why) = &status.live_models_error {
                        kit::status_line(ui, &format!("Fast 512 px models missing: {why}"), t.warning);
                    }
                    if let Some(why) = &status.optional_models_error {
                        kit::note(ui, &format!("Optional mem4 models missing: {why}"));
                    }
                    if status.ready {
                        kit::row(ui, "Live model", |ui| {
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
                                    });
                            });
                        });
                    }
                    kit::row(ui, "Models", |ui| {
                        kit::value_text(
                            ui,
                            &if status.models_ready {
                                format!("Verified · {}", status.models_dir.display())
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
                                format!("Verified ORT {ORT_VERSION_PIN} + DirectML {DIRECTML_VERSION_PIN}")
                            } else {
                                format!("Missing (~{ESTIMATED_RUNTIME_MB:.0} MB) · {}", status.runtime_dir.display())
                            },
                            !status.runtime_ready,
                        );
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
                            if busy { "Working…" } else { "Download AI Models (~600 MB)" },
                            Button::Primary,
                            !busy,
                        )
                        .on_hover_text(if busy { BUSY } else { "Download the models and the runtime they need, then check them" })
                        .clicked()
                        {
                            action_download = true;
                        }
                    } else if !status.live_models_ready {
                        let dl_label = format!("Download 512 px Live Pack (~{LIVE_512_ESTIMATED_MB:.0} MB)");
                        if kit::button(
                            ui,
                            if busy { "Working…" } else { &dl_label },
                            Button::Primary,
                            !busy && status.live_download_available,
                        )
                        .on_hover_text(if busy { BUSY } else { "Download mem2 FP16 + FP32 512 px models from GitHub release ai-models-sam21-v1" })
                        .clicked()
                        {
                            action_download_512 = true;
                        }
                    } else if !status.mem4_models_ready {
                        let mem4_label = format!("Install mem4 (~{LIVE_512_ESTIMATED_MB:.0} MB)");
                        if kit::button(
                            ui,
                            if busy { "Working…" } else { &mem4_label },
                            Button::Normal,
                            !busy,
                        )
                        .on_hover_text(if busy { BUSY } else { "Optional 4-frame-memory 512 px models (FP16 + FP32) from GitHub release ai-models-sam21-v1" })
                        .clicked()
                        {
                            action_download_mem4 = true;
                        }
                    } else {
                        kit::button(ui, "Installed", Button::Normal, false).on_hover_text("Every model is installed");
                    }
                    if kit::button(ui, "From folder…", Button::Normal, !busy)
                        .on_hover_text(if busy { BUSY } else { "Copy and SHA-256-verify pre-downloaded model/runtime files from a local folder" })
                        .clicked()
                    {
                        action_install_folder = true;
                    }
                    if status.ready {
                        if kit::button(ui, "Re-run Benchmark", Button::Normal, !busy)
                            .on_hover_text(if busy { BUSY } else { "Re-run the DirectML self-test and speed benchmark across installed live variants" })
                            .clicked()
                        {
                            action_rebenchmark = true;
                        }
                    }
                    if status.models_dir.exists() || status.runtime_dir.exists() {
                        if kit::button(ui, "Remove", Button::Danger, !busy).on_hover_text(if busy { BUSY } else { "Delete the models and the runtime from this PC" }).clicked() {
                            action_remove = true;
                        }
                    }
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if kit::button(ui, "Recheck", Button::Normal, !busy).on_hover_text(if busy { BUSY } else { "Check the installed files again" }).clicked() {
                            action_refresh = true;
                        }
                    });
                });
            });
        });

    if close {
        app.ai_pack_modal = false;
    }
    if action_refresh {
        app.refresh_ai_status();
    }
    if action_install_folder {
        app.pick(ctx, PickPurpose::AiPackFolder);
    }
    if action_download {
        app.download_ai_pack();
    }
    if action_download_512 {
        app.download_live_512_pack();
    }
    if action_download_mem4 {
        app.download_mem4_live_pack();
    }
    if action_rebenchmark {
        app.rebenchmark_live_ai();
    }
    if let Some(choice) = selected_override {
        app.set_live_ai_variant(choice);
    }
    if action_remove {
        app.remove_ai_pack();
    }
}

/// Interactive split view for `Tool::AiSegment`: selected RGB keyframe + mask on the left,
/// 3D pass preview on the right (rendered inside `central` viewport pane).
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

    // Left pane: interactive RGB keyframe canvas.
    let mut left_ui = ui.new_child(egui::UiBuilder::new().max_rect(left_rect));
    left_ui.painter().rect_filled(left_rect, 0.0, t.viewport_bottom);
    let inner = left_rect.shrink(t.space_12);
    let mut click_pick: Option<ImagePick> = None;

    if let Some(ai) = app.ai_picking.as_mut() {
        let tex_id = ai.texture(ctx).id();
        let (raw_w, raw_h) = ai.current_dimensions();
        let (iw, ih) = (raw_w as f32, raw_h as f32);
        let scale = (inner.width() / iw.max(1.0)).min(inner.height() / ih.max(1.0));
        let size = vec2(iw * scale, ih * scale);
        let img_rect = Rect::from_center_size(inner.center(), size);
        left_ui.painter().image(
            tex_id,
            img_rect,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            egui::Color32::WHITE,
        );
        let resp = left_ui.allocate_rect(img_rect, Sense::click());
        if ai.propagate_progress.is_none() {
            let positive = if resp.clicked() {
                Some(!left_ui.input(|i| i.modifiers.shift))
            } else if resp.secondary_clicked() {
                Some(false)
            } else {
                None
            };
            if let (Some(pos), Some(pointer)) = (positive, resp.interact_pointer_pos()) {
                let rel_x = ((pointer.x - img_rect.min.x) / img_rect.width().max(1.0)) * iw;
                let rel_y = ((pointer.y - img_rect.min.y) / img_rect.height().max(1.0)) * ih;
                click_pick = Some(ImagePick {
                    x: rel_x.clamp(0.0, iw - 1.0),
                    y: rel_y.clamp(0.0, ih - 1.0),
                    positive: pos,
                });
            }
        }
        let pill_pos = pos2(left_rect.min.x + t.space_12, left_rect.min.y + t.space_12);
        left_ui.painter().text(
            pill_pos,
            egui::Align2::LEFT_TOP,
            format!(
                "Keyframe {} of {} · Left click: include object · Shift/Right click: exclude background",
                ai.selected + 1,
                ai.keyframe_count()
            ),
            egui::FontId::proportional(t.font_body),
            t.text,
        );
    }

    if let Some(pick) = click_pick {
        app.add_ai_pick(pick);
    }

    // Right pane: normal 3D viewport showing the pass & green/red AI 3D preview.
    render_3d(app, ctx, ui, right_rect);
}

/// Install AI Models…, grey with the reason during a capture and for `busy`. Whether it was clicked.
fn install_button(app: &ScanCraftApp, ui: &mut egui::Ui, kind: Button, busy: Option<&str>) -> bool {
    let why = if app.capture != Capture::Idle { Some("Stop the capture first") } else { busy };
    let r = kit::wide_button(ui, "Install AI Models…", kind, why.is_none());
    why.into_iter().fold(r, grey_because).clicked()
}

const PROPAGATING: &str = "Propagating: wait or cancel";

/// Why the AI cards' buttons are grey while the app works on something.
const BUSY: &str = "Another operation is running";

/// Right-hand property card form when `Tool::AiSegment` is open.
pub fn ai_segment_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    if !app.ai_status.ready {
        kit::status_line(ui, "The AI models are not installed", t.warning);
        kit::note(ui, &format!("{PURPOSE_SENTENCE} {DOWNLOAD_SENTENCE}"));
        if install_button(app, ui, Button::Primary, app.busy.as_ref().map(|_| BUSY)) {
            app.ai_pack_modal = true;
        }
        return;
    }

    let busy = app.busy.is_some();
    if app.ai_picking.is_none() {
        // The tool stays open after the models were installed from this card: let it start.
        let blocked = app.ai_segment_blocked();
        kit::note(ui, blocked.unwrap_or("Select a pass with colour keyframes to start AI segmentation."));
        if kit::wide_button(ui, "Start AI Segment", Button::Primary, blocked.is_none()).clicked() {
            app.start_ai_picking();
        }
        return;
    }
    let Some(ai) = app.ai_picking.as_ref() else { return };

    let total_kfs = ai.keyframe_count();
    let decoded_kfs = ai.decoded_count();
    let propagating = ai.propagate_progress.as_ref().map(|p| {
        (p.0.load(std::sync::atomic::Ordering::Relaxed), p.1.load(std::sync::atomic::Ordering::Relaxed))
    });
    kit::row(ui, "Pass", |ui| kit::value_text(ui, &ai.pass_name, false));
    kit::row(ui, "Keyframes", |ui| {
        let label = if decoded_kfs < total_kfs {
            format!("{} (decoding {decoded_kfs}/{total_kfs}…)", thousands(total_kfs))
        } else {
            thousands(total_kfs)
        };
        kit::value_text(ui, &label, false);
    });
    let mut select_kf = None;
    kit::row(ui, "Frame", |ui| {
        let cur = ai.selected;
        let max = total_kfs.saturating_sub(1);
        ui.horizontal(|ui| {
            if ui.add_enabled(cur > 0 && propagating.is_none(), egui::Button::new("  <  ")).on_disabled_hover_text(if propagating.is_some() { PROPAGATING } else { "First keyframe" }).clicked() {
                select_kf = Some(cur - 1);
            }
            ui.label(egui::RichText::new(format!("{} / {}", cur + 1, total_kfs)).color(t.text));
            if ui.add_enabled(cur < max && propagating.is_none(), egui::Button::new("  >  ")).on_disabled_hover_text(if propagating.is_some() { PROPAGATING } else { "Last keyframe" }).clicked() {
                select_kf = Some(cur + 1);
            }
        });
    });

    if let Some(m) = ai.current_mask() {
        kit::row(ui, "Mask score", |ui| {
            let label = format!(
                "IoU {:.2} · stability {:.2} ({})",
                m.iou_score,
                m.stability_score,
                match m.status {
                    scancraft_segment::TrackingStatus::Tracked => "Tracking",
                    scancraft_segment::TrackingStatus::LowConfidence => "Low confidence",
                    scancraft_segment::TrackingStatus::Lost { .. } => "Lost",
                }
            );
            kit::value_text(ui, &label, m.status.is_lost());
        });
    }

    if let Some(labels) = &ai.labels {
        let kept = labels.iter().filter(|l| **l == scancraft_segment::PointLabel::Object).count();
        kit::row(ui, "3D object", |ui| {
            kit::value_text(ui, &format!("{} of {} pts", thousands(kept), thousands(ai.input.len())), kept == 0);
        });
        if !ai.provider_label.is_empty() {
            kit::row(ui, "Adapter", |ui| kit::value_text(ui, &ai.provider_label, false));
        }
    }

    let mut fast_512 = ai.fast_512 && app.ai_status.live_models_ready;
    let fast_toggle = ui
        .add_enabled(
            app.ai_status.live_models_ready && !busy,
            egui::Checkbox::new(&mut fast_512, "Fast 512 px model (quick preview)"),
        )
        .on_hover_text("Uses the 512 px model for ~3x faster interactive clicks and quick propagation (0.999 3D agreement vs 1024 px). Uncheck for full 1024 px detail on final propagation.")
        .on_disabled_hover_text(if app.ai_status.live_models_ready { BUSY } else { "Download the 512 px models first" });
    let fast_changed = fast_toggle.changed();

    ui.add_space(t.space_4);
    let picks_len = ai.current_prompts().len();
    let any_prompts = ai.any_prompts();
    let has_queued = ai.pending_reprompt.is_some();
    let mut do_undo = false;
    let mut do_propagate = false;
    let mut do_cancel = false;

    if let Some((done, tot)) = propagating {
        kit::status_line(ui, &format!("Propagating {done} / {tot} keyframes…"), t.agent_busy);
        if kit::wide_button(ui, "Cancel", Button::Danger, true).clicked() {
            do_cancel = true;
        }
    } else {
        if has_queued {
            kit::status_line(ui, "Click queued · updating as soon as the current mask finishes", t.text_dim);
        }
        ui.horizontal(|ui| {
            let r = kit::button(ui, "Undo point", Button::Normal, picks_len > 0);
            let r = if picks_len > 0 { r } else { grey_because(r, "No points on this keyframe") };
            if r.clicked() {
                do_undo = true;
            }
            if kit::button(ui, "Propagate all", Button::Primary, any_prompts && !busy)
                .on_hover_text(match (any_prompts, busy) {
                    (false, _) => "Click the object on a keyframe first",
                    (true, true) => BUSY,
                    (true, false) => "Track the prompted mask across all RGB keyframes and project onto 3D points",
                })
                .clicked()
            {
                do_propagate = true;
            }
        });
    }

    ui.add_space(t.space_4);
    kit::note(ui, "Click pixels on the left keyframe to segment the object with SAM 2.1, then run Propagate all before clicking Keep object.");

    if fast_changed {
        if let Some(ai_mut) = app.ai_picking.as_mut() {
            ai_mut.fast_512 = fast_512;
        }
    }
    if let Some(idx) = select_kf {
        app.select_ai_keyframe(idx);
    } else if do_cancel {
        app.cancel_ai_propagate();
    } else if do_undo {
        app.undo_ai_pick();
    } else if do_propagate {
        app.propagate_ai_segment();
    }
}

/// Renders the optional Live AI segmentation controls inside the Scan stage properties card.
///
/// Open by default once the models are installed: this is where the user learns that the mask
/// needs a click before anything is captured.
pub fn scan_live_ai_controls(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    // The card holds nothing else of the AI mask, so its section is always open (without the
    // models it is the way to install them, or to turn a mask left on off).
    kit::section(ui, "live_ai", "AI Mask (Experimental)", true, |ui| {
        if !app.ai_status.ready {
            kit::note(ui, &format!("The AI models are not installed. {PURPOSE_SENTENCE} {DOWNLOAD_SENTENCE}"));
            // A mask left on cannot run without the models, and every frame is held then: the
            // way out must not depend on them.
            if app.settings.live_ai_segment {
                kit::status_line(ui, "The live AI mask is on, so nothing is captured until the models are installed", t.warning);
                if kit::wide_button(ui, "Turn Off Live AI Mask", Button::Normal, true).clicked() {
                    app.settings.live_ai_segment = false;
                    app.sync_live_ai_setting();
                }
            }
            if install_button(app, ui, Button::Normal, None) {
                app.ai_pack_modal = true;
            }
            return;
        }
        let has_rgb = app.connection.as_ref().is_some_and(|c| c.capabilities.has_rgb_camera);
        let mut enabled = app.settings.live_ai_segment;
        // Switching off always works: a mask left on after the scanner changed would hold every
        // frame with no way back.
        // A Hybrid HD pass follows the object or the whole view, not one after the other.
        let fixed = matches!(app.capture, Capture::Starting | Capture::Running | Capture::Paused) && app.live_mask_follows_object();
        let toggle = ui.add_enabled((has_rgb || enabled) && !fixed, egui::Checkbox::new(&mut enabled, "Capture only the locked object"));
        let toggle = if fixed {
            toggle.on_disabled_hover_text("Stop the pass first: a Hybrid HD pass follows either the object or the whole view")
        } else if has_rgb || enabled {
            toggle.on_hover_text("Cuts every depth frame to the object you click in the colour view. Nothing is captured until the object is locked, or while it is lost. Works in passes with colour in Full-field HD, and in Hybrid HD by hand with Feature or Color tracking; other passes are captured whole.")
        } else if app.connection.is_none() {
            toggle.on_disabled_hover_text("Connect a scanner with a colour camera to use the AI mask")
        } else {
            toggle.on_disabled_hover_text("This scanner has no colour camera, which the AI mask needs")
        };
        if toggle.changed() {
            app.settings.live_ai_segment = enabled;
            app.sync_live_ai_setting();
        }
        if !enabled {
            kit::note(ui, "Off: every surface the scanner sees is captured.");
            return;
        }
        let hud = app.live_ai.hud();
        let warming = app.ai_engine.is_live_warming_up();
        let capturing = matches!(app.capture, Capture::Running | Capture::Paused);
        let pass_off = capturing && matches!(hud.phase, crate::live_ai::LivePhase::PassOff(_));
        if app.connection.is_none() {
            kit::status_line(ui, "No scanner with a colour camera is connected, so nothing is captured. Untick the box to capture everything.", t.warning);
        } else if !has_rgb {
            // Such a scan is captured whole (`live_ai::mask_off_reason`): nothing is held.
            kit::status_line(ui, "This scanner has no colour camera, so the live mask is off · every surface is captured", t.warning);
        } else if warming && !app.live_stream_running() {
            kit::status_line(ui, "Warming up AI mask…", t.agent_busy);
        } else if app.live_stream_running() {
            match hud.phase.message() {
                Some(m) => {
                    if warming && matches!(hud.phase, crate::live_ai::LivePhase::Locking | crate::live_ai::LivePhase::NeedsClick) {
                        kit::status_line(ui, "Warming up AI mask…", t.agent_busy);
                    } else {
                        kit::status_line(ui, &m, t.warning);
                    }
                }
                // Switched on during a running stream: the worker has not answered yet, so nothing
                // is locked (only `Tracking` means locked).
                None if matches!(hud.phase, crate::live_ai::LivePhase::Off) => kit::status_line(ui, "Starting the AI mask…", t.agent_busy),
                None => kit::status_line(ui, "Locked · capturing the object only", t.agent_ok),
            };
        } else {
            kit::status_line(ui, "Start Live Preview, then click the object to lock it", t.text_dim);
        }
        if has_rgb {
            if pass_off {
                if app.live_ai.holds_lock() {
                    kit::note(ui, "The locked object is kept for the next pass that can use the mask.");
                } else {
                    kit::note(ui, "No object is locked: click it in the colour view before a pass that can use the mask.");
                }
            } else if let Some(why) = (!capturing).then(|| app.live_mask_off_reason()).flatten() {
                // Said before Start: the chosen mode cannot be masked, so its pass is captured whole.
                kit::status_line(ui, &format!("Live mask off for the next pass · {why}"), t.warning);
            }
        }
        if let Some(iou) = hud.iou {
            kit::row(ui, "SAM 2.1", |ui| {
                let unstable = iou < PostprocessConfig::default().min_iou;
                let provider = hud.provider.as_deref().unwrap_or("");
                let speed = hud.sam_ms.map(|ms| format!(" · ~{ms:.0} ms/f")).unwrap_or_default();
                kit::value_text(ui, &format!("IoU {iou:.2} · {provider}{speed}"), unstable);
            });
        }
        if hud.mask_age_frames.is_some() || hud.mask_age_ms.is_some() {
            kit::row(ui, "Mask lag", |ui| {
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
        if app.live_mask_follows_object() {
            kit::note_with_tip(
                ui,
                "Only the object is tracked: turn it by hand, or move the scanner round it.",
                "What stands still behind the object is not used in this mode, so the object may be turned by hand while the scanner stays where it is. The capture runs about a quarter of a second behind, because each frame waits for the AI.",
            );
            kit::note(ui, crate::live_ai::ROUND_OBJECT_HINT);
        } else {
            let mut erode = app.settings.live_ai_erode;
            if ui
                .checkbox(&mut erode, "Trim mask edge")
                .on_hover_text("Shrinks the mask edge to keep background points out: 2 px when the mask is fresh, up to a few more when it lags behind the camera. Costs a thin rim of the object (about 5 % of the points); turn off to keep every edge point")
                .changed()
            {
                app.settings.live_ai_erode = erode;
                app.sync_live_ai_setting();
            }
            scene_choice_rows(app, ui, &hud);
        }
        if hud.held_frames > 0 {
            kit::row(ui, "Held back", |ui| kit::value_text(ui, &format!("{} frames not captured", thousands(hud.held_frames as usize)), true));
        }
        ui.horizontal(|ui| {
            if kit::button(ui, "Reset Mask", Button::Normal, true)
                .on_hover_text("Forget the locked object. Nothing is captured until you click it again.")
                .clicked()
            {
                app.reset_live_ai_mask();
            }
        });
        kit::note(ui, "In the colour view: click = object · Shift or right click = background · drag = box round the object.");
        ui.add_space(t.space_2);
    });
}

/// "Scene": what the tracker registers while the mask is on (`scene_basis.rs`), and what it is
/// registering now.
fn scene_choice_rows(app: &mut ScanCraftApp, ui: &mut egui::Ui, hud: &crate::live_ai::LiveHud) {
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
        SceneChoice::ScannerMoves => "The scanner moves around a still object: the whole scene (desk, wall) keeps the position steady, and only the locked object is captured. Not available with a turntable scan mode (that follows the object). A pass whose model was made on the object (it began there, or the object was turned and followed) stays on it: its model has no background to hold on to, and the Tracking on line says so.",
        SceneChoice::ObjectMoves => "The object moves in front of a still background (a turntable): the scanner follows the object only, so the still background cannot hold it in place.",
        SceneChoice::Automatic => "Starts as the scan settings say (a turntable mode: the object moves) and switches when the object and the rest of the picture move differently (this takes about ten frames). If you turn the object by hand, choose Object moves from the start.",
    }
}
