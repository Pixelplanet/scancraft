//! The Settings window (`docs/open-issues.md` 4.17): one place for the app's settings.
//!
//! Sections on the left, the section's settings on the right; the settings column scrolls when
//! the window is small (1280x720). Esc, a click outside, the header × and the Close button close
//! it. Every setting says what it is for in a short line and offers **Reset** while it differs
//! from its default; a change takes effect at once and is stored at once (`app_settings.rs`).
//! The window uses the app's kit only; the gear button in the app bar, the gear's menu and
//! Ctrl+comma open it (`ui_shell.rs`, `main.rs`).

use eframe::egui::{self, Align, Layout, Margin};
use scancraft_io::bundle::Item;
use scancraft_ui::kit::{self, Button};
use scancraft_ui::Tokens;

use crate::app::ScanCraftApp;
use crate::app_settings::{FolderSetting, SettingKey, SettingsLayout, SettingsSection};
use crate::file_picker::PickPurpose;
use crate::model::ExportFormat;

/// The Settings window. Drawn every frame while `app.settings_window.open`.
pub fn settings_window(app: &mut ScanCraftApp, ctx: &egui::Context) {
    if !app.settings_window.open {
        return;
    }
    let t = Tokens::get();
    // Fields the user is not typing into follow their setting (a Reset, a merged save of a
    // second instance).
    app.sync_folder_edits();
    let mut close = false;
    let mut layout = SettingsLayout::default();
    let screen = ctx.content_rect();
    let w = (screen.width() - 80.0).clamp(400.0, 860.0);
    // The settings column scrolls rather than pushing the window off a small screen.
    let max_content = (screen.height() - 230.0).max(200.0);
    let modal = egui::Modal::new(egui::Id::new("settings_window"))
        .frame(egui::Frame::NONE.fill(t.dialog_footer).corner_radius(t.radius_xl))
        .show(ctx, |ui| {
            ui.set_width(w);
            egui::Frame::NONE.fill(t.dialog_bg).corner_radius(egui::CornerRadius { nw: t.radius_xl, ne: t.radius_xl, sw: 0, se: 0 }).show(ui, |ui| {
                if kit::dialog_header(ui, "settings", "Settings", true) {
                    close = true;
                }
                ui.add_space(t.space_8);
                // The sections on the left, the settings on the right: two columns with
                // explicit rects and a vertical layout. A tall scroll area inside a
                // horizontal row would inherit the row's left-to-right layout and its
                // one-row-high clip rect, which lays the settings out in one long line.
                let row_top = ui.cursor().min;
                let row_w = ui.available_width();
                let nav_w = 150.0;
                let nav_rect = egui::Rect::from_min_size(row_top, egui::vec2(nav_w, max_content));
                let mut nav_ui = ui.new_child(egui::UiBuilder::new().max_rect(nav_rect).layout(egui::Layout::top_down(egui::Align::LEFT)));
                // The modal area's clip is the whole screen; keep each column's painting inside
                // its own rect (a vertical scroll area only narrows the clip in its own
                // direction, so the column's clip is what bounds the content's).
                nav_ui.shrink_clip_rect(nav_rect);
                let nav = egui::Frame::NONE.show(&mut nav_ui, |ui| {
                    ui.set_width(nav_w);
                    for section in SettingsSection::ALL {
                        let kind = if app.settings_window.section == section { Button::Primary } else { Button::Normal };
                        if kit::wide_button(ui, section.label(), kind, true).clicked() {
                            app.show_settings_section(section);
                        }
                        ui.add_space(t.space_4);
                    }
                });
                layout.nav = nav.response.rect;
                // The section's settings on the right, scrollable.
                let content_rect = egui::Rect::from_min_max(
                    egui::pos2(row_top.x + nav_w + t.space_12, row_top.y),
                    egui::pos2(row_top.x + row_w, row_top.y + max_content),
                );
                let mut content_ui = ui.new_child(egui::UiBuilder::new().max_rect(content_rect).layout(egui::Layout::top_down(egui::Align::LEFT)));
                content_ui.shrink_clip_rect(content_rect);
                let out = egui::ScrollArea::vertical().id_salt("settings_scroll").max_height(max_content).show(&mut content_ui, |ui| {
                    ui.set_width((w - nav_w - 48.0).max(200.0));
                    egui::Frame::NONE.inner_margin(Margin { left: 4, right: 12, top: 2, bottom: 6 }).show(ui, |ui| {
                        kit::scope(ui, |ui| section_body(app, ui, app.settings_window.section));
                    });
                });
                layout.content = out.inner_rect;
                layout.scroll_content = egui::Rect::from_min_size(out.inner_rect.min, out.content_size);
                // The row is as tall as its taller column; the footer follows it.
                let row_h = nav_ui.min_rect().height().max(out.inner_rect.height());
                ui.advance_cursor_after_rect(egui::Rect::from_min_size(row_top, egui::vec2(row_w, row_h)));
                ui.add_space(t.space_8);
                let footer = egui::Frame::NONE.show(ui, |ui| {
                    let actions = kit::Actions { cancel: Some("Close"), ..Default::default() };
                    if kit::dialog_footer(ui, &actions).choice.is_some() {
                        close = true;
                    }
                });
                layout.footer = footer.response.rect;
            });
        });
    layout.window = modal.response.rect;
    app.settings_window.layout = Some(layout);
    if modal.should_close() {
        close = true;
    }
    // A folder typed last may just have asked whether to create it: that answer comes first.
    if close && app.settings_window.pending_create.is_none() {
        app.close_settings();
    }
    // A folder that does not exist yet: offered to be created, never created behind the back.
    if let Some((_, path)) = app.settings_window.pending_create.clone() {
        let actions = kit::Actions { primary: Some(("Create", true)), cancel: Some("Cancel"), ..Default::default() };
        let message = format!("{} does not exist yet. Create it? No file is moved or deleted.", path.display());
        if let Some(choice) = kit::confirm_modal(ctx, egui::Id::new("settings_create_folder"), "folder", "Create Folder", &message, &actions) {
            match choice {
                kit::Choice::Primary => app.confirm_create_folder(),
                _ => app.cancel_create_folder(),
            }
        }
    }
}

/// One setting: its name with the Reset at the right (shown only while it differs from its
/// default, disabled with the reason while a run it would disturb is going on), the control,
/// and a short line saying what it is for.
fn setting_block(app: &mut ScanCraftApp, ui: &mut egui::Ui, key: SettingKey, note: &str, control: impl FnOnce(&mut ScanCraftApp, &mut egui::Ui)) {
    let t = Tokens::get();
    let differs = !key.is_default(app);
    let blocked = app.setting_blocked(key);
    let mut reset_clicked = false;
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(key.label()).strong().color(t.text));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if differs {
                let r = kit::button(ui, "Reset", Button::Normal, blocked.is_none()).on_hover_text("Back to the default");
                let r = match blocked {
                    Some(why) => crate::ui_panels::grey_because(r, why),
                    None => r,
                };
                if r.clicked() {
                    reset_clicked = true;
                }
            }
        });
    });
    if reset_clicked {
        key.reset(app);
    }
    control(app, ui);
    kit::note(ui, note);
    ui.add_space(t.space_10);
}

/// A folder setting: a text field (committed with Enter or when it loses the keyboard), Choose…
/// and Open, disabled with the reason while a run would be disturbed.
fn folder_block(app: &mut ScanCraftApp, ui: &mut egui::Ui, kind: FolderSetting, note: &str, purpose: PickPurpose) {
    let key = kind.key();
    setting_block(app, ui, key, note, |app, ui| {
        let t = Tokens::get();
        let blocked = app.setting_blocked(key);
        let i = kind.index();
        ui.horizontal(|ui| {
            let buttons_w = kit::button_width(ui, "Choose…") + kit::button_width(ui, "Open") + 2.0 * ui.spacing().item_spacing.x;
            let field_w = (ui.available_width() - buttons_w).max(60.0);
            let mut text = app.settings_window.folder_text[i].clone();
            // A stable id, so a test can give the field the keyboard without a click.
            let id = egui::Id::new(("settings_folder_field", i));
            let response = ui
                .add_enabled_ui(blocked.is_none(), |ui| {
                    let r = kit::text_edit(ui, &mut text).id(id).desired_width(field_w).show(ui).response.response;
                    match blocked.as_deref() {
                        Some(why) => crate::ui_panels::grey_because(r, why),
                        None => r,
                    }
                })
                .inner;
            if text != app.settings_window.folder_text[i] {
                app.set_folder_edit(kind, &text);
            }
            // Committed with Enter, or when the field loses the keyboard after a text was typed
            // into it (a click on Choose… included; a newer apply supersedes an unanswered create
            // offer). Esc closes the window and commits nothing; a field only clicked into and
            // out of again (no text typed) commits nothing either.
            let enter = ui.input(|i| i.key_pressed(egui::Key::Enter));
            let esc = ui.input(|i| i.key_pressed(egui::Key::Escape));
            let edited = text != app.settings_window.folder_synced[i];
            let focused = response.has_focus() || response.lost_focus();
            if blocked.is_none() && !esc && focused && (enter || (response.lost_focus() && edited)) {
                app.apply_folder_edit(kind);
            }
            let browsing = app.picker.is_open();
            if ui
                .add_enabled(blocked.is_none() && !browsing, egui::Button::new("Choose…"))
                .on_hover_text("Choose the folder with the file browser")
                .on_disabled_hover_text(blocked.as_deref().unwrap_or("A file window is already open"))
                .clicked()
            {
                app.pick(&ui.ctx().clone(), purpose);
            }
            if ui.add_enabled(blocked.is_none(), egui::Button::new("Open")).on_hover_text("Open the folder in the file browser").on_disabled_hover_text(blocked.as_deref().unwrap_or("")).clicked() {
                let dir = app.folder_effective(kind);
                if let Err(e) = crate::app_settings::open_in_file_browser(&dir) {
                    app.say(crate::app::Tone::Warning, e);
                }
            }
            ui.add_space(t.space_4);
        });
    });
}

/// The rows of one section.
fn section_body(app: &mut ScanCraftApp, ui: &mut egui::Ui, section: SettingsSection) {
    match section {
        SettingsSection::Projects => projects_section(app, ui),
        SettingsSection::Scanning => scanning_section(app, ui),
        SettingsSection::Export => export_section(app, ui),
        SettingsSection::AiModels => ai_models_section(app, ui),
    }
}

fn projects_section(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    folder_block(
        app,
        ui,
        FolderSetting::ProjectFolder,
        "New projects are proposed in this folder, and the Open dialog starts there. A save from the card does not change it; while none is set, the last save's folder is used.",
        PickPurpose::SettingsProjectFolder,
    );
    setting_block(
        app,
        ui,
        SettingKey::ProjectForm,
        "The form a new project is proposed in. A save from the card does not change it; while none is set, the last save's form is used.",
        |app, ui| {
            let mut index = match app.prefs.default_project_bundle {
                None => 0,
                Some(false) => 1,
                Some(true) => 2,
            };
            if kit::dropdown(ui, "settings_project_form", &mut index, &["As before (the last save's form)", "Project folder", "Bundle (one file)"], &[true, true, true]) {
                app.prefs.default_project_bundle = match index {
                    0 => None,
                    1 => Some(false),
                    _ => Some(true),
                };
                app.save_prefs();
            }
        },
    );
    setting_block(
        app,
        ui,
        SettingKey::BundleContents,
        "What Save as Bundle… puts into a bundle. The Save card's checkboxes are the same setting.",
        |app, ui| {
            let mut core = true;
            ui.add_enabled_ui(false, |ui| kit::checkbox(ui, Item::Core.label(), &mut core)).response.on_disabled_hover_text(format!("Always in a bundle. Needed for: {}", Item::Core.needed_for()));
            for item in Item::ALL.into_iter().filter(|i| *i != Item::Core) {
                let mut on = app.prefs.bundle_contents.includes(item);
                if kit::checkbox(ui, item.label(), &mut on).on_hover_text(format!("Needed for: {}", item.needed_for())).changed() {
                    app.set_bundle_item(item, on);
                }
            }
        },
    );
    folder_block(
        app,
        ui,
        FolderSetting::UnpackFolder,
        "Where an opened bundle is unpacked while its tab is open (it needs room for the whole bundle). Open bundles keep their working folder: the new folder applies to the next one opened. No file is moved.",
        PickPurpose::SettingsUnpackFolder,
    );
    setting_block(
        app,
        ui,
        SettingKey::RecordRaw,
        "Writes each pass's raw scanner stream into the project (pass-<id>/raw.bin, raw_rgb.bin), so the scan can be replayed and processed again later. Several MB per second; a slow disk drops frames from the recording, never from the scan. The Save card's checkbox is the same setting.",
        |app, ui| {
            let blocked = app.setting_blocked(SettingKey::RecordRaw);
            let mut on = app.prefs.record_raw;
            let inner = ui.add_enabled_ui(blocked.is_none(), |ui| {
                let r = kit::checkbox(ui, "Record raw streams of real scanners", &mut on);
                match blocked {
                    Some(why) => crate::ui_panels::grey_because(r, why),
                    None => r,
                }
            });
            if inner.inner.changed() && blocked.is_none() {
                app.set_record_raw(on);
            }
            ui.add_space(t.space_4);
        },
    );
}

fn scanning_section(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    setting_block(
        app,
        ui,
        SettingKey::ScannerIp,
        "The scanner address the Connect card offers first, kept for the next start. The card and this field are the same setting.",
        |app, ui| {
            let mut ip = app.prefs.scanner_ip.clone();
            if ui.add(egui::TextEdit::singleline(&mut ip).hint_text("192.168.1.20").desired_width(f32::INFINITY)).changed() {
                app.set_scanner_ip(&ip);
            }
            if !app.prefs.scanner_ip.is_empty() && !app.ip_valid() {
                kit::status_line(ui, "Enter an IPv4 address, for example 192.168.1.20", Tokens::get().warning);
            }
        },
    );
    setting_block(
        app,
        ui,
        SettingKey::MarkerCandidates,
        "Camera View, IR picture: also draw the grey circles for dots the marker detector saw but tracking does not use. A diagnostics switch, off by default. Display options has the same switch.",
        |app, ui| {
            let mut on = app.prefs.show_marker_candidates;
            if kit::checkbox(ui, "Show marker candidates", &mut on).changed() {
                app.set_show_marker_candidates(on);
            }
        },
    );
    folder_block(
        app,
        ui,
        FolderSetting::MarkerMapFolder,
        "Where captured and imported marker maps are kept. A changed folder shows its maps at once; no map is moved or deleted.",
        PickPurpose::SettingsMarkerMapFolder,
    );
}

fn export_section(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    folder_block(
        app,
        ui,
        FolderSetting::ExportFolder,
        "Where a relative export file name goes. While none is set: the saved project's folder, else Documents/ScanCraft. One export does not change it.",
        PickPurpose::SettingsExportFolder,
    );
    setting_block(
        app,
        ui,
        SettingKey::ExportFormat,
        "The format marked in the Export stage to begin with. Exporting in another format does not change it.",
        |app, ui| {
            let options: [&str; 5] = [
                "Automatic (a mesh format once a mesh exists)",
                ExportFormat::PlyCloud.label(),
                ExportFormat::PlyMesh.label(),
                ExportFormat::ObjMesh.label(),
                ExportFormat::StlMesh.label(),
            ];
            let mut index = app.export_format_default().map(|f| 1 + ExportFormat::ALL.iter().position(|x| *x == f).unwrap_or(0)).unwrap_or(0);
            if kit::dropdown(ui, "settings_export_format", &mut index, &options, &[true, true, true, true, true]) {
                app.set_export_format_default(if index == 0 { None } else { Some(ExportFormat::ALL[index - 1]) });
            }
        },
    );
}

fn ai_models_section(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let status = app.ai_status.clone();
    kit::row(ui, "Status", |ui| {
        let msg = if status.ready {
            format!("Installed ({:.0} MB)", status.total_mb())
        } else {
            "Not installed".to_string()
        };
        kit::status_line(ui, &msg, if status.ready { t.agent_ok } else { t.warning });
    });
    kit::row(ui, "Live model", |ui| kit::value_text(ui, &status.live_variant_summary, !status.live_models_ready).on_hover_text(&status.live_variant_summary));
    kit::row(ui, "Folder", |ui| kit::value_text(ui, &status.models_dir.display().to_string(), true).on_hover_text(status.models_dir.display().to_string()));
    ui.add_space(t.space_8);
    ui.horizontal(|ui| {
        let label = if status.ready { "Manage AI Models…" } else { "Install AI Models…" };
        if kit::button(ui, label, Button::Primary, true).clicked() {
            app.refresh_ai_status();
            app.ai_pack_modal = true;
        }
        // Files that are there but not usable can be removed too, as in the dialog.
        let files = status.models_dir.exists() || status.runtime_dir.exists();
        let mut remove = kit::button(ui, "Remove AI Models…", Button::Normal, files);
        if !files {
            remove = crate::ui_panels::grey_because(remove, "There are no AI model files to remove");
        }
        if remove.clicked() {
            app.refresh_ai_status();
            app.ai_pack_modal = true;
        }
    });
    ui.add_space(t.space_4);
    kit::note(
        ui,
        "AI Object finds the object you draw a box round, in Clean and while scanning. Both buttons open AI Models, where you download the files, install them from a folder or remove them.",
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::{ScanCraftApp, StartConnection};
    use std::sync::Arc;

    fn app() -> ScanCraftApp {
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let mut app = ScanCraftApp::new(Arc::new(tokio::runtime::Runtime::new().unwrap()), StartConnection::None, None);
        let dir = std::env::temp_dir().join(format!("scancraft-settings-ui-{}-{n}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        app.prefs_path = Some(dir.join("settings.json"));
        app.prefs_baseline = app.prefs.clone();
        app
    }

    fn ctx() -> egui::Context {
        let ctx = egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        ctx.all_styles_mut(|s| s.animation_time = 0.0);
        ctx
    }

    /// One frame of the window alone in a `w` x `h` window, with `events` as input.
    fn frame(app: &mut ScanCraftApp, ctx: &egui::Context, w: f32, h: f32, events: Vec<egui::Event>) -> egui::FullOutput {
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(w, h))), events, ..Default::default() };
        crate::test_frame::run_ui(ctx, input, |ui| settings_window(app, ui.ctx()))
    }

    /// A few frames so the modal's areas settle; the last frame's output.
    fn drawn(app: &mut ScanCraftApp, ctx: &egui::Context, w: f32, h: f32) -> egui::FullOutput {
        let mut out = frame(app, ctx, w, h, Vec::new());
        for _ in 0..3 {
            out = frame(app, ctx, w, h, Vec::new());
        }
        out
    }

    /// The text and galley rect of every text in a shape tree.
    fn texts(shape: &egui::Shape, out: &mut Vec<(String, egui::Rect)>) {
        match shape {
            egui::Shape::Text(t) => out.push((t.galley.job.text.clone(), t.galley.rect.translate(t.pos.to_vec2()))),
            egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
            _ => {}
        }
    }

    fn shape_has_text(shape: &egui::Shape) -> bool {
        match shape {
            egui::Shape::Text(_) => true,
            egui::Shape::Vec(v) => v.iter().any(shape_has_text),
            _ => false,
        }
    }

    /// The window lays out at 1280x720 and 1920x1080 in every section: inside the screen,
    /// sections left and settings right without overlap, the footer inside the window below the
    /// settings column, no text clipped to outside the window, and the small window scrolls
    /// instead of cutting the settings column.
    #[test]
    fn the_window_lays_out_at_both_window_sizes_without_overlap_or_cutting() {
        let mut heights = Vec::new();
        for (w, h) in [(1280.0, 720.0), (1920.0, 1080.0)] {
            for section in SettingsSection::ALL {
                let mut app = app();
                let ctx = ctx();
                app.open_settings(section);
                let out = drawn(&mut app, &ctx, w, h);
                let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(w, h));
                let l = app.settings_window.layout.unwrap_or_else(|| panic!("{w}x{h} {section:?}: measured"));
                let why = format!("{w}x{h} {section:?}");
                assert!(screen.contains_rect(l.window), "{why}: the window {:?} stays in {screen:?}", l.window);
                assert!(l.window.contains_rect(l.nav) && l.window.contains_rect(l.content), "{why}: nav {:?} and content {:?} inside the window {:?}", l.nav, l.content, l.window);
                assert!(!l.nav.intersects(l.content), "{why}: the section list {:?} and the settings {:?} do not overlap", l.nav, l.content);
                assert!(l.nav.right() <= l.content.left() + 0.5, "{why}: sections left ({:?}), settings right ({:?})", l.nav, l.content);
                assert!(l.window.contains_rect(l.footer), "{why}: the footer {:?} is inside the window {:?}", l.footer, l.window);
                assert!(l.footer.top() >= l.content.bottom() - 1.0, "{why}: the footer {:?} is below the settings column {:?}", l.footer, l.content);
                assert!(l.content.width() >= 200.0 && l.nav.width() >= 100.0, "{why}: both columns keep their width: {:?} {:?}", l.nav, l.content);
                // No text is clipped to a region reaching outside the window (cut off). A shape
                // fully clipped away (scrolled out of view) has an empty clip rect and draws
                // nothing; everything actually drawn stays inside the window.
                for clipped in &out.shapes {
                    let c = clipped.clip_rect;
                    if shape_has_text(&clipped.shape) && c.min.x < c.max.x && c.min.y < c.max.y {
                        let mut sample = Vec::new();
                        texts(&clipped.shape, &mut sample);
                        let first: String = sample.first().map(|(t, _)| t.chars().take(50).collect()).unwrap_or_default();
                        assert!(
                            l.window.expand(1.0).contains_rect(c),
                            "{why}: text {first:?} clip {:?} reaches outside the window {:?}",
                            c,
                            l.window
                        );
                    }
                }
                // The Close button and every section label are drawn inside their places.
                let mut found = Vec::new();
                for clipped in &out.shapes {
                    texts(&clipped.shape, &mut found);
                }
                let close = found
                    .iter()
                    .find(|(txt, r)| txt == "Close" && l.footer.contains_rect(*r))
                    .unwrap_or_else(|| panic!("{why}: no Close text in the footer {:?}: {:?}", l.footer, found));
                assert!(l.window.contains_rect(close.1), "{why}: the Close text is inside the window");
                for s in SettingsSection::ALL {
                    assert!(
                        found.iter().any(|(txt, r)| txt == s.label() && l.nav.contains_rect(*r)),
                        "{why}: the section list shows the {:?} label in {:?}",
                        s.label(),
                        l.nav
                    );
                }
                heights.push((w, h, section, l.window.height(), l.content.height(), l.scroll_content.height()));
            }
        }
        // The small window scrolls the tall Projects section instead of cutting it; the large
        // window is taller and shows more.
        let small = heights.iter().find(|(w, h, s, ..)| *w == 1280.0 && *h == 720.0 && *s == SettingsSection::Projects).unwrap();
        assert!(small.5 > small.4 + 1.0, "1280x720 Projects: the column scrolls (content {:?} vs view {:?})", small.5, small.4);
        let large = heights.iter().find(|(w, h, s, ..)| *w == 1920.0 && *h == 1080.0 && *s == SettingsSection::Projects).unwrap();
        assert!(large.3 > small.3, "1920x1080: the window is taller ({} vs {})", large.3, small.3);
        assert!(large.5 > large.4 + 1.0 || large.3 > small.3, "1920x1080: more of the column is visible");
    }

    /// Esc closes the window (the modal's own key), also while a field has the keyboard.
    #[test]
    fn esc_closes_the_window() {
        let mut app = app();
        let ctx = ctx();
        app.open_settings(SettingsSection::Scanning);
        drawn(&mut app, &ctx, 1280.0, 720.0);
        assert!(app.settings_window.open);
        let esc = egui::Event::Key { key: egui::Key::Escape, physical_key: None, pressed: true, repeat: false, modifiers: Default::default() };
        for _ in 0..3 {
            frame(&mut app, &ctx, 1280.0, 720.0, vec![esc.clone()]);
        }
        assert!(!app.settings_window.open, "Esc closed the window");
    }

    /// Review finding 7 (2026-12-27): the old test never pressed Enter — it called the commit
    /// by hand. Now the field is given the keyboard and real key events drive it: typing stores
    /// nothing, Enter commits (a folder that does not exist offers to create it, and the create
    /// answer applies it), and Esc closes the window committing nothing.
    #[test]
    fn a_folder_field_commits_on_enter_and_esc_commits_nothing() {
        let mut app = app();
        let ctx = ctx();
        let dir = std::env::temp_dir().join(format!("scancraft-settings-ui-keys-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let missing = dir.join("New");
        app.open_settings(SettingsSection::Projects);
        drawn(&mut app, &ctx, 1280.0, 720.0);
        let field = egui::Id::new(("settings_folder_field", FolderSetting::ProjectFolder.index()));
        let key = |key: egui::Key, modifiers: egui::Modifiers| egui::Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers };
        // Give the field the keyboard, select all, type a folder that does not exist yet.
        ctx.memory_mut(|m| m.request_focus(field));
        frame(&mut app, &ctx, 1280.0, 720.0, Vec::new());
        frame(&mut app, &ctx, 1280.0, 720.0, vec![key(egui::Key::A, egui::Modifiers::COMMAND), egui::Event::Text(missing.display().to_string())]);
        assert_eq!(app.settings_window.folder_text[FolderSetting::ProjectFolder.index()], missing.display().to_string(), "the typed text is in the field");
        assert!(app.prefs.default_project_folder.is_none(), "typing alone stores nothing");
        // Enter commits it: a folder that does not exist offers to create it.
        frame(&mut app, &ctx, 1280.0, 720.0, vec![key(egui::Key::Enter, egui::Modifiers::NONE)]);
        frame(&mut app, &ctx, 1280.0, 720.0, Vec::new());
        assert_eq!(app.settings_window.pending_create.as_ref().map(|(k, _)| *k), Some(FolderSetting::ProjectFolder), "Enter committed the typed folder: {}", app.status);
        assert!(!missing.exists(), "nothing is created before the answer");
        // The create answer applies it (the window's own confirm modal answers).
        drawn(&mut app, &ctx, 1280.0, 720.0);
        app.confirm_create_folder();
        assert!(missing.is_dir());
        assert_eq!(app.prefs.default_project_folder.as_deref(), Some(missing.as_path()));
        let on_disk = crate::storage::Prefs::load(app.prefs_path.as_ref().unwrap());
        assert_eq!(on_disk.default_project_folder.as_deref(), Some(missing.as_path()), "stored at once");
        // Esc closes the window and commits nothing: a typed text is discarded, not kept.
        // (One settle frame first: egui judges what covers a widget by the previous frame's
        // widgets, so the just-answered create modal would still cover the field for a frame.)
        let other = dir.join("Other");
        frame(&mut app, &ctx, 1280.0, 720.0, Vec::new());
        ctx.memory_mut(|m| m.request_focus(field));
        frame(&mut app, &ctx, 1280.0, 720.0, Vec::new());
        frame(&mut app, &ctx, 1280.0, 720.0, vec![key(egui::Key::A, egui::Modifiers::COMMAND), egui::Event::Text(other.display().to_string())]);
        assert_eq!(app.settings_window.folder_text[FolderSetting::ProjectFolder.index()], other.display().to_string(), "the second text is typed");
        let esc = key(egui::Key::Escape, egui::Modifiers::NONE);
        for _ in 0..3 {
            frame(&mut app, &ctx, 1280.0, 720.0, vec![esc.clone()]);
        }
        assert!(!app.settings_window.open, "Esc closed the window");
        assert_eq!(app.prefs.default_project_folder.as_deref(), Some(missing.as_path()), "Esc stored nothing new: {}", app.status);
        assert!(app.settings_window.pending_create.is_none(), "Esc offered no create");
        assert_eq!(
            app.settings_window.folder_text[FolderSetting::ProjectFolder.index()],
            missing.display().to_string(),
            "the typed text is discarded, the field shows the setting"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Leaving a typed folder with a click on Reset, on another section or on Close.
    #[test]
    fn a_typed_folder_is_reset_applied_or_asked_about_never_left_behind() {
        let mut app = app();
        let ctx = ctx();
        let dir = std::env::temp_dir().join(format!("scancraft-settings-ui-leave-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let (old, typed, missing) = (dir.join("Old"), dir.join("Typed"), dir.join("Missing"));
        std::fs::create_dir_all(&old).unwrap();
        std::fs::create_dir_all(&typed).unwrap();
        let i = FolderSetting::ProjectFolder.index();
        let field = egui::Id::new(("settings_folder_field", i));
        let click = |app: &mut ScanCraftApp, label: &str| {
            let out = drawn(app, &ctx, 1280.0, 720.0);
            let mut found = Vec::new();
            out.shapes.iter().for_each(|s| texts(&s.shape, &mut found));
            let at = found.iter().find(|(t, _)| t == label).unwrap_or_else(|| panic!("no {label:?} in {found:?}")).1.center();
            let button = |pressed| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: egui::Modifiers::NONE };
            frame(app, &ctx, 1280.0, 720.0, vec![egui::Event::PointerMoved(at)]);
            frame(app, &ctx, 1280.0, 720.0, vec![button(true)]);
            frame(app, &ctx, 1280.0, 720.0, vec![button(false)]);
            frame(app, &ctx, 1280.0, 720.0, Vec::new());
        };
        let type_folder = |app: &mut ScanCraftApp, path: &std::path::Path| {
            drawn(app, &ctx, 1280.0, 720.0);
            ctx.memory_mut(|m| m.request_focus(field));
            frame(app, &ctx, 1280.0, 720.0, Vec::new());
            let all = egui::Event::Key { key: egui::Key::A, physical_key: None, pressed: true, repeat: false, modifiers: egui::Modifiers::COMMAND };
            frame(app, &ctx, 1280.0, 720.0, vec![all, egui::Event::Text(path.display().to_string())]);
            assert_eq!(app.settings_window.folder_text[i], path.display().to_string(), "typed");
        };
        app.open_settings(SettingsSection::Projects);
        app.apply_folder_path(FolderSetting::ProjectFolder, &old.display().to_string());
        assert_eq!(app.open_dialog_folder(), old.display().to_string(), "the Open dialog follows a change at once");
        // Reset: the default, not the typed folder.
        type_folder(&mut app, &typed);
        click(&mut app, "Reset");
        assert_eq!(app.prefs.default_project_folder, None, "{}", app.status);
        assert_eq!(app.settings_window.folder_text[i], app.folder_text_value(FolderSetting::ProjectFolder));
        assert_eq!(app.open_dialog_folder(), app.prefs.default_save_folder().display().to_string(), "and a Reset");
        // Another section: the typed folder is the setting.
        type_folder(&mut app, &typed);
        click(&mut app, SettingsSection::Export.label());
        assert_eq!(app.settings_window.section, SettingsSection::Export);
        assert_eq!(app.prefs.default_project_folder.as_deref(), Some(typed.as_path()), "{}", app.status);
        // Close with a folder that does not exist: the question comes before the window goes.
        click(&mut app, SettingsSection::Projects.label());
        type_folder(&mut app, &missing);
        click(&mut app, "Close");
        assert!(app.settings_window.open && app.settings_window.pending_create.is_some(), "asked first: {}", app.status);
        app.cancel_create_folder();
        click(&mut app, "Close");
        assert!(!app.settings_window.open);
        assert_eq!(app.prefs.default_project_folder.as_deref(), Some(typed.as_path()));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The AI Models section drawn, with every text and where it is.
    fn ai_section_texts(app: &mut ScanCraftApp, ctx: &egui::Context) -> Vec<(String, egui::Rect)> {
        let out = drawn(app, ctx, 1280.0, 720.0);
        let mut found = Vec::new();
        out.shapes.iter().for_each(|c| texts(&c.shape, &mut found));
        found
    }

    /// screen-4: the note promised that the folder can be chosen in AI Models, which it cannot.
    #[test]
    fn the_ai_models_note_says_what_the_dialog_offers() {
        let mut app = app();
        app.open_settings(SettingsSection::AiModels);
        let ctx = ctx();
        let all: String = ai_section_texts(&mut app, &ctx).into_iter().map(|(t, _)| t).collect::<Vec<_>>().join(" | ");
        assert!(!all.contains("choose their folder"), "{all}");
        assert!(all.contains("where you download the files, install them from a folder or remove them."), "{all}");
    }

    /// screen-5: Remove AI Models was grey for files that are there but not usable (a download cut
    /// short), although the dialog it opens offers to remove them.
    #[test]
    fn remove_ai_models_is_enabled_while_there_are_files_to_remove() {
        let mut app = app();
        let dir = app.prefs_path.as_ref().unwrap().parent().unwrap().to_path_buf();
        for (there, opens) in [(false, false), (true, true)] {
            app.ai_pack_modal = false;
            app.open_settings(SettingsSection::AiModels);
            let ctx = ctx();
            app.ai_status.ready = false;
            app.ai_status.models_dir = if there { dir.clone() } else { dir.join("no-models") };
            app.ai_status.runtime_dir = dir.join("no-runtime");
            let at = ai_section_texts(&mut app, &ctx)
                .into_iter()
                .find(|(t, _)| t == "Remove AI Models…")
                .expect("the button")
                .1
                .center();
            let button = |pressed| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: egui::Modifiers::NONE };
            frame(&mut app, &ctx, 1280.0, 720.0, vec![egui::Event::PointerMoved(at), button(true)]);
            frame(&mut app, &ctx, 1280.0, 720.0, vec![button(false)]);
            assert_eq!(app.ai_pack_modal, opens, "files there: {there}");
        }
    }
}
