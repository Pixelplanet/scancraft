//! The window chrome: application bar, the workspace and ribbon cards, and the status bar.

use eframe::egui::{self, Rect, pos2, vec2};
use scancraft_ui::kit::{self, RibbonButton, RibbonGroup};
use scancraft_ui::{Tokens, fonts};

use crate::app::{Capture, ClosePrompt, ScanCraftApp, Tone};
use crate::file_picker::PickPurpose;
use crate::model::{ExportFormat, Node, Stage, Tool, thousands};
use crate::project::AlignState;

/// The application bar along the top of the window (`toolbar::app_bar`).
pub fn app_bar(app: &mut ScanCraftApp, root: &mut egui::Ui) {
    let t = Tokens::get();
    egui::Panel::top("app_bar").exact_size(kit::APP_BAR_HEIGHT).show_separator_line(false).frame(egui::Frame::NONE.fill(t.app_bar)).show(root, |ui| {
        let r = ui.max_rect();
        kit::brand_mark(ui.painter(), pos2(r.left() + 20.0, r.center().y), 18.0);
        ui.painter().text(pos2(r.left() + 36.0, r.center().y), egui::Align2::LEFT_CENTER, "ScanCraft", fonts::semibold(t.font_heading), t.app_bar_text);
        let mut x = r.left() + 128.0;
        kit::app_bar_separator(ui.painter(), r, x - 18.0);
        let stroke_to_undo = app.stroke_to_undo();
        let undo_tip = if stroke_to_undo {
            "Undo last stroke (Ctrl+Z)".to_string()
        } else {
            match app.history.undo_label() {
                Some(l) => format!("Undo {l} (Ctrl+Z)"),
                None => "Undo (Ctrl+Z)".to_string(),
            }
        };
        let redo_tip = match app.history.redo_label() {
            Some(l) => format!("Redo {l} (Ctrl+Y)"),
            None => "Redo (Ctrl+Y)".to_string(),
        };
        let undo = Rect::from_center_size(pos2(x, r.center().y), vec2(32.0, 32.0));
        // With Select Points open the button takes back a stroke, like Ctrl+Z does (the toast's
        // Undo and the History card name a project step and undo that step).
        if kit::app_bar_button(ui, undo, "undo", &undo_tip, stroke_to_undo || app.undo_ready()).clicked() {
            app.undo_or_stroke();
        }
        x += 32.0;
        let redo = Rect::from_center_size(pos2(x, r.center().y), vec2(32.0, 32.0));
        if kit::app_bar_button(ui, redo, "redo", &redo_tip, app.history.can_redo() && app.can_edit()).clicked() {
            app.redo();
        }
        x += 32.0;
        let history = Rect::from_center_size(pos2(x, r.center().y), vec2(32.0, 32.0));
        let steps = app.history.timeline().len();
        let history_tip = if steps == 0 { "History (nothing to undo yet)".to_string() } else { format!("History: {steps} step{} · jump to any of them", if steps == 1 { "" } else { "s" }) };
        let resp = kit::app_bar_button(ui, history, "rollback", &history_tip, true);
        app.history_button_hovered = resp.hovered();
        if resp.clicked() {
            app.show_history = !app.show_history;
        }
        let history_anchor = pos2(history.left(), r.bottom() + 4.0);
        x += 26.0;
        kit::app_bar_separator(ui.painter(), r, x);
        // Project files.
        x += 22.0;
        let new = Rect::from_center_size(pos2(x, r.center().y), vec2(32.0, 32.0));
        if kit::app_bar_button(ui, new, "new", app.tabs_blocked().unwrap_or("New Project (in a new tab)"), app.tabs_blocked().is_none()).clicked() {
            app.new_tab();
        }
        x += 32.0;
        let open = Rect::from_center_size(pos2(x, r.center().y), vec2(32.0, 32.0));
        let open_resp = kit::app_bar_button(ui, open, "open", app.tabs_blocked().unwrap_or("Open Project… (.scancraft project or .scancraftz bundle; right-click: Open Project Folder…)"), app.tabs_blocked().is_none());
        if open_resp.clicked() {
            app.pick(&ui.ctx().clone(), PickPurpose::OpenProject);
        }
        // The Windows dialog picks files or folders, not both: the folder is a second entry.
        open_resp.context_menu(|ui| {
            if kit::menu_item(ui, "Open Project…", kit::Button::Normal, true, "") {
                app.pick(&ui.ctx().clone(), PickPurpose::OpenProject);
            }
            if kit::menu_item(ui, "Open Project Folder…", kit::Button::Normal, true, "") {
                app.pick(&ui.ctx().clone(), PickPurpose::OpenProjectFolder);
            }
        });
        x += 32.0;
        let save = Rect::from_center_size(pos2(x, r.center().y), vec2(32.0, 32.0));
        let save_tip = match &app.project.path {
            Some(p) => format!("Save Project ({})", p.display()),
            // No path is shown and the disk is not asked while the bar draws (project-app-1): the
            // place a named, never-saved project goes is the default folder set in Settings.
            None if app.project.named => format!("Save {} as a new project in the default project folder", app.project.name),
            None => "Save Project… (asks for a name and a folder)".to_string(),
        };
        let save_why = app.tool_blocked(Tool::SaveProject);
        let save_resp = kit::app_bar_button(ui, save, "save", save_why.unwrap_or(&save_tip), save_why.is_none());
        if save_resp.clicked() {
            app.save_button();
        }
        // A narrow arrow beside the button (a right-click on the button opens the same menu):
        // Save As… opens the card for another name or place.
        let arrow = Rect::from_center_size(pos2(save.right() + 7.0, r.center().y), vec2(12.0, 32.0));
        let arrow_resp = ui.interact(arrow, ui.id().with("save_menu_arrow"), egui::Sense::click());
        if arrow_resp.hovered() {
            ui.painter().rect_filled(arrow, t.radius_sm, t.app_bar_hover_button);
        }
        kit::dropdown_indicator(ui.painter(), Rect::from_center_size(arrow.center(), vec2(16.0, 16.0)), t.app_bar_text);
        let arrow_resp = arrow_resp.on_hover_text("Save As… (another name or place, bundle contents, notes, raw recording)");
        let mut open_save_as = false;
        // The arrow and a right-click on Save open the same menu: below the top bar, its left
        // edge at the Save button (as the History panel does); no room to the right, moved left
        // (BOTTOM_END) to stay inside the window.
        let menu_anchor = Rect::from_min_max(pos2(save.left(), save.top()), pos2(save.right(), r.bottom()));
        egui::Popup::menu(&arrow_resp)
            .close_behavior(egui::PopupCloseBehavior::CloseOnClick)
            .anchor(menu_anchor)
            .align_alternatives(&[egui::RectAlign::BOTTOM_END])
            .show(|ui| {
                ui.set_min_width(230.0);
                if kit::menu_item(ui, "Save As…", kit::Button::Normal, save_why.is_none(), save_why.as_deref().unwrap_or("")) {
                    open_save_as = true;
                }
                kit::note(ui, "Another name or place, bundle contents, notes, raw recording");
            });
        egui::Popup::context_menu(&save_resp)
            .anchor(menu_anchor)
            .align_alternatives(&[egui::RectAlign::BOTTOM_END])
            .show(|ui| {
                if kit::menu_item(ui, "Save As…", kit::Button::Normal, save_why.is_none(), save_why.as_deref().unwrap_or("")) {
                    open_save_as = true;
                }
                kit::note(ui, "Another name or place, bundle contents, notes, raw recording");
            });
        if open_save_as {
            app.open_tool(Tool::SaveProject);
        }
        x += 39.0;
        kit::app_bar_separator(ui.painter(), r, x);
        // Passes from outside the project.
        x += 22.0;
        let import = Rect::from_center_size(pos2(x, r.center().y), vec2(32.0, 32.0));
        if kit::app_bar_button(ui, import, "import", app.import_blocked().unwrap_or("Import Scan… (PLY, OBJ, STL as a new pass)"), app.import_blocked().is_none()).clicked() {
            app.pick(&ui.ctx().clone(), PickPurpose::ImportScans);
        }
        x += 32.0;
        let add = Rect::from_center_size(pos2(x, r.center().y), vec2(32.0, 32.0));
        let add_resp = kit::app_bar_button(ui, add, "folder", app.import_blocked().unwrap_or("Add Project… (append the passes of another project or bundle; right-click: Add Project Folder…)"), app.import_blocked().is_none());
        if add_resp.clicked() {
            app.pick(&ui.ctx().clone(), PickPurpose::AddProjects);
        }
        add_resp.context_menu(|ui| {
            if kit::menu_item(ui, "Add Project…", kit::Button::Normal, true, "") {
                app.pick(&ui.ctx().clone(), PickPurpose::AddProjects);
            }
            if kit::menu_item(ui, "Add Project Folder…", kit::Button::Normal, true, "") {
                app.pick(&ui.ctx().clone(), PickPurpose::AddProjectFolders);
            }
        });
        x += 26.0;
        kit::app_bar_separator(ui.painter(), r, x);
        // Connection pill at the right, with a widget id of its own: two pills once shared one,
        // and a click on the scanner pill opened the removed AI pill's dialog. The project tabs
        // fill the room left of it.
        let (dot, text) = match &app.connection {
            Some(c) => (t.agent_ok, format!("{} connected", c.short_name())),
            None if app.connecting => (t.agent_busy, "Connecting…".to_string()),
            None => (t.text_dim, "No scanner".to_string()),
        };
        let pill = ui.push_id("connection_pill", |ui| kit::app_bar_pill(ui, r.right() - 10.0, r, dot, &text)).inner;
        let pill = match &app.connection {
            Some(c) => pill.on_hover_text(format!("{} · {}\nSerial {}\nFirmware {}", c.info.model, c.info.active_transport.description(), c.info.serial_number, c.info.firmware_version)),
            None => pill.on_hover_text("Open the Connect tab to find a scanner"),
        };
        // Settings: a gear at the right end, left of the connection pill; a click opens the
        // window, the menu on it offers "Settings…" (Ctrl+comma does the same).
        let gear = Rect::from_center_size(pos2(pill.rect.left() - 26.0, r.center().y), vec2(32.0, 32.0));
        let gear_resp = kit::app_bar_button(ui, gear, "settings", "Settings (Ctrl+,)", true);
        if gear_resp.clicked() {
            app.open_settings(crate::app_settings::SettingsSection::Projects);
        }
        gear_resp.context_menu(|ui| {
            if kit::menu_item(ui, "Settings…", kit::Button::Normal, true, "") {
                app.open_settings(crate::app_settings::SettingsSection::Projects);
            }
        });
        project_tabs(app, ui, r, x + 10.0, gear.left() - 8.0);
        crate::ui_history::timeline(app, ui.ctx(), history_anchor);
        if pill.clicked() {
            app.stage = Stage::Connect;
            app.close_tool();
        }
    });
}

const TAB_MIN_W: f32 = 96.0;
const TAB_CAP_W: f32 = 220.0;

/// Natural width a tab needs to fit a name `text_w` wide without ellipsis: insets, unsaved dot,
/// close button, and the small box in front of a bundle's name (at least `TAB_MIN_W`).
fn tab_natural_width(text_w: f32, bundle: bool) -> f32 {
    (text_w + 12.0 + 12.0 + 18.0 + 6.0 + if bundle { 13.0 } else { 0.0 }).max(TAB_MIN_W)
}

/// Baseline capped width for crowded tab strips (`TAB_MIN_W`–`TAB_CAP_W`).
#[cfg(test)]
fn tab_width(text_w: f32, bundle: bool) -> f32 {
    tab_natural_width(text_w, bundle).min(TAB_CAP_W)
}

/// Allocates tab widths across `room`: each tab starts up to `TAB_CAP_W`; when the strip has free
/// room, remaining space is distributed evenly among tabs whose natural width exceeds `TAB_CAP_W`
/// so long names are shown in full instead of ellipsising unnecessarily. When crowded, tabs keep
/// the `TAB_CAP_W` ceiling so multiple tabs stay visible beside the overflow menu.
///
/// Returns the widths and whether all tabs fit (decided on the capped widths, before widening, so
/// f32 rounding of the widened sum can never flip it): when they do not, the widths are the capped
/// ones and the caller shows a run of tabs beside the overflow button. When they fit, the widths
/// add up to at most `room` (the last tab takes any rounding excess).
fn tab_widths(desired: &[f32], room: f32, gap: f32) -> (Vec<f32>, bool) {
    let mut widths: Vec<f32> = desired.iter().map(|&w| w.min(TAB_CAP_W)).collect();
    if desired.is_empty() {
        return (widths, true);
    }
    let gaps = gap * desired.len().saturating_sub(1) as f32;
    let used = widths.iter().sum::<f32>() + gaps;
    if used >= room {
        return (widths, used <= room);
    }
    let mut remaining = room - used;
    while remaining > 0.5 {
        let needy: Vec<usize> = desired
            .iter()
            .zip(&widths)
            .enumerate()
            .filter_map(|(i, (&d, &w))| (d - w > 0.5).then_some(i))
            .collect();
        if needy.is_empty() {
            break;
        }
        let share = remaining / needy.len() as f32;
        let mut spent = 0.0f32;
        for i in needy {
            let give = (desired[i] - widths[i]).min(share);
            widths[i] += give;
            spent += give;
        }
        if spent <= 1e-3 {
            break;
        }
        remaining = (remaining - spent).max(0.0);
    }
    // Rounding must not push the sum past the room.
    let excess = widths.iter().sum::<f32>() + gaps - room;
    if excess > 0.0 {
        if let Some(last) = widths.last_mut() {
            *last = (*last - excess).max(0.0);
        }
    }
    (widths, true)
}

/// The tab strip between `left` and `right`: click a tab to switch to it, × to close it (asks
/// first if it has unsaved changes). Tabs expand beyond `TAB_CAP_W` when the strip has free room;
/// when they do not all fit, each tab stays within `TAB_CAP_W`, the run of whole tabs around the
/// active one shows, and a chevron at the right end opens the full list.
fn project_tabs(app: &mut ScanCraftApp, ui: &mut egui::Ui, bar: Rect, left: f32, right: f32) {
    let t = Tokens::get();
    let labels = app.tab_labels();
    let blocked = app.tabs_blocked();
    let (gap, close_w, dot_w, pad) = (4.0, 18.0, 12.0, 12.0);
    let overflow_w = 28.0;
    let font = fonts::semibold(t.font_label);
    let room = (right - left).max(0.0);
    let active = labels.iter().position(|l| l.active).unwrap_or(0);
    // The active tab's name being edited (double-click, Rename…): its text becomes a field.
    let editing = app.tab_rename.is_some().then_some(active);
    let desired: Vec<f32> = labels
        .iter()
        .enumerate()
        .map(|(i, l)| {
            let w = tab_natural_width(ui.painter().layout_no_wrap(l.name.clone(), font.clone(), t.app_bar_text).size().x, l.work_dir.is_some());
            // The tab being edited is wide enough to type in.
            if Some(i) == editing { (w + 120.0).max(240.0) } else { w }
        })
        .collect();
    let (mut widths, fits) = tab_widths(&desired, room, gap);
    if !fits {
        // Crowded: the cap holds (widening only happens when everything fits).
        widths.iter_mut().for_each(|w| *w = w.min(TAB_CAP_W));
    }
    // When they do not all fit the last `overflow_w` points hold the list button; the tabs must
    // stay inside [left, tabs_right].
    let tabs_right = if fits { right } else { right - overflow_w - gap };
    let (mut first, mut last) = (0usize, labels.len());
    if !fits {
        // The window of consecutive tabs containing the active one, as many whole tabs as fit.
        let avail = (tabs_right - left).max(0.0);
        let mut used = 0.0f32;
        first = active;
        last = active + 1;
        used += widths[active];
        loop {
            if last < labels.len() && used + gap + widths[last] <= avail {
                used += gap + widths[last];
                last += 1;
            } else if first > 0 && used + gap + widths[first - 1] <= avail {
                used += gap + widths[first - 1];
                first -= 1;
            } else {
                break;
            }
        }
    }
    let mut x = left;
    let mut switch_to = None;
    let mut close = None;
    let mut add_from = None;
    let mut rename_from = None;
    let mut save_as_from = None;
    let mut rename_after_switch = false;
    let mut edit_tab_left = None;
    let active_name = labels.iter().find(|l| l.active).map(|l| l.name.clone()).unwrap_or_default();
    enum EditAction {
        None,
        Accept,
        Cancel,
    }
    for (i, l) in labels.iter().enumerate().take(last).skip(first) {
        let w = widths[i].min(tabs_right - x);
        if w < 40.0 {
            break;
        }
        let tab = Rect::from_min_size(pos2(x, bar.center().y - 13.0), vec2(w, 26.0));
        x += w + gap;
        let resp = ui.interact(tab, ui.id().with(("project_tab", i)), egui::Sense::click());
        let fill = if l.active {
            t.app_bar.lerp_to_gamma(egui::Color32::WHITE, 0.14)
        } else if resp.hovered() {
            t.app_bar_hover_button
        } else {
            t.app_bar.lerp_to_gamma(egui::Color32::WHITE, 0.04)
        };
        ui.painter().rect_filled(tab, t.radius_sm, fill);
        let ink = if l.active { t.app_bar_text } else { t.app_bar_text.gamma_multiply(0.7) };
        // A bundle tab: a small box before the name (one file holding the whole project).
        let mut text_left = tab.left() + pad;
        if l.work_dir.is_some() {
            let b = Rect::from_center_size(pos2(text_left + 4.0, tab.center().y), vec2(9.0, 9.0));
            let stroke = egui::Stroke::new(1.1, ink);
            ui.painter().rect_stroke(b, 1.5, stroke, egui::StrokeKind::Inside);
            ui.painter().line_segment([pos2(b.left(), b.top() + 3.0), pos2(b.right(), b.top() + 3.0)], stroke);
            text_left += 13.0;
        }
        let text_rect = Rect::from_min_max(pos2(text_left, tab.top()), pos2(tab.right() - dot_w - close_w - 4.0, tab.bottom()));
        if Some(i) == editing {
            // The tab's text becomes an edit field, all selected; Enter or a click elsewhere
            // takes the name, Esc leaves the old one.
            edit_tab_left = Some(tab.left());
            let mut action = EditAction::None;
            let id = ui.id().with(("project_tab_edit", i));
            {
                // A question standing over the window holds the keyboard: its modal layer blocks
                // this one and egui surrenders the field's focus while it does (`asks_first` also
                // covers the pass the question opens in, before its layer takes effect). The edit
                // then waits with its text instead of taking the name, and takes the keyboard back
                // once the question is closed and its layer lets this one interact again.
                let questioned = app.asks_first() || !ui.ctx().memory(|m| m.allows_interaction(ui.layer_id()));
                let edit = app.tab_rename.as_mut().expect("editing");
                let out = ui
                    .scope_builder(
                        egui::UiBuilder::new().max_rect(text_rect).layout(egui::Layout::from_main_dir_and_cross_align(
                            // A top-down layout packs from the top; a left-to-right one with a
                            // centred cross axis centres the field vertically, so its text stays
                            // on the line the tab's name stood on.
                            egui::Direction::LeftToRight,
                            egui::Align::Center,
                        )),
                        |ui| {
                            egui::TextEdit::singleline(&mut edit.name).id(id).font(font.clone()).desired_width(text_rect.width()).show(ui)
                        },
                    )
                    .inner;
                if edit.focus && !questioned {
                    out.response.request_focus();
                    let mut state = out.state;
                    let n = edit.name.chars().count();
                    state.cursor.set_char_range(Some(egui::text::CCursorRange::two(egui::text::CCursor::new(0), egui::text::CCursor::new(n))));
                    state.store(ui.ctx(), id);
                    edit.focus = false;
                }
                // egui takes the keyboard from the field on Esc as well as on Enter, before the key
                // is seen here: Esc has to be asked for first, whoever has the keyboard now.
                if ui.input(|i| i.key_pressed(egui::Key::Escape)) && !questioned {
                    action = EditAction::Cancel;
                } else if out.response.lost_focus() && !questioned {
                    action = EditAction::Accept;
                } else if !questioned && !out.response.has_focus() {
                    // The keyboard went to a question that has closed again: the field takes it
                    // back, so the user goes on typing where they stopped. Enter and a click
                    // elsewhere reach the branches above first.
                    ui.memory_mut(|m| m.request_focus(id));
                }
            }
            match action {
                EditAction::Accept => {
                    // A refused name gets the keyboard back, the cursor where it was: without it
                    // the open field would take no key while it holds back every shortcut.
                    if !app.accept_tab_rename() {
                        ui.memory_mut(|m| m.request_focus(id));
                    }
                }
                EditAction::Cancel => app.cancel_tab_rename(),
                EditAction::None => {}
            }
        } else {
            kit::paint_text(ui.painter(), text_rect, &l.name, font.clone(), ink);
        }
        if l.dirty {
            ui.painter().circle_filled(pos2(tab.right() - close_w - dot_w / 2.0 - 2.0, tab.center().y), 3.0, ink);
        }
        let close_rect = Rect::from_center_size(pos2(tab.right() - close_w / 2.0 - 3.0, tab.center().y), vec2(close_w - 2.0, close_w - 2.0));
        let close_resp = ui.interact(close_rect, ui.id().with(("project_tab_close", i)), egui::Sense::click());
        if close_resp.hovered() {
            ui.painter().rect_filled(close_rect, t.radius_sm, t.app_bar.lerp_to_gamma(egui::Color32::WHITE, 0.2));
        }
        let c = close_rect.center();
        let s = 3.5;
        let stroke = egui::Stroke::new(1.3, ink);
        ui.painter().line_segment([pos2(c.x - s, c.y - s), pos2(c.x + s, c.y + s)], stroke);
        ui.painter().line_segment([pos2(c.x - s, c.y + s), pos2(c.x + s, c.y - s)], stroke);
        let state = match (&l.path, &l.work_dir) {
            (Some(p), Some(work)) => format!("Bundle {}{}\nWorking folder {}", p.display(), if l.dirty { " · unsaved changes" } else { "" }, work.display()),
            (Some(p), None) => format!("{}{}", p.display(), if l.dirty { " · unsaved changes" } else { "" }),
            (None, _) if l.copy_of.is_some() => format!("Read-only copy of {} · {}{}", l.copy_of.as_deref().map(|p| p.display().to_string()).unwrap_or_default(), if l.named { "Save makes a new project" } else { "Save asks for a new place" }, if l.dirty { " · unsaved changes" } else { "" }),
            (None, _) if l.dirty => "Not saved yet · unsaved changes".to_string(),
            (None, _) => "Not saved yet".to_string(),
        };
        // An unsaved tab's tooltip ends with how to name it (or why that waits).
        let state = if l.path.is_none() {
            let hint = if l.active {
                match app.tab_rename_blocked() {
                    Some(why) => format!(" · {why}"),
                    None => " · Double-click to name it".to_string(),
                }
            } else {
                " · Double-click to name it".to_string()
            };
            format!("{state}{hint}")
        } else {
            state
        };
        let tip = match blocked {
            Some(why) if !l.active => format!("{}\n{state}\n{why}", l.name),
            _ => format!("{}\n{state}", l.name),
        };
        let resp = resp.on_hover_text(tip);
        resp.context_menu(|ui| {
            let rename_why = app.tab_rename_blocked_at(i);
            if kit::menu_item(ui, "Rename…", kit::Button::Normal, rename_why.is_none(), rename_why.as_deref().unwrap_or("")) {
                rename_from = Some(i);
            }
            let save_why = app.tab_save_blocked_at(i);
            if kit::menu_item(ui, "Save As…", kit::Button::Normal, save_why.is_none(), save_why.unwrap_or("")) {
                save_as_from = Some(i);
            }
            if !l.active {
                let why = app.import_blocked().unwrap_or("");
                if kit::menu_item(ui, &format!("Add Passes to {}", active_name), kit::Button::Normal, why.is_empty(), why) {
                    add_from = Some(i);
                }
            }
        });
        if close_resp.on_hover_text(if l.dirty { "Close (asks to save first)" } else { "Close" }).clicked() {
            close = Some(i);
        } else if resp.double_clicked() {
            // A double-click on another tab switches to it and then edits.
            if i == active {
                app.begin_tab_rename();
            } else {
                switch_to = Some(i);
                rename_after_switch = true;
            }
        } else if resp.clicked() {
            switch_to = Some(i);
        }
    }
    if !fits {
        // The "all tabs" chevron; its menu lists every tab so hidden ones stay reachable.
        let more = Rect::from_min_max(pos2(tabs_right + gap, bar.center().y - 13.0), pos2(right, bar.center().y + 13.0));
        let more_resp = ui.interact(more, ui.id().with("project_tabs_more"), egui::Sense::click());
        if more_resp.hovered() {
            ui.painter().rect_filled(more, t.radius_sm, t.app_bar_hover_button);
        }
        kit::dropdown_indicator(ui.painter(), Rect::from_center_size(more.center(), vec2(16.0, 16.0)), t.app_bar_text);
        let mut from_menu = None;
        egui::Popup::menu(&more_resp.on_hover_text("All open tabs")).close_behavior(egui::PopupCloseBehavior::CloseOnClick).show(|ui| {
            ui.set_min_width(200.0);
            for (i, l) in labels.iter().enumerate() {
                let text = format!("{}{}", if l.dirty { "• " } else { "" }, l.name);
                let enabled = l.active || blocked.is_none();
                let r = ui.add_enabled_ui(enabled, |ui| ui.selectable_label(l.active, text)).inner;
                let r = match (l.active, blocked) {
                    (false, Some(why)) => r.on_disabled_hover_text(why),
                    _ => r,
                };
                if r.clicked() {
                    from_menu = Some(i);
                    ui.close();
                }
            }
        });
        if let Some(i) = from_menu {
            switch_to = Some(i);
        }
    }
    if let Some(i) = add_from {
        app.add_tab_passes(i);
    } else if let Some(i) = close {
        app.request_close_tab(i);
    } else if let Some(i) = rename_from {
        // Rename… starts the same edit as a double-click (on another tab: switch first).
        if i != app.active_tab {
            app.switch_tab(i);
        }
        if app.active_tab == i {
            app.begin_tab_rename();
        }
    } else if let Some(i) = save_as_from {
        if i != app.active_tab {
            app.switch_tab(i);
        }
        if app.active_tab == i {
            app.open_tool(Tool::SaveProject);
        }
    } else if let Some(i) = switch_to {
        app.switch_tab(i);
        if rename_after_switch && app.active_tab == i {
            app.begin_tab_rename();
        }
    }
    // A refused name: the reason below the tab, while the field stays open.
    if let Some(edit) = &app.tab_rename {
        if let (Some(why), Some(x)) = (&edit.reason, edit_tab_left) {
            egui::Area::new(egui::Id::new("project_tab_rename_reason")).fixed_pos(pos2(x, bar.bottom() + 2.0)).show(ui.ctx(), |ui| {
                ui.colored_label(t.warning, why);
            });
        }
    }
}

/// The close dialog for a dirty project, or for quitting with dirty projects (`kit::confirm_modal`):
/// the header's ×, a click outside and Esc all answer `Choice::Cancel`.
pub fn close_prompt(app: &mut ScanCraftApp, ctx: &egui::Context) {
    if app.drop_stale_quit_prompt() {
        return;
    }
    let Some(prompt) = app.close_prompt else { return };
    let warning = warning_icon();
    let (icon, title, message, primary, destructive, cancel) = match prompt {
        ClosePrompt::Tab => {
            let (message, save) = app.close_question();
            let waits = app.result_waits();
            (
                "save",
                "Close Project",
                message,
                save,
                if waits { "Discard Result" } else { "Discard Changes" },
                if waits { "Back" } else { "Cancel" },
            )
        }
        ClosePrompt::Quit => {
            let (message, save_all) = app.quit_question();
            let waits = app.any_result_waits();
            (
                warning,
                "Quit ScanCraft",
                message,
                save_all,
                if waits { "Discard Result" } else { "Quit Without Saving" },
                if waits { "Back" } else { "Cancel" },
            )
        }
    };
    // Save All waits while a question is open or a job runs (the window's close button can open
    // this dialog over the lock or conflict question): disabled, with the reason.
    let blocked = match prompt {
        ClosePrompt::Quit => app.save_all_blocked(),
        ClosePrompt::Tab => None,
    };
    let actions = kit::Actions {
        primary: primary.filter(|l| !l.is_empty()).map(|label| (label, blocked.is_none())),
        primary_tip: blocked,
        cancel: Some(cancel),
        destructive: Some((destructive, true)),
        ..Default::default()
    };
    let choice = kit::confirm_modal(ctx, egui::Id::new("close_prompt"), icon, title, &message, &actions);
    match (prompt, choice) {
        (_, Some(kit::Choice::Cancel)) => app.close_prompt = None,
        (ClosePrompt::Tab, Some(kit::Choice::Primary)) => app.save_then_close(),
        (ClosePrompt::Tab, Some(kit::Choice::Destructive)) => {
            if app.result_waits() {
                app.discard_result_and_close_tab();
            } else {
                app.close_active_tab();
            }
        }
        (ClosePrompt::Quit, Some(kit::Choice::Primary)) => app.save_all_then_quit(),
        (ClosePrompt::Quit, Some(kit::Choice::Destructive)) => {
            // `close_window` routes through the main loop's close-when-idle, which stops a
            // running capture through its normal stop before the window closes.
            if app.any_result_waits() {
                app.discard_results_and_quit();
            } else {
                app.quit_without_saving();
            }
        }
        _ => {}
    }
}

/// The lock question (`kit::confirm_modal`): a project another computer has open (or a ScanCraft
/// on this one that cannot be looked at: Take Over disabled, the message says why). Take Over
/// (destructive, apart at the left) takes its lock from the holder named; Open Read-Only opens a
/// copy; Cancel (also the header's ×, a click outside, Esc) leaves it.
pub fn lock_prompt(app: &mut ScanCraftApp, ctx: &egui::Context) {
    if app.lock_prompt.is_none() {
        return;
    }
    let message = app.lock_prompt_message();
    let actions = kit::Actions { primary: Some(("Open Read-Only", true)), cancel: Some("Cancel"), destructive: Some(("Take Over", app.lock_prompt_take_over_allowed())), ..Default::default() };
    match kit::confirm_modal(ctx, egui::Id::new("lock_prompt"), warning_icon(), "Project in Use", &message, &actions) {
        Some(kit::Choice::Primary) => app.open_read_only(),
        Some(kit::Choice::Destructive) => app.take_over_and_open(),
        Some(kit::Choice::Cancel) => app.cancel_lock_prompt(),
        None => {}
    }
}

/// The conflict question (`kit::confirm_modal`): the project file or bundle was saved by someone
/// else since it was opened here, or the place holds another project. Save Anyway (destructive)
/// replaces their version (another project's folder is renamed); Save As… keeps both; Cancel
/// (also ×, a click outside, Esc) saves nothing.
pub fn conflict_prompt(app: &mut ScanCraftApp, ctx: &egui::Context) {
    let Some(conflict) = &app.save_conflict else { return };
    let (title, message) = (conflict.title(), conflict.question());
    let actions = kit::Actions { primary: Some(("Save As…", true)), cancel: Some("Cancel"), destructive: Some(("Save Anyway", true)), ..Default::default() };
    match kit::confirm_modal(ctx, egui::Id::new("conflict_prompt"), warning_icon(), title, &message, &actions) {
        Some(kit::Choice::Primary) => app.save_conflict_as(),
        Some(kit::Choice::Destructive) => app.save_anyway(),
        Some(kit::Choice::Cancel) => app.cancel_save_conflict(),
        None => {}
    }
}

/// The warning icon of the theme (an older icon set calls it "alert").
pub(crate) fn warning_icon() -> &'static str {
    if scancraft_ui::icons::exists("warning") {
        "warning"
    } else if scancraft_ui::icons::exists("alert") {
        "alert"
    } else {
        "save"
    }
}

/// The crash-recovery question at start (`kit::confirm_modal_list`: the list of folders scrolls,
/// the buttons stay on screen): working folders of bundles a crashed ScanCraft left with unsaved
/// changes. Open opens them as tabs, Discard removes them, Later (and the header's ×, a click
/// outside, Esc) keeps them for the next start.
pub fn recovery_prompt(app: &mut ScanCraftApp, ctx: &egui::Context) {
    if app.recovery.is_none() {
        return;
    }
    let (intro, items, outro) = app.recovery_parts();
    let recoverable = app.recovery.as_ref().is_some_and(|l| l.iter().any(|l| matches!(l.status, scancraft_io::workdir::LeftoverStatus::Orphaned { .. })));
    let actions = kit::Actions { primary: Some(("Open", recoverable)), cancel: Some("Later"), destructive: Some(("Discard", true)), ..Default::default() };
    match kit::confirm_modal_list(ctx, egui::Id::new("recovery_prompt"), "save", "Recover Unsaved Work", &intro, &items, &outro, &actions) {
        Some(kit::Choice::Primary) => app.recover_leftovers(),
        Some(kit::Choice::Destructive) => app.discard_leftovers(),
        Some(kit::Choice::Cancel) => app.recovery = None,
        None => {}
    }
}

/// The question at start about raw recordings of never-saved projects that a crash left in
/// staging folders (`kit::confirm_modal`): Recover makes passes of them (`app_track_again.rs`);
/// Keep (also ×, a click outside, Esc) leaves them and asks again at the next start; Delete removes them. Shown after the recovery question.
pub fn orphan_captures_prompt(app: &mut ScanCraftApp, ctx: &egui::Context) {
    if app.orphan_captures.is_empty() || app.recovery.is_some() {
        return;
    }
    let message = app.orphan_captures_message();
    let actions = kit::Actions { primary: Some(("Recover", true)), cancel: Some("Keep"), destructive: Some(("Delete", true)), ..Default::default() };
    match kit::confirm_modal(ctx, egui::Id::new("orphan_captures_prompt"), warning_icon(), "Unsaved Recordings", &message, &actions) {
        Some(kit::Choice::Destructive) => app.delete_orphan_captures(),
        Some(kit::Choice::Primary) => app.recover_orphan_captures(),
        Some(kit::Choice::Cancel) => app.orphan_captures.clear(),
        None => {}
    }
}

/// The status bar along the bottom (`status_bar::paint`): the message at the left; tracking,
/// frame rate, points and distance at the right. Unknown values are "—". A message too long for
/// one line wraps onto further rows (the bar grows for it) instead of being cut.
/// The status line's message: the running operation's label (with a note that waits for its end,
/// such as Windows asking to close the app), else the last status message.
pub fn status_text(app: &ScanCraftApp) -> String {
    let Some(b) = &app.busy else { return app.status.clone() };
    let session = app.session_note.as_ref().filter(|n| &n.operation == b).map(|n| n.text.as_str());
    std::iter::once(format!("{b}…")).chain(app.carried_note.clone()).chain(session.map(str::to_string)).collect::<Vec<_>>().join(" · ")
}

/// Whether the running operation's label goes with a note ([`status_text`]), shown as a warning.
fn busy_with_note(app: &ScanCraftApp) -> bool {
    app.busy.as_ref().is_some_and(|b| app.carried_note.is_some() || app.session_note.as_ref().is_some_and(|n| &n.operation == b))
}

/// The status bar's tracking item: its dot colour and text.
pub(crate) fn tracking_status_line(app: &ScanCraftApp, t: &Tokens) -> (egui::Color32, String) {
    match (&app.tracking, app.capture) {
        _ if app.weak_signal() => (t.warning, "Weak projector signal".to_string()),
        // As in the viewport: a real near hold outranks what tracking shows (its frames count as lost).
        _ if app.hybrid_too_near() => (t.warning, "Too close · Move back".to_string()),
        _ if app.still_background_hold().is_some_and(|o| o.colour_lost) => (t.warning, "Colour lost its place · Stop and continue".to_string()),
        _ if app.still_background_hold().is_some_and(|o| o.weak_print) => (t.warning, "Add light · If still lost, stop and use Continue Pass".to_string()),
        _ if app.still_background_hold().is_some_and(|o| o.follows_still) => (t.warning, "Not turning with the part · Clear the table".to_string()),
        _ if app.still_background_hold().is_some() => (t.warning, "Background only · Move nearer or farther".to_string()),
        _ if app.no_depth() => (t.warning, "No depth".to_string()),
        // Part of the object out of the depth window on a turntable (open-issues 4.29): what to
        // do, and when the part is lost the distance is the reason for it.
        _ if app.depth_window_status().is_some() => {
            let lost = matches!(app.tracking.as_ref().map(|s| s.state), Some(scancraft_slam::TrackingState::Lost));
            (if lost { t.error } else { t.warning }, app.depth_window_status().unwrap())
        }
        (Some(s), Capture::Running | Capture::Paused) => match s.state {
            scancraft_slam::TrackingState::Idle | scancraft_slam::TrackingState::Tracking | scancraft_slam::TrackingState::Slow if s.laser_calibrating && s.laser_faint => {
                (t.error, crate::ui_viewport::with_calibration_progress("Laser lines too faint to calibrate", Some(s)))
            }
            scancraft_slam::TrackingState::Tracking | scancraft_slam::TrackingState::Slow if s.laser_calibrating => {
                // Dot-tracked Cross Lines never calibrate on their own (review F1, 2026-12-27).
                let c = app.hint_config();
                let dot_tracked = c.light == scancraft_driver::LightSource::CrossLines
                    && matches!(c.tracking, scancraft_driver::TrackingMode::Color | scancraft_driver::TrackingMode::Feature);
                let what = if dot_tracked { crate::ui_viewport::NO_STORED_PLANES } else { "Calibrating the laser lines" };
                (t.warning, crate::ui_viewport::with_calibration_progress(what, Some(s)))
            }
            scancraft_slam::TrackingState::Idle | scancraft_slam::TrackingState::Slow if s.too_fast_to_fuse => (t.warning, "Tracking (too fast to add points)".to_string()),
            scancraft_slam::TrackingState::Slow => (t.warning, "Tracking (slow down)".to_string()),
            scancraft_slam::TrackingState::Tracking if crate::ui_viewport::room_light_hint(s, &app.hint_config()) => (t.warning, "Tracking (too much room light)".to_string()),
            scancraft_slam::TrackingState::Tracking => (t.agent_ok, "Tracking".to_string()),
            scancraft_slam::TrackingState::Lost => (t.error, "Tracking lost".to_string()),
            // Laser modes wait for their first pose (markers, the dot pattern) and say for what.
            scancraft_slam::TrackingState::Idle if app.waits_for_marker_map() => (t.warning, "Waiting for the marker map".to_string()),
            scancraft_slam::TrackingState::Idle => match crate::ui_viewport::waiting_for(&app.hint_config(), s.pose_without_points, s.laser_calibrating) {
                Some(what) => (t.warning, crate::ui_viewport::with_calibration_progress(what, Some(s))),
                None => (t.text_dim, "Tracking idle".to_string()),
            },
        },
        _ => (t.text_dim.gamma_multiply(0.6), "Tracking —".to_string()),
    }
}

#[cfg(test)]
pub(crate) fn status_tracking_text_for_test(app: &ScanCraftApp) -> String {
    tracking_status_line(app, &Tokens::get()).1
}

pub fn status_bar(app: &mut ScanCraftApp, root: &mut egui::Ui) {
    let t = Tokens::get();
    // What the bar shows, gathered before it is created: its height depends on the message.
    let version = window_title();
    let live = app.capture != Capture::Idle || app.previewing;
    let distance = match (live, app.distance_mm) {
        (true, Some(d)) => format!("{d:.0} mm"),
        _ => "—".to_string(),
    };
    let distance = format!("Distance {distance}");
    let points = format!("{} points", thousands(app.total_points()));
    // Honest rates: frames arriving from the scanner, and (in marker modes) frames that carried
    // a new marker observation, which the POP 4 sends only on every other packet.
    let (fps, fps_tip) = match (live, app.rates, app.fps.fps()) {
        _ if app.weak_signal() => ("— fps".to_string(), "Waiting for usable stripes".to_string()),
        (true, Some(rates), _) if rates.incoming > 0.0 => match rates.marker {
            Some(m) => (
                format!("{:.0} fps in · {:.0} marker updates/s", rates.incoming, m),
                format!(
                    "{:.1} frames/s arrive from the scanner, {:.1} are processed.\n{:.1}/s carry a new marker observation: the scanner repeats the IR images on every other frame in marker modes, so the pose from markers updates at this rate.",
                    rates.incoming, rates.processed, m
                ),
            ),
            None => (
                format!("{:.0} fps in", rates.incoming),
                format!("{:.1} frames/s arrive from the scanner, {:.1} are processed (the rest are skipped to stay current).", rates.incoming, rates.processed),
            ),
        },
        (true, _, Some(f)) => (format!("{f:.0} fps"), "Frames shown per second".to_string()),
        _ => ("— fps".to_string(), "No frames are arriving".to_string()),
    };
    let (dot, tracking) = tracking_status_line(app, &t);
    let tone = if busy_with_note(app) { Tone::Warning } else { app.tone };
    let colour = match tone {
        Tone::Normal => t.text,
        Tone::Success => t.form_success,
        Tone::Warning => t.warning,
        Tone::Error => t.error,
    };
    let message = status_text(app);
    // The right-hand items take their width first; the message wraps in what is left.
    let right_width = {
        let p = root.painter();
        kit::status_item_width(p, false, &version, false)
            + kit::status_item_width(p, false, &distance, true)
            + kit::status_item_width(p, false, &points, true)
            + kit::status_item_width(p, false, &fps, true)
            + kit::status_item_width(p, true, &tracking, true)
    };
    // Same width `status_message` gets below: bar right - space_6, the items (rules included),
    // another space_6 to the message, then its own space_8 insets.
    let message_width = (root.max_rect().width() - right_width - 2.0 * t.space_6 - 2.0 * t.space_8).max(60.0);
    let text_height = kit::status_message_galley(root.painter(), message_width, &message, colour).size().y;
    let height = kit::STATUS_BAR_HEIGHT.max((text_height + t.space_6).ceil());
    egui::Panel::bottom("status_bar").exact_size(height).show_separator_line(false).frame(egui::Frame::NONE.fill(t.toolbar)).show(root, |ui| {
        let r = ui.max_rect();
        let painter = ui.painter().clone();
        painter.hline(r.x_range(), r.top() + 0.5, t.primary_border(t.border));
        let mut right = r.right() - t.space_6;
        let before = right;
        right = kit::status_item(&painter, r, right, None, &version, t.text_dim, false);
        ui.interact(Rect::from_min_max(pos2(right, r.top()), pos2(before, r.bottom())), ui.id().with("status_version"), egui::Sense::hover())
            .on_hover_text(format!("Build {}", crate::capture::version_label()));
        right = kit::status_item(&painter, r, right, None, &distance, t.text_dim, true);
        right = kit::status_item(&painter, r, right, None, &points, t.text_dim, true);
        let before = right;
        right = kit::status_item(&painter, r, right, None, &fps, t.text_dim, true);
        ui.interact(Rect::from_min_max(pos2(right, r.top()), pos2(before, r.bottom())), ui.id().with("status_fps"), egui::Sense::hover()).on_hover_text(fps_tip);
        right = kit::status_item(&painter, r, right, Some(dot), &tracking, t.text_dim, true);
        kit::status_message(&painter, r, right - t.space_6, &message, colour);
        ui.interact(Rect::from_min_max(r.min, pos2(right, r.max.y)), ui.id().with("status_msg"), egui::Sense::hover()).on_hover_text(&message);
    });
}

/// The workspace card: the connected scanner, or "No scanner".
pub fn workspace_card(app: &mut ScanCraftApp, ui: &mut egui::Ui, rect: Rect) {
    let (title, caption, tip) = match &app.connection {
        Some(c) => (c.short_name(), c.link(), format!("{} · serial {}", c.info.model, c.info.serial_number)),
        None => ("Scanner".to_string(), "Not connected".to_string(), "Open the Connect tab".to_string()),
    };
    if kit::workspace_card(ui, rect, "camera", &title, &caption, &tip).clicked() {
        app.stage = Stage::Connect;
        app.close_tool();
        app.selection = Some(Node::Device);
    }
}

/// A ribbon command: `blocked` is why it cannot run right now (None = it can); a disabled
/// button's tooltip is that reason, so a disabled button can never be left unexplained.
fn rb(id: &'static str, icon: &'static str, label: &'static str, blocked: Option<&'static str>, pressed: bool, tip: &'static str) -> RibbonButton<'static> {
    RibbonButton { id, icon, label, enabled: blocked.is_none(), pressed, tip: blocked.unwrap_or(tip), primary: false }
}

/// Marks the button with `id` as the stage's next step (an accent outline while it can run).
fn mark_primary(groups: &mut [RibbonGroup<'static>], id: &str) {
    for b in groups.iter_mut().flat_map(|g| g.buttons.iter_mut()) {
        if b.id == id {
            b.primary = true;
        }
    }
}

/// The stage's next step, as the ribbon marks it: Find Scanners / Connect, Start, Align All (then
/// Merge), Plane Cut, Reconstruct (Make Solid when a solid is the working choice), the chosen
/// export format. `None` where the next step is not a button of the ribbon.
pub(crate) fn primary_id(app: &ScanCraftApp) -> Option<&'static str> {
    match app.stage {
        Stage::Connect if app.connection.is_some() => None,
        Stage::Connect => Some(if app.discovered.is_empty() { "discover" } else { "connect" }),
        Stage::Scan => Some("start"),
        Stage::Align => {
            let unaligned = app.passes.iter().any(|p| p.meta.alignment == AlignState::Unaligned);
            if app.passes.len() >= 2 && unaligned {
                Some("align_all")
            } else if app.merged.is_none() {
                Some("merge")
            } else {
                None
            }
        }
        Stage::Clean => Some("plane"),
        Stage::Mesh => Some("reconstruct"),
        Stage::Export => Some(match app.settings.export_format {
            ExportFormat::PlyCloud => "export_ply_cloud",
            ExportFormat::PlyMesh => "export_ply_mesh",
            ExportFormat::ObjMesh => "export_obj",
            ExportFormat::StlMesh => "export_stl",
        }),
    }
}

/// The button groups of the current stage's ribbon, split out of [`ribbon`] so the disabled-tip
/// rule stays structural (`rb`): enabled == `blocked.is_none()` and the tip is the reason.
pub(crate) fn ribbon_groups(app: &ScanCraftApp) -> Vec<RibbonGroup<'static>> {
    let mut groups = ribbon_groups_plain(app);
    if let Some(id) = primary_id(app) {
        mark_primary(&mut groups, id);
    }
    groups
}

fn ribbon_groups_plain(app: &ScanCraftApp) -> Vec<RibbonGroup<'static>> {
    let connected = app.connection.is_some();
    let idle = app.capture == Capture::Idle;
    let tool = app.tool;
    let pressed = |t: Tool| tool == Some(t);
    let edit = app.edit_blocked();
    match app.stage {
        Stage::Connect => vec![
            RibbonGroup {
                label: "Device",
                buttons: vec![
                    rb(
                        "discover",
                        "web",
                        "Find Scanners",
                        if connected { Some("Disconnect first") } else if app.discovering { Some("Searching…") } else { None },
                        app.discovering,
                        "Search USB and the local network for scanners",
                    ),
                    rb(
                        "connect",
                        "drive",
                        "Connect",
                        if connected {
                            Some("Disconnect first")
                        } else if app.connecting {
                            Some("Connecting…")
                        } else if app.discovered.is_empty() {
                            Some("Find scanners first")
                        } else {
                            None
                        },
                        app.connecting,
                        "Connect to the scanner picked in the panel",
                    ),
                    rb(
                        "ip",
                        "open",
                        "Connect by IP",
                        if connected { Some("Disconnect first") } else if app.connecting { Some("Connecting…") } else { None },
                        pressed(Tool::ConnectIp),
                        "Connect to a scanner at a known network address",
                    ),
                    rb("disconnect", "cut", "Disconnect", (!connected).then_some("Connect a scanner first"), false, "Stop streaming and release the scanner"),
                ],
            },
        ],
        Stage::Scan => vec![
            RibbonGroup {
                label: "Capture",
                buttons: vec![
                    rb(
                        "setup",
                        "list",
                        "Scan Setup",
                        if !idle { Some("Stop the capture first") } else { None },
                        app.setup_open,
                        "Choose how the next pass is captured: tracking, scan mode, what you scan, detail and motion",
                    ),
                    rb(
                        "start",
                        "play",
                        "Start",
                        if !connected { Some("Connect a scanner first") } else if !idle { Some("Stop the capture first") } else { app.track_again_holds_capture() },
                        matches!(app.capture, Capture::Running | Capture::Starting),
                        "Start a new pass (Space)",
                    ),
                    rb(
                        "pause",
                        "pause",
                        if app.capture == Capture::Paused { "Resume" } else { "Pause" },
                        if !matches!(app.capture, Capture::Running | Capture::Paused) {
                            Some("No capture is running")
                        } else if app.capture == Capture::Paused && app.busy.is_some() {
                            Some("Another operation is running")
                        } else {
                            None
                        },
                        app.capture == Capture::Paused,
                        "Pause or resume adding points to this pass",
                    ),
                    rb(
                        "stop",
                        "stop_capture",
                        "Stop",
                        (!matches!(app.capture, Capture::Running | Capture::Paused | Capture::Starting)).then_some("No capture is running"),
                        false,
                        "Stop capturing and switch the projector off (Space)",
                    ),
                ],
            },
            RibbonGroup {
                label: "Aim",
                buttons: vec![
                    rb(
                        "preview",
                        "camera",
                        "Live Preview",
                        if !connected {
                            Some("Connect a scanner first")
                        } else if !idle {
                            Some("The capture shows its own preview")
                        } else if app.preview_starting {
                            Some("Starting the preview…")
                        } else {
                            None
                        },
                        app.previewing,
                        "Show the camera image without capturing",
                    ),
                    rb(
                        "inset",
                        "inspect",
                        "Camera View",
                        (!connected).then_some("Connect a scanner first"),
                        app.show_inset,
                        "Show the camera image and its settings in the left column (on the Connect and Scan stages)",
                    ),
                    rb(
                        "ai_mask",
                        crate::ai_object::ICON,
                        crate::ai_object::NAME,
                        app.ai_object_button_blocked(),
                        app.settings.live_ai_segment,
                        "Capture only the object you mark in the colour picture (experimental). Press again to show its card, and once more to capture everything",
                    ),
                ],
            },
            RibbonGroup {
                label: "Add Passes",
                buttons: vec![
                    rb("import_scan", "import", "Import Scan", app.import_blocked(), false, "Add PLY, OBJ or STL scans (yours or from other scan software) as new passes to align with the others"),
                    rb("add_project", "folder", "Add Project", app.import_blocked(), false, "Append the passes of other ScanCraft projects or bundles, unaligned (or right-click another open tab; a project folder: right-click the app bar's Add Project)"),
                ],
            },
            RibbonGroup {
                label: "Session",
                buttons: vec![rb(
                    "clear",
                    "delete",
                    "Clear All",
                    edit.or((!app.has_geometry()).then_some("Nothing to clear")),
                    false,
                    "Remove every pass and result",
                )],
            },
        ],
        Stage::Align => {
            let target = app.align_target();
            let blocked = app.align_blocked(target);
            let picking = matches!(app.tool, Some(Tool::PointPairs(_)));
            let scaling = matches!(app.tool, Some(Tool::Scale(_)));
            let proposed = app.proposal_blocks();
            let hand = app.hand_blocked(app.hand_target());
            let by_hand = |id, tool: fn(u32) -> Tool, label, tip| {
                let on = app.tool.is_some() && app.tool == app.tool.and_then(Tool::hand_pass).map(tool);
                rb(id, tool(0).icon(), label, hand.filter(|_| !on), on, tip)
            };
            let all_blocked = app.align_all_blocked();
            vec![
                RibbonGroup {
                    label: "Register",
                    buttons: vec![
                        rb(
                            "align_all",
                            "align",
                            "Align All",
                            all_blocked,
                            app.busy.as_deref().is_some_and(|b| b.starts_with("Aligning all")),
                            "Align every pass against every other and place them all from the reference (also inside and outside scans of one part)",
                        ),
                        rb(
                            "align_auto",
                            "checkpoint",
                            "Align Pass",
                            proposed.or(blocked),
                            app.busy.as_deref().is_some_and(|b| b.starts_with("Aligning") && !b.starts_with("Aligning all")),
                            "Find the selected (or next unaligned) pass's place in the project automatically",
                        ),
                        rb(
                            "align_pick",
                            "point",
                            "Point Pairs",
                            blocked.filter(|_| !picking),
                            picking,
                            "Click three or more matching points on the model and the pass, side by side",
                        ),
                    ],
                },
                RibbonGroup {
                    label: "By Hand",
                    buttons: vec![
                        by_hand("hand_flip", Tool::Flip, "Flip", "Turn the selected pass half way round about one of its own axes, then fit it from there"),
                        by_hand("hand_move", Tool::MoveTurn, "Move / Turn", "Move and turn the selected pass by numbers or arrow keys, then fit it from there"),
                        by_hand("hand_sides", Tool::TwoSides, "Two Sides", "Place the selected pass as the other side of a thin wall whose thickness you know"),
                    ],
                },
                RibbonGroup {
                    label: "Project",
                    buttons: vec![
                        rb("refine", "update", "Refine All", app.refine_blocked(), false, "Fine-tune all aligned passes together so errors do not add up"),
                        rb("merge", "combine", "Merge", app.merge_blocked(), false, "Fuse the included aligned passes into one model; the passes stay unchanged"),
                    ],
                },
                RibbonGroup {
                    label: "Orient",
                    buttons: vec![
                        rb("auto_orient", "box", "Auto Orient", app.orient_blocked(), false, "Turn the whole project square to the world axes from its own faces, base on the grid; shown as a proposal"),
                        rb("datums", "measure", "Datums", app.tool_blocked(Tool::Datums).filter(|_| !pressed(Tool::Datums)), pressed(Tool::Datums), "Orient the project from a plane, an axis or a point you click on the model"),
                        rb("scale", "scale", "Scale", app.scale_blocked(app.scale_target()).filter(|_| !scaling), scaling, "Give an imported pass its true size from lengths you measured"),
                    ],
                },
                RibbonGroup {
                    label: "Inspect",
                    buttons: vec![
                        rb("colour_passes", "inspect", "Pass Colours", None, app.colour_passes, "Show each pass in its own colour on this tab"),
                    ],
                },
            ]
        }
        Stage::Clean => vec![
            RibbonGroup {
                label: "Filter",
                buttons: vec![
                    rb(
                        "plane",
                        "plane",
                        "Plane Cut",
                        app.tool_blocked(Tool::PlaneCut).filter(|_| !pressed(Tool::PlaneCut)),
                        pressed(Tool::PlaneCut),
                        "Place a plane and delete everything below it: the table or turntable. What stood on it comes apart into separate pieces.",
                    ),
                    rb(
                        "isolate",
                        "body",
                        "Isolate Object",
                        app.tool_blocked(Tool::IsolateObject).filter(|_| !pressed(Tool::IsolateObject)),
                        pressed(Tool::IsolateObject),
                        "Keep the object: the table, marker blocks and loose fragments go. Click a cluster to keep it, Shift+click to leave one out",
                    ),
                    // Without the AI models its card offers to install them, but only for a pass it
                    // can work on: why it cannot comes first.
                    rb(
                        "ai_segment",
                        crate::ai_object::ICON,
                        crate::ai_object::NAME,
                        app.tool_blocked(Tool::AiSegment).filter(|_| !pressed(Tool::AiSegment)),
                        pressed(Tool::AiSegment),
                        if app.ai_status.ready {
                            "Keep the object you mark in a colour picture of the pass; everything else is deleted"
                        } else {
                            crate::ai_pack::INSTALL_TOOLTIP
                        },
                    ),
                    rb("outliers", "filter", "Outliers", app.tool_blocked(Tool::Outliers), pressed(Tool::Outliers), "Delete points far from their neighbours. Faces scanned more sparsely than the rest go too; Merge's own test keeps those"),
                    rb("strays", "section", "Remove Strays", app.tool_blocked(Tool::Strays).filter(|_| !pressed(Tool::Strays)), pressed(Tool::Strays), "Delete the laser-line strays just behind the surface, on each shown pass"),
                    rb("crop", "box", "Crop Box", app.tool_blocked(Tool::Crop), pressed(Tool::Crop), "Keep only the points inside a box"),
                    rb(
                        "select",
                        "select_parts",
                        "Select Points",
                        app.tool_blocked(Tool::SelectPoints),
                        pressed(Tool::SelectPoints),
                        "Mark points by hand (brush, lasso, rectangle or a connected piece) and delete them",
                    ),
                    rb("downsample", "snap", "Downsample", app.tool_blocked(Tool::Downsample), pressed(Tool::Downsample), "Merge points into a voxel grid"),
                ],
            },
            RibbonGroup {
                label: "Reset",
                buttons: vec![rb(
                    "revert",
                    "revert",
                    "Reset Cleaning",
                    edit.or((!app.can_reset_cleaning()).then_some("No shown pass is cleaned")),
                    false,
                    "Take the shown passes back to how they were scanned or imported",
                )],
            },
        ],
        Stage::Mesh => vec![
            RibbonGroup {
                label: "Create",
                buttons: vec![
                    rb("reconstruct", "mesh_body", "Reconstruct", app.tool_blocked(Tool::Reconstruct), pressed(Tool::Reconstruct), "Build a smooth surface from the points"),
                    rb("make_solid", "body", "Make Solid", app.tool_blocked(Tool::MakeSolid), pressed(Tool::MakeSolid), "Build a closed, watertight solid of a thin-walled part"),
                ],
            },
            RibbonGroup {
                label: "Refine",
                buttons: vec![
                    rb("smooth", "surface", "Smooth", app.tool_blocked(Tool::Smooth), pressed(Tool::Smooth), "Smooth the surface while keeping edges"),
                    rb("decimate", "reach", "Decimate", app.tool_blocked(Tool::Decimate), pressed(Tool::Decimate), "Reduce the triangle count"),
                    rb("fill_holes", "patch", "Fill Holes", app.tool_blocked(Tool::FillHoles), pressed(Tool::FillHoles), "Close holes up to a size, shaped to continue the surface"),
                ],
            },
            RibbonGroup {
                label: "Manage",
                buttons: vec![rb(
                    "delete_mesh",
                    "delete",
                    "Delete Mesh",
                    edit.or(app.mesh.is_none().then_some("No mesh")),
                    false,
                    "Delete the mesh",
                )],
            },
        ],
        Stage::Export => vec![
            RibbonGroup {
                label: "Points",
                buttons: vec![rb(
                    "export_ply_cloud",
                    "export",
                    "Point Cloud PLY",
                    app.tool_blocked(Tool::Export(ExportFormat::PlyCloud)),
                    pressed(Tool::Export(ExportFormat::PlyCloud)),
                    "Binary PLY of the merged model when shown, else of the shown passes",
                )],
            },
            RibbonGroup {
                label: "Mesh",
                buttons: vec![
                    rb("export_ply_mesh", "export", "Mesh PLY", app.tool_blocked(Tool::Export(ExportFormat::PlyMesh)), pressed(Tool::Export(ExportFormat::PlyMesh)), "Binary PLY mesh"),
                    rb("export_obj", "export", "OBJ", app.tool_blocked(Tool::Export(ExportFormat::ObjMesh)), pressed(Tool::Export(ExportFormat::ObjMesh)), "Wavefront OBJ"),
                    rb("export_stl", "export", "STL", app.tool_blocked(Tool::Export(ExportFormat::StlMesh)), pressed(Tool::Export(ExportFormat::StlMesh)), "Binary STL for printing"),
                ],
            },
        ],
    }
}

/// The ribbon card for the current stage; runs the clicked command.
pub fn ribbon(app: &mut ScanCraftApp, ui: &mut egui::Ui, rect: Rect) {
    let tabs: Vec<&str> = Stage::ALL.iter().map(|s| s.label()).collect();
    let mut active = app.stage.index();
    let groups = ribbon_groups(app);
    let mut dock = |ui: &mut egui::Ui, room: Rect| crate::ui_dock::dock(app, ui, room);
    let clicked = kit::ribbon_card_with_dock(ui, rect, &tabs, &mut active, &groups, crate::ui_dock::DOCK_MIN_WIDTH, Some(&mut dock)).map(str::to_string);
    if active != app.stage.index() {
        app.stage = Stage::ALL[active];
        if app.tool.is_some_and(|t| t.stage() != app.stage && !t.is_file()) {
            app.close_tool();
        }
    }
    let Some(id) = clicked else { return };
    match id.as_str() {
        "discover" => app.discover(),
        "connect" => app.connect_discovered(),
        "ip" => app.open_tool(Tool::ConnectIp),
        "disconnect" => app.disconnect(),
        "setup" => app.open_setup(),
        "start" => app.start_scan_from_ui(),
        "pause" => app.toggle_pause(),
        "stop" => app.stop_scan(),
        "preview" => {
            if app.previewing {
                app.stop_preview();
            } else {
                app.start_preview();
            }
        }
        "inset" => app.show_inset = !app.show_inset,
        "ai_mask" => app.press_ai_object(),
        "clear" => app.clear_session(),
        "import_scan" => app.pick(&ui.ctx().clone(), PickPurpose::ImportScans),
        "add_project" => app.pick(&ui.ctx().clone(), PickPurpose::AddProjects),
        "align_all" => app.align_all(),
        "align_auto" => {
            if let Some(id) = app.align_target() {
                app.align_auto(id);
            }
        }
        "align_pick" => {
            if matches!(app.tool, Some(Tool::PointPairs(_))) {
                app.tool = None;
                app.picking = None;
            } else if let Some(id) = app.align_target() {
                app.open_tool(Tool::PointPairs(id));
            }
        }
        "hand_flip" | "hand_move" | "hand_sides" => {
            let tool = match id.as_str() {
                "hand_flip" => Tool::Flip,
                "hand_move" => Tool::MoveTurn,
                _ => Tool::TwoSides,
            };
            if app.tool.is_some() && app.tool == app.tool.and_then(Tool::hand_pass).map(tool) {
                app.close_tool();
            } else if let Some(pass) = app.hand_target() {
                app.open_tool(tool(pass));
            }
        }
        "refine" => app.refine_all(),
        "merge" => app.merge_passes(),
        "auto_orient" => app.auto_orient(),
        "datums" => {
            if app.tool == Some(Tool::Datums) {
                app.close_tool();
            } else {
                app.open_tool(Tool::Datums);
            }
        }
        "scale" => {
            if matches!(app.tool, Some(Tool::Scale(_))) {
                app.close_tool();
            } else if let Some(id) = app.scale_target() {
                app.open_tool(Tool::Scale(id));
            }
        }
        "colour_passes" => app.colour_passes = !app.colour_passes,
        "isolate" => {
            if app.tool == Some(Tool::IsolateObject) {
                app.close_tool();
            } else {
                app.open_tool(Tool::IsolateObject);
            }
        }
        "ai_segment" => {
            if app.tool == Some(Tool::AiSegment) {
                app.close_tool();
            } else {
                app.open_tool(Tool::AiSegment);
            }
        }
        "plane" => {
            if app.tool == Some(Tool::PlaneCut) {
                app.close_tool();
            } else {
                app.open_tool(Tool::PlaneCut);
            }
        }
        "outliers" => app.open_tool(Tool::Outliers),
        "strays" => app.open_tool(Tool::Strays),
        "crop" => app.open_tool(Tool::Crop),
        "select" => {
            // A toggle, like Plane Cut: a second click closes the card instead of reopening the
            // tool over its own marks (open_tool starts the marks empty again).
            if app.tool == Some(Tool::SelectPoints) {
                app.close_tool();
            } else {
                app.open_tool(Tool::SelectPoints);
            }
        }
        "downsample" => app.open_tool(Tool::Downsample),
        "revert" => app.reset_cleaning(),
        "reconstruct" => app.open_tool(Tool::Reconstruct),
        "smooth" => app.open_tool(Tool::Smooth),
        "decimate" => app.open_tool(Tool::Decimate),
        "fill_holes" => app.open_tool(Tool::FillHoles),
        "make_solid" => app.open_tool(Tool::MakeSolid),
        "delete_mesh" => app.discard_mesh(),
        "export_ply_cloud" => app.open_tool(Tool::Export(ExportFormat::PlyCloud)),
        "export_ply_mesh" => app.open_tool(Tool::Export(ExportFormat::PlyMesh)),
        "export_obj" => app.open_tool(Tool::Export(ExportFormat::ObjMesh)),
        "export_stl" => app.open_tool(Tool::Export(ExportFormat::StlMesh)),
        _ => {}
    }
}

/// "ScanCraft 0.3.0", the window title and the status bar.
pub fn window_title() -> String {
    format!("ScanCraft {}", env!("CARGO_PKG_VERSION"))
}

/// The title bar with a project's name: "ScanCraft 0.3.0 — Bracket". Only a name the user gave
/// belongs there ([`crate::app::ScanCraftApp::desired_window_title`]); "Untitled project" in the
/// title bar would be noise.
pub fn window_title_with_name(name: &str) -> String {
    format!("{} — {}", window_title(), name)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bundle_tab_reserves_room_for_the_box_before_its_name() {
        // The bundle box is drawn 13 pt before the name: the tab must reserve it, or the name is
        // ellipsised although the tab has space (it was).
        assert_eq!(tab_width(120.0, true), tab_width(120.0, false) + 13.0);
        assert!(tab_width(120.0, true) >= 120.0 + 12.0 + 13.0 + 12.0 + 18.0 + 6.0);
        // Crowded helper stays within 96–220 pt.
        assert_eq!(tab_width(500.0, true), 220.0);
        assert_eq!(tab_width(1.0, true), 96.0);
    }

    #[test]
    fn long_tabs_expand_into_free_strip_room_and_keep_the_cap_when_crowded() {
        assert_eq!(tab_widths(&[320.0], 900.0, 4.0), (vec![320.0], true));
        assert_eq!(tab_widths(&[100.0, 340.0], 900.0, 4.0), (vec![100.0, 340.0], true));
        assert_eq!(tab_widths(&[1200.0], 900.0, 4.0), (vec![900.0], true));
        assert_eq!(tab_widths(&[300.0; 5], 800.0, 4.0), (vec![220.0; 5], false));
    }

    /// Fractional room (DPI scaling) must not start overflow mode for tabs that fit: the widened
    /// widths summed one ulp past `room` and hid a tab (reviewer's case).
    #[test]
    fn tabs_that_fit_stay_whole_on_fractional_room() {
        let (widths, fits) = tab_widths(&[400.0; 3], 1169.6, 4.0);
        assert!(fits);
        assert!(widths.iter().sum::<f32>() + 8.0 <= 1169.6, "{widths:?}");
        assert!(widths.iter().all(|&w| w > 380.0 && w <= 400.0), "{widths:?}");
        // Any room on a fine grid: when the capped tabs fit, they all fit, and never past the room.
        for k in 0..4000 {
            let room = 668.0 + 0.1 * k as f32 + 0.0137;
            for n in [2usize, 3, 5, 7] {
                let desired = vec![400.0f32; n];
                let capped = 220.0 * n as f32 + 4.0 * (n - 1) as f32;
                let (widths, fits) = tab_widths(&desired, room, 4.0);
                assert_eq!(fits, capped <= room, "n={n} room={room}");
                if fits {
                    assert!(widths.iter().sum::<f32>() + 4.0 * (n - 1) as f32 <= room, "n={n} room={room} {widths:?}");
                } else {
                    assert!(widths.iter().all(|&w| w <= TAB_CAP_W), "{widths:?}");
                }
            }
        }
        // Crowded: capped.
        let (widths, fits) = tab_widths(&[400.0; 3], 600.0, 4.0);
        assert!(!fits && widths == vec![220.0; 3]);
    }
}
