//! Project tabs: several projects open at once, one of them active.
//!
//! The active project lives in the app's own fields (passes, merged model, mesh, history, …), so
//! the rest of the app reads and writes it as before. Every other open project is parked in a
//! [`ProjectTab`]. Switching tabs swaps the two, which is only allowed while nothing runs (no job,
//! no capture, no open file dialog): a job's result always belongs to the tab that started it.
//!
//! Nothing is ever thrown away without asking: closing a tab with unsaved changes, and quitting
//! with any, asks Save / Discard / Cancel first. New Project opens a new tab; Open Project opens
//! into a new tab unless the current one is empty.

use scancraft_render::{Camera, CameraPreset};

use super::{AlignPreview, DatumPicking, HandPlacing, Highlight, OrientPreview, PairPicking, PosesPreview, ScalePicking, ScanCraftApp, Tone};
use crate::ai_segment::AiPicking;
use crate::isolation::ObjectPicking;
use crate::model::*;
use crate::project::ProjectInfo;

/// A project that is open but not active: everything that belongs to one project.
pub struct ProjectTab {
    passes: Vec<ScanPass>,
    next_pass_id: u32,
    merged: Option<MergedLayer>,
    mesh: Option<MeshLayer>,
    solid_offsets: Option<Vec<SolidOffsetLine>>,
    holes: Option<HolePreview>,
    solid_keep: Vec<crate::model::SolidKeepSite>,
    history: History,
    notice_discards: super::history_ops::NoticeDiscards,
    /// Passes stopped just before the switch, whose scan worker was still working.
    pending_final: std::collections::HashMap<u32, super::HiddenForCapture>,
    /// Those workers (by pass id, which repeats between projects).
    scan_workers: std::sync::Arc<crate::worker::ScanWorkers>,
    pub project: ProjectInfo,
    align_preview: Option<AlignPreview>,
    hand: Option<HandPlacing>,
    /// An open Track Again card and its result belong to the project.
    track_again: Option<super::TrackAgainCard>,
    /// An open Check Pass card and its result belong to the project too.
    check_pass: Option<super::CheckPassCard>,
    /// The typed wall thickness belongs to the project, like the card above.
    wall_field: crate::wall_field::WallField,
    poses_preview: Option<PosesPreview>,
    orient_preview: Option<OrientPreview>,
    picking: Option<PairPicking>,
    datum_picking: Option<DatumPicking>,
    scale_picking: Option<ScalePicking>,
    object_picking: Option<ObjectPicking>,
    plane_cut: Option<crate::plane_cut::PlaneCutState>,
    /// The Select Points tool's marks belong to the project, like the tool itself: swapped with
    /// it, so a tab switch never leaves a card whose state belongs to the other project.
    select: Option<crate::app_select::SelectState>,
    ai_picking: Option<AiPicking>,
    highlight: Option<Highlight>,
    selection: Option<Node>,
    stage: Stage,
    tool: Option<Tool>,
    camera: Camera,
    framed_radius: f32,
    /// The Save card's three values (swapped with the active tab's in `settings`): the folder to
    /// save in, the name, and the form (`true`: a bundle).
    save_folder: String,
    save_name: String,
    save_bundle: bool,
    /// Unsaved changes when it was parked (the active tab's are computed live).
    pub dirty: bool,
}

impl ProjectTab {
    #[cfg(test)]
    pub(super) fn passes_for_test(&self) -> &[ScanPass] {
        &self.passes
    }

    /// An empty project called `name`.
    pub fn empty(name: String) -> Self {
        let mut camera = Camera::default();
        camera.set_view_preset(CameraPreset::Isometric);
        camera.target = glam::Vec3::new(0.0, 250.0, 0.0);
        camera.set_view_preset(CameraPreset::Isometric);
        ProjectTab {
            passes: Vec::new(),
            next_pass_id: 1,
            merged: None,
            mesh: None,
            solid_offsets: None,
            holes: None,
            solid_keep: Vec::new(),
            history: History::default(),
            notice_discards: super::history_ops::NoticeDiscards::default(),
            pending_final: Default::default(),
            scan_workers: crate::worker::ScanWorkers::new(),
            project: ProjectInfo { name, ..ProjectInfo::default() },
            align_preview: None,
            hand: None,
            track_again: None,
            check_pass: None,
            wall_field: crate::wall_field::WallField::default(),
            poses_preview: None,
            orient_preview: None,
            picking: None,
            datum_picking: None,
            scale_picking: None,
            object_picking: None,
            plane_cut: None,
            select: None,
            ai_picking: None,
            highlight: None,
            selection: None,
            stage: Stage::Connect,
            tool: None,
            camera,
            framed_radius: 0.0,
            save_folder: String::new(),
            save_name: String::new(),
            save_bundle: false,
            dirty: false,
        }
    }
}

/// What a confirmation dialog is asking about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClosePrompt {
    /// Close the active tab, which has unsaved changes.
    Tab,
    /// Quit while projects have unsaved changes.
    Quit,
}

/// The active tab's name being edited in the tab strip (double-click or Rename…): the buffer,
/// whether it takes the keyboard with all selected on the next frame, and the reason a typed name
/// is refused (the field stays open then).
pub struct TabRename {
    pub name: String,
    pub focus: bool,
    pub reason: Option<String>,
}

/// One tab as the tab strip shows it.
pub struct TabLabel {
    pub name: String,
    /// Whether the user gave the project its name (a tab edit or a save); "Untitled project",
    /// "… (read-only)" and "… (recovered)" are not given names.
    pub named: bool,
    pub dirty: bool,
    /// Whether a save would write anything (the Save card's Save is disabled without it:
    /// "Nothing to save yet"). An emptied project — all scans undone or deleted — is dirty only
    /// through its staged recordings and cannot be saved.
    pub savable: bool,
    /// Its project folder or bundle file.
    pub path: Option<std::path::PathBuf>,
    /// A bundle's working folder (`None`: not a bundle).
    pub work_dir: Option<std::path::PathBuf>,
    /// What a read-only copy was opened from.
    pub copy_of: Option<std::path::PathBuf>,
    pub active: bool,
}

impl ScanCraftApp {
    /// Swaps the active project's state with `tab`'s.
    pub(crate) fn swap_project(&mut self, tab: &mut ProjectTab) {
        self.pass_rename = None;
        self.tab_rename = None;
        use std::mem::swap;
        swap(&mut self.passes, &mut tab.passes);
        swap(&mut self.next_pass_id, &mut tab.next_pass_id);
        swap(&mut self.merged, &mut tab.merged);
        swap(&mut self.mesh, &mut tab.mesh);
        swap(&mut self.solid_offsets, &mut tab.solid_offsets);
        swap(&mut self.holes, &mut tab.holes);
        swap(&mut self.solid_keep, &mut tab.solid_keep);
        swap(&mut self.history, &mut tab.history);
        swap(&mut self.notice_discards, &mut tab.notice_discards);
        swap(&mut self.project, &mut tab.project);
        swap(&mut self.align_preview, &mut tab.align_preview);
        swap(&mut self.hand, &mut tab.hand);
        swap(&mut self.track_again, &mut tab.track_again);
        swap(&mut self.check_pass, &mut tab.check_pass);
        swap(&mut self.wall_field, &mut tab.wall_field);
        self.track_files.take();
        swap(&mut self.poses_preview, &mut tab.poses_preview);
        swap(&mut self.orient_preview, &mut tab.orient_preview);
        swap(&mut self.picking, &mut tab.picking);
        swap(&mut self.datum_picking, &mut tab.datum_picking);
        swap(&mut self.scale_picking, &mut tab.scale_picking);
        swap(&mut self.object_picking, &mut tab.object_picking);
        swap(&mut self.plane_cut, &mut tab.plane_cut);
        // Pass ids repeat between tabs: the other tab's search says nothing about this one's plane.
        self.plane_cut_started = None;
        swap(&mut self.select, &mut tab.select);
        swap(&mut self.ai_picking, &mut tab.ai_picking);
        swap(&mut self.highlight, &mut tab.highlight);
        swap(&mut self.selection, &mut tab.selection);
        swap(&mut self.stage, &mut tab.stage);
        swap(&mut self.tool, &mut tab.tool);
        swap(&mut self.camera, &mut tab.camera);
        swap(&mut self.framed_radius, &mut tab.framed_radius);
        // An eased reframe belongs to the view it started from.
        self.view_follow = super::ViewFollow::default();
        swap(&mut self.settings.save_folder, &mut tab.save_folder);
        swap(&mut self.settings.save_name, &mut tab.save_name);
        swap(&mut self.settings.save_bundle, &mut tab.save_bundle);
        // A stopped pass waiting for its worker belongs to the project it was captured in.
        swap(&mut self.pending_final, &mut tab.pending_final);
        swap(&mut self.scan_workers, &mut tab.scan_workers);
        // The pass strip shows the last capture of the project it was made in; pass ids repeat
        // between projects, so it must not follow a tab switch.
        self.last_capture = None;
        // The removal preview was made for the other project's passes: computed again.
        self.proposal = None;
        self.proposal_job = None;
        self.proposal_failed = None;
        // The keep-open click targets are a copy of the other project's points; Make Solid, if
        // this tab has it open, reads the points of its own project.
        self.solid_picking = None;
        if self.tool == Some(crate::model::Tool::MakeSolid) {
            self.start_solid_picking();
        }
    }

    /// Parks the active project in its slot (`tabs[active_tab]`, which holds an empty
    /// placeholder while the project is active), remembering whether it had unsaved changes.
    fn park_active(&mut self) {
        // The object chosen while scanning belongs to the project.
        self.forget_chosen_object();
        let dirty = self.dirty();
        let i = self.active_tab;
        let mut slot = std::mem::replace(&mut self.tabs[i], ProjectTab::empty(String::new()));
        self.swap_project(&mut slot);
        slot.dirty = dirty;
        self.tabs[i] = slot;
    }

    /// Makes `tabs[i]` the active project (its slot keeps a placeholder).
    fn activate(&mut self, i: usize) {
        let mut slot = std::mem::replace(&mut self.tabs[i], ProjectTab::empty(String::new()));
        let dirty = slot.dirty;
        self.swap_project(&mut slot);
        self.tabs[i] = slot;
        self.active_tab = i;
        // The parked project's change state carries over: `dirty()` compares generations.
        self.project.saved_generation = if dirty { 0 } else { self.next_generation };
        // Passes whose scan worker ended while another tab was shown get their final points now.
        self.refresh_pending_final(None);
        if self.settings.save_folder.is_empty() && self.settings.save_name.is_empty() {
            self.init_save_fields();
        }
    }

    /// Why tabs cannot be switched, opened or closed now (by the user).
    pub fn tabs_blocked(&self) -> Option<&'static str> {
        self.tabs_held().or_else(|| {
            if self.pending_imports.is_empty() && self.pending_open.is_empty() {
                return None;
            }
            // Imports held back by a waiting decision name the decision, not the queue.
            if !self.pending_imports.is_empty() {
                if let Some(why) = self.result_first() {
                    return Some(why);
                }
            }
            Some("Wait for the imports to finish")
        })
    }

    /// Why the app itself cannot switch or add a tab now. Queued opens and imports do not hold
    /// it: an open that finishes while others wait, and Save All, move between tabs themselves.
    pub fn tabs_held(&self) -> Option<&'static str> {
        if self.busy.is_some() {
            Some("Another operation is running")
        } else if self.capture != super::Capture::Idle {
            Some("Stop the capture first")
        } else if self.picker.is_open() {
            Some("Close the file dialog first")
        } else if self.lock_prompt.is_some() || self.save_conflict.is_some() {
            Some("Answer the question first")
        } else {
            None
        }
    }

    /// What the window's title bar should say: the version, plus the active project's name when
    /// it has a given one (`named`). "Untitled project", "… (read-only)" and "… (recovered)" are
    /// not given names and stay out of the title.
    pub fn desired_window_title(&self) -> String {
        if self.project.named {
            crate::ui_shell::window_title_with_name(&self.project.name)
        } else {
            crate::ui_shell::window_title()
        }
    }

    /// The tab strip's entries, in order.
    pub fn tab_labels(&self) -> Vec<TabLabel> {
        self.tabs
            .iter()
            .enumerate()
            .map(|(i, t)| {
                if i == self.active_tab {
                    let copy_of = self.project.store.read_only_source().map(std::path::Path::to_path_buf);
                    TabLabel { name: self.project.name.clone(), named: self.project.named, dirty: self.dirty(), savable: self.has_geometry() || !self.passes.is_empty(), path: self.project.path.clone(), work_dir: self.project.store.work_dir(), copy_of, active: true }
                } else {
                    let copy_of = t.project.store.read_only_source().map(std::path::Path::to_path_buf);
                    TabLabel { name: t.project.name.clone(), named: t.project.named, dirty: t.dirty, savable: !t.passes.is_empty() || t.merged.is_some() || t.mesh.is_some(), path: t.project.path.clone(), work_dir: t.project.store.work_dir(), copy_of, active: false }
                }
            })
            .collect()
    }

    /// Switches to tab `i`.
    pub fn switch_tab(&mut self, i: usize) {
        if self.tabs_blocked().is_none() {
            self.end_save_all();
            self.show_tab(i);
        }
    }

    /// Makes tab `i` the active one unless the app is held ([`Self::tabs_held`]); whether it is
    /// active now.
    pub(super) fn show_tab(&mut self, i: usize) -> bool {
        if i == self.active_tab {
            return true;
        }
        if i >= self.tabs.len() || self.tabs_held().is_some() {
            return false;
        }
        self.park_active();
        self.activate(i);
        self.close_prompt = None;
        self.pending_close = false;
        self.toast = None;
        self.say(Tone::Normal, format!("Switched to {}", self.project.name));
        true
    }

    /// Starts editing the active tab's name (a double-click on the tab, Rename…, `--auto
    /// edittab`): only a project that has never been saved, and not while an operation (a save)
    /// runs. Works while a scan runs. Whether the edit started.
    pub fn begin_tab_rename(&mut self) -> bool {
        if self.tab_rename_blocked().is_some() {
            return false;
        }
        self.tab_rename = Some(TabRename { name: self.project.name.clone(), focus: true, reason: None });
        true
    }

    /// Whether a save job runs right now (any tab: the app runs one job at a time). A running
    /// scan does not block the tab's name edit, a save does.
    pub fn save_running(&self) -> bool {
        self.project.saving.is_some() || self.busy.as_deref().is_some_and(|what| what.starts_with("Saving"))
    }

    /// Why the active tab's name cannot be edited now (the tooltip's reason; `None`: it can).
    pub fn tab_rename_blocked(&self) -> Option<String> {
        if self.project.path.is_some() {
            return Some(format!("Saved as {}. Save As… saves it under another name", self.project.name));
        }
        if self.save_running() {
            return Some("Wait for the save to finish".to_string());
        }
        None
    }

    /// [`Self::tab_rename_blocked`] for tab `i`: another tab has to be switched to first.
    pub fn tab_rename_blocked_at(&self, i: usize) -> Option<String> {
        if i == self.active_tab {
            return self.tab_rename_blocked();
        }
        let project = &self.tabs.get(i)?.project;
        if project.path.is_some() {
            return Some(format!("Saved as {}. Save As… saves it under another name", project.name));
        }
        self.tabs_blocked().map(str::to_string)
    }

    /// Why Save As… is not possible for tab `i` now (its own passes count, not the active tab's).
    pub fn tab_save_blocked_at(&self, i: usize) -> Option<&'static str> {
        if i == self.active_tab {
            return self.tool_blocked(crate::model::Tool::SaveProject);
        }
        let tab = self.tabs.get(i)?;
        let empty = tab.passes.is_empty() && tab.merged.is_none() && tab.mesh.is_none();
        self.tabs_blocked().or(empty.then_some("Nothing to save yet"))
    }

    /// Gives the project the name `name` (the tab's edit, `--auto rename:`): validated by
    /// `crate::storage::name_problem`, the trimmed name kept. The Save card's Name field follows
    /// while the project has no place.
    pub fn rename_project(&mut self, name: &str) -> Result<(), String> {
        let name = name.trim();
        if let Some(why) = crate::storage::name_problem(name) {
            return Err(why.to_string());
        }
        self.project.name = name.to_string();
        self.project.named = true;
        if self.project.path.is_none() {
            // The user's name replaces the one proposed for a copy ("Bracket (2)"): Save, Save As…
            // and the tab all mean the same place now.
            self.project.proposed = None;
            self.init_save_fields();
        }
        Ok(())
    }

    /// Takes the edited tab name (Enter or a click elsewhere). A refused name keeps the field open
    /// with its reason below the tab. Whether the edit ended.
    pub fn accept_tab_rename(&mut self) -> bool {
        let Some(edit) = self.tab_rename.as_mut() else { return false };
        let name = edit.name.clone();
        match self.rename_project(&name) {
            Ok(()) => {
                self.tab_rename = None;
                true
            }
            Err(why) => {
                if let Some(edit) = self.tab_rename.as_mut() {
                    edit.reason = Some(why);
                }
                false
            }
        }
    }

    /// Esc: leaves the old name.
    pub fn cancel_tab_rename(&mut self) {
        self.tab_rename = None;
    }

    /// While a name field has the keyboard (the tab's edit, a pass rename), no app shortcut
    /// fires: Delete, the arrows, Ctrl+Z, Esc for other cards and the view keys all belong to
    /// the field. (The main loop also asks egui whether any field wants the keys.)
    pub(crate) fn name_field_has_keys(&self) -> bool {
        self.pass_rename.is_some() || self.tab_rename.is_some()
    }

    /// Whether the Save card or a question stands over the window.
    pub(crate) fn asks_first(&self) -> bool {
        self.tool == Some(crate::model::Tool::SaveProject)
            || self.close_prompt.is_some()
            || self.save_conflict.is_some()
            || self.lock_prompt.is_some()
            || self.recovery.is_some()
            || !self.orphan_captures.is_empty()
            || self.marker_maps.confirm_delete.is_some()
    }

    /// A name for a new project that no open tab uses: "Untitled project", "Untitled project 2", …
    fn untitled_name(&self) -> String {
        let taken: Vec<String> = self.tab_labels().into_iter().map(|t| t.name).collect();
        let base = ProjectInfo::default().name;
        (1..).map(|n| if n == 1 { base.clone() } else { format!("{base} {n}") }).find(|c| !taken.contains(c)).unwrap_or(base)
    }

    /// Opens a new, empty project in a new tab and switches to it (New Project). The open
    /// project stays as it is in its own tab.
    pub fn new_tab(&mut self) {
        if self.tabs_blocked().is_none() {
            self.end_save_all();
            self.add_empty_tab();
        }
    }

    /// Adds an empty project in a new tab and makes it active unless the app is held
    /// ([`Self::tabs_held`]); whether it did.
    pub(super) fn add_empty_tab(&mut self) -> bool {
        if self.tabs_held().is_some() {
            return false;
        }
        let name = self.untitled_name();
        self.park_active();
        self.tabs.push(ProjectTab::empty(name));
        let i = self.tabs.len() - 1;
        self.activate(i);
        self.close_prompt = None;
        self.pending_close = false;
        self.say(Tone::Normal, format!("New project: {}", self.project.name));
        true
    }

    /// Closes tab `i`: at once if it has no unsaved changes, otherwise after asking (it becomes
    /// the active tab so the question is about what is on screen). A waiting Track Again result
    /// asks too: closing drops it without a word otherwise.
    pub fn request_close_tab(&mut self, i: usize) {
        if i >= self.tabs.len() || self.tabs_blocked().is_some() {
            return;
        }
        self.end_save_all();
        if i != self.active_tab {
            self.switch_tab(i);
        }
        if self.dirty() || self.result_waits() {
            self.close_prompt = Some(ClosePrompt::Tab);
        } else {
            self.close_active_tab();
        }
    }

    /// Closes the active tab without asking; the neighbour to its left (or right) becomes active.
    /// Closing the last tab leaves one empty project. The project's lock is released and a
    /// bundle's working folder removed (unsaved changes in it are lost: the caller asked first).
    pub fn close_active_tab(&mut self) {
        self.end_save_all();
        self.close_prompt = None;
        self.pending_close = false;
        let closing = self.project.name.clone();
        std::mem::take(&mut self.project.store).close();
        crate::app::remove_staging(self.project.staging.take());
        if self.tabs.len() == 1 {
            let name = ProjectInfo::default().name;
            // Park the closing project in its slot, then replace it there.
            self.park_active();
            self.tabs[0] = ProjectTab::empty(name);
            self.activate(0);
            self.say(Tone::Normal, format!("Closed {closing}"));
            return;
        }
        // Park the closing project in its slot and drop it.
        self.park_active();
        let i = self.active_tab;
        self.tabs.remove(i);
        let next = i.saturating_sub(1).min(self.tabs.len() - 1);
        self.activate(next);
        self.say(Tone::Normal, format!("Closed {closing}"));
    }

    /// Whether the active project has nothing to save because all of it was undone or deleted.
    pub(super) fn emptied(&self) -> bool {
        !self.has_geometry() && self.passes.is_empty() && (self.history.can_undo() || self.history.can_redo())
    }

    /// How an emptied project ([`Self::emptied`]) gets its passes back, to add to a message.
    pub(super) fn way_back(&self) -> &'static str {
        if self.history.can_redo() { " · Redo brings back what was undone" } else { " · Undo brings back what was deleted" }
    }

    /// The close dialog's question about the active project, and its Save button (`None`: there is
    /// nothing to save). A waiting result (Track Again's or Check Pass's) is named in one sentence;
    /// when only it waits, no Save is offered (saving the project would not keep the result).
    pub fn close_question(&self) -> (String, Option<&'static str>) {
        let name = &self.project.name;
        let raw = self.staged_raw_note();
        // A waiting result is dropped by closing: say so, naming it.
        let again = self
            .waiting_result_decision()
            .map(|(what, _)| format!(" A {what} result is waiting: closing drops it."))
            .unwrap_or_default();
        if self.emptied() {
            let deletes = raw.filter(|_| !self.result_waits()).map(|n| format!(" Discard Changes deletes its {n}.")).unwrap_or_default();
            return (format!("{name} has no scans left, so there is nothing to save{}.{again}{deletes}", self.way_back()), None);
        }
        if self.result_waits() && !self.dirty() {
            // Only the result waits: there is nothing to save, and Save would not keep it. The
            // decision stays on its card.
            let (what, decides) = self.waiting_result_decision().unwrap_or(("Track Again", "Replace, Keep Both or Reject"));
            return (
                format!("A {what} result is waiting for {name}: closing drops it. Decide on the {what} card ({decides}), or discard the result here."),
                None,
            );
        }
        // While a result waits the red button is Discard Result, which deletes no recording.
        let deletes = if self.result_waits() { "" } else { ", which Discard deletes" };
        let raw = raw.map(|n| format!(", among them {n}{deletes}")).unwrap_or_default();
        (format!("{name} has unsaved changes{raw}.{again} Save them before closing?"), Some(if self.project.path.is_some() || self.project.named { "Save" } else { "Save As…" }))
    }

    /// How many open projects (active or parked) hold a Track Again result waiting for a decision.
    fn waiting_track_again_count(&self) -> usize {
        self.track_again_waits() as usize
            + self
                .tabs
                .iter()
                .enumerate()
                .filter(|(i, t)| *i != self.active_tab && t.track_again.as_ref().is_some_and(|c| c.proposal.is_some()))
                .count()
    }

    /// A parked tab's Check Pass card holds a changed result waiting for a decision.
    fn parked_check_waits(tab: &ProjectTab) -> bool {
        tab.check_pass
            .as_ref()
            .is_some_and(|c| c.proposal.as_ref().is_some_and(|p| p.outcome.changed()))
    }

    /// How many open projects (active or parked) hold any result waiting for a decision.
    fn waiting_result_count(&self) -> usize {
        self.result_waits() as usize
            + self
                .tabs
                .iter()
                .enumerate()
                .filter(|(i, t)| {
                    *i != self.active_tab
                        && (t.track_again.as_ref().is_some_and(|c| c.proposal.is_some()) || Self::parked_check_waits(t))
                })
                .count()
    }

    /// What waits, named for the quit question (the active tab first, then a parked one).
    fn waiting_result_name(&self) -> Option<&'static str> {
        if let Some((what, _)) = self.waiting_result_decision() {
            return Some(what);
        }
        self.tabs
            .iter()
            .enumerate()
            .find(|(i, t)| {
                *i != self.active_tab
                    && (t.track_again.as_ref().is_some_and(|c| c.proposal.is_some()) || Self::parked_check_waits(t))
            })
            .map(|(_, t)| {
                if t.track_again.as_ref().is_some_and(|c| c.proposal.is_some()) {
                    "Track Again"
                } else {
                    "Check Pass"
                }
            })
    }

    /// The quit dialog's question, and its Save All button (`None`: there is nothing to save).
    /// Waiting Track Again results are named in one sentence; Save All is offered only where
    /// there are unsaved changes to save (saving does not keep a result).
    pub fn quit_question(&self) -> (String, Option<&'static str>) {
        // What Save All can save, and what it cannot: a project with no scans left has nothing
        // to save (the close question says the same about it), so it is named instead of queued.
        let labels = self.tab_labels();
        let savable: Vec<&TabLabel> = labels.iter().filter(|t| t.dirty && t.savable).collect();
        let unsaved = self.dirty_without_name();
        let names = savable.iter().map(|t| t.name.as_str()).collect::<Vec<_>>().join(", ");
        let mut message = if savable.is_empty() {
            String::new()
        } else if unsaved.is_empty() {
            format!("Unsaved changes in {names}. Save them before quitting?")
        } else {
            format!(
                "Unsaved changes in {names}. Save All asks where to save {}{}.",
                unsaved.join(", "),
                if unsaved.len() == 1 { ", which was never saved" } else { ", which were never saved" }
            )
        };
        for (i, t) in labels.iter().enumerate() {
            if t.dirty && !t.savable {
                let sentence = format!("{} has no scans left, so there is nothing to save in it{}.", t.name, self.tab_way_back(i));
                message = if message.is_empty() { sentence } else { format!("{message} {sentence}") };
            }
        }
        let waiting = self.waiting_result_count();
        if waiting > 0 {
            let sentence = if waiting == 1 {
                format!("A {} result is waiting: quitting drops it.", self.waiting_result_name().unwrap_or("Track Again"))
            } else if self.waiting_track_again_count() == waiting {
                format!("{waiting} Track Again results are waiting: quitting drops them.")
            } else {
                format!("{waiting} results are waiting: quitting drops them.")
            };
            message = if message.is_empty() { sentence } else { format!("{message} {sentence}") };
        }
        // While a result waits the red button is Discard Result, which deletes no recording: it
        // asks again about what is unsaved, and that question names the recordings.
        if waiting == 0 {
            message += self.quit_raw_note().unwrap_or_default();
        }
        (message, (!savable.is_empty()).then_some("Save All"))
    }

    /// How tab `i`'s emptied project gets its passes back, for the quit question (the close
    /// question's [`Self::way_back`] for the active tab).
    fn tab_way_back(&self, i: usize) -> &'static str {
        let (undo, redo) = if i == self.active_tab {
            (self.history.can_undo(), self.history.can_redo())
        } else {
            (self.tabs[i].history.can_undo(), self.tabs[i].history.can_redo())
        };
        if redo {
            " · Redo brings back what was undone"
        } else if undo {
            " · Undo brings back what was deleted"
        } else {
            ""
        }
    }

    /// An open project (of any tab) whose folder, bundle or recordings lie inside `folder`.
    pub(super) fn open_project_inside(&self, folder: &std::path::Path) -> Option<std::path::PathBuf> {
        let real = |p: &std::path::Path| std::fs::canonicalize(p).unwrap_or_else(|_| p.to_path_buf());
        let folder = real(folder);
        let parked = self.tabs.iter().enumerate().filter(|(i, _)| *i != self.active_tab).map(|(_, t)| &t.project);
        let places = std::iter::once(&self.project).chain(parked).flat_map(|p| [p.path.clone(), p.store.data_dir(), p.staging.clone()]);
        places.flatten().find(|p| real(p) != folder && real(p).starts_with(&folder))
    }

    /// The close dialog's Save: saves the active project and closes the tab once saving has
    /// worked. A named project without a place saves to the default place; one without a name
    /// opens the Save card, and the close waits for it.
    pub fn save_then_close(&mut self) {
        self.close_prompt = None;
        self.pending_close = true;
        match self.project.path.clone() {
            Some(path) => self.save_project(path),
            None if self.project.named => {
                let target = self.default_save_target();
                self.save_project(target);
            }
            None => self.open_tool(Tool::SaveProject),
        }
    }

    /// The close question's "Discard Result": gives up the waiting result (Track Again's or Check
    /// Pass's), then closes the tab if nothing else is unsaved, or asks again about what is.
    /// (Replace, Keep Both and Reject stay on the Track Again card; Use the Result and Reject on
    /// the Check Pass card; this is the card's Reject.)
    pub fn discard_result_and_close_tab(&mut self) {
        if self.track_again_waits() {
            self.reject_tracked();
        }
        if self.check_pass_waits() {
            self.reject_check();
        }
        self.close_prompt = None;
        if self.dirty() {
            self.close_prompt = Some(ClosePrompt::Tab);
        } else {
            self.close_active_tab();
        }
    }

    /// Copies the passes of open tab `i` into the active project, unaligned and with fresh ids,
    /// as Add Project does with a project folder (undoable). The other tab is not changed: its
    /// passes are rebuilt from their keyframes, so the two projects never share a tracker.
    pub fn add_tab_passes(&mut self, i: usize) {
        if i == self.active_tab || i >= self.tabs.len() || self.import_blocked().is_some() {
            return;
        }
        let tab = &self.tabs[i];
        let name = tab.project.name.clone();
        if tab.passes.is_empty() {
            self.say(Tone::Warning, format!("{name} has no passes to add"));
            return;
        }
        // A pass whose capture is still draining would be copied without its last frames, and
        // the tracker lock below would wait for the worker on the UI thread. (Not the parked
        // tab's pending_final: it is cleared only when that tab is shown again.)
        if tab.passes.iter().any(|p| tab.scan_workers.running(p.id) > 0) {
            self.say(Tone::Warning, super::history_ops::STILL_FINISHING);
            return;
        }
        let mut stored = Vec::with_capacity(tab.passes.len());
        for p in &tab.passes {
            let Ok(t) = p.tracker.lock() else {
                self.say(Tone::Error, "A pass's tracker is unavailable");
                return;
            };
            let (keyframes, places) = crate::project::tracker_frames(&t);
            // What the scan worker left when it ended: the parked tab takes it when it is shown again.
            let (mut meta, mut rgb_keyframes) = (p.meta.clone(), p.rgb_keyframes.clone());
            meta.world_start_keyframe_id = meta.world_start_keyframe_id.max(t.world_start_keyframe_id());
            let left = p.meta.capture.as_ref().and_then(|c| c.lock().ok()).and_then(|l| Some((l.pictures_before, l.left.clone()?)));
            if let Some((before, left)) = left {
                left.give(before, &mut rgb_keyframes, &mut meta);
            }
            stored.push(crate::project::StoredPass {
                id: p.id,
                name: p.name.clone(),
                frames: p.frames,
                visible: true,
                meta,
                keyframes,
                places,
                surface: p.surface.clone(),
                edit: p.edit.clone(),
                rgb_keyframes,
                mask: crate::isolation::cached(&p.mask),
                markers: p.markers.clone(),
            });
        }
        let mut missing: Vec<String> = tab.project.unread.passes.iter().map(|r| r.name.clone()).collect();
        missing.extend(crate::app::unread::incomplete(stored.iter()));
        if !missing.is_empty() {
            self.say(Tone::Error, format!("Not added: {name} was opened without {}. Open it again first", missing.join(", ")));
            return;
        }
        let label = name.clone();
        self.spawn_undoable(&format!("Adding the passes of {label}"), &format!("Add Passes of {label}"), move || {
            let passes = crate::imports::prepare_added(&name, stored);
            JobResult::AddedProject { name, passes, notice: None }
        });
    }

    /// Projects with unsaved changes that have no name and something to save: Save All opens the
    /// Save card for each of them in turn (a named one saves to the default place directly).
    pub fn dirty_without_name(&self) -> Vec<String> {
        self.tab_labels().into_iter().filter(|t| t.dirty && t.path.is_none() && !t.named && t.savable).map(|t| t.name).collect()
    }

    /// Why the quit dialog's Save All cannot start now (it switches between tabs).
    pub fn save_all_blocked(&self) -> Option<&'static str> {
        self.tabs_blocked()
    }

    /// Windows asked to close the app (an installer or a logoff) while an operation runs
    /// (`session_close::Response::TellOperationRuns`): the user quits when it is done. The note
    /// goes with the operation's label in the status line while it runs (`ui_shell::status_text`)
    /// and with the last message of the frame it ends in ([`Self::session_note`]); a plain status
    /// message would be hidden by the label and then replaced by the result (Windows check
    /// 2026-12-04). A cancelled logoff drops it ([`Self::drop_session_note`]).
    pub fn tell_close_waits_for_operation(&mut self) {
        let Some(label) = self.busy.clone() else {
            self.say(Tone::Warning, "Windows asked to close ScanCraft · quit now or save first");
            return;
        };
        self.session_note = Some(self.session_note_for(&label));
    }

    /// Closes a Quit question that has nothing left to ask: every project was saved while it was
    /// open (a background save; it then read "Unsaved changes in . …") and no result waits. True
    /// when it closed it.
    pub fn drop_stale_quit_prompt(&mut self) -> bool {
        let stale = matches!(self.close_prompt, Some(super::ClosePrompt::Quit)) && !self.any_dirty() && !self.any_result_waits();
        if stale {
            self.close_prompt = None;
        }
        stale
    }

    /// The quit dialog's Save All: saves every project with unsaved changes, one after another
    /// (each in its own tab), then closes the window. A project that was never saved is asked
    /// where to save it (Save As…). Stops at the first failure or cancelled question.
    pub fn save_all_then_quit(&mut self) {
        // (The quit dialog shows Save All disabled with this reason; the window's close button
        // can open it over the lock or conflict question.)
        if let Some(why) = self.save_all_blocked() {
            self.say(Tone::Warning, format!("Save All cannot start: {}", why.to_lowercase()));
            return;
        }
        self.close_prompt = None;
        // Only what a save would write: an emptied project (no scans left) stays out and is
        // named in the question instead.
        let queue: std::collections::VecDeque<usize> = self.tab_labels().iter().enumerate().filter(|(_, t)| t.dirty && t.savable).map(|(i, _)| i).collect();
        self.save_all_queue = Some(queue);
        self.save_next_for_quit();
    }

    /// The quit question's "Quit Without Saving": close the window, after any running capture has
    /// been ended through its normal stop path (the main loop's `close_when_idle`). Never closes
    /// the window straight away: dropping a streaming capture would wedge the scanner's media
    /// server (HANDOFF §3).
    pub fn quit_without_saving(&mut self) {
        self.close_prompt = None;
        self.confirm_quit();
    }

    /// The quit question's "Discard Result": gives up every waiting result (the active tab's and
    /// the parked tabs', Track Again's and Check Pass's), then quits if nothing else is unsaved,
    /// or asks again about what is.
    pub fn discard_results_and_quit(&mut self) {
        if self.track_again_waits() {
            self.reject_tracked();
        }
        if self.check_pass_waits() {
            self.reject_check();
        }
        for (i, tab) in self.tabs.iter_mut().enumerate() {
            if i != self.active_tab {
                if tab.track_again.as_ref().is_some_and(|c| c.proposal.is_some()) {
                    tab.track_again = None;
                }
                if Self::parked_check_waits(tab) {
                    tab.check_pass = None;
                }
            }
        }
        self.close_prompt = None;
        if self.any_dirty() {
            self.close_prompt = Some(ClosePrompt::Quit);
        } else {
            self.quit_without_saving();
        }
    }

    /// Closes the window once a capture (if any) has stopped. The quit is confirmed (the close
    /// goes ahead without another check) at once only when no capture runs: a capture that is
    /// still running adds to its project when it stops. If that project already had unsaved
    /// changes, the user's choice covers what the capture adds and the quit is confirmed after
    /// the stop ([`Self::capture_stopped_for_quit`]); if it counted as saved (Continue on a saved
    /// project, while only other tabs were unsaved), the close is checked again then and asks.
    fn confirm_quit(&mut self) {
        let idle = self.capture == super::Capture::Idle;
        self.quit_confirmed = idle;
        self.quit_after_stop = !idle && self.dirty();
        self.close_window = true;
    }

    /// The main loop's close-when-idle: the capture has stopped and the window is about to be
    /// closed. Confirms a quit chosen while the capture ran on a project that already had unsaved
    /// changes ([`Self::confirm_quit`]); any other close is checked again.
    pub fn capture_stopped_for_quit(&mut self) {
        if std::mem::take(&mut self.quit_after_stop) && self.capture == super::Capture::Idle {
            self.quit_confirmed = true;
        }
    }

    /// Ends a Save All that is waiting (for the Save card or the next tab): the user did
    /// something else — opened, added, switched or closed a tab — so the quit is off. It says
    /// nothing and the tabs stay as they are.
    pub(super) fn end_save_all(&mut self) {
        if self.save_all_queue.take().is_some() {
            self.quit_confirmed = false;
        }
    }

    /// Saves the next project of the Save All queue, or quits when none is left. A project that
    /// was asked to open meanwhile (a double-click, a drop) stops the quit: it opens instead, and
    /// the user quits again when ready.
    pub(super) fn save_next_for_quit(&mut self) {
        loop {
            let Some(queue) = self.save_all_queue.as_mut() else { return };
            let Some(i) = queue.pop_front() else {
                self.save_all_queue = None;
                // The window closes by itself only while nothing unsaved is left in any tab,
                // whatever led here: ask again about what is still unsaved.
                if self.any_dirty() {
                    self.close_prompt = Some(ClosePrompt::Quit);
                    return;
                }
                if !self.pending_open.is_empty() {
                    self.quit_confirmed = false;
                    self.say(Tone::Warning, "Saved everything; not quitting, since a project was opened meanwhile");
                    return;
                }
                // Saving does not keep a waiting result: ask again instead of quitting and
                // dropping it.
                if self.any_result_waits() {
                    self.close_prompt = Some(ClosePrompt::Quit);
                    return;
                }
                self.confirm_quit();
                return;
            };
            // A tab that is clean now or has nothing left to save is skipped: it may have changed
            // since it was queued.
            if self.tab_labels().get(i).map_or(true, |t| !t.dirty || !t.savable) {
                continue;
            }
            // Never save another tab in its place.
            if !self.show_tab(i) {
                let why = self.tabs_held().unwrap_or("the tab is gone");
                self.save_all_queue = None;
                self.quit_confirmed = false;
                self.say(Tone::Error, format!("Save All stopped: could not switch to the next project ({why})"));
                return;
            }
            match self.project.path.clone() {
                Some(path) => self.save_project(path),
                None if self.project.named => {
                    let target = self.default_save_target();
                    self.save_project(target);
                }
                // Never saved and without a name: the Save card asks (the queue stays as it is; the
                // save that follows carries on with it).
                None => self.open_tool(Tool::SaveProject),
            }
            return;
        }
    }

    /// What Quit Without Saving deletes of the open projects' raw recordings, for the question.
    pub fn quit_raw_note(&self) -> Option<&'static str> {
        let holds = |p: &ProjectInfo| p.raw_not_in_bundle || p.staging.as_deref().is_some_and(crate::app::staging_holds_raw);
        let parked = self.tabs.iter().enumerate().any(|(i, t)| i != self.active_tab && holds(&t.project));
        (holds(&self.project) || parked).then_some(" Quit Without Saving deletes raw scan recordings that are in no saved project.")
    }

    /// Whether any open project has unsaved changes.
    pub fn any_dirty(&self) -> bool {
        self.tab_labels().iter().any(|t| t.dirty)
    }

    /// Whether any tab (active or parked) holds a Track Again result waiting for a decision.
    pub fn any_track_again_waits(&self) -> bool {
        self.track_again_waits()
            || self
                .tabs
                .iter()
                .enumerate()
                .any(|(i, t)| i != self.active_tab && t.track_again.as_ref().is_some_and(|c| c.proposal.is_some()))
    }

    /// Whether any tab (active or parked) holds any result waiting for a decision.
    pub fn any_result_waits(&self) -> bool {
        self.any_track_again_waits()
            || self.check_pass_waits()
            || self
                .tabs
                .iter()
                .enumerate()
                .any(|(i, t)| i != self.active_tab && Self::parked_check_waits(t))
    }

    /// Names of the projects with unsaved changes.
    #[cfg(test)]
    pub fn dirty_names(&self) -> Vec<String> {
        self.tab_labels().into_iter().filter(|t| t.dirty).map(|t| t.name).collect()
    }
}
