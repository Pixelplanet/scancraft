//! The Settings window's state and logic (`docs/open-issues.md` 4.17): one stored value per
//! setting in `storage::Prefs`, shared with the cards that offer the same setting.
//!
//! Rules implemented here (the window itself is `ui_settings.rs`):
//! - a changed setting takes effect at once and is stored at once (`save_prefs` after every
//!   change); a default set here is never overwritten by a single save or export elsewhere;
//! - every setting can be reset to its default, and the Reset is shown only while the value
//!   differs from the default ([`SettingKey::is_default`]);
//! - a folder setting never moves or deletes files: a folder that does not exist is offered to
//!   be created, a folder that cannot be written is refused and the old one kept;
//! - while a scan or a job runs, the settings that would disturb it are disabled with the
//!   reason ([`ScanCraftApp::setting_blocked`]).

use std::path::{Path, PathBuf};

use scancraft_io::bundle::{BundleContents, Item};

use crate::app::{Capture, ScanCraftApp, Tone};
use crate::model::ExportFormat;
use crate::storage::{same_path, LoadReport};

/// The sections of the Settings window, in the order they are listed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsSection {
    Projects,
    Scanning,
    Export,
    AiModels,
}

impl SettingsSection {
    pub const ALL: [SettingsSection; 4] = [SettingsSection::Projects, SettingsSection::Scanning, SettingsSection::Export, SettingsSection::AiModels];

    pub fn label(self) -> &'static str {
        match self {
            SettingsSection::Projects => "Projects",
            SettingsSection::Scanning => "Scanning",
            SettingsSection::Export => "Export",
            SettingsSection::AiModels => "AI models",
        }
    }

    pub fn from_name(name: &str) -> Option<SettingsSection> {
        SettingsSection::ALL.into_iter().find(|s| s.label().eq_ignore_ascii_case(name.trim()))
    }
}

/// A setting of the window, for the Reset rule and the scripted steps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingKey {
    ProjectFolder,
    ProjectForm,
    BundleContents,
    UnpackFolder,
    RecordRaw,
    ScannerIp,
    MarkerCandidates,
    MarkerMapFolder,
    ExportFolder,
    ExportFormat,
}

impl SettingKey {
    pub const ALL: [SettingKey; 10] = [
        SettingKey::ProjectFolder,
        SettingKey::ProjectForm,
        SettingKey::BundleContents,
        SettingKey::UnpackFolder,
        SettingKey::RecordRaw,
        SettingKey::ScannerIp,
        SettingKey::MarkerCandidates,
        SettingKey::MarkerMapFolder,
        SettingKey::ExportFolder,
        SettingKey::ExportFormat,
    ];

    pub fn label(self) -> &'static str {
        match self {
            SettingKey::ProjectFolder => "Default project folder",
            SettingKey::ProjectForm => "Default form",
            SettingKey::BundleContents => "Bundle contents",
            SettingKey::UnpackFolder => "Unpack folder",
            SettingKey::RecordRaw => "Record raw streams",
            SettingKey::ScannerIp => "Scanner address",
            SettingKey::MarkerCandidates => "Show marker candidates",
            SettingKey::MarkerMapFolder => "Marker map library",
            SettingKey::ExportFolder => "Default export folder",
            SettingKey::ExportFormat => "Default export format",
        }
    }

    pub fn section(self) -> SettingsSection {
        match self {
            SettingKey::ProjectFolder | SettingKey::ProjectForm | SettingKey::BundleContents | SettingKey::UnpackFolder | SettingKey::RecordRaw => SettingsSection::Projects,
            SettingKey::ScannerIp | SettingKey::MarkerCandidates | SettingKey::MarkerMapFolder => SettingsSection::Scanning,
            SettingKey::ExportFolder | SettingKey::ExportFormat => SettingsSection::Export,
        }
    }

    pub fn from_name(name: &str) -> Option<SettingKey> {
        let name = name.trim().to_ascii_lowercase().replace([' ', '-'], "_");
        SettingKey::ALL.into_iter().find(|k| {
            let label = k.label().to_ascii_lowercase().replace(' ', "_");
            label == name
                || match k {
                    SettingKey::ProjectFolder => name == "project_folder" || name == "default_project_folder",
                    SettingKey::ProjectForm => name == "project_form" || name == "default_form" || name == "form",
                    SettingKey::BundleContents => name == "bundle_contents",
                    SettingKey::UnpackFolder => name == "unpack_folder" || name == "work_root",
                    SettingKey::RecordRaw => name == "record_raw",
                    SettingKey::ScannerIp => name == "scanner_ip" || name == "ip",
                    SettingKey::MarkerCandidates => name == "marker_candidates" || name == "candidates",
                    SettingKey::MarkerMapFolder => name == "marker_map_folder" || name == "marker_map_dir",
                    SettingKey::ExportFolder => name == "export_folder",
                    SettingKey::ExportFormat => name == "export_format",
                }
        })
    }

    /// Whether the setting holds its default: the Reset is shown only when it does not.
    pub fn is_default(self, app: &ScanCraftApp) -> bool {
        match self {
            SettingKey::ProjectFolder => app.prefs.default_project_folder.is_none(),
            SettingKey::ProjectForm => app.prefs.default_project_bundle.is_none(),
            SettingKey::BundleContents => app.prefs.bundle_contents == BundleContents::default(),
            SettingKey::UnpackFolder => app.prefs.work_root.is_none(),
            SettingKey::RecordRaw => app.prefs.record_raw,
            SettingKey::ScannerIp => app.prefs.scanner_ip.is_empty(),
            SettingKey::MarkerCandidates => !app.prefs.show_marker_candidates,
            SettingKey::MarkerMapFolder => app.prefs.marker_map_dir.is_none(),
            SettingKey::ExportFolder => app.prefs.export_folder.is_none(),
            SettingKey::ExportFormat => app.prefs.export_format.is_none(),
        }
    }

    /// Back to the default, stored at once. Never moves or deletes files.
    pub fn reset(self, app: &mut ScanCraftApp) {
        match self {
            SettingKey::ProjectFolder => app.prefs.default_project_folder = None,
            SettingKey::ProjectForm => app.prefs.default_project_bundle = None,
            SettingKey::BundleContents => app.prefs.bundle_contents = BundleContents::default(),
            SettingKey::UnpackFolder => app.prefs.reset_work_root(),
            SettingKey::RecordRaw => app.prefs.record_raw = true,
            SettingKey::ScannerIp => app.prefs.scanner_ip = String::new(),
            SettingKey::MarkerCandidates => {
                app.prefs.show_marker_candidates = false;
            }
            SettingKey::MarkerMapFolder => {
                app.prefs.marker_map_dir = None;
                app.reload_marker_library();
            }
            SettingKey::ExportFolder => app.prefs.export_folder = None,
            SettingKey::ExportFormat => {
                app.prefs.export_format = None;
                app.refresh_export_defaults();
            }
        }
        app.save_prefs();
        app.sync_folder_edits();
    }
}

/// A folder setting of the window (the four with a Choose… button).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FolderSetting {
    ProjectFolder,
    UnpackFolder,
    MarkerMapFolder,
    ExportFolder,
}

impl FolderSetting {
    pub const ALL: [FolderSetting; 4] = [FolderSetting::ProjectFolder, FolderSetting::UnpackFolder, FolderSetting::MarkerMapFolder, FolderSetting::ExportFolder];

    pub fn index(self) -> usize {
        match self {
            FolderSetting::ProjectFolder => 0,
            FolderSetting::UnpackFolder => 1,
            FolderSetting::MarkerMapFolder => 2,
            FolderSetting::ExportFolder => 3,
        }
    }

    pub fn key(self) -> SettingKey {
        match self {
            FolderSetting::ProjectFolder => SettingKey::ProjectFolder,
            FolderSetting::UnpackFolder => SettingKey::UnpackFolder,
            FolderSetting::MarkerMapFolder => SettingKey::MarkerMapFolder,
            FolderSetting::ExportFolder => SettingKey::ExportFolder,
        }
    }

    pub fn label(self) -> &'static str {
        self.key().label()
    }
}

/// The measured rects of the window's last drawn frame (the layout tests read them).
#[derive(Debug, Clone, Copy)]
pub struct SettingsLayout {
    pub window: eframe::egui::Rect,
    /// The section list on the left.
    pub nav: eframe::egui::Rect,
    /// The settings column on the right (its viewport).
    pub content: eframe::egui::Rect,
    /// The whole scrolled content (taller than the viewport when it scrolls).
    pub scroll_content: eframe::egui::Rect,
    /// The footer with the Close button.
    pub footer: eframe::egui::Rect,
}

impl Default for SettingsLayout {
    fn default() -> Self {
        let zero = eframe::egui::Rect::from_min_size(eframe::egui::Pos2::ZERO, eframe::egui::Vec2::ZERO);
        SettingsLayout { window: zero, nav: zero, content: zero, scroll_content: zero, footer: zero }
    }
}

/// The Settings window's state in the app.
#[derive(Debug, Default)]
pub struct SettingsWindowState {
    pub open: bool,
    pub section: SettingsSection,
    /// What is typed into each folder field (not committed until Enter, a lost keyboard or a
    /// chosen folder). Indexed by [`FolderSetting::index`].
    pub folder_text: [String; 4],
    /// The text each folder field was last synced from the setting with: a field whose text still
    /// equals this follows the setting (Reset, another instance's merged save); a typed text
    /// stays until it is committed.
    pub folder_synced: [String; 4],
    /// A folder that does not exist yet, waiting for the Create / Cancel answer.
    pub pending_create: Option<(FolderSetting, PathBuf)>,
    /// The measured rects of the last drawn frame.
    pub layout: Option<SettingsLayout>,
}

impl Default for SettingsSection {
    fn default() -> Self {
        SettingsSection::Projects
    }
}

/// The stable name of an export format in `settings.json`.
pub fn export_format_name(format: ExportFormat) -> &'static str {
    match format {
        ExportFormat::PlyCloud => "ply_cloud",
        ExportFormat::PlyMesh => "ply_mesh",
        ExportFormat::ObjMesh => "obj_mesh",
        ExportFormat::StlMesh => "stl_mesh",
    }
}

/// The export format a stored name means; an unknown name means automatic (as no default).
pub fn export_format_from_name(name: &str) -> Option<ExportFormat> {
    ExportFormat::ALL.into_iter().find(|f| export_format_name(*f) == name.trim())
}

/// Opens `dir` in the system's file browser (Explorer on Windows). Creates nothing.
pub fn open_in_file_browser(dir: &Path) -> Result<(), String> {
    if !dir.is_dir() {
        return Err(format!("{} does not exist yet", dir.display()));
    }
    #[cfg(windows)]
    let mut command = {
        let mut c = std::process::Command::new("explorer");
        c.arg(dir);
        c
    };
    #[cfg(not(windows))]
    let mut command = {
        let mut c = std::process::Command::new("xdg-open");
        c.arg(dir);
        c
    };
    command.spawn().map(|_| ()).map_err(|e| format!("{} cannot be opened: {e}", dir.display()))
}

impl ScanCraftApp {
    /// Opens the Settings window on `section` (the gear button, the menu, Ctrl+comma).
    pub fn open_settings(&mut self, section: SettingsSection) {
        self.settings_window.open = true;
        self.settings_window.section = section;
        self.settings_window.pending_create = None;
        self.sync_folder_edits();
        if section == SettingsSection::AiModels {
            self.refresh_ai_status();
        }
    }

    pub fn close_settings(&mut self) {
        self.settings_window.open = false;
        self.settings_window.pending_create = None;
    }

    /// The scanner address both the Connect card and the Settings window read and write: one
    /// value, stored at once.
    pub fn set_scanner_ip(&mut self, text: &str) {
        let text = text.trim().to_string();
        if self.prefs.scanner_ip != text {
            self.prefs.scanner_ip = text;
            self.save_prefs();
        }
    }

    /// The default export format set in Settings (`None`: automatic, as before).
    pub fn export_format_default(&self) -> Option<ExportFormat> {
        self.prefs.export_format.as_deref().and_then(export_format_from_name)
    }

    /// Sets the default export format (`None`: automatic again). A format chosen for one export
    /// in the Export card never comes here, so it never replaces this default.
    pub fn set_export_format_default(&mut self, format: Option<ExportFormat>) {
        let name = format.map(export_format_name).map(str::to_string);
        if self.prefs.export_format != name {
            self.prefs.export_format = name;
            self.save_prefs();
            self.refresh_export_defaults();
        }
    }

    /// What a bundle holds, one item (the same value the Save card's checkboxes write).
    pub fn set_bundle_item(&mut self, item: Item, on: bool) {
        if self.prefs.bundle_contents.includes(item) != on {
            self.prefs.bundle_contents.set(item, on);
            self.save_prefs();
        }
    }

    /// Record the raw streams of real scanners (the same value the Save card's checkbox writes).
    pub fn set_record_raw(&mut self, on: bool) {
        if let Some(why) = self.setting_blocked(SettingKey::RecordRaw) {
            self.say(Tone::Warning, why.to_string());
            return;
        }
        if self.prefs.record_raw != on {
            self.prefs.record_raw = on;
            self.save_prefs();
        }
    }

    /// Why a setting is disabled right now (`None`: it can be changed). Only the settings that
    /// would disturb a running scan or job are disabled.
    pub fn setting_blocked(&self, key: SettingKey) -> Option<&'static str> {
        match key {
            // The recording of a capture is set up when it starts; changing this mid-capture
            // would leave its passes recorded inconsistently.
            SettingKey::RecordRaw if self.capture != Capture::Idle => Some("Stop the capture first: the recording of a running capture is already set up"),
            // A running save or job works with the working folders it started with.
            SettingKey::UnpackFolder if self.busy.is_some() => Some("Wait until the job ends"),
            // The capture refines into the library it started with.
            SettingKey::MarkerMapFolder if self.marker_maps.capturing() => Some("Stop the marker map capture first"),
            _ => None,
        }
    }

    /// The stored value of a folder setting (`None`: not set, the effective value is used).
    pub fn folder_stored(&self, kind: FolderSetting) -> Option<PathBuf> {
        match kind {
            FolderSetting::ProjectFolder => self.prefs.default_project_folder.clone(),
            FolderSetting::UnpackFolder => self.prefs.work_root.clone(),
            FolderSetting::MarkerMapFolder => self.prefs.marker_map_dir.clone(),
            FolderSetting::ExportFolder => self.prefs.export_folder.clone(),
        }
    }

    /// The folder the setting uses right now (the stored one, else what the app falls back to).
    pub fn folder_effective(&self, kind: FolderSetting) -> PathBuf {
        match self.folder_stored(kind) {
            Some(p) if !p.as_os_str().is_empty() => p,
            _ => match kind {
                FolderSetting::ProjectFolder => self.prefs.default_save_folder(),
                FolderSetting::UnpackFolder => self.prefs.work_root(),
                FolderSetting::MarkerMapFolder => self.default_marker_map_dir.clone(),
                FolderSetting::ExportFolder => self.export_dir(),
            },
        }
    }

    /// The text a folder field shows when it follows the setting.
    pub fn folder_text_value(&self, kind: FolderSetting) -> String {
        self.folder_effective(kind).display().to_string()
    }

    /// Brings the folder fields' texts in line with the settings (after a change, a Reset or on
    /// open). A field the user has typed into since the last sync is left alone.
    pub fn sync_folder_edits(&mut self) {
        for kind in FolderSetting::ALL {
            let i = kind.index();
            if self.settings_window.folder_text[i] == self.settings_window.folder_synced[i] {
                let text = self.folder_text_value(kind);
                self.settings_window.folder_text[i] = text.clone();
                self.settings_window.folder_synced[i] = text;
            }
        }
    }

    /// Brings one folder field's text in line with its setting, whether or not it was typed
    /// into (after a commit, a refusal or a cancelled create offer).
    pub fn sync_folder_edit(&mut self, kind: FolderSetting) {
        let i = kind.index();
        let text = self.folder_text_value(kind);
        self.settings_window.folder_text[i] = text.clone();
        self.settings_window.folder_synced[i] = text;
    }

    /// Types into a folder field (the buffer only; committed by [`ScanCraftApp::apply_folder_edit`]).
    pub fn set_folder_edit(&mut self, kind: FolderSetting, text: &str) {
        self.settings_window.folder_text[kind.index()] = text.to_string();
    }

    /// Commits a folder field's text: validates it and applies it, or offers to create a folder
    /// that does not exist yet (the window asks, [`ScanCraftApp::confirm_create_folder`]).
    pub fn apply_folder_edit(&mut self, kind: FolderSetting) {
        let text = self.settings_window.folder_text[kind.index()].clone();
        self.apply_folder_path(kind, &text);
    }

    /// Applies a folder setting to `raw` (a typed text or a chosen folder). Never moves or
    /// deletes files; a folder that cannot be written is refused and the old one kept. A new
    /// apply supersedes an unanswered create offer.
    pub fn apply_folder_path(&mut self, kind: FolderSetting, raw: &str) {
        self.settings_window.pending_create = None;
        if let Some(why) = self.setting_blocked(kind.key()) {
            self.say(Tone::Warning, why.to_string());
            self.sync_folder_edit(kind);
            return;
        }
        let text = raw.trim().trim_matches('"').trim();
        if text.is_empty() {
            self.say(Tone::Warning, "Enter the full path of the folder, from the drive up".to_string());
            self.sync_folder_edit(kind);
            return;
        }
        let path = PathBuf::from(text);
        if !path.is_absolute() {
            self.say(Tone::Warning, "Enter the full path of the folder, from the drive up".to_string());
            self.sync_folder_edit(kind);
            return;
        }
        if path.is_file() {
            self.say(Tone::Warning, format!("{} is a file: choose a folder", path.display()));
            self.sync_folder_edit(kind);
            return;
        }
        // Typing back what is used anyway sets nothing new (the setting stays unset).
        if same_path(&path, &self.folder_effective(kind)) {
            // Typing back what is used anyway sets nothing new (the setting stays unset).
            self.sync_folder_edit(kind);
            return;
        }
        if !path.exists() {
            // Offered to be created; nothing is written before the answer.
            self.settings_window.pending_create = Some((kind, path));
            return;
        }
        self.commit_folder(kind, path);
    }

    /// The create answer: creates the offered folder and applies it, or says why not.
    pub fn confirm_create_folder(&mut self) {
        let Some((kind, path)) = self.settings_window.pending_create.take() else { return };
        if let Err(e) = crate::storage::create_folder(&path) {
            self.say(Tone::Error, format!("Not changed: {e}"));
            self.sync_folder_edit(kind);
            return;
        }
        self.commit_folder(kind, path);
    }

    pub fn cancel_create_folder(&mut self) {
        if let Some((kind, _)) = self.settings_window.pending_create.take() {
            self.say(Tone::Normal, "Not changed".to_string());
            self.sync_folder_edit(kind);
        }
    }

    /// Applies an existing, writable folder to the setting and stores it at once.
    fn commit_folder(&mut self, kind: FolderSetting, path: PathBuf) {
        if let Err(e) = crate::storage::folder_writable(&path) {
            self.say(Tone::Error, format!("Not changed: {e}"));
            self.sync_folder_edit(kind);
            return;
        }
        match kind {
            FolderSetting::ProjectFolder => self.prefs.default_project_folder = Some(path.clone()),
            // Open bundles keep their working folders under the old root; the new root applies
            // to the next bundle opened.
            FolderSetting::UnpackFolder => self.prefs.set_work_root(path.clone()),
            FolderSetting::MarkerMapFolder => {
                self.prefs.marker_map_dir = Some(path.clone());
                self.reload_marker_library();
            }
            FolderSetting::ExportFolder => self.prefs.export_folder = Some(path.clone()),
        }
        self.save_prefs();
        self.sync_folder_edit(kind);
        self.say(Tone::Success, format!("{} changed to {}", kind.label(), path.display()));
    }

    /// Reads the marker map library of the current folder again: a changed folder shows its maps
    /// at once. Maps an opened project brought along stay listed; the chosen map stays chosen
    /// only when the new folder has it.
    pub fn reload_marker_library(&mut self) {
        let dir = self.folder_effective(FolderSetting::MarkerMapFolder);
        let chosen = self.marker_maps.chosen.clone();
        if same_path(&dir, &self.marker_maps.dir) {
            self.marker_maps.reload();
        } else {
            self.marker_maps = crate::app::marker_map_ops::MarkerMaps::open(dir);
            self.know_project_marker_maps();
        }
        if let Some(id) = chosen {
            self.choose_marker_map(Some(id));
        }
    }

    /// Takes the settings file's load report after start: the baseline for the merging save and
    /// the one message about a damaged file that was set aside.
    pub fn apply_prefs_loaded(&mut self, report: LoadReport) {
        self.prefs_baseline = self.prefs.clone();
        if let LoadReport::SetAside(aside) = report {
            match aside {
                Some(path) => {
                    self.prefs_note = Some(format!("The settings file could not be read; it was set aside as {} and the defaults are used", path.display()))
                }
                None => self.prefs_note = Some("The settings file could not be read and could not be set aside: move it away, then change a setting again".to_string()),
            }
        }
        // The marker map library follows the loaded folder.
        self.reload_marker_library();
        self.sync_folder_edits();
    }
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
        let dir = std::env::temp_dir().join(format!("scancraft-settings-test-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        app.prefs_path = Some(dir.join("settings.json"));
        // Test builds give every app its own working-folder root (app.rs); these tests judge the
        // settings themselves, so the root starts unset like in a real app.
        app.prefs.work_root = None;
        app.prefs.past_work_roots.clear();
        app.prefs_baseline = app.prefs.clone();
        app
    }

    fn temp_dir(name: &str) -> PathBuf {
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("scancraft-settings-{name}-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn every_setting_resets_to_its_default_and_the_reset_shows_only_when_it_differs() {
        let mut app = app();
        for key in SettingKey::ALL {
            assert!(key.is_default(&app), "{} starts at its default", key.label());
        }
        // Change each setting away from its default; the Reset shows; reset; it is hidden again.
        app.prefs.default_project_folder = Some(temp_dir("pf"));
        app.prefs.default_project_bundle = Some(true);
        app.prefs.bundle_contents.set(Item::RawRecordings, !app.prefs.bundle_contents.includes(Item::RawRecordings));
        app.prefs.work_root = Some(temp_dir("wr"));
        app.prefs.record_raw = false;
        app.prefs.scanner_ip = "192.168.1.20".into();
        app.prefs.show_marker_candidates = true;
        app.prefs.marker_map_dir = Some(temp_dir("mm"));
        app.prefs.export_folder = Some(temp_dir("ef"));
        app.prefs.export_format = Some("stl_mesh".into());
        for key in SettingKey::ALL {
            assert!(!key.is_default(&app), "{} differs now", key.label());
        }
        for key in SettingKey::ALL {
            key.reset(&mut app);
            assert!(key.is_default(&app), "{} is back at its default", key.label());
        }
        assert!(app.prefs.work_root.is_none() && app.prefs.record_raw && app.prefs.scanner_ip.is_empty());
        assert!(!app.prefs.show_marker_candidates && app.prefs.export_format.is_none());
        // The resets were stored at once.
        let on_disk = crate::storage::Prefs::load(app.prefs_path.as_ref().unwrap());
        assert_eq!(on_disk, app.prefs, "every reset reached settings.json");
    }

    #[test]
    fn a_folder_setting_never_moves_files_and_refuses_what_cannot_be_written() {
        let mut app = app();
        let dir = temp_dir("folders");
        let old = dir.join("old");
        let new = dir.join("new");
        std::fs::create_dir_all(&old).unwrap();
        std::fs::create_dir_all(&new).unwrap();
        std::fs::write(old.join("keep.txt"), b"x").unwrap();
        app.prefs.default_project_folder = Some(old.clone());
        // A folder that does not exist is offered to be created, not created behind the back.
        let missing = dir.join("missing");
        app.apply_folder_path(FolderSetting::ProjectFolder, &missing.display().to_string());
        assert_eq!(app.settings_window.pending_create, Some((FolderSetting::ProjectFolder, missing.clone())));
        assert!(!missing.exists(), "nothing is created before the answer");
        app.cancel_create_folder();
        assert_eq!(app.prefs.default_project_folder.as_deref(), Some(old.as_path()), "Cancel keeps the old folder");
        // Create answers: the folder is created and applied.
        app.apply_folder_path(FolderSetting::ProjectFolder, &missing.display().to_string());
        app.confirm_create_folder();
        assert!(missing.is_dir());
        assert_eq!(app.prefs.default_project_folder.as_deref(), Some(missing.as_path()));
        // A file is refused; a relative path is refused; the old value stays.
        let file = dir.join("a.txt");
        std::fs::write(&file, b"x").unwrap();
        app.apply_folder_path(FolderSetting::ProjectFolder, &file.display().to_string());
        assert_eq!(app.prefs.default_project_folder.as_deref(), Some(missing.as_path()), "a file is refused");
        app.apply_folder_path(FolderSetting::ProjectFolder, "relative/dir");
        assert_eq!(app.prefs.default_project_folder.as_deref(), Some(missing.as_path()), "a relative path is refused");
        // Applying another existing folder moves nothing: the old folder and its file stay.
        app.apply_folder_path(FolderSetting::ProjectFolder, &new.display().to_string());
        assert_eq!(app.prefs.default_project_folder.as_deref(), Some(new.as_path()));
        assert!(old.join("keep.txt").is_file(), "the old folder is untouched");
        assert!(missing.is_dir(), "the previous folder is not deleted");
        // The change was stored at once.
        let on_disk = crate::storage::Prefs::load(app.prefs_path.as_ref().unwrap());
        assert_eq!(on_disk.default_project_folder.as_deref(), Some(new.as_path()));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_changed_marker_map_folder_shows_its_maps_at_once() {
        let mut app = app();
        let a = temp_dir("maps-a");
        let b = temp_dir("maps-b");
        // Two libraries with one map each (a stored map file written by the library itself).
        let map_a = scancraft_markers::StoredMarkerMap::from_markers(
            "A",
            scancraft_markers::MapOrigin::Imported { file: "a.mkf".into() },
            (0..6).map(|i| (glam::Vec3::new(i as f32 * 10.0, 0.0, 0.0), 6.0)),
        );
        let map_b = scancraft_markers::StoredMarkerMap::from_markers(
            "B",
            scancraft_markers::MapOrigin::Imported { file: "b.mkf".into() },
            (0..6).map(|i| (glam::Vec3::new(i as f32 * 10.0, 5.0, 0.0), 6.0)),
        );
        map_a.save_in(&a).unwrap();
        map_b.save_in(&b).unwrap();
        app.apply_folder_path(FolderSetting::MarkerMapFolder, &a.display().to_string());
        assert_eq!(app.marker_maps.maps.len(), 1);
        assert_eq!(app.marker_maps.maps[0].name, "A");
        app.choose_marker_map(Some(app.marker_maps.maps[0].id.clone()));
        // Changing the folder shows the new folder's maps at once; the chosen map is gone with it.
        app.apply_folder_path(FolderSetting::MarkerMapFolder, &b.display().to_string());
        assert_eq!(app.marker_maps.maps.len(), 1, "the new folder's maps: {:?}", app.marker_maps.maps.iter().map(|m| &m.name).collect::<Vec<_>>());
        assert_eq!(app.marker_maps.maps[0].name, "B");
        assert!(app.marker_maps.chosen.is_none(), "the old folder's map is not chosen any more");
        // Reset returns to the default folder.
        SettingKey::MarkerMapFolder.reset(&mut app);
        assert!(app.prefs.marker_map_dir.is_none());
        assert!(same_path(&app.marker_maps.dir, &app.default_marker_map_dir));
        let _ = std::fs::remove_dir_all(&a);
        let _ = std::fs::remove_dir_all(&b);
    }

    #[test]
    fn the_settings_that_would_disturb_a_running_scan_or_job_are_disabled_with_the_reason() {
        let mut app = app();
        assert_eq!(app.setting_blocked(SettingKey::RecordRaw), None);
        app.capture = Capture::Running;
        assert_eq!(app.setting_blocked(SettingKey::RecordRaw), Some("Stop the capture first: the recording of a running capture is already set up"));
        assert_eq!(app.setting_blocked(SettingKey::ProjectFolder), None, "a default folder disturbs nothing");
        app.capture = Capture::Idle;
        app.busy = Some("Saving".into());
        assert_eq!(app.setting_blocked(SettingKey::UnpackFolder), Some("Wait until the job ends"));
        assert_eq!(app.setting_blocked(SettingKey::RecordRaw), None);
        app.busy = None;
        // A refused change says the reason and keeps the old value.
        app.capture = Capture::Running;
        app.set_record_raw(false);
        assert!(app.prefs.record_raw, "the value is kept");
        assert!(app.status.contains("Stop the capture first"), "{}", app.status);
    }

    #[test]
    fn the_scanner_address_is_one_value_for_the_card_and_the_window() {
        let mut app = app();
        app.set_scanner_ip(" 192.168.1.20 ");
        assert_eq!(app.prefs.scanner_ip, "192.168.1.20", "trimmed");
        assert!(app.ip_valid());
        let on_disk = crate::storage::Prefs::load(app.prefs_path.as_ref().unwrap());
        assert_eq!(on_disk.scanner_ip, "192.168.1.20", "stored at once");
        SettingKey::ScannerIp.reset(&mut app);
        assert!(app.prefs.scanner_ip.is_empty() && !app.ip_valid());
    }

    #[test]
    fn a_default_set_in_settings_is_not_overwritten_by_a_single_save() {
        let mut app = app();
        let dir = temp_dir("defaults");
        let default_folder = dir.join("Default");
        let elsewhere = dir.join("Elsewhere");
        std::fs::create_dir_all(&default_folder).unwrap();
        std::fs::create_dir_all(&elsewhere).unwrap();
        app.apply_folder_path(FolderSetting::ProjectFolder, &default_folder.display().to_string());
        app.prefs.default_project_bundle = Some(true);
        // The save card starts at the default folder and form every time.
        app.project.name = "Part".into();
        app.init_save_fields();
        assert_eq!(app.settings.save_folder, default_folder.display().to_string());
        assert!(app.settings.save_bundle, "the default form");
        // A single save elsewhere does not overwrite the defaults (the last-choice marks stay out).
        app.save_from_card = true;
        app.prefs.last_save_folder = None;
        app.prefs.last_save_bundle = None;
        app.note_card_save_saved(&elsewhere.join("Part.scancraftz"));
        assert_eq!(app.prefs.default_project_folder.as_deref(), Some(default_folder.as_path()));
        assert_eq!(app.prefs.default_project_bundle, Some(true));
        assert!(app.prefs.last_save_folder.is_none(), "no last-choice mark while a default is set");
        assert!(app.prefs.last_save_bundle.is_none());
        // Without a default, the last choice is kept as before.
        SettingKey::ProjectFolder.reset(&mut app);
        SettingKey::ProjectForm.reset(&mut app);
        app.save_from_card = true;
        app.note_card_save_saved(&elsewhere.join("Part"));
        assert_eq!(app.prefs.last_save_folder.as_deref(), Some(elsewhere.as_path()), "the old behaviour while no default is set");
        assert_eq!(app.prefs.last_save_bundle, Some(false));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_export_defaults_apply_and_a_single_export_does_not_replace_them() {
        let mut app = app();
        let dir = temp_dir("export");
        let out = dir.join("Out");
        std::fs::create_dir_all(&out).unwrap();
        app.apply_folder_path(FolderSetting::ExportFolder, &out.display().to_string());
        assert_eq!(app.export_dir(), out, "relative export names go to the default folder");
        app.set_export_format_default(Some(ExportFormat::StlMesh));
        app.settings.export_format_chosen = false;
        app.refresh_export_defaults();
        assert_eq!(app.settings.export_format, ExportFormat::StlMesh, "the card starts at the default format");
        // A format chosen for one export does not replace the default.
        app.set_export_format(ExportFormat::PlyCloud);
        app.settings.export_format_chosen = true;
        assert_eq!(app.export_format_default(), Some(ExportFormat::StlMesh));
        // Resetting the format returns to automatic (a mesh format once a mesh exists).
        SettingKey::ExportFormat.reset(&mut app);
        assert_eq!(app.export_format_default(), None);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_damaged_settings_file_is_set_aside_with_one_message() {
        let mut a = app();
        let path = a.prefs_path.clone().unwrap();
        std::fs::write(&path, b"{ broken").unwrap();
        let (prefs, report) = crate::storage::Prefs::load_full(&path);
        a.prefs = prefs;
        a.apply_prefs_loaded(report);
        assert!(a.prefs_note.is_some(), "one message");
        assert!(a.prefs_note.as_ref().unwrap().contains("set aside"), "{}", a.prefs_note.as_ref().unwrap());
        assert!(!path.exists(), "the damaged file is not at the settings path");
        // A second start with a healthy file shows no message.
        let mut other = app();
        other.apply_prefs_loaded(LoadReport::Read);
        assert!(other.prefs_note.is_none());
    }
}
