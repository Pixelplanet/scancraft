//! Where an open project lives on disk, and the project-file preferences
//! (`docs/open-issues.md` 4.1, `docs/architecture/scan-sessions.md` section 8).
//!
//! A tab's project is either not saved yet, a project folder (form A: `<name>.scancraft` next to
//! `pass-<id>/` and `outputs/`), or a bundle (form B: one `<name>.scancraftz` file) that is
//! unpacked into a working folder while the tab is open. Either is locked while open
//! (`scancraft_io::lock`), so a second app or PC cannot save over it. Closing the tab releases
//! the lock and removes a bundle's working folder; after a crash the working folder stays and the
//! next start offers to recover it ([`crate::app::ScanCraftApp::check_leftovers`]). A project
//! another computer has open can also be opened read-only: the tab is then a copy with no place
//! on disk ([`Store::ReadOnly`]).
//!
//! The preferences (working-folder root, what a bundle holds, the defaults the Settings window
//! offers) are kept in `<local app data>/ScanCraft/settings.json`. Every setting has one stored
//! value here; the cards that offer the same setting read and write this same value, except the
//! defaults: a single save or export elsewhere never overwrites a default set in Settings.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use scancraft_io::bundle::BundleContents;
use scancraft_io::fsutil::FileStamp;
use scancraft_io::lock::LockFile;
use scancraft_io::workdir::{self, WorkFolder};
use serde::{Deserialize, Serialize};

/// The disk side of an open project.
#[derive(Default)]
pub enum Store {
    /// Not saved yet.
    #[default]
    None,
    /// A project folder, locked while the tab is open. `seen`: the stamp of its project file
    /// when it was opened or last saved here (shared with a running save job): a different
    /// project file there now was saved by someone else, and Save asks before replacing it.
    Folder { lock: LockFile, seen: Arc<Mutex<Option<FileStamp>>> },
    /// A bundle opened into a working folder (shared with a running save job). `dir` is the
    /// working folder, which never changes (read without locking `work`).
    Bundle { work: Arc<Mutex<WorkFolder>>, dir: PathBuf },
    /// A read-only copy of the project folder or bundle at `source` (opened while another
    /// computer has it): nothing is locked or written there; Save asks for a new place. A bundle
    /// is read through `copy`, its unpacked copy, which stays while the tab is open (removed when
    /// the tab closes or moves to the new place): the files the app does not hold (raw
    /// recordings) and the project-file fields of later versions are taken from there on that
    /// save, as from a project folder itself.
    ReadOnly { source: PathBuf, copy: Option<workdir::UnpackedCopy> },
}

impl std::fmt::Debug for Store {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Store::None => write!(f, "Store::None"),
            Store::Folder { lock, .. } => write!(f, "Store::Folder({})", lock.path().display()),
            Store::Bundle { dir, .. } => write!(f, "Store::Bundle({})", dir.display()),
            Store::ReadOnly { source, .. } => write!(f, "Store::ReadOnly({})", source.display()),
        }
    }
}

impl Store {
    /// A locked project folder whose project file had the stamp `seen` when it was read or
    /// written.
    pub fn folder(lock: LockFile, seen: Option<FileStamp>) -> Store {
        Store::Folder { lock, seen: Arc::new(Mutex::new(seen)) }
    }

    pub fn bundle(work: WorkFolder) -> Store {
        let dir = work.dir().to_path_buf();
        Store::Bundle { work: Arc::new(Mutex::new(work)), dir }
    }

    /// A read-only copy of the project folder `dir`.
    pub fn read_only_folder(dir: PathBuf) -> Store {
        Store::ReadOnly { source: dir, copy: None }
    }

    /// A read-only copy of the bundle `bundle`, read through its unpacked copy `copy`.
    pub fn read_only_bundle(bundle: PathBuf, copy: workdir::UnpackedCopy) -> Store {
        Store::ReadOnly { source: bundle, copy: Some(copy) }
    }

    pub fn is_bundle(&self) -> bool {
        matches!(self, Store::Bundle { .. })
    }

    /// The working folder of a bundle tab.
    pub fn work_dir(&self) -> Option<PathBuf> {
        match self {
            Store::Bundle { dir, .. } => Some(dir.clone()),
            _ => None,
        }
    }

    /// The folder the project's files are in right now: the project folder, or a bundle's
    /// working folder.
    pub fn data_dir(&self) -> Option<PathBuf> {
        match self {
            Store::None => None,
            Store::Folder { lock, .. } => Some(scancraft_io::lock::locked_target(lock.path())),
            Store::Bundle { .. } => self.work_dir(),
            // A read-only copy: the folder itself or the bundle's unpacked copy (only read from).
            Store::ReadOnly { copy: Some(copy), .. } => Some(copy.dir().to_path_buf()),
            Store::ReadOnly { source, copy: None } => source.is_dir().then(|| source.clone()),
        }
    }

    /// The project at `from` is now at `to`: a read-only tab that was copied from it reads there.
    pub fn source_moved(&mut self, from: &Path, to: &Path) {
        if let Store::ReadOnly { source, .. } = self {
            if same_path(source, from) {
                *source = to.to_path_buf();
            }
        }
    }

    /// The project folder or bundle a read-only tab was copied from.
    pub fn read_only_source(&self) -> Option<&Path> {
        match self {
            Store::ReadOnly { source, .. } => Some(source),
            _ => None,
        }
    }

    /// Whether this store is the project folder `dir` (already locked by this tab).
    pub fn is_folder(&self, dir: &Path) -> bool {
        match self {
            Store::Folder { lock, .. } => same_path(&scancraft_io::lock::locked_target(lock.path()), dir),
            _ => false,
        }
    }

    /// Releases the lock; a bundle's working folder is removed (its unsaved changes are lost).
    /// A working folder still used by a job (it cannot be) is kept and listed at the next start.
    pub fn close(self) {
        if let Store::Bundle { work, .. } = self {
            match Arc::try_unwrap(work) {
                Ok(m) => {
                    let work = m.into_inner().unwrap_or_else(|p| p.into_inner());
                    let dir = work.dir().to_path_buf();
                    if let Err(e) = work.close() {
                        log::warn!("could not remove the working folder {}: {e}", dir.display());
                    }
                }
                Err(_) => log::warn!("a working folder is still in use; it is kept and listed at the next start"),
            }
        }
    }
}

/// Whether two paths name the same file or folder (absolute, case-insensitive on Windows).
pub fn same_path(a: &Path, b: &Path) -> bool {
    let norm = |p: &Path| {
        let p = std::path::absolute(p).unwrap_or_else(|_| p.to_path_buf());
        let s = p.to_string_lossy().trim_end_matches(['\\', '/']).replace('\\', "/");
        if cfg!(windows) {
            s.to_lowercase()
        } else {
            s
        }
    };
    norm(a) == norm(b)
}

/// What a path opens as.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OpenTarget {
    /// A project folder (given as the folder, its `.scancraft` file or an older `project.json`).
    Folder(PathBuf),
    /// A bundle file.
    Bundle(PathBuf),
}

impl OpenTarget {
    /// `None` when `path` is neither a project nor a bundle.
    pub fn of(path: &Path) -> Option<OpenTarget> {
        if scancraft_io::project::is_bundle(path) {
            return Some(OpenTarget::Bundle(std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf())));
        }
        // (An older project is also found by its project.json: the Open dialog picks files.)
        // A first save can be interrupted after its record was written but before the project
        // file was swapped into place — for an older project also after the moved stub replaced
        // project.json, so the folder is found by its project.json file too, not only by the
        // folder itself. That folder is still an open target: the open must get the chance to
        // finish the save. Do not override a folder with several project files or another kind of
        // locate error.
        let root = match scancraft_io::project::project_root(path) {
            Ok(root) => root,
            Err(scancraft_io::IoError::NotAProject(_)) => {
                let dir = if path.is_dir() {
                    path.to_path_buf()
                } else if path.file_name().is_some_and(|n| n.eq_ignore_ascii_case(scancraft_io::project::LEGACY_PROJECT_FILE)) {
                    path.parent()?.to_path_buf()
                } else {
                    return None;
                };
                if scancraft_io::project::project_files_in(&dir).ok().is_some_and(|files| files.is_empty())
                    && scancraft_io::fsutil::save_record_may_exist(&dir)
                {
                    dir
                } else {
                    return None;
                }
            }
            Err(_) => return None,
        };
        Some(OpenTarget::Folder(std::path::absolute(&root).unwrap_or(root)))
    }

    pub fn path(&self) -> &Path {
        match self {
            OpenTarget::Folder(p) | OpenTarget::Bundle(p) => p,
        }
    }
}

/// A project another computer has open (its lock cannot be checked from here), waiting for
/// the lock question: Take Over, Open Read-Only or Cancel.
#[derive(Debug, Clone, PartialEq)]
pub struct LockPrompt {
    pub target: OpenTarget,
    /// Who holds the lock, as shown: Take Over takes it from this holder only.
    pub owner: scancraft_io::lock::Owner,
}

/// A save that would replace a version someone else saved, waiting for the conflict question:
/// Save Anyway, Save As… or Cancel.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SaveConflict {
    /// The project folder or bundle the save was for.
    pub target: PathBuf,
    /// What changed.
    pub message: String,
    /// The target holds another project (not a newer version of this tab's).
    pub other_project: bool,
    /// Where the project that asked was saved then (`None`: never): Save Anyway is for that one.
    pub from: Option<PathBuf>,
}

impl SaveConflict {
    /// The question's title.
    pub fn title(&self) -> &'static str {
        if self.other_project {
            "Another Project Is There"
        } else {
            "Changed by Someone Else"
        }
    }

    /// The question's text: what is there and what each answer does.
    pub fn question(&self) -> String {
        let bundle = scancraft_io::project::has_extension(&self.target, scancraft_io::project::BUNDLE_EXTENSION);
        let answers = match (self.other_project, bundle) {
            (false, _) => "Save Anyway replaces that version with this one. Save As… saves this one under another name and keeps both.",
            (true, true) => "Save Anyway replaces that bundle; what is in it is lost. Save As… saves this project under another name and keeps both.",
            (true, false) => "Save Anyway renames that project's folder and saves this one here. Save As… saves this project under another name.",
        };
        format!("{}\n{answers}", self.message)
    }
}

// How many of the disk-touching save checks this thread made (tests): a thread that draws the
// app bar or the Save card must make none (project-app-1); the background job makes its calls on
// its own thread, which this thread-local does not see.
#[cfg(test)]
std::thread_local! {
    static DISK_CALLS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// Count one disk-touching save check on this thread (tests).
#[cfg(test)]
fn count_disk_call() {
    DISK_CALLS.with(|c| c.set(c.get() + 1));
}

/// How many disk-touching save checks this thread made (tests).
#[cfg(test)]
pub fn disk_calls_here() -> u64 {
    DISK_CALLS.with(std::cell::Cell::get)
}

/// Forget the disk calls this thread made so far (tests).
#[cfg(test)]
pub fn reset_disk_calls() {
    DISK_CALLS.with(|c| c.set(0));
}

/// The free room on the drive of `dir`, when it can be read. Never call it while drawing
/// (project-app-1).
pub fn free_room(dir: &Path) -> Option<u64> {
    #[cfg(test)]
    count_disk_call();
    scancraft_io::fsutil::free_space(dir).ok()
}

/// What a save into `target` would mix with or replace: `Some` with a sentence when `target` is an
/// existing bundle file, or a folder that holds a project (also one that cannot be read) or the
/// data of passes. Never call it while drawing (project-app-1).
pub fn occupied(target: &Path) -> Option<String> {
    #[cfg(test)]
    count_disk_call();
    use scancraft_io::project as files;
    if files::has_extension(target, files::BUNDLE_EXTENSION) {
        return target.is_file().then(|| format!("{} exists already and is not this project's bundle.", target.display()));
    }
    if !target.is_dir() {
        return None;
    }
    if let Ok(p) = files::locate(target).and_then(|l| files::read_project_file(&l.file)) {
        let n = p.passes.len();
        return Some(format!("{} holds another project: {}, {n} pass{}.", target.display(), p.name, if n == 1 { "" } else { "es" }));
    }
    let has_file = files::project_files_in(target).is_ok_and(|f| !f.is_empty()) || target.join(files::LEGACY_PROJECT_FILE).is_file();
    let has_files = |p: PathBuf| std::fs::read_dir(p).is_ok_and(|d| d.flatten().any(|f| f.path().is_file()));
    let has_pass = || std::fs::read_dir(target).is_ok_and(|d| d.flatten().any(|e| e.file_name().to_string_lossy().strip_prefix("pass-").is_some_and(|n| n.parse::<u32>().is_ok()) && has_files(e.path())));
    // A folder whose first save was recorded but not swapped in yet has no project file and no
    // pass folders of its own (they are still inside the save folder): it still holds another
    // project's data, so a save into it asks first and Save Anyway moves it aside.
    let has_save = scancraft_io::fsutil::save_record_may_exist(target);
    (has_file || has_pass() || has_save).then(|| format!("{} holds the data of another project.", target.display()))
}

/// `Documents/ScanCraft`, where exports and projects go unless a folder is given.
pub fn documents_dir() -> PathBuf {
    std::env::var("USERPROFILE")
        .or_else(|_| std::env::var("HOME"))
        .map(|h| Path::new(&h).join("Documents").join("ScanCraft"))
        .unwrap_or_else(|_| PathBuf::from("."))
}

/// Why `name` cannot be a project's name (Windows' rules on every system), in plain words;
/// `None` when the name is allowed. Spaces around the name are trimmed (here and by the
/// callers, which store the trimmed name). A name may contain dots (`Bracket v1.2` stays whole).
pub fn name_problem(name: &str) -> Option<&'static str> {
    let name = name.trim();
    if name.is_empty() {
        return Some("Enter a name");
    }
    if name.chars().count() > 100 {
        return Some("A name may be at most 100 characters");
    }
    if name.chars().any(|c| "\\/:*?\"<>|".contains(c) || c.is_control()) {
        return Some("A name may not contain \\ / : * ? \" < > | or control characters");
    }
    if name.ends_with('.') {
        return Some("A name may not end with a dot");
    }
    // The form of a save follows the file ending: with it in the name, "Project folder" would
    // write a bundle.
    if [scancraft_io::project::BUNDLE_EXTENSION, scancraft_io::project::PROJECT_EXTENSION].iter().any(|e| scancraft_io::project::has_extension(Path::new(name), e)) {
        return Some("Leave out the file ending: ScanCraft adds .scancraft or .scancraftz itself");
    }
    // Reserved names, also with an extension (`CON.txt` is reserved too): the part before the
    // first dot, uppercased. Windows ignores spaces before that dot.
    let stem = name.split('.').next().unwrap_or(name).trim_end().to_ascii_uppercase();
    let reserved = matches!(stem.as_str(), "CON" | "PRN" | "AUX" | "NUL")
        || (stem.len() == 4 && (stem.starts_with("COM") || stem.starts_with("LPT")) && matches!(stem.as_bytes()[3], b'1'..=b'9'));
    if reserved {
        return Some("That name is reserved by Windows (CON, PRN, AUX, NUL, COM1-9, LPT1-9)");
    }
    None
}

/// Why `folder` cannot be the folder to save in, in plain words; `None` when it is allowed. The
/// folder may not exist yet (the save creates it). The Save card's checks that run every frame
/// use the two halves apart: [`folder_text_problem`] reads the text only, [`folder_disk_problem`]
/// asks the disk and runs on a background thread (project-app-1).
pub fn folder_problem(folder: &str) -> Option<String> {
    folder_text_problem(folder).or_else(|| folder_disk_problem(folder))
}

/// The half of [`folder_problem`] the text alone says: empty, not a full path from the drive up.
pub fn folder_text_problem(folder: &str) -> Option<String> {
    let folder = folder.trim().trim_matches('"').trim();
    if folder.is_empty() {
        return Some("Enter the folder to save in".into());
    }
    if !Path::new(folder).is_absolute() {
        return Some("Enter the full path of the folder, from the drive up".into());
    }
    None
}

/// The half of [`folder_problem`] that asks the disk: something in the way of the folder, or the
/// folder of a project itself. Never call it while drawing (project-app-1): on a network drive
/// that is switched off it can hang the frame.
pub fn folder_disk_problem(folder: &str) -> Option<String> {
    #[cfg(test)]
    count_disk_call();
    let folder = folder.trim().trim_matches('"').trim();
    let path = Path::new(folder);
    if path.is_file() {
        return Some(format!("{folder} is a file: choose a folder"));
    }
    if scancraft_io::project::is_project(path) {
        return Some(format!("{folder} is a project itself: choose the folder above it"));
    }
    None
}

/// How long the Save card keeps a background answer before it asks the disk again.
const SAVE_CHECK_AGAIN: std::time::Duration = std::time::Duration::from_secs(2);

/// What the Save card's background check found.
#[derive(Clone, Default)]
pub struct SaveAnswer {
    /// Why the folder cannot be used under the disk rules ([`folder_disk_problem`]).
    pub why: Option<String>,
    /// What the target holds ([`occupied`]).
    pub holds: Option<String>,
    /// The free room in the folder bundles are unpacked into (the bundle card names it).
    pub free: Option<u64>,
}

/// The Save card's background check (project-app-1): the card asks the disk only from here,
/// never while it draws.
#[derive(Default)]
pub struct SaveFolderCheck {
    /// What the check runs for: the Save in folder, the name, the form, the unpack folder.
    key: (String, String, bool, PathBuf),
    /// When the running or last check was started: an answer older than [`SAVE_CHECK_AGAIN`] is
    /// asked again.
    at: Option<std::time::Instant>,
    /// The answer, once it arrived; only shown for the key it was started for.
    answer: Option<SaveAnswer>,
    /// The job whose answer is awaited, started for `key`.
    job: Option<std::sync::mpsc::Receiver<SaveAnswer>>,
}

impl crate::app::ScanCraftApp {
    /// The Save card's answer for `folder`, `name` and `bundle`, starting a background job when
    /// they changed (or the last answer is stale) and taking in the one that arrived. `None`
    /// while no answer is there: the card says "Checking the folder…" and leaves Save enabled.
    /// The job asks for a repaint when it has answered.
    pub fn refresh_save_check(&mut self, folder: String, name: String, bundle: bool, ctx: &eframe::egui::Context) -> Option<SaveAnswer> {
        let key = (folder, name, bundle, self.prefs.work_root());
        // Take in an answer that arrived; it was started for the stored key.
        if let Some(rx) = &self.save_check.job {
            match rx.try_recv() {
                Ok(answer) => {
                    self.save_check.job = None;
                    self.save_check.answer = Some(answer);
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    // The job ended without an answer (a panic): ask again.
                    self.save_check.job = None;
                    self.save_check.at = None;
                }
            }
        }
        let changed = self.save_check.key != key;
        let stale = self.save_check.at.is_some_and(|at| at.elapsed() >= SAVE_CHECK_AGAIN);
        if changed || self.save_check.job.is_none() && (stale || self.save_check.at.is_none()) {
            // A job still running for an older key is dropped with its receiver: its answer
            // would say nothing about what the fields say now.
            let (folder, name, _, root) = key.clone();
            let ctx = ctx.clone();
            let (tx, rx) = std::sync::mpsc::channel();
            let rt = self.rt.clone();
            self.save_check.key = key.clone();
            self.save_check.at = Some(std::time::Instant::now());
            if changed {
                // An answer of an older key says nothing about what the fields say now.
                self.save_check.answer = None;
            }
            self.save_check.job = Some(rx);
            rt.spawn_blocking(move || {
                let why = folder_disk_problem(&folder);
                let holds = occupied(&save_target(&folder, &name, bundle));
                let free = bundle.then(|| free_room(&root)).flatten();
                let _ = tx.send(SaveAnswer { why, holds, free });
                // The card sees the answer when it draws, and nothing else may ask for a frame.
                ctx.request_repaint();
            });
        }
        (self.save_check.key == key).then(|| self.save_check.answer.clone()).flatten()
    }
}

/// The place a save writes: `folder/name` as a project folder, `folder/name.scancraftz` as a
/// bundle. The one function the Save card, the direct save and close / quit all build their
/// target with.
pub fn save_target(folder: &str, name: &str, bundle: bool) -> PathBuf {
    let dir = PathBuf::from(folder.trim().trim_matches('"').trim());
    let name = name.trim();
    if bundle {
        dir.join(format!("{name}.{}", scancraft_io::project::BUNDLE_EXTENSION))
    } else {
        dir.join(name)
    }
}

/// A typed or pasted text that ends in `.scancraftz`, split into its folder and its name (the
/// form is a bundle). The folder is empty when only a file name was given. `None` when the text
/// does not end so.
pub fn split_bundle_path(text: &str) -> Option<(PathBuf, String)> {
    let text = text.trim().trim_matches('"').trim();
    let path = Path::new(text);
    if !scancraft_io::project::has_extension(path, scancraft_io::project::BUNDLE_EXTENSION) {
        return None;
    }
    let name = path.file_stem()?.to_string_lossy().into_owned();
    let folder = path.parent().map(Path::to_path_buf).unwrap_or_default();
    Some((folder, name))
}

/// Whether the drive `folder` is on is gone (Windows: its root does not exist; elsewhere: the
/// first component under the root does not). A folder that may still be created is not gone.
/// Asks the disk: never call it while drawing (project-app-1).
pub fn drive_missing(folder: &Path) -> bool {
    #[cfg(test)]
    count_disk_call();
    #[cfg(windows)]
    {
        use std::path::Component;
        if let Some(Component::Prefix(p)) = folder.components().next() {
            return !Path::new(&format!("{}\\", p.as_os_str().to_string_lossy())).exists();
        }
        false
    }
    #[cfg(not(windows))]
    {
        use std::path::Component;
        let mut c = folder.components();
        if !matches!(c.next(), Some(Component::RootDir)) {
            return false;
        }
        match c.next() {
            Some(first) => !Path::new("/").join(first.as_os_str()).exists(),
            None => false,
        }
    }
}

/// A free name beside `path` for Save As…: `<name> (2)`, `<name> (3)`, … (a bundle keeps its
/// extension).
pub fn free_sibling(path: &Path) -> PathBuf {
    let bundle = scancraft_io::project::has_extension(path, scancraft_io::project::BUNDLE_EXTENSION);
    let stem = if bundle { path.file_stem() } else { path.file_name() }.map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "Project".into());
    (2..)
        .map(|k| {
            let name = if bundle { format!("{stem} ({k}).{}", scancraft_io::project::BUNDLE_EXTENSION) } else { format!("{stem} ({k})") };
            path.with_file_name(name)
        })
        .find(|p| !p.exists())
        .expect("an unused name")
}

/// A project waiting to be opened once the app is free.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OpenRequest {
    /// Open a project folder, project file or bundle.
    Path(PathBuf),
    /// Recover a leftover working folder (crash recovery).
    Recover(PathBuf),
}

fn yes() -> bool {
    true
}

/// The project-file preferences (kept across starts).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Prefs {
    /// Where bundles are unpacked while open; `None`: under the user's local app data
    /// ([`workdir::default_root`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_root: Option<PathBuf>,
    /// Earlier working-folder roots that may still hold working folders (of bundles open when
    /// the root was changed): crash recovery looks there too, and nothing is saved into them.
    /// A root is forgotten once nothing is left in it.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub past_work_roots: Vec<PathBuf>,
    /// What Save as Bundle… puts into a bundle.
    #[serde(default)]
    pub bundle_contents: BundleContents,
    /// Record the raw streams of every scan with a real scanner into the project
    /// (`pass-<id>/raw.bin`, `raw_rgb.bin`), so the scan can be replayed and processed again
    /// offline. On by default; several MB per second.
    #[serde(default = "yes")]
    pub record_raw: bool,
    /// The folder the last save from the Save card wrote into; the default folder for the next
    /// new project while its drive is there ([`Prefs::default_save_folder`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_save_folder: Option<PathBuf>,
    /// The form of the last save from the Save card (`true`: a bundle file).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_save_bundle: Option<bool>,
    /// Camera View, IR picture: also draw the grey circles for dots the marker detector saw but
    /// tracking does not use (`OverlayKind::Detected`). A diagnostics switch, off by default: on a
    /// sprayed part with laser lines they are mostly line pieces and glints, which to the user
    /// are noise. Only the drawing depends on it (counts, legend, capture files do not).
    #[serde(default)]
    pub show_marker_candidates: bool,
    /// The default folder new projects are proposed in (Settings, Projects); `None`: the last
    /// save's folder while its drive is there, else `Documents/ScanCraft`
    /// ([`Prefs::default_save_folder`]). A save from the card never replaces it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub default_project_folder: Option<PathBuf>,
    /// The default form a new project is saved in (`true`: a bundle file); `None`: the form of
    /// the last save from the card.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub default_project_bundle: Option<bool>,
    /// The scanner address the Connect card and the Settings window offer first. Empty: none
    /// typed yet. One value: both read and write this field.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub scanner_ip: String,
    /// The marker map library folder (Settings, Scanning); `None`: the default folder
    /// (`crate::app_marker_maps::default_dir`). Changing it never moves or deletes maps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub marker_map_dir: Option<PathBuf>,
    /// The folder a relative export file name goes into (Settings, Export); `None`: the saved
    /// project's folder, else `Documents/ScanCraft`. One export elsewhere never replaces it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub export_folder: Option<PathBuf>,
    /// The default export format (Settings, Export) as its stable name (`ply_cloud`, `ply_mesh`,
    /// `obj_mesh`, `stl_mesh`); `None` or an unknown name: automatic (a mesh format once a mesh
    /// exists). A format chosen for one export never replaces it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub export_format: Option<String>,
    /// Settings of later versions, kept as they are.
    #[serde(flatten)]
    pub other: serde_json::Map<String, serde_json::Value>,
}

impl Default for Prefs {
    fn default() -> Self {
        Prefs {
            work_root: None,
            past_work_roots: Vec::new(),
            bundle_contents: BundleContents::default(),
            record_raw: true,
            last_save_folder: None,
            last_save_bundle: None,
            show_marker_candidates: false,
            default_project_folder: None,
            default_project_bundle: None,
            scanner_ip: String::new(),
            marker_map_dir: None,
            export_folder: None,
            export_format: None,
            other: Default::default(),
        }
    }
}

impl Prefs {
    /// `<local app data>/ScanCraft/settings.json`.
    pub fn default_path() -> PathBuf {
        scancraft_io::fsutil::local_data_dir().join("ScanCraft").join("settings.json")
    }

    /// The preferences in `path`; the defaults when it does not exist or cannot be read. A
    /// damaged file is set aside (renamed, not overwritten); [`Prefs::load_full`] reports it.
    /// Only the tests read settings without the report; the app always uses [`Prefs::load_full`].
    #[cfg(test)]
    pub fn load(path: &Path) -> Prefs {
        Self::load_full(path).0
    }

    /// [`Prefs::load`] with what happened to the file.
    pub fn load_full(path: &Path) -> (Prefs, LoadReport) {
        match std::fs::read(path) {
            Ok(bytes) => match serde_json::from_slice(&bytes) {
                Ok(prefs) => (prefs, LoadReport::Read),
                Err(e) => {
                    log::warn!("{} cannot be read ({e}); set aside, using the default settings", path.display());
                    let aside = set_aside(path);
                    (Prefs::default(), LoadReport::SetAside(aside))
                }
            },
            Err(_) => (Prefs::default(), LoadReport::Missing),
        }
    }

    /// Writes the settings to `path` through a temporary file, merged with what is on disk so
    /// that a second running instance never loses the other's change: the merge starts from the
    /// disk's file, and every field whose value here differs from `baseline` (the value as last
    /// loaded or written by this instance) is taken from here; fields this instance did not
    /// change keep the disk's newer value, and fields of a later version on disk are kept whole.
    /// An object value changed on both sides (what a bundle holds) is merged field by field, and
    /// a working-folder root the disk had is remembered in the past roots when this save moves
    /// the root elsewhere ([`reconcile_work_roots`]).
    ///
    /// A file that cannot be read is never overwritten silently and never costs a setting: a
    /// damaged one (also valid JSON with a field of the wrong type) is set aside first and this
    /// instance's WHOLE settings are written (a merge from an empty file would drop every value
    /// this instance did not just change); an unreadable one (an I/O error) refuses the save;
    /// with no file at all, this instance's whole settings are written. On success `self` and
    /// `baseline` hold the merged values; the returned path is the file a damaged disk file was
    /// set aside as (`None`: nothing was set aside).
    pub fn save_merging(&mut self, baseline: &mut Prefs, path: &Path) -> Result<Option<PathBuf>, String> {
        let our_json = serde_json::to_value(&*self).map_err(|e| e.to_string())?;
        let base_json = serde_json::to_value(&*baseline).map_err(|e| e.to_string())?;
        /// What the disk holds at the settings path.
        enum Disk {
            /// No file there.
            Missing,
            /// A readable settings file: its JSON and its parsed values.
            Read(serde_json::Value, Prefs),
            /// A file that cannot be read as settings, set aside to this path (`None`: the
            /// rename failed and the file is still there).
            Damaged(Option<PathBuf>),
        }
        let disk = match std::fs::read(path) {
            Ok(bytes) => match serde_json::from_slice::<serde_json::Value>(&bytes) {
                Ok(v @ serde_json::Value::Object(_)) => match serde_json::from_value::<Prefs>(v.clone()) {
                    Ok(prefs) => Disk::Read(v, prefs),
                    Err(e) => {
                        // Valid JSON that is not settings this version reads (a field of the
                        // wrong type): as damaged — set aside, not overwritten silently.
                        log::warn!("{} holds no settings this version reads ({e}); set aside", path.display());
                        Disk::Damaged(set_aside(path))
                    }
                },
                Ok(_) | Err(_) => {
                    log::warn!("{} on disk cannot be read; set aside", path.display());
                    Disk::Damaged(set_aside(path))
                }
            },
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Disk::Missing,
            Err(e) => return Err(format!("{} cannot be read: {e}; the settings are not saved", path.display())),
        };
        let (merged_json, disk_prefs, set_aside_path) = match disk {
            // No readable disk values to merge with: write this instance's whole settings, so
            // nothing it holds is dropped.
            Disk::Missing => (our_json.clone(), None, None),
            Disk::Damaged(aside) => {
                let Some(aside) = aside else {
                    return Err(format!(
                        "{} cannot be read and could not be set aside: move the damaged file away, then save again",
                        path.display()
                    ));
                };
                log::warn!("{} set aside as {}", path.display(), aside.display());
                (our_json.clone(), None, Some(aside))
            }
            Disk::Read(v, prefs) => {
                let mut into = v;
                if let (serde_json::Value::Object(ours), serde_json::Value::Object(base), serde_json::Value::Object(into)) = (&our_json, &base_json, &mut into) {
                    merge_object(base, ours, into);
                }
                (into, Some(prefs), None)
            }
        };
        let merged_items = merged_json.get("bundle_contents").cloned();
        let mut merged = match serde_json::from_value::<Prefs>(merged_json) {
            Ok(prefs) => prefs,
            Err(e) => {
                // Both sides were readable settings, so this cannot happen; if it ever does,
                // this instance's own values go out whole rather than a file that does not read back.
                log::warn!("the merged settings do not read back ({e}); writing this instance's values");
                self.clone()
            }
        };
        if let Some(disk_prefs) = &disk_prefs {
            reconcile_work_roots(&mut merged, self, baseline, disk_prefs);
        }
        let mut out = serde_json::to_value(&merged).map_err(|e| e.to_string())?;
        // What a bundle holds may have items this version does not know: kept as on the disk
        // (unknown settings at the top level are kept by `Prefs` itself).
        if let (Some(serde_json::Value::Object(known)), Some(serde_json::Value::Object(all))) = (out.get_mut("bundle_contents"), merged_items) {
            for (item, on) in all {
                known.entry(item).or_insert(on);
            }
        }
        let json = serde_json::to_vec_pretty(&out).map_err(|e| e.to_string())?;
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
        }
        scancraft_io::fsutil::atomic_write(path, &json).map_err(|e| e.to_string())?;
        *self = merged.clone();
        *baseline = merged;
        Ok(set_aside_path)
    }

    /// The working-folder root in use.
    pub fn work_root(&self) -> PathBuf {
        self.work_root.clone().filter(|p| !p.as_os_str().is_empty()).unwrap_or_else(workdir::default_root)
    }

    /// The folder a new project is proposed in: the default set in Settings while its drive is
    /// there, else the last save's folder while its drive is there, else `Documents/ScanCraft`.
    pub fn default_save_folder(&self) -> PathBuf {
        self.default_project_folder
            .clone()
            .filter(|p| !p.as_os_str().is_empty() && !drive_missing(p))
            .or_else(|| self.last_save_folder.clone().filter(|p| !p.as_os_str().is_empty() && !drive_missing(p)))
            .unwrap_or_else(documents_dir)
    }

    /// Changes the working-folder root. The one in use so far is remembered (open bundles keep
    /// their working folders there until their tabs close).
    pub fn set_work_root(&mut self, root: PathBuf) {
        let old = self.work_root();
        if !same_path(&old, &root) && !self.past_work_roots.iter().any(|p| same_path(p, &old)) {
            self.past_work_roots.push(old);
        }
        self.past_work_roots.retain(|p| !same_path(p, &root));
        self.work_root = Some(root);
    }

    /// Back to the default working-folder root (`None`): the one in use so far is remembered like
    /// [`Prefs::set_work_root`] remembers it, so open bundles keep their working folders and
    /// crash recovery goes on checking it.
    pub fn reset_work_root(&mut self) {
        let old = self.work_root();
        let default = workdir::default_root();
        if !same_path(&old, &default) && !self.past_work_roots.iter().any(|p| same_path(p, &old)) {
            self.past_work_roots.push(old);
        }
        self.past_work_roots.retain(|p| !same_path(p, &default));
        self.work_root = None;
    }

    /// Every root that may hold working folders: the one in use first, then the earlier ones.
    pub fn work_roots(&self) -> Vec<PathBuf> {
        let mut roots = vec![self.work_root()];
        for p in &self.past_work_roots {
            if !roots.iter().any(|r| same_path(r, p)) {
                roots.push(p.clone());
            }
        }
        roots
    }
}

/// The three-way merge of one JSON object level: `into` starts as the disk's file; every key
/// whose value in `ours` differs from `base` (this instance changed it) is written from `ours`;
/// keys this instance did not change keep the disk's newer value; a key only `base` has (reset
/// to its default, hence not written) is removed unless the disk changed it meanwhile. An object
/// value changed on BOTH sides is merged key by key (recursively), so two instances editing
/// different fields of one setting — the items of what a bundle holds — keep both changes.
fn merge_object(base: &serde_json::Map<String, serde_json::Value>, ours: &serde_json::Map<String, serde_json::Value>, into: &mut serde_json::Map<String, serde_json::Value>) {
    for (k, v) in ours {
        if base.get(k) == Some(v) {
            continue;
        }
        let both_changed_object = match (base.get(k), into.get(k)) {
            (Some(b), Some(d)) => b != d && b.is_object() && v.is_object() && d.is_object(),
            _ => false,
        };
        if both_changed_object {
            merge_object(base.get(k).and_then(|b| b.as_object()).expect("checked"), v.as_object().expect("checked"), into.get_mut(k).and_then(|d| d.as_object_mut()).expect("checked"));
        } else {
            into.insert(k.clone(), v.clone());
        }
    }
    for k in base.keys() {
        if !ours.contains_key(k) && into.get(k) == base.get(k) {
            into.remove(k);
        }
    }
}

/// Working-folder roots a merge must not forget. When the merged root differs from the disk's,
/// the disk's root goes into the past roots: another instance may still hold working folders
/// there (open bundles keep their working folder when the root changes), and crash recovery
/// looks in every remembered root. When both instances changed the past-roots list, their union
/// is kept — a root may hold working folders, and nothing is ever saved into a past one, so
/// remembering one too many is safe and forgetting one is not. Roots are compared by
/// [`same_path`]; the merged root itself is never listed as a past one.
fn reconcile_work_roots(merged: &mut Prefs, ours: &Prefs, base: &Prefs, disk: &Prefs) {
    let merged_root = merged.work_root();
    let mut past = std::mem::take(&mut merged.past_work_roots);
    let remember = |root: &PathBuf, past: &mut Vec<PathBuf>| {
        if !same_path(root, &merged_root) && !past.iter().any(|p| same_path(p, root)) {
            past.push(root.clone());
        }
    };
    let disk_root = disk.work_root();
    if !same_path(&disk_root, &merged_root) {
        remember(&disk_root, &mut past);
    }
    let changed = |a: &[PathBuf], b: &[PathBuf]| a.len() != b.len() || !a.iter().zip(b.iter()).all(|(x, y)| same_path(x, y));
    if changed(&ours.past_work_roots, &base.past_work_roots) && changed(&disk.past_work_roots, &base.past_work_roots) {
        for root in ours.past_work_roots.iter().chain(disk.past_work_roots.iter()) {
            remember(root, &mut past);
        }
    }
    merged.past_work_roots = past;
}

/// What [`Prefs::load_full`] found at the settings path.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LoadReport {
    /// No file there (or none readable): the defaults, nothing set aside.
    Missing,
    /// The file was read normally.
    Read,
    /// The file existed but could not be parsed. It was renamed aside to this path (not
    /// overwritten) and the defaults are in use — say so once. `None`: the rename failed, the
    /// damaged file is still there and a save refuses until it is moved away.
    SetAside(Option<PathBuf>),
}

/// Renames a damaged settings file aside, next to it: `<name>-broken-<secs>-<n>.json` (the first
/// free n). `None` when no rename succeeded (the file stays where it is).
fn set_aside(path: &Path) -> Option<PathBuf> {
    let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "settings".into());
    let ext = path.extension().map(|e| format!(".{}", e.to_string_lossy())).unwrap_or_default();
    let secs = scancraft_io::fsutil::unix_now();
    let dir = path.parent().unwrap_or_else(|| Path::new("."));
    for n in 1..100u32 {
        let aside = dir.join(format!("{stem}-broken-{secs}-{n}{ext}"));
        if !aside.exists() && std::fs::rename(path, &aside).is_ok() {
            return Some(aside);
        }
    }
    None
}

/// Whether `dir` exists as a folder and can be written: a probe file is created in it and
/// removed again. Nothing else in the folder is touched, and no file is moved or deleted.
pub fn folder_writable(dir: &Path) -> Result<(), String> {
    if !dir.is_dir() {
        return Err(format!("{} is not a folder", dir.display()));
    }
    let probe = dir.join(format!(".scancraft-write-test-{}-{}", std::process::id(), scancraft_io::fsutil::unix_now()));
    match std::fs::write(&probe, b"") {
        Ok(()) => {
            let _ = std::fs::remove_file(&probe);
            Ok(())
        }
        Err(e) => Err(format!("{} cannot be written: {e}", dir.display())),
    }
}

/// Creates `dir` and the folders above it. Used only after the user agreed to create a folder
/// that does not exist yet.
pub fn create_folder(dir: &Path) -> Result<(), String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("{} cannot be created: {e}", dir.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("scancraft-storage-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// project-app-1: the app bar and the Save card asked the disk on every frame (whether the
    /// default folder's drive is there, the folder, the target), so with a network drive switched
    /// off the window could hang during a capture. Now only the background check asks, and the
    /// card says "Checking the folder…" until its answer arrives.
    #[test]
    fn the_app_bar_and_the_save_card_do_not_ask_the_disk_while_they_draw() {
        let mut app = crate::app::tests::app();
        app.rename_project("Bracket").unwrap();
        let dir = temp("draw-disk");
        // A last save folder: the old tooltip asked the disk whether its drive is still there.
        app.prefs.last_save_folder = Some(dir.join("last"));
        app.open_tool(crate::model::Tool::SaveProject);
        assert_eq!(app.tool, Some(crate::model::Tool::SaveProject));
        app.settings.save_folder = dir.display().to_string();
        app.settings.save_name = "Bracket".to_string();
        // As a bundle: that card also shows the room in the unpack folder.
        app.settings.save_bundle = true;
        reset_disk_calls();
        let ctx = eframe::egui::Context::default();
        scancraft_ui::fonts::install(&ctx);
        let screen = eframe::egui::Rect::from_min_size(eframe::egui::Pos2::ZERO, eframe::egui::vec2(1440.0, 900.0));
        let mut answered = false;
        for _ in 0..20 {
            let input = eframe::egui::RawInput { screen_rect: Some(screen), focused: true, ..Default::default() };
            let _ = crate::test_frame::run_ui(&ctx, input, |ui| {
                crate::ui_shell::app_bar(&mut app, ui);
                crate::ui_panels::save_project_modal(&mut app, ui.ctx());
            });
            assert_eq!(disk_calls_here(), 0, "the thread that draws asked the disk");
            answered |= app.save_check.job.is_none() && app.save_check.answer.is_some();
            std::thread::sleep(std::time::Duration::from_millis(25));
        }
        assert!(answered, "the background check answered while the card was open");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// project-app-1: the answer must show up by itself. With nothing else asking for frames the
    /// card would stand at "Checking the folder…" until the mouse moved.
    #[test]
    fn the_background_check_of_the_save_card_asks_for_a_frame_when_it_answers() {
        let mut app = crate::app::tests::app();
        let dir = temp("check-repaint");
        let ctx = eframe::egui::Context::default();
        let asked = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let flag = asked.clone();
        ctx.set_request_repaint_callback(move |_| flag.store(true, std::sync::atomic::Ordering::SeqCst));
        assert!(app.refresh_save_check(dir.display().to_string(), "Bracket".into(), false, &ctx).is_none());
        let t0 = std::time::Instant::now();
        while !asked.load(std::sync::atomic::Ordering::SeqCst) && t0.elapsed() < std::time::Duration::from_secs(5) {
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(asked.load(std::sync::atomic::Ordering::SeqCst), "the answer asked for no frame");
        assert!(app.refresh_save_check(dir.display().to_string(), "Bracket".into(), false, &ctx).is_some());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_place_that_is_taken_is_named_and_a_free_one_proposed() {
        let dir = temp("occupied");
        let folder = dir.join("Part");
        assert!(!folder.exists());
        assert_eq!(occupied(&folder), None);
        std::fs::create_dir_all(&folder).unwrap();
        std::fs::write(folder.join("notes.txt"), b"x").unwrap();
        assert_eq!(occupied(&folder), None, "a folder without a project is free to save into");
        assert_eq!(free_sibling(&folder), dir.join("Part (2)"));
        std::fs::create_dir_all(folder.join("pass-3")).unwrap();
        assert_eq!(occupied(&folder), None);
        std::fs::write(folder.join("pass-3/raw.bin"), b"x").unwrap();
        assert!(occupied(&folder).unwrap().contains("another project"), "a recording without a project file");
        std::fs::remove_dir_all(folder.join("pass-3")).unwrap();
        std::fs::write(folder.join("Part.scancraft"), b"{ broken").unwrap();
        assert!(occupied(&folder).unwrap().contains("another project"), "also one that cannot be read");
        let bundle = dir.join("Part.scancraftz");
        assert_eq!(occupied(&bundle), None);
        std::fs::write(&bundle, b"zip").unwrap();
        assert!(occupied(&bundle).is_some());
        assert_eq!(free_sibling(&bundle), dir.join("Part (2).scancraftz"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Point 6: a folder whose first save was recorded but not swapped in yet has no project file
    /// and no pass folders of its own — it still counts as another project, so a save into it asks
    /// first and Save Anyway moves it aside. (A save that failed while the program ran went back
    /// at once and left no record; only a crash leaves one — built here as a crashed save.)
    #[test]
    fn a_folder_with_a_recorded_but_not_swapped_first_save_counts_as_taken() {
        let dir = temp("occupied-save");
        let folder = dir.join("Part");
        std::fs::create_dir_all(&folder).unwrap();
        assert_eq!(occupied(&folder), None);
        // A first save crashed after its record, before the project file was swapped in: the save
        // folder with its record is there, the project file is not.
        let save = folder.join(".scancraft-save-1-2-3");
        std::fs::create_dir_all(&save).unwrap();
        std::fs::write(save.join("commit.json"), b"{}").unwrap();
        std::fs::write(save.join("Part.scancraft"), b"{}").unwrap();
        assert!(!folder.join("Part.scancraft").exists(), "no project file is in place");
        assert!(!folder.join("pass-1").exists(), "no pass folders outside the save folder");
        assert!(occupied(&folder).is_some(), "a recorded first save holds another project's data");
        assert!(occupied(&folder).unwrap().contains("another project"));
        assert_ne!(free_sibling(&folder), folder, "the free-name proposal skips it");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn prefs_round_trip_and_keep_unknown_settings() {
        let dir = temp("prefs");
        let path = dir.join("settings.json");
        assert_eq!(Prefs::load(&path), Prefs::default(), "missing file: defaults");
        std::fs::write(&path, br#"{"bundle_contents":{"raw_recordings":true},"future":{"x":1}}"#).unwrap();
        let mut prefs = Prefs::load(&path);
        let mut base = prefs.clone();
        assert!(prefs.bundle_contents.raw_recordings && prefs.bundle_contents.keyframes, "missing fields keep their defaults");
        prefs.work_root = Some(dir.join("work"));
        prefs.save_merging(&mut base, &path).unwrap();
        let back = Prefs::load(&path);
        assert_eq!(back, prefs);
        assert_eq!(back.other.get("future"), Some(&serde_json::json!({"x": 1})), "a later version's settings are kept");
        assert_eq!(back.work_root(), dir.join("work"));
        // A damaged file is set aside, not overwritten silently, and the defaults are in use.
        std::fs::write(&path, b"{ broken").unwrap();
        let (prefs, report) = Prefs::load_full(&path);
        assert_eq!(prefs, Prefs::default());
        let Some(aside) = (match report {
            LoadReport::SetAside(aside) => aside,
            other => panic!("a damaged file is reported: {other:?}"),
        }) else {
            panic!("the damaged file was set aside");
        };
        assert!(!path.exists(), "the damaged file is not left at the settings path");
        assert_eq!(std::fs::read(&aside).unwrap(), b"{ broken", "the damaged file is kept whole beside it");
        assert!(aside.file_name().unwrap().to_string_lossy().starts_with("settings-broken-"));
        assert_eq!(Prefs::load(&path), Prefs::default(), "no file at the path now: defaults");
        assert_eq!(Prefs { work_root: Some(PathBuf::new()), ..Prefs::default() }.work_root(), workdir::default_root());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Point 6 of the brief: two running instances never lose each other's change. The merge
    /// starts from the disk's file; a field an instance did not change since its baseline takes
    /// the disk's newer value, a changed field is written, unknown fields are kept whole.
    #[test]
    fn a_save_merges_with_what_another_instance_wrote() {
        let dir = temp("merge");
        let path = dir.join("settings.json");
        // Two instances start from the same file.
        std::fs::write(&path, br#"{"record_raw":true,"future":{"x":1}}"#).unwrap();
        let (mut a, _) = Prefs::load_full(&path);
        let (mut b, _) = Prefs::load_full(&path);
        let (mut base_a, mut base_b) = (a.clone(), b.clone());
        // A changes the marker candidates, B changes the scanner address; B saves first.
        a.show_marker_candidates = true;
        b.scanner_ip = "192.168.1.20".into();
        b.save_merging(&mut base_b, &path).unwrap();
        // A saves after: its own change is written, B's address is adopted, the unknown field stays.
        a.save_merging(&mut base_a, &path).unwrap();
        assert!(a.show_marker_candidates, "A's own change is kept");
        assert_eq!(a.scanner_ip, "192.168.1.20", "B's change reaches A's memory");
        let on_disk = Prefs::load(&path);
        assert!(on_disk.show_marker_candidates && on_disk.scanner_ip == "192.168.1.20", "both changes are on disk: {on_disk:?}");
        assert_eq!(on_disk.other.get("future"), Some(&serde_json::json!({"x": 1})), "the later version's field is kept");
        // The other way round too: B saves a second change after A's save and keeps A's switch.
        b.show_marker_candidates = false; // back to the baseline value: not a change
        b.record_raw = false;
        b.save_merging(&mut base_b, &path).unwrap();
        let on_disk = Prefs::load(&path);
        assert!(on_disk.show_marker_candidates, "A's change survives B's later save");
        assert!(!on_disk.record_raw && on_disk.scanner_ip == "192.168.1.20");
        // A damaged file on disk is set aside before the write, not overwritten.
        std::fs::write(&path, b"{ broken").unwrap();
        let mut c = Prefs::default();
        let mut base_c = c.clone();
        c.record_raw = false;
        let aside = c.save_merging(&mut base_c, &path).unwrap().expect("the damaged file is set aside");
        assert_eq!(std::fs::read(&aside).unwrap(), b"{ broken", "the damaged file is kept whole");
        assert!(!Prefs::load(&path).record_raw, "the new file is written");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A reset to the default takes the key out of the disk file (fields at their default are
    /// not written), while a key another instance changed after this instance's baseline keeps
    /// its newer value.
    #[test]
    fn a_reset_removes_its_key_from_the_disk_file() {
        let dir = temp("reset");
        let path = dir.join("settings.json");
        std::fs::write(&path, br#"{"scanner_ip":"192.168.1.20","export_format":"stl_mesh","future":{"x":1}}"#).unwrap();
        let (mut a, _) = Prefs::load_full(&path);
        let mut base_a = a.clone();
        a.scanner_ip = String::new();
        a.export_format = None;
        a.save_merging(&mut base_a, &path).unwrap();
        assert!(a.scanner_ip.is_empty() && a.export_format.is_none(), "the reset holds in memory: {a:?}");
        let on_disk = Prefs::load(&path);
        assert!(on_disk.scanner_ip.is_empty() && on_disk.export_format.is_none(), "the old values are gone from disk: {on_disk:?}");
        assert_eq!(on_disk.other.get("future"), Some(&serde_json::json!({"x": 1})), "unknown fields are kept");
        // A reset that meets a newer value another instance wrote meanwhile keeps that value.
        std::fs::write(&path, br#"{"scanner_ip":"192.168.1.20"}"#).unwrap();
        let (mut c, _) = Prefs::load_full(&path);
        let mut base_c = c.clone();
        let (mut b, _) = Prefs::load_full(&path);
        let mut base_b = b.clone();
        b.scanner_ip = "10.0.0.5".into();
        b.save_merging(&mut base_b, &path).unwrap();
        c.scanner_ip = String::new();
        c.save_merging(&mut base_c, &path).unwrap();
        assert_eq!(c.scanner_ip, "10.0.0.5", "the newer value on disk wins over the reset");
        assert_eq!(Prefs::load(&path).scanner_ip, "10.0.0.5");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Review finding 3 (2026-12-27): a save that found no readable disk file merged from an
    /// empty object and wrote only the fields just changed, so every other setting fell back to
    /// its default in the file and in memory. Now the whole in-memory settings are written, a
    /// damaged file (also valid JSON with a wrong-typed field) is set aside first, and an
    /// unreadable file refuses the save.
    #[test]
    fn a_save_without_a_readable_disk_file_writes_the_whole_settings() {
        let dir = temp("whole");
        let path = dir.join("settings.json");
        let full = |ip: &str| Prefs {
            record_raw: false,
            default_project_folder: Some(dir.join("Projects")),
            work_root: Some(dir.join("Work")),
            past_work_roots: vec![dir.join("OldWork")],
            export_folder: Some(dir.join("Out")),
            scanner_ip: ip.to_string(),
            ..Prefs::default()
        };
        // No file at all: changing one field writes every field this instance holds.
        let mut a = full("");
        let mut base_a = a.clone();
        a.scanner_ip = "192.168.1.20".into();
        assert_eq!(a.save_merging(&mut base_a, &path).unwrap(), None, "nothing was set aside");
        let on_disk = Prefs::load(&path);
        assert_eq!(on_disk, a, "the whole settings are on disk, not only the changed field");
        assert!(!on_disk.record_raw && on_disk.default_project_folder.is_some() && on_disk.work_root.is_some() && on_disk.past_work_roots.len() == 1 && on_disk.export_folder.is_some());
        // A damaged file: set aside, and the whole settings written (not only the change).
        std::fs::write(&path, b"{ broken").unwrap();
        let mut b = full("10.0.0.5");
        let mut base_b = b.clone();
        b.scanner_ip = "10.0.0.6".into();
        let aside = b.save_merging(&mut base_b, &path).unwrap().expect("the damaged file is set aside");
        assert_eq!(std::fs::read(&aside).unwrap(), b"{ broken", "the damaged file is kept whole");
        assert_eq!(Prefs::load(&path), b, "the whole settings are on disk");
        assert!(!b.record_raw && b.default_project_folder.is_some(), "memory keeps every value too");
        // Valid JSON with a field of the wrong type: also set aside, not overwritten silently.
        std::fs::write(&path, br#"{"record_raw":"yes","future":{"x":1}}"#).unwrap();
        let mut c = full("10.0.0.7");
        let mut base_c = c.clone();
        c.scanner_ip = "10.0.0.8".into();
        let aside = c.save_merging(&mut base_c, &path).unwrap().expect("the wrong-typed file is set aside");
        assert_eq!(std::fs::read(&aside).unwrap(), br#"{"record_raw":"yes","future":{"x":1}}"#, "the wrong-typed file is kept whole");
        let on_disk = Prefs::load(&path);
        assert_eq!(on_disk, c, "the whole settings are on disk");
        assert!(!on_disk.record_raw, "the wrong-typed value did not survive into the new file");
        // An unreadable file (an I/O error, not "not found"): the save refuses and writes nothing.
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::write(&path, br#"{"record_raw":false}"#).unwrap();
            std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o000)).unwrap();
            let mut d = full("10.0.0.9");
            let mut base_d = d.clone();
            d.scanner_ip = "10.0.0.10".into();
            let err = d.save_merging(&mut base_d, &path).unwrap_err();
            assert!(err.contains("cannot be read"), "{err}");
            assert_eq!(d.scanner_ip, "10.0.0.10", "memory is untouched");
            std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
            assert_eq!(std::fs::read(&path).unwrap(), br#"{"record_raw":false}"#, "the unreadable file is not overwritten");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Review finding 4 (2026-12-27), first probe: two instances edited different items of one
    /// setting (what a bundle holds); the whole top-level key was replaced, so the first
    /// instance's tick was lost. Object values changed on both sides now merge field by field.
    #[test]
    fn two_instances_editing_different_items_of_one_setting_keep_both() {
        let dir = temp("subkeys");
        let path = dir.join("settings.json");
        std::fs::write(&path, b"{}").unwrap();
        let (mut a, _) = Prefs::load_full(&path);
        let (mut b, _) = Prefs::load_full(&path);
        let (mut base_a, mut base_b) = (a.clone(), b.clone());
        // A ticks the raw recordings, B unticks the keyframes; B saves first, then A.
        a.bundle_contents.set(scancraft_io::bundle::Item::RawRecordings, true);
        b.bundle_contents.set(scancraft_io::bundle::Item::Keyframes, false);
        b.save_merging(&mut base_b, &path).unwrap();
        a.save_merging(&mut base_a, &path).unwrap();
        let on_disk = Prefs::load(&path);
        assert!(on_disk.bundle_contents.includes(scancraft_io::bundle::Item::RawRecordings), "A's tick survives B's save: {on_disk:?}");
        assert!(!on_disk.bundle_contents.includes(scancraft_io::bundle::Item::Keyframes), "B's untick survives A's save: {on_disk:?}");
        assert!(a.bundle_contents.includes(scancraft_io::bundle::Item::RawRecordings) && !a.bundle_contents.includes(scancraft_io::bundle::Item::Keyframes), "A adopts both in memory");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Review finding 4, second probe: A set the unpack folder X and saved; B (whose baseline
    /// predates that) set Y and saved — X was in neither `work_root` nor `past_work_roots`
    /// any more, so crash recovery no longer looked there. A root the disk had is now remembered
    /// in the past roots when this save moves the root elsewhere.
    #[test]
    fn a_root_another_instance_set_is_remembered_when_this_save_moves_it() {
        let dir = temp("roots");
        let path = dir.join("settings.json");
        std::fs::write(&path, b"{}").unwrap();
        let (mut a, _) = Prefs::load_full(&path);
        let (mut b, _) = Prefs::load_full(&path);
        let (mut base_a, mut base_b) = (a.clone(), b.clone());
        let (x, y) = (dir.join("X"), dir.join("Y"));
        // A sets the root X and saves; B, started before that, sets Y and saves after.
        a.set_work_root(x.clone());
        a.save_merging(&mut base_a, &path).unwrap();
        b.set_work_root(y.clone());
        b.save_merging(&mut base_b, &path).unwrap();
        let on_disk = Prefs::load(&path);
        assert_eq!(on_disk.work_root(), y, "the later save's root is the one in use");
        assert!(on_disk.work_roots().iter().any(|r| same_path(r, &x)), "X is still looked in by crash recovery: {:?}", on_disk.work_roots());
        assert!(b.work_roots().iter().any(|r| same_path(r, &x)), "B remembers X in memory too: {:?}", b.work_roots());
        // And the other way round: A saves again (changing nothing about roots) and keeps Y.
        a.save_merging(&mut base_a, &path).unwrap();
        let on_disk = Prefs::load(&path);
        assert_eq!(on_disk.work_root(), y, "A adopts the root B set");
        assert!(on_disk.work_roots().iter().any(|r| same_path(r, &x)), "X is still remembered: {:?}", on_disk.work_roots());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The new settings load from an older file unchanged (all defaults) and round trip.
    #[test]
    fn the_settings_window_fields_load_from_older_files_and_round_trip() {
        let dir = temp("newfields");
        let path = dir.join("settings.json");
        std::fs::write(&path, br#"{"record_raw":false,"last_save_folder":"/tmp/x","last_save_bundle":true}"#).unwrap();
        let prefs = Prefs::load(&path);
        assert!(prefs.default_project_folder.is_none() && prefs.default_project_bundle.is_none());
        assert!(prefs.scanner_ip.is_empty() && prefs.marker_map_dir.is_none() && prefs.export_folder.is_none() && prefs.export_format.is_none());
        assert!(!prefs.record_raw && prefs.last_save_bundle == Some(true), "the older fields keep their meaning");
        let mut prefs = prefs;
        let mut base = prefs.clone();
        prefs.default_project_folder = Some(dir.join("Projects"));
        prefs.default_project_bundle = Some(true);
        prefs.scanner_ip = "10.0.0.5".into();
        prefs.marker_map_dir = Some(dir.join("maps"));
        prefs.export_folder = Some(dir.join("Out"));
        prefs.export_format = Some("stl_mesh".into());
        prefs.save_merging(&mut base, &path).unwrap();
        let back = Prefs::load(&path);
        assert_eq!(back, prefs);
        assert!(!back.record_raw, "the older fields survive the round trip");
        // An item of the bundle contents from a later version survives a save, a changed one too.
        std::fs::write(&path, br#"{"bundle_contents":{"thumbnails":true,"results":false}}"#).unwrap();
        let mut prefs = Prefs::load(&path);
        let mut base = prefs.clone();
        prefs.scanner_ip = "10.0.0.6".into();
        prefs.bundle_contents.raw_recordings = true;
        prefs.save_merging(&mut base, &path).unwrap();
        let disk: serde_json::Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(disk["bundle_contents"]["thumbnails"], serde_json::json!(true), "{disk}");
        assert_eq!(disk["bundle_contents"]["results"], serde_json::json!(false), "{disk}");
        assert_eq!(disk["bundle_contents"]["raw_recordings"], serde_json::json!(true), "{disk}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_folder_is_checked_for_writing_without_touching_its_files() {
        let dir = temp("writable");
        let inside = dir.join("inside");
        std::fs::create_dir_all(&inside).unwrap();
        std::fs::write(inside.join("keep.txt"), b"x").unwrap();
        assert_eq!(folder_writable(&inside), Ok(()));
        assert!(inside.join("keep.txt").is_file(), "nothing else is touched");
        let left: Vec<_> = std::fs::read_dir(&inside).unwrap().flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect();
        assert_eq!(left, ["keep.txt"], "the probe file is removed again: {left:?}");
        assert!(folder_writable(&dir.join("missing")).is_err(), "a folder that does not exist");
        let file = dir.join("a.txt");
        std::fs::write(&file, b"x").unwrap();
        assert!(folder_writable(&file).is_err(), "a file is not a folder");
        assert_eq!(create_folder(&dir.join("new/deep")), Ok(()));
        assert!(dir.join("new/deep").is_dir());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_marker_candidates_switch_is_kept_and_off_in_older_settings_files() {
        let dir = temp("candidates");
        let path = dir.join("settings.json");
        std::fs::write(&path, br#"{"record_raw":false}"#).unwrap();
        assert!(!Prefs::load(&path).show_marker_candidates, "a settings file from before the switch: off");
        let mut prefs = Prefs::load(&path);
        let mut base = prefs.clone();
        prefs.show_marker_candidates = true;
        prefs.save_merging(&mut base, &path).unwrap();
        let back = Prefs::load(&path);
        assert!(back.show_marker_candidates && !back.record_raw, "the switch is saved with the other settings");
        assert!(!back.other.contains_key("show_marker_candidates"), "a known field, not one of a later version");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn earlier_working_folder_roots_are_remembered() {
        let mut prefs = Prefs::default();
        let (a, b) = (PathBuf::from("E:/Work"), PathBuf::from("F:/Work"));
        prefs.set_work_root(a.clone());
        assert_eq!(prefs.work_roots(), vec![a.clone(), workdir::default_root()]);
        prefs.set_work_root(b.clone());
        prefs.set_work_root(b.clone());
        assert_eq!(prefs.work_roots(), vec![b.clone(), workdir::default_root(), a.clone()]);
        // Back to an earlier root: it is the one in use again, listed once.
        prefs.set_work_root(a.clone());
        assert_eq!(prefs.work_roots(), vec![a, workdir::default_root(), b]);
    }

    #[test]
    fn open_targets_are_told_apart() {
        let dir = temp("targets");
        assert_eq!(OpenTarget::of(&dir), None, "an empty folder is no project");
        std::fs::write(dir.join("Part.scancraft"), b"{}").unwrap();
        assert_eq!(OpenTarget::of(&dir.join("Part.scancraft")), Some(OpenTarget::Folder(dir.clone())));
        assert_eq!(OpenTarget::of(&dir), Some(OpenTarget::Folder(dir.clone())));
        let old = dir.join("old");
        std::fs::create_dir_all(&old).unwrap();
        std::fs::write(old.join("project.json"), b"{}").unwrap();
        assert_eq!(OpenTarget::of(&old.join("project.json")), Some(OpenTarget::Folder(old.clone())), "an older project by its project.json");
        std::fs::write(dir.join("Part.scancraftz"), b"zip").unwrap();
        assert_eq!(OpenTarget::of(&dir.join("Part.scancraftz")), Some(OpenTarget::Bundle(dir.join("Part.scancraftz"))));
        assert_eq!(OpenTarget::of(&dir.join("Missing.scancraftz")), None);
        assert!(same_path(&dir.join("a"), &dir.join("a").join("")));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn project_names_follow_windows_rules() {
        assert_eq!(name_problem("Bracket"), None);
        assert_eq!(name_problem("Bracket v1.2"), None, "dots are allowed");
        assert_eq!(name_problem("  Bracket  "), None, "spaces around are trimmed");
        assert_eq!(name_problem(""), Some("Enter a name"));
        assert_eq!(name_problem("   "), Some("Enter a name"));
        for bad in ["a/b", "a\\b", "a:b", "a*b", "a?b", "a\"b", "a<b", "a>b", "a|b", "a\u{1}b"] {
            assert!(name_problem(bad).is_some(), "{bad:?} is refused");
        }
        assert!(name_problem("Bracket.").is_some(), "no dot at the end");
        assert!(name_problem("CON").is_some() && name_problem("con").is_some() && name_problem("Con.txt").is_some(), "reserved, also with an extension");
        assert!(name_problem("PRN").is_some() && name_problem("AUX").is_some() && name_problem("NUL").is_some());
        assert!(name_problem("COM1").is_some() && name_problem("COM9").is_some() && name_problem("LPT1").is_some() && name_problem("LPT9").is_some());
        assert_eq!(name_problem("COM0"), None, "COM0 is not reserved");
        assert_eq!(name_problem("COM10"), None);
        assert_eq!(name_problem("Console"), None);
        assert!(name_problem(&"x".repeat(101)).is_some(), "at most 100 characters");
        assert_eq!(name_problem(&"x".repeat(100)), None);
    }

    #[test]
    fn save_folders_are_checked() {
        let dir = temp("folders");
        assert!(folder_problem("").is_some(), "empty");
        assert!(folder_problem("Scans").is_some(), "relative");
        assert!(folder_problem("./Scans").is_some(), "relative");
        let file = dir.join("a.txt");
        std::fs::write(&file, b"x").unwrap();
        assert!(folder_problem(&file.display().to_string()).unwrap().contains("is a file"));
        let project = dir.join("Part");
        std::fs::create_dir_all(&project).unwrap();
        std::fs::write(project.join("Part.scancraft"), b"{}").unwrap();
        assert_eq!(
            folder_problem(&project.display().to_string()).unwrap(),
            format!("{} is a project itself: choose the folder above it", project.display())
        );
        assert_eq!(folder_problem(&dir.display().to_string()), None, "an ordinary folder");
        assert_eq!(folder_problem(&dir.join("new").display().to_string()), None, "one that does not exist yet");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_target_is_made_from_folder_name_and_form() {
        let sep = std::path::MAIN_SEPARATOR;
        let dir = format!("C:{sep}Scans");
        let at = |name: &str, bundle: bool| save_target(&dir, name, bundle).display().to_string();
        assert_eq!(at("Bracket", false), format!("C:{sep}Scans{sep}Bracket"));
        assert_eq!(at("Bracket", true), format!("C:{sep}Scans{sep}Bracket.scancraftz"));
        assert_eq!(at("Bracket v1.2", true), format!("C:{sep}Scans{sep}Bracket v1.2.scancraftz"), "dots stay whole");
        assert_eq!(at("Bracket v1.2", false), format!("C:{sep}Scans{sep}Bracket v1.2"));
        assert_eq!(save_target("  C:/Scans  ", " Bracket ", false), PathBuf::from("C:/Scans").join("Bracket"), "trimmed");
        assert_eq!(save_target(&format!("\"{dir}\""), "Bracket", true).display().to_string(), format!("C:{sep}Scans{sep}Bracket.scancraftz"), "Explorer's quotes");
    }

    #[test]
    fn a_pasted_bundle_path_splits_into_folder_and_name() {
        let sep = std::path::MAIN_SEPARATOR;
        let dir = format!("C:{sep}Scans");
        let bundle = format!("{dir}{sep}Bracket v1.2.scancraftz");
        assert_eq!(split_bundle_path(&bundle), Some((PathBuf::from(&dir), "Bracket v1.2".to_string())));
        let upper = format!("\"{dir}{sep}Bracket.SCANCRAFTZ\"");
        assert_eq!(split_bundle_path(&upper), Some((PathBuf::from(&dir), "Bracket".to_string())));
        assert_eq!(split_bundle_path(&format!("{dir}{sep}Bracket")), None, "not a bundle path");
        assert_eq!(split_bundle_path("Bracket"), None);
    }

    #[test]
    fn a_missing_drive_falls_back_to_documents() {
        #[cfg(windows)]
        let gone = ('D'..='Z').rev().map(|d| PathBuf::from(format!("{d}:\\"))).find(|root| !root.exists()).expect("a free drive letter").join("Scans");
        #[cfg(not(windows))]
        let gone = PathBuf::from("/nonexistent-scancraft-drive-xyz/Scans");
        assert!(drive_missing(&gone), "{} is gone", gone.display());
        assert!(!drive_missing(&std::env::temp_dir()), "an existing drive");
        assert!(!drive_missing(Path::new("relative")), "a relative path is not a gone drive");
        let mut prefs = Prefs::default();
        assert_eq!(prefs.default_save_folder(), documents_dir());
        prefs.last_save_folder = Some(gone.clone());
        assert_eq!(prefs.default_save_folder(), documents_dir(), "the drive is gone: Documents/ScanCraft again");
        prefs.last_save_folder = Some(std::env::temp_dir());
        assert_eq!(prefs.default_save_folder(), std::env::temp_dir(), "the last folder while its drive is there");
        prefs.last_save_folder = Some(PathBuf::new());
        assert_eq!(prefs.default_save_folder(), documents_dir(), "an empty folder is no folder");
        // A default set in Settings wins over the last save's folder; a gone drive falls back.
        let dir = temp("defaultfolder");
        prefs.last_save_folder = Some(std::env::temp_dir());
        prefs.default_project_folder = Some(dir.join("Projects"));
        assert_eq!(prefs.default_save_folder(), dir.join("Projects"), "the default set in Settings");
        prefs.default_project_folder = Some(gone);
        assert_eq!(prefs.default_save_folder(), std::env::temp_dir(), "its drive is gone: the last save's folder");
        prefs.default_project_folder = Some(PathBuf::new());
        assert_eq!(prefs.default_save_folder(), std::env::temp_dir(), "an empty default is no default");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_last_save_folder_and_form_are_kept_in_older_settings_files() {
        let dir = temp("saveprefs");
        let path = dir.join("settings.json");
        std::fs::write(&path, br#"{"record_raw":false}"#).unwrap();
        let prefs = Prefs::load(&path);
        assert!(prefs.last_save_folder.is_none() && prefs.last_save_bundle.is_none(), "a settings file from before: no last save");
        let mut prefs = prefs;
        let mut base = prefs.clone();
        prefs.last_save_folder = Some(dir.join("Scans"));
        prefs.last_save_bundle = Some(true);
        prefs.save_merging(&mut base, &path).unwrap();
        let back = Prefs::load(&path);
        assert_eq!(back.last_save_folder.as_deref(), Some(dir.join("Scans").as_path()));
        assert_eq!(back.last_save_bundle, Some(true));
        assert!(!back.record_raw, "the other settings are kept");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
