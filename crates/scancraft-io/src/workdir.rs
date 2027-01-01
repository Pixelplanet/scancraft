//! Working folders: an opened bundle is unpacked into a folder (a temporary form-A project) and
//! all work goes there; *Save* writes it back into the bundle (`docs/open-issues.md` 4.1).
//!
//! ```text
//! <root>/<bundle name>-<id>/                    the working folder: a project folder
//! <root>/<bundle name>-<id>/.scancraft-work.json   its state (STATE_FILE)
//! ```
//!
//! `root` is a setting; [`default_root`] is under the user's local application data. The state
//! file names the bundle, the bundle's size and time stamp when it was opened (or last saved),
//! the owner (process id, host, process start) and when it was opened, and each extracted file's
//! size, time stamp and hashes ([`EntryState`]), which [`crate::bundle::save_back`] uses to copy
//! unchanged entries raw. It is written before anything is unpacked, so every working folder has
//! one.
//!
//! While a bundle is open its lock is held ([`crate::lock`]), so a second app or PC cannot open
//! it for writing. Closing ([`WorkFolder::close`]) removes the folder. A folder whose owner has
//! ended without closing it (a crash) is a *leftover*: [`leftovers`] lists them on the next start
//! with what changed in them, and the app offers to recover ([`WorkFolder::recover`]) or discard
//! ([`discard`]) each. A folder in use by a running app is listed as such and left alone. A
//! removal that stopped part-way (a file below the folder was held open) is never offered for
//! recovery: the next start finishes it.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::bundle::{self, Bundle, BundleContents, BundleReport, EntryState, Item};
use crate::lock::{self, Liveness, LockFile, Owner};
use crate::{fsutil, project, IoError};

/// The state file inside a working folder.
pub const STATE_FILE: &str = ".scancraft-work.json";
const STATE_FORMAT: u32 = 1;
/// Suffix of a working folder being removed.
const CLOSING_SUFFIX: &str = ".closing";

/// Whether the folder holds data of a save that was interrupted: a save folder whose record is
/// not confirmed absent (valid, unreadable, damaged or of a newer format). Such a folder is never
/// removed automatically and is offered for recovery instead, which settles the save first. A
/// save folder that was already set aside (`unfinished-save-*`) does not block: the settle told
/// the user what it holds and keeping or deleting it is their decision.
pub fn holds_save_data(dir: &Path) -> bool {
    fsutil::save_record_may_exist(dir)
}

/// `<local app data>/ScanCraft/work`.
pub fn default_root() -> PathBuf {
    fsutil::local_data_dir().join("ScanCraft").join("work")
}

/// The state file's content.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorkState {
    pub format: u32,
    /// The bundle (absolute path).
    pub bundle: PathBuf,
    /// The bundle's size and time stamp (ns since 1970) when it was opened or last saved: a
    /// different bundle there now was changed by someone else.
    pub bundle_size: u64,
    pub bundle_mtime_ns: u64,
    pub owner: Owner,
    /// When the bundle was opened, and last saved (s since 1970).
    pub opened: u64,
    #[serde(default)]
    pub saved: Option<u64>,
    /// Whether the folder holds the whole project: unpacking finished ([`WorkFolder::open`]),
    /// or the app wrote the project into a new folder ([`WorkFolder::project_written`]). An
    /// incomplete folder holds no work and only part of the bundle: it can only be discarded.
    #[serde(default)]
    pub complete: bool,
    #[serde(default)]
    pub entries: Vec<EntryState>,
    /// What the bundle holds (its manifest's contents when it was opened, or what the last save
    /// wrote); `None`: not known (no manifest, or no save yet).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contents: Option<BundleContents>,
    /// The folder is being removed ([`WorkFolder::close`], [`discard`]): a removal that stopped
    /// part-way is finished at the next start, never offered for recovery.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub closing: bool,
}

impl WorkState {
    /// Whether the bundle file is no longer the one opened or last saved (replaced, changed or
    /// deleted by someone else). A bundle that did not exist when the folder was made (a new
    /// bundle not saved yet) and still does not is unchanged.
    pub fn bundle_changed(&self) -> bool {
        match stamp(&self.bundle) {
            Some(now) => now != (self.bundle_size, self.bundle_mtime_ns),
            None => (self.bundle_size, self.bundle_mtime_ns) != (0, 0),
        }
    }

    /// What the bundle holds: as recorded, or (for a state without it) the items of the
    /// extracted entries.
    pub fn held_contents(&self) -> BundleContents {
        if let Some(c) = self.contents {
            return c;
        }
        let mut held = BundleContents::nothing();
        for item in self.entries.iter().filter_map(|e| bundle::classify(&e.path, &[])) {
            held.set(item, true);
        }
        held
    }
}

fn read_state(dir: &Path) -> Result<WorkState, IoError> {
    let path = dir.join(STATE_FILE);
    let state: WorkState = serde_json::from_slice(&fs::read(&path)?).map_err(|e| IoError::Parse(format!("{}: {e}", path.display())))?;
    if state.format > STATE_FORMAT {
        return Err(IoError::Unsupported(format!("{}: written by a newer version", path.display())));
    }
    Ok(state)
}

fn write_state(dir: &Path, state: &WorkState) -> Result<(), IoError> {
    let json = serde_json::to_vec_pretty(state).map_err(|e| IoError::Parse(e.to_string()))?;
    fsutil::atomic_write(&dir.join(STATE_FILE), &json)
}

/// Size and time stamp of a file, `None` when it does not exist.
fn stamp(path: &Path) -> Option<(u64, u64)> {
    fs::metadata(path).ok().map(|m| (m.len(), fsutil::mtime_ns(&m)))
}

/// Files of `dir` that differ from `entries`: changed, new or deleted (sorted). A file with the
/// recorded size but another time stamp is hashed. The files of a pass deleted from the project
/// stay in the folder (Undo) and the bundle leaves them out; a save records their state all the
/// same ([`crate::bundle::save_back`]), so one unchanged since the save is not a change while one
/// written after it (a continued pass's recording) is — it may be the only copy of that scan. A
/// file of a deleted pass that is gone is not a change either: nothing of it is left to recover.
/// (A folder last saved by a version that recorded no such state reads every file of a deleted
/// pass as new — kept and asked about, never removed unasked.)
pub fn changed_files(dir: &Path, entries: &[EntryState]) -> Result<Vec<String>, IoError> {
    let mut changed = Vec::new();
    let mut seen = std::collections::HashSet::new();
    let recorded: std::collections::HashMap<&str, &EntryState> = entries.iter().map(|e| (e.path.as_str(), e)).collect();
    // The passes deleted from the project (`deleted_passes` in its project file): a recorded file
    // of one that is gone from the folder is not a change (nothing of it is left to recover). An
    // unreadable project file: no filter.
    let deleted: std::collections::HashSet<u32> = project::locate(dir)
        .ok()
        .and_then(|l| project::read_project_file(&l.file).ok())
        .map(|f| f.deleted_passes().into_iter().collect())
        .unwrap_or_default();
    let of_deleted_pass = |rel: &str| rel.split_once('/').and_then(|(first, _)| bundle::pass_id(first)).is_some_and(|id| deleted.contains(&id));
    for f in fsutil::walk_files(dir)? {
        if bundle::classify(&f.rel, &[]).is_none() {
            continue;
        }
        seen.insert(f.rel.clone());
        let same = match recorded.get(f.rel.as_str()) {
            Some(e) if e.size != f.size => false,
            Some(e) if e.mtime_ns == f.mtime_ns && f.mtime_ns != 0 => true,
            Some(e) => sha256_of(&f.path)? == e.sha256,
            None => false,
        };
        if !same {
            changed.push(f.rel);
        }
    }
    changed.extend(entries.iter().filter(|e| !seen.contains(&e.path) && !of_deleted_pass(&e.path)).map(|e| e.path.clone()));
    changed.sort();
    Ok(changed)
}

fn sha256_of(path: &Path) -> Result<String, IoError> {
    use sha2::{Digest, Sha256};
    let mut hasher = Sha256::new();
    std::io::copy(&mut std::io::BufReader::new(fs::File::open(path)?), &mut hasher)?;
    Ok(hasher.finalize().iter().map(|b| format!("{b:02x}")).collect())
}

/// The folder a new bundle goes into. Created here, inside the save job, not when the target is
/// chosen: only when the save really goes ahead (the conflict and lock questions are answered by
/// then). A folder that cannot be created says so in plain words, naming it.
///
/// Returns the folders it created, innermost first: when the save fails later they are removed
/// again ([`remove_created_folders`]). A folder that was there before is not on the list.
fn create_bundle_folder(dest: &Path) -> Result<Vec<PathBuf>, IoError> {
    let Some(parent) = dest.parent().filter(|p| !p.as_os_str().is_empty()) else {
        return Ok(Vec::new());
    };
    let mut created = Vec::new();
    let mut probe = Some(parent);
    while let Some(p) = probe {
        if p.exists() {
            break;
        }
        created.push(p.to_path_buf());
        probe = p.parent();
    }
    if let Err(e) = fs::create_dir_all(parent) {
        // A creation that stopped part-way is undone as far as it went (only empty folders go).
        remove_created_folders(&created);
        // Without the "(os error N)" tail: the status line names the folder and the reason.
        let reason = e.to_string();
        let reason = match reason.rfind(" (os error") {
            Some(i) if reason.ends_with(')') => &reason[..i],
            _ => &reason,
        };
        return Err(IoError::CannotCreateFolder(format!("The folder {} could not be created: {reason}", parent.display())));
    }
    Ok(created)
}

/// Removes the folders [`create_bundle_folder`] created, innermost first, only while they are
/// empty: a folder that holds anything (a lock file not yet let go, a file someone put there)
/// stays, and nothing inside a folder is ever removed.
fn remove_created_folders(created: &[PathBuf]) {
    for dir in created {
        if let Err(e) = fs::remove_dir(dir) {
            if e.kind() != io::ErrorKind::NotFound {
                log::debug!("could not remove the folder {} a failed save created: {e}", dir.display());
            }
        }
    }
}

/// A new, empty folder `<root>/<stem>-<id>`.
fn create_unique(root: &Path, stem: &str) -> Result<PathBuf, IoError> {
    fs::create_dir_all(root)?;
    let seed = fsutil::system_ns(std::time::SystemTime::now()) ^ (u64::from(std::process::id()) << 32);
    for k in 0..1000u64 {
        let id = (seed.wrapping_add(k.wrapping_mul(0x9E37_79B9_7F4A_7C15)) >> 8) as u32;
        let dir = root.join(format!("{stem}-{id:08x}"));
        match fs::create_dir(&dir) {
            Ok(()) => return Ok(dir),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e.into()),
        }
    }
    Err(IoError::Io(std::io::Error::new(std::io::ErrorKind::AlreadyExists, format!("no free working folder name in {}", root.display()))))
}

/// An opened bundle's working folder. Dropping it without [`WorkFolder::close`] keeps the folder
/// (the next start lists it as a leftover) and releases the bundle's lock. While it exists it
/// marks its folder in the process registry of held project locks ([`lock::mark_lock_held`]):
/// a save into it runs under the bundle's lock, and a settle there must know that a save record
/// of another host is over.
#[derive(Debug)]
pub struct WorkFolder {
    dir: PathBuf,
    state: WorkState,
    lock: LockFile,
    /// Files that already read as unsaved changes when the folder was opened (a recovered
    /// folder's changes): a save gives them no freshly recorded state, so they keep reading as
    /// changes — they go into no bundle, and recording them would mark them as saved.
    open_changed: Vec<String>,
}

impl WorkFolder {
    /// Puts a finished folder together and marks it as a project this process holds the lock for.
    fn marked(dir: PathBuf, state: WorkState, lock: LockFile) -> WorkFolder {
        lock::mark_lock_held(&dir);
        let open_changed = changed_files(&dir, &state.entries).unwrap_or_default();
        WorkFolder { dir, state, lock, open_changed }
    }
    /// Opens `bundle` into a new working folder under `root`: locks the bundle, checks the
    /// project file (a newer or broken one is refused before anything is unpacked), checks the
    /// drive of `root` has room for the unpacked files, and unpacks everything. On failure
    /// nothing is left behind.
    pub fn open(bundle_path: &Path, root: &Path) -> Result<WorkFolder, IoError> {
        let bundle_path = std::path::absolute(bundle_path)?;
        let lock = LockFile::lock_project(&bundle_path)?;
        WorkFolder::open_with_lock(&bundle_path, root, lock)
    }

    /// [`WorkFolder::open`] of a bundle whose lock `holder` has (on another computer), after the
    /// user confirmed taking it over ([`LockFile::take_over_from`]: refused when someone else
    /// holds it by now, or a running ScanCraft on this computer).
    pub fn open_taking_over(bundle_path: &Path, root: &Path, holder: &Owner) -> Result<WorkFolder, IoError> {
        let bundle_path = std::path::absolute(bundle_path)?;
        let lock = LockFile::take_over_from(&LockFile::path_for(&bundle_path), holder)?;
        WorkFolder::open_with_lock(&bundle_path, root, lock)
    }

    /// [`WorkFolder::open`] with the bundle's lock already taken (by the caller, who may have had
    /// to ask the user first). `lock` must be the bundle's ([`LockFile::path_for`]).
    pub fn open_with_lock(bundle_path: &Path, root: &Path, lock: LockFile) -> Result<WorkFolder, IoError> {
        let bundle_path = std::path::absolute(bundle_path)?;
        if std::path::absolute(lock.path())? != LockFile::path_for(&bundle_path) {
            return Err(IoError::Unsupported(format!("{} is not the lock of {}", lock.path().display(), bundle_path.display())));
        }
        let mut bundle = Bundle::open(&bundle_path)?;
        bundle.read_project()?;
        fs::create_dir_all(root)?;
        fsutil::check_free_space(root, bundle.total_size())?;
        let stem = bundle_path.file_stem().and_then(|s| project::file_stem_for(&s.to_string_lossy())).unwrap_or_else(|| "Project".into());
        let dir = create_unique(root, &stem)?;
        let (bundle_size, bundle_mtime_ns) = stamp(&bundle_path).unwrap_or_default();
        let mut state = WorkState {
            format: STATE_FORMAT,
            bundle: bundle_path,
            bundle_size,
            bundle_mtime_ns,
            owner: lock.owner().clone(),
            opened: fsutil::unix_now(),
            saved: None,
            complete: false,
            entries: Vec::new(),
            contents: bundle.manifest().map(|m| m.contents),
            closing: false,
        };
        let unpacked = (|| {
            write_state(&dir, &state)?;
            state.entries = bundle.extract_to(&dir)?;
            state.complete = true;
            write_state(&dir, &state)
        })();
        if let Err(e) = unpacked {
            let _ = fs::remove_dir_all(&dir);
            return Err(e);
        }
        Ok(WorkFolder::marked(dir, state, lock))
    }

    /// A new, empty working folder under `root` for a bundle that does not exist yet (*Save as
    /// Bundle…* of a project that is not a bundle): locks `dest`, and records it as the folder's
    /// bundle. The app writes the project into [`WorkFolder::dir`], calls
    /// [`WorkFolder::project_written`], then [`WorkFolder::save`] writes the bundle. Until the
    /// project is written the folder counts as incomplete (a crash before that leaves a folder
    /// that can only be discarded); after it, a crash (also one while the bundle is written)
    /// leaves a folder that is offered for recovery, since for a new project it is the only copy.
    /// `dest` may exist: the first save replaces it.
    pub fn create(dest: &Path, root: &Path) -> Result<WorkFolder, IoError> {
        let dest = std::path::absolute(dest)?;
        let created = create_bundle_folder(&dest)?;
        let result = (|| {
            let lock = LockFile::lock_project(&dest)?;
            let stem = dest.file_stem().and_then(|s| project::file_stem_for(&s.to_string_lossy())).unwrap_or_else(|| "Project".into());
            let dir = create_unique(root, &stem)?;
            let (bundle_size, bundle_mtime_ns) = stamp(&dest).unwrap_or_default();
            let state = WorkState {
                format: STATE_FORMAT,
                bundle: dest,
                bundle_size,
                bundle_mtime_ns,
                owner: lock.owner().clone(),
                opened: fsutil::unix_now(),
                saved: None,
                complete: false,
                entries: Vec::new(),
                contents: None,
                closing: false,
            };
            if let Err(e) = write_state(&dir, &state) {
                let _ = fs::remove_dir_all(&dir);
                return Err(e);
            }
            Ok(WorkFolder::marked(dir, state, lock))
        })();
        if result.is_err() {
            // The save did not happen (the lock is let go with the closure): the folders it
            // created go again, only while they are empty.
            remove_created_folders(&created);
        }
        result
    }

    /// Takes over a leftover working folder (its owner ended without closing it): takes the
    /// bundle's lock (refused while another running app holds it) and becomes its owner. Refused
    /// for a folder still in use, for one whose unpacking did not finish, and for one being
    /// removed — unless it holds data of a save that was interrupted ([`holds_save_data`]): that
    /// folder may hold the only copy of the work and is offered for recovery, which settles the
    /// save first and then marks the folder as written.
    pub fn recover(dir: &Path) -> Result<WorkFolder, IoError> {
        let mut state = read_state(dir)?;
        if !state.owner.is_this_process() && state.owner.liveness() != Liveness::Dead {
            return Err(IoError::Locked { path: dir.to_path_buf(), owner: Some(Box::new(state.owner.clone())) });
        }
        let save_data = holds_save_data(dir);
        if state.closing && !save_data {
            return Err(IoError::Unsupported(format!("{}: it was being removed when ScanCraft ended; discard it", dir.display())));
        }
        if !state.complete && !save_data {
            return Err(IoError::Unsupported(format!("{}: unpacking stopped part-way, so it holds no changes; discard it and open the bundle again", dir.display())));
        }
        let lock = LockFile::lock_project(&state.bundle)?;
        state.owner = lock.owner().clone();
        // A folder recovered although it was being removed is not being removed any more.
        state.closing = false;
        write_state(dir, &state)?;
        Ok(WorkFolder::marked(dir.to_path_buf(), state, lock))
    }

    /// For a folder made by [`WorkFolder::create`]: the app has written the whole project into
    /// it (its project file last), so from now on it holds work and is recovered after a crash.
    /// Refused while the folder has no project file.
    pub fn project_written(&mut self) -> Result<(), IoError> {
        self.project_file()?;
        self.state.complete = true;
        write_state(&self.dir, &self.state)
    }

    /// The working folder (a project folder: open it with [`project::load_project`]).
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// The bundle's lock (it says whose lock it replaced, if any: [`LockFile::replaced`]).
    pub fn lock(&self) -> &LockFile {
        &self.lock
    }

    pub fn bundle(&self) -> &Path {
        &self.state.bundle
    }

    pub fn state(&self) -> &WorkState {
        &self.state
    }

    /// The project file in the working folder.
    pub fn project_file(&self) -> Result<PathBuf, IoError> {
        project::locate(&self.dir).map(|l| l.file)
    }

    /// Files changed since the bundle was opened or last saved.
    pub fn changed_files(&self) -> Result<Vec<String>, IoError> {
        changed_files(&self.dir, &self.state.entries)
    }

    /// Whether the bundle file is no longer the one opened or last saved (replaced, changed or
    /// deleted by someone else).
    pub fn bundle_changed(&self) -> bool {
        self.state.bundle_changed()
    }

    /// What the bundle holds now (see [`WorkState::held_contents`]). A plain *Save* keeps all of
    /// it: the working folder is the only other copy, and it is removed when the tab closes.
    pub fn held_contents(&self) -> BundleContents {
        self.state.held_contents()
    }

    /// Makes sure this folder holds its bundle's lock again before writing the bundle. A lock
    /// that another app took over (Take Over on another computer) and has since let go is taken
    /// again, as a project folder's is; one that someone else holds now is refused with
    /// [`IoError::Locked`] naming them.
    pub fn relock(&mut self) -> Result<(), IoError> {
        if self.lock.is_held() {
            return Ok(());
        }
        let again = LockFile::lock_project(&self.state.bundle).map_err(|e| match e {
            // (A lock file being written right now has no holder to name yet.)
            IoError::Locked { owner: None, .. } => IoError::Locked { path: self.lock.path().to_path_buf(), owner: lock::holder(self.lock.path()).map(Box::new) },
            other => other,
        })?;
        self.lock = again;
        Ok(())
    }

    /// *Save*: writes the working folder back into its bundle. Refused with
    /// [`IoError::Conflict`] when the bundle was changed by someone else since it was opened or
    /// last saved ([`WorkFolder::save_overwriting`] replaces it anyway), and with
    /// [`IoError::Locked`] when someone else holds its lock now (a lock taken over and let go
    /// again is taken back: [`WorkFolder::relock`]).
    pub fn save(&mut self, contents: &BundleContents) -> Result<BundleReport, IoError> {
        self.relock()?;
        if self.state.bundle.exists() && self.bundle_changed() {
            return Err(IoError::Conflict(format!("{} was changed by someone else since it was opened; saving would replace that version", self.state.bundle.display())));
        }
        let dest = self.state.bundle.clone();
        self.write_to(&dest, contents)
    }

    /// *Save* over a bundle that was changed by someone else (after the user confirmed).
    pub fn save_overwriting(&mut self, contents: &BundleContents) -> Result<BundleReport, IoError> {
        self.relock()?;
        let dest = self.state.bundle.clone();
        self.write_to(&dest, contents)
    }

    /// *Save as Bundle…*: writes the working folder into another bundle (unchanged entries still
    /// copied raw from the current one), which this folder then belongs to; the old bundle is
    /// left as it is and unlocked.
    pub fn save_as(&mut self, dest: &Path, contents: &BundleContents) -> Result<BundleReport, IoError> {
        let dest = std::path::absolute(dest)?;
        if dest == self.state.bundle {
            return self.save(contents);
        }
        let created = create_bundle_folder(&dest)?;
        let result = (|| {
            let lock = LockFile::lock_project(&dest)?;
            let report = self.write_to(&dest, contents)?;
            self.lock = lock;
            Ok(report)
        })();
        if result.is_err() {
            // The lock is let go with the closure; the folders this save created go again.
            remove_created_folders(&created);
        }
        result
    }

    fn write_to(&mut self, dest: &Path, contents: &BundleContents) -> Result<BundleReport, IoError> {
        let (report, entries) = bundle::save_back(&self.dir, &self.state.bundle, &self.state.entries, &self.open_changed, dest, contents)?;
        let (size, mtime) = stamp(dest).unwrap_or_default();
        self.state.bundle = dest.to_path_buf();
        self.state.bundle_size = size;
        self.state.bundle_mtime_ns = mtime;
        self.state.entries = entries;
        self.state.contents = Some(*contents);
        self.state.saved = Some(fsutil::unix_now());
        // A folder made by [`WorkFolder::create`] is complete once its bundle exists.
        self.state.complete = true;
        write_state(&self.dir, &self.state)?;
        Ok(report)
    }

    /// *Save As Project Folder*: copies the working folder into `dest` as a normal project folder
    /// (form A) and returns its project file. `dest` must not hold a project already. The project
    /// file is copied last, so an interrupted copy is not a project. The working folder stays
    /// (the app closes it when it switches the tab to `dest`).
    pub fn save_as_folder(&self, dest: &Path) -> Result<PathBuf, IoError> {
        if project::locate(dest).is_ok() {
            return Err(IoError::Unsupported(format!("{} already holds a project", dest.display())));
        }
        let project_file = self.project_file()?;
        let files: Vec<_> = fsutil::walk_files(&self.dir)?.into_iter().filter(|f| bundle::classify(&f.rel, &[]).is_some()).collect();
        fs::create_dir_all(dest)?;
        fsutil::check_free_space(dest, files.iter().map(|f| f.size).sum())?;
        let (last, rest): (Vec<_>, Vec<_>) = files.into_iter().partition(|f| f.path == project_file);
        for f in rest.iter().chain(&last) {
            let target = dest.join(&f.rel);
            if let Some(parent) = target.parent() {
                fs::create_dir_all(parent)?;
            }
            fs::copy(&f.path, &target)?;
        }
        Ok(dest.join(project_file.file_name().unwrap_or_default()))
    }

    /// Closes the working folder: removes it (unsaved changes are lost) and unlocks the bundle.
    pub fn close(self) -> Result<(), IoError> {
        remove_working_folder(&self.dir)
    }
}

impl Drop for WorkFolder {
    fn drop(&mut self) {
        lock::unmark_lock_held(&self.dir);
    }
}

/// A bundle unpacked only to be read (Add Project of a bundle, Open Read-Only): no lock is taken,
/// so it also works while the bundle is open elsewhere, and nothing is ever written back. The
/// folder is removed when this is dropped. Its state file marks it as being removed from the
/// start, so a crash while it exists leaves a folder the next start removes without asking
/// ([`LeftoverStatus::Closing`]); while this app runs it is in use and left alone.
#[derive(Debug)]
pub struct UnpackedCopy {
    dir: PathBuf,
    bundle: PathBuf,
}

impl UnpackedCopy {
    /// Unpacks `bundle_path` into a new folder under `root` (checks as [`WorkFolder::open`]:
    /// a newer or broken project file is refused before anything is unpacked, and the drive
    /// must have room). On failure nothing is left behind.
    pub fn unpack(bundle_path: &Path, root: &Path) -> Result<UnpackedCopy, IoError> {
        let bundle_path = std::path::absolute(bundle_path)?;
        let mut bundle = Bundle::open(&bundle_path)?;
        bundle.read_project()?;
        fs::create_dir_all(root)?;
        fsutil::check_free_space(root, bundle.total_size())?;
        let stem = bundle_path.file_stem().and_then(|s| project::file_stem_for(&s.to_string_lossy())).unwrap_or_else(|| "Project".into());
        let dir = create_unique(root, &format!("{stem}-copy"))?;
        let (bundle_size, bundle_mtime_ns) = stamp(&bundle_path).unwrap_or_default();
        let state = WorkState {
            format: STATE_FORMAT,
            bundle: bundle_path.clone(),
            bundle_size,
            bundle_mtime_ns,
            owner: Owner::this_process(),
            opened: fsutil::unix_now(),
            saved: None,
            complete: false,
            entries: Vec::new(),
            contents: None,
            closing: true,
        };
        let unpacked = write_state(&dir, &state).and_then(|()| bundle.extract_to(&dir).map(drop));
        if let Err(e) = unpacked {
            let _ = fs::remove_dir_all(&dir);
            return Err(e);
        }
        Ok(UnpackedCopy { dir, bundle: bundle_path })
    }

    /// The unpacked project folder.
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    pub fn bundle(&self) -> &Path {
        &self.bundle
    }
}

impl Drop for UnpackedCopy {
    fn drop(&mut self) {
        if let Err(e) = remove_working_folder(&self.dir) {
            log::warn!("could not remove the unpacked copy {}: {e}", self.dir.display());
        }
    }
}

/// Copies the files of `item` (for example [`Item::RawRecordings`], which the app does not write
/// itself) from the project folder `from` into the project folder `to`, where `to` has no file
/// of that name yet. Used when a project is saved as another form (folder to bundle, bundle to
/// folder) from memory: the app writes everything it holds, and this brings along what it does
/// not hold. Returns the files copied; when one cannot be, those before it are removed again.
pub fn copy_item_files(from: &Path, to: &Path, item: Item) -> Result<Vec<PathBuf>, IoError> {
    let raw = match project::locate(from) {
        Ok(l) => project::read_project_file(&l.file).map(|p| bundle::raw_recording_paths(&p)).unwrap_or_default(),
        Err(_) => Vec::new(),
    };
    let files: Vec<_> = fsutil::walk_files(from)?.into_iter().filter(|f| bundle::classify(&f.rel, &raw) == Some(item) && !to.join(&f.rel).exists()).collect();
    fsutil::check_free_space(to, files.iter().map(|f| f.size).sum())?;
    let mut copied = Vec::with_capacity(files.len());
    for f in &files {
        let target = to.join(&f.rel);
        copied.push(target.clone());
        let copy = target.parent().map_or(Ok(()), fs::create_dir_all).and_then(|_| fs::copy(&f.path, &target));
        if let Err(e) = copy {
            remove_copies(&copied);
            return Err(IoError::Io(io::Error::new(e.kind(), format!("{}: {e}", f.path.display()))));
        }
    }
    Ok(copied)
}

/// Copies the whole folders of the pass ids in `ids` (pass folders the project file does not
/// name: scans recorded but never saved) from the project folder `from` into `to`, where `to`
/// has no file of that name yet. Unlike [`copy_item_files`], which brings one item, this brings
/// everything of those folders (raw streams, capture record, calibration): a save must not
/// leave a never-saved scan without the settings to replay it. Returns the files copied; when
/// one cannot be, those before it are removed again.
pub fn copy_pass_folders(from: &Path, to: &Path, ids: &[u32]) -> Result<Vec<PathBuf>, IoError> {
    let mut copied = Vec::new();
    for id in ids {
        let rel = project::pass_dir(*id);
        let src = from.join(&rel);
        if !src.is_dir() {
            continue;
        }
        let files: Vec<_> = fsutil::walk_files(&src)?.into_iter().filter(|f| !to.join(&rel).join(&f.rel).exists()).collect();
        fsutil::check_free_space(to, files.iter().map(|f| f.size).sum())?;
        for f in &files {
            let target = to.join(&rel).join(&f.rel);
            copied.push(target.clone());
            let copy = target.parent().map_or(Ok(()), fs::create_dir_all).and_then(|_| fs::copy(&f.path, &target));
            if let Err(e) = copy {
                remove_copies(&copied);
                return Err(IoError::Io(io::Error::new(e.kind(), format!("{}: {e}", f.path.display()))));
            }
        }
    }
    Ok(copied)
}

/// Removes the files [`copy_item_files`] has made (one that was not begun is not there).
pub fn remove_copies(copied: &[PathBuf]) {
    for path in copied {
        match fs::remove_file(path) {
            Err(e) if e.kind() != io::ErrorKind::NotFound => log::warn!("could not remove {}: {e}", path.display()),
            _ => {}
        }
    }
}

/// Moves the set-aside save folders inside `dir` out beside it, so removing the working folder
/// never deletes one the settle told the user to keep (F12: "keep that folder until the project
/// has been checked"). Same drive (beside), so each move is one rename; a name that is taken
/// gets a suffix. The first error stops the removal — the folder stays with its save folders.
fn move_set_aside_out(dir: &Path) -> Result<(), IoError> {
    let Some(parent) = dir.parent() else { return Ok(()) };
    for entry in fs::read_dir(dir)?.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        if !name.starts_with(fsutil::SET_ASIDE_PREFIX) {
            continue;
        }
        let path = entry.path();
        // A folder with neither the save's record nor the old files of its swap holds only staged
        // files of a save that never replaced anything: its own sentence says it can be deleted,
        // so it goes with the working folder instead of being kept beside it (save-core-5).
        if fsutil::save::set_aside_is_expendable(&path) {
            fs::remove_dir_all(&path)?;
            continue;
        }
        let mut target = parent.join(&name);
        for n in 1..1000u32 {
            if !target.exists() {
                break;
            }
            target = parent.join(format!("{name}-{n}"));
        }
        fs::rename(&path, &target)?;
        log::info!("the set-aside folder {} was kept as {}", path.display(), target.display());
    }
    Ok(())
}

/// Removes a working folder: renamed to `<dir>.closing` first, so a removal that stops part-way
/// (a file held open) never leaves something that looks like a working folder with work in it.
/// When the rename keeps failing (on Windows: a file below the folder is open), the folder is
/// marked as closing in its state and removed in place, the state file last: a removal that
/// stops part-way still has its state, and the next start finishes it
/// ([`LeftoverStatus::Closing`]).
fn remove_working_folder(dir: &Path) -> Result<(), IoError> {
    // A folder that may hold data of a save that was interrupted is never removed here: the save
    // is finished on recovery (or on the next save) first.
    if holds_save_data(dir) {
        return Err(IoError::Unsupported(format!(
            "{} holds a save that was interrupted; open or save the project so the save is finished, then remove the folder",
            dir.display()
        )));
    }
    // Set-aside save folders are kept: they move out beside the working folder first (F12).
    move_set_aside_out(dir)?;
    let mut closing = dir.as_os_str().to_os_string();
    closing.push(CLOSING_SUFFIX);
    let closing = PathBuf::from(closing);
    for attempt in 0..3 {
        if fs::rename(dir, &closing).is_ok() {
            fs::remove_dir_all(&closing)?;
            return Ok(());
        }
        if attempt < 2 {
            std::thread::sleep(std::time::Duration::from_millis(100));
        }
    }
    if let Ok(mut state) = read_state(dir) {
        state.closing = true;
        write_state(dir, &state)?;
    }
    remove_in_place(dir)
}

/// Removes everything in `dir` but its state file (as much as can be removed), then the state
/// file and `dir`. On the first error the state file stays.
fn remove_in_place(dir: &Path) -> Result<(), IoError> {
    let mut first: Option<std::io::Error> = None;
    for entry in fs::read_dir(dir)?.flatten() {
        if entry.file_name() == STATE_FILE {
            continue;
        }
        let path = entry.path();
        let removed = if entry.file_type().is_ok_and(|t| t.is_dir()) { fs::remove_dir_all(&path) } else { fs::remove_file(&path) };
        if let Err(e) = removed {
            first.get_or_insert(e);
        }
    }
    if let Some(e) = first {
        return Err(e.into());
    }
    let state = dir.join(STATE_FILE);
    if state.exists() {
        fs::remove_file(&state)?;
    }
    fs::remove_dir(dir)?;
    Ok(())
}

/// A working folder found under the root.
#[derive(Debug, Clone, PartialEq)]
pub struct Leftover {
    pub dir: PathBuf,
    pub state: Option<WorkState>,
    pub status: LeftoverStatus,
}

#[derive(Debug, Clone, PartialEq)]
pub enum LeftoverStatus {
    /// Its owner is running (this app, another one, or on another computer, which cannot be
    /// checked): leave it alone.
    InUse(Owner),
    /// Its owner ended without closing it. `changed`: files changed since the last save (empty:
    /// nothing to recover); `bundle_changed`: the bundle was changed by someone else since.
    Orphaned { changed: Vec<String>, bundle_changed: bool },
    /// Unpacking stopped part-way (or a new bundle's project was never written): nothing to
    /// recover, discard it.
    Incomplete,
    /// A removal that stopped part-way (a file was held open): nothing to recover, remove it.
    Closing,
    /// No readable state: discard it.
    Damaged(String),
}

/// The working folders under `root` (none when it does not exist).
pub fn leftovers(root: &Path) -> Vec<Leftover> {
    let Ok(dirs) = fs::read_dir(root) else { return Vec::new() };
    let mut out: Vec<Leftover> = dirs
        .flatten()
        .filter(|e| e.file_type().is_ok_and(|t| t.is_dir()))
        .map(|e| {
            let dir = e.path();
            // Save folders and set-aside ones are not working folders: the settle of the project
            // they belong to handles them, and a set-aside one is kept, never listed as damaged.
            if fsutil::is_save_folder_name(&dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default()) {
                return None;
            }
            if dir.to_string_lossy().ends_with(CLOSING_SUFFIX) && !holds_save_data(&dir) {
                return Some(Leftover { dir, state: None, status: LeftoverStatus::Closing });
            }
            let state = match read_state(&dir) {
                Ok(s) => s,
                Err(e) => return Some(Leftover { dir, state: None, status: LeftoverStatus::Damaged(e.to_string()) }),
            };
            let status = if state.owner.is_this_process() || state.owner.liveness() != Liveness::Dead {
                LeftoverStatus::InUse(state.owner.clone())
            } else if holds_save_data(&dir) {
                // A save was recorded here (or its record cannot be read) and the app ended
                // before the save was finished: the folder may hold the only copy of the work.
                // Offered for recovery, which settles the save first — never auto-discarded and
                // never counted as incomplete.
                let changed = changed_files(&dir, &state.entries).unwrap_or_else(|e| vec![format!("(cannot be checked: {e})")]);
                LeftoverStatus::Orphaned { changed, bundle_changed: state.bundle_changed() }
            } else if state.closing {
                LeftoverStatus::Closing
            } else if !state.complete {
                LeftoverStatus::Incomplete
            } else {
                let changed = changed_files(&dir, &state.entries).unwrap_or_else(|e| vec![format!("(cannot be checked: {e})")]);
                LeftoverStatus::Orphaned { changed, bundle_changed: state.bundle_changed() }
            };
            Some(Leftover { dir, state: Some(state), status })
        })
        .flatten()
        .collect();
    out.sort_by(|a, b| a.dir.cmp(&b.dir));
    out
}

/// Removes a leftover working folder. Refused for one in use, for one that holds data of a save
/// that was interrupted ([`holds_save_data`]: recover it first), and for a folder that is not a
/// working folder (no state file, not a stopped removal).
pub fn discard(dir: &Path) -> Result<(), IoError> {
    if holds_save_data(dir) {
        return Err(IoError::Unsupported(format!(
            "{} holds a save that was interrupted; recover it first, then discard it",
            dir.display()
        )));
    }
    if dir.to_string_lossy().ends_with(CLOSING_SUFFIX) {
        // Set-aside save folders are kept: they move out beside the folder first (F12).
        move_set_aside_out(dir)?;
        fs::remove_dir_all(dir)?;
        return Ok(());
    }
    if !dir.join(STATE_FILE).is_file() {
        return Err(IoError::NotAProject(format!("{} is not a working folder", dir.display())));
    }
    if let Ok(state) = read_state(dir) {
        if state.owner.is_this_process() || state.owner.liveness() != Liveness::Dead {
            return Err(IoError::Locked { path: dir.to_path_buf(), owner: Some(Box::new(state.owner)) });
        }
    }
    remove_working_folder(dir)
}

/// Marks a leftover working folder as complete (save-core-3): a recovery settled an interrupted
/// first save, so the project is in the folder now and the next start must offer it as orphaned
/// work instead of calling it incomplete and offering only to delete it. Keeps its owner (the
/// dead one of the crash) and clears a removal that never happened.
pub fn mark_complete(dir: &Path) -> Result<(), IoError> {
    let mut state = read_state(dir)?;
    state.complete = true;
    state.closing = false;
    write_state(dir, &state)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bundle::tests::{sample_project, temp};

    /// A process id that can never belong to a live process on Windows or Unix.
    const NEVER_A_PID: u32 = 0xFFFF_FFFC;

    fn dead_pid() -> u32 {
        NEVER_A_PID
    }

    fn sample_bundle(dir: &Path) -> PathBuf {
        let project = dir.join("Bracket");
        sample_project(&project);
        let bundle = dir.join("Bracket.scancraftz");
        bundle::write_bundle(&project, &bundle, &BundleContents::default()).unwrap();
        bundle
    }

    #[test]
    fn open_edit_save_close() {
        let dir = temp("work");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let mut work = WorkFolder::open(&bundle_path, &root).unwrap();
        assert!(work.dir().starts_with(&root) && work.dir().join(STATE_FILE).is_file());
        assert_eq!(work.project_file().unwrap().file_name().unwrap(), "Bracket.scancraft");
        assert!(work.changed_files().unwrap().is_empty());
        // The bundle is locked while it is open.
        assert!(matches!(WorkFolder::open(&bundle_path, &root), Err(IoError::Locked { .. })));
        assert!(LockFile::path_for(&bundle_path).is_file());

        // Work on the project as a normal folder.
        let (mut project, kfs) = project::load_project(work.dir()).unwrap();
        project.name = "Bracket v2".into();
        project::save_project(work.dir(), &project, &kfs).unwrap();
        fs::write(work.dir().join("outputs/mesh.ply"), b"a new mesh").unwrap();
        let changed = work.changed_files().unwrap();
        assert!(changed.contains(&"Bracket.scancraft".to_string()) && changed.contains(&"outputs/mesh.ply".to_string()), "{changed:?}");
        let report = work.save(&BundleContents::default()).unwrap();
        assert!(report.copied_raw > 0 && report.written >= 2, "{report:?}");
        assert!(work.changed_files().unwrap().is_empty());
        assert!(!work.bundle_changed());
        let mut reopened = Bundle::open(&bundle_path).unwrap();
        assert_eq!(reopened.read_project().unwrap().name, "Bracket v2");
        assert_eq!(reopened.read("outputs/mesh.ply").unwrap(), b"a new mesh");
        assert!(reopened.verify().unwrap().is_ok());
        drop(reopened);

        // Someone replaces the bundle: Save refuses, Save overwriting replaces it.
        std::thread::sleep(std::time::Duration::from_millis(20));
        let other = dir.join("Other");
        sample_project(&other);
        let theirs = dir.join("theirs.scancraftz");
        bundle::write_bundle(&other, &theirs, &BundleContents::default()).unwrap();
        fs::copy(&theirs, &bundle_path).unwrap();
        assert!(work.bundle_changed());
        assert!(matches!(work.save(&BundleContents::default()), Err(IoError::Conflict(_))));
        work.save_overwriting(&BundleContents::default()).unwrap();
        assert_eq!(Bundle::open(&bundle_path).unwrap().read_project().unwrap().name, "Bracket v2");

        // Save as Bundle moves the folder (and the lock) to the new bundle.
        let copy = dir.join("Copy.scancraftz");
        work.save_as(&copy, &BundleContents::default()).unwrap();
        assert_eq!(work.bundle(), std::path::absolute(&copy).unwrap());
        assert!(!LockFile::path_for(&bundle_path).exists() && LockFile::path_for(&copy).is_file());
        assert!(Bundle::open(&copy).unwrap().verify().unwrap().is_ok());

        // Save As Project Folder.
        let folder = dir.join("As folder");
        let file = work.save_as_folder(&folder).unwrap();
        assert_eq!(file, folder.join("Bracket.scancraft"));
        assert!(!folder.join(STATE_FILE).exists());
        assert_eq!(project::load_project(&file).unwrap().0.name, "Bracket v2");
        assert!(work.save_as_folder(&folder).is_err(), "never over another project");

        let wd = work.dir().to_path_buf();
        work.close().unwrap();
        assert!(!wd.exists() && !LockFile::path_for(&copy).exists());
        assert!(leftovers(&root).is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    /// Leftover working folders whose owner's id is held by a process that cannot be opened:
    /// a service (reused id) is an orphan to recover, a ScanCraft is in use. Stubs, not real
    /// processes.
    #[test]
    fn a_leftover_whose_id_a_service_took_is_an_orphan_but_an_unreadable_scancraft_is_in_use() {
        let dir = temp("leftover-probe");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let work = WorkFolder::open(&bundle_path, &root).unwrap();
        let wd = work.dir().to_path_buf();
        std::mem::forget(work);
        let mut state = read_state(&wd).unwrap();
        state.owner.pid = 31_337;
        state.owner.process_started_ms = Some(5_000);
        write_state(&wd, &state).unwrap();
        {
            let _g = lock::override_probe(|_| lock::ProcessProbe::unreadable(Some("svchost.exe")));
            assert!(matches!(leftovers(&root)[0].status, LeftoverStatus::Orphaned { .. }), "{:?}", leftovers(&root)[0].status);
        }
        {
            let _g = lock::override_probe(|_| lock::ProcessProbe::unreadable(Some("scancraft.exe")));
            assert!(matches!(&leftovers(&root)[0].status, LeftoverStatus::InUse(o) if o.pid == 31_337));
            assert!(matches!(discard(&wd), Err(IoError::Locked { .. })), "never discarded while a ScanCraft may hold it");
        }
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn leftovers_after_a_crash_are_recovered_or_discarded() {
        let dir = temp("leftover");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let work = WorkFolder::open(&bundle_path, &root).unwrap();
        let wd = work.dir().to_path_buf();
        // In use by this (running) app: listed as such, never discarded.
        let found = leftovers(&root);
        assert_eq!(found.len(), 1);
        assert!(matches!(&found[0].status, LeftoverStatus::InUse(o) if o.pid == std::process::id()));
        assert!(matches!(discard(&wd), Err(IoError::Locked { .. })));
        assert!(matches!(WorkFolder::recover(&wd), Err(IoError::Locked { .. })));

        // The app "crashes": the folder and the lock stay, their owner is gone.
        fs::write(wd.join("pass-1/notes.txt"), b"unsaved").unwrap();
        let lock_path = LockFile::path_for(&bundle_path);
        std::mem::forget(work);
        let mut state = read_state(&wd).unwrap();
        state.owner.pid = dead_pid();
        state.owner.process_started_ms = Some(1);
        write_state(&wd, &state).unwrap();
        fs::write(&lock_path, serde_json::to_vec(&state.owner).unwrap()).unwrap();
        let found = leftovers(&root);
        assert_eq!(found[0].status, LeftoverStatus::Orphaned { changed: vec!["pass-1/notes.txt".into()], bundle_changed: false });

        // Recover: the stale lock is taken over and the unsaved work saved.
        let mut work = WorkFolder::recover(&wd).unwrap();
        assert!(work.state().owner.is_this_process());
        work.save(&BundleContents::default()).unwrap();
        assert_eq!(Bundle::open(&bundle_path).unwrap().read("pass-1/notes.txt").unwrap(), b"unsaved");
        drop(work);

        // A folder whose unpacking stopped: discard only.
        let mut state = read_state(&wd).unwrap();
        state.owner.pid = dead_pid();
        state.owner.process_started_ms = Some(1);
        state.complete = false;
        write_state(&wd, &state).unwrap();
        assert_eq!(leftovers(&root)[0].status, LeftoverStatus::Incomplete);
        assert!(WorkFolder::recover(&wd).is_err());
        discard(&wd).unwrap();
        assert!(!wd.exists() && leftovers(&root).is_empty());

        // A stopped removal and an unreadable state are damaged; any other folder is not ours.
        fs::create_dir_all(root.join("Part-1234.closing")).unwrap();
        fs::create_dir_all(root.join("Broken")).unwrap();
        fs::write(root.join("Broken").join(STATE_FILE), b"{").unwrap();
        fs::create_dir_all(root.join("Foreign")).unwrap();
        let found = leftovers(&root);
        assert_eq!(found.len(), 3);
        assert_eq!(found.iter().filter(|l| l.status == LeftoverStatus::Closing).count(), 1);
        assert_eq!(found.iter().filter(|l| matches!(l.status, LeftoverStatus::Damaged(_))).count(), 2);
        assert!(discard(&root.join("Foreign")).is_err());
        discard(&root.join("Part-1234.closing")).unwrap();
        discard(&root.join("Broken")).unwrap();
        let _ = fs::remove_dir_all(&dir);
    }

    /// F12: a set-aside save folder inside a working folder is moved out beside it before the
    /// working folder is removed — never deleted with it, although the settle's sentence says
    /// "keep that folder until the project has been checked". A name that is taken gets a suffix,
    /// never an overwrite, and save folders are never listed as working folders.
    #[test]
    fn a_set_aside_save_folder_is_kept_when_the_working_folder_is_removed() {
        let dir = temp("work-f12");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let work = WorkFolder::open(&bundle_path, &root).unwrap();
        let wd = work.dir().to_path_buf();
        let aside = wd.join("unfinished-save-2026-12-26-1");
        fs::create_dir_all(&aside).unwrap();
        fs::write(aside.join("commit.json"), b"{}").unwrap();
        // The tab closes: the working folder goes, the set-aside folder moves out beside it.
        work.close().unwrap();
        assert!(!wd.exists(), "the working folder is removed");
        let kept = root.join("unfinished-save-2026-12-26-1");
        assert_eq!(fs::read(kept.join("commit.json")).unwrap(), b"{}", "the set-aside folder is kept beside the working folder");
        // A stopped removal (the .closing arm of discard) keeps it too, under a free name.
        let closing = root.join("Part-1.closing");
        fs::create_dir_all(closing.join("unfinished-save-2026-12-26-1")).unwrap();
        fs::write(closing.join("unfinished-save-2026-12-26-1").join("commit.json"), b"{}").unwrap();
        discard(&closing).unwrap();
        assert!(!closing.exists());
        assert!(
            root.join("unfinished-save-2026-12-26-1-1").join("commit.json").is_file(),
            "a taken name gets a suffix, never an overwrite"
        );
        // Save folders and set-aside ones are not listed as working folders at all.
        fs::create_dir_all(root.join(".scancraft-save-1-2-3")).unwrap();
        assert!(leftovers(&root).is_empty(), "save folders are never listed as working folders: {:?}", leftovers(&root));
        let _ = fs::remove_dir_all(&dir);
    }

    /// save-core-5 (part): a set-aside folder that holds neither a record nor the old files of
    /// the save is deleted with the working folder — its own sentence says it can be deleted, so
    /// moving it out beside the folder only leaves rubbish behind. One with old files is kept as
    /// before: they may be the only copy of what the save replaced.
    #[test]
    fn an_empty_set_aside_folder_is_deleted_with_the_working_folder_but_one_with_old_files_is_kept() {
        let dir = temp("work-set-aside-out");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let work = WorkFolder::open(&bundle_path, &root).unwrap();
        let wd = work.dir().to_path_buf();
        // One without a record and without old files, one with old files only.
        let empty = wd.join("unfinished-save-2026-12-31-1");
        fs::create_dir_all(&empty).unwrap();
        fs::write(empty.join("staged.bin"), b"staged files of a save that never swapped").unwrap();
        let with_old = wd.join("unfinished-save-2026-12-31-2");
        fs::create_dir_all(with_old.join("old")).unwrap();
        fs::write(with_old.join("old").join("keyframes.bin"), b"the files the save replaced").unwrap();
        // The tab closes: the working folder goes, the empty set-aside folder with it, the one
        // with old files moves out beside it.
        work.close().unwrap();
        assert!(!wd.exists(), "the working folder is removed");
        assert!(!root.join("unfinished-save-2026-12-31-1").exists(), "the set-aside folder without a record or old files is deleted with it");
        let kept = root.join("unfinished-save-2026-12-31-2");
        assert_eq!(fs::read(kept.join("old").join("keyframes.bin")).unwrap(), b"the files the save replaced", "the one with old files is kept beside the working folder");
        let _ = fs::remove_dir_all(&dir);
    }

    /// save-core-2, the bundle's own write: the ZIP is written after the working folder's save,
    /// outside it, so a full drive there gave only the system's error text.
    #[test]
    fn a_bundle_save_on_a_full_drive_says_what_happened_and_leaves_the_bundle_unchanged() {
        let dir = temp("work-full-drive");
        let bundle_path = sample_bundle(&dir);
        let mut work = WorkFolder::open(&bundle_path, &dir.join("root")).unwrap();
        fs::write(work.dir().join("outputs/mesh.ply"), b"a new mesh").unwrap();
        let before = fs::read(&bundle_path).unwrap();
        fsutil::fail_writes_after(Some(100));
        let result = work.save(&BundleContents::default());
        fsutil::fail_writes_after(None);
        let err = result.expect_err("the save fails on the full drive").to_string();
        assert!(err.contains("No space left"), "the original error is kept: {err}");
        assert!(err.contains("drive is full"), "{err}");
        assert!(err.contains("a second time before it replaces the old one"), "{err}");
        assert!(err.contains("is free"), "{err}");
        assert!(err.contains("The bundle on disk is unchanged"), "{err}");
        assert!(err.contains("Save As"), "{err}");
        assert_eq!(fs::read(&bundle_path).unwrap(), before, "the bundle is byte for byte the old one");
        assert!(!fsutil::tmp_path(&bundle_path).exists(), "no half-written bundle is left");
        // With room again the same save goes through.
        work.save(&BundleContents::default()).unwrap();
        let _ = fs::remove_dir_all(&dir);
    }

    /// save-core-2: a bundle's project is saved into its working folder first. When that drive
    /// is full, the drive the user chose may have room: the sentence names the folder of the
    /// working folders and does not send them to another drive, which is written the same way.
    #[test]
    fn a_full_drive_under_the_working_folder_names_that_folder_and_no_save_as() {
        let dir = temp("work-folder-full");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let (project, keyframes) = crate::project::load_project(&dir.join("Bracket")).unwrap();
        // An opened bundle, and a new one from Save as Bundle….
        let opened = WorkFolder::open(&bundle_path, &root).unwrap();
        let new = WorkFolder::create(&dir.join("New part.scancraftz"), &root).unwrap();
        for work in [&opened, &new] {
            fsutil::fail_writes_after(Some(0));
            // As the app saves it: the project's files as one set.
            let result = fsutil::save_set(work.dir(), || Ok("Part.scancraft".to_string()), || {
                crate::project::save_project(work.dir(), &project, &keyframes).map_err(|e| e.to_string())
            });
            fsutil::fail_writes_after(None);
            let err = result.expect_err("the save fails on the full drive");
            assert!(err.contains("drive is full"), "{err}");
            let folders = format!("working folders in {},", work.dir().parent().unwrap().display());
            assert!(err.contains(&folders), "the folder on the full drive is named: {err}");
            assert!(err.contains("is free"), "{err}");
            assert!(err.contains("No bundle was written"), "{err}");
            assert!(!err.contains("Save As"), "{err}");
            assert!(!err.contains("project on disk"), "{err}");
        }
        let _ = fs::remove_dir_all(&dir);
    }

    /// The first write of a new bundle's ZIP on a full drive: there is no old bundle to speak of.
    #[test]
    fn a_new_bundle_on_a_full_drive_claims_no_old_one() {
        let dir = temp("work-new-full");
        let dest = dir.join("New part.scancraftz");
        let mut work = WorkFolder::create(&dest, &dir.join("root")).unwrap();
        sample_project(work.dir());
        work.project_written().unwrap();
        fsutil::fail_writes_after(Some(100));
        let result = work.save(&BundleContents::default());
        fsutil::fail_writes_after(None);
        let err = result.expect_err("the save fails on the full drive").to_string();
        assert!(err.contains("drive is full"), "{err}");
        assert!(err.contains("No bundle was written"), "{err}");
        assert!(!err.contains("the old one"), "{err}");
        assert!(!dest.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_new_bundle_is_written_from_a_created_folder() {
        let dir = temp("create");
        let root = dir.join("root");
        let dest = dir.join("New part.scancraftz");
        let mut work = WorkFolder::create(&dest, &root).unwrap();
        assert!(matches!(WorkFolder::create(&dest, &root), Err(IoError::Locked { .. })), "the new bundle is locked");
        // Before the first save it holds nothing to recover.
        assert_eq!(leftovers(&root)[0].status, LeftoverStatus::InUse(work.state().owner.clone()));
        assert!(!work.state().complete);
        sample_project(work.dir());
        fs::create_dir_all(dir.join("Old/pass-1/raw")).unwrap();
        fs::write(dir.join("Old/pass-1/raw/stream.bin"), b"raw").unwrap();
        fs::write(dir.join("Old/pass-1/keyframes.bin"), b"old keyframes").unwrap();
        // Only the item's files that are missing are copied (the keyframes are the app's own).
        let before = fs::read(work.dir().join("pass-1/keyframes.bin")).unwrap();
        assert_eq!(copy_item_files(&dir.join("Old"), work.dir(), Item::RawRecordings).unwrap().len(), 1);
        assert_eq!(fs::read(work.dir().join("pass-1/raw/stream.bin")).unwrap(), b"raw");
        assert_eq!(fs::read(work.dir().join("pass-1/keyframes.bin")).unwrap(), before);
        let mut everything = BundleContents::default();
        everything.raw_recordings = true;
        work.save(&everything).unwrap();
        assert!(work.state().complete && work.changed_files().unwrap().is_empty());
        let mut b = Bundle::open(&dest).unwrap();
        assert!(b.verify().unwrap().is_ok());
        assert_eq!(b.read("pass-1/raw/stream.bin").unwrap(), b"raw");
        work.close().unwrap();
        assert!(leftovers(&root).is_empty() && !LockFile::path_for(&dest).exists());
        let _ = fs::remove_dir_all(&dir);
    }

    /// Makes the working folder `wd` look as if its app had crashed: owned by a process that is
    /// gone, with the bundle's lock left behind.
    fn orphan(work: WorkFolder) -> PathBuf {
        let wd = work.dir().to_path_buf();
        std::mem::forget(work);
        let mut state = read_state(&wd).unwrap();
        state.owner.pid = dead_pid();
        state.owner.process_started_ms = Some(1);
        write_state(&wd, &state).unwrap();
        fs::write(LockFile::path_for(&state.bundle), serde_json::to_vec(&state.owner).unwrap()).unwrap();
        wd
    }

    #[test]
    fn a_crash_while_the_first_bundle_is_written_keeps_the_project_recoverable() {
        let dir = temp("first-save");
        let root = dir.join("root");
        let dest = dir.join("New part.scancraftz");
        let mut work = WorkFolder::create(&dest, &root).unwrap();
        assert!(work.project_written().is_err(), "no project file yet");
        sample_project(work.dir());
        work.project_written().unwrap();
        // The app ends while the bundle is written: no bundle, a complete project in the folder.
        let wd = orphan(work);
        assert!(!dest.exists());
        let found = leftovers(&root);
        let LeftoverStatus::Orphaned { changed, bundle_changed } = &found[0].status else { panic!("{:?}", found[0].status) };
        assert!(!changed.is_empty() && !bundle_changed, "{changed:?}: the never-written bundle is not 'changed by someone else'");
        // Recover and save: the bundle is written from the folder.
        let mut work = WorkFolder::recover(&wd).unwrap();
        work.save(&BundleContents::everything()).unwrap();
        assert!(Bundle::open(&dest).unwrap().verify().unwrap().is_ok());
        assert!(work.changed_files().unwrap().is_empty());
        work.close().unwrap();
        assert!(leftovers(&root).is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn what_a_bundle_holds_is_known_from_its_manifest_and_its_saves() {
        let dir = temp("held");
        let project = dir.join("Bracket");
        sample_project(&project);
        fs::create_dir_all(project.join("pass-1/raw")).unwrap();
        fs::write(project.join("pass-1/raw/stream.bin"), b"raw").unwrap();
        let bundle_path = dir.join("Bracket.scancraftz");
        bundle::write_bundle(&project, &bundle_path, &BundleContents::everything()).unwrap();
        let root = dir.join("root");
        let mut work = WorkFolder::open(&bundle_path, &root).unwrap();
        assert_eq!(work.held_contents(), BundleContents::everything());
        // A plain Save with settings that leave raw recordings out keeps what the bundle holds.
        let keep = work.held_contents().union(&BundleContents::default());
        work.save(&keep).unwrap();
        assert_eq!(Bundle::open(&bundle_path).unwrap().read("pass-1/raw/stream.bin").unwrap(), b"raw");
        // A save that does leave them out is what the bundle holds from then on.
        work.save(&BundleContents::default()).unwrap();
        assert!(Bundle::open(&bundle_path).unwrap().read("pass-1/raw/stream.bin").is_err());
        assert_eq!(work.held_contents(), BundleContents::default());
        // A state without recorded contents: the items of its entries.
        let state = WorkState { contents: None, ..work.state().clone() };
        assert!(state.held_contents().keyframes && !state.held_contents().raw_recordings);
        work.close().unwrap();
        let _ = fs::remove_dir_all(&dir);
    }

    /// On Windows a file opened without delete sharing stops both the rename and the removal of
    /// the folder: the removal is finished at the next start, never offered as recoverable work.
    #[cfg(windows)]
    #[test]
    fn a_removal_stopped_by_an_open_file_is_finished_later() {
        use std::os::windows::fs::OpenOptionsExt;
        let dir = temp("held-open");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let work = WorkFolder::open(&bundle_path, &root).unwrap();
        let wd = work.dir().to_path_buf();
        let held = wd.join("pass-1/keyframes.bin");
        // FILE_SHARE_READ only, as some viewers and virus scanners open files.
        let handle = fs::OpenOptions::new().read(true).share_mode(1).open(&held).unwrap();
        assert!(work.close().is_err());
        assert!(wd.join(STATE_FILE).is_file(), "the state file is removed last");
        assert!(!wd.join("Bracket.scancraft").exists(), "everything else that could go is gone");
        let mut state = read_state(&wd).unwrap();
        assert!(state.closing);
        state.owner.pid = dead_pid();
        state.owner.process_started_ms = Some(1);
        write_state(&wd, &state).unwrap();
        assert_eq!(leftovers(&root)[0].status, LeftoverStatus::Closing);
        assert!(WorkFolder::recover(&wd).is_err(), "nothing to recover");
        drop(handle);
        discard(&wd).unwrap();
        assert!(!wd.exists() && leftovers(&root).is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_unpacked_copy_needs_no_lock_and_leaves_nothing_behind() {
        let dir = temp("copy");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        // The bundle is open (locked) elsewhere: a copy to read from still works.
        let open = WorkFolder::open(&bundle_path, &root).unwrap();
        let copy = UnpackedCopy::unpack(&bundle_path, &root).unwrap();
        assert!(copy.dir().starts_with(&root) && copy.dir() != open.dir());
        assert_eq!(project::load_project(copy.dir()).unwrap().0.name, "Bracket");
        assert!(copy.bundle().ends_with("Bracket.scancraftz"));
        // While this app runs, it is in use (never recovered or removed by another start).
        let listed = leftovers(&root);
        assert!(listed.iter().all(|l| matches!(l.status, LeftoverStatus::InUse(_))), "{listed:?}");
        let copy_dir = copy.dir().to_path_buf();
        drop(copy);
        assert!(!copy_dir.exists(), "removed when dropped");
        assert!(LockFile::path_for(&bundle_path).is_file(), "the other holder's lock is untouched");
        open.close().unwrap();

        // After a crash it is removed without a question: it never held work.
        let copy = UnpackedCopy::unpack(&bundle_path, &root).unwrap();
        let copy_dir = copy.dir().to_path_buf();
        std::mem::forget(copy);
        let mut state = read_state(&copy_dir).unwrap();
        state.owner.pid = dead_pid();
        state.owner.process_started_ms = Some(1);
        write_state(&copy_dir, &state).unwrap();
        assert_eq!(leftovers(&root).iter().map(|l| l.status.clone()).collect::<Vec<_>>(), vec![LeftoverStatus::Closing]);
        assert!(WorkFolder::recover(&copy_dir).is_err());
        discard(&copy_dir).unwrap();
        assert!(leftovers(&root).is_empty());
        // A damaged bundle leaves nothing either.
        let junk = dir.join("junk.scancraftz");
        fs::write(&junk, b"not a zip").unwrap();
        assert!(UnpackedCopy::unpack(&junk, &root).is_err());
        assert!(leftovers(&root).is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_bundle_locked_on_another_computer_is_opened_only_when_taken_over() {
        let dir = temp("take-over");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let mut remote = Owner::this_process();
        remote.host = "OTHER-PC".into();
        fs::write(LockFile::path_for(&bundle_path), serde_json::to_vec(&remote).unwrap()).unwrap();
        match WorkFolder::open(&bundle_path, &root) {
            Err(IoError::Locked { owner: Some(o), .. }) => assert!(o.may_be_taken_over()),
            other => panic!("{other:?}"),
        }
        let work = WorkFolder::open_taking_over(&bundle_path, &root, &remote).unwrap();
        assert_eq!(work.lock().replaced().map(|o| o.host.as_str()), Some("OTHER-PC"));
        assert!(work.lock().is_held());
        // Never from a running app on this computer (this one, here).
        let mine = work.lock().owner().clone();
        assert!(matches!(WorkFolder::open_taking_over(&bundle_path, &root, &mine), Err(IoError::Locked { .. })));
        work.close().unwrap();
        assert!(leftovers(&root).is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_lock_taken_over_and_let_go_is_taken_back_on_save() {
        let dir = temp("relock");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let mut work = WorkFolder::open(&bundle_path, &root).unwrap();
        // Another computer takes the bundle over: saving here names it (not "being opened").
        let mut remote = Owner::this_process();
        remote.host = "OTHER-PC".into();
        fs::write(LockFile::path_for(&bundle_path), serde_json::to_vec(&remote).unwrap()).unwrap();
        for result in [work.save(&BundleContents::default()), work.save_overwriting(&BundleContents::default())] {
            match result {
                Err(IoError::Locked { owner: Some(o), .. }) => assert_eq!(o.host, "OTHER-PC"),
                other => panic!("{other:?}"),
            }
        }
        // It saves the bundle and lets go: the save here is a conflict, then works when confirmed.
        std::thread::sleep(std::time::Duration::from_millis(30));
        let bytes = fs::read(&bundle_path).unwrap();
        fs::write(&bundle_path, bytes).unwrap();
        fs::remove_file(LockFile::path_for(&bundle_path)).unwrap();
        assert!(matches!(work.save(&BundleContents::default()), Err(IoError::Conflict(_))));
        assert!(work.lock().is_held(), "the lock is taken back before anything is written");
        work.save_overwriting(&BundleContents::default()).unwrap();
        assert!(!work.bundle_changed());
        // Let go again with the bundle unchanged: a plain save takes it back and works.
        fs::remove_file(LockFile::path_for(&bundle_path)).unwrap();
        work.save(&BundleContents::default()).unwrap();
        assert!(lock::holder(&LockFile::path_for(&bundle_path)).unwrap().is_this_process());
        work.close().unwrap();
        assert!(!LockFile::path_for(&bundle_path).exists());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn opening_needs_room_and_a_readable_bundle() {
        let dir = temp("open-errors");
        let root = dir.join("root");
        let junk = dir.join("junk.scancraftz");
        fs::write(&junk, b"not a zip").unwrap();
        assert!(WorkFolder::open(&junk, &root).is_err());
        assert!(!LockFile::path_for(&junk).exists(), "the lock is released after a failed open");
        assert!(leftovers(&root).is_empty(), "nothing left behind");
        assert!(matches!(fsutil::check_free_space(&dir, u64::MAX / 4), Err(IoError::NoSpace { .. })));
        let message = fsutil::check_free_space(&dir, u64::MAX / 4).unwrap_err().to_string();
        assert!(message.contains("free space"), "{message}");
        assert!(default_root().ends_with(Path::new("ScanCraft").join("work")));
        let _ = fs::remove_dir_all(&dir);
    }

    /// A failed bundle save takes back the folders it created (the save-dialog second check,
    /// left open as low): `create` and `save_as` make the destination's folders before they can
    /// fail, and those stayed behind empty.
    #[test]
    fn a_failed_bundle_save_takes_back_the_folders_it_created() {
        let dir = temp("save-folders");
        // The working root cannot be created (a file stands in its way): `create` has already
        // made the destination's folders and taken the lock when that fails.
        let blocker = dir.join("blocker");
        fs::write(&blocker, b"not a folder").unwrap();
        let bad_root = blocker.join("root");
        let dest = dir.join("deep").join("nested").join("New part.scancraftz");
        assert!(WorkFolder::create(&dest, &bad_root).is_err());
        assert!(!dir.join("deep").exists(), "the folders the failed save created are gone");
        assert!(!LockFile::path_for(&dest).exists(), "the lock is released");
        // A folder that was there before stays.
        let kept = dir.join("kept");
        fs::create_dir_all(&kept).unwrap();
        let dest2 = kept.join("Other.scancraftz");
        assert!(WorkFolder::create(&dest2, &bad_root).is_err());
        assert!(kept.is_dir(), "a folder that was there before stays");
        assert!(!LockFile::path_for(&dest2).exists());
        // `save_as` fails after making the destination's folders too: the working folder holds
        // no project file yet, so there is nothing to write.
        let root = dir.join("root");
        let mut work = WorkFolder::create(&dir.join("First.scancraftz"), &root).unwrap();
        let dest3 = dir.join("deep2").join("nested2").join("Second.scancraftz");
        assert!(work.save_as(&dest3, &BundleContents::default()).is_err());
        assert!(!dir.join("deep2").exists(), "the folders the failed save_as created are gone");
        assert!(!LockFile::path_for(&dest3).exists());
        // The working folder is untouched and still saves.
        sample_project(work.dir());
        work.project_written().unwrap();
        work.save(&BundleContents::default()).unwrap();
        work.close().unwrap();
        assert!(leftovers(&root).is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    /// The removal itself: innermost first, only while a folder is empty, never its content.
    #[test]
    fn created_folders_are_removed_innermost_first_and_only_while_empty() {
        let dir = temp("save-folders-empty");
        let chain = dir.join("chain").join("a").join("b");
        fs::create_dir_all(&chain).unwrap();
        remove_created_folders(&[chain, dir.join("chain").join("a"), dir.join("chain")]);
        assert!(!dir.join("chain").exists(), "innermost first removes a whole chain of empty folders");
        let full = dir.join("full").join("inner");
        fs::create_dir_all(&full).unwrap();
        fs::write(dir.join("full").join("file.txt"), b"keep me").unwrap();
        remove_created_folders(&[full.clone(), dir.join("full")]);
        assert!(!full.exists(), "the empty inner folder goes");
        assert!(dir.join("full").join("file.txt").is_file(), "a non-empty folder and its content stay");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Writes a first save into `wd` that is recorded but stopped before anything is swapped (the
    /// state a crash or a power loss leaves): the folder holds a record and the staged file.
    fn interrupted_first_save(wd: &Path) {
        fsutil::save::interrupted_save_for_test(wd, "Part.scancraft", &[("Part.scancraft", b"{ \"name\": \"Part\" }")], &[]);
        assert!(fsutil::save_record_may_exist(wd), "the record stays");
        assert!(!wd.join("Part.scancraft").exists(), "the project file is not in place");
    }

    /// Point 7: the app ends between a save's record and `project_written` (a new bundle's first
    /// save). The folder holds a complete recorded save but its state says incomplete: it must be
    /// offered for recovery (which settles the save first and then marks it written), never
    /// counted as incomplete or discarded.
    #[test]
    fn a_crash_between_the_save_record_and_project_written_is_recovered() {
        let dir = temp("record-before-written");
        let root = dir.join("root");
        let dest = dir.join("New part.scancraftz");
        let work = WorkFolder::create(&dest, &root).unwrap();
        let wd = work.dir().to_path_buf();
        interrupted_first_save(&wd);
        assert!(!work.state().complete);
        // The app ends here, without closing: the folder is a leftover of a dead owner.
        let wd = orphan(work);
        let found = leftovers(&root);
        assert!(matches!(found[0].status, LeftoverStatus::Orphaned { .. }), "offered for recovery, not incomplete: {:?}", found[0].status);
        // Discarding it is refused: it may hold the only copy of the work.
        assert!(discard(&wd).is_err(), "never discarded while a save record is inside");
        assert!(wd.exists());
        // Recovering takes the folder; closing it now would delete the recorded save: refused.
        let work = WorkFolder::recover(&wd).unwrap();
        assert!(work.close().is_err(), "a folder with a recorded save is not removed");
        assert!(wd.exists(), "the folder stays after the refused close");
        // Recovering again: the save is settled first, then the folder is marked as written.
        let mut work = WorkFolder::recover(&wd).unwrap();
        let settled = fsutil::settle_save_folders(work.dir());
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(wd.join("Part.scancraft")).unwrap(), b"{ \"name\": \"Part\" }", "the settled save put the project file in place");
        work.project_written().unwrap();
        assert!(work.state().complete);
        work.close().unwrap();
        assert!(!wd.exists() && leftovers(&root).is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 7: a stopped removal (the folder is marked closing) that still holds a save record is
    /// offered for recovery, not removed at the next start; recovering clears the closing mark.
    #[test]
    fn a_stopped_removal_with_save_data_is_offered_for_recovery() {
        let dir = temp("closing-save-data");
        let root = dir.join("root");
        let dest = dir.join("New part.scancraftz");
        let work = WorkFolder::create(&dest, &root).unwrap();
        let wd = work.dir().to_path_buf();
        interrupted_first_save(&wd);
        let wd = orphan(work);
        let mut state = read_state(&wd).unwrap();
        state.closing = true;
        write_state(&wd, &state).unwrap();
        assert!(matches!(leftovers(&root)[0].status, LeftoverStatus::Orphaned { .. }), "{:?}", leftovers(&root)[0].status);
        assert!(discard(&wd).is_err(), "not removed while a save record is inside");
        let work = WorkFolder::recover(&wd).unwrap();
        assert!(!work.state().closing, "recovered: not being removed any more");
        drop(work);
        let _ = fs::remove_dir_all(&dir);
    }

    /// Review finding: a pass deleted from a bundle project is not an unsaved change. Its files
    /// stay in the working folder (Undo), the bundle leaves them out, and a clean save must leave
    /// nothing to recover — the old code walked every file without filtering `deleted_passes`, so
    /// the next start offered to recover unsaved changes from a cleanly saved bundle. Real changes
    /// are still found, also when a pass was deleted.
    #[test]
    fn a_deleted_pass_in_a_bundle_working_folder_is_not_an_unsaved_change() {
        let dir = temp("deleted-pass");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let mut work = WorkFolder::open(&bundle_path, &root).unwrap();

        // Delete pass 2 as the app does: out of the project, its id in `deleted_passes`, its
        // files left in the working folder.
        let (mut project, mut kfs) = project::load_project(work.dir()).unwrap();
        assert!(project.passes.iter().any(|p| p.id == 2), "the sample has two passes");
        project.passes.retain(|p| p.id != 2);
        project.other.insert(project::DELETED_PASSES_FIELD.into(), serde_json::json!([2]));
        kfs.retain(|(id, _)| *id != 2);
        project::save_project(work.dir(), &project, &kfs).unwrap();
        work.save(&BundleContents::default()).unwrap();

        // The clean save leaves nothing to recover: the deleted pass's files are not a change.
        let changed = work.changed_files().unwrap();
        assert!(changed.is_empty(), "a deleted pass is not an unsaved change: {changed:?}");

        // A real change is still found, also with a deleted pass.
        fs::write(work.dir().join("pass-1/notes.txt"), b"unsaved").unwrap();
        assert_eq!(work.changed_files().unwrap(), vec!["pass-1/notes.txt".to_string()]);
        fs::remove_file(work.dir().join("pass-1/notes.txt")).unwrap();
        assert!(work.changed_files().unwrap().is_empty());

        // After a crash, the leftover is offered as having nothing to recover.
        let _wd = orphan(work);
        let found = leftovers(&root);
        assert!(
            matches!(&found[0].status, LeftoverStatus::Orphaned { changed, bundle_changed: false } if changed.is_empty()),
            "{:?}",
            found[0].status
        );
        let _ = fs::remove_dir_all(&dir);
    }

    /// Review finding: a file written into a deleted pass's folder AFTER the save that deleted it
    /// must still count as an unsaved change. The scenario: delete pass 2 and save, Undo, then
    /// Continue Pass on pass 2 — the recording goes to `pass-2/raw-1.bin` and `capture.json` is
    /// updated, and the app or PC stops before the next save. The project file on disk still lists
    /// pass 2 as deleted, and the old filter skipped every file of a deleted pass, so the next
    /// start read the folder as clean and removed it without asking — the new recording was the
    /// only copy of that scan. Now a save records the deleted pass's files' state, so an unchanged
    /// one is not a change while a new or updated one is.
    #[test]
    fn a_file_written_into_a_deleted_pass_folder_after_the_save_is_an_unsaved_change() {
        let dir = temp("deleted-pass-new-file");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let mut work = WorkFolder::open(&bundle_path, &root).unwrap();

        // A file of pass 2 that is already there when the pass is deleted and saved.
        fs::write(work.dir().join("pass-2/keep.txt"), b"already there").unwrap();

        // Delete pass 2 as the app does and save: its files stay in the folder (Undo), the bundle
        // leaves them out.
        let (mut project, mut kfs) = project::load_project(work.dir()).unwrap();
        project.passes.retain(|p| p.id != 2);
        project.other.insert(project::DELETED_PASSES_FIELD.into(), serde_json::json!([2]));
        kfs.retain(|(id, _)| *id != 2);
        project::save_project(work.dir(), &project, &kfs).unwrap();
        work.save(&BundleContents::default()).unwrap();
        assert!(work.changed_files().unwrap().is_empty(), "a clean save leaves nothing to recover: {:?}", work.changed_files().unwrap());

        // Undo, then Continue Pass on pass 2 before the next save: a new recording and an updated
        // file in the deleted pass's folder. The project file on disk still lists pass 2 as
        // deleted.
        fs::write(work.dir().join("pass-2/raw-1.bin"), b"the only copy of a new recording").unwrap();
        fs::write(work.dir().join("pass-2/keyframes.bin"), b"updated").unwrap();

        let changed = work.changed_files().unwrap();
        assert!(changed.contains(&"pass-2/raw-1.bin".to_string()), "a new recording in a deleted pass's folder is an unsaved change: {changed:?}");
        assert!(changed.contains(&"pass-2/keyframes.bin".to_string()), "a file updated after the save counts too: {changed:?}");
        assert!(!changed.contains(&"pass-2/keep.txt".to_string()), "a file unchanged since the save is not a change: {changed:?}");

        // After a crash the leftover is offered with those files to recover, not removed unasked.
        let _wd = orphan(work);
        let found = leftovers(&root);
        assert!(
            matches!(&found[0].status, LeftoverStatus::Orphaned { changed, bundle_changed: false } if changed.contains(&"pass-2/raw-1.bin".to_string())),
            "{:?}",
            found[0].status
        );
        let _ = fs::remove_dir_all(&dir);
    }

    /// Review finding (run 5, A): a recording written into a deleted pass's folder after the save
    /// was flagged at the next start, but the recovered tab's own Save recorded its state — it goes
    /// into no bundle — so it read as saved afterwards and the tab's close removed the folder with
    /// the recording unasked. A file already listed as a change when the folder was opened gets no
    /// freshly recorded state: it keeps reading as a change across saves.
    #[test]
    fn a_change_flagged_when_the_folder_was_opened_is_not_marked_as_saved_by_a_later_save() {
        let dir = temp("deleted-pass-open-change");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let mut work = WorkFolder::open(&bundle_path, &root).unwrap();
        // Delete pass 2 and save: its files stay in the folder (Undo), the bundle leaves them out.
        let (mut project, mut kfs) = project::load_project(work.dir()).unwrap();
        project.passes.retain(|p| p.id != 2);
        project.other.insert(project::DELETED_PASSES_FIELD.into(), serde_json::json!([2]));
        kfs.retain(|(id, _)| *id != 2);
        project::save_project(work.dir(), &project, &kfs).unwrap();
        work.save(&BundleContents::default()).unwrap();
        assert!(work.changed_files().unwrap().is_empty(), "a clean save leaves nothing to recover: {:?}", work.changed_files().unwrap());
        // A recording written into the deleted pass's folder, then the app stops.
        fs::write(work.dir().join("pass-2/raw-1.bin"), b"the only copy of a new recording").unwrap();
        let wd = orphan(work);
        // The next start takes the folder over: the recording reads as an unsaved change.
        let mut work = WorkFolder::recover(&wd).unwrap();
        assert!(work.changed_files().unwrap().contains(&"pass-2/raw-1.bin".to_string()), "{:?}", work.changed_files().unwrap());
        // The recovered tab saves: the recording goes into no bundle, so the save must not record
        // its state — it still reads as a change afterwards (and the next start asks about it).
        work.save(&BundleContents::default()).unwrap();
        let changed = work.changed_files().unwrap();
        assert!(changed.contains(&"pass-2/raw-1.bin".to_string()), "the save marked the recording as saved although it is in no bundle: {changed:?}");
        // A file unchanged since the save is still not a change.
        assert!(!changed.contains(&"pass-2/keyframes.bin".to_string()), "{changed:?}");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Review finding (run 5, C): saving hashed the files of a deleted pass that have no recorded
    /// state, and a read error failed the whole save — although the bundle leaves those files out
    /// anyway. An unreadable file gets no state (it reads as changed: the safe direction) and the
    /// save goes through.
    #[cfg(unix)]
    #[test]
    fn an_unreadable_file_of_a_deleted_pass_does_not_stop_the_save() {
        use std::os::unix::fs::PermissionsExt;
        let dir = temp("deleted-pass-unreadable");
        let bundle_path = sample_bundle(&dir);
        let root = dir.join("root");
        let mut work = WorkFolder::open(&bundle_path, &root).unwrap();
        // A recording written into pass 2's folder after the open (no recorded state), pass 2
        // deleted, and the recording made unreadable (another program holds it open).
        fs::write(work.dir().join("pass-2/raw-1.bin"), b"the only copy").unwrap();
        let (mut project, mut kfs) = project::load_project(work.dir()).unwrap();
        project.passes.retain(|p| p.id != 2);
        project.other.insert(project::DELETED_PASSES_FIELD.into(), serde_json::json!([2]));
        kfs.retain(|(id, _)| *id != 2);
        project::save_project(work.dir(), &project, &kfs).unwrap();
        let raw = work.dir().join("pass-2/raw-1.bin");
        fs::set_permissions(&raw, fs::Permissions::from_mode(0o000)).unwrap();
        // The save leaves the deleted pass's files out; an unreadable one among them is no error.
        work.save(&BundleContents::default()).unwrap();
        // It gets no recorded state: it still reads as an unsaved change (kept, asked about).
        assert!(work.changed_files().unwrap().contains(&"pass-2/raw-1.bin".to_string()), "{:?}", work.changed_files().unwrap());
        fs::set_permissions(&raw, fs::Permissions::from_mode(0o644)).unwrap();
        let _ = fs::remove_dir_all(&dir);
    }

    /// A bundle hand-built as an older version wrote it: `project_json` as the project file, a
    /// manifest that says `results`, and no other entries unless `extra` names some.
    /// `listed_missing` names files the manifest's entry list claims but the bundle does not hold
    /// (a damaged bundle).
    fn hand_bundle(dir: &Path, name: &str, project_json: &[u8], results: bool, extra: &[(&str, &[u8])], listed_missing: &[&str]) -> PathBuf {
        use std::io::Write as _;
        let path = dir.join(format!("{name}.scancraftz"));
        let mut zw = zip::ZipWriter::new(fs::File::create(&path).unwrap());
        let options = || zip::write::FileOptions::default().compression_method(zip::CompressionMethod::Stored);
        let project_entry = format!("{name}.scancraft");
        zw.start_file(&project_entry, options()).unwrap();
        zw.write_all(project_json).unwrap();
        let mut entries = vec![bundle::ManifestEntry { path: project_entry.clone(), size: project_json.len() as u64, sha256: None }];
        for (entry_name, bytes) in extra {
            zw.start_file(*entry_name, options()).unwrap();
            zw.write_all(bytes).unwrap();
            entries.push(bundle::ManifestEntry { path: entry_name.to_string(), size: bytes.len() as u64, sha256: None });
        }
        for missing in listed_missing {
            entries.push(bundle::ManifestEntry { path: missing.to_string(), size: 1, sha256: None });
        }
        let manifest = bundle::Manifest {
            format: bundle::BUNDLE_FORMAT,
            app: "ScanCraft 0.3.0".into(),
            created: 0,
            project: project_entry,
            contents: bundle::BundleContents { results, ..bundle::BundleContents::default() },
            entries,
            left_out: Vec::new(),
            placeholders: Vec::new(),
        };
        zw.start_file(bundle::MANIFEST_ENTRY, options()).unwrap();
        zw.write_all(&serde_json::to_vec_pretty(&manifest).unwrap()).unwrap();
        zw.finish().unwrap();
        path
    }

    /// Review finding: a bundle an older version saved without the results still carried the
    /// project file's output records, so every open warned about files that were never in the
    /// bundle ("open the project again to retry" cannot help) and every save carried the phantom
    /// entries again. The old version's plain re-save made it worse: the manifest then says
    /// `results`, but its entry list still names no output file. Opening now drops the output
    /// records whose files are neither in the bundle nor named in the manifest's entry list. A
    /// file the manifest names but the bundle does not hold is damage: its record stays (a real
    /// loss must still warn), and so does a record whose file is in the bundle after all.
    #[test]
    fn a_bundle_an_older_version_saved_without_results_opens_without_phantom_output_records() {
        let dir = temp("old-no-results");
        let project = project::ProjectFile {
            format: project::FORMAT_VERSION,
            name: "Old".into(),
            reference_pass: None,
            next_pass_id: 1,
            passes: Vec::new(),
            outputs: vec![
                project::OutputRecord { kind: "merged".into(), file: "outputs/merged.ply".into(), points: 10, passes: vec![1] },
                project::OutputRecord { kind: "mesh".into(), file: "outputs/mesh.ply".into(), points: 5, passes: vec![1] },
            ],
            settings: serde_json::json!({}),
            notes: String::new(),
            merged_table_cut: None,
            other: Default::default(),
        };
        let json = serde_json::to_vec_pretty(&project).unwrap();
        let root = dir.join("root");

        // results = false, no outputs entries: the old shape. Opening drops the dangling records.
        let bundle_path = hand_bundle(&dir, "Old", &json, false, &[], &[]);
        let mut work = WorkFolder::open(&bundle_path, &root).unwrap();
        let own = project::read_project_file(&work.project_file().unwrap()).unwrap();
        assert!(own.outputs.is_empty(), "the dangling output records are dropped on open: {:?}", own.outputs);
        assert!(work.changed_files().unwrap().is_empty(), "the rewritten project file is not an unsaved change: {:?}", work.changed_files().unwrap());

        // A save with the results included carries no entries for them either.
        work.save(&BundleContents::default()).unwrap();
        let mut saved = Bundle::open(&bundle_path).unwrap();
        let carried = saved.read_project().unwrap();
        assert!(carried.outputs.is_empty(), "the saved bundle names no results it does not hold: {:?}", carried.outputs);
        assert!(saved.verify().unwrap().problems.is_empty(), "{:?}", saved.verify().unwrap().problems);
        drop(work);

        // Review finding (run 5, B): the old version's plain re-save of such a bundle writes
        // results = true (its settings) while its entry list still names no output file — the
        // files were never in the folder. The records dangle all the same and are dropped now.
        let full_path = hand_bundle(&dir, "OldFull", &json, true, &[], &[]);
        let work2 = WorkFolder::open(&full_path, &root).unwrap();
        let own2 = project::read_project_file(&work2.project_file().unwrap()).unwrap();
        assert!(own2.outputs.is_empty(), "a re-saved bundle whose entry list names no outputs drops the dangling records: {:?}", own2.outputs);
        assert!(work2.changed_files().unwrap().is_empty(), "{:?}", work2.changed_files().unwrap());
        drop(work2);

        // Damage: the manifest's entry list names outputs/merged.ply but the bundle does not hold
        // it. That is a real loss, not a deliberate leave-out: its record stays and warns (the
        // mesh, named nowhere, drops with the other dangling records).
        let broken_path = hand_bundle(&dir, "OldBroken", &json, true, &[], &["outputs/merged.ply"]);
        let work3 = WorkFolder::open(&broken_path, &root).unwrap();
        let own3 = project::read_project_file(&work3.project_file().unwrap()).unwrap();
        assert_eq!(own3.outputs.len(), 1, "a file the manifest names but the bundle lacks keeps its record: {:?}", own3.outputs);
        assert_eq!(own3.outputs[0].kind, "merged", "{:?}", own3.outputs);
        drop(work3);

        // results = false but one file is in the bundle after all: its record stays, the other
        // (whose file is not in the bundle) goes.
        let with_path = hand_bundle(&dir, "OldWith", &json, false, &[("outputs/merged.ply", b"ply")], &[]);
        let work4 = WorkFolder::open(&with_path, &root).unwrap();
        let own4 = project::read_project_file(&work4.project_file().unwrap()).unwrap();
        assert_eq!(own4.outputs.len(), 1, "a record whose file is in the bundle stays: {:?}", own4.outputs);
        assert_eq!(own4.outputs[0].kind, "merged");
        drop(work4);

        let _ = fs::remove_dir_all(&dir);
    }
}
