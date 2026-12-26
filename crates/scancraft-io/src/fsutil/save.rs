//! The save of a project folder: the whole new set of files is written into a folder of its own
//! inside the project folder (`.scancraft-save-<id>/`), recorded in `commit.json`, and only then
//! swapped in with replacing renames, the project file last. An interrupted swap is only ever
//! *finished*, never undone: [`settle_save_folders`] runs on the open (with the lock) and before
//! every save, finishes a recorded swap whose project file on disk is still the recorded old or
//! new one, and sets every other save folder aside as `unfinished-save-<date>-<n>/`, which never
//! blocks anything, is never read as part of the project and is not taken into a bundle. A save
//! that fails before its record is written deletes its own folder at once (the data are still in
//! memory, the project on disk is untouched); one that fails during the swap keeps record and
//! folder, and the next save or open finishes it. Only the small project file is hashed, so a save
//! never reads all its data twice. `docs/reports/2026-12-26-save-memory.md` describes the design
//! and what an interruption leaves at each point.

use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, MutexGuard, OnceLock, TryLockError};

use serde::{Deserialize, Serialize};

use crate::lock::{Liveness, Owner, ProcessProbe};
use crate::IoError;

use super::{
    after_op, civil_utc, is_safe_relative, op_hook, own_save_path, put_in_place, rel_string, remove_waiting, rename_noreplace, rename_replace,
    save_root_key, sha256_file, unix_now,
};

/// The prefix of a save folder in the project folder: `.scancraft-save-<owner token>`.
pub const SAVE_FOLDER_PREFIX: &str = ".scancraft-save-";
/// The prefix of a save folder that was set aside: `unfinished-save-<date>-<n>`.
pub const SET_ASIDE_PREFIX: &str = "unfinished-save-";
/// The record inside a save folder, written once every file is complete, before the swap.
pub const COMMIT_FILE: &str = "commit.json";
/// The owner inside a save folder, written first, so a folder without a record still says whose it is.
pub const OWNER_FILE: &str = "owner.json";
const COMMIT_FORMAT: u32 = 1;

/// Whether `name` is a save folder or a set-aside one (never part of the project, never bundled).
pub fn is_save_folder_name(name: &str) -> bool {
    name.starts_with(SAVE_FOLDER_PREFIX) || name.starts_with(SET_ASIDE_PREFIX)
}

/// The owner token of a save folder name, when the name is one this code writes: three hex groups
/// (`<pid>-<time>-<counter>`, the lock's token shape). Anything else is never touched.
fn save_token(name: &str) -> Option<&str> {
    let token = name.strip_prefix(SAVE_FOLDER_PREFIX)?;
    let parts: Vec<&str> = token.split('-').collect();
    (parts.len() == 3 && parts.iter().all(|p| !p.is_empty() && p.bytes().all(|b| b.is_ascii_hexdigit()))).then_some(token)
}

/// One file of a save's record: its path relative to the project folder, its byte length (checked
/// before it is put in place) and whether the save can do without it.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommitFile {
    pub path: String,
    pub len: u64,
    #[serde(default)]
    pub optional: bool,
}

/// The record of one save, written into its folder before the first file is put in place.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommitRecord {
    pub format: u32,
    /// Whose save this was: a folder of a program that may still be running is left as it is.
    pub owner: Owner,
    /// The project file, `/`-separated, relative to the project folder. It is put in place last.
    pub project: String,
    /// SHA-256 of the project file before the save; `None` when there was none (a first save).
    pub project_old_sha256: Option<String>,
    /// SHA-256 of the project file this save writes.
    pub project_new_sha256: String,
    /// The new files in the order they are put in place (the project file last).
    pub files: Vec<CommitFile>,
    /// Files already in the folder that this save removes after its files are in place.
    #[serde(default)]
    pub removals: Vec<String>,
}

/// The save running on this thread, if any: where its folder is and what it has written.
struct Set {
    root: PathBuf,
    dir: PathBuf,
    /// (relative path, byte length, optional) in write order.
    files: Vec<(String, u64, bool)>,
    removals: Vec<String>,
}

thread_local! {
    static SET: RefCell<Option<Set>> = const { RefCell::new(None) };
}

/// Whether a save is running on this thread.
pub(crate) fn in_save() -> bool {
    SET.with(|s| s.borrow().is_some())
}

/// The staged destination of `path` within the running save, `None` outside one. An error when the
/// path lies outside the project folder (a save never writes outside it).
pub(crate) fn staged_destination(path: &Path) -> Option<Result<PathBuf, IoError>> {
    SET.with(|s| {
        s.borrow().as_ref().map(|set| {
            path.strip_prefix(&set.root)
                .map(|rel| set.dir.join(rel))
                .map_err(|_| IoError::Parse(format!("{} is outside the project folder {}", path.display(), set.root.display())))
        })
    })
}

fn rel_of(root: &Path, path: &Path) -> Option<String> {
    path.strip_prefix(root).ok().map(rel_string)
}

/// Registers a finished staged file (its final path and byte length).
pub(crate) fn register_written(path: &Path, len: u64) {
    SET.with(|s| {
        if let Some(set) = s.borrow_mut().as_mut() {
            match rel_of(&set.root, path) {
                Some(rel) => set.files.push((rel, len, false)),
                None => log::warn!("{} is outside the project folder; not recorded", path.display()),
            }
        }
    });
}

/// Marks the file last written as one the save can do without.
pub(crate) fn mark_optional(path: &Path) {
    SET.with(|s| {
        if let Some(set) = s.borrow_mut().as_mut() {
            if let Some(rel) = rel_of(&set.root, path) {
                if let Some(last) = set.files.iter_mut().rev().find(|(r, _, _)| *r == rel) {
                    last.2 = true;
                }
            }
        }
    });
}

/// Whether the running save has written `path` (it is staged, not in its place yet).
pub(crate) fn is_written(path: &Path) -> bool {
    SET.with(|s| {
        s.borrow().as_ref().is_some_and(|set| rel_of(&set.root, path).is_some_and(|rel| set.files.iter().any(|(r, _, _)| *r == rel)))
    })
}

/// Registers a file the save removes once its own files are in place.
pub(crate) fn register_removal(path: &Path) {
    SET.with(|s| {
        if let Some(set) = s.borrow_mut().as_mut() {
            match rel_of(&set.root, path) {
                Some(rel) => set.removals.push(rel),
                None => log::warn!("{} is outside the project folder; not removed", path.display()),
            }
        }
    });
}

/// Per-root locks, so two threads of this process never save the same project at once and a settle
/// never runs beside an active save of this process. One mutex per root, leaked (there are few).
fn root_mutex(root: &Path) -> &'static Mutex<()> {
    static LOCKS: OnceLock<Mutex<HashMap<PathBuf, &'static Mutex<()>>>> = OnceLock::new();
    let map = LOCKS.get_or_init(|| Mutex::new(HashMap::new()));
    let mut map = map.lock().unwrap_or_else(|e| e.into_inner());
    let key = save_root_key(root);
    if let Some(m) = map.get(&key) {
        return m;
    }
    let m: &'static Mutex<()> = Box::leak(Box::new(Mutex::new(())));
    map.insert(key, m);
    m
}

/// A held per-root lock (the guard is held for its Drop, never read).
pub struct RootGuard {
    #[allow(dead_code)]
    guard: MutexGuard<'static, ()>,
}

/// Takes the per-root lock, `None` when another thread of this process holds it (a save runs).
pub(crate) fn try_root(root: &Path) -> Option<RootGuard> {
    match root_mutex(root).try_lock() {
        Ok(g) => Some(RootGuard { guard: g }),
        Err(TryLockError::WouldBlock) => None,
        Err(TryLockError::Poisoned(e)) => Some(RootGuard { guard: e.into_inner() }),
    }
}

/// For tests: hold the per-root lock as another thread's running save would.
#[doc(hidden)]
pub fn hold_root_for_test(root: &Path) -> Option<RootGuard> {
    try_root(root)
}

/// The sentence when a save of this project is still running on this computer.
fn busy_sentence() -> String {
    "a save of this project is still running on this computer; wait for it to end, then save again".to_string()
}

/// Runs `save` as one save of the project folder `root`: settles the save folders already there,
/// writes every new file into a fresh `.scancraft-save-<id>/` folder, records them in
/// `commit.json`, then swaps them in (the project file last) and removes what the save no longer
/// needs. `project_rel` names the project file relative to `root`; it is evaluated after the
/// settle, so a save finished there is seen. Returns the result and the sentences to tell the
/// user. A failure before the record deletes this save's own folder; a failure during the swap
/// keeps record and folder and says that saving again (or opening) finishes it.
pub fn save_set<T>(
    root: &Path,
    project_rel: impl FnOnce() -> Result<String, String>,
    save: impl FnOnce() -> Result<T, String>,
) -> Result<(T, Vec<String>), String> {
    if in_save() {
        // Within another save on this thread: part of that one.
        return save().map(|t| (t, Vec::new()));
    }
    op_hook().map_err(|e| e.to_string())?;
    after_op(fs::create_dir_all(root)).map_err(|e| format!("{}: {e}", root.display()))?;
    let Some(_guard) = try_root(root) else { return Err(busy_sentence()) };
    let settled = settle_locked(root, None);
    if let Some(refused) = settled.refused {
        return Err(refused);
    }
    let project_rel = project_rel()?;
    if !is_safe_relative(&project_rel) || !own_save_path(&project_rel) {
        return Err(format!("{project_rel} is not a project file inside the project folder"));
    }
    let (dir, owner) = create_save_folder(root)?;
    let (out, mut notices) = run_save(root, &dir, &owner, &project_rel, save)?;
    let mut all = settled.notices;
    all.append(&mut notices);
    Ok((out, all))
}

/// Creates this save's folder (a fresh unique name, never reused) and writes its owner into it.
fn create_save_folder(root: &Path) -> Result<(PathBuf, Owner), String> {
    for _ in 0..16 {
        let owner = Owner::this_process();
        let dir = root.join(format!("{SAVE_FOLDER_PREFIX}{}", owner.token));
        op_hook().map_err(|e| e.to_string())?;
        match after_op(fs::create_dir(&dir)) {
            Ok(()) => {
                let bytes = serde_json::to_vec(&owner).map_err(|e| e.to_string())?;
                if let Err(e) = write_synced(&dir.join(OWNER_FILE), &bytes) {
                    let _ = fs::remove_dir_all(&dir);
                    return Err(format!("the save folder {} could not be started: {e}", dir.display()));
                }
                return Ok((dir, owner));
            }
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(format!("the save folder {} could not be created: {e}", dir.display())),
        }
    }
    Err("no free name for the save folder".to_string())
}

/// Writes `bytes` to `path` (inside this save's own folder) and syncs them.
fn write_synced(path: &Path, bytes: &[u8]) -> io::Result<()> {
    op_hook()?;
    let mut f = after_op(File::create(path))?;
    op_hook()?;
    after_op(f.write_all(bytes))?;
    op_hook()?;
    after_op(f.sync_all())
}

/// The record, written into the save folder (temporary name, sync, rename) once every file is
/// complete, before anything is put in place.
fn write_commit(dir: &Path, record: &CommitRecord) -> io::Result<()> {
    let bytes = serde_json::to_vec(record).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    let tmp = dir.join(format!("{COMMIT_FILE}.tmp"));
    write_synced(&tmp, &bytes)?;
    op_hook()?;
    after_op(rename_replace(&tmp, &dir.join(COMMIT_FILE)))
}

/// Reads and validates the record of a save folder: `None` when there is none or it is not valid
/// (unreadable, a newer format, a path that is not this project's own, the project file not last).
/// Without a valid record the swap never began — the record is written before the first rename.
fn read_commit(dir: &Path) -> Option<CommitRecord> {
    let record: CommitRecord = serde_json::from_slice(&fs::read(dir.join(COMMIT_FILE)).ok()?).ok()?;
    let own = |rel: &str| is_safe_relative(rel) && own_save_path(rel);
    if record.format != COMMIT_FORMAT
        || !own(&record.project)
        || record.files.iter().any(|f| !own(&f.path))
        || record.removals.iter().any(|r| !own(r))
        || record.files.last().map(|f| f.path.as_str()) != Some(record.project.as_str())
    {
        return None;
    }
    Some(record)
}

/// The owner of a save folder: the record's when it is valid, else the `owner.json` written first.
fn read_owner(dir: &Path, record: Option<&CommitRecord>) -> Option<Owner> {
    record
        .map(|r| r.owner.clone())
        .or_else(|| serde_json::from_slice(&fs::read(dir.join(OWNER_FILE)).ok()?).ok())
}

/// The save folders of `root` (token-named ones only), sorted by name.
fn save_folders(root: &Path) -> Vec<PathBuf> {
    let mut folders: Vec<PathBuf> = fs::read_dir(root)
        .ok()
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_dir() && p.file_name().and_then(|n| n.to_str()).is_some_and(|n| save_token(n).is_some()))
        .collect();
    folders.sort();
    folders
}

/// What a save folder is, seen with the per-root lock held (so no thread of this process is saving
/// this root): the record and what the project file on disk says about it.
enum Folder {
    /// No valid record and no owner that may be running: the swap never began, the project on disk
    /// is whole; the folder is set aside.
    NoRecord,
    /// No valid record, but the owner may still be running: leave the folder as it is.
    Leave,
    /// A valid record whose owner may still be running: nothing is touched at all.
    Running(String),
    /// A valid record, but the project file on disk is a third version: old news.
    Third,
    /// The project file on disk is the recorded new one: the swap reached its last file.
    New(CommitRecord, bool),
    /// The project file on disk is the recorded old one (or none, as recorded): finish the swap.
    /// The booleans: nothing was put in place yet, and a staged file is damaged.
    Old(CommitRecord, bool, bool),
}

/// Classifies one save folder. Only the small project file is hashed.
fn classify(root: &Path, dir: &Path, probe: Option<&dyn Fn(u32) -> ProcessProbe>) -> Folder {
    let record = read_commit(dir);
    let running = read_owner(dir, record.as_ref()).is_some_and(|owner| {
        if owner.is_this_process() {
            // The per-root lock is held here, so no thread of this process is saving this root.
            false
        } else {
            let liveness = probe.map_or_else(|| owner.liveness(), |p| owner.liveness_with(p));
            !matches!(liveness, Liveness::Dead)
        }
    });
    let Some(record) = record else {
        return if running { Folder::Leave } else { Folder::NoRecord };
    };
    if running {
        let who = read_owner(dir, Some(&record)).map(|o| o.describe()).unwrap_or_default();
        return Folder::Running(format!("{who} may still be saving this project"));
    }
    let project_path = root.join(&record.project);
    let current = fs::symlink_metadata(&project_path).ok().filter(|m| m.is_file()).and_then(|_| sha256_file(&project_path).ok());
    if current.as_deref() == Some(record.project_new_sha256.as_str()) {
        let damaged = staged_damaged(dir, &record);
        return Folder::New(record, damaged);
    }
    let is_old = match &record.project_old_sha256 {
        None => current.is_none(),
        Some(h) => current.as_deref() == Some(h.as_str()),
    };
    if !is_old {
        return Folder::Third;
    }
    let nothing_placed = record.files.iter().all(|f| dir.join(&f.path).exists());
    let damaged = staged_damaged(dir, &record);
    Folder::Old(record, nothing_placed, damaged)
}

/// Whether a staged file of the record is damaged: there, but not a file of the recorded length.
fn staged_damaged(dir: &Path, record: &CommitRecord) -> bool {
    record.files.iter().any(|f| fs::symlink_metadata(dir.join(&f.path)).is_ok_and(|m| !m.is_file() || m.len() != f.len))
}

/// Runs the save with the set active, then records and swaps it in.
fn run_save<T>(root: &Path, dir: &Path, owner: &Owner, project_rel: &str, save: impl FnOnce() -> Result<T, String>) -> Result<(T, Vec<String>), String> {
    struct Clear;
    impl Drop for Clear {
        fn drop(&mut self) {
            SET.with(|s| s.borrow_mut().take());
        }
    }
    SET.with(|s| *s.borrow_mut() = Some(Set { root: root.to_path_buf(), dir: dir.to_path_buf(), files: Vec::new(), removals: Vec::new() }));
    let clear = Clear;
    let out = match save() {
        Ok(out) => out,
        Err(e) => {
            // Before the record: the data are still in memory and the project on disk is
            // untouched, so this save's own folder goes at once — the space is needed for the
            // next try, and the next save starts fresh.
            drop(clear);
            let _ = fs::remove_dir_all(dir);
            return Err(e);
        }
    };
    let set = SET.with(|s| s.borrow_mut().take()).expect("the set is still here");
    drop(clear);
    let record = match build_record(root, dir, owner, project_rel, &set) {
        Ok(record) => record,
        Err(e) => {
            let _ = fs::remove_dir_all(dir);
            return Err(e);
        }
    };
    if let Err(e) = write_commit(dir, &record) {
        let _ = fs::remove_dir_all(dir);
        return Err(format!("the save's record could not be written, so no file was replaced: {e}"));
    }
    let mut notices = Vec::new();
    match swap_in(root, dir, &record, &mut notices) {
        Ok(()) => Ok((out, notices)),
        Err(stop) => Err(stop.sentence()),
    }
}

/// Builds the record from what the save wrote: the files in write order with the project file
/// moved last, the removals (not one that was written after all), and the hashes of the one small
/// file — the project file before and after.
fn build_record(root: &Path, dir: &Path, owner: &Owner, project_rel: &str, set: &Set) -> Result<CommitRecord, String> {
    let own = |rel: &str| is_safe_relative(rel) && own_save_path(rel);
    if set.files.iter().any(|(rel, _, _)| !own(rel)) || set.removals.iter().any(|rel| !own(rel)) {
        return Err("the save named a file that is not this project's own; nothing was replaced".to_string());
    }
    let mut files: Vec<CommitFile> = set.files.iter().map(|(path, len, optional)| CommitFile { path: path.clone(), len: *len, optional: *optional }).collect();
    let Some(pos) = files.iter().position(|f| f.path == project_rel) else {
        return Err(format!("the save did not write its project file {project_rel}; nothing was replaced"));
    };
    let project = files.remove(pos);
    files.push(project);
    let written: HashSet<&str> = files.iter().map(|f| f.path.as_str()).collect();
    let removals: Vec<String> = set.removals.iter().filter(|r| !written.contains(r.as_str())).cloned().collect();
    let project_path = root.join(project_rel);
    let project_old_sha256 = match fs::symlink_metadata(&project_path) {
        Ok(m) if m.is_file() => Some(sha256_file(&project_path).map_err(|e| e.to_string())?),
        Ok(_) => return Err(format!("{} is not a file; nothing was replaced", project_path.display())),
        Err(e) if e.kind() == io::ErrorKind::NotFound => None,
        Err(e) => return Err(format!("{}: {e}", project_path.display())),
    };
    let project_new_sha256 = sha256_file(&dir.join(project_rel)).map_err(|e| format!("the staged project file: {e}"))?;
    Ok(CommitRecord {
        format: COMMIT_FORMAT,
        owner: owner.clone(),
        project: project_rel.to_string(),
        project_old_sha256,
        project_new_sha256,
        files,
        removals,
    })
}

/// What stopped a swap: the file and why. Record and folder stay; the next open or save retries.
pub(crate) struct SwapStop {
    pub file: String,
    pub why: String,
}

impl SwapStop {
    /// The one plain sentence to tell the user.
    fn sentence(&self) -> String {
        format!(
            "the scan is saved in full, but {} could not be put in place ({}); saving again or opening the project finishes the save",
            self.file, self.why
        )
    }
}

/// `remove_file`, with `NotFound` already settled, retried briefly on a held file (Windows).
fn remove_file_if_exists(path: &Path) -> io::Result<()> {
    match remove_waiting(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        r => r,
    }
}

/// Puts the record's files in place one by one (a staged file that is no longer there has already
/// been put in place), then does the removals, then deletes the record and the folder. Every step
/// can be repeated. A staged file whose length does not match the record is damaged and stops the
/// swap. A removal that fails stops the swap before the record is deleted (record and folder stay,
/// with a notice); a clean-up failure after the removals leaves whatever remains for the next
/// settle (a notice).
fn swap_in(root: &Path, dir: &Path, record: &CommitRecord, notices: &mut Vec<String>) -> Result<(), SwapStop> {
    for f in &record.files {
        let staged = dir.join(&f.path);
        let meta = match fs::symlink_metadata(&staged) {
            Ok(m) => m,
            Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
            Err(e) => return Err(SwapStop { file: f.path.clone(), why: e.to_string() }),
        };
        if !meta.is_file() || meta.len() != f.len {
            return Err(SwapStop {
                file: f.path.clone(),
                why: format!("the staged file has {} bytes, the record says {}", meta.len(), f.len),
            });
        }
        let dest = root.join(&f.path);
        if let Some(parent) = dest.parent() {
            if let Err(e) = op_hook().and_then(|()| after_op(fs::create_dir_all(parent))) {
                return Err(SwapStop { file: f.path.clone(), why: e.to_string() });
            }
        }
        if let Err(e) = put_in_place(&staged, &dest) {
            if f.optional {
                log::warn!("{} not put in place: {e}; the save does without it", f.path);
                let _ = fs::remove_file(&staged);
                continue;
            }
            return Err(SwapStop { file: f.path.clone(), why: e.to_string() });
        }
    }
    // The removals are part of the recorded swap: a removal that fails keeps the record and the
    // folder, so the next settle retries it — deleting the record here would lose the removal and
    // leave a file of the old save beside the new one for good.
    for rel in &record.removals {
        if let Err(e) = op_hook().and_then(|()| after_op(remove_file_if_exists(&root.join(rel)))) {
            log::warn!("{} could not be removed: {e}", root.join(rel).display());
            notices.push(format!(
                "the scan is saved in full, but {rel} could not be removed ({e}); saving again or opening the project finishes the clean-up"
            ));
            return Ok(());
        }
    }
    let mut pending = false;
    for name in [COMMIT_FILE, OWNER_FILE] {
        if op_hook().and_then(|()| after_op(remove_file_if_exists(&dir.join(name)))).is_err() {
            pending = true;
        }
    }
    // The folder holds only this save's own remainders now (every recorded file was put in place
    // or, optional, deleted): the emptied subfolders go with it.
    if op_hook().and_then(|()| after_op(fs::remove_dir_all(dir))).is_err() {
        pending = true;
    }
    if pending {
        notices.push("the save is complete, but its clean-up could not finish; saving again or opening the project finishes it".to_string());
    }
    Ok(())
}

/// What settling the save folders of a project folder did.
#[derive(Debug)]
pub struct Settled {
    /// One plain sentence per folder that was finished or set aside.
    pub notices: Vec<String>,
    /// Why the open or save must not proceed (a folder of a program that may still be running, a
    /// swap that could not be finished, a damaged file). Nothing was deleted.
    pub refused: Option<String>,
}

/// Looks at each `.scancraft-save-*` folder of `root` (the open holds the lock, a save holds the
/// per-root lock): finishes a recorded swap whose project file on disk is the recorded old or new
/// one, and sets every other folder aside. Folders of a program that may still be running stay as
/// they are; one with a valid record refuses with one plain sentence.
pub fn settle_save_folders(root: &Path) -> Settled {
    settle_save_folders_with_probe(root, None)
}

/// [`settle_save_folders`] with the process look-up given (tests).
#[doc(hidden)]
pub fn settle_save_folders_with_probe(root: &Path, probe: Option<&dyn Fn(u32) -> ProcessProbe>) -> Settled {
    match try_root(root) {
        Some(_guard) => settle_locked(root, probe),
        None => Settled { notices: Vec::new(), refused: Some(busy_sentence()) },
    }
}

/// [`settle_save_folders`] with the per-root lock already held.
fn settle_locked(root: &Path, probe: Option<&dyn Fn(u32) -> ProcessProbe>) -> Settled {
    let mut out = Settled { notices: Vec::new(), refused: None };
    let folders = save_folders(root);
    let classified: Vec<(&PathBuf, Folder)> = folders.iter().map(|dir| (dir, classify(root, dir, probe))).collect();
    // A recorded save of a program that may still be running stops everything: the disk may be
    // mid-swap, so nothing is touched at all.
    if let Some((_, Folder::Running(who))) = classified.iter().find(|(_, f)| matches!(f, Folder::Running(_))) {
        out.refused = Some(format!("{who}; nothing was touched — wait for it to end, or save to another folder"));
        return out;
    }
    for (dir, folder) in classified {
        match folder {
            Folder::Running(_) => unreachable!("checked above"),
            Folder::Leave => {}
            Folder::NoRecord | Folder::Third => set_aside(root, dir, &mut out),
            Folder::New(record, damaged) => {
                if damaged {
                    // The project file is the new one: the disk holds the whole new state, the
                    // damaged staged file is garbage.
                    set_aside(root, dir, &mut out);
                } else {
                    finish(root, dir, &record, &mut out);
                }
            }
            Folder::Old(record, nothing_placed, damaged) => {
                if damaged {
                    if nothing_placed {
                        // Nothing was put in place: the project on disk is whole, the folder garbage.
                        set_aside(root, dir, &mut out);
                    } else {
                        out.refused = Some(format!("the interrupted save in {} is damaged at a staged file; the project may be incomplete", dir.display()));
                    }
                } else {
                    finish(root, dir, &record, &mut out);
                }
            }
        }
        if out.refused.is_some() {
            break;
        }
    }
    out
}

/// Finishes a recorded swap and says so.
fn finish(root: &Path, dir: &Path, record: &CommitRecord, out: &mut Settled) {
    let mut notices = Vec::new();
    match swap_in(root, dir, record, &mut notices) {
        Ok(()) => {
            out.notices.push("the last save was interrupted and has been finished now; the project is complete".to_string());
            out.notices.extend(notices);
        }
        Err(stop) => out.refused = Some(stop.sentence()),
    }
}

/// Renames a save folder once to `unfinished-save-<date>-<n>/` and says so in one plain sentence.
/// It never blocks anything, is never read as part of the project, is not taken into a bundle and
/// is not mentioned again on later opens.
fn set_aside(root: &Path, dir: &Path, out: &mut Settled) {
    let (y, mo, d, ..) = civil_utc(unix_now());
    let date = format!("{y:04}-{mo:02}-{d:02}");
    for n in 1..1000u32 {
        let target = root.join(format!("{SET_ASIDE_PREFIX}{date}-{n}"));
        match rename_noreplace(dir, &target) {
            Ok(()) => {
                out.notices.push(format!(
                    "the folder {} holds the files of a save that was interrupted; it can be deleted when nothing is missing",
                    target.file_name().map(|n| n.to_string_lossy()).unwrap_or_default()
                ));
                return;
            }
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(e) => {
                log::warn!("{} could not be set aside: {e}", dir.display());
                return;
            }
        }
    }
}

/// What a read-only open finds in the save folders of `root`. It writes nothing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReadOnlySave {
    /// Open as usual.
    Open,
    /// Open as usual, and tell the user this one plain sentence.
    OpenWithNotice(String),
    /// Refuse with this one plain sentence (opening normally finishes the save).
    Refuse(String),
}

/// The read-only look at the save folders of `root`: a recorded swap whose files are partly in
/// place cannot be read without writing, so the open refuses in one plain sentence; one that had
/// not replaced anything yet reads the old state as it lies; without a valid record the project is
/// whole and opens as usual.
pub fn inspect_save_folders_read_only(root: &Path) -> ReadOnlySave {
    inspect_save_folders_read_only_with_probe(root, None)
}

/// [`inspect_save_folders_read_only`] with the process look-up given (tests).
#[doc(hidden)]
pub fn inspect_save_folders_read_only_with_probe(root: &Path, probe: Option<&dyn Fn(u32) -> ProcessProbe>) -> ReadOnlySave {
    let Some(_guard) = try_root(root) else { return ReadOnlySave::Refuse(busy_sentence()) };
    let folders = save_folders(root);
    let classified: Vec<(&PathBuf, Folder)> = folders.iter().map(|dir| (dir, classify(root, dir, probe))).collect();
    if let Some((_, Folder::Running(who))) = classified.iter().find(|(_, f)| matches!(f, Folder::Running(_))) {
        return ReadOnlySave::Refuse(format!("{who}; nothing on disk was changed"));
    }
    let mut notice: Option<String> = None;
    for (_, folder) in classified {
        match folder {
            Folder::Running(_) => unreachable!("checked above"),
            Folder::Leave | Folder::NoRecord | Folder::Third => {}
            Folder::New(_, _) => {
                notice.get_or_insert_with(|| "the last save was interrupted after its project file was in place; the project on disk is complete".to_string());
            }
            Folder::Old(_, nothing_placed, damaged) => {
                if nothing_placed {
                    notice.get_or_insert_with(|| "the last save was interrupted before it replaced any file; this is the state from before that save".to_string());
                } else if damaged {
                    return ReadOnlySave::Refuse(
                        "the last save was interrupted and a staged file is damaged; open the project normally (with the lock) to see what is damaged".to_string(),
                    );
                } else {
                    return ReadOnlySave::Refuse(
                        "the last save was interrupted and its files are partly in place; open the project normally (with the lock) to finish it".to_string(),
                    );
                }
            }
        }
    }
    match notice {
        Some(n) => ReadOnlySave::OpenWithNotice(n),
        None => ReadOnlySave::Open,
    }
}

/// Whether `root` holds a save folder with a valid record (one an open or save would finish).
/// Used to tell an occupied target folder from a free one; writes nothing.
#[doc(hidden)]
pub fn has_pending_save(root: &Path) -> bool {
    save_folders(root).iter().any(|dir| read_commit(dir).is_some())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fsutil::{atomic_write, atomic_write_optional, block_replacing, fail_writes_after, remove_after};

    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("scancraft-save-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// A save of two files and a removal over an old state, as the app's write_project does.
    fn save_two(dir: &Path) -> Result<(), String> {
        save_set(dir, || Ok("Part.scancraft".to_string()), || {
            atomic_write(&dir.join("pass-1/keyframes.bin"), b"new keyframes").map_err(|e| e.to_string())?;
            remove_after(&dir.join("outputs/old.ply"));
            atomic_write(&dir.join("Part.scancraft"), b"new project").map_err(|e| e.to_string())?;
            Ok(())
        })
        .map(|_| ())
    }

    fn old_state(dir: &Path) {
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        fs::create_dir_all(dir.join("outputs")).unwrap();
        fs::write(dir.join("pass-1/keyframes.bin"), b"old keyframes").unwrap();
        fs::write(dir.join("outputs/old.ply"), b"old output").unwrap();
        fs::write(dir.join("Part.scancraft"), b"old project").unwrap();
    }

    fn names(dir: &Path) -> Vec<String> {
        let mut names: Vec<String> = fs::read_dir(dir).unwrap().map(|e| e.unwrap().file_name().to_string_lossy().into_owned()).collect();
        names.sort();
        names
    }

    /// A save that fails while writing leaves the project untouched and nothing behind; the next
    /// save starts fresh and succeeds.
    #[test]
    fn a_failed_save_leaves_nothing_and_the_next_save_works() {
        let dir = temp("failwrite");
        old_state(&dir);
        for limit in 0..40u64 {
            fail_writes_after(Some(limit));
            let result = save_two(&dir);
            fail_writes_after(None);
            if result.is_ok() {
                break;
            }
            assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project", "limit {limit}");
            assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"old keyframes", "limit {limit}");
            assert_eq!(names(&dir), ["Part.scancraft", "outputs", "pass-1"], "limit {limit}: nothing is left behind");
        }
        save_two(&dir).expect("the clean save works");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes");
        assert!(!dir.join("outputs/old.ply").exists(), "the removal happened after the swap");
        assert_eq!(names(&dir), ["Part.scancraft", "outputs", "pass-1"], "no save folder is left");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A file another program holds open stops the swap mid-way: record and folder stay, the error
    /// says saving again finishes it, and the next save (which settles first) succeeds.
    #[test]
    fn a_held_file_keeps_the_record_and_the_next_save_finishes_it() {
        let dir = temp("held");
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let err = save_two(&dir).unwrap_err();
        block_replacing(None);
        assert!(err.contains("saved in full") && err.contains("Part.scancraft"), "{err}");
        // The keyframes were already swapped, the project file not: the folder with its record stays.
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project");
        assert!(names(&dir).iter().any(|n| n.starts_with(SAVE_FOLDER_PREFIX)), "the save folder stays");
        // Opening (settling) finishes the swap.
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        assert!(!names(&dir).iter().any(|n| n.starts_with(SAVE_FOLDER_PREFIX)), "the folder is gone");
        // And a save that finds the held file still held says so again, then works once it is free.
        block_replacing(Some(&dir.join("pass-1/keyframes.bin")));
        let err = save_two(&dir).unwrap_err();
        block_replacing(None);
        assert!(err.contains("saved in full"), "{err}");
        save_two(&dir).expect("the save after the file was let go works");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        let _ = fs::remove_dir_all(&dir);
    }

    /// The optional file (the legacy project.json stub): when it cannot be put in place the save
    /// has still worked.
    #[test]
    fn a_file_the_save_can_do_without_does_not_fail_it() {
        // A required file in the way fails the save.
        let dir = temp("optional-required");
        old_state(&dir);
        fs::remove_file(dir.join("project.json")).ok();
        fs::create_dir_all(dir.join("project.json/in the way")).unwrap();
        let save = |dir: &Path, optional: bool| {
            save_set(dir, || Ok("Part.scancraft".to_string()), || {
                atomic_write(&dir.join("pass-1/keyframes.bin"), b"new keyframes").map_err(|e| e.to_string())?;
                if optional {
                    atomic_write_optional(&dir.join("project.json"), b"new stub").map_err(|e| e.to_string())?;
                } else {
                    atomic_write(&dir.join("project.json"), b"new stub").map_err(|e| e.to_string())?;
                }
                atomic_write(&dir.join("Part.scancraft"), b"new project").map_err(|e| e.to_string())
            })
            .map(|_| ())
        };
        assert!(save(&dir, false).is_err(), "a required file in the way fails the save");
        let _ = fs::remove_dir_all(&dir);
        // The same file optional and held by another program: the save works without it.
        let dir = temp("optional-held");
        old_state(&dir);
        fs::write(dir.join("project.json"), b"old stub").unwrap();
        block_replacing(Some(&dir.join("project.json")));
        save(&dir, true).expect("the optional file does not fail the save");
        block_replacing(None);
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        assert_eq!(fs::read(dir.join("project.json")).unwrap(), b"old stub", "the held file was left as it was");
        assert!(!names(&dir).iter().any(|n| n.starts_with(SAVE_FOLDER_PREFIX)), "no folder is left: {:?}", names(&dir));
        let _ = fs::remove_dir_all(&dir);
    }

    /// A save folder without a valid record is set aside (never blocks, never read as project);
    /// one of a program that may still be running is left alone; a third project version sets the
    /// folder aside; a damaged record is no record.
    #[test]
    fn save_folders_are_finished_or_set_aside() {
        let dir = temp("folders");
        old_state(&dir);
        // No record at all: set aside.
        let junk = dir.join(format!("{SAVE_FOLDER_PREFIX}1-2-3"));
        fs::create_dir_all(junk.join("pass-1")).unwrap();
        fs::write(junk.join("pass-1/keyframes.bin"), b"partial").unwrap();
        // A damaged record: no valid record, set aside.
        let damaged = dir.join(format!("{SAVE_FOLDER_PREFIX}4-5-6"));
        fs::create_dir_all(&damaged).unwrap();
        fs::write(damaged.join(COMMIT_FILE), b"{not json").unwrap();
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none());
        assert_eq!(settled.notices.len(), 2, "{:?}", settled.notices);
        assert!(!junk.exists() && !damaged.exists());
        assert!(names(&dir).iter().filter(|n| n.starts_with(SET_ASIDE_PREFIX)).count() == 2, "{:?}", names(&dir));
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project", "the project is untouched");
        // A second settle mentions nothing again.
        let settled = settle_save_folders(&dir);
        assert!(settled.notices.is_empty() && settled.refused.is_none(), "{:?}", settled);
        // A save works right over the set-aside folders.
        save_two(&dir).expect("the save works beside set-aside folders");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A record whose owner may still be running refuses the open and the save, and nothing is
    /// touched; a dead owner's recorded swap is finished.
    #[test]
    fn a_record_of_a_maybe_running_save_is_not_touched() {
        let dir = temp("running");
        old_state(&dir);
        // Build a real interrupted save: stop the swap by holding the project file.
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = dir.join(names(&dir).into_iter().find(|n| n.starts_with(SAVE_FOLDER_PREFIX)).expect("the save folder stays"));
        // Give the record a foreign owner (another program's save).
        let record_path = folder.join(COMMIT_FILE);
        let mut record: serde_json::Value = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
        record["owner"] = serde_json::to_value(Owner {
            app: "ScanCraft 0.3.0".into(),
            pid: 4242,
            host: crate::fsutil::host_name(),
            process_started_ms: None,
            since: 0,
            token: "foreign".into(),
        })
        .unwrap();
        fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
        // The owner may still be running (probed alive): refuse, touch nothing.
        let before = snapshot(&dir);
        let alive = |_: u32| ProcessProbe::readable(None);
        let settled = settle_save_folders_with_probe(&dir, Some(&alive));
        assert!(settled.refused.is_some(), "{:?}", settled);
        assert_eq!(snapshot(&dir), before, "nothing was touched");
        let inspected = inspect_save_folders_read_only_with_probe(&dir, Some(&alive));
        assert!(matches!(inspected, ReadOnlySave::Refuse(_)), "{inspected:?}");
        assert_eq!(snapshot(&dir), before, "the read-only look wrote nothing");
        // The owner is dead: the swap is finished.
        let dead = |_: u32| ProcessProbe::gone();
        let settled = settle_save_folders_with_probe(&dir, Some(&dead));
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        assert!(!folder.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    /// A third project version (somebody saved in between, an older app or another PC): the folder
    /// is old news and is set aside, the disk state is left as it is.
    #[test]
    fn a_third_project_version_sets_the_folder_aside() {
        let dir = temp("third");
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        // Somebody else saved in between: a different project file now.
        fs::write(dir.join("Part.scancraft"), b"somebody else's project").unwrap();
        let project_files = |snap: &[(String, Vec<u8>)]| {
            snap.iter().filter(|(rel, _)| !rel.starts_with(SAVE_FOLDER_PREFIX) && !rel.starts_with(SET_ASIDE_PREFIX)).cloned().collect::<Vec<_>>()
        };
        let before = snapshot(&dir);
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(settled.notices.len(), 1, "{:?}", settled.notices);
        assert!(names(&dir).iter().any(|n| n.starts_with(SET_ASIDE_PREFIX)));
        let after = snapshot(&dir);
        assert_eq!(project_files(&after), project_files(&before), "only the folder moved");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"somebody else's project");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A staged file with the wrong length: set aside when nothing was put in place yet, refused
    /// with what is damaged once files were swapped.
    #[test]
    fn a_damaged_staged_file_is_set_aside_or_named() {
        let dir = temp("damaged");
        old_state(&dir);
        // Nothing put in place yet: stop the save right after its record (hold every file).
        block_replacing(Some(&dir.join("pass-1/keyframes.bin")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = dir.join(names(&dir).into_iter().find(|n| n.starts_with(SAVE_FOLDER_PREFIX)).expect("the folder"));
        // Damage a staged file.
        fs::write(folder.join("pass-1/keyframes.bin"), b"corrupt").unwrap();
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert!(names(&dir).iter().any(|n| n.starts_with(SET_ASIDE_PREFIX)), "set aside: {:?}", names(&dir));
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project", "the old state is whole");
        // Partly put in place: the open says what is damaged and refuses.
        let _ = fs::remove_dir_all(&dir);
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = dir.join(names(&dir).into_iter().find(|n| n.starts_with(SAVE_FOLDER_PREFIX)).expect("the folder"));
        // The keyframes were swapped already; damage the staged project file.
        fs::write(folder.join("Part.scancraft"), b"corrupt").unwrap();
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.as_ref().is_some_and(|r| r.contains("damaged")), "{:?}", settled);
        let inspected = inspect_save_folders_read_only(&dir);
        assert!(matches!(inspected, ReadOnlySave::Refuse(_)), "{inspected:?}");
        let _ = fs::remove_dir_all(&dir);
    }

    /// The read-only look writes nothing: a swap that had not replaced anything reads the old
    /// state with a notice, a partly swapped one refuses, a finished one opens with a notice.
    #[test]
    fn a_read_only_open_writes_nothing() {
        let dir = temp("readonly");
        old_state(&dir);
        // Not replaced anything yet: hold the first file of the swap.
        block_replacing(Some(&dir.join("pass-1/keyframes.bin")));
        let _ = save_two(&dir);
        block_replacing(None);
        let before = snapshot(&dir);
        match inspect_save_folders_read_only(&dir) {
            ReadOnlySave::OpenWithNotice(_) => {}
            other => panic!("expected a notice, got {other:?}"),
        }
        assert_eq!(snapshot(&dir), before, "nothing on disk changed");
        // The normal open finishes it.
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none());
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        // Partly in place: refuse.
        let _ = fs::remove_dir_all(&dir);
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        let before = snapshot(&dir);
        assert!(matches!(inspect_save_folders_read_only(&dir), ReadOnlySave::Refuse(_)));
        assert_eq!(snapshot(&dir), before, "nothing on disk changed");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A removal that fails keeps the record and the folder: the next settle retries it, and the
    /// save itself has still completed (the project file is in place). Deleting the record anyway
    /// would lose the removal and leave a file of the old save beside the new one for good.
    #[test]
    fn a_failed_removal_keeps_the_record_and_the_next_settle_finishes_it() {
        let dir = temp("failed-removal");
        let save = |dir: &Path| {
            save_set(dir, || Ok("Part.scancraft".to_string()), || {
                atomic_write(&dir.join("pass-1/keyframes.bin"), b"new keyframes").map_err(|e| e.to_string())?;
                remove_after(&dir.join("outputs/old.ply"));
                atomic_write(&dir.join("Part.scancraft"), b"new project").map_err(|e| e.to_string())?;
                Ok(())
            })
        };
        // Find the operation index of the removal: the hook fails the operation there.
        let mut found = false;
        for m in 0..64u64 {
            let _ = fs::remove_dir_all(&dir);
            old_state(&dir);
            crate::fsutil::arm_op_hook(Some(m), false);
            let result = save(&dir);
            crate::fsutil::arm_op_hook(None, false);
            if let Ok(((), notices)) = result {
                if notices.iter().any(|n| n.contains("could not be removed")) {
                    found = true;
                    break;
                }
            }
        }
        assert!(found, "no operation index fails the removal");
        // The state the failed removal left: the new files are in place, the old file stays, and
        // the record and folder stay with it.
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project", "the new project file is in place");
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes");
        assert_eq!(fs::read(dir.join("outputs/old.ply")).unwrap(), b"old output", "the removal did not happen");
        let folder = dir.join(names(&dir).into_iter().find(|n| n.starts_with(SAVE_FOLDER_PREFIX)).expect("the folder stays"));
        assert!(folder.join(COMMIT_FILE).is_file(), "the record stays");
        // The next settle retries the removal and finishes the clean-up.
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert!(!folder.exists(), "the folder is gone after the retry");
        assert!(!dir.join("outputs/old.ply").exists(), "the removal happened");
        assert_eq!(names(&dir), ["Part.scancraft", "outputs", "pass-1"]);
        let _ = fs::remove_dir_all(&dir);
    }

    /// Two saves in a row, the first interrupted mid-swap: the second settles the first, then
    /// writes its own; a save on another thread of the same project is refused while one runs.
    #[test]
    fn two_saves_in_a_row_and_one_at_a_time_per_folder() {
        let dir = temp("twice");
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        save_two(&dir).expect("the second save settles the first and writes its own");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        assert!(!names(&dir).iter().any(|n| n.starts_with(SAVE_FOLDER_PREFIX)), "no folder is left: {:?}", names(&dir));
        // A held per-root lock (another thread's save) refuses.
        let guard = hold_root_for_test(&dir).expect("the lock is free");
        assert!(save_two(&dir).is_err(), "a save beside a running one is refused");
        assert!(matches!(settle_save_folders(&dir).refused, Some(_)));
        drop(guard);
        save_two(&dir).expect("the save works once the other ended");
        let _ = fs::remove_dir_all(&dir);
    }

    fn snapshot(root: &Path) -> Vec<(String, Vec<u8>)> {
        let mut out: Vec<(String, Vec<u8>)> = crate::fsutil::walk_files(root)
            .unwrap()
            .into_iter()
            .map(|f| (f.rel, fs::read(&f.path).unwrap()))
            .collect();
        out.sort_by(|a, b| a.0.cmp(&b.0));
        out
    }
}
