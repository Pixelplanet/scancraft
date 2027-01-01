//! The save of a project folder: the whole new set of files is written into a folder of its own
//! inside the project folder (`.scancraft-save-<id>/`), recorded in `commit.json`, and only then
//! swapped in. **A save that cannot finish goes back at once** — an unfinished swap exists after
//! a crash or a power loss, or when a running save could not put its files back either. The eight rules and the review findings they answer are in
//! `docs/reports/2026-12-26-save-memory.md`; in short (rule 8, the raw recordings, lives in the
//! app):
//!
//! 1. Stage everything (streamed, as before); write the record last, before anything is replaced.
//! 2. Swap file by file, the project file last: the old file into the save folder's `old/` first,
//!    then the new one into its place; the folder goes away (record first) only when the whole
//!    swap is done. Removals move into `old/` too, never deleted outright.
//! 3. Any error during the swap while the program runs puts everything back at once from the old
//!    files and says the project on disk is unchanged (held files retried about two seconds
//!    first); if putting back fails too, the record stays — the state after a crash.
//! 4. An open or save that finds a record looks at each file and either finishes (every staged
//!    file there and whole) or puts back (every old file there), finishing preferred; a held file
//!    is retried, then refused with "… is used by another program; try again". "Swapped or not"
//!    is decided by whether the staged file still exists (a rename consumes it), and every content
//!    check hashes the WHOLE file (streamed) — a same-length change in the middle is noticed. Once
//!    the project file verifiably holds the new content the save is committed and never put back.
//! 5. When neither is possible: never block — move the folder aside as `unfinished-save-<date>-<n>/`
//!    with one sentence (the project may hold files of two saves; keep the folder until checked).
//!    When the move itself fails, the sentence is said all the same — never silent.
//! 6. One record at a time: a save settles an existing record first and never writes a second
//!    beside it — when a record could not be disposed of, the save refuses with one sentence; of
//!    two records (two computers) the one whose old project file matches is handled.
//! 7. A save says "saved" only when its own swap has finished.
//!
//! Two rules decide every doubtful case: (a) a file is only replaced, moved or deleted when it is
//! certain that it belongs to this save — otherwise nothing is touched; (b) no state blocks saving
//! or opening for ever.

use std::cell::RefCell;
use std::collections::HashMap;
use std::fs::{self, File, Metadata};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, MutexGuard, OnceLock, TryLockError};
use std::time::Duration;

use serde::{Deserialize, Serialize};

use crate::lock::{project_lock_held, Liveness, Owner};
use crate::IoError;

use super::{
    after_op, civil_utc, format_bytes, full_drive, full_drive_text, free_text, held_by_test, is_safe_relative, mtime_ns, op_hook, own_save_path, rel_string, remove_waiting,
    rename_noreplace, rename_replace, save_root_key, sha256_file, unix_now,
};

/// The prefix of a save folder in the project folder: `.scancraft-save-<owner token>`.
pub const SAVE_FOLDER_PREFIX: &str = ".scancraft-save-";
/// The prefix of a save folder that was set aside: `unfinished-save-<date>-<n>`.
pub const SET_ASIDE_PREFIX: &str = "unfinished-save-";
/// The record inside a save folder, written once every file is complete, before the swap.
pub const COMMIT_FILE: &str = "commit.json";
/// The owner inside a save folder, written first, so a folder without a record still says whose it is.
pub const OWNER_FILE: &str = "owner.json";
/// The subfolder of a save folder the old files are moved into during the swap.
const OLD_AREA: &str = "old";
const COMMIT_FORMAT: u32 = 2;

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

/// Whether `rel` is a path this project's own save can write: [`own_save_path`], and not the save
/// folder's own `old/` area.
fn record_path_ok(rel: &str) -> bool {
    is_safe_relative(rel) && own_save_path(rel) && rel.split('/').next() != Some(OLD_AREA)
}

/// What a file's place held when the record was written: its length and time of change.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PlaceStamp {
    pub len: u64,
    pub mtime_ns: u64,
}

/// Whether a place still holds what `recorded` says it held: the same length, and the change time
/// equal within 2 seconds or different by whole hours up to 24 (FAT rounds times, network drives
/// and time zones shift them by whole hours).
pub fn places_equal(recorded: Option<PlaceStamp>, current: Option<PlaceStamp>) -> bool {
    match (recorded, current) {
        (None, None) => true,
        (Some(a), Some(b)) => a.len == b.len && times_equal(a.mtime_ns, b.mtime_ns),
        _ => false,
    }
}

fn times_equal(a: u64, b: u64) -> bool {
    let diff = a.abs_diff(b);
    if diff <= 2_000_000_000 {
        return true;
    }
    const HOUR_NS: u64 = 3_600_000_000_000;
    let hours = diff / HOUR_NS;
    (1..=24).contains(&hours) && diff % HOUR_NS == 0
}

fn place_stamp_of(meta: &Metadata) -> PlaceStamp {
    PlaceStamp { len: meta.len(), mtime_ns: mtime_ns(meta) }
}

/// Whether a place's stamp proves its content is unchanged since the record (finding E, run 5):
/// the same length, exactly the same modification time, and a time stamp fine enough to show a
/// write at all (a sub-second component). A whole-second stamp may come from a coarse file system
/// (FAT rounds to 2 s, some network drives to 1 s), where a same-length write inside one slot
/// leaves the stamp unchanged — there the safe side re-reads the content instead of skipping it.
fn stamp_proves_unchanged(recorded: Option<PlaceStamp>, current: PlaceStamp) -> bool {
    recorded.is_some_and(|p| p.len == current.len && p.mtime_ns == current.mtime_ns && p.mtime_ns % 1_000_000_000 != 0)
}

/// One file of a save's record: its path relative to the project folder, the byte length and a
/// short fingerprint of the staged (new) content, whether the save can do without it, what its
/// place held when the record was written, and a fingerprint of that old content (empty when there
/// was none or it could not be read — such a place is never treated as still holding the old file).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommitFile {
    pub path: String,
    pub len: u64,
    #[serde(default)]
    pub optional: bool,
    #[serde(default)]
    pub place: Option<PlaceStamp>,
    /// SHA-256 over the whole staged file (streamed in chunks, never whole in memory).
    #[serde(default)]
    pub sha: String,
    /// SHA-256 over the whole old file at the place, read when the record was written; empty
    /// when there was none. A place whose old content could not be read fails the save before
    /// the record, so an existing place always has one (finding 2).
    #[serde(default)]
    pub old_sha: String,
}

/// A file the save removes once its own files are in place (moved into the save folder, so a
/// put-back restores it), with what its place held when the record was written.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommitRemoval {
    pub path: String,
    #[serde(default)]
    pub place: Option<PlaceStamp>,
    #[serde(default)]
    pub len: u64,
    /// Fingerprint of the file at its place when the record was written (SHA-256 over the whole
    /// file); empty when there was none or it could not be read then — such a removal is never
    /// done (rule a).
    #[serde(default)]
    pub sha: String,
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
    /// The new files in the order they are put in place: the project file after every other file,
    /// the legacy `project.json` stub (when the save writes one) after the project file.
    pub files: Vec<CommitFile>,
    /// Files already in the folder that this save moves into its folder after its files are in place.
    #[serde(default)]
    pub removals: Vec<CommitRemoval>,
}

/// The save running on this thread, if any: where its folder is and what it has written.
struct Set {
    root: PathBuf,
    dir: PathBuf,
    /// (relative path, byte length, optional, hash of what was written) in write order.
    files: Vec<(String, u64, bool, Option<String>)>,
    removals: Vec<String>,
}

thread_local! {
    static SET: RefCell<Option<Set>> = const { RefCell::new(None) };
    /// Test hook: the next `n` reads of this path fail as if another program held the file open.
    static BLOCKED_READS: RefCell<Option<(PathBuf, u32)>> = const { RefCell::new(None) };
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

/// Registers a finished staged file (its final path, byte length and the hash of what was
/// written, when the writer hashed it — finding E, run 5).
pub(crate) fn register_written(path: &Path, len: u64, sha: Option<String>) {
    SET.with(|s| {
        if let Some(set) = s.borrow_mut().as_mut() {
            match rel_of(&set.root, path) {
                Some(rel) => set.files.push((rel, len, false, sha)),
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
                if let Some(last) = set.files.iter_mut().rev().find(|(r, _, _, _)| *r == rel) {
                    last.2 = true;
                }
            }
        }
    });
}

/// Whether the running save has written `path` (it is staged, not in its place yet).
pub(crate) fn is_written(path: &Path) -> bool {
    SET.with(|s| s.borrow().as_ref().is_some_and(|set| rel_of(&set.root, path).is_some_and(|rel| set.files.iter().any(|(r, _, _, _)| *r == rel))))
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

fn busy_sentence() -> String {
    "a save of this project is still running on this computer; wait for it to end, then save again".to_string()
}

/// For tests: the next `n` reads of `path` fail as if another program held the file open (a virus
/// scanner, a sync client), then they work. `None`: every read works.
#[cfg(test)]
pub fn block_reads(path: Option<(&Path, u32)>) {
    BLOCKED_READS.with(|b| *b.borrow_mut() = path.map(|(p, n)| (p.to_path_buf(), n)));
}

/// Whether the test hook fails the next read of `path` (and counts it down).
fn read_blocked(path: &Path) -> bool {
    BLOCKED_READS.with(|b| {
        let mut b = b.borrow_mut();
        match b.as_mut() {
            Some((p, left)) if p == path && *left > 0 => {
                *left -= 1;
                true
            }
            _ => false,
        }
    })
}

/// Runs `f` on `path` with the read retries: a file another program briefly holds open is retried
/// for about two seconds, then the error is returned. `Ok(None)` when the file is not there. One
/// hooked operation per call (the stop and fail matrices count these).
fn waiting<T>(path: &Path, f: impl Fn(&Path) -> io::Result<T>) -> io::Result<Option<T>> {
    op_hook()?;
    let mut wait = Duration::from_millis(20);
    for attempt in 0..9 {
        let blocked = read_blocked(path);
        if !blocked {
            match f(path) {
                Ok(v) => return Ok(Some(v)),
                Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
                Err(e) if attempt == 8 => return Err(e),
                Err(_) => {}
            }
        } else if attempt == 8 {
            return Err(io::Error::new(io::ErrorKind::Other, "held by another program (test)"));
        }
        std::thread::sleep(wait);
        wait = (wait * 2).min(Duration::from_millis(500));
    }
    unreachable!()
}

fn read_waiting(path: &Path) -> io::Result<Option<Vec<u8>>> {
    waiting(path, |p| fs::read(p))
}

fn meta_waiting(path: &Path) -> io::Result<Option<Metadata>> {
    waiting(path, |p| fs::symlink_metadata(p))
}

fn sha256_waiting(path: &Path) -> io::Result<Option<String>> {
    waiting(path, |p| sha256_file(p))
}

fn unreadable_sentence(path: &Path) -> String {
    format!("{} could not be read just now, probably because another program has it open; try again", path.display())
}

fn held_sentence(path: &Path) -> String {
    format!("{} is used by another program; try again", path.display())
}

/// Runs `save` as one save of the project folder `root`: settles the save folders already there
/// (rule 6), writes every new file into a fresh `.scancraft-save-<id>/` folder, records them in
/// `commit.json`, then swaps them in (the project file last). `project_rel` names the project file
/// relative to `root`; it is evaluated after the settle, so a save finished there is seen. A
/// failure before the record deletes this save's own folder; a failure during the swap puts
/// everything back at once (rule 3) and says the project on disk is unchanged; only when putting
/// back fails too does the record stay (the state after a crash).
/// Finding D (run 5): what settling an earlier interrupted save did is never lost — every error
/// after the settle carries its sentences as well, so the user reads both.
fn with_settled_notices(error: String, notices: &[String]) -> String {
    // Point 3 (run 6): a notice the error already contains is not added again — when the
    // set-aside itself fails, its sentence is carried both as the refusal and as a notice.
    let mut out = error;
    for n in notices {
        if !out.contains(n.as_str()) {
            out = format!("{out} · {n}");
        }
    }
    out
}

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
    let settled = settle_locked(root, true);
    if let Some(refused) = settled.refused {
        return Err(with_settled_notices(refused, &settled.notices));
    }
    let project_rel = project_rel().map_err(|e| with_settled_notices(e, &settled.notices))?;
    if !record_path_ok(&project_rel) {
        return Err(with_settled_notices(
            format!("{project_rel} is not a project file inside the project folder"),
            &settled.notices,
        ));
    }
    // The note of a full-drive failure is per save (save-core-2).
    super::clear_full_drive();
    let (dir, owner) = create_save_folder(root).map_err(|e| with_settled_notices(full_drive_sentence(root, e), &settled.notices))?;
    let (out, mut notices) = match run_save(root, &dir, &owner, &project_rel, save) {
        Ok(ok) => ok,
        Err(e) => return Err(with_settled_notices(e, &settled.notices)),
    };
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
            Err(e) => {
                // The create may have succeeded before the error was reported (a crash window,
                // or the test hook): take the folder back when it is ours — empty, under the
                // fresh name. A foreign folder (a name collision) is never empty and stays.
                if fs::read_dir(&dir).ok().is_some_and(|mut d| d.next().is_none()) {
                    let _ = fs::remove_dir(&dir);
                }
                return Err(format!("the save folder {} could not be created: {e}", dir.display()));
            }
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
/// complete, before anything is put in place (rule 1: the record is written last).
fn write_commit(dir: &Path, record: &CommitRecord) -> io::Result<()> {
    let bytes = serde_json::to_vec(record).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    let tmp = dir.join(format!("{COMMIT_FILE}.tmp"));
    write_synced(&tmp, &bytes)?;
    op_hook()?;
    after_op(rename_replace(&tmp, &dir.join(COMMIT_FILE)))
}

/// What reading a save folder's record gave.
enum RecordState {
    /// No `commit.json`: the swap never began.
    Absent,
    /// There, but it cannot be read just now (after the retries): refuse, touch nothing.
    Unreadable(String),
    /// There, but it is no valid record of this version: the swap may have begun.
    Damaged,
    /// A record of a newer format: a newer ScanCraft has to open it.
    NewerFormat,
    /// A valid record.
    Valid(CommitRecord),
}

/// Whether the record's file order is one this version or the one before wrote: the project file
/// after every other file, with only the legacy `project.json` stub allowed after it (older
/// versions swapped the stub before the project file). Every step of a settle classifies each
/// file on its own, so either order settles; any other order is not a record of either version.
fn project_swap_order_ok(record: &CommitRecord) -> bool {
    let Some(pos) = record.files.iter().position(|f| f.path == record.project) else {
        return false;
    };
    record.files[pos + 1..].iter().all(|f| f.path == crate::project::LEGACY_PROJECT_FILE)
}

/// Reads and validates the record of a save folder.
fn read_commit(dir: &Path) -> RecordState {
    let path = dir.join(COMMIT_FILE);
    let bytes = match read_waiting(&path) {
        Ok(None) => return RecordState::Absent,
        Ok(Some(b)) => b,
        Err(_) => return RecordState::Unreadable(unreadable_sentence(&path)),
    };
    let record: CommitRecord = match serde_json::from_slice(&bytes) {
        Ok(r) => r,
        Err(_) => return RecordState::Damaged,
    };
    if record.format > COMMIT_FORMAT {
        return RecordState::NewerFormat;
    }
    if record.format != COMMIT_FORMAT
        || !record_path_ok(&record.project)
        || record.files.iter().any(|f| !record_path_ok(&f.path))
        || record.removals.iter().any(|r| !record_path_ok(&r.path))
        || !project_swap_order_ok(&record)
        || record.files.iter().any(|f| f.sha.is_empty())
    {
        return RecordState::Damaged;
    }
    RecordState::Valid(record)
}

/// The owner of a save folder without a valid record: the `owner.json` written first.
fn read_owner(dir: &Path) -> Result<Option<Owner>, String> {
    let path = dir.join(OWNER_FILE);
    match read_waiting(&path) {
        Ok(None) => Ok(None),
        Ok(Some(b)) => Ok(serde_json::from_slice(&b).ok()),
        Err(_) => Err(unreadable_sentence(&path)),
    }
}

/// The save folders of `root` (token-named ones only), by name.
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

/// Whether the owner of a save folder may still be running. A process of this one is never running
/// here (the per-root lock is held). Another host counts as ended when this process holds the
/// project's lock (a save always runs under it, so its holder knows the other host's save is over);
/// the read-only look, which holds no lock, cannot know and counts them as running.
fn owner_running(root: &Path, owner: &Owner, read_only: bool) -> bool {
    if owner.is_this_process() {
        return false;
    }
    match owner.liveness() {
        Liveness::Dead => false,
        Liveness::Unknown => {
            if read_only {
                true
            } else {
                !project_lock_held(root)
            }
        }
        _ => true,
    }
}

/// What stopped a swap or a settle loop. The record and the folder stay; the next open or save
/// starts again from the record (rule 4).
enum Stop {
    /// A file operation failed (a held file, no permission, a full drive, ...).
    Held { file: String, why: String },
    /// A place no longer holds what the record says it held: somebody wrote it meanwhile.
    Changed { file: String },
    /// A staged file is gone or not whole: the new content is lost.
    StagedLost { file: String },
    /// An old file is gone: the state from before the save cannot be restored.
    OldLost { file: String },
    /// A file cannot be read just now.
    Unreadable(String),
}

impl std::fmt::Display for Stop {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Stop::Held { file, why } => write!(f, "{file}: {why}"),
            Stop::Changed { file } => write!(f, "{file} was changed by another program meanwhile"),
            Stop::StagedLost { file } => write!(f, "the staged file {file} is gone or damaged"),
            Stop::OldLost { file } => write!(f, "the old file {file} is gone"),
            Stop::Unreadable(s) => write!(f, "{s}"),
        }
    }
}

impl Stop {
    /// The one plain sentence for a stop while settling (rule 4: try again).
    fn settle_sentence(&self, root: &Path) -> String {
        match self {
            Stop::Held { file, .. } => held_sentence(&root.join(file)),
            Stop::Unreadable(s) => s.clone(),
            Stop::Changed { file } => format!("{} was changed by another program meanwhile; try again", root.join(file).display()),
            Stop::StagedLost { file } => format!("the staged file {} of the interrupted save is gone; try again", root.join(file).display()),
            Stop::OldLost { file } => format!("the old file {} of the interrupted save is gone; try again", root.join(file).display()),
        }
    }

    /// The reason a save of this program gives for its own stop (rule 3).
    fn own_sentence(&self, root: &Path) -> String {
        match self {
            Stop::Held { file, why } => format!("{} could not be put in place ({why})", root.join(file).display()),
            Stop::Changed { file } => format!("{} was changed by another program meanwhile", root.join(file).display()),
            Stop::StagedLost { file } => format!("the staged file {} is gone or damaged", root.join(file).display()),
            Stop::OldLost { file } => format!("the old file {} is gone", root.join(file).display()),
            Stop::Unreadable(s) => s.clone(),
        }
    }
}

/// What a place holds right now: no file, a file (with its stamp), or something that is not a
/// regular file (a directory — never moved or replaced by a save).
enum PlaceNow {
    Absent,
    File(PlaceStamp),
    Other,
}

fn place_now(path: &Path) -> Result<PlaceNow, Stop> {
    match meta_waiting(path) {
        Ok(None) => Ok(PlaceNow::Absent),
        Ok(Some(m)) if m.is_file() => Ok(PlaceNow::File(place_stamp_of(&m))),
        Ok(Some(_)) => Ok(PlaceNow::Other),
        Err(_) => Err(Stop::Unreadable(unreadable_sentence(path))),
    }
}

/// What a file's place holds for the record: the new content, the old content, nothing (as
/// recorded), or something else (somebody wrote it meanwhile).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Dest {
    New,
    Old,
    Absent,
    Third,
}

/// Classifies the place of one recorded file (rule 4: look at each file). A rename consumes the
/// staged file: while it still lies in the save folder, the new content cannot be in its place,
/// so `New` is only possible when the staged file is gone (finding 1). The hashes cover the whole
/// content (streamed), so a same-length change in the middle of a file is noticed; the old
/// content is only believed when its hash was recorded (rule a).
fn classify_dest(root: &Path, dir: &Path, f: &CommitFile) -> Result<Dest, Stop> {
    let dest = root.join(&f.path);
    let staged_path = dir.join(&f.path);
    let staged_gone = match meta_waiting(&staged_path) {
        Ok(m) => m.is_none(),
        Err(_) => return Err(Stop::Unreadable(unreadable_sentence(&staged_path))),
    };
    match place_now(&dest)? {
        PlaceNow::Absent => Ok(Dest::Absent),
        PlaceNow::Other => Ok(Dest::Third),
        PlaceNow::File(stamp) => {
            if staged_gone && stamp.len == f.len && !f.sha.is_empty() {
                match sha256_waiting(&dest) {
                    Ok(Some(h)) if h == f.sha => return Ok(Dest::New),
                    Ok(_) => {}
                    Err(_) => return Err(Stop::Unreadable(unreadable_sentence(&dest))),
                }
            }
            if let Some(place) = f.place {
                if places_equal(Some(place), Some(stamp)) && !f.old_sha.is_empty() {
                    match sha256_waiting(&dest) {
                        Ok(Some(h)) if h == f.old_sha => return Ok(Dest::Old),
                        Ok(_) => {}
                        Err(_) => return Err(Stop::Unreadable(unreadable_sentence(&dest))),
                    }
                }
            }
            Ok(Dest::Third)
        }
    }
}

/// What a file of the save is — staged or moved aside: whole (the recorded length and
/// whole-content hash), damaged, or gone. An empty hash lets the length alone decide — only for a
/// removal's old copy, whose move into the save folder was verified when it happened; a recorded
/// file's old copy without a hash is not verifiable (rule a, [`oldcopy_of`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum FileState {
    Whole,
    Damaged,
    Absent,
}

fn classify_file(path: &Path, len: u64, sha: &str) -> Result<FileState, Stop> {
    match meta_waiting(path) {
        Ok(None) => Ok(FileState::Absent),
        Ok(Some(m)) if m.is_file() && m.len() == len => {
            if sha.is_empty() {
                return Ok(FileState::Whole);
            }
            match sha256_waiting(path) {
                Ok(Some(h)) if h == sha => Ok(FileState::Whole),
                Ok(_) => Ok(FileState::Damaged),
                Err(_) => Err(Stop::Unreadable(unreadable_sentence(path))),
            }
        }
        Ok(Some(_)) => Ok(FileState::Damaged),
        Err(_) => Err(Stop::Unreadable(unreadable_sentence(path))),
    }
}

/// What the staged copy of one recorded file is.
fn classify_staged(dir: &Path, f: &CommitFile) -> Result<FileState, Stop> {
    classify_file(&dir.join(&f.path), f.len, &f.sha)
}

/// The old copy of one recorded file (moved aside during the swap), when the file had one.
/// Without a recorded hash of the old content the copy is not verifiable — the length alone does
/// not tell a same-length rewrite apart — and counts as damaged (rule a).
fn oldcopy_of(dir: &Path, f: &CommitFile) -> Result<FileState, Stop> {
    match f.place {
        Some(place) => {
            if f.old_sha.is_empty() {
                return Ok(FileState::Damaged);
            }
            classify_file(&dir.join(OLD_AREA).join(&f.path), place.len, &f.old_sha)
        }
        None => Ok(FileState::Absent),
    }
}

/// Old and new content are byte-identical (a save that writes the same bytes again): a place
/// holding the new fingerprint holds the old one too, so putting back means leaving it — moving
/// it away and back could only lose it (F1).
fn same_content(f: &CommitFile) -> bool {
    f.place.is_some() && !f.old_sha.is_empty() && f.old_sha == f.sha
}

/// What the place of a recorded removal holds.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum RemDest {
    /// Still the file the record names (stamp and fingerprint match): the save may move it aside.
    Recorded,
    /// Gone (already moved into the save folder, or lost).
    Absent,
    /// The stamp matches but the content was never fingerprinted: not certain, never touched.
    Unverifiable,
    /// Something else: somebody wrote it meanwhile.
    Third,
}

fn classify_removal_dest(root: &Path, r: &CommitRemoval) -> Result<RemDest, Stop> {
    let dest = root.join(&r.path);
    match place_now(&dest)? {
        PlaceNow::Absent => Ok(RemDest::Absent),
        PlaceNow::Other => Ok(RemDest::Third),
        PlaceNow::File(stamp) => {
            let Some(place) = r.place else { return Ok(RemDest::Third) };
            if !places_equal(Some(place), Some(stamp)) {
                return Ok(RemDest::Third);
            }
            if r.sha.is_empty() {
                return Ok(RemDest::Unverifiable);
            }
            match sha256_waiting(&dest) {
                Ok(Some(h)) if h == r.sha => Ok(RemDest::Recorded),
                Ok(_) => Ok(RemDest::Third),
                Err(_) => Err(Stop::Unreadable(unreadable_sentence(&dest))),
            }
        }
    }
}

/// What settling one record decided (rule 4): finish, put back, or set aside (rule 5).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Decision {
    Finish,
    GoBack,
    SetAside,
}

/// Looks at each file of the record and decides: finish when every staged file is there and whole
/// (and no place was written by somebody else), put back when every old file is there, else set
/// aside (rule 5). Finishing is preferred. Once the project file verifiably holds the new
/// content, the swap reached its commit point: the save is committed (it may have been reported,
/// with only its clean-up failing) and is never put back by a later open. (The project file is
/// swapped after every other file but the legacy stub, so "last" is not the test.)
fn decide(root: &Path, dir: &Path, record: &CommitRecord) -> Result<Decision, Stop> {
    let mut finish_ok = true;
    let mut goback_ok = true;
    let mut committed = false;
    for f in &record.files {
        let d = classify_dest(root, dir, f)?;
        let s = classify_staged(dir, f)?;
        let o = oldcopy_of(dir, f)?;
        let f_ok = match (d, s) {
            (Dest::New, _) => true,
            (Dest::Old | Dest::Absent, FileState::Whole) => true,
            _ => false,
        };
        let g_ok = match (d, f.place.is_some(), o) {
            (Dest::Third, _, _) => false,
            (Dest::Old, true, _) => true,
            (Dest::Old, false, _) => false,
            (Dest::New, true, _) if same_content(f) => true,
            (Dest::New, true, FileState::Whole) => true,
            (Dest::New, true, _) => false,
            (Dest::New, false, _) => true,
            (Dest::Absent, true, FileState::Whole) => true,
            (Dest::Absent, true, _) => false,
            (Dest::Absent, false, _) => true,
        };
        finish_ok &= f_ok;
        goback_ok &= g_ok;
        // The project file decides whether the save counts (rule 4): once it verifiably holds the
        // new content the swap reached its commit point — also when the legacy stub is swapped
        // after it.
        if f.path == record.project && d == Dest::New {
            committed = true;
        }
    }
    for r in &record.removals {
        match classify_removal_dest(root, r)? {
            RemDest::Third => {
                finish_ok = false;
                goback_ok = false;
            }
            RemDest::Absent => {
                // Put back needs the old copy to restore; finishing does not need the file.
                if !matches!(classify_file(&dir.join(OLD_AREA).join(&r.path), r.len, &r.sha)?, FileState::Whole) {
                    goback_ok = false;
                }
            }
            RemDest::Recorded | RemDest::Unverifiable => {}
        }
    }
    if committed {
        // A reported save is never undone by a later open (the review's not-counted finding).
        goback_ok = false;
    }
    Ok(if finish_ok {
        Decision::Finish
    } else if goback_ok {
        Decision::GoBack
    } else {
        Decision::SetAside
    })
}

/// One rename of the swap: retried on a briefly held file (Windows errors 5/32/33, about two
/// seconds — rule 3), and failed at once by the test hook when the file is "held".
fn swap_rename(from: &Path, to: &Path) -> io::Result<()> {
    if held_by_test(from) || held_by_test(to) {
        return Err(io::Error::new(io::ErrorKind::PermissionDenied, "used by another program (test)"));
    }
    op_hook()?;
    after_op(rename_replace(from, to))
}

/// `create_dir_all` as one hooked operation.
fn make_dir_all(path: &Path) -> io::Result<()> {
    op_hook()?;
    after_op(fs::create_dir_all(path))
}

fn held(file: &str, e: io::Error) -> Stop {
    Stop::Held { file: file.to_string(), why: e.to_string() }
}

/// Puts one recorded file in place: the old file into the save folder first (when `old_aside`),
/// then the staged file into its place. Shared by the running swap and the finish.
fn place_file(root: &Path, dir: &Path, f: &CommitFile, old_aside: bool) -> Result<(), Stop> {
    let dest = root.join(&f.path);
    let oldcopy = dir.join(OLD_AREA).join(&f.path);
    if old_aside {
        if let Some(parent) = oldcopy.parent() {
            make_dir_all(parent).map_err(|e| held(&f.path, e))?;
        }
        swap_rename(&dest, &oldcopy).map_err(|e| held(&f.path, e))?;
    }
    if let Some(parent) = dest.parent() {
        make_dir_all(parent).map_err(|e| held(&f.path, e))?;
    }
    swap_rename(&dir.join(&f.path), &dest).map_err(|e| held(&f.path, e))
}

/// Moves one recorded removal into the save folder. Shared by the running swap and the finish.
fn remove_file(root: &Path, dir: &Path, r: &CommitRemoval) -> Result<(), Stop> {
    let oldcopy = dir.join(OLD_AREA).join(&r.path);
    if let Some(parent) = oldcopy.parent() {
        make_dir_all(parent).map_err(|e| held(&r.path, e))?;
    }
    swap_rename(&root.join(&r.path), &oldcopy).map_err(|e| held(&r.path, e))
}

/// The swap of a running save (rule 2): file by file, the old file into the save folder first,
/// then the new one into its place; the project file last; then the removals. Every place is
/// re-checked against the record first — stamp and whole-content hash, so a same-length rewrite
/// within the time tolerance is not overwritten either (rule a, finding 1) — and every staged
/// file is re-verified before it is placed. On any error the caller puts everything back with
/// [`goback_files`].
fn swap_forward(root: &Path, dir: &Path, record: &CommitRecord) -> Result<(), Stop> {
    for f in &record.files {
        let dest = root.join(&f.path);
        match place_now(&dest)? {
            PlaceNow::Absent if f.place.is_none() => {}
            PlaceNow::Absent => return Err(Stop::OldLost { file: f.path.clone() }),
            PlaceNow::File(stamp) if f.place.is_some_and(|p| places_equal(Some(p), Some(stamp))) => {
                // Finding E (run 5): the old content is re-read only when the place may have
                // changed since the record — an exactly unchanged, fine-grained stamp proves it
                // did not (stamp_proves_unchanged). A deliberate utimes forgery is not noticed
                // then: the swap replaces the file as if it were unchanged (no put-back runs on a
                // successful swap). If a later file fails, the put-back does refuse — the old
                // copy in old/ is the foreign content, not the recorded old hash.
                if !stamp_proves_unchanged(f.place, stamp) {
                    match sha256_waiting(&dest) {
                        Ok(Some(h)) if !f.old_sha.is_empty() && h == f.old_sha => {}
                        Ok(_) => return Err(Stop::Changed { file: f.path.clone() }),
                        Err(_) => return Err(Stop::Unreadable(unreadable_sentence(&dest))),
                    }
                }
            }
            _ => return Err(Stop::Changed { file: f.path.clone() }),
        }
        if !matches!(classify_staged(dir, f)?, FileState::Whole) {
            return Err(Stop::StagedLost { file: f.path.clone() });
        }
        if let Err(e) = place_file(root, dir, f, f.place.is_some()) {
            if !f.optional {
                return Err(e);
            }
            // The save does without this one: put the old file back where it was, if it was moved
            // aside, then go on without the file. The staged file is KEPT: while it exists the
            // place cannot be taken for the new content (finding 1), and a later finish may still
            // place it.
            if f.place.is_some() && matches!(place_now(&dest)?, PlaceNow::Absent) {
                swap_rename(&dir.join(OLD_AREA).join(&f.path), &dest).map_err(|e2| {
                    Stop::Held { file: f.path.clone(), why: format!("{e}; and the old file could not be put back: {e2}") }
                })?;
            }
            log::warn!("{} not put in place: {e}; the save does without it", f.path);
        }
    }
    for r in &record.removals {
        match classify_removal_dest(root, r)? {
            RemDest::Recorded => remove_file(root, dir, r)?,
            // Not certain it is the same file, or somebody wrote it meanwhile: never removed
            // (rule a). The save goes on without the removal.
            RemDest::Absent | RemDest::Unverifiable | RemDest::Third => {
                log::warn!("{} is not removed: it is gone, unverifiable or changed meanwhile", root.join(&r.path).display())
            }
        }
    }
    Ok(())
}

/// Finishes a recorded swap (rule 4): a plain loop over the record, continuing where the crash
/// stopped. Every step can be repeated. The caller removes the folder afterwards.
fn finish_files(root: &Path, dir: &Path, record: &CommitRecord) -> Result<(), Stop> {
    for f in &record.files {
        match (classify_dest(root, dir, f)?, classify_staged(dir, f)?) {
            (Dest::New, _) => {}
            (Dest::Old, FileState::Whole) => place_file(root, dir, f, true)?,
            // The old file is already aside (a crash between the two renames) or there was none.
            (Dest::Absent, FileState::Whole) => place_file(root, dir, f, false)?,
            (Dest::Old | Dest::Absent, _) => return Err(Stop::StagedLost { file: f.path.clone() }),
            (Dest::Third, _) => return Err(Stop::Changed { file: f.path.clone() }),
        }
    }
    for r in &record.removals {
        match classify_removal_dest(root, r)? {
            RemDest::Recorded => remove_file(root, dir, r)?,
            RemDest::Absent | RemDest::Unverifiable | RemDest::Third => {
                log::warn!("{} is not removed: it is gone, unverifiable or changed meanwhile", root.join(&r.path).display())
            }
        }
    }
    Ok(())
}

/// Puts a swap back (rules 3 and 4): a plain loop over the record in reverse, from the old files
/// in the save folder — the one put-back path for a failed running save and for a crashed one.
/// Every step can be repeated. One file that cannot be verified or moved does NOT abort the loop:
/// every other file is still restored and the first problem is reported at the end (finding 2) —
/// the caller keeps the record then, and the next open or save starts again from it. The caller
/// removes the record and the folder only when nothing was left over.
fn goback_files(root: &Path, dir: &Path, record: &CommitRecord) -> Result<(), Stop> {
    let mut first: Option<Stop> = None;
    for f in record.files.iter().rev() {
        if let Err(stop) = goback_one(root, dir, f) {
            if first.is_none() {
                first = Some(stop);
            }
        }
    }
    for r in record.removals.iter().rev() {
        if let Err(stop) = goback_removal(root, dir, r) {
            if first.is_none() {
                first = Some(stop);
            }
        }
    }
    match first {
        None => Ok(()),
        Some(stop) => Err(stop),
    }
}

/// Puts one recorded file back. A file whose place still holds the old content (never swapped, or
/// already put back) is left alone; a swapped one is moved back to its staged name and the old
/// file restored from the save folder; a place that is empty after a crash between the two
/// renames gets its old file back.
fn goback_one(root: &Path, dir: &Path, f: &CommitFile) -> Result<(), Stop> {
    let dest = root.join(&f.path);
    // Finding B (run 5), point 2 (run 6): while the staged copy is still there and whole AND this
    // save never moved the old file into old/ (it is not there), the place was never this save's
    // to restore — leave it as it is, whatever it holds or whether it is gone, and say nothing
    // about it: a held, foreign-written or deleted place is not this save's doing, and reporting
    // it as a failed put-back kept the record and let a later open publish (or warn about) a save
    // that was reported failed. Once old/<path> exists the save is between its two renames: fall
    // through, so an empty place is restored from old/ and a place holding something else is
    // reported as changed — the old copy in old/ is the only old content left. A place that
    // cannot be looked at keeps the record (the safe side: it cannot be proven untouched).
    if matches!(classify_staged(dir, f)?, FileState::Whole) {
        let old_moved = !matches!(meta_waiting(&dir.join(OLD_AREA).join(&f.path)), Ok(None));
        if !old_moved {
            let _ = place_now(&dest)?; // an unreadable place still keeps the record
            return Ok(());
        }
    }
    let d = classify_dest(root, dir, f)?;
    match d {
        // Old and new content identical: the place already holds both, so putting back means
        // leaving it — moving it away and back could only lose it.
        Dest::New if same_content(f) => return Ok(()),
        Dest::New => {
            // The staged name is free (the rename consumed it — that is why this is New).
            swap_rename(&dest, &dir.join(&f.path)).map_err(|e| held(&f.path, e))?;
        }
        Dest::Old => return Ok(()),
        Dest::Absent => {}
        Dest::Third => return Err(Stop::Changed { file: f.path.clone() }),
    }
    if f.place.is_some() {
        match oldcopy_of(dir, f)? {
            FileState::Whole => {
                if matches!(place_now(&dest)?, PlaceNow::Absent) {
                    if let Some(parent) = dest.parent() {
                        make_dir_all(parent).map_err(|e| held(&f.path, e))?;
                    }
                    swap_rename(&dir.join(OLD_AREA).join(&f.path), &dest).map_err(|e| held(&f.path, e))?;
                }
            }
            FileState::Absent | FileState::Damaged => return Err(Stop::OldLost { file: f.path.clone() }),
        }
    }
    Ok(())
}

/// Puts one recorded removal back: the old copy returns to its place when the place is empty.
fn goback_removal(root: &Path, dir: &Path, r: &CommitRemoval) -> Result<(), Stop> {
    let dest = root.join(&r.path);
    let oldcopy = dir.join(OLD_AREA).join(&r.path);
    if let FileState::Whole = classify_file(&oldcopy, r.len, &r.sha)? {
        if matches!(place_now(&dest)?, PlaceNow::Absent) {
            if let Some(parent) = dest.parent() {
                make_dir_all(parent).map_err(|e| held(&r.path, e))?;
            }
            swap_rename(&oldcopy, &dest).map_err(|e| held(&r.path, e))?;
        }
    }
    Ok(())
}

/// Removes the record of a save folder once (one hooked operation); a missing record is no error,
/// so a retry after a transient failure finishes the clean-up.
fn remove_record_once(dir: &Path) -> io::Result<()> {
    op_hook()?;
    match after_op(remove_waiting(&dir.join(COMMIT_FILE))) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        other => other,
    }
}

/// Removes the record first, then the owner, then the save folder (rule 2: only when the whole
/// swap is done does the folder go away, the record first — a crash in between leaves a folder
/// without a record, which the next settle sets aside, never finishes).
fn cleanup_dir(dir: &Path) -> io::Result<()> {
    remove_record_once(dir)?;
    let remove = |path: &Path| -> io::Result<()> {
        op_hook()?;
        match after_op(remove_waiting(path)) {
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
            other => other,
        }
    };
    remove(&dir.join(OWNER_FILE))?;
    op_hook()?;
    match after_op(fs::remove_dir_all(dir)) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        other => other,
    }
}

/// [`cleanup_dir`], retried a few times: a transient failure must not leave a folder behind when
/// the swap itself is done.
fn cleanup_with_retry(dir: &Path) -> io::Result<()> {
    let mut last = None;
    for _ in 0..3 {
        match cleanup_dir(dir) {
            Ok(()) => return Ok(()),
            Err(e) => last = Some(e),
        }
    }
    Err(last.expect("three attempts"))
}

/// Removes just the record of a save folder, retried against a transient failure. Used when the
/// rest of the clean-up could not finish: without its record a leftover folder is never finished
/// or put back by a later open, only set aside.
fn remove_record_retry(dir: &Path) -> io::Result<()> {
    let mut last = None;
    for _ in 0..3 {
        match remove_record_once(dir) {
            Ok(()) => return Ok(()),
            Err(e) => last = Some(e),
        }
    }
    Err(last.expect("three attempts"))
}

/// Whether a set-aside folder holds nothing the project could need: no save's record and no file
/// under `old`. One with either may hold the only copy of what an interrupted save replaced, so it
/// is never offered for deletion and never deleted. Anything that cannot be read counts as held.
pub(crate) fn set_aside_is_expendable(dir: &Path) -> bool {
    let not_there = |e: &io::Error| e.kind() == io::ErrorKind::NotFound;
    let no_record = matches!(fs::symlink_metadata(dir.join(COMMIT_FILE)), Err(e) if not_there(&e));
    let no_old = match fs::read_dir(dir.join(OLD_AREA)) {
        Ok(mut entries) => entries.next().is_none(),
        Err(e) => not_there(&e),
    };
    no_record && no_old
}

/// The error `e` of a save that failed before it replaced anything, with what a full drive means
/// added when that was the cause (save-core-2). The leftover folders of earlier interrupted saves
/// that can be deleted ([`set_aside_is_expendable`]) are named, each with its size. A `root`
/// that is a bundle's working folder is not what the user chose to save to: the sentence names
/// the folder the working folders are in, and gives no Save As advice (another place for a
/// bundle is written through the same folder).
fn full_drive_sentence(root: &Path, e: String) -> String {
    if !full_drive() {
        return e;
    }
    let mut leftovers: Vec<String> = Vec::new();
    if let Ok(entries) = fs::read_dir(root) {
        for entry in entries.flatten() {
            let name = entry.file_name().to_string_lossy().into_owned();
            if name.starts_with(SET_ASIDE_PREFIX) && entry.path().is_dir() && set_aside_is_expendable(&entry.path()) {
                leftovers.push(format!("{} ({})", entry.path().display(), format_bytes(folder_size(&entry.path()))));
            }
        }
    }
    leftovers.sort();
    let leftovers = if leftovers.is_empty() {
        String::new()
    } else {
        format!(" The folder{} {} can be deleted to free room.", if leftovers.len() == 1 { "" } else { "s" }, leftovers.join(", "))
    };
    if root.join(crate::workdir::STATE_FILE).is_file() {
        // The parent: a new bundle's own working folder is removed again after the failure.
        let folders = root.parent().unwrap_or(root).display();
        let free = free_text(root);
        return format!("{e}. The drive is full: a bundle's project is first written into ScanCraft's working folders in {folders}, and {free}. No bundle was written.{leftovers} Free some room on that drive.");
    }
    // Asked before anything was swapped in: what is there now is what was there before.
    format!("{e}. {}", full_drive_text(root, "project", crate::project::is_project(root), &leftovers))
}

/// The bytes of every file under `dir` (for save-core-2's message).
fn folder_size(dir: &Path) -> u64 {
    fn walk(dir: &Path, out: &mut u64) {
        let Ok(entries) = fs::read_dir(dir) else { return };
        for entry in entries.flatten() {
            if entry.path().is_dir() {
                walk(&entry.path(), out);
            } else if let Ok(m) = entry.metadata() {
                *out += m.len();
            }
        }
    }
    let mut out = 0;
    walk(dir, &mut out);
    out
}

/// Runs the save with the set active, then records and swaps it in (rules 1-3, 7).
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
            return Err(full_drive_sentence(root, e));
        }
    };
    let set = SET.with(|s| s.borrow_mut().take()).expect("the set is still here");
    drop(clear);
    let record = match build_record(root, dir, owner, project_rel, &set) {
        Ok(record) => record,
        Err(e) => {
            let _ = fs::remove_dir_all(dir);
            return Err(full_drive_sentence(root, e));
        }
    };
    if let Err(e) = write_commit(dir, &record) {
        let _ = fs::remove_dir_all(dir);
        return Err(full_drive_sentence(root, format!("the save's record could not be written, so no file was replaced: {e}")));
    }
    let mut notices = Vec::new();
    match swap_forward(root, dir, &record) {
        Ok(()) => {
            // Rule 7: the save says "saved" only now, when its own swap has finished.
            if let Err(e) = cleanup_with_retry(dir) {
                // The swap is done and committed (the project file is in place): the record must
                // not survive to be put back by a later open — remove it on its own when the whole
                // clean-up could not finish. A folder without its record is only ever set aside.
                match remove_record_retry(dir) {
                    Ok(()) => {
                        log::warn!("the save folder {} could not be removed: {e}", dir.display());
                        notices.push("the save is complete, but its folder could not be removed; it can be deleted".to_string());
                    }
                    Err(e2) => {
                        log::warn!("the save folder {} could not be removed: {e}; and its record not removed either: {e2}", dir.display());
                        notices.push("the save is complete, but its clean-up could not finish; saving again or opening the project finishes it".to_string());
                    }
                }
            }
            Ok((out, notices))
        }
        Err(stop) => {
            // Rule 3: put everything back at once, from the old files.
            match goback_files(root, dir, &record) {
                Ok(()) => {
                    // The record must go with the put-back; a record left behind would be
                    // finished by the next settle (rule 4), publishing a save that failed.
                    if let Err(e) = remove_record_retry(dir) {
                        return Err(format!(
                            "{}; the project on disk is unchanged, but the save's record could not be removed ({e}) — opening the project or saving again sorts it out",
                            stop.own_sentence(root)
                        ));
                    }
                    let _ = cleanup_with_retry(dir);
                    let suffix = if matches!(stop, Stop::OldLost { .. }) {
                        "; the other files are back as they were"
                    } else {
                        "; the project on disk is unchanged"
                    };
                    Err(format!("{}{suffix}", stop.own_sentence(root)))
                }
                Err(back) => Err(format!(
                    "{}; putting the old files back also failed ({}) — the record of this save is kept, and opening the project or saving again sorts it out",
                    stop.own_sentence(root),
                    back.own_sentence(root)
                )),
            }
        }
    }
}

/// The place state of the file at `path` right now (record time), `None` when there is no file.
/// `Err` when it cannot be read just now: the save then fails before its record, so nothing is
/// replaced.
fn place_stamp_now(path: &Path) -> Result<Option<PlaceStamp>, String> {
    match meta_waiting(path) {
        Ok(None) => Ok(None),
        Ok(Some(m)) if !m.is_file() => Ok(None),
        Ok(Some(m)) => Ok(Some(place_stamp_of(&m))),
        Err(_) => Err(unreadable_sentence(path)),
    }
}

/// The swap order of a save's staged files: the project file after every other file (a crash
/// before it leaves the old project whole), and the legacy `project.json` stub — written only as
/// the pointer to the new project file — after the project file. A crash between the two leaves
/// the new project file in place and the old `project.json` beside it, which
/// [`crate::project::locate`] opens; the reverse order would leave a stub naming a file that does
/// not exist yet.
fn swap_order(files: &mut Vec<(String, u64, bool, Option<String>)>, project_rel: &str) -> Result<(), String> {
    let Some(pos) = files.iter().position(|(rel, _, _, _)| rel == project_rel) else {
        return Err(format!("the save did not write its project file {project_rel}; nothing was replaced"));
    };
    let project = files.remove(pos);
    files.push(project);
    if project_rel != crate::project::LEGACY_PROJECT_FILE {
        if let Some(pos) = files.iter().position(|(rel, _, _, _)| rel == crate::project::LEGACY_PROJECT_FILE) {
            let stub = files.remove(pos);
            files.push(stub);
        }
    }
    Ok(())
}

/// Builds the record from what the save wrote: the files in swap order (see [`swap_order`]), each
/// with what its place held now and fingerprints of the staged and the old content; the removals
/// (not one that was written after all) with their place states; and the hashes of the one small
/// file — the project file before and after.
fn build_record(root: &Path, dir: &Path, owner: &Owner, project_rel: &str, set: &Set) -> Result<CommitRecord, String> {
    if set.files.iter().any(|(rel, _, _, _)| !record_path_ok(rel)) || set.removals.iter().any(|rel| !record_path_ok(rel)) {
        return Err("the save named a file that is not this project's own; nothing was replaced".to_string());
    }
    let mut files: Vec<(String, u64, bool, Option<String>)> = set.files.clone();
    swap_order(&mut files, project_rel)?;
    let written: std::collections::HashSet<&str> = files.iter().map(|(rel, _, _, _)| rel.as_str()).collect();
    let removals: Vec<String> = set.removals.iter().filter(|rel| !written.contains(rel.as_str())).cloned().collect();
    make_record(root, dir, owner, project_rel, &files, &removals)
}

/// The record for a list of staged files (write order, project file last) and removals, with what
/// every place holds right now.
fn make_record(
    root: &Path,
    dir: &Path,
    owner: &Owner,
    project_rel: &str,
    files: &[(String, u64, bool, Option<String>)],
    removals: &[String],
) -> Result<CommitRecord, String> {
    let mut recorded: Vec<CommitFile> = Vec::with_capacity(files.len());
    for (path, len, optional, written_sha) in files {
        let staged = dir.join(path);
        // Finding E (run 5): a file this save wrote carries the hash of its writing; only one
        // without it (a test-built record) is read back here.
        let sha = match written_sha {
            Some(h) => h.clone(),
            None => sha256_file(&staged).map_err(|e| format!("the staged file {path} could not be read: {e}"))?,
        };
        let place_path = root.join(path);
        let place = place_stamp_now(&place_path)?;
        // The hash of the old content, read with the same retries as the project file. If it
        // cannot be read, the save fails BEFORE the record: an empty hash would make the place
        // unverifiable later and the put-back impossible (finding 2).
        let old_sha = if place.is_some() {
            match sha256_waiting(&place_path) {
                Ok(Some(h)) => h,
                _ => return Err(unreadable_sentence(&place_path)),
            }
        } else {
            String::new()
        };
        recorded.push(CommitFile { path: path.clone(), len: *len, optional: *optional, place, sha, old_sha });
    }
    let mut recorded_removals: Vec<CommitRemoval> = Vec::with_capacity(removals.len());
    for rel in removals {
        let place_path = root.join(rel);
        let place = place_stamp_now(&place_path)?;
        let len = place.map(|p| p.len).unwrap_or(0);
        // A removal whose target cannot be read is never done (rule a); the hash is read with the
        // retries so a brief hold does not leave it empty. If it still cannot be read, the save
        // fails BEFORE the record, like a file's old content (finding 2): an empty hash would let
        // the swap skip the removal silently while the save claims success (rule 7) — the file
        // would stay forever, and no record would be left to finish it.
        let sha = if place.is_some() {
            match sha256_waiting(&place_path) {
                Ok(Some(h)) => h,
                _ => return Err(unreadable_sentence(&place_path)),
            }
        } else {
            String::new()
        };
        recorded_removals.push(CommitRemoval { path: rel.clone(), place, len, sha });
    }
    let project_path = root.join(project_rel);
    let project_old_sha256 = match sha256_waiting(&project_path) {
        Ok(h) => h,
        Err(_) => return Err(unreadable_sentence(&project_path)),
    };
    // Finding E (run 5): the staged project file's hash is the one its writing produced (the
    // entry above); only a record without it reads the file back.
    let project_new_sha256 = match recorded.iter().find(|f| f.path == project_rel) {
        Some(f) if !f.sha.is_empty() => f.sha.clone(),
        _ => match sha256_waiting(&dir.join(project_rel)) {
            Ok(Some(h)) => h,
            Ok(None) => return Err(format!("the staged project file {project_rel} is gone; nothing was replaced")),
            Err(_) => return Err(unreadable_sentence(&dir.join(project_rel))),
        },
    };
    Ok(CommitRecord {
        format: COMMIT_FORMAT,
        owner: owner.clone(),
        project: project_rel.to_string(),
        project_old_sha256,
        project_new_sha256,
        files: recorded,
        removals: recorded_removals,
    })
}

/// What settling the save folders of a project folder did.
#[derive(Debug)]
pub struct Settled {
    /// One plain sentence per folder that was finished, put back or set aside.
    pub notices: Vec<String>,
    /// Why the open or save must not proceed just now (a folder of a program that may still be
    /// running, a file held open past the retries). Nothing was deleted.
    pub refused: Option<String>,
}

/// Looks at each `.scancraft-save-*` folder of `root` (the open holds the lock, a save holds the
/// per-root lock): settles a recorded swap by rule 4 (finish or put back) or rule 5 (set aside,
/// never block), and sets every other save folder aside. Folders of a program that may still be
/// running stay as they are; one with a valid record refuses with one plain sentence.
pub fn settle_save_folders(root: &Path) -> Settled {
    match try_root(root) {
        Some(_guard) => settle_locked(root, false),
        None => Settled { notices: Vec::new(), refused: Some(busy_sentence()) },
    }
}

/// One save folder seen by the settle: its record and its owner.
struct SeenFolder {
    dir: PathBuf,
    record: RecordState,
    owner: Option<Owner>,
}

/// Reads every save folder of `root` (record and owner); `Err` with the plain sentence when one
/// cannot be read just now.
fn see_folders(root: &Path) -> Result<Vec<SeenFolder>, String> {
    let mut seen = Vec::new();
    for dir in save_folders(root) {
        let record = read_commit(&dir);
        let owner = match &record {
            RecordState::Valid(r) => Some(r.owner.clone()),
            _ => read_owner(&dir)?,
        };
        seen.push(SeenFolder { dir, record, owner });
    }
    Ok(seen)
}

/// The one plain sentence that stops everything before anything is touched, if any: a record of a
/// program that may still be running, an unreadable record, a newer format — and, for the
/// read-only look, a damaged record (a normal open sorts those out).
fn first_refusal(root: &Path, seen: &[SeenFolder], read_only: bool) -> Option<String> {
    for s in seen {
        if matches!(s.record, RecordState::Valid(_)) && s.owner.as_ref().is_some_and(|o| owner_running(root, o, read_only)) {
            let who = s.owner.as_ref().map(|o| o.describe()).unwrap_or_default();
            return Some(format!("{who} may still be saving this project; nothing was touched — wait for it to end, then try again"));
        }
        match &s.record {
            RecordState::Unreadable(sentence) => return Some(sentence.clone()),
            RecordState::NewerFormat => {
                return Some("a save record here is of a newer format; a newer ScanCraft has to open the project".to_string())
            }
            RecordState::Damaged if read_only => {
                return Some("a save record here is damaged; open the project normally (with the lock) to sort it out".to_string())
            }
            _ => {}
        }
    }
    None
}

/// The indices of the records whose old or new project file matches what is on disk (rule 6).
fn matching_records(root: &Path, seen: &[SeenFolder]) -> Vec<usize> {
    let mut matching = Vec::new();
    let mut hash_cache: HashMap<String, Option<String>> = HashMap::new();
    for (i, s) in seen.iter().enumerate() {
        let RecordState::Valid(r) = &s.record else { continue };
        let hash = hash_cache
            .entry(r.project.clone())
            .or_insert_with(|| sha256_waiting(&root.join(&r.project)).ok().flatten())
            .clone();
        let is_old = match &r.project_old_sha256 {
            None => hash.is_none(),
            Some(h) => hash.as_deref() == Some(h.as_str()),
        };
        let is_new = hash.as_deref() == Some(r.project_new_sha256.as_str());
        if is_old || is_new {
            matching.push(i);
        }
    }
    matching
}

/// Settles the save folders of `root` with the per-root lock already held. `for_save`: a save
/// must not write a second record beside one that could not be disposed of (rule 6) and refuses
/// with the one plain sentence; an open is only told (rule 5, never block).
fn settle_locked(root: &Path, for_save: bool) -> Settled {
    let mut out = Settled { notices: Vec::new(), refused: None };
    let seen = match see_folders(root) {
        Ok(s) => s,
        Err(s) => {
            out.refused = Some(s);
            return out;
        }
    };
    // A recorded save of a program that may still be running stops everything: the disk may be
    // mid-swap, so nothing is touched at all.
    if let Some(refused) = first_refusal(root, &seen, false) {
        out.refused = Some(refused);
        return out;
    }
    // Rule 6: one record at a time. A single record is always handled (decide() re-checks every
    // file, so a project file written meanwhile is caught there); with several records (two
    // computers) the one whose old or new project file matches what is on disk is handled, and
    // when none or several match, all are set aside (rule 5, never block).
    let valid: Vec<usize> = seen
        .iter()
        .enumerate()
        .filter(|(_, s)| matches!(s.record, RecordState::Valid(_)))
        .map(|(i, _)| i)
        .collect();
    let handled = match valid.len() {
        0 => None,
        1 => Some(valid[0]),
        _ => {
            let matching = matching_records(root, &seen);
            (matching.len() == 1).then(|| matching[0])
        }
    };
    // A valid record whose folder could not be disposed of (set aside, or cleaned up after
    // finishing) is still here: a save refuses rather than write a second one beside it.
    let mut left: Option<String> = None;
    for (i, s) in seen.iter().enumerate() {
        match &s.record {
            RecordState::Valid(r) => {
                if Some(i) == handled {
                    settle_one(root, &s.dir, r, &mut out, for_save, &mut left);
                    if out.refused.is_some() {
                        return out;
                    }
                } else if let SetAsideResult::Failed(sentence) = set_aside(root, &s.dir, &mut out, &SetAside::Unresolvable) {
                    if left.is_none() {
                        left = Some(sentence);
                    }
                }
            }
            RecordState::Absent | RecordState::Damaged => {
                // No (valid) record: the swap never began, or cannot be read. A folder of a program
                // that may still be running is left as it is; any other is set aside. Without a
                // valid record this never blocks a save (there is no record to write beside).
                if s.owner.as_ref().is_some_and(|o| owner_running(root, o, false)) {
                    continue;
                }
                let why = if matches!(s.record, RecordState::Absent) { SetAside::NoRecord } else { SetAside::DamagedRecord };
                let _ = set_aside(root, &s.dir, &mut out, &why);
            }
            RecordState::Unreadable(_) | RecordState::NewerFormat => unreachable!("refused above"),
        }
    }
    if for_save {
        if let Some(sentence) = left {
            out.refused = Some(sentence);
        }
    }
    out
}

/// Settles one recorded swap (rule 4): decide from the record, then finish or put back; a file
/// held past the retries refuses with one plain sentence and nothing else changes; what cannot be
/// decided either way is set aside (rule 5, never block). A valid record that is still here
/// afterwards (its folder could not be set aside or cleaned up) is reported through `left`, so a
/// save refuses rather than write a second record beside it (rule 6).
fn settle_one(root: &Path, dir: &Path, record: &CommitRecord, out: &mut Settled, for_save: bool, left: &mut Option<String>) {
    for _ in 0..3 {
        let decision = match decide(root, dir, record) {
            Ok(d) => d,
            Err(stop) => {
                out.refused = Some(stop.settle_sentence(root));
                return;
            }
        };
        let result = match decision {
            Decision::SetAside => {
                return match set_aside(root, dir, out, &SetAside::Unresolvable) {
                    SetAsideResult::Moved => {}
                    SetAsideResult::Failed(sentence) => {
                        if left.is_none() {
                            *left = Some(sentence);
                        }
                    }
                };
            }
            Decision::Finish => finish_files(root, dir, record).map(|()| {
                out.notices.push("the last save was interrupted and has been finished now; the project is complete".to_string());
            }),
            Decision::GoBack => goback_files(root, dir, record).map(|()| {
                out.notices.push(
                    "the last save was interrupted and could not be finished; it has been put back — the project is as it was before that save".to_string(),
                );
            }),
        };
        match result {
            Ok(()) => {
                if let Err(e) = cleanup_with_retry(dir) {
                    log::warn!("the save folder {} could not be removed: {e}", dir.display());
                    out.notices.push(
                        "the interrupted save is sorted out, but its folder could not be removed; saving again or opening the project finishes it".to_string(),
                    );
                    // The record may still be there: a save must not write a second one beside it.
                    if for_save && matches!(read_commit(dir), RecordState::Valid(_)) && left.is_none() {
                        *left = Some(format!(
                            "the folder {} of the last save could not be removed ({e}); saving is not started while its record is still here — try again once it can be removed",
                            dir.display()
                        ));
                    }
                }
                return;
            }
            Err(stop @ (Stop::Held { .. } | Stop::Unreadable(_))) => {
                out.refused = Some(stop.settle_sentence(root));
                return;
            }
            Err(_) => continue, // changed meanwhile: decide again from the record
        }
    }
    if let SetAsideResult::Failed(sentence) = set_aside(root, dir, out, &SetAside::Unresolvable) {
        if left.is_none() {
            *left = Some(sentence);
        }
    }
}

/// Why a folder is set aside, for the one plain sentence that says so.
enum SetAside {
    /// No record: the swap never began; the project on disk is whole.
    NoRecord,
    /// A damaged record of an older format: the swap may have begun.
    DamagedRecord,
    /// Neither finishing nor putting back is possible (rule 5).
    Unresolvable,
}

/// What moving a save folder aside did.
enum SetAsideResult {
    /// Renamed to `unfinished-save-<date>-<n>`; the sentence was pushed to `out.notices`.
    Moved,
    /// The rename failed after the retries; the folder stays as it was and the one plain sentence
    /// was pushed to `out.notices` (finding 5: never silent). The sentence is returned so a save
    /// can refuse rather than write a second record beside the one that is still here (rule 6).
    Failed(String),
}

/// Renames a save folder once to `unfinished-save-<date>-<n>/` and says so in one plain sentence
/// (rule 5). It never blocks anything, is never read as part of the project, is not taken into a
/// bundle and is not mentioned again on later opens. The folder is always kept. The rename is
/// retried like `rename_replace` (on Windows a folder cannot be renamed while a program holds a
/// file inside it open); when it still fails, the sentence is said all the same (finding 5).
fn set_aside(root: &Path, dir: &Path, out: &mut Settled, why: &SetAside) -> SetAsideResult {
    let (y, mo, d, ..) = civil_utc(unix_now());
    let date = format!("{y:04}-{mo:02}-{d:02}");
    for n in 1..1000u32 {
        let target = root.join(format!("{SET_ASIDE_PREFIX}{date}-{n}"));
        let mut wait = Duration::from_millis(20);
        let mut attempt = 0;
        let renamed = loop {
            match rename_noreplace(dir, &target) {
                Ok(()) => break Ok(()),
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => break Err(e),
                Err(e) if attempt < 8 && cfg!(windows) && super::is_briefly_held(e.raw_os_error()) => {
                    std::thread::sleep(wait);
                    wait = (wait * 2).min(Duration::from_millis(500));
                    attempt += 1;
                }
                Err(e) => break Err(e),
            }
        };
        match renamed {
            Ok(()) => {
                // The whole path, not the bare name: a set-aside folder can sit in the project
                // folder or beside a working folder, and the name alone does not say where
                // (save-core-5).
                let name = target.display();
                let sentence = match why {
                    SetAside::NoRecord => {
                        // No record: the swap never began — or it finished and the clean-up had
                        // already removed the record. The `old/` area tells the two apart (read
                        // at the new name: the folder was just renamed).
                        let holds_old = fs::read_dir(target.join(OLD_AREA)).ok().is_some_and(|mut d| d.next().is_some());
                        if holds_old {
                            format!("the folder {name} holds the old files of a save that already finished; it can be deleted")
                        } else {
                            format!("the folder {name} holds files of a save that stopped before anything was replaced; it can be deleted")
                        }
                    }
                    SetAside::DamagedRecord => format!(
                        "the folder {name} holds a save record this version cannot read; the project may hold files of two saves — keep that folder until the project has been checked"
                    ),
                    SetAside::Unresolvable => format!(
                        "the project may hold files of two saves; {name} holds the rest of the interrupted save — keep that folder until the project has been checked"
                    ),
                };
                out.notices.push(sentence);
                return SetAsideResult::Moved;
            }
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(e) => {
                log::warn!("{} could not be set aside: {e}", dir.display());
                let name = dir.display();
                let sentence = match why {
                    SetAside::NoRecord => format!(
                        "the folder {name} holds files of a save that stopped before anything was replaced and could not be moved aside ({e}); it can be deleted when nothing is missing"
                    ),
                    SetAside::DamagedRecord => format!(
                        "the folder {name} holds a save record this version cannot read and could not be moved aside ({e}); the project may hold files of two saves — keep that folder until the project has been checked"
                    ),
                    SetAside::Unresolvable => format!(
                        "the project may hold files of two saves; the folder {name} holds the rest of the interrupted save and could not be moved aside ({e}) — keep that folder until the project has been checked; saving works again once it can be moved"
                    ),
                };
                out.notices.push(sentence.clone());
                return SetAsideResult::Failed(sentence);
            }
        }
    }
    // Every name is taken: say so rather than stay silent.
    let name = dir.display();
    let sentence = format!("the project may hold files of two saves; the folder {name} holds the rest of an interrupted save and no free name was found to move it aside — keep that folder until the project has been checked");
    out.notices.push(sentence.clone());
    SetAsideResult::Failed(sentence)
}

/// What a read-only open finds in the save folders of `root`. It writes nothing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReadOnlySave {
    /// Open as usual.
    Open,
    /// Open as usual, and tell the user this one plain sentence.
    OpenWithNotice(String),
    /// Refuse with this one plain sentence (opening normally settles the save).
    Refuse(String),
}

/// The read-only look at the save folders of `root`: it writes nothing, so a recorded swap is
/// never finished or put back here — it is only certified: where every file still lies as before
/// the save, or every file is verifiably in place, the open reads that whole state and says so;
/// anything else refuses in one plain sentence (opening normally settles the save).
pub fn inspect_save_folders_read_only(root: &Path) -> ReadOnlySave {
    let Some(_guard) = try_root(root) else { return ReadOnlySave::Refuse(busy_sentence()) };
    let seen = match see_folders(root) {
        Ok(s) => s,
        Err(s) => return ReadOnlySave::Refuse(s),
    };
    if let Some(refused) = first_refusal(root, &seen, true) {
        return ReadOnlySave::Refuse(refused);
    }
    let valid: Vec<usize> = seen
        .iter()
        .enumerate()
        .filter(|(_, s)| matches!(s.record, RecordState::Valid(_)))
        .map(|(i, _)| i)
        .collect();
    if valid.is_empty() {
        return ReadOnlySave::Open;
    }
    if valid.len() > 1 {
        return ReadOnlySave::Refuse(
            "several interrupted saves are recorded here; open the project normally (with the lock) to sort them out".to_string(),
        );
    }
    let s = &seen[valid[0]];
    let RecordState::Valid(record) = &s.record else { unreachable!() };
    match certify_read_only(root, &s.dir, record) {
        Ok(Certified::Old) => ReadOnlySave::OpenWithNotice(
            "the last save was interrupted before it replaced any file; this is the state from before that save".to_string(),
        ),
        Ok(Certified::New) => ReadOnlySave::OpenWithNotice(
            "the last save was interrupted after its project file was in place; the project on disk is complete".to_string(),
        ),
        Ok(Certified::Mixed) => ReadOnlySave::Refuse(
            "the last save was interrupted and its files are partly in place; open the project normally (with the lock) to finish it".to_string(),
        ),
        Err(sentence) => ReadOnlySave::Refuse(sentence),
    }
}

/// What the read-only certification of one record found.
enum Certified {
    Old,
    New,
    Mixed,
}

/// Certifies a record against the disk without writing: every file still as before the save
/// (`Old`), every file verifiably in place (`New`), or anything else (`Mixed`).
fn certify_read_only(root: &Path, dir: &Path, record: &CommitRecord) -> Result<Certified, String> {
    let mut all_old = true;
    let mut all_new = true;
    for f in &record.files {
        let d = classify_dest(root, dir, f).map_err(|s| s.settle_sentence(root))?;
        let s = classify_staged(dir, f).map_err(|s| s.settle_sentence(root))?;
        match (d, s) {
            (Dest::Old, FileState::Whole) => all_new = false,
            (Dest::Absent, FileState::Whole) if f.place.is_none() => all_new = false,
            (Dest::Absent, FileState::Whole) => {
                // The place is empty although the file had one: a crash between the two renames
                // (the old file lies aside in the save folder) or a lost file — partly swapped
                // either way, not the untouched old state.
                all_old = false;
                all_new = false;
            }
            (Dest::New, _) => all_old = false,
            _ => return Ok(Certified::Mixed),
        }
    }
    for r in &record.removals {
        match classify_removal_dest(root, r).map_err(|s| s.settle_sentence(root))? {
            RemDest::Recorded | RemDest::Unverifiable => all_new = false,
            RemDest::Absent => all_old = false,
            RemDest::Third => return Ok(Certified::Mixed),
        }
    }
    Ok(if all_new {
        Certified::New
    } else if all_old {
        Certified::Old
    } else {
        Certified::Mixed
    })
}

/// Whether `root` holds a save folder whose record is not confirmed absent (valid, unreadable,
/// damaged or of a newer format). Callers that must not delete or overwrite a folder treat this as
/// a pending save; writes nothing.
pub fn save_record_may_exist(root: &Path) -> bool {
    save_folders(root).iter().any(|dir| match meta_waiting(&dir.join(COMMIT_FILE)) {
        Ok(m) => m.is_some(),
        Err(_) => true,
    })
}

/// For tests: builds the state a crashed save leaves before anything was swapped — a save folder
/// with its owner, its record and the staged files. Returns the folder. The record is built like a
/// real save builds it (place stamps and fingerprints from the current disk state); `removals`
/// names files of the project the save would remove.
#[doc(hidden)]
pub fn interrupted_save_for_test(root: &Path, project_rel: &str, staged: &[(&str, &[u8])], removals: &[&str]) -> PathBuf {
    let owner = Owner::this_process();
    let dir = root.join(format!("{SAVE_FOLDER_PREFIX}{}", owner.token));
    fs::create_dir_all(&dir).expect("the save folder");
    fs::write(dir.join(OWNER_FILE), serde_json::to_vec(&owner).unwrap()).unwrap();
    let mut files: Vec<(String, u64, bool, Option<String>)> = Vec::new();
    for (rel, bytes) in staged {
        let path = dir.join(rel);
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(&path, bytes).unwrap();
        files.push((rel.to_string(), bytes.len() as u64, false, None));
    }
    // The swap order of a real record (see `swap_order`): the project file after every other file
    // but the legacy stub, the stub last.
    let _ = swap_order(&mut files, project_rel);
    let removals: Vec<String> = removals.iter().map(|r| r.to_string()).collect();
    let record = make_record(root, &dir, &owner, project_rel, &files, &removals).expect("the record");
    fs::write(dir.join(COMMIT_FILE), serde_json::to_vec(&record).unwrap()).unwrap();
    dir
}
#[cfg(test)]
mod tests;
