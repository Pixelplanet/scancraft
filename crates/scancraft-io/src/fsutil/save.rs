//! The save of a project folder: the whole new set of files is written into a folder of its own
//! inside the project folder (`.scancraft-save-<id>/`), recorded in `commit.json`, and only then
//! swapped in. **A save that cannot finish goes back at once** — an unfinished swap exists only
//! after a crash or a power loss (the design: `docs/reports/2026-12-26-save-memory.md`).
//!
//! 1. Everything is staged as before (streamed, one pass's files at a time); the record is written
//!    last, before anything is replaced.
//! 2. The swap moves file by file, the project file last: the old file is renamed into the save
//!    folder (`old/`), then the new one into its place. Old files stay until the whole swap is
//!    done; only then the folder goes away (the record first). Removed files are moved into `old/`
//!    too, never deleted outright.
//! 3. Any error during the swap while the program runs (held file, no permission, full drive, a
//!    staged file missing or short): everything done is put back from the old files, and the error
//!    says the project on disk is unchanged. Held files are retried for about two seconds first.
//!    If putting back fails too, the record stays — the state after a crash.
//! 4. An open or a save that finds a record (crash, power loss) looks at each file and either
//!    **finishes** (every staged file there and whole) or **puts back** (every old file there);
//!    finishing is preferred. Both are plain loops over the record. A held file is retried, then
//!    the user reads "… is used by another program; try again" and nothing else changes.
//! 5. When neither is possible (files lost, somebody wrote other files later): **never block**.
//!    The folder is moved aside as `unfinished-save-<date>-<n>/`, what is on disk is opened, and
//!    one sentence says the project may hold files of two saves, which folder holds the rest, and
//!    that it should be kept until the project was checked. Saving works again from then on.
//! 6. One record at a time: a save first settles an existing record by rule 4 or 5 and never
//!    writes a second one beside it. Of two records (two computers), the one whose old project
//!    file matches is handled, the other is moved aside by rule 5.
//! 7. A save says "saved" only when its own swap has finished.
//!
//! Two rules decide every doubtful case: (a) a file is only replaced, moved or deleted when it is
//! certain that it belongs to this save — otherwise nothing is touched; (b) the user can always
//! save again and open the project again — no state blocks for ever.

use std::cell::RefCell;
use std::collections::HashMap;
use std::fs::{self, File, Metadata};
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, MutexGuard, OnceLock, TryLockError};
use std::time::Duration;

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::lock::{project_lock_held, Liveness, Owner};
use crate::IoError;

use super::{
    after_op, civil_utc, held_by_test, is_safe_relative, mtime_ns, op_hook, own_save_path, rel_string, remove_waiting, rename_noreplace, rename_replace,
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
    /// SHA-256 over the first and last 64 KiB of the staged file.
    #[serde(default)]
    pub sha: String,
    /// SHA-256 over the first and last 64 KiB of the old file at the place.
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
    /// Fingerprint of the file at its place when the record was written; empty when it could not
    /// be read then — such a removal is never done (rule a).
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
    /// The new files in the order they are put in place (the project file last).
    pub files: Vec<CommitFile>,
    /// Files already in the folder that this save moves into its folder after its files are in place.
    #[serde(default)]
    pub removals: Vec<CommitRemoval>,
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
    SET.with(|s| s.borrow().as_ref().is_some_and(|set| rel_of(&set.root, path).is_some_and(|rel| set.files.iter().any(|(r, _, _)| *r == rel))))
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

fn fingerprint_waiting(path: &Path) -> io::Result<Option<String>> {
    waiting(path, |p| fingerprint_file(p))
}

fn unreadable_sentence(path: &Path) -> String {
    format!("{} could not be read just now, probably because another program has it open; try again", path.display())
}

fn held_sentence(path: &Path) -> String {
    format!("{} is used by another program; try again", path.display())
}

/// SHA-256 over the first and last 64 KiB of a file: a short fingerprint that tells whether a
/// place still holds what was staged, without reading a whole large file.
pub fn fingerprint_file(path: &Path) -> io::Result<String> {
    let mut f = File::open(path)?;
    let len = f.metadata()?.len();
    let mut sha = Sha256::new();
    let mut buf = [0u8; 65536];
    let first = len.min(65536) as usize;
    f.read_exact(&mut buf[..first])?;
    sha.update(&buf[..first]);
    if len > 65536 {
        f.seek(SeekFrom::Start(len - 65536))?;
        f.read_exact(&mut buf)?;
        sha.update(&buf);
    }
    Ok(sha.finalize().iter().map(|b| format!("{b:02x}")).collect())
}

/// Runs `save` as one save of the project folder `root`: settles the save folders already there
/// (rule 6), writes every new file into a fresh `.scancraft-save-<id>/` folder, records them in
/// `commit.json`, then swaps them in (the project file last). `project_rel` names the project file
/// relative to `root`; it is evaluated after the settle, so a save finished there is seen. A
/// failure before the record deletes this save's own folder; a failure during the swap puts
/// everything back at once (rule 3) and says the project on disk is unchanged; only when putting
/// back fails too does the record stay (the state after a crash).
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
    let settled = settle_locked(root);
    if let Some(refused) = settled.refused {
        return Err(refused);
    }
    let project_rel = project_rel()?;
    if !record_path_ok(&project_rel) {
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
        || record.files.last().map(|f| f.path.as_str()) != Some(record.project.as_str())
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

/// Classifies the place of one recorded file (rule 4: look at each file). The old content is only
/// believed when its fingerprint was recorded: the stamp alone does not tell a same-length rewrite
/// apart (rule a).
fn classify_dest(root: &Path, f: &CommitFile) -> Result<Dest, Stop> {
    let dest = root.join(&f.path);
    match place_now(&dest)? {
        PlaceNow::Absent => Ok(Dest::Absent),
        PlaceNow::Other => Ok(Dest::Third),
        PlaceNow::File(stamp) => {
            if stamp.len == f.len && !f.sha.is_empty() {
                match fingerprint_waiting(&dest) {
                    Ok(Some(fp)) if fp == f.sha => return Ok(Dest::New),
                    Ok(_) => {}
                    Err(_) => return Err(Stop::Unreadable(unreadable_sentence(&dest))),
                }
            }
            if let Some(place) = f.place {
                if places_equal(Some(place), Some(stamp)) && !f.old_sha.is_empty() {
                    match fingerprint_waiting(&dest) {
                        Ok(Some(fp)) if fp == f.old_sha => return Ok(Dest::Old),
                        Ok(_) => {}
                        Err(_) => return Err(Stop::Unreadable(unreadable_sentence(&dest))),
                    }
                }
            }
            Ok(Dest::Third)
        }
    }
}

/// What a staged file is: whole (the recorded length and fingerprint), damaged, or gone.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Staged {
    Whole,
    Damaged,
    Absent,
}

fn classify_staged(dir: &Path, f: &CommitFile) -> Result<Staged, Stop> {
    let staged = dir.join(&f.path);
    match meta_waiting(&staged) {
        Ok(None) => Ok(Staged::Absent),
        Ok(Some(m)) if m.is_file() && m.len() == f.len => match fingerprint_waiting(&staged) {
            Ok(Some(fp)) if fp == f.sha => Ok(Staged::Whole),
            Ok(_) => Ok(Staged::Damaged),
            Err(_) => Err(Stop::Unreadable(unreadable_sentence(&staged))),
        },
        Ok(Some(_)) => Ok(Staged::Damaged),
        Err(_) => Err(Stop::Unreadable(unreadable_sentence(&staged))),
    }
}

/// What an old copy in the save folder's `old/` area is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum OldCopy {
    Whole,
    Damaged,
    Absent,
}

/// Classifies an old copy by its path, expected length and fingerprint. The copy lives inside this
/// save's own folder; the length is enough when no fingerprint was recorded.
fn classify_oldcopy(oldcopy: &Path, len: u64, sha: &str) -> Result<OldCopy, Stop> {
    match meta_waiting(oldcopy) {
        Ok(None) => Ok(OldCopy::Absent),
        Ok(Some(m)) if m.is_file() && m.len() == len => {
            if sha.is_empty() {
                return Ok(OldCopy::Whole);
            }
            match fingerprint_waiting(oldcopy) {
                Ok(Some(fp)) if fp == sha => Ok(OldCopy::Whole),
                Ok(_) => Ok(OldCopy::Damaged),
                Err(_) => Err(Stop::Unreadable(unreadable_sentence(oldcopy))),
            }
        }
        Ok(Some(_)) => Ok(OldCopy::Damaged),
        Err(_) => Err(Stop::Unreadable(unreadable_sentence(oldcopy))),
    }
}

/// The old copy of one recorded file (moved aside during the swap), when the file had one.
fn oldcopy_of(dir: &Path, f: &CommitFile) -> Result<OldCopy, Stop> {
    match f.place {
        Some(place) => classify_oldcopy(&dir.join(OLD_AREA).join(&f.path), place.len, &f.old_sha),
        None => Ok(OldCopy::Absent),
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
            match fingerprint_waiting(&dest) {
                Ok(Some(fp)) if fp == r.sha => Ok(RemDest::Recorded),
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
/// aside (rule 5). Finishing is preferred.
fn decide(root: &Path, dir: &Path, record: &CommitRecord) -> Result<Decision, Stop> {
    let mut finish_ok = true;
    let mut goback_ok = true;
    for f in &record.files {
        let d = classify_dest(root, f)?;
        let s = classify_staged(dir, f)?;
        let o = oldcopy_of(dir, f)?;
        let f_ok = match (d, s) {
            (Dest::New, _) => true,
            (Dest::Old | Dest::Absent, Staged::Whole) => true,
            _ => false,
        };
        let g_ok = match (d, f.place.is_some(), o) {
            (Dest::Third, _, _) => false,
            (Dest::Old, true, _) => true,
            (Dest::Old, false, _) => false,
            (Dest::New, true, _) if same_content(f) => true,
            (Dest::New, true, OldCopy::Whole) => true,
            (Dest::New, true, _) => false,
            (Dest::New, false, _) => true,
            (Dest::Absent, true, OldCopy::Whole) => true,
            (Dest::Absent, true, _) => false,
            (Dest::Absent, false, _) => true,
        };
        finish_ok &= f_ok;
        goback_ok &= g_ok;
    }
    for r in &record.removals {
        match classify_removal_dest(root, r)? {
            RemDest::Third => {
                finish_ok = false;
                goback_ok = false;
            }
            RemDest::Absent => {
                // Put back needs the old copy to restore; finishing does not need the file.
                if !matches!(classify_oldcopy(&dir.join(OLD_AREA).join(&r.path), r.len, &r.sha)?, OldCopy::Whole) {
                    goback_ok = false;
                }
            }
            RemDest::Recorded | RemDest::Unverifiable => {}
        }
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
/// re-checked against the record first: a place that no longer holds what the record says is never
/// overwritten (rule a). On any error the caller puts everything back with [`goback_files`].
fn swap_forward(root: &Path, dir: &Path, record: &CommitRecord) -> Result<(), Stop> {
    for f in &record.files {
        let dest = root.join(&f.path);
        match place_now(&dest)? {
            PlaceNow::Absent if f.place.is_none() => {}
            PlaceNow::Absent => return Err(Stop::OldLost { file: f.path.clone() }),
            PlaceNow::File(stamp) if f.place.is_some_and(|p| places_equal(Some(p), Some(stamp))) => {}
            _ => return Err(Stop::Changed { file: f.path.clone() }),
        }
        if !matches!(classify_staged(dir, f)?, Staged::Whole) {
            return Err(Stop::StagedLost { file: f.path.clone() });
        }
        if let Err(e) = place_file(root, dir, f, f.place.is_some()) {
            if !f.optional {
                return Err(e);
            }
            // The save does without this one: put the old file back where it was, if it was moved
            // aside, then go on without the file.
            if f.place.is_some() && matches!(place_now(&dest)?, PlaceNow::Absent) {
                swap_rename(&dir.join(OLD_AREA).join(&f.path), &dest).map_err(|e2| {
                    Stop::Held { file: f.path.clone(), why: format!("{e}; and the old file could not be put back: {e2}") }
                })?;
            }
            let _ = fs::remove_file(dir.join(&f.path));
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
        match (classify_dest(root, f)?, classify_staged(dir, f)?) {
            (Dest::New, _) => {}
            (Dest::Old, Staged::Whole) => place_file(root, dir, f, true)?,
            // The old file is already aside (a crash between the two renames) or there was none.
            (Dest::Absent, Staged::Whole) => place_file(root, dir, f, false)?,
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
/// Every step can be repeated. The caller removes the record and the folder afterwards.
fn goback_files(root: &Path, dir: &Path, record: &CommitRecord) -> Result<(), Stop> {
    for f in record.files.iter().rev() {
        let dest = root.join(&f.path);
        let d = classify_dest(root, f)?;
        match d {
            // Old and new content identical: the place already holds both, so putting back
            // means leaving it — moving it away and back could only lose it (F1).
            Dest::New if same_content(f) => continue,
            Dest::New => swap_rename(&dest, &dir.join(&f.path)).map_err(|e| held(&f.path, e))?,
            Dest::Old | Dest::Absent => {}
            Dest::Third => return Err(Stop::Changed { file: f.path.clone() }),
        }
        if f.place.is_some() && d != Dest::Old {
            match oldcopy_of(dir, f)? {
                OldCopy::Whole => {
                    if matches!(place_now(&dest)?, PlaceNow::Absent) {
                        if let Some(parent) = dest.parent() {
                            make_dir_all(parent).map_err(|e| held(&f.path, e))?;
                        }
                        swap_rename(&dir.join(OLD_AREA).join(&f.path), &dest).map_err(|e| held(&f.path, e))?;
                    }
                }
                OldCopy::Absent | OldCopy::Damaged => return Err(Stop::OldLost { file: f.path.clone() }),
            }
        }
    }
    for r in record.removals.iter().rev() {
        let dest = root.join(&r.path);
        let oldcopy = dir.join(OLD_AREA).join(&r.path);
        if let OldCopy::Whole = classify_oldcopy(&oldcopy, r.len, &r.sha)? {
            if matches!(place_now(&dest)?, PlaceNow::Absent) {
                if let Some(parent) = dest.parent() {
                    make_dir_all(parent).map_err(|e| held(&r.path, e))?;
                }
                swap_rename(&oldcopy, &dest).map_err(|e| held(&r.path, e))?;
            }
        }
    }
    Ok(())
}

/// Removes the record first, then the owner, then the save folder (rule 2: only when the whole
/// swap is done does the folder go away, the record first — a crash in between leaves a folder
/// without a record, which the next settle sets aside, never finishes). A file already gone is no
/// error, so a retry after a transient failure finishes the clean-up.
fn cleanup_dir(dir: &Path) -> io::Result<()> {
    let remove = |path: &Path| -> io::Result<()> {
        op_hook()?;
        match after_op(remove_waiting(path)) {
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
            other => other,
        }
    };
    remove(&dir.join(COMMIT_FILE))?;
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

/// Removes just the record of a save folder (the first step of its clean-up), retried against a
/// transient failure.
fn remove_record_retry(dir: &Path) -> io::Result<()> {
    let mut last = None;
    for _ in 0..3 {
        // A hooked failure counts as one failed attempt, not as the end of the retry loop.
        match op_hook().and_then(|()| after_op(remove_waiting(&dir.join(COMMIT_FILE)))) {
            Ok(()) => return Ok(()),
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(()),
            Err(e) => last = Some(e),
        }
    }
    Err(last.expect("three attempts"))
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
    match swap_forward(root, dir, &record) {
        Ok(()) => {
            // Rule 7: the save says "saved" only now, when its own swap has finished.
            if let Err(e) = cleanup_with_retry(dir) {
                log::warn!("the save folder {} could not be removed: {e}", dir.display());
                notices.push("the save is complete, but its clean-up could not finish; saving again or opening the project finishes it".to_string());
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

/// Builds the record from what the save wrote: the files in write order with the project file
/// moved last, each with what its place held now and fingerprints of the staged and the old
/// content; the removals (not one that was written after all) with their place states; and the
/// hashes of the one small file — the project file before and after.
fn build_record(root: &Path, dir: &Path, owner: &Owner, project_rel: &str, set: &Set) -> Result<CommitRecord, String> {
    if set.files.iter().any(|(rel, _, _)| !record_path_ok(rel)) || set.removals.iter().any(|rel| !record_path_ok(rel)) {
        return Err("the save named a file that is not this project's own; nothing was replaced".to_string());
    }
    let mut files: Vec<(String, u64, bool)> = set.files.clone();
    let Some(pos) = files.iter().position(|(rel, _, _)| rel == project_rel) else {
        return Err(format!("the save did not write its project file {project_rel}; nothing was replaced"));
    };
    let project = files.remove(pos);
    files.push(project);
    let written: std::collections::HashSet<&str> = files.iter().map(|(rel, _, _)| rel.as_str()).collect();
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
    files: &[(String, u64, bool)],
    removals: &[String],
) -> Result<CommitRecord, String> {
    let mut recorded: Vec<CommitFile> = Vec::with_capacity(files.len());
    for (path, len, optional) in files {
        let staged = dir.join(path);
        let sha = fingerprint_file(&staged).map_err(|e| format!("the staged file {path} could not be read: {e}"))?;
        let place_path = root.join(path);
        let place = place_stamp_now(&place_path)?;
        // A fingerprint of the old content, so a same-length rewrite within the time tolerance is
        // still noticed. One quick attempt: if it cannot be read, the fingerprint stays empty and
        // the place is later never treated as still holding the old file (rule a).
        let old_sha = if place.is_some() { fingerprint_file(&place_path).unwrap_or_default() } else { String::new() };
        recorded.push(CommitFile { path: path.clone(), len: *len, optional: *optional, place, sha, old_sha });
    }
    let mut recorded_removals: Vec<CommitRemoval> = Vec::with_capacity(removals.len());
    for rel in removals {
        let place_path = root.join(rel);
        let place = place_stamp_now(&place_path)?;
        let len = place.map(|p| p.len).unwrap_or(0);
        let sha = if place.is_some() { fingerprint_file(&place_path).unwrap_or_default() } else { String::new() };
        recorded_removals.push(CommitRemoval { path: rel.clone(), place, len, sha });
    }
    let project_path = root.join(project_rel);
    let project_old_sha256 = match sha256_waiting(&project_path) {
        Ok(h) => h,
        Err(_) => return Err(unreadable_sentence(&project_path)),
    };
    let project_new_sha256 = match sha256_waiting(&dir.join(project_rel)) {
        Ok(Some(h)) => h,
        Ok(None) => return Err(format!("the staged project file {project_rel} is gone; nothing was replaced")),
        Err(_) => return Err(unreadable_sentence(&dir.join(project_rel))),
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
        Some(_guard) => settle_locked(root),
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

/// Settles the save folders of `root` with the per-root lock already held.
fn settle_locked(root: &Path) -> Settled {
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
    for (i, s) in seen.iter().enumerate() {
        match &s.record {
            RecordState::Valid(r) => {
                if Some(i) == handled {
                    settle_one(root, &s.dir, r, &mut out);
                    if out.refused.is_some() {
                        return out;
                    }
                } else {
                    set_aside(root, &s.dir, &mut out, &SetAside::Unresolvable);
                }
            }
            RecordState::Absent | RecordState::Damaged => {
                // No (valid) record: the swap never began, or cannot be read. A folder of a program
                // that may still be running is left as it is; any other is set aside.
                if s.owner.as_ref().is_some_and(|o| owner_running(root, o, false)) {
                    continue;
                }
                let why = if matches!(s.record, RecordState::Absent) { SetAside::NoRecord } else { SetAside::DamagedRecord };
                set_aside(root, &s.dir, &mut out, &why);
            }
            RecordState::Unreadable(_) | RecordState::NewerFormat => unreachable!("refused above"),
        }
    }
    out
}

/// Settles one recorded swap (rule 4): decide from the record, then finish or put back; a file
/// held past the retries refuses with one plain sentence and nothing else changes; what cannot be
/// decided either way is set aside (rule 5, never block).
fn settle_one(root: &Path, dir: &Path, record: &CommitRecord, out: &mut Settled) {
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
                set_aside(root, dir, out, &SetAside::Unresolvable);
                return;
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
    set_aside(root, dir, out, &SetAside::Unresolvable);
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

/// Renames a save folder once to `unfinished-save-<date>-<n>/` and says so in one plain sentence
/// (rule 5). It never blocks anything, is never read as part of the project, is not taken into a
/// bundle and is not mentioned again on later opens. The folder is always kept.
fn set_aside(root: &Path, dir: &Path, out: &mut Settled, why: &SetAside) {
    let (y, mo, d, ..) = civil_utc(unix_now());
    let date = format!("{y:04}-{mo:02}-{d:02}");
    for n in 1..1000u32 {
        let target = root.join(format!("{SET_ASIDE_PREFIX}{date}-{n}"));
        match rename_noreplace(dir, &target) {
            Ok(()) => {
                let name = target.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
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
        let d = classify_dest(root, f).map_err(|s| s.settle_sentence(root))?;
        let s = classify_staged(dir, f).map_err(|s| s.settle_sentence(root))?;
        match (d, s) {
            (Dest::Old, Staged::Whole) => all_new = false,
            (Dest::Absent, Staged::Whole) if f.place.is_none() => all_new = false,
            (Dest::Absent, Staged::Whole) => {
                // The old file may already be aside (a crash between the two renames): that is
                // partly swapped, not untouched.
                if !matches!(oldcopy_of(dir, f).map_err(|s| s.settle_sentence(root))?, OldCopy::Whole) {
                    all_old = false;
                }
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
#[cfg(test)]
pub fn interrupted_save_for_test(root: &Path, project_rel: &str, staged: &[(&str, &[u8])], removals: &[&str]) -> PathBuf {
    let owner = Owner::this_process();
    let dir = root.join(format!("{SAVE_FOLDER_PREFIX}{}", owner.token));
    fs::create_dir_all(&dir).expect("the save folder");
    fs::write(dir.join(OWNER_FILE), serde_json::to_vec(&owner).unwrap()).unwrap();
    let mut files: Vec<(String, u64, bool)> = Vec::new();
    for (rel, bytes) in staged {
        let path = dir.join(rel);
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(&path, bytes).unwrap();
        files.push((rel.to_string(), bytes.len() as u64, false));
    }
    // The project file last, as a real record has it.
    if let Some(pos) = files.iter().position(|(rel, _, _)| rel == project_rel) {
        let project = files.remove(pos);
        files.push(project);
    }
    let removals: Vec<String> = removals.iter().map(|r| r.to_string()).collect();
    let record = make_record(root, &dir, &owner, project_rel, &files, &removals).expect("the record");
    fs::write(dir.join(COMMIT_FILE), serde_json::to_vec(&record).unwrap()).unwrap();
    dir
}
#[cfg(test)]
mod tests {
    //! The rules of the save, each pinned by a test that fails when its rule is switched off
    //! (`docs/reports/2026-12-26-save-memory.md` lists the rules and the review findings).

    use super::*;
    use crate::fsutil::{arm_op_hook, arm_second_op_hook, atomic_write, block_replacing, op_count, remove_after};
    use std::collections::BTreeMap;
    use std::process::Command;
    use std::sync::atomic::{AtomicU64, Ordering};

    const PROJECT: &str = "Part.scancraft";

    static TEMP_N: AtomicU64 = AtomicU64::new(0);

    fn temp(name: &str) -> PathBuf {
        let n = TEMP_N.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("scancraft-save-{}-{}-{}", name, std::process::id(), n));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn old_files() -> Vec<(&'static str, &'static [u8])> {
        vec![
            (PROJECT, b"old project file"),
            ("pass-1/keyframes.bin", b"old keyframes"),
            ("pass-1/views.bin", b"old views"),
        ]
    }

    fn new_files() -> Vec<(&'static str, &'static [u8])> {
        vec![
            (PROJECT, b"new project file v2"),
            ("pass-1/keyframes.bin", b"new keyframes!!"),
            ("pass-1/views.bin", b"new views!!"),
        ]
    }

    fn write_files(root: &Path, files: &[(&str, &[u8])]) {
        for (rel, bytes) in files {
            let path = root.join(rel);
            fs::create_dir_all(path.parent().unwrap()).unwrap();
            fs::write(path, bytes).unwrap();
        }
    }

    fn expected(files: &[(&str, &[u8])]) -> BTreeMap<String, Vec<u8>> {
        files.iter().map(|(rel, bytes)| (rel.to_string(), bytes.to_vec())).collect()
    }

    /// Every file under `root` but the save folders, as relative path -> content.
    fn snapshot(root: &Path) -> BTreeMap<String, Vec<u8>> {
        fn walk(root: &Path, dir: &Path, out: &mut BTreeMap<String, Vec<u8>>) {
            for entry in fs::read_dir(dir).unwrap().flatten() {
                let path = entry.path();
                let name = entry.file_name().to_string_lossy().into_owned();
                if path.is_dir() {
                    if name.starts_with(SAVE_FOLDER_PREFIX) || name.starts_with(SET_ASIDE_PREFIX) {
                        continue;
                    }
                    walk(root, &path, out);
                } else if path.is_file() {
                    out.insert(rel_string(path.strip_prefix(root).unwrap()), fs::read(&path).unwrap());
                }
            }
        }
        let mut out = BTreeMap::new();
        walk(root, root, &mut out);
        out
    }

    /// The names of save or set-aside folders in `root`.
    fn save_folder_entries(root: &Path) -> Vec<String> {
        let mut names: Vec<String> = fs::read_dir(root)
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|n| n.starts_with(SAVE_FOLDER_PREFIX) || n.starts_with(SET_ASIDE_PREFIX))
            .collect();
        names.sort();
        names
    }

    /// One save of `new_files()` over the current state of `root`.
    fn save_new(root: &Path) -> Result<((), Vec<String>), String> {
        save_set(root, || Ok(PROJECT.to_string()), || {
            for (rel, bytes) in new_files() {
                atomic_write(&root.join(rel), bytes).map_err(|e| e.to_string())?;
            }
            Ok(())
        })
    }

    /// How many operation boundaries one clean save has (the matrices sweep all of them).
    fn clean_save_ops() -> u64 {
        let root = temp("count");
        write_files(&root, &old_files());
        arm_op_hook(None, false);
        save_new(&root).unwrap();
        let total = op_count();
        arm_op_hook(None, false);
        let _ = fs::remove_dir_all(&root);
        assert!(total > 20, "a save has many operations, got {total}");
        total
    }

    /// Builds a crashed-save state over the current disk state and returns the save folder.
    fn crashed_save(root: &Path) -> PathBuf {
        interrupted_save_for_test(root, PROJECT, &new_files(), &[])
    }

    /// Rule 3: an error at every operation while the program runs leaves the disk byte for byte
    /// the old one (or, when the error hit the clean-up after a finished swap, the new one), leaves
    /// nothing over, and the next save works.
    #[test]
    fn an_error_at_every_operation_leaves_the_disk_byte_for_byte_the_old_one_and_the_next_save_works() {
        let total = clean_save_ops();
        let mut errors = 0;
        let mut cleanups = 0;
        for at in 0..total {
            let root = temp(&format!("err-{at}"));
            write_files(&root, &old_files());
            let before = snapshot(&root);
            arm_op_hook(Some(at), false);
            let result = save_new(&root);
            arm_op_hook(None, false);
            match result {
                Err(e) => {
                    errors += 1;
                    assert_eq!(snapshot(&root), before, "operation {at}: the disk is not byte for byte the old one ({e})");
                    assert!(
                        save_folder_entries(&root).is_empty(),
                        "operation {at}: left over: {:?} ({e})",
                        save_folder_entries(&root)
                    );
                }
                Ok(((), notices)) => {
                    // The error hit the clean-up after the swap had finished: the save is complete.
                    cleanups += 1;
                    assert_eq!(snapshot(&root), expected(&new_files()), "operation {at}: the disk is not the new one ({notices:?})");
                    assert!(
                        save_folder_entries(&root).is_empty(),
                        "operation {at}: left over: {:?} ({notices:?})",
                        save_folder_entries(&root)
                    );
                }
            }
            // The next save works.
            save_new(&root).unwrap_or_else(|e| panic!("operation {at}: the next save failed: {e}"));
            assert_eq!(snapshot(&root), expected(&new_files()), "operation {at}: the next save did not produce the new state");
            let _ = fs::remove_dir_all(&root);
        }
        assert!(errors > 0, "no operation failed the save");
        assert!(cleanups > 0, "no operation hit the clean-up after a finished swap");
    }

    /// Child entry of the kill matrix: with `SCANCRAFT_SAVE_KILL_DIR` and `SCANCRAFT_SAVE_KILL_AT`
    /// set, runs one save on that folder with the stop hook armed at that operation (the process
    /// exits 86 there, as a killed save). Exits 42 when the save completed (the operation index was
    /// beyond the last one) and 43 when it failed. Does nothing in a normal test run.
    #[test]
    fn kill_child_entry() {
        let Ok(dir) = std::env::var("SCANCRAFT_SAVE_KILL_DIR") else { return };
        let at: u64 = std::env::var("SCANCRAFT_SAVE_KILL_AT").expect("SCANCRAFT_SAVE_KILL_AT").parse().expect("a number");
        let root = PathBuf::from(dir);
        arm_op_hook(Some(at), true);
        match save_new(&root) {
            Ok(_) => std::process::exit(42),
            Err(e) => {
                eprintln!("the save failed instead of being killed at operation {at}: {e}");
                std::process::exit(43);
            }
        }
    }

    /// A save stopped at every operation by a killed process, then opened: wholly old or wholly
    /// new, never mixed. The project file is never new while another file is still old (it is
    /// swapped last), and a record, where one exists, names it last.
    #[test]
    fn a_save_killed_at_every_operation_then_opened_is_wholly_old_or_wholly_new_never_mixed() {
        let total = clean_save_ops();
        let exe = std::env::current_exe().unwrap();
        for at in 0..total {
            let root = temp(&format!("kill-{at}"));
            write_files(&root, &old_files());
            let status = Command::new(&exe)
                .args(["--exact", "fsutil::save::tests::kill_child_entry", "--nocapture", "--test-threads=1"])
                .env("SCANCRAFT_SAVE_KILL_DIR", &root)
                .env("SCANCRAFT_SAVE_KILL_AT", at.to_string())
                .status()
                .expect("the child runs");
            match status.code() {
                Some(86) => {}
                Some(42) => panic!("operation {at}: the child was not killed (fewer operations than the {total} counted)"),
                Some(43) => panic!("operation {at}: the child's save failed instead of being killed"),
                other => panic!("operation {at}: unexpected exit status {other:?}"),
            }
            // Before the open: the project file is never new while the project is mixed.
            let project_new = fs::read(root.join(PROJECT)).map(|b| b == b"new project file v2").unwrap_or(false);
            if project_new {
                assert_eq!(snapshot(&root), expected(&new_files()), "operation {at}: the project file is new but the project is mixed");
            }
            for name in save_folder_entries(&root) {
                if let Ok(bytes) = fs::read(root.join(&name).join(COMMIT_FILE)) {
                    let record: CommitRecord = serde_json::from_slice(&bytes).expect("the record parses");
                    assert_eq!(
                        record.files.last().map(|f| f.path.as_str()),
                        Some(PROJECT),
                        "operation {at}: the project file is not last in the record"
                    );
                }
            }
            // Open: the settle sorts the state out, never refuses, never leaves a mix.
            let settled = settle_save_folders(&root);
            assert!(settled.refused.is_none(), "operation {at}: the open refused: {:?}", settled.refused);
            let after = snapshot(&root);
            assert!(
                after == expected(&old_files()) || after == expected(&new_files()),
                "operation {at}: a mixed project after the open"
            );
            // Saving works again from then on.
            save_new(&root).unwrap_or_else(|e| panic!("operation {at}: the next save failed: {e}"));
            assert_eq!(snapshot(&root), expected(&new_files()), "operation {at}");
            let _ = fs::remove_dir_all(&root);
        }
    }

    /// The same error matrix with a second error while going back: the record is kept (the state
    /// after a crash), and the open sorts it out — wholly old or wholly new, never mixed, never
    /// refused; saving works again from then on.
    #[test]
    fn a_second_error_while_going_back_then_open_is_wholly_old_or_wholly_new() {
        let total = clean_save_ops();
        let mut put_back_failed = 0;
        for at in 0..total {
            for after in 1..=10u64 {
                let root = temp(&format!("err2-{at}-{after}"));
                write_files(&root, &old_files());
                let before = snapshot(&root);
                arm_op_hook(Some(at), false);
                arm_second_op_hook(Some(after));
                let result = save_new(&root);
                arm_op_hook(None, false);
                arm_second_op_hook(None);
                match result {
                    Ok(_) => {
                        assert_eq!(snapshot(&root), expected(&new_files()), "op {at}+{after}: not the new state");
                        assert!(save_folder_entries(&root).is_empty(), "op {at}+{after}: left over: {:?}", save_folder_entries(&root));
                    }
                    Err(e) if e.contains("putting the old files back also failed") => {
                        put_back_failed += 1;
                        // The record was kept: the open must sort the state out.
                        let settled = settle_save_folders(&root);
                        assert!(settled.refused.is_none(), "op {at}+{after}: the open refused: {:?}", settled.refused);
                        let snap = snapshot(&root);
                        assert!(
                            snap == before || snap == expected(&new_files()),
                            "op {at}+{after}: a mixed project after the open ({e})"
                        );
                    }
                    Err(e) => {
                        assert_eq!(snapshot(&root), before, "op {at}+{after}: the disk is not byte for byte the old one ({e})");
                        assert!(
                            save_folder_entries(&root).is_empty(),
                            "op {at}+{after}: left over: {:?} ({e})",
                            save_folder_entries(&root)
                        );
                    }
                }
                // Saving works again from then on.
                save_new(&root).unwrap_or_else(|e| panic!("op {at}+{after}: the next save failed: {e}"));
                assert_eq!(snapshot(&root), expected(&new_files()), "op {at}+{after}");
                let _ = fs::remove_dir_all(&root);
            }
        }
        assert!(put_back_failed > 0, "no run hit a second error while going back");
    }

    /// Rule 4, finish: a crashed save whose staged files are all whole is finished by the open.
    #[test]
    fn a_crashed_save_is_finished_when_every_staged_file_is_whole() {
        let root = temp("finish");
        write_files(&root, &old_files());
        crashed_save(&root);
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&new_files()), "finished: the new state is in place");
        assert!(
            settled.notices.iter().any(|n| n.contains("interrupted and has been finished")),
            "{:?}",
            settled.notices
        );
        assert!(save_folder_entries(&root).is_empty(), "the folder is gone: {:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 4, put back: a staged file lost or short makes finishing impossible; with every old
    /// file in place the open puts the save back.
    #[test]
    fn a_crashed_save_is_put_back_when_a_staged_file_is_lost_or_short() {
        for how in ["lost", "short"] {
            let root = temp(&format!("goback-{how}"));
            write_files(&root, &old_files());
            let dir = crashed_save(&root);
            let staged = dir.join("pass-1/views.bin");
            if how == "lost" {
                fs::remove_file(&staged).unwrap();
            } else {
                fs::write(&staged, b"new").unwrap(); // truncated
            }
            let settled = settle_save_folders(&root);
            assert!(settled.refused.is_none(), "{how}: {:?}", settled.refused);
            assert_eq!(snapshot(&root), expected(&old_files()), "{how}: put back to the old state");
            assert!(settled.notices.iter().any(|n| n.contains("put back")), "{how}: {:?}", settled.notices);
            assert!(save_folder_entries(&root).is_empty(), "{how}: {:?}", save_folder_entries(&root));
            // Saving works again.
            save_new(&root).unwrap_or_else(|e| panic!("{how}: the next save failed: {e}"));
            assert_eq!(snapshot(&root), expected(&new_files()), "{how}");
            let _ = fs::remove_dir_all(&root);
        }
    }

    /// A crash between the two renames of one file (the old file in the save folder's `old/`
    /// area, the new one not yet in place): finished when every staged file is whole, put back
    /// when one is lost.
    #[test]
    fn a_crash_between_the_two_renames_is_finished_or_put_back() {
        for decision in ["finish", "goback"] {
            let root = temp(&format!("half-{decision}"));
            write_files(&root, &old_files());
            let dir = crashed_save(&root);
            let rel = "pass-1/keyframes.bin";
            fs::create_dir_all(dir.join("old/pass-1")).unwrap();
            fs::rename(root.join(rel), dir.join("old").join(rel)).unwrap();
            if decision == "goback" {
                fs::remove_file(dir.join("pass-1/views.bin")).unwrap();
            }
            let settled = settle_save_folders(&root);
            assert!(settled.refused.is_none(), "{decision}: {:?}", settled.refused);
            let want = if decision == "finish" { expected(&new_files()) } else { expected(&old_files()) };
            assert_eq!(snapshot(&root), want, "{decision}");
            assert!(save_folder_entries(&root).is_empty(), "{decision}: {:?}", save_folder_entries(&root));
            let _ = fs::remove_dir_all(&root);
        }
    }

    /// Rule 4, held file (F3): the settle refuses with "… is used by another program; try again"
    /// and changes nothing else; released, the next try starts again from the record.
    #[test]
    fn a_held_file_during_the_settle_refuses_with_try_again_and_changes_nothing() {
        let root = temp("held");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        // Half swap of the first file, so the settle has to move files.
        let rel = "pass-1/keyframes.bin";
        fs::create_dir_all(dir.join("old/pass-1")).unwrap();
        fs::rename(root.join(rel), dir.join("old").join(rel)).unwrap();
        fs::rename(dir.join(rel), root.join(rel)).unwrap();
        let held = root.join("pass-1/views.bin");
        block_replacing(Some(&held));
        let settled = settle_save_folders(&root);
        block_replacing(None);
        let refused = settled.refused.expect("a held file refuses the settle");
        assert!(refused.contains("is used by another program; try again"), "{refused}");
        assert!(refused.contains("views.bin"), "{refused}");
        // Nothing else changed: the half-swapped state is exactly as it was.
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes!!");
        assert_eq!(fs::read(root.join("pass-1/views.bin")).unwrap(), b"old views");
        assert_eq!(fs::read(root.join(PROJECT)).unwrap(), b"old project file");
        // Released: the next try starts again from the record and finishes.
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// The read-only look (F3, read-only arm): a whole old or new state opens with a notice, a
    /// mix refuses with one plain sentence; it never writes.
    #[test]
    fn a_read_only_open_certifies_a_whole_state_and_refuses_a_mix() {
        let root = temp("readonly");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        match inspect_save_folders_read_only(&root) {
            ReadOnlySave::OpenWithNotice(n) => assert!(n.contains("before it replaced any file"), "{n}"),
            other => panic!("expected a whole old state, got {other:?}"),
        }
        // Half swap one file: mixed.
        let rel = "pass-1/keyframes.bin";
        fs::create_dir_all(dir.join("old/pass-1")).unwrap();
        fs::rename(root.join(rel), dir.join("old").join(rel)).unwrap();
        fs::rename(dir.join(rel), root.join(rel)).unwrap();
        match inspect_save_folders_read_only(&root) {
            ReadOnlySave::Refuse(n) => assert!(n.contains("partly in place"), "{n}"),
            other => panic!("expected a refusal for the mix, got {other:?}"),
        }
        // Finish the swap by hand: wholly new.
        for rel in ["pass-1/views.bin", PROJECT] {
            let old = dir.join("old").join(rel);
            fs::create_dir_all(old.parent().unwrap()).unwrap();
            fs::rename(root.join(rel), &old).unwrap();
            fs::rename(dir.join(rel), root.join(rel)).unwrap();
        }
        match inspect_save_folders_read_only(&root) {
            ReadOnlySave::OpenWithNotice(n) => assert!(n.contains("complete"), "{n}"),
            other => panic!("expected a whole new state, got {other:?}"),
        }
        // It wrote nothing: the record and the save folder are still there.
        assert!(dir.join(COMMIT_FILE).is_file(), "the read-only look wrote nothing");
        let _ = fs::remove_dir_all(&root);
    }

    /// F11: a remote owner counts as running for the read-only look and for an open without the
    /// lock, and as ended once this process holds the project lock (the old "the lock file names
    /// the owner" rule could never match and is gone).
    #[test]
    fn a_remote_owner_is_running_read_only_and_ended_under_the_project_lock() {
        let root = temp("remote");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record_path = dir.join(COMMIT_FILE);
        let mut record: CommitRecord = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
        record.owner.host = "OTHER-PC".to_string();
        record.owner.pid = 60999;
        fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();

        match inspect_save_folders_read_only(&root) {
            ReadOnlySave::Refuse(n) => assert!(n.contains("may still be saving"), "{n}"),
            other => panic!("read-only must refuse a remote owner, got {other:?}"),
        }
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_some(), "without the lock a remote owner may still be running");
        assert_eq!(snapshot(&root), expected(&old_files()), "nothing was touched");

        let lock = crate::lock::LockFile::lock_project(&root).expect("the project lock");
        let settled = settle_save_folders(&root);
        assert!(
            settled.refused.is_none(),
            "under the lock the remote save counts as ended: {:?}",
            settled.refused
        );
        drop(lock);
        assert_eq!(snapshot(&root), expected(&new_files()), "finished under the lock");
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 5 (F2): when neither finishing nor putting back is possible, the folder is set aside
    /// with the one sentence, the open never refuses, and saving works again.
    #[test]
    fn f2_a_lost_staged_file_is_put_back_or_set_aside_and_never_blocks_saving() {
        // (a) Staged file lost, old files intact: put back.
        let root = temp("f2a");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        fs::remove_file(dir.join("pass-1/views.bin")).unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never refuses: {:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&old_files()), "put back to the old state");
        assert!(settled.notices.iter().any(|n| n.contains("put back")), "{:?}", settled.notices);
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);

        // (b) Staged file lost and the old file lost too: set aside, never block.
        let root = temp("f2b");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        fs::remove_file(dir.join("pass-1/views.bin")).unwrap();
        fs::remove_file(root.join("pass-1/views.bin")).unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never blocks: {:?}", settled.refused);
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "the folder is kept: {entries:?}");
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{entries:?}");
        assert!(
            settled
                .notices
                .iter()
                .any(|n| n.contains("two saves") && n.contains(&entries[0]) && n.contains("keep")),
            "{:?}",
            settled.notices
        );
        // The project opens (what is there) and saving works again.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 5 (F5): a file somebody wrote later is a third state — the folder is set aside with
    /// the "two saves" sentence, not opened as if it were fine.
    #[test]
    fn f5_a_file_changed_meanwhile_sets_the_folder_aside_with_the_two_saves_sentence() {
        let root = temp("f5");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        // Half swap of the first file.
        let rel = "pass-1/keyframes.bin";
        fs::create_dir_all(dir.join("old/pass-1")).unwrap();
        fs::rename(root.join(rel), dir.join("old").join(rel)).unwrap();
        fs::rename(dir.join(rel), root.join(rel)).unwrap();
        // Somebody wrote an unplaced file later: same length, within the time tolerance, other
        // content — the fingerprint must catch what the stamp cannot.
        fs::write(root.join("pass-1/views.bin"), b"FOR views").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never blocks: {:?}", settled.refused);
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "{entries:?}");
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{entries:?}");
        assert!(
            settled.notices.iter().any(|n| n.contains("two saves") && n.contains(&entries[0])),
            "{:?}",
            settled.notices
        );
        // The settle touched nothing: the half-swapped state is as it was.
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes!!");
        assert_eq!(fs::read(root.join("pass-1/views.bin")).unwrap(), b"FOR views");
        // Saving works again.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// F8: a project file missing after an interrupted swap is finished (the complete staged save
    /// repairs the project), never set aside and called deletable.
    #[test]
    fn f8_a_missing_project_file_is_finished_not_set_aside() {
        let root = temp("f8");
        write_files(&root, &old_files());
        crashed_save(&root);
        // The project file is gone from its place (a stick pulled during the last rename).
        fs::remove_file(root.join(PROJECT)).unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&new_files()), "the staged save was finished");
        assert!(
            settled.notices.iter().any(|n| n.contains("finished now")),
            "{:?}",
            settled.notices
        );
        assert!(
            !settled.notices.iter().any(|n| n.contains("can be deleted")),
            "not called deletable: {:?}",
            settled.notices
        );
        assert!(save_folder_entries(&root).is_empty(), "{:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 5, no record: a save folder without a record never began its swap — or finished and
    /// lost its record in the clean-up. Both are set aside with a sentence that says which, and
    /// never block.
    #[test]
    fn a_folder_without_a_record_is_set_aside_with_the_sentence_that_fits() {
        // No record, no old/ area: the swap never began.
        let root = temp("norecord");
        write_files(&root, &old_files());
        let dir = root.join(format!("{SAVE_FOLDER_PREFIX}1-2-3"));
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        fs::write(dir.join(OWNER_FILE), serde_json::to_vec(&Owner::this_process()).unwrap()).unwrap();
        fs::write(dir.join("pass-1/keyframes.bin"), b"staged but never recorded").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&old_files()), "the disk is untouched");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "{entries:?}");
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{entries:?}");
        assert!(
            settled.notices.iter().any(|n| n.contains("stopped before anything was replaced")),
            "{:?}",
            settled.notices
        );
        let _ = fs::remove_dir_all(&root);

        // No record but an old/ area: the swap finished and the clean-up lost the record.
        let root = temp("norecord-old");
        write_files(&root, &new_files());
        let dir = root.join(format!("{SAVE_FOLDER_PREFIX}1-2-4"));
        fs::create_dir_all(dir.join("old/pass-1")).unwrap();
        fs::write(dir.join(OWNER_FILE), serde_json::to_vec(&Owner::this_process()).unwrap()).unwrap();
        fs::write(dir.join("old/pass-1/keyframes.bin"), b"old keyframes").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&new_files()), "the disk is untouched");
        assert!(
            settled.notices.iter().any(|n| n.contains("already finished")),
            "{:?}",
            settled.notices
        );
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 6: a save settles an existing record first and never writes a second one beside it.
    #[test]
    fn a_save_settles_an_existing_record_first_and_never_writes_a_second_one() {
        let root = temp("rule6");
        write_files(&root, &old_files());
        crashed_save(&root);
        let ((), notices) = save_new(&root).expect("the save works");
        assert!(
            notices.iter().any(|n| n.contains("interrupted and has been finished")),
            "the earlier save was settled first: {notices:?}"
        );
        assert_eq!(snapshot(&root), expected(&new_files()));
        assert!(save_folder_entries(&root).is_empty(), "no folder left: {:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 6 (F4): when the existing record cannot be settled, the save refuses before writing
    /// its own — two records never coexist from one process.
    #[test]
    fn a_save_refuses_before_writing_a_second_record_when_the_first_cannot_be_settled() {
        let root = temp("rule6-refuse");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record_path = dir.join(COMMIT_FILE);
        // The record cannot be read just now (another program holds it open).
        block_reads(Some((&record_path, 100)));
        let result = save_new(&root);
        block_reads(None);
        assert!(result.is_err(), "the save refuses while the first record cannot be settled");
        assert_eq!(save_folder_entries(&root).len(), 1, "no second save folder: {:?}", save_folder_entries(&root));
        assert_eq!(snapshot(&root), expected(&old_files()), "nothing was touched");
        // Released: the next save settles the first and works.
        let ((), notices) = save_new(&root).expect("the next save works");
        assert!(notices.iter().any(|n| n.contains("finished")), "{notices:?}");
        assert_eq!(snapshot(&root), expected(&new_files()));
        assert!(save_folder_entries(&root).is_empty(), "{:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 6 (F4), two computers: of two records the one whose old project file matches is
    /// handled, the other is set aside by rule 5.
    #[test]
    fn of_two_records_the_one_whose_old_project_file_matches_is_handled_the_other_is_set_aside() {
        let root = temp("rule6-two");
        write_files(&root, &old_files());
        // Record A: built against the current old project file — it matches.
        crashed_save(&root);
        // Record B: built against a different old project file — it does not match.
        let scratch = temp("rule6-two-scratch");
        write_files(&scratch, &[(PROJECT, b"another old project"), ("pass-1/keyframes.bin", b"other old keys")]);
        let other_new: Vec<(&str, &[u8])> = vec![(PROJECT, b"other new project"), ("pass-1/keyframes.bin", b"other new keys")];
        let dir_b_scratch = interrupted_save_for_test(&scratch, PROJECT, &other_new, &[]);
        let dir_b = root.join(dir_b_scratch.file_name().unwrap());
        fs::rename(&dir_b_scratch, &dir_b).unwrap();
        let _ = fs::remove_dir_all(&scratch);

        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never blocks: {:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&new_files()), "record A was finished");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "record B was set aside: {entries:?}");
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{entries:?}");
        assert!(settled.notices.iter().any(|n| n.contains("two saves")), "{:?}", settled.notices);
        // Saving works again.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 6, two computers with the same old state: both records match, so both are set aside —
    /// never blocked, never mixed.
    #[test]
    fn two_matching_records_are_both_set_aside_and_never_block() {
        let root = temp("rule6-both");
        write_files(&root, &old_files());
        crashed_save(&root);
        // A second record built against the same old state (another computer saved it too).
        let scratch = temp("rule6-both-scratch");
        write_files(&scratch, &old_files());
        let dir_b_scratch = crashed_save(&scratch);
        let dir_b = root.join(dir_b_scratch.file_name().unwrap());
        fs::rename(&dir_b_scratch, &dir_b).unwrap();
        let _ = fs::remove_dir_all(&scratch);

        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never blocks: {:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&old_files()), "the disk is untouched");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 2, "both set aside: {entries:?}");
        assert!(entries.iter().all(|n| n.starts_with(SET_ASIDE_PREFIX)), "{entries:?}");
        // Saving works again.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 7 (F1): a save says "saved" only when its own swap has finished; a failed save reports
    /// the failure and the unchanged disk, and the next save works.
    #[test]
    fn f1_a_failed_save_never_claims_success_and_the_next_save_works() {
        let root = temp("f1");
        write_files(&root, &old_files());
        save_new(&root).expect("the first save works");
        let before = snapshot(&root);
        // The second save fails on a held file.
        let held = root.join("pass-1/views.bin");
        block_replacing(Some(&held));
        let result = save_new(&root);
        block_replacing(None);
        let err = result.expect_err("the held file fails this save");
        assert!(err.contains("could not be put in place"), "{err}");
        assert!(err.contains("the project on disk is unchanged"), "{err}");
        assert!(!err.contains("saved in full"), "no success claim: {err}");
        assert_eq!(snapshot(&root), before, "byte for byte unchanged");
        assert!(save_folder_entries(&root).is_empty(), "nothing left over: {:?}", save_folder_entries(&root));
        // The next save works and only now says success.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 2/3: a removal is moved into the save folder (never deleted outright) and restored
    /// when the save goes back.
    #[test]
    fn a_removal_is_moved_aside_and_restored_when_the_save_goes_back() {
        // A save that removes a file: after the swap the file is gone.
        let root = temp("removal");
        let mut old = old_files();
        old.push(("pass-1/old.json", b"old extra"));
        write_files(&root, &old);
        let result = save_set(&root, || Ok(PROJECT.to_string()), || {
            for (rel, bytes) in new_files() {
                atomic_write(&root.join(rel), bytes).map_err(|e| e.to_string())?;
            }
            remove_after(&root.join("pass-1/old.json"));
            Ok(())
        });
        assert!(result.is_ok(), "{:?}", result.err());
        assert!(!root.join("pass-1/old.json").exists(), "removed after the swap");
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);

        // A crashed save whose swap had moved the removal aside, with a staged file lost so the
        // open puts it back: the removed file is restored.
        let root = temp("removal-goback");
        write_files(&root, &old);
        let dir = interrupted_save_for_test(&root, PROJECT, &new_files(), &["pass-1/old.json"]);
        fs::create_dir_all(dir.join("old/pass-1")).unwrap();
        fs::rename(root.join("pass-1/old.json"), dir.join("old/pass-1/old.json")).unwrap();
        fs::remove_file(dir.join("pass-1/views.bin")).unwrap(); // finishing impossible
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&old), "put back, the removed file restored");
        assert!(settled.notices.iter().any(|n| n.contains("put back")), "{:?}", settled.notices);
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule a: a removal whose place changed meanwhile, or whose content was never fingerprinted,
    /// is never done.
    #[test]
    fn a_removal_that_is_not_certain_is_never_done() {
        // The place changed meanwhile: a third state — the folder is set aside, the file stays.
        let root = temp("removal-changed");
        let mut old = old_files();
        old.push(("pass-1/old.json", b"old extra"));
        write_files(&root, &old);
        interrupted_save_for_test(&root, PROJECT, &new_files(), &["pass-1/old.json"]);
        fs::write(root.join("pass-1/old.json"), b"someone else's content").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(root.join("pass-1/old.json")).unwrap(), b"someone else's content", "never removed");
        let _ = fs::remove_dir_all(&root);

        // The content could not be read when the record was written (empty fingerprint): the
        // removal is skipped even when the stamp matches.
        let root = temp("removal-unverifiable");
        write_files(&root, &old);
        let dir = interrupted_save_for_test(&root, PROJECT, &new_files(), &["pass-1/old.json"]);
        let record_path = dir.join(COMMIT_FILE);
        let mut record: CommitRecord = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
        record.removals[0].sha.clear();
        fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(root.join("pass-1/old.json")).unwrap(), b"old extra", "an unverifiable removal is never done");
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule a, files: a same-length rewrite inside the time tolerance is caught by the
    /// fingerprint, not trusted on the stamp alone.
    #[test]
    fn a_same_length_rewrite_within_the_tolerance_is_caught_by_the_fingerprint() {
        let root = temp("fingerprint");
        write_files(&root, &old_files());
        crashed_save(&root);
        // Same length as "old keyframes" (12 bytes), written within the 2 s tolerance.
        fs::write(root.join("pass-1/keyframes.bin"), b"for keyframes").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never blocks: {:?}", settled.refused);
        // A third state: neither finished nor put back — set aside, the file untouched.
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"for keyframes");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "{entries:?}");
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{entries:?}");
        let _ = fs::remove_dir_all(&root);
    }

    /// The place-stamp tolerances (FAT rounds times, time zones shift them by whole hours).
    #[test]
    fn place_stamps_compare_with_the_fat_and_timezone_tolerances() {
        let a = PlaceStamp { len: 10, mtime_ns: 1_000_000_000_000 };
        let at = |len: u64, delta_ns: u64| Some(PlaceStamp { len, mtime_ns: 1_000_000_000_000 + delta_ns });
        assert!(places_equal(Some(a), at(10, 0)));
        assert!(places_equal(Some(a), at(10, 2_000_000_000)), "2 s tolerance");
        assert!(!places_equal(Some(a), at(10, 2_000_000_001)), "over the tolerance");
        assert!(places_equal(Some(a), at(10, 3 * 3_600_000_000_000)), "whole hours");
        assert!(!places_equal(Some(a), at(10, 3 * 3_600_000_000_000 + 1)), "hours plus a second");
        assert!(!places_equal(Some(a), at(10, 25 * 3_600_000_000_000)), "over 24 hours");
        assert!(!places_equal(Some(a), at(11, 0)), "another length");
        assert!(places_equal(None, None));
        assert!(!places_equal(Some(a), None));
        assert!(!places_equal(None, Some(a)));
    }

    /// F10: the mechanisms that carried a removal into a newer save are gone — the record has no
    /// `supersedes` and no carried removals, and a newer save rewrites every file it keeps.
    #[test]
    fn f10_no_carried_removals_and_a_newer_save_rewrites_what_it_keeps() {
        let root = temp("f10");
        let mut old = old_files();
        old.push(("pass-1/old.json", b"old extra"));
        write_files(&root, &old);
        // A crashed save that would remove pass-1/old.json.
        let dir = interrupted_save_for_test(&root, PROJECT, &new_files(), &["pass-1/old.json"]);
        let json: serde_json::Value = serde_json::from_slice(&fs::read(dir.join(COMMIT_FILE)).unwrap()).unwrap();
        let obj = json.as_object().unwrap();
        assert!(!obj.contains_key("supersedes"), "no supersedes in the record: {json}");
        assert_eq!(obj.get("format").and_then(|f| f.as_u64()), Some(2), "record format 2: {json}");
        // The newer save settles the first (finishing it removes old.json) and then writes every
        // file it keeps — among them old.json, which it still holds.
        let mut newer = new_files();
        newer.push(("pass-1/old.json", b"old extra"));
        let result = save_set(&root, || Ok(PROJECT.to_string()), || {
            for &(rel, bytes) in &newer {
                atomic_write(&root.join(rel), bytes).map_err(|e| e.to_string())?;
            }
            Ok(())
        });
        assert!(result.is_ok(), "{:?}", result.err());
        assert_eq!(fs::read(root.join("pass-1/old.json")).unwrap(), b"old extra", "the newer save's file is in place");
        assert_eq!(snapshot(&root), expected(&newer));
        let _ = fs::remove_dir_all(&root);
    }

    /// F14: a record that names a path outside the project's own areas is never acted on.
    #[test]
    fn a_record_naming_a_path_outside_the_project_is_never_acted_on() {
        for bad in ["../outside.bin", "/etc/passwd", "pass-1/../../evil.bin"] {
            let root = temp(&format!("paths-{}", bad.replace(['/', '.'], "_")));
            write_files(&root, &old_files());
            let dir = crashed_save(&root);
            let record_path = dir.join(COMMIT_FILE);
            let mut record: CommitRecord = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
            record.files[0].path = bad.to_string();
            fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
            let settled = settle_save_folders(&root);
            assert!(settled.refused.is_none(), "{bad}: never blocks: {:?}", settled.refused);
            assert_eq!(snapshot(&root), expected(&old_files()), "{bad}: the disk is untouched");
            let entries = save_folder_entries(&root);
            assert_eq!(entries.len(), 1, "{bad}: {entries:?}");
            assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{bad}: {entries:?}");
            let _ = fs::remove_dir_all(&root);
        }
    }

    /// F14: a file the save wrote and also registered for removal is not removed (the record
    /// keeps only real removals), and the project file is last in the record.
    #[test]
    fn a_written_file_is_not_removed_and_the_project_file_is_last() {
        let root = temp("written-not-removed");
        write_files(&root, &old_files());
        let result = save_set(&root, || Ok(PROJECT.to_string()), || {
            for (rel, bytes) in new_files() {
                atomic_write(&root.join(rel), bytes).map_err(|e| e.to_string())?;
            }
            // Registered for removal after being written: a caller's mistake the record must absorb.
            remove_after(&root.join("pass-1/views.bin"));
            Ok(())
        });
        assert!(result.is_ok(), "{:?}", result.err());
        assert_eq!(fs::read(root.join("pass-1/views.bin")).unwrap(), b"new views!!", "the written file stays");
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// F14: a failed record write leaves no folder and replaces nothing.
    #[test]
    fn a_failed_record_write_leaves_no_folder_and_replaces_nothing() {
        let total = clean_save_ops();
        let mut hit = 0;
        for at in 0..total {
            let root = temp(&format!("record-{at}"));
            write_files(&root, &old_files());
            let before = snapshot(&root);
            arm_op_hook(Some(at), false);
            let result = save_new(&root);
            arm_op_hook(None, false);
            if let Err(e) = result {
                if e.contains("the save's record could not be written") {
                    hit += 1;
                    assert_eq!(snapshot(&root), before, "operation {at}: nothing was replaced");
                    assert!(save_folder_entries(&root).is_empty(), "operation {at}: no folder left");
                }
            }
            let _ = fs::remove_dir_all(&root);
        }
        assert!(hit > 0, "no operation hit the record write");
    }
}
