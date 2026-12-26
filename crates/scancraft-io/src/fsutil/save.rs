//! The save of a project folder: the whole new set of files is written into a folder of its own
//! inside the project folder (`.scancraft-save-<id>/`), recorded in `commit.json`, and only then
//! swapped in with replacing renames, the project file last. An interrupted swap is only ever
//! *finished*, never undone: [`settle_save_folders`] runs on the open (with the lock) and before
//! every save, finishes a recorded swap whose project file on disk is still the recorded old or
//! new one, and sets every other save folder aside as `unfinished-save-<date>-<n>/`, which never
//! blocks anything, is never read as part of the project and is not taken into a bundle. A save
//! that fails before its record is written deletes its own folder at once (the data are still in
//! memory, the project on disk is untouched); one that fails during the swap keeps record and
//! folder, and the next save or open finishes it. Only the small project file is hashed in full,
//! so a save never reads all its data twice. `docs/reports/2026-12-26-save-memory.md` describes
//! the design and what an interruption leaves at each point.
//!
//! Two rules decide every doubtful case: (a) a file is only replaced or deleted by the clean-up
//! when it is certain that this belongs to the interrupted save — otherwise nothing is deleted;
//! (b) the user can always save again and open the project again — no state blocks for ever.
//! Concretely: a record that cannot be read just now is not "no record" (four different answers,
//! [`RecordState`]); a record names the folders it supersedes, so an older record never acts
//! after a newer save succeeded; the record keeps what every place held when it was written, and
//! a place that changed meanwhile is never overwritten or removed; a staged file that has
//! vanished is only believed when its place still holds what was staged (length and a short
//! fingerprint); and a save record of another host counts as ended once this process holds the
//! project's lock ([`crate::lock::project_lock_held`]).

use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::fs::{self, File, Metadata};
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, MutexGuard, OnceLock, TryLockError};
use std::time::Duration;

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::lock::{project_lock_held, read_holder, Holder, Liveness, LockFile, Owner, ProcessProbe};
use crate::IoError;

use super::{
    after_op, civil_utc, is_safe_relative, mtime_ns, op_hook, own_save_path, put_in_place, rel_string, remove_waiting, rename_noreplace, rename_replace,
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

/// The time a save folder's name records (the middle token group, ns since 1970): the order saves
/// happened in, which the name's sort order is not.
fn save_token_time(name: &str) -> Option<u64> {
    let token = save_token(name)?;
    u64::from_str_radix(token.split('-').nth(1)?, 16).ok()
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

/// The stamp of the file at `path` as a place state.
fn place_stamp_of(meta: &Metadata) -> PlaceStamp {
    PlaceStamp { len: meta.len(), mtime_ns: mtime_ns(meta) }
}

/// One file of a save's record: its path relative to the project folder, its byte length (checked
/// before it is put in place), whether the save can do without it, what its place held when the
/// record was written, and a short fingerprint of the staged content.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommitFile {
    pub path: String,
    pub len: u64,
    #[serde(default)]
    pub optional: bool,
    /// What the file's place held when the record was written (nothing, or length and change
    /// time): a place that no longer holds that is never overwritten.
    #[serde(default)]
    pub place: Option<PlaceStamp>,
    /// SHA-256 over the first and last 64 KiB of the staged file: what its place must hold when
    /// the staged copy is already gone.
    #[serde(default)]
    pub sha: String,
}

/// A file the save removes once its own files are in place, with what its place held when the
/// record was written: it is only removed when it is still the one that was there.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommitRemoval {
    pub path: String,
    #[serde(default)]
    pub place: Option<PlaceStamp>,
    /// Fingerprint of the file at its place when the record was written; empty when it could not
    /// be read then — such a removal is not done on the stamp alone (rule a: nothing is deleted
    /// unless it is certain).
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
    /// Files already in the folder that this save removes after its files are in place.
    #[serde(default)]
    pub removals: Vec<CommitRemoval>,
    /// Save folders this save replaces: once this record exists, they are cleared (their record
    /// first, then the folder) and never act again. The removals still open in them are carried
    /// into this record.
    #[serde(default)]
    pub supersedes: Vec<String>,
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
    /// Test hook: the next `n` reads (and metadata lookups) of this path fail as if another
    /// program held the file open, then they work.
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

/// For tests: hold the per-root lock as another thread's running save would.
#[doc(hidden)]
pub fn hold_root_for_test(root: &Path) -> Option<RootGuard> {
    try_root(root)
}

/// The sentence when a save of this project is still running on this computer.
fn busy_sentence() -> String {
    "a save of this project is still running on this computer; wait for it to end, then save again".to_string()
}

/// For tests: the next `n` reads and metadata lookups of `path` fail as if another program held
/// the file open (a virus scanner, a sync client), then they work. `None`: every read works.
#[doc(hidden)]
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

/// The one plain sentence when a file cannot be read just now (after the retries).
fn unreadable_sentence(path: &Path) -> String {
    format!("{} could not be read just now, probably because another program has it open; try again", path.display())
}

/// Reads a small file, retrying when another program briefly holds it open (the pattern of
/// `remove_waiting`: about two seconds, then the error). `Ok(None)` when it is not there. The test
/// hook counts one operation for the whole read, so the stop and fail matrices see one operation.
fn read_waiting(path: &Path) -> io::Result<Option<Vec<u8>>> {
    op_hook()?;
    let mut wait = Duration::from_millis(20);
    for attempt in 0.. {
        if read_blocked(path) {
            if attempt < 8 {
                std::thread::sleep(wait);
                wait = (wait * 2).min(Duration::from_millis(500));
                continue;
            }
            return Err(io::Error::new(io::ErrorKind::Other, "held by another program (test)"));
        }
        match fs::read(path) {
            Ok(bytes) => return Ok(Some(bytes)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(_) if attempt < 8 => {
                std::thread::sleep(wait);
                wait = (wait * 2).min(Duration::from_millis(500));
            }
            Err(e) => return Err(e),
        }
    }
    unreachable!()
}

/// The metadata of a file, with the same retry as [`read_waiting`]. `Ok(None)` when it is not
/// there. Not a hooked operation (a metadata lookup changes nothing; the content reads around it
/// are hooked).
fn meta_waiting(path: &Path) -> io::Result<Option<Metadata>> {
    let mut wait = Duration::from_millis(20);
    for attempt in 0.. {
        if read_blocked(path) {
            if attempt < 8 {
                std::thread::sleep(wait);
                wait = (wait * 2).min(Duration::from_millis(500));
                continue;
            }
            return Err(io::Error::new(io::ErrorKind::Other, "held by another program (test)"));
        }
        match fs::symlink_metadata(path) {
            Ok(m) => return Ok(Some(m)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(_) if attempt < 8 => {
                std::thread::sleep(wait);
                wait = (wait * 2).min(Duration::from_millis(500));
            }
            Err(e) => return Err(e),
        }
    }
    unreachable!()
}

/// The SHA-256 of a small file, with the same retry as [`read_waiting`]. `Ok(None)` when it is
/// not there.
fn sha256_waiting(path: &Path) -> io::Result<Option<String>> {
    op_hook()?;
    let mut wait = Duration::from_millis(20);
    for attempt in 0.. {
        if read_blocked(path) {
            if attempt < 8 {
                std::thread::sleep(wait);
                wait = (wait * 2).min(Duration::from_millis(500));
                continue;
            }
            return Err(io::Error::new(io::ErrorKind::Other, "held by another program (test)"));
        }
        match sha256_file(path) {
            Ok(h) => return Ok(Some(h)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(_) if attempt < 8 => {
                std::thread::sleep(wait);
                wait = (wait * 2).min(Duration::from_millis(500));
            }
            Err(e) => return Err(e),
        }
    }
    unreachable!()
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

/// [`fingerprint_file`] with the same retry as [`read_waiting`]. `Ok(None)` when it is not there.
fn fingerprint_waiting(path: &Path) -> io::Result<Option<String>> {
    op_hook()?;
    let mut wait = Duration::from_millis(20);
    for attempt in 0.. {
        if read_blocked(path) {
            if attempt < 8 {
                std::thread::sleep(wait);
                wait = (wait * 2).min(Duration::from_millis(500));
                continue;
            }
            return Err(io::Error::new(io::ErrorKind::Other, "held by another program (test)"));
        }
        match fingerprint_file(path) {
            Ok(h) => return Ok(Some(h)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(_) if attempt < 8 => {
                std::thread::sleep(wait);
                wait = (wait * 2).min(Duration::from_millis(500));
            }
            Err(e) => return Err(e),
        }
    }
    unreachable!()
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
    let settled = settle_locked(root, None, SettleMode::Save);
    if let Some(refused) = settled.refused {
        return Err(refused);
    }
    let project_rel = project_rel()?;
    if !is_safe_relative(&project_rel) || !own_save_path(&project_rel) {
        return Err(format!("{project_rel} is not a project file inside the project folder"));
    }
    let (dir, owner) = create_save_folder(root)?;
    let (out, mut notices) = run_save(root, &dir, &owner, &project_rel, save, &settled)?;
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

/// What reading a save folder's record gave: four different answers, not one.
enum RecordState {
    /// No `commit.json`: the swap never began.
    Absent,
    /// There, but it cannot be read just now (after the retries): refuse, touch nothing.
    Unreadable(String),
    /// There, but it is no valid record: the swap may have begun.
    Damaged,
    /// A record of a newer format: a newer ScanCraft has to open it.
    NewerFormat,
    /// A valid record.
    Valid(CommitRecord),
}

/// Reads and validates the record of a save folder. "Not there", "cannot be read", "damaged" and
/// "of a newer format" are four different answers: only `Absent` means the swap never began.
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
    let own = |rel: &str| is_safe_relative(rel) && own_save_path(rel);
    if record.format != COMMIT_FORMAT
        || !own(&record.project)
        || record.files.iter().any(|f| !own(&f.path))
        || record.removals.iter().any(|r| !own(&r.path))
        || record.files.last().map(|f| f.path.as_str()) != Some(record.project.as_str())
        || record.supersedes.iter().any(|s| save_token(s).is_none())
    {
        return RecordState::Damaged;
    }
    RecordState::Valid(record)
}

/// The owner of a save folder without a valid record: the `owner.json` written first. `Err` with
/// the plain sentence when the file is there but cannot be read just now.
fn read_owner(dir: &Path) -> Result<Option<Owner>, String> {
    let path = dir.join(OWNER_FILE);
    match read_waiting(&path) {
        Ok(None) => Ok(None),
        Ok(Some(b)) => Ok(serde_json::from_slice(&b).ok()),
        Err(_) => Err(unreadable_sentence(&path)),
    }
}

/// The save folders of `root` (token-named ones only), oldest first (the time in the name, then
/// the name): the order the saves happened in, which a plain name sort is not.
fn save_folders(root: &Path) -> Vec<PathBuf> {
    let mut folders: Vec<PathBuf> = fs::read_dir(root)
        .ok()
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_dir() && p.file_name().and_then(|n| n.to_str()).is_some_and(|n| save_token(n).is_some()))
        .collect();
    folders.sort_by(|a, b| {
        let key = |p: &PathBuf| (p.file_name().and_then(|n| n.to_str()).and_then(save_token_time).unwrap_or(0), p.file_name().map(|n| n.to_os_string()).unwrap_or_default());
        key(a).cmp(&key(b))
    });
    folders
}

/// How a save record of another host is judged: by the locks this process holds (a settle or a
/// save, which runs under the project's lock), or by the lock file (the read-only look, which
/// holds no lock).
#[derive(Clone, Copy, PartialEq, Eq)]
enum RemoteRule {
    Registry,
    LockFile,
}

/// Whether the owner of a save folder may still be running. A process of this one is never running
/// here (the per-root lock is held). Another host counts as ended when this process holds the
/// project's lock (a save always runs under it, so its holder knows the other host's save is over),
/// or — read-only, which holds no lock — only while the project's lock file still names that very
/// owner. A process on this computer that cannot be checked stays "may be running".
fn owner_running(root: &Path, owner: &Owner, probe: Option<&dyn Fn(u32) -> ProcessProbe>, remote_rule: RemoteRule) -> bool {
    if owner.is_this_process() {
        return false;
    }
    let liveness = probe.map_or_else(|| owner.liveness(), |p| owner.liveness_with(p));
    match liveness {
        Liveness::Dead => false,
        Liveness::Unknown => match remote_rule {
            RemoteRule::Registry => !project_lock_held(root),
            RemoteRule::LockFile => lock_file_names(root, owner),
        },
        _ => true,
    }
}

/// Whether the project's lock file still names this very owner (the read-only look: a remote save
/// is only "may be running" while its lock is still there). An unreadable lock file counts as
/// naming them (nothing is touched then).
fn lock_file_names(root: &Path, owner: &Owner) -> bool {
    match read_holder(&LockFile::path_for(root)) {
        Holder::Owner(h) => h.token == owner.token && h.pid == owner.pid && h.host == owner.host,
        Holder::Gone => false,
        Holder::Unreadable { .. } => true,
    }
}

/// What a save folder is, seen with the per-root lock held (so no thread of this process is saving
/// this root): the record and what the project file on disk says about it.
enum Folder {
    /// No record and no owner that may be running: the swap never began, the project on disk is
    /// whole; the folder is set aside.
    NoRecord,
    /// No usable record, but the owner may still be running: leave the folder as it is.
    Leave,
    /// A valid record whose owner may still be running: nothing is touched at all.
    Running(String),
    /// A valid record, but the project file on disk is a third version: old news.
    Third,
    /// The project file on disk is the recorded new one: the swap reached its last file.
    New(CommitRecord),
    /// The project file on disk is the recorded old one (or none, as recorded): finish the swap.
    Old(CommitRecord),
    /// A file of the folder cannot be read just now: refuse, touch nothing.
    Unreadable(String),
    /// A record of a newer format: refuse; a newer ScanCraft has to open it.
    NewerFormat,
    /// A damaged record: the swap may have begun; set the folder aside and keep it.
    Damaged,
}

/// The hash of the project file on disk: `Ok(None)` when there is no file (or it is not a file,
/// as before), `Err` with the plain sentence when it cannot be read just now.
fn project_file_hash(path: &Path) -> Result<Option<String>, String> {
    match meta_waiting(path) {
        Ok(None) => Ok(None),
        Ok(Some(m)) if !m.is_file() => Ok(None),
        Ok(Some(_)) => sha256_waiting(path).map_err(|_| unreadable_sentence(path)),
        Err(_) => Err(unreadable_sentence(path)),
    }
}

/// Classifies one save folder. Only the small project file is hashed in full.
fn classify(root: &Path, dir: &Path, probe: Option<&dyn Fn(u32) -> ProcessProbe>, remote_rule: RemoteRule) -> Folder {
    let record = read_commit(dir);
    let owner = match &record {
        RecordState::Valid(r) => Some(r.owner.clone()),
        _ => match read_owner(dir) {
            Ok(o) => o,
            Err(s) => return Folder::Unreadable(s),
        },
    };
    let running = owner.as_ref().is_some_and(|o| owner_running(root, o, probe, remote_rule));
    match record {
        RecordState::Absent => {
            if running {
                Folder::Leave
            } else {
                Folder::NoRecord
            }
        }
        RecordState::Unreadable(s) => Folder::Unreadable(s),
        RecordState::Damaged => {
            if running {
                Folder::Leave
            } else {
                Folder::Damaged
            }
        }
        RecordState::NewerFormat => {
            if running {
                Folder::Leave
            } else {
                Folder::NewerFormat
            }
        }
        RecordState::Valid(record) => {
            if running {
                let who = owner.map(|o| o.describe()).unwrap_or_default();
                return Folder::Running(format!("{who} may still be saving this project"));
            }
            let project_path = root.join(&record.project);
            let current = match project_file_hash(&project_path) {
                Ok(h) => h,
                Err(s) => return Folder::Unreadable(s),
            };
            if current.as_deref() == Some(record.project_new_sha256.as_str()) {
                return Folder::New(record);
            }
            let is_old = match &record.project_old_sha256 {
                None => current.is_none(),
                Some(h) => current.as_deref() == Some(h.as_str()),
            };
            if !is_old {
                return Folder::Third;
            }
            Folder::Old(record)
        }
    }
}

/// Runs the save with the set active, then records and swaps it in.
fn run_save<T>(
    root: &Path,
    dir: &Path,
    owner: &Owner,
    project_rel: &str,
    save: impl FnOnce() -> Result<T, String>,
    settled: &Settled,
) -> Result<(T, Vec<String>), String> {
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
    let record = match build_record(root, dir, owner, project_rel, &set, settled) {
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
        Ok(_) => Ok((out, notices)),
        Err(stop) => Err(stop.sentence()),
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
/// moved last, each with what its place held now and a fingerprint of its staged content; the
/// removals (not one that was written after all) with their place states; the still-open removals
/// of the records this save supersedes (carried, not ones this save writes itself); the folders it
/// supersedes; and the hashes of the one small file — the project file before and after.
fn build_record(root: &Path, dir: &Path, owner: &Owner, project_rel: &str, set: &Set, settled: &Settled) -> Result<CommitRecord, String> {
    let own = |rel: &str| is_safe_relative(rel) && own_save_path(rel);
    if set.files.iter().any(|(rel, _, _)| !own(rel)) || set.removals.iter().any(|rel| !own(rel)) {
        return Err("the save named a file that is not this project's own; nothing was replaced".to_string());
    }
    let mut files: Vec<CommitFile> = Vec::with_capacity(set.files.len());
    for (path, len, optional) in &set.files {
        let staged = dir.join(path);
        let sha = fingerprint_file(&staged).map_err(|e| format!("the staged file {path} could not be read: {e}"))?;
        let place = place_stamp_now(&root.join(path))?;
        files.push(CommitFile { path: path.clone(), len: *len, optional: *optional, place, sha });
    }
    let Some(pos) = files.iter().position(|f| f.path == project_rel) else {
        return Err(format!("the save did not write its project file {project_rel}; nothing was replaced"));
    };
    let project = files.remove(pos);
    files.push(project);
    let written: HashSet<&str> = files.iter().map(|f| f.path.as_str()).collect();
    let mut removals: Vec<CommitRemoval> = Vec::new();
    for rel in &set.removals {
        if written.contains(rel.as_str()) {
            continue;
        }
        let place_path = root.join(rel);
        let place = place_stamp_now(&place_path)?;
        // A fingerprint of what is there now, so a same-length rewrite within the time tolerance
        // is still noticed. One quick attempt: if it cannot be read, the fingerprint stays empty
        // and the removal is later not done on the stamp alone (rule a).
        let sha = fingerprint_file(&place_path).unwrap_or_default();
        removals.push(CommitRemoval { path: rel.clone(), place, sha });
    }
    // The removals still open in the records this save supersedes are carried into this record
    // (not ones this save writes itself), so an older record never acts again.
    for carried in &settled.carry {
        if !written.contains(carried.path.as_str()) && !removals.iter().any(|r| r.path == carried.path) {
            removals.push(carried.clone());
        }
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
        files,
        removals,
        supersedes: settled.supersedes.clone(),
    })
}

/// What stopped a swap. Record and folder stay; the next open or save retries or sets the folder
/// aside, as the stop says.
pub(crate) enum SwapStop {
    /// A file operation failed (a held file, a full drive, ...): retry later.
    Held { file: String, why: String },
    /// A file cannot be read just now: refuse, touch nothing, try again.
    Unreadable(String),
    /// A place no longer holds what the record says it held: someone saved again meanwhile.
    PlaceChanged { file: String },
    /// A staged file is gone, but its place does not hold what was staged (or an earlier file
    /// still waits): it vanished, it was not put in place.
    StagedLost { file: String, placed_any: bool },
    /// A staged file is there but not of the recorded length: it is damaged.
    StagedDamaged { file: String, placed_any: bool },
}

impl SwapStop {
    /// The one plain sentence to tell the user.
    fn sentence(&self) -> String {
        match self {
            SwapStop::Held { file, why } => format!(
                "the scan is saved in full, but {file} could not be put in place ({why}); saving again or opening the project finishes the save"
            ),
            SwapStop::Unreadable(s) => s.clone(),
            SwapStop::PlaceChanged { file } => format!(
                "the project was saved again by another program after this save started ({file} changed); saving again or opening the project sorts it out"
            ),
            SwapStop::StagedLost { file, .. } => format!(
                "the interrupted save lost the staged file {file}; saving again writes everything anew"
            ),
            SwapStop::StagedDamaged { file, .. } => format!(
                "the interrupted save is damaged at the staged file {file}; saving again writes everything anew"
            ),
        }
    }
}

/// `remove_file`, with `NotFound` already settled, retried briefly on a held file (Windows).
fn remove_file_if_exists(path: &Path) -> io::Result<()> {
    match remove_waiting(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        r => r,
    }
}

/// The place state of the file at `path` right now for a check during a swap: `None` when there is
/// no file there. `Err` when it cannot be read just now.
fn place_now(path: &Path) -> Result<Option<PlaceStamp>, SwapStop> {
    match meta_waiting(path) {
        Ok(None) => Ok(None),
        Ok(Some(m)) if !m.is_file() => Ok(None),
        Ok(Some(m)) => Ok(Some(place_stamp_of(&m))),
        Err(_) => Err(SwapStop::Unreadable(unreadable_sentence(path))),
    }
}

/// How a swap ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SwapEnd {
    /// Every file is in place, the removals are done, the record and the folder are gone.
    Clean,
    /// The project file is in place, but the clean-up is not finished (a removal or the folder
    /// itself could not be removed): the record and folder stay and the next settle retries. A save
    /// treats such a folder as superseded, so the old record never acts again.
    PendingCleanup,
}

/// Puts the record's files in place one by one, then does the removals, then clears the folders
/// the record supersedes, then deletes the record and the folder. Every step can be repeated.
///
/// A staged file that is no longer there is believed put in place only when no earlier
/// non-optional file still waits (files go in place in order) *and* its place still holds what was
/// staged (length and fingerprint); otherwise the swap stops before the project file. A place that
/// no longer holds what the record says it held is never overwritten, and a removal only happens
/// when the file is still the one that was there.
fn swap_in(root: &Path, dir: &Path, record: &CommitRecord, notices: &mut Vec<String>) -> Result<SwapEnd, SwapStop> {
    // Which files still wait (staged present) when this run starts. A missing staged file is only
    // believed when no earlier non-optional one still waits: files are put in place in order, so
    // an earlier waiting file means this one was never reached.
    let mut waiting: Vec<Option<Metadata>> = Vec::with_capacity(record.files.len());
    for f in &record.files {
        match meta_waiting(&dir.join(&f.path)) {
            Ok(m) => waiting.push(m),
            Err(_) => return Err(SwapStop::Unreadable(unreadable_sentence(&dir.join(&f.path)))),
        }
    }
    let mut placed_any = false;
    for (i, f) in record.files.iter().enumerate() {
        let staged = dir.join(&f.path);
        let dest = root.join(&f.path);
        match &waiting[i] {
            None => {
                // The staged copy is gone: already put in place — or vanished.
                if f.optional {
                    continue;
                }
                let earlier_waiting = record.files[..i].iter().zip(waiting[..i].iter()).any(|(g, w)| !g.optional && w.is_some());
                if earlier_waiting {
                    return Err(SwapStop::StagedLost { file: f.path.clone(), placed_any });
                }
                let now = place_now(&dest)?;
                let holds_staged = match &now {
                    Some(stamp) if stamp.len == f.len => match fingerprint_waiting(&dest) {
                        Ok(Some(fp)) => fp == f.sha,
                        Ok(None) => false,
                        Err(_) => return Err(SwapStop::Unreadable(unreadable_sentence(&dest))),
                    },
                    _ => false,
                };
                if holds_staged {
                    // The place holds what was staged: put in place earlier, believed.
                    placed_any = true;
                } else if !places_equal(f.place, now) {
                    // The place no longer holds what it held when the record was written, and it
                    // does not hold what was staged either: someone wrote it meanwhile.
                    return Err(SwapStop::PlaceChanged { file: f.path.clone() });
                } else {
                    // The place still holds exactly what it held at record time: the staged file
                    // vanished without being put in place.
                    return Err(SwapStop::StagedLost { file: f.path.clone(), placed_any });
                }
            }
            Some(m) => {
                if !m.is_file() || m.len() != f.len {
                    return Err(SwapStop::StagedDamaged { file: f.path.clone(), placed_any });
                }
                // A place that no longer holds what the record says it held is not overwritten.
                if !places_equal(f.place, place_now(&dest)?) {
                    return Err(SwapStop::PlaceChanged { file: f.path.clone() });
                }
                if let Some(parent) = dest.parent() {
                    if let Err(e) = op_hook().and_then(|()| after_op(fs::create_dir_all(parent))) {
                        return Err(SwapStop::Held { file: f.path.clone(), why: e.to_string() });
                    }
                }
                if let Err(e) = put_in_place(&staged, &dest) {
                    if f.optional {
                        log::warn!("{} not put in place: {e}; the save does without it", f.path);
                        let _ = fs::remove_file(&staged);
                        continue;
                    }
                    return Err(SwapStop::Held { file: f.path.clone(), why: e.to_string() });
                }
                placed_any = true;
            }
        }
    }
    // The removals are part of the recorded swap: a removal that fails keeps the record and the
    // folder, so the next settle retries it — deleting the record here would lose the removal and
    // leave a file of the old save beside the new one for good. A file that is no longer the one
    // that was there is not removed.
    for r in &record.removals {
        let dest = root.join(&r.path);
        if !places_equal(r.place, place_now(&dest)?) {
            log::warn!("{} is not removed: it changed since the record was written (or is already gone)", dest.display());
            continue;
        }
        if r.sha.is_empty() && r.place.is_some() {
            // The content was never verified (it could not be read when the record was written):
            // the stamp alone does not say the file is still the one that was there, so it is not
            // removed — rule (a): otherwise nothing is deleted.
            log::warn!("{} is not removed: its content could not be verified when the record was written", dest.display());
            continue;
        }
        if !r.sha.is_empty() {
            match fingerprint_file(&dest) {
                Ok(fp) if fp == r.sha => {}
                Ok(_) => {
                    log::warn!("{} is not removed: its content changed since the record was written", dest.display());
                    continue;
                }
                Err(e) => {
                    log::warn!("{} is not removed: it cannot be read just now ({e})", dest.display());
                    continue;
                }
            }
        }
        if let Err(e) = op_hook().and_then(|()| after_op(remove_file_if_exists(&dest))) {
            log::warn!("{} could not be removed: {e}", dest.display());
            notices.push(format!(
                "the scan is saved in full, but {} could not be removed ({e}); saving again or opening the project finishes the clean-up",
                r.path
            ));
            return Ok(SwapEnd::PendingCleanup);
        }
    }
    // Once this save has succeeded, the folders it supersedes never act again: their record first,
    // then the folder. If that fails, this record stays so the next settle retries the clearing.
    if let Err(e) = clear_superseded(root, &record.supersedes) {
        notices.push(format!("the save is complete, but an older save folder could not be cleared ({e}); saving again or opening the project finishes the clean-up"));
        return Ok(SwapEnd::PendingCleanup);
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
        return Ok(SwapEnd::PendingCleanup);
    }
    Ok(SwapEnd::Clean)
}

/// Clears the save folders a record supersedes: the record first, then the folder, so a crash in
/// between leaves a recordless folder that the next settle sets aside (kept), never finished. Only
/// token-named folders are ever touched. `Err` on the first folder that could not be cleared (the
/// caller keeps its own record so the next settle retries).
fn clear_superseded(root: &Path, names: &[String]) -> Result<(), String> {
    let mut first: Option<String> = None;
    for name in names {
        let dir = root.join(name);
        if !dir.is_dir() || dir.file_name().and_then(|n| n.to_str()).is_none_or(|n| save_token(n).is_none()) {
            continue;
        }
        let cleared = (|| -> io::Result<()> {
            op_hook()?;
            after_op(remove_file_if_exists(&dir.join(COMMIT_FILE)))?;
            op_hook()?;
            after_op(fs::remove_dir_all(&dir))
        })();
        if let Err(e) = cleared {
            log::warn!("{} could not be cleared: {e}; it is kept", dir.display());
            if first.is_none() {
                first = Some(format!("{}: {e}", dir.display()));
            }
        }
    }
    match first {
        Some(e) => Err(e),
        None => Ok(()),
    }
}

/// What settling the save folders of a project folder did.
#[derive(Debug)]
pub struct Settled {
    /// One plain sentence per folder that was finished or set aside.
    pub notices: Vec<String>,
    /// Why the open or save must not proceed (a folder of a program that may still be running, a
    /// file that cannot be read just now, a swap that could not be finished). Nothing was deleted.
    pub refused: Option<String>,
    /// Removals still open in records that could not be finished: the next save carries them into
    /// its own record (not ones it writes itself).
    pub carry: Vec<CommitRemoval>,
    /// Folders whose records could not be finished: the next save names them in `supersedes`, so
    /// they never act again once its record exists.
    pub supersedes: Vec<String>,
}

/// For whom the settle runs: an open (with the lock) refuses what it cannot finish; a save must
/// always be able to run (rule b), so it carries the open removals and supersedes the folders it
/// cannot finish, and sets aside what it cannot use.
#[derive(Clone, Copy, PartialEq, Eq)]
enum SettleMode {
    Open,
    Save,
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
        Some(_guard) => settle_locked(root, probe, SettleMode::Open),
        None => Settled { notices: Vec::new(), refused: Some(busy_sentence()), carry: Vec::new(), supersedes: Vec::new() },
    }
}

/// The result of finishing one recorded swap.
enum FinishResult {
    Done,
    /// The project file is in place but the clean-up is pending; the record and folder stay.
    PendingCleanup,
    Stopped(SwapStop),
}

/// Settles the save folders of `root` with the per-root lock already held.
fn settle_locked(root: &Path, probe: Option<&dyn Fn(u32) -> ProcessProbe>, mode: SettleMode) -> Settled {
    let mut out = Settled { notices: Vec::new(), refused: None, carry: Vec::new(), supersedes: Vec::new() };
    let folders = save_folders(root);
    let classified: Vec<(&PathBuf, Folder)> = folders.iter().map(|dir| (dir, classify(root, dir, probe, RemoteRule::Registry))).collect();
    // A recorded save of a program that may still be running stops everything: the disk may be
    // mid-swap, so nothing is touched at all. The same for a file that cannot be read just now and
    // a record of a newer format: refuse before anything is touched.
    for (_, f) in &classified {
        match f {
            Folder::Running(who) => {
                out.refused = Some(format!("{who}; nothing was touched — wait for it to end, or save to another folder"));
                return out;
            }
            Folder::Unreadable(s) => {
                out.refused = Some(s.clone());
                return out;
            }
            Folder::NewerFormat => {
                out.refused = Some("a save record here is of a newer format; a newer ScanCraft has to open the project".to_string());
                return out;
            }
            _ => {}
        }
    }
    for (dir, folder) in classified {
        let name = dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        match folder {
            Folder::Running(_) | Folder::Unreadable(_) | Folder::NewerFormat => unreachable!("checked above"),
            Folder::Leave => {}
            Folder::NoRecord => set_aside(root, dir, &mut out, &SetAside::NoRecord),
            Folder::Third => set_aside(root, dir, &mut out, &SetAside::NoRecord),
            Folder::Damaged => set_aside(root, dir, &mut out, &SetAside::DamagedRecord),
            Folder::New(record) | Folder::Old(record) => {
                // A settle first clears the folders a valid record supersedes (their record first,
                // then the folder), then handles the rest.
                if let Err(e) = clear_superseded(root, &record.supersedes) {
                    out.refused = Some(format!("an older save folder could not be cleared ({e}); try again"));
                    break;
                }
                match finish(root, dir, &record, &mut out) {
                    FinishResult::Done => {}
                    FinishResult::PendingCleanup => match mode {
                        // The project is complete; the open says the clean-up is pending and
                        // leaves the folder for the next try.
                        SettleMode::Open => {}
                        // Rule (b) and point 2: the save carries the still-open removals and
                        // supersedes this folder, so the old record never acts again once this
                        // save's record exists.
                        SettleMode::Save => {
                            out.carry.extend(record.removals.iter().cloned());
                            out.supersedes.push(name.clone());
                            out.notices.push("the older interrupted save could not be fully cleaned up; this save replaces it".to_string());
                        }
                    },
                    FinishResult::Stopped(stop) => match &stop {
                        SwapStop::Held { file, .. } => match mode {
                            SettleMode::Open => {
                                out.refused = Some(stop.sentence());
                                break;
                            }
                            SettleMode::Save => {
                                // Rule (b): the save must be able to run. It writes everything
                                // anew, carries the still-open removals and supersedes this folder.
                                out.carry.extend(record.removals.iter().cloned());
                                out.supersedes.push(name.clone());
                                out.notices.push(format!(
                                    "the older interrupted save could not be finished ({file}); this save writes everything again and replaces it"
                                ));
                            }
                        },
                        SwapStop::Unreadable(s) => {
                            out.refused = Some(s.clone());
                            break;
                        }
                        SwapStop::PlaceChanged { file } => {
                            set_aside(root, dir, &mut out, &SetAside::PlaceChanged { file: file.clone() });
                        }
                        SwapStop::StagedLost { file, placed_any } | SwapStop::StagedDamaged { file, placed_any } => {
                            let damaged = matches!(&stop, SwapStop::StagedDamaged { .. });
                            let file = file.clone();
                            let placed_any = *placed_any;
                            if !placed_any {
                                // Nothing was put in place: the project on disk is whole.
                                set_aside(root, dir, &mut out, &SetAside::StagedBad { file, damaged });
                            } else {
                                match mode {
                                    SettleMode::Open => {
                                        out.refused = Some(staged_bad_refusal(dir, &file, damaged));
                                        break;
                                    }
                                    SettleMode::Save => {
                                        // Rule (b): the next save writes everything again and must
                                        // go through; the damaged folder is kept, set aside.
                                        set_aside(root, dir, &mut out, &SetAside::StagedBad { file, damaged });
                                    }
                                }
                            }
                        }
                    },
                }
            }
        }
        if out.refused.is_some() {
            break;
        }
    }
    out
}

/// The one plain sentence when a swap stops at a staged file that is lost or damaged after files
/// were put in place (the open refuses; the disk may mix two saves).
fn staged_bad_refusal(dir: &Path, file: &str, damaged: bool) -> String {
    let what = if damaged { "is damaged at" } else { "lost" };
    format!(
        "the interrupted save in {} {what} the staged file {file} after files were put in place; the project on disk may mix two saves, so save the project again from the app that has it open",
        dir.display()
    )
}

/// Finishes a recorded swap and says so.
fn finish(root: &Path, dir: &Path, record: &CommitRecord, out: &mut Settled) -> FinishResult {
    let mut notices = Vec::new();
    match swap_in(root, dir, record, &mut notices) {
        Ok(SwapEnd::Clean) => {
            out.notices.push("the last save was interrupted and has been finished now; the project is complete".to_string());
            out.notices.extend(notices);
            FinishResult::Done
        }
        Ok(SwapEnd::PendingCleanup) => {
            out.notices.extend(notices);
            FinishResult::PendingCleanup
        }
        Err(stop) => {
            out.notices.extend(notices);
            FinishResult::Stopped(stop)
        }
    }
}

/// Why a folder is set aside, for the one plain sentence that says so.
enum SetAside {
    /// No valid record (or a third project version): the swap never began or is old news.
    NoRecord,
    /// A damaged record: the swap may have begun; the project may hold files of two saves.
    DamagedRecord,
    /// A place changed meanwhile: the project was saved again by another program.
    PlaceChanged { file: String },
    /// A staged file is lost or damaged.
    StagedBad { file: String, damaged: bool },
}

/// Renames a save folder once to `unfinished-save-<date>-<n>/` and says so in one plain sentence.
/// It never blocks anything, is never read as part of the project, is not taken into a bundle and
/// is not mentioned again on later opens. The folder is always kept: only the NoRecord sentence
/// says it can be deleted, and only when nothing is missing.
fn set_aside(root: &Path, dir: &Path, out: &mut Settled, why: &SetAside) {
    let (y, mo, d, ..) = civil_utc(unix_now());
    let date = format!("{y:04}-{mo:02}-{d:02}");
    for n in 1..1000u32 {
        let target = root.join(format!("{SET_ASIDE_PREFIX}{date}-{n}"));
        match rename_noreplace(dir, &target) {
            Ok(()) => {
                let name = target.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                let sentence = match why {
                    SetAside::NoRecord => format!(
                        "the folder {name} holds the files of a save that was interrupted; it can be deleted when nothing is missing"
                    ),
                    SetAside::DamagedRecord => format!(
                        "the folder {name} holds a save record that is damaged; the project may hold files of two saves, so keep the folder until the project has been checked"
                    ),
                    SetAside::PlaceChanged { file } => format!(
                        "the project was saved again by another program after the interrupted save in {name} ({file} changed); the folder is set aside and kept"
                    ),
                    SetAside::StagedBad { file, damaged } => {
                        let what = if *damaged { "is damaged at" } else { "lost" };
                        format!("the interrupted save in {name} {what} the staged file {file}; the folder is set aside and kept")
                    }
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
    /// Refuse with this one plain sentence (opening normally finishes the save).
    Refuse(String),
}

/// The read-only look at the save folders of `root`: it writes nothing, so a recorded swap is
/// never finished here — it is verified with the same rules the finish uses (a place that changed
/// is not overwritten; a vanished staged file is only believed when its place holds what was
/// staged), and the open refuses in one plain sentence when they do not hold.
pub fn inspect_save_folders_read_only(root: &Path) -> ReadOnlySave {
    inspect_save_folders_read_only_with_probe(root, None)
}

/// [`inspect_save_folders_read_only`] with the process look-up given (tests).
#[doc(hidden)]
pub fn inspect_save_folders_read_only_with_probe(root: &Path, probe: Option<&dyn Fn(u32) -> ProcessProbe>) -> ReadOnlySave {
    let Some(_guard) = try_root(root) else { return ReadOnlySave::Refuse(busy_sentence()) };
    let folders = save_folders(root);
    let classified: Vec<(&PathBuf, Folder)> = folders.iter().map(|dir| (dir, classify(root, dir, probe, RemoteRule::LockFile))).collect();
    for (_, f) in &classified {
        match f {
            Folder::Running(who) => return ReadOnlySave::Refuse(format!("{who}; nothing on disk was changed")),
            Folder::Unreadable(s) => return ReadOnlySave::Refuse(s.clone()),
            Folder::NewerFormat => {
                return ReadOnlySave::Refuse("a save record here is of a newer format; a newer ScanCraft has to open the project".to_string())
            }
            Folder::Damaged => {
                return ReadOnlySave::Refuse("a save record here is damaged; open the project normally (with the lock) to sort it out".to_string())
            }
            _ => {}
        }
    }
    let mut notice: Option<String> = None;
    for (dir, folder) in classified {
        match folder {
            Folder::Running(_) | Folder::Unreadable(_) | Folder::NewerFormat | Folder::Damaged => unreachable!("checked above"),
            Folder::Leave | Folder::NoRecord | Folder::Third => {}
            Folder::New(record) => {
                // The project file is in place: every file must be verifiably in place too.
                if let Err(s) = verify_read_only(root, dir, &record, true) {
                    return ReadOnlySave::Refuse(s);
                }
                notice.get_or_insert_with(|| "the last save was interrupted after its project file was in place; the project on disk is complete".to_string());
            }
            Folder::Old(record) => match verify_read_only(root, dir, &record, false) {
                Ok(ReadOnlyOld::NothingPlaced) => {
                    notice.get_or_insert_with(|| "the last save was interrupted before it replaced any file; this is the state from before that save".to_string());
                }
                Ok(ReadOnlyOld::PartlyPlaced) => {
                    return ReadOnlySave::Refuse(
                        "the last save was interrupted and its files are partly in place; open the project normally (with the lock) to finish it".to_string(),
                    )
                }
                Err(s) => return ReadOnlySave::Refuse(s),
            },
        }
    }
    match notice {
        Some(n) => ReadOnlySave::OpenWithNotice(n),
        None => ReadOnlySave::Open,
    }
}

/// What the read-only verification of an old (not yet published) record found.
enum ReadOnlyOld {
    NothingPlaced,
    PartlyPlaced,
}

/// Verifies a record against the disk with the rules the finish uses, without writing. For a new
/// record (project file in place): every file must be verifiably in place. For an old one: whether
/// nothing was placed yet (the old state lies whole) or files are partly in place.
fn verify_read_only(root: &Path, dir: &Path, record: &CommitRecord, project_in_place: bool) -> Result<ReadOnlyOld, String> {
    let mut waiting: Vec<bool> = Vec::with_capacity(record.files.len());
    for f in &record.files {
        match meta_waiting(&dir.join(&f.path)) {
            Ok(m) => waiting.push(m.is_some()),
            Err(_) => return Err(unreadable_sentence(&dir.join(&f.path))),
        }
    }
    let mut placed_any = false;
    for (i, f) in record.files.iter().enumerate() {
        let dest = root.join(&f.path);
        if waiting[i] {
            if project_in_place {
                // The project file is already in place, so no file may still wait.
                return Err(format!(
                    "the last save was interrupted and the staged file {} is still waiting although its project file is in place; open the project normally (with the lock)",
                    f.path
                ));
            }
            // Not yet put in place: its place must still hold what the record says it held.
            let now = match meta_waiting(&dest) {
                Ok(m) => m.filter(|m| m.is_file()).map(|m| place_stamp_of(&m)),
                Err(_) => return Err(unreadable_sentence(&dest)),
            };
            if !places_equal(f.place, now) {
                return Err(format!(
                    "the project on disk was changed by another program after the interrupted save ({} changed); open the project normally (with the lock)",
                    f.path
                ));
            }
            continue;
        }
        // The staged copy is gone: believed only when no earlier non-optional file still waits and
        // the place holds what was staged (length and fingerprint).
        if f.optional {
            continue;
        }
        let earlier_waiting = record.files[..i].iter().zip(waiting[..i].iter()).any(|(g, w)| !g.optional && *w);
        if earlier_waiting {
            return Err(format!(
                "the interrupted save in {} lost the staged file {}; open the project normally (with the lock) to sort it out",
                dir.display(),
                f.path
            ));
        }
        let now = match meta_waiting(&dest) {
            Ok(m) => m.filter(|m| m.is_file()).map(|m| place_stamp_of(&m)),
            Err(_) => return Err(unreadable_sentence(&dest)),
        };
        let holds_staged = match &now {
            Some(stamp) if stamp.len == f.len => match fingerprint_waiting(&dest) {
                Ok(Some(fp)) => fp == f.sha,
                Ok(None) => false,
                Err(_) => return Err(unreadable_sentence(&dest)),
            },
            _ => false,
        };
        if holds_staged {
            placed_any = true;
        } else if !places_equal(f.place, now) {
            return Err(format!(
                "the project on disk was changed by another program after the interrupted save ({} changed); open the project normally (with the lock)",
                f.path
            ));
        } else {
            return Err(format!(
                "the interrupted save in {} lost the staged file {}; open the project normally (with the lock) to sort it out",
                dir.display(),
                f.path
            ));
        }
    }
    Ok(if placed_any { ReadOnlyOld::PartlyPlaced } else { ReadOnlyOld::NothingPlaced })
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

/// Whether `root` holds a save folder with a record that is not confirmed absent (an open or save
/// would finish or refuse it). Used to tell an occupied target folder from a free one; writes
/// nothing.
#[doc(hidden)]
pub fn has_pending_save(root: &Path) -> bool {
    save_record_may_exist(root)
}

#[cfg(test)]
mod tests {


    use super::*;
    use crate::fsutil::{atomic_write, atomic_write_optional, block_removals, block_replacing, fail_writes_after, remove_after};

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
        for m in 0..256u64 {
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

    fn save_folder(dir: &Path) -> PathBuf {
        dir.join(names(dir).into_iter().find(|n| n.starts_with(SAVE_FOLDER_PREFIX)).expect("the save folder"))
    }

    fn foreign_owner(host: &str) -> Owner {
        Owner { app: "ScanCraft 0.4.0".into(), pid: 4242, host: host.into(), process_started_ms: None, since: 0, token: "foreign".into() }
    }

    fn set_record_owner(folder: &Path, owner: &Owner) {
        let record_path = folder.join(COMMIT_FILE);
        let mut record: serde_json::Value = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
        record["owner"] = serde_json::to_value(owner).unwrap();
        fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
    }

    /// Point 1: a record that cannot be read just now is not "no record". The settle refuses with
    /// one plain sentence and touches nothing; a brief hold is retried and then works.
    #[test]
    fn an_unreadable_record_refuses_and_touches_nothing() {
        let dir = temp("unreadable-record");
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = save_folder(&dir);
        let before = snapshot(&dir);
        // Another program holds commit.json open, past the retries.
        block_reads(Some((&folder.join(COMMIT_FILE), 9)));
        let settled = settle_save_folders(&dir);
        block_reads(None);
        let refused = settled.refused.expect("refused");
        assert!(refused.contains("could not be read just now"), "{refused}");
        assert_eq!(snapshot(&dir), before, "nothing was touched");
        assert!(folder.exists(), "the folder is not set aside as rubbish");
        // The read-only look refuses too, and writes nothing.
        block_reads(Some((&folder.join(COMMIT_FILE), 9)));
        let inspected = inspect_save_folders_read_only(&dir);
        block_reads(None);
        assert!(matches!(inspected, ReadOnlySave::Refuse(_)), "{inspected:?}");
        assert_eq!(snapshot(&dir), before, "the read-only look wrote nothing");
        // A brief hold (two reads) is retried, then the read works and the swap is finished.
        block_reads(Some((&folder.join(COMMIT_FILE), 2)));
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        assert!(!folder.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 1: a damaged record sets the folder aside with a sentence that says the project may
    /// hold files of two saves and that the folder must be kept — never "it can be deleted".
    #[test]
    fn a_damaged_record_is_set_aside_and_kept() {
        let dir = temp("damaged-record");
        old_state(&dir);
        let damaged = dir.join(format!("{SAVE_FOLDER_PREFIX}4-5-6"));
        fs::create_dir_all(&damaged).unwrap();
        fs::write(damaged.join(COMMIT_FILE), b"{not json").unwrap();
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(settled.notices.len(), 1, "{:?}", settled.notices);
        let sentence = &settled.notices[0];
        assert!(sentence.contains("two saves"), "{sentence}");
        assert!(sentence.contains("keep the folder"), "{sentence}");
        assert!(!sentence.contains("can be deleted"), "{sentence}");
        assert!(!damaged.exists());
        let aside = names(&dir).into_iter().find(|n| n.starts_with(SET_ASIDE_PREFIX)).expect("set aside");
        assert!(dir.join(aside).join(COMMIT_FILE).is_file(), "the damaged record is kept, not deleted");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 1: a record of a newer format refuses: a newer ScanCraft has to open it.
    #[test]
    fn a_newer_format_record_refuses() {
        let dir = temp("newer-format");
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = save_folder(&dir);
        let record_path = folder.join(COMMIT_FILE);
        let mut record: serde_json::Value = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
        record["format"] = serde_json::Value::from(99u32);
        fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
        let before = snapshot(&dir);
        let settled = settle_save_folders(&dir);
        let refused = settled.refused.expect("refused");
        assert!(refused.contains("newer ScanCraft"), "{refused}");
        assert_eq!(snapshot(&dir), before, "nothing was touched");
        assert!(folder.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 1: an unreadable project file is not a "third version" (which would set the folder
    /// aside): the settle refuses and touches nothing.
    #[test]
    fn an_unreadable_project_file_refuses_instead_of_third_version() {
        let dir = temp("unreadable-project");
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = save_folder(&dir);
        let before = snapshot(&dir);
        block_reads(Some((&dir.join("Part.scancraft"), 9)));
        let settled = settle_save_folders(&dir);
        block_reads(None);
        let refused = settled.refused.expect("refused");
        assert!(refused.contains("could not be read just now"), "{refused}");
        assert_eq!(snapshot(&dir), before, "nothing was touched");
        assert!(folder.exists(), "the folder is not set aside");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 1: an unreadable owner file refuses instead of counting as "no record".
    #[test]
    fn an_unreadable_owner_file_refuses() {
        let dir = temp("unreadable-owner");
        old_state(&dir);
        let folder = dir.join(format!("{SAVE_FOLDER_PREFIX}1-9-0"));
        fs::create_dir_all(&folder).unwrap();
        fs::write(folder.join(OWNER_FILE), b"{}").unwrap();
        let before = snapshot(&dir);
        block_reads(Some((&folder.join(OWNER_FILE), 9)));
        let settled = settle_save_folders(&dir);
        block_reads(None);
        let refused = settled.refused.expect("refused");
        assert!(refused.contains("could not be read just now"), "{refused}");
        assert_eq!(snapshot(&dir), before, "nothing was touched");
        assert!(folder.exists(), "the folder is not set aside");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 1: the metadata of a staged file cannot be read just now: the finish refuses and
    /// touches nothing.
    #[test]
    fn an_unreadable_staged_file_refuses_the_finish() {
        let dir = temp("unreadable-staged");
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = save_folder(&dir);
        let before = snapshot(&dir);
        block_reads(Some((&folder.join("Part.scancraft"), 9)));
        let settled = settle_save_folders(&dir);
        block_reads(None);
        let refused = settled.refused.expect("refused");
        assert!(refused.contains("could not be read just now"), "{refused}");
        assert_eq!(snapshot(&dir), before, "nothing was touched");
        assert!(folder.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 2: an old record never undoes a newer save. Save 1 puts all its files in place, but
    /// its removal fails, so its record stays. Save 2 writes the removed file again (same length)
    /// and succeeds with a byte-identical project file. Save 2's record supersedes save 1's
    /// folder, and the next settle never deletes save 2's file through record 1.
    #[test]
    fn an_old_record_never_undoes_a_newer_save() {
        let dir = temp("old-record-never-acts");
        old_state(&dir);
        block_removals(Some(&dir.join("outputs/old.ply")));
        save_two(&dir).expect("save 1 reports success, with a notice about the removal");
        let folder1 = save_folder(&dir);
        assert!(folder1.join(COMMIT_FILE).is_file(), "record 1 stays");
        // Save 2 writes the removed file again and succeeds; the project file is byte for byte
        // the same as save 1's.
        let save2 = |dir: &Path| {
            save_set(dir, || Ok("Part.scancraft".to_string()), || {
                atomic_write(&dir.join("pass-1/keyframes.bin"), b"new keyframes").map_err(|e| e.to_string())?;
                atomic_write(&dir.join("outputs/old.ply"), b"new output").map_err(|e| e.to_string())?;
                atomic_write(&dir.join("Part.scancraft"), b"new project").map_err(|e| e.to_string())?;
                Ok(())
            })
            .map(|_| ())
        };
        save2(&dir).expect("save 2 goes through");
        block_removals(None);
        assert_eq!(fs::read(dir.join("outputs/old.ply")).unwrap(), b"new output", "save 2's file is in place");
        assert!(!folder1.exists(), "save 2 cleared the folder it supersedes");
        // The next settle must not delete save 2's file through record 1.
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(dir.join("outputs/old.ply")).unwrap(), b"new output", "record 1 never acts again");
        assert!(!names(&dir).iter().any(|n| n.starts_with(SAVE_FOLDER_PREFIX)), "no save folder is left: {:?}", names(&dir));
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 2: the folders are ordered by the time in their name, which the name's sort order is
    /// not ("10" sorts before "9" as a string).
    #[test]
    fn save_folders_are_ordered_by_the_time_in_their_name() {
        let dir = temp("folder-order");
        fs::create_dir_all(dir.join(format!("{SAVE_FOLDER_PREFIX}1-10-0"))).unwrap();
        fs::create_dir_all(dir.join(format!("{SAVE_FOLDER_PREFIX}1-9-0"))).unwrap();
        fs::create_dir_all(dir.join(format!("{SAVE_FOLDER_PREFIX}1-9-1"))).unwrap();
        let got: Vec<String> = save_folders(&dir).iter().map(|p| p.file_name().unwrap().to_string_lossy().into_owned()).collect();
        assert_eq!(
            got,
            [
                format!("{SAVE_FOLDER_PREFIX}1-9-0"),
                format!("{SAVE_FOLDER_PREFIX}1-9-1"),
                format!("{SAVE_FOLDER_PREFIX}1-10-0")
            ]
        );
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 2, crash between the two clearing steps: a superseded folder whose record is already
    /// removed but which still exists is set aside (kept), never finished — its staged files are
    /// not put in place.
    #[test]
    fn a_superseded_folder_without_its_record_is_set_aside_not_finished() {
        let dir = temp("cleared-record-first");
        old_state(&dir);
        // The state a crash leaves between removing a superseded folder's record and the folder.
        let stale = dir.join(format!("{SAVE_FOLDER_PREFIX}1-9-0"));
        fs::create_dir_all(stale.join("pass-1")).unwrap();
        fs::write(stale.join(OWNER_FILE), b"{}").unwrap();
        fs::write(stale.join("pass-1/keyframes.bin"), b"staged but never recorded").unwrap();
        let before = snapshot(&dir);
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project", "nothing was published");
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"old keyframes");
        let aside = names(&dir).into_iter().find(|n| n.starts_with(SET_ASIDE_PREFIX)).expect("set aside and kept");
        assert!(dir.join(aside).join("pass-1/keyframes.bin").is_file(), "the staged file is kept");
        let after: Vec<(String, Vec<u8>)> = snapshot(&dir).into_iter().filter(|(rel, _)| !rel.starts_with(SET_ASIDE_PREFIX)).collect();
        let before: Vec<(String, Vec<u8>)> = before.into_iter().filter(|(rel, _)| !rel.starts_with(SAVE_FOLDER_PREFIX)).collect();
        assert_eq!(after, before, "only the folder moved");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 3: a place that another program changed after the interruption is never overwritten.
    /// The swap stopped after file A, before B; something wrote newer A and B with the same
    /// project file. The settle sets the folder aside and says so; B keeps the newer content.
    #[test]
    fn a_place_changed_by_another_program_is_not_overwritten() {
        let dir = temp("place-changed");
        old_state(&dir);
        fs::write(dir.join("pass-1/views.bin"), b"old views").unwrap();
        let save3 = |dir: &Path| {
            save_set(dir, || Ok("Part.scancraft".to_string()), || {
                atomic_write(&dir.join("pass-1/keyframes.bin"), b"new keyframes").map_err(|e| e.to_string())?;
                atomic_write(&dir.join("pass-1/views.bin"), b"new views").map_err(|e| e.to_string())?;
                atomic_write(&dir.join("Part.scancraft"), b"new project").map_err(|e| e.to_string())?;
                Ok(())
            })
            .map(|_| ())
        };
        // Stop the swap after A (the keyframes), at B (the views).
        block_replacing(Some(&dir.join("pass-1/views.bin")));
        let _ = save3(&dir);
        block_replacing(None);
        let folder = save_folder(&dir);
        // Another program writes newer A and B and the same project file.
        fs::write(dir.join("pass-1/keyframes.bin"), b"external keyframes").unwrap();
        fs::write(dir.join("pass-1/views.bin"), b"external views").unwrap();
        fs::write(dir.join("Part.scancraft"), b"new project").unwrap();
        // The read-only look refuses (point 8): it does not call the mix complete.
        assert!(matches!(inspect_save_folders_read_only(&dir), ReadOnlySave::Refuse(_)));
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert!(
            settled.notices.iter().any(|n| n.contains("saved again by another program")),
            "{:?}",
            settled.notices
        );
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"external keyframes", "A is not overwritten");
        assert_eq!(fs::read(dir.join("pass-1/views.bin")).unwrap(), b"external views", "the staged old B is not put over the newer B");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        assert!(names(&dir).iter().any(|n| n.starts_with(SET_ASIDE_PREFIX)), "set aside and kept");
        assert!(folder.join(COMMIT_FILE).is_file() || names(&dir).iter().any(|n| n.starts_with(SET_ASIDE_PREFIX)));
        // Rule (b): a save still works afterwards.
        save3(&dir).expect("a save works afterwards");
        assert_eq!(fs::read(dir.join("pass-1/views.bin")).unwrap(), b"new views");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 3, removals: a file is only removed when it is still the one that was there. Save 1's
    /// removal failed; meanwhile the file was written anew with the same length, inside the time
    /// tolerance — the fingerprint in the record still tells the two apart.
    #[test]
    fn a_removal_only_removes_the_file_that_was_there() {
        let dir = temp("removal-protected");
        old_state(&dir);
        block_removals(Some(&dir.join("outputs/old.ply")));
        let _ = save_two(&dir);
        block_removals(None);
        let folder = save_folder(&dir);
        assert!(folder.join(COMMIT_FILE).is_file(), "record 1 stays");
        // Written anew: same length as "old output", within the 2 s time tolerance.
        fs::write(dir.join("outputs/old.ply"), b"new output").unwrap();
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(dir.join("outputs/old.ply")).unwrap(), b"new output", "the newer file is not removed");
        assert!(!folder.exists(), "the folder is finished");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 3, rule (a): a removal whose content could not be fingerprinted when the record was
    /// written (the record keeps an empty fingerprint, which is what `build_record` writes when
    /// the read fails) is not done on the place stamp alone: the file may have been rewritten
    /// meanwhile. It stays; the rest of the swap finishes.
    #[test]
    fn a_removal_without_a_fingerprint_is_not_done_on_the_stamp_alone() {
        let dir = temp("removal-unverified");
        old_state(&dir);
        block_removals(Some(&dir.join("outputs/old.ply")));
        let _ = save_two(&dir);
        block_removals(None);
        let folder = save_folder(&dir);
        let record_path = folder.join(COMMIT_FILE);
        assert!(record_path.is_file(), "record 1 stays");
        // The record as build_record writes it when the removal target's content could not be
        // read: the place stamp is there, the fingerprint is empty.
        let mut record: serde_json::Value = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
        let removal = record["removals"]
            .as_array_mut()
            .and_then(|rs| rs.iter_mut().find(|r| r["path"] == "outputs/old.ply"))
            .expect("the removal of outputs/old.ply");
        assert!(removal["place"].is_object(), "the place stamp is recorded");
        removal["sha"] = serde_json::Value::String(String::new());
        fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
        // Settling finishes the swap; the unverified file is not removed.
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(
            fs::read(dir.join("outputs/old.ply")).unwrap(),
            b"old output",
            "a file whose content was never verified is not removed on the stamp alone"
        );
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 3: place times compare with a tolerance of 2 seconds, and a difference of whole hours
    /// up to 24 counts as equal (FAT and network drives).
    #[test]
    fn place_times_compare_with_a_tolerance() {
        const HOUR: u64 = 3_600_000_000_000;
        let stamp = |len: u64, t: u64| Some(PlaceStamp { len, mtime_ns: t });
        let t0 = 1_000_000_000_000u64;
        assert!(places_equal(stamp(10, t0), stamp(10, t0)));
        assert!(places_equal(stamp(10, t0), stamp(10, t0 + 2_000_000_000)), "2 s tolerance");
        assert!(!places_equal(stamp(10, t0), stamp(10, t0 + 2_000_000_001)), "over 2 s and under an hour");
        assert!(!places_equal(stamp(10, t0), stamp(11, t0)), "the length differs");
        assert!(places_equal(stamp(10, t0), stamp(10, t0 + HOUR)), "one whole hour");
        assert!(places_equal(stamp(10, t0), stamp(10, t0 + 24 * HOUR)), "up to 24 hours");
        assert!(!places_equal(stamp(10, t0), stamp(10, t0 + 25 * HOUR)), "over 24 hours");
        assert!(!places_equal(stamp(10, t0), stamp(10, t0 + HOUR + 1)), "not a whole number of hours");
        assert!(places_equal(None, None));
        assert!(!places_equal(None, stamp(10, t0)));
        assert!(!places_equal(stamp(10, t0), None));
    }

    /// Point 4: a staged file that has vanished counts as "already in place" only when its place
    /// holds what was staged. Nothing placed yet: set aside, the old state stays whole. Partly
    /// placed: the open refuses and names the file; the next save goes through (rule b) and keeps
    /// the folder set aside.
    #[test]
    fn a_vanished_staged_file_is_not_believed() {
        // Nothing placed yet.
        let dir = temp("vanished-none");
        old_state(&dir);
        block_replacing(Some(&dir.join("pass-1/keyframes.bin")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = save_folder(&dir);
        fs::remove_file(folder.join("pass-1/keyframes.bin")).unwrap();
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert!(settled.notices.iter().any(|n| n.contains("keyframes.bin")), "{:?}", settled.notices);
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project", "the old state is whole");
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"old keyframes");
        assert!(names(&dir).iter().any(|n| n.starts_with(SET_ASIDE_PREFIX)), "set aside and kept");
        let _ = fs::remove_dir_all(&dir);
        // Partly placed: the staged project file vanished after the keyframes were put in place.
        let dir = temp("vanished-partly");
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = save_folder(&dir);
        fs::remove_file(folder.join("Part.scancraft")).unwrap();
        let settled = settle_save_folders(&dir);
        let refused = settled.refused.expect("the open refuses");
        assert!(refused.contains("Part.scancraft"), "{refused}");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project", "the project file is not published");
        // Rule (b): saving again writes everything anew and must go through.
        save_two(&dir).expect("the next save goes through");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes");
        assert!(
            names(&dir).iter().any(|n| n.starts_with(SET_ASIDE_PREFIX)),
            "the damaged folder is kept, set aside: {:?}",
            names(&dir)
        );
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 5: a save record of another host counts as ended once this process holds the
    /// project's lock; without the lock it may still be running and nothing is touched.
    #[test]
    fn a_remote_owner_counts_as_gone_when_the_lock_is_held() {
        let dir = temp("remote-lock");
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = save_folder(&dir);
        set_record_owner(&folder, &foreign_owner("other-pc"));
        // Without the lock: the remote owner may still be running; refuse, touch nothing.
        let before = snapshot(&dir);
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_some(), "{:?}", settled);
        assert_eq!(snapshot(&dir), before, "nothing was touched");
        // With the project's lock held (a save always runs under it): the remote save is over.
        let lock = LockFile::lock_project(&dir).expect("the lock is free");
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        assert!(!folder.exists());
        drop(lock);
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 5, the read-only look (no lock): a remote owner is only "may be running" while the
    /// project's lock file still names that very owner.
    #[test]
    fn a_remote_owner_read_only_depends_on_the_lock_file() {
        let dir = temp("remote-readonly");
        old_state(&dir);
        // Stop the save before anything was put in place.
        block_replacing(Some(&dir.join("pass-1/keyframes.bin")));
        let _ = save_two(&dir);
        block_replacing(None);
        let folder = save_folder(&dir);
        let foreign = foreign_owner("other-pc");
        set_record_owner(&folder, &foreign);
        // No lock file at all: the look cannot know, but nothing names the owner either, so the
        // record is judged on its files: nothing was placed, the old state lies whole.
        match inspect_save_folders_read_only(&dir) {
            ReadOnlySave::OpenWithNotice(_) => {}
            other => panic!("expected a notice, got {other:?}"),
        }
        // A lock file that still names that very owner: may be running -> refuse.
        let lock_path = LockFile::path_for(&dir);
        fs::write(&lock_path, serde_json::to_vec(&foreign).unwrap()).unwrap();
        assert!(matches!(inspect_save_folders_read_only(&dir), ReadOnlySave::Refuse(_)));
        // A lock file that names someone else: the remote save is over -> the look proceeds.
        fs::write(&lock_path, serde_json::to_vec(&foreign_owner("third-pc")).unwrap()).unwrap();
        match inspect_save_folders_read_only(&dir) {
            ReadOnlySave::OpenWithNotice(_) => {}
            other => panic!("expected a notice, got {other:?}"),
        }
        let _ = fs::remove_dir_all(&dir);
    }

    /// Point 8: the read-only open does not call a mix complete. A new record (the project file is
    /// in place) whose data file changed meanwhile, or whose data file is gone, refuses; an old
    /// record whose waiting file's place changed refuses too.
    #[test]
    fn a_read_only_open_refuses_a_mix() {
        // New record, data file changed meanwhile.
        let dir = temp("readonly-mix");
        old_state(&dir);
        block_removals(Some(&dir.join("outputs/old.ply")));
        let _ = save_two(&dir);
        block_removals(None);
        assert!(save_folder(&dir).join(COMMIT_FILE).is_file(), "the record stays (New)");
        fs::write(dir.join("pass-1/keyframes.bin"), b"changed elsewhere").unwrap();
        let before = snapshot(&dir);
        match inspect_save_folders_read_only(&dir) {
            ReadOnlySave::Refuse(s) => assert!(s.contains("changed by another program"), "{s}"),
            other => panic!("expected a refusal, got {other:?}"),
        }
        assert_eq!(snapshot(&dir), before, "the read-only look wrote nothing");
        // The normal open sets the folder aside and keeps the changed file; a save still works.
        let settled = settle_save_folders(&dir);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"changed elsewhere");
        save_two(&dir).expect("a save works afterwards");
        let _ = fs::remove_dir_all(&dir);
        // New record, data file gone.
        let dir = temp("readonly-gone");
        old_state(&dir);
        block_removals(Some(&dir.join("outputs/old.ply")));
        let _ = save_two(&dir);
        block_removals(None);
        fs::remove_file(dir.join("pass-1/keyframes.bin")).unwrap();
        assert!(matches!(inspect_save_folders_read_only(&dir), ReadOnlySave::Refuse(_)), "not called complete");
        let _ = fs::remove_dir_all(&dir);
        // Old record (project file still the old one), a placed file changed meanwhile.
        let dir = temp("readonly-old-changed");
        old_state(&dir);
        block_replacing(Some(&dir.join("Part.scancraft")));
        let _ = save_two(&dir);
        block_replacing(None);
        fs::write(dir.join("pass-1/keyframes.bin"), b"changed elsewhere").unwrap();
        assert!(matches!(inspect_save_folders_read_only(&dir), ReadOnlySave::Refuse(_)));
        let _ = fs::remove_dir_all(&dir);
    }
}
