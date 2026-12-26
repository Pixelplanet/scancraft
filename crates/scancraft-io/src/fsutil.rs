//! File-system helpers shared by project files, bundles, working folders and locks: atomic
//! replace, free space, a sorted walk of a folder, time stamps and the host name.
//!
//! A project save ([`all_or_nothing_journaled`]) writes a small record before its first rename
//! and a done mark once every file is in place, so an interrupted save can be told apart from a
//! finished one on the next open: [`recover_interrupted_save`] puts the old state back (or
//! completes an interrupted first save) and removes only proven leftovers.

use std::fs::{self, File, Metadata};
use std::io::{self, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::IoError;

/// Writes `bytes` to `<path>.tmp`, flushes it to disk and renames it over `path`. An interrupted
/// or failed write leaves the previous `path` untouched (at worst a stray `.tmp` beside it).
/// Within [`all_or_nothing`] the rename waits until every file of the set is written.
pub fn atomic_write(path: &Path, bytes: &[u8]) -> Result<(), IoError> {
    atomic_write_with(path, |w| w.write_all(bytes).map_err(IoError::from))
}

/// [`atomic_write`] for content produced by a writer function.
pub fn atomic_write_with(path: &Path, write: impl FnOnce(&mut BufWriter<OutFile>) -> Result<(), IoError>) -> Result<(), IoError> {
    let mut file = AtomicFile::create(path)?;
    write(file.writer())?;
    file.finish()
}

/// What the test hook does at the armed file operation.
#[derive(Clone, Copy, PartialEq, Eq)]
enum OpHook {
    /// Stop the process on the spot, as a killed save: no clean-up runs.
    Stop,
    /// Fail the operation with an I/O error.
    Fail,
}

thread_local! {
    static OP_HOOK: std::cell::Cell<Option<(u64, OpHook)>> = const { std::cell::Cell::new(None) };
    static OP_COUNT: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// Project folders with a save running in this process, and how many saves each has. A journal's
/// owner check alone cannot distinguish a finished save from another thread's active one: both
/// have this process's id. The count keeps one save's end from clearing another's guard.
fn active_saves() -> &'static std::sync::Mutex<std::collections::BTreeMap<PathBuf, usize>> {
    static ACTIVE: std::sync::OnceLock<std::sync::Mutex<std::collections::BTreeMap<PathBuf, usize>>> = std::sync::OnceLock::new();
    ACTIVE.get_or_init(|| std::sync::Mutex::new(std::collections::BTreeMap::new()))
}

fn save_root_key(root: &Path) -> PathBuf {
    fs::canonicalize(root).unwrap_or_else(|_| std::path::absolute(root).unwrap_or_else(|_| root.to_path_buf()))
}

/// Removes its folder from [`active_saves`] on every return and panic.
struct ActiveSave(PathBuf);

impl ActiveSave {
    fn new(root: &Path) -> Self {
        let key = save_root_key(root);
        let mut active = active_saves().lock().unwrap_or_else(|e| e.into_inner());
        *active.entry(key.clone()).or_insert(0) += 1;
        drop(active);
        Self(key)
    }

    fn is_active(root: &Path) -> bool {
        active_saves().lock().unwrap_or_else(|e| e.into_inner()).contains_key(&save_root_key(root))
    }
}

impl Drop for ActiveSave {
    fn drop(&mut self) {
        let mut active = active_saves().lock().unwrap_or_else(|e| e.into_inner());
        let count = active.get(&self.0).copied().unwrap_or(0);
        if count <= 1 {
            active.remove(&self.0);
        } else {
            active.insert(self.0.clone(), count - 1);
        }
    }
}

/// Arms the test hook of this thread: the `at`-th operation boundary after this call (0-based)
/// stops the process (`stop`, as a save killed at that point: no clean-up runs) or fails. Every
/// operation has a before and an after boundary. `None` disarms. Used by the interrupted-save
/// tests (`docs/reports/2026-12-26-save-memory.md`).
#[doc(hidden)]
pub fn arm_op_hook(at: Option<u64>, stop: bool) {
    OP_COUNT.with(|c| c.set(0));
    OP_HOOK.with(|h| h.set(at.map(|at| (at, if stop { OpHook::Stop } else { OpHook::Fail }))));
}

/// Counts one operation boundary; at the armed one, stops the process or fails the operation.
fn op_hook() -> io::Result<()> {
    let n = OP_COUNT.with(|c| {
        let n = c.get();
        c.set(n + 1);
        n
    });
    let Some((at, kind)) = OP_HOOK.with(|h| h.get()) else { return Ok(()) };
    if n != at {
        return Ok(());
    }
    match kind {
        OpHook::Stop => std::process::exit(86),
        OpHook::Fail => Err(op_hook_error()),
    }
}

/// The error of an injected failure, distinguished from a real operation error (a real hard-link
/// failure may fall back to a rename; an injected failure after a successful link may not).
#[derive(Debug)]
struct OpHookFailed;

impl std::fmt::Display for OpHookFailed {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("file operation failed (test)")
    }
}

impl std::error::Error for OpHookFailed {}

fn op_hook_error() -> io::Error {
    io::Error::new(io::ErrorKind::Other, OpHookFailed)
}

fn is_op_hook_error(e: &io::Error) -> bool {
    e.get_ref().is_some_and(|r| r.downcast_ref::<OpHookFailed>().is_some())
}

/// Runs the after boundary of an operation, whether it succeeded or failed. If the operation
/// succeeded but this boundary fails, the caller sees an error although the bytes are on disk —
/// exactly the ambiguous result a network drive can give.
fn after_op<T>(result: io::Result<T>) -> io::Result<T> {
    let after = op_hook();
    match result {
        Ok(value) => after.map(|()| value),
        Err(e) => Err(e),
    }
}

/// How many file operations the hook has counted on this thread since it was armed (tests).
#[doc(hidden)]
pub fn op_count() -> u64 {
    OP_COUNT.with(|c| c.get())
}

/// The staged name of a save file: `<file>.save.tmp` (written, not yet renamed) or
/// `<file>.old.tmp` (the replaced file, kept beside its place until the set completes).
fn staged_name(path: &Path, tag: &str) -> PathBuf {
    let mut name = path.file_name().map(|n| n.to_os_string()).unwrap_or_default();
    name.push(tag);
    name.push(".tmp");
    path.with_file_name(name)
}

/// A file written through a temporary file and renamed over `path` when finished: [`atomic_write_with`],
/// but the writer stays open between writes, so a large file can be streamed in pieces (a save writes
/// its keyframes one record at a time instead of copying them all first). The temporary file is the one
/// [`atomic_write_with`] uses; within [`all_or_nothing`] the rename waits until the set completes, as
/// there. Dropping it unfinished removes the temporary file, as a failed write does.
pub struct AtomicFile {
    tmp: PathBuf,
    path: PathBuf,
    w: Option<BufWriter<OutFile>>,
}

impl AtomicFile {
    /// Creates the temporary file beside `path` (the name [`atomic_write_with`] uses).
    pub fn create(path: &Path) -> Result<Self, IoError> {
        // (Of its own name in a set: it waits there, and another thread may write the same file, as the
        // scan worker does with a pass's capture files.)
        let staged = STAGED.with(|s| s.borrow().is_some());
        let tmp = if staged {
            staged_name(path, ".save")
        } else {
            tmp_path(path)
        };
        op_hook()?;
        // Never truncate a staged file that is already there: it may be the last copy of an
        // interrupted save (the recovery keeps newer files as *.save.tmp). The save fails and
        // says so instead.
        let file = if staged {
            let opened = fs::OpenOptions::new().write(true).create_new(true).open(&tmp);
            after_op(opened).map_err(|e| {
                if e.kind() == io::ErrorKind::AlreadyExists {
                    io::Error::new(
                        e.kind(),
                        format!("{} is still there from an earlier interrupted save; nothing was deleted", tmp.display()),
                    )
                } else {
                    e
                }
            })?
        } else {
            after_op(File::create(&tmp))?
        };
        let w = BufWriter::with_capacity(1 << 20, OutFile(file));
        Ok(Self { tmp, path: path.to_path_buf(), w: Some(w) })
    }

    /// The writer to put the file's content into.
    pub fn writer(&mut self) -> &mut BufWriter<OutFile> {
        self.w.as_mut().expect("an AtomicFile's writer is taken only by finish")
    }

    /// Flushes the file to disk and puts it in place (within [`all_or_nothing`]: into the set, renamed
    /// when the set completes). An error removes the temporary file.
    pub fn finish(mut self) -> Result<(), IoError> {
        let result = (|| {
            let w = self.w.take().expect("finish takes the writer once");
            // `BufWriter::into_inner` returns an IntoInnerError whose Drop flushes the buffer
            // again. If the first flush reached the disk but reported an error (a network drive,
            // or the test hook after a successful write), that would append a second copy. Take
            // the buffer apart and write it once instead; on every error the plain OutFile drops
            // without another userspace flush.
            let (mut f, buffer) = w.into_parts();
            let buffer = buffer.map_err(|_| io::Error::new(io::ErrorKind::Other, "the streamed writer panicked while flushing"))?;
            f.write_all(&buffer)?;
            op_hook()?;
            after_op(f.0.sync_all())?;
            if FAIL_AFTER.with(|l| l.get()).is_some() {
                let len = f.0.metadata()?.len();
                WRITTEN.with(|w| w.borrow_mut().push((self.path.clone(), len)));
            }
            drop(f);
            let waits = STAGED.with(|s| match s.borrow_mut().as_mut() {
                Some(set) => {
                    set.written.retain(|(_, to)| to != &self.path);
                    set.written.push((self.tmp.clone(), self.path.clone()));
                    true
                }
                None => false,
            });
            if waits {
                return Ok(());
            }
            op_hook()?;
            after_op(rename_replace(&self.tmp, &self.path)).map_err(IoError::from)
        })();
        if result.is_err() && !preserve_staged() {
            let _ = fs::remove_file(&self.tmp);
        }
        result
    }
}

impl Drop for AtomicFile {
    fn drop(&mut self) {
        if self.w.is_some() {
            // Not finished: as a failed write, the temporary file goes, except in a journaled
            // project save, where it may be the only copy of a new scan. Discard the userspace
            // buffer without flushing it: after an ambiguous write error a Drop flush could
            // append the same bytes again. The file itself is dropped first on Windows.
            if let Some(w) = self.w.take() {
                let (_file, _buffer) = w.into_parts();
            }
            if !preserve_staged() {
                let _ = fs::remove_file(&self.tmp);
            }
        }
    }
}

/// [`atomic_write`] of a file the save can do without: within [`all_or_nothing`] a failure to put it
/// in place is logged and does not fail the set.
pub fn atomic_write_optional(path: &Path, bytes: &[u8]) -> Result<(), IoError> {
    atomic_write(path, bytes)?;
    STAGED.with(|s| s.borrow_mut().as_mut().map(|set| set.optional.push(path.to_path_buf())));
    Ok(())
}

/// Whether the running [`all_or_nothing`] has written `path` (it is not in its place yet).
pub fn is_written(path: &Path) -> bool {
    STAGED.with(|s| s.borrow().as_ref().is_some_and(|set| set.written.iter().any(|(_, to)| to == path)))
}

/// Deletes a file or folder that a save no longer needs; within [`all_or_nothing`] only once
/// every new file is in place. One that is not there, or cannot be deleted, is no error. A
/// journaled save never recursively removes a directory: its caller names the individual files
/// it owns, so every removal can be hashed and resumed. An unlisted directory stays.
pub fn remove_after(path: &Path) {
    let journaled = STAGED.with(|s| s.borrow().as_ref().is_some_and(|set| set.preserve));
    if journaled && fs::symlink_metadata(path).is_ok_and(|m| m.is_dir()) {
        log::warn!("{} is a directory; a journaled save leaves it and names its own files individually", path.display());
        return;
    }
    let waits = STAGED.with(|s| s.borrow_mut().as_mut().map(|set| set.unused.push(path.to_path_buf())).is_some());
    if !waits {
        remove_any(path);
    }
}

fn remove_any(path: &Path) -> bool {
    if let Err(e) = op_hook() {
        log::warn!("{} is no longer used and was not deleted: {e}", path.display());
        return false;
    }
    let removed = if path.is_dir() { fs::remove_dir_all(path) } else { fs::remove_file(path) };
    match after_op(removed) {
        Ok(()) => true,
        Err(e) if e.kind() == io::ErrorKind::NotFound => true,
        Err(e) => {
            log::warn!("{} is no longer used and could not be deleted: {e}", path.display());
            false
        }
    }
}

/// The record a save writes into the project folder before its first rename
/// ([`all_or_nothing_journaled`]).
pub const SAVE_JOURNAL_FILE: &str = ".scancraft-save.json";
/// The mark a save writes once every file of its set is in place (content: the record's save id).
pub const SAVE_DONE_FILE: &str = ".scancraft-save.done";
const JOURNAL_FORMAT: u32 = 1;

/// The record of one save, written before its first rename: what is renamed, and which project
/// file the save belongs to. With it an interrupted save can be told apart from a finished one on
/// the next open ([`recover_interrupted_save`]); without it nothing is touched.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SaveJournal {
    pub format: u32,
    /// Distinguishes this save's record and done mark from an older save's.
    pub save_id: String,
    /// Whose save this was: a recovery never touches files while that program may still be saving.
    pub owner: crate::lock::Owner,
    /// The project file of the save, `/`-separated, relative to the project folder. It is renamed
    /// last, so while it is the old one, the old state is the valid one.
    pub project: String,
    /// SHA-256 of the project file before the save; `None` when there was none (a first save).
    pub project_old_sha256: Option<String>,
    /// SHA-256 of the project file this save writes.
    pub project_new_sha256: String,
    /// Every file the save renames, in order, with whether a file was there before.
    pub files: Vec<JournalFile>,
    /// Files already in the folder that this save removes after its done mark, with their old
    /// hash. Recovery can finish only a removal whose bytes still match that hash.
    #[serde(default)]
    pub removals: Vec<JournalRemoval>,
}

/// One file of a save's record.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JournalFile {
    /// `/`-separated, relative to the project folder.
    pub path: String,
    pub had_old: bool,
    /// A file the save can do without ([`atomic_write_optional`]): its rename may not have
    /// happened when the save was interrupted after the project file.
    #[serde(default)]
    pub optional: bool,
    /// SHA-256 of the old and new bytes. Missing in a record of an older format: recovery then
    /// keeps every unclear file instead of guessing.
    #[serde(default)]
    pub old_sha256: Option<String>,
    #[serde(default)]
    pub new_sha256: Option<String>,
}

/// One existing file a save removes after its done mark.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JournalRemoval {
    /// `/`-separated, relative to the project folder.
    pub path: String,
    /// `None` for a directory or an unreadable file: recovery does not delete what it cannot hash.
    pub old_sha256: Option<String>,
}

/// The record's path in `root`.
pub fn save_journal_path(root: &Path) -> PathBuf {
    root.join(SAVE_JOURNAL_FILE)
}

/// The done mark's path in `root`.
pub fn save_done_path(root: &Path) -> PathBuf {
    root.join(SAVE_DONE_FILE)
}

/// SHA-256 of a file, lower-case hex.
#[doc(hidden)]
pub fn sha256_file(path: &Path) -> io::Result<String> {
    let mut f = File::open(path)?;
    let mut sha = Sha256::new();
    let mut buf = [0u8; 65536];
    loop {
        let n = f.read(&mut buf)?;
        if n == 0 {
            break;
        }
        sha.update(&buf[..n]);
    }
    Ok(sha.finalize().iter().map(|b| format!("{b:02x}")).collect())
}

/// A `/`-separated relative path.
fn rel_string(path: &Path) -> String {
    path.components().map(|c| c.as_os_str().to_string_lossy()).collect::<Vec<_>>().join("/")
}

/// Writes `bytes` to `path` atomically, outside any [`all_or_nothing`] set: the record must be in
/// place before the set's first rename, and the done mark after its last.
fn write_direct(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let tmp = tmp_path(path);
    let result = (|| {
        op_hook()?;
        let mut f = after_op(File::create(&tmp))?;
        op_hook()?;
        after_op(f.write_all(bytes))?;
        op_hook()?;
        after_op(f.sync_all())?;
        drop(f);
        op_hook()?;
        after_op(rename_replace(&tmp, path))
    })();
    if result.is_err() {
        let _ = fs::remove_file(&tmp);
    }
    result
}

/// Builds and writes the record of a save into `root`, before its first rename. Returns the save
/// id when a record was written (`None`: nothing to record — no file, or the project file lies
/// outside `root`).
fn write_save_journal(root: &Path, written: &[(PathBuf, PathBuf)], optional: &[PathBuf], unused: &[PathBuf]) -> io::Result<Option<String>> {
    let Some(last) = written.iter().rposition(|(_, to)| !optional.contains(to)) else { return Ok(None) };
    let (p_tmp, p_to) = &written[last];
    let Ok(project) = p_to.strip_prefix(root).map(rel_string) else {
        log::warn!("the project file {} is outside {}: the save gets no record", p_to.display(), root.display());
        return Ok(None);
    };
    let project_old_sha256 = match fs::symlink_metadata(p_to) {
        Ok(_) => Some(sha256_file(p_to)?),
        Err(e) if e.kind() == io::ErrorKind::NotFound => None,
        Err(e) => return Err(e),
    };
    let mut files = Vec::with_capacity(written.len());
    for (tmp, to) in written {
        let Ok(rel) = to.strip_prefix(root).map(rel_string) else {
            log::warn!("{} is outside {}: not covered by the save's record", to.display(), root.display());
            continue;
        };
        let old = match fs::symlink_metadata(to) {
            Ok(m) => {
                let hash = if m.is_file() { Some(sha256_file(to)?) } else { None };
                (true, hash)
            }
            Err(e) if e.kind() == io::ErrorKind::NotFound => (false, None),
            Err(e) => return Err(e),
        };
        files.push(JournalFile {
            path: rel,
            had_old: old.0,
            optional: optional.contains(to),
            old_sha256: old.1,
            new_sha256: Some(sha256_file(tmp)?),
        });
    }
    let mut removals = Vec::new();
    for path in unused {
        if written.iter().any(|(_, to)| to == path) {
            continue;
        }
        let Ok(rel) = path.strip_prefix(root).map(rel_string) else {
            log::warn!("{} is outside {}: not covered by the save's record", path.display(), root.display());
            continue;
        };
        match fs::symlink_metadata(path) {
            Ok(m) => removals.push(JournalRemoval {
                path: rel,
                old_sha256: if m.is_file() { Some(sha256_file(path)?) } else { None },
            }),
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(e),
        }
    }
    let owner = crate::lock::Owner::this_process();
    let journal = SaveJournal {
        format: JOURNAL_FORMAT,
        save_id: owner.token.clone(),
        owner,
        project,
        project_old_sha256,
        project_new_sha256: sha256_file(p_tmp)?,
        files,
        removals,
    };
    let bytes = serde_json::to_vec(&journal).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    write_direct(&save_journal_path(root), &bytes)?;
    Ok(Some(journal.save_id))
}

/// What the record and the files say about a save, decided without writing anything.
enum Decision {
    /// No record: nothing is known, nothing is touched.
    None,
    /// The record cannot be read: keep everything.
    Unreadable(String),
    /// The record's owner may still be saving: keep everything.
    Refused(String),
    /// The save completed; its old files are proven leftovers.
    Complete,
    /// The project file is the old one: put every old file back.
    RollBack,
    /// An interrupted first save: complete it from its staged files.
    RollForward,
    /// A record, but nothing of the save is left: only the record goes.
    NothingToDo,
    /// Cannot be told: keep everything.
    Unknown(String),
}

/// The observed state of one path. `present` includes directories, symlinks and unreadable
/// files; only a regular file whose bytes could be read gets a hash. Anything else is unclear and
/// is never overwritten or deleted by a recovery.
#[derive(Debug)]
struct ObservedFile {
    rel: String,
    cur: bool,
    old: bool,
    save: bool,
    cur_sha: Option<String>,
    old_sha: Option<String>,
    save_sha: Option<String>,
}

/// The observed state of a save's files.
#[derive(Debug)]
struct Observed {
    journal: SaveJournal,
    project_exists: bool,
    project_save_tmp: bool,
    project_hash: Option<String>,
    files: Vec<ObservedFile>,
    removals: Vec<(String, bool, Option<String>)>,
}

/// Observes a path without following a symlink. An error other than NotFound counts as present
/// but unreadable, so a recovery keeps it rather than mistaking it for a missing file.
fn observe_path(path: &Path) -> (bool, Option<String>) {
    match fs::symlink_metadata(path) {
        Ok(m) => {
            let hash = if m.is_file() { sha256_file(path).ok() } else { None };
            (true, hash)
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => (false, None),
        Err(_) => (true, None),
    }
}

/// Whether an observed hash proves the expected bytes. A missing expected hash (an older record)
/// proves nothing.
fn hash_eq(actual: &Option<String>, expected: &Option<String>) -> bool {
    expected.is_some() && actual == expected
}

/// A Windows path for the file APIs, with the verbatim prefix that also covers long and UNC
/// paths. Device paths are refused: recovery does not guess what renaming one would mean.
#[cfg(windows)]
fn verbatim_wide(path: &Path) -> io::Result<Vec<u16>> {
    use std::os::windows::ffi::OsStrExt;
    let absolute = std::path::absolute(path)?;
    let wide: Vec<u16> = absolute.as_os_str().encode_wide().collect();
    let slash = |s: &str| s.encode_utf16().collect::<Vec<u16>>();
    if wide.starts_with(&slash("\\\\?\\")) {
        let mut out = wide;
        out.push(0);
        return Ok(out);
    }
    if wide.starts_with(&slash("\\\\.\\")) || wide.starts_with(&slash("\\??\\")) || wide.starts_with(&slash("\\\\??\\")) {
        return Err(io::Error::new(io::ErrorKind::Unsupported, format!("{} is a device path; the recovery keeps every file", path.display())));
    }
    let mut out = if wide.starts_with(&slash("\\\\")) {
        let mut out = slash("\\\\?\\UNC\\");
        out.extend(wide.iter().skip(2));
        out
    } else {
        let mut out = slash("\\\\?\\");
        out.extend(wide);
        out
    };
    out.push(0);
    Ok(out)
}

/// A recovery or raw-recording rename never replaces a destination that appeared meanwhile.
/// Linux has an atomic no-replace rename; Windows' `MoveFileExW` without
/// `MOVEFILE_REPLACE_EXISTING` has the same guarantee (`fs::rename` explicitly replaces, so it
/// must not be used here). On other platforms fail closed: a check followed by Unix `rename`
/// would have a destructive race.
#[doc(hidden)]
pub fn rename_noreplace(from: &Path, to: &Path) -> io::Result<()> {
    op_hook()?;
    after_op(rename_noreplace_inner(from, to))
}

fn rename_noreplace_inner(from: &Path, to: &Path) -> io::Result<()> {
    #[cfg(target_os = "linux")]
    {
        use std::os::unix::ffi::OsStrExt;
        let c = |path: &Path| {
            std::ffi::CString::new(path.as_os_str().as_bytes())
                .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, format!("{} contains a NUL byte", path.display())))
        };
        let from_c = c(from)?;
        let to_c = c(to)?;
        // SAFETY: both C strings are NUL-terminated and live through the call; the flags are
        // RENAME_NOREPLACE (1), so the kernel never replaces an existing destination.
        let result = unsafe { libc::renameat2(libc::AT_FDCWD, from_c.as_ptr(), libc::AT_FDCWD, to_c.as_ptr(), 1) };
        return if result == 0 { Ok(()) } else { Err(io::Error::last_os_error()) };
    }
    #[cfg(windows)]
    {
        use windows_sys::Win32::Storage::FileSystem::{MoveFileExW, MOVEFILE_WRITE_THROUGH};
        let from_w = verbatim_wide(from)?;
        let to_w = verbatim_wide(to)?;
        // SAFETY: both vectors are NUL-terminated and live through the call. Without
        // MOVEFILE_REPLACE_EXISTING the API fails rather than replacing an existing destination.
        let ok = unsafe { MoveFileExW(from_w.as_ptr(), to_w.as_ptr(), MOVEFILE_WRITE_THROUGH) };
        if ok == 0 { Err(io::Error::last_os_error()) } else { Ok(()) }
    }
    #[cfg(not(any(target_os = "linux", windows)))]
    {
        let _ = (from, to);
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "this platform has no atomic no-replace rename; the recovery keeps every file",
        ))
    }
}

/// Whether `rel` is a path this project's own save can write: the top folder, `outputs/`, or one
/// of its `pass-<n>/` folders. Nothing else is ever touched by a recovery, so another project in
/// a subfolder and the user's own similarly named files stay untouched.
#[doc(hidden)]
pub fn own_save_path(rel: &str) -> bool {
    if !is_safe_relative(rel) {
        return false;
    }
    if !rel.contains('/') {
        return true;
    }
    let first = rel.split('/').next().unwrap_or_default();
    first == "outputs" || first.strip_prefix("pass-").is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
}

/// Reads the record and observes the files; decides what a recovery may do. `probe` looks at a
/// process id for the owner check (the real look-up when `None`).
fn evaluate(root: &Path, probe: Option<&dyn Fn(u32) -> crate::lock::ProcessProbe>) -> (Decision, Option<Observed>) {
    let bytes = match fs::read(save_journal_path(root)) {
        Ok(b) => b,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return (Decision::None, None),
        Err(e) => return (Decision::Unreadable(format!("the save record could not be read: {e}")), None),
    };
    let journal: SaveJournal = match serde_json::from_slice::<SaveJournal>(&bytes) {
        Ok(j) if j.format == JOURNAL_FORMAT => j,
        Ok(_) => return (Decision::Unreadable("the save record is of a newer format".into()), None),
        Err(e) => return (Decision::Unreadable(format!("the save record could not be read: {e}")), None),
    };
    if !own_save_path(&journal.project)
        || journal.files.iter().any(|f| !own_save_path(&f.path))
        || journal.removals.iter().any(|r| !own_save_path(&r.path))
    {
        return (Decision::Unknown("the save record names a file that is not this project's own".into()), None);
    }
    // Never while the save's owner may still be running: its files may be mid-rename. For this
    // process the active-save registry tells a running save from one that already ended; the
    // process id alone cannot.
    let owner = &journal.owner;
    let this_process = owner.is_this_process();
    let may_be_saving = (this_process && ActiveSave::is_active(root))
        || (!this_process
            && !matches!(probe.map_or_else(|| owner.liveness(), |p| owner.liveness_with(p)), crate::lock::Liveness::Dead));
    if may_be_saving {
        return (Decision::Refused(format!("the save record belongs to {} and that program may still be saving", owner.describe())), None);
    }
    let project_path = root.join(&journal.project);
    let (project_exists, project_hash) = observe_path(&project_path);
    let observed = Observed {
        project_exists,
        project_save_tmp: observe_path(&staged_name(&project_path, ".save")).0,
        project_hash,
        files: journal
            .files
            .iter()
            .map(|f| {
                let path = root.join(&f.path);
                let (cur, cur_sha) = observe_path(&path);
                let (old, old_sha) = observe_path(&staged_name(&path, ".old"));
                let (save, save_sha) = observe_path(&staged_name(&path, ".save"));
                ObservedFile { rel: f.path.clone(), cur, old, save, cur_sha, old_sha, save_sha }
            })
            .collect(),
        removals: journal
            .removals
            .iter()
            .map(|r| {
                let (present, hash) = observe_path(&root.join(&r.path));
                (r.path.clone(), present, hash)
            })
            .collect(),
        journal,
    };
    let done = fs::read_to_string(save_done_path(root)).ok().is_some_and(|c| c.trim() == observed.journal.save_id);
    let new_hash = observed.journal.project_new_sha256.as_str();
    let old_hash = observed.journal.project_old_sha256.as_deref();
    let pure_first = old_hash.is_none() && observed.journal.files.iter().all(|f| !f.had_old) && observed.journal.removals.is_empty();
    let hash = observed.project_hash.as_deref();
    let decision = if done {
        if hash == Some(new_hash) {
            Decision::Complete
        } else {
            Decision::Unknown("the done mark is here, but the project file is not the one that save wrote".into())
        }
    } else if observed.project_save_tmp {
        // The project file is renamed last: its staged file still being there means its rename
        // has not happened, so the project file is the old one (or there was none).
        if observed.project_exists && hash == Some(new_hash) && old_hash != Some(new_hash) {
            Decision::Unknown("the project file is the new one and its staged file is still there".into())
        } else if pure_first && !observed.project_exists {
            Decision::RollForward
        } else if !pure_first && observed.project_exists && old_hash.is_some_and(|old| hash == Some(old)) {
            // Only the recorded old project (including old == new) may be rolled back. A third
            // version, or no project file, is unknown: recovering around it could certify a mix.
            Decision::RollBack
        } else {
            Decision::Unknown("the project file is missing or matches neither recorded version while its staged file is still there".into())
        }
    } else if !observed.project_exists {
        if old_hash.is_none()
            && observed.files.iter().all(|f| !f.cur && !f.old && !f.save)
            && observed.removals.iter().all(|(_, present, _)| !present)
        {
            Decision::NothingToDo
        } else {
            Decision::Unknown("the project file is missing".into())
        }
    } else {
        match (hash, old_hash) {
            (Some(h), _) if h == new_hash && old_hash != Some(new_hash) => Decision::Complete,
            (Some(h), Some(o)) if h == o && o != new_hash => Decision::RollBack,
            // Old and new project file are byte-identical: the hash cannot tell which one is
            // there, and rolling back loses nothing (the newer files are kept as .save.tmp).
            (Some(_), Some(o)) if o == new_hash => Decision::RollBack,
            _ => Decision::Unknown("the project file matches neither the old nor the new save".into()),
        }
    };
    (decision, Some(observed))
}

/// What [`recover_interrupted_save`] did.
#[derive(Debug)]
pub enum SaveRecovery {
    /// No record: nothing was known, nothing touched.
    None,
    /// The save had completed; proven leftovers were removed, `kept` names any that stayed.
    Cleaned { removed: usize, kept: Vec<String> },
    /// The old state was put back; the newer files are kept as `<file>.save.tmp`.
    RolledBack { restored: usize, problems: Vec<String> },
    /// An interrupted first save was completed from its staged files.
    RolledForward { completed: usize, problems: Vec<String> },
    /// Nothing was touched (the record is unreadable, unclear, or its owner may still be saving).
    Kept { message: String },
}

impl SaveRecovery {
    /// The one plain sentence to tell the user, when there is something to say.
    pub fn message(&self) -> Option<String> {
        match self {
            SaveRecovery::None => None,
            SaveRecovery::Cleaned { removed: 0, kept } if kept.is_empty() => None,
            SaveRecovery::Cleaned { removed, kept } => Some(if kept.is_empty() {
                format!("the last save had finished already; its {removed} leftover old file{} removed", if *removed == 1 { " was" } else { "s were" })
            } else {
                format!("the last save had finished already; its old files were removed, except this, which is kept: {}", kept.join(", "))
            }),
            SaveRecovery::RolledBack { problems, .. } => Some(if problems.is_empty() {
                "the last save was interrupted; the project was put back to how it was before that save, and the newer files are kept as *.save.tmp".into()
            } else {
                format!("the last save was interrupted; the project was put back to how it was before that save, except this, which is kept as it is: {}", problems.join(", "))
            }),
            SaveRecovery::RolledForward { problems, .. } => Some(if problems.is_empty() {
                "the interrupted first save of this project was completed from its finished files".into()
            } else {
                format!("the interrupted first save of this project was completed, except: {}", problems.join(", "))
            }),
            SaveRecovery::Kept { message } => Some(message.clone()),
        }
    }
}

/// Recovers an interrupted save in `root` (the project folder); called on the open while this app
/// holds the lock, and before a save. Never deletes a file that may be the last good copy: the old
/// state is put back from the record's `<file>.old.tmp` files (the newer files are kept as
/// `<file>.save.tmp`), an interrupted first save is completed from its staged files, and only
/// proven leftovers of a completed save are removed — the record's own files, beside an intact
/// file. Anything unclear stays; a leftover costs only disk space. Returns what was done.
pub fn recover_interrupted_save(root: &Path) -> SaveRecovery {
    recover_with_probe(root, None)
}

/// [`recover_interrupted_save`] with the process look-up of the owner check given (tests).
#[doc(hidden)]
pub fn recover_with_probe(root: &Path, probe: Option<&dyn Fn(u32) -> crate::lock::ProcessProbe>) -> SaveRecovery {
    let (decision, observed) = evaluate(root, probe);
    let Some(observed) = observed else {
        return match decision {
            Decision::None => SaveRecovery::None,
            Decision::Unreadable(m) | Decision::Refused(m) | Decision::Unknown(m) => SaveRecovery::Kept { message: m },
            _ => SaveRecovery::Kept { message: "the save record could not be evaluated".into() },
        };
    };
    let journal_path = save_journal_path(root);
    let done_path = save_done_path(root);
    // The record goes only when everything it described is settled; otherwise the next open
    // retries from it. The done mark goes with it (a done mark without its record is inert).
    let remove_record = |settled: bool| {
        if settled {
            let journal_gone = match fs::remove_file(&journal_path) {
                Ok(()) => true,
                Err(e) if e.kind() == io::ErrorKind::NotFound => true,
                Err(e) => {
                    log::warn!("{} could not be removed: {e}; the done mark stays", journal_path.display());
                    false
                }
            };
            if journal_gone {
                if let Err(e) = fs::remove_file(&done_path) {
                    if e.kind() != io::ErrorKind::NotFound {
                        log::warn!("{} could not be removed: {e}", done_path.display());
                    }
                }
            }
        }
    };
    match decision {
        Decision::None => SaveRecovery::None,
        Decision::Unreadable(m) | Decision::Refused(m) | Decision::Unknown(m) => SaveRecovery::Kept { message: m },
        Decision::NothingToDo => {
            remove_record(true);
            SaveRecovery::Cleaned { removed: 0, kept: Vec::new() }
        }
        Decision::Complete => {
            let mut removed = 0;
            let mut kept: Vec<String> = Vec::new();
            for (f, o) in observed.journal.files.iter().zip(observed.files.iter()) {
                if o.rel == observed.journal.project {
                    continue;
                }
                let path = root.join(&o.rel);
                let cur_new = hash_eq(&o.cur_sha, &f.new_sha256);
                let cur_old = hash_eq(&o.cur_sha, &f.old_sha256);
                // A needed file must be the new one. An optional file may still be the old one:
                // the save explicitly completed without replacing it.
                let cur_ok = cur_new || (f.optional && cur_old);
                let mut problems = Vec::new();
                if !cur_ok {
                    problems.push("the file in place matches neither recorded version".to_string());
                }
                if o.old {
                    // Only an old copy this save made, beside the intact expected current file,
                    // is proven to be a leftover. In particular, never one beside an added file.
                    if f.had_old && cur_ok && hash_eq(&o.old_sha, &f.old_sha256) {
                        match fs::remove_file(staged_name(&path, ".old")) {
                            Ok(()) => removed += 1,
                            Err(e) => problems.push(format!("the old copy could not be removed: {e}")),
                        }
                    } else {
                        problems.push("the old copy is not proven to belong to this save".to_string());
                    }
                }
                if o.save {
                    // Only an optional file's untouched old place plus its verified staged new
                    // file proves that the staged copy was not needed by the completed save.
                    if f.optional && f.had_old && cur_old && hash_eq(&o.save_sha, &f.new_sha256) {
                        match fs::remove_file(staged_name(&path, ".save")) {
                            Ok(()) => removed += 1,
                            Err(e) => problems.push(format!("the staged copy could not be removed: {e}")),
                        }
                    } else {
                        problems.push("the staged copy is not proven to be a leftover".to_string());
                    }
                }
                if !problems.is_empty() {
                    kept.push(format!("{} ({})", o.rel, problems.join("; ")));
                }
            }
            for (r, (rel, present, hash)) in observed.journal.removals.iter().zip(observed.removals.iter()) {
                if !present {
                    continue;
                }
                if hash_eq(hash, &r.old_sha256) {
                    match fs::remove_file(root.join(rel)) {
                        Ok(()) => removed += 1,
                        Err(e) => kept.push(format!("{rel} (the proven removal failed: {e})")),
                    }
                } else {
                    kept.push(format!("{rel} (it changed after the record was written; the removal is not proven)"));
                }
            }
            remove_record(kept.is_empty());
            SaveRecovery::Cleaned { removed, kept }
        }
        Decision::RollBack => {
            let mut restored = 0;
            let mut problems: Vec<String> = Vec::new();
            // The project file itself stays where it is (its hash decided RollBack), but a staged
            // project file that does not match the record keeps the record and every file.
            if let Some(o) = observed.files.iter().find(|o| o.rel == observed.journal.project) {
                if o.save && o.save_sha.as_deref() != Some(observed.journal.project_new_sha256.as_str()) {
                    problems.push(format!("{} (the staged project file does not match the record)", o.rel));
                }
            }
            for (f, o) in observed.journal.files.iter().zip(observed.files.iter()).rev() {
                if o.rel == observed.journal.project {
                    continue;
                }
                let path = root.join(&o.rel);
                let old_path = staged_name(&path, ".old");
                let new_path = staged_name(&path, ".save");
                let cur_new = hash_eq(&o.cur_sha, &f.new_sha256);
                let cur_old = hash_eq(&o.cur_sha, &f.old_sha256);
                let old_ok = hash_eq(&o.old_sha, &f.old_sha256);
                let save_new = hash_eq(&o.save_sha, &f.new_sha256);
                if o.old {
                    if !old_ok {
                        problems.push(format!("{} (the old copy does not match the record)", o.rel));
                        continue;
                    }
                    if o.cur && o.save {
                        // Stopped between the hard link and the rename: the place still holds
                        // the old file, and the staged copy holds the new one. Both stay.
                        if !cur_old || !save_new {
                            problems.push(format!("{} (the old place or staged file does not match the record)", o.rel));
                        }
                        continue;
                    }
                    if o.cur {
                        // The place holds the new file: keep it under its staged name, then put
                        // the old one back. No rename replaces a destination that appeared.
                        if !cur_new {
                            problems.push(format!("{} (the file in place is not the recorded new one)", o.rel));
                            continue;
                        }
                        if let Err(e) = rename_noreplace(&path, &new_path) {
                            problems.push(format!("{} ({e})", o.rel));
                            continue;
                        }
                        if let Err(e) = rename_noreplace(&old_path, &path) {
                            // No blind undo: the failed rename may have reached the disk. The
                            // record stays and the next open observes the actual state again.
                            problems.push(format!("{} ({e})", o.rel));
                            continue;
                        }
                        restored += 1;
                    } else {
                        // The place is empty (no hard links: stopped between the two renames).
                        if o.save && !save_new {
                            problems.push(format!("{} (the staged file does not match the record)", o.rel));
                        }
                        match rename_noreplace(&old_path, &path) {
                            Ok(()) => {
                                restored += 1;
                                if !o.save {
                                    problems.push(format!("{} (the staged new file is gone)", o.rel));
                                }
                            }
                            Err(e) => problems.push(format!("{} ({e})", o.rel)),
                        }
                    }
                } else if f.had_old {
                    // No old copy although the save found a file. Before keep_old, the place
                    // still holds the old file and the staged copy the new one. Every other
                    // shape is unclear and stays with its record.
                    if !(o.cur && o.save && cur_old && save_new) {
                        problems.push(format!("{} (no matching old copy and old/staged pair)", o.rel));
                    }
                } else if o.cur && o.save {
                    problems.push(format!("{} (the file and its staged copy are both there)", o.rel));
                } else if o.cur {
                    // The save added this file and had already put it in place; the old state
                    // had no file here. Set the verified new one aside, never delete it.
                    if !cur_new {
                        problems.push(format!("{} (the added file does not match the record)", o.rel));
                        continue;
                    }
                    match rename_noreplace(&path, &new_path) {
                        Ok(()) => restored += 1,
                        Err(e) => problems.push(format!("{} ({e})", o.rel)),
                    }
                } else if o.save {
                    if !save_new {
                        problems.push(format!("{} (the staged added file does not match the record)", o.rel));
                    }
                } else {
                    problems.push(format!("{} (neither the file nor its staged copy is there)", o.rel));
                }
            }
            // Before the done mark none of these removals may have started. If one is missing or
            // changed, the old state cannot be put back from what is here; keep the record.
            for (r, (rel, present, hash)) in observed.journal.removals.iter().zip(observed.removals.iter()) {
                if !present || !hash_eq(hash, &r.old_sha256) {
                    problems.push(format!("{rel} (a file the old state needs is missing or changed)"));
                }
            }
            remove_record(problems.is_empty());
            SaveRecovery::RolledBack { restored, problems }
        }
        Decision::RollForward => {
            let mut completed = 0;
            let mut problems: Vec<String> = Vec::new();
            // The project file goes last, as in the save itself, so a stop during the recovery
            // leaves the record decidable again on the next open.
            let mut order: Vec<(&JournalFile, &ObservedFile)> = observed.journal.files.iter().zip(observed.files.iter()).collect();
            order.sort_by_key(|(_, o)| (o.rel == observed.journal.project) as u8);
            for (f, o) in order {
                // An earlier unclear file means the set is not complete: leave the project file
                // staged and the record in place for the next attempt.
                if o.rel == observed.journal.project && !problems.is_empty() {
                    continue;
                }
                let path = root.join(&o.rel);
                let new_path = staged_name(&path, ".save");
                if o.old {
                    problems.push(format!("{} (an old copy is there although this was a first save)", o.rel));
                    continue;
                }
                if o.save {
                    if o.cur {
                        problems.push(format!("{} (the file and its staged copy are both there)", o.rel));
                        continue;
                    }
                    if !hash_eq(&o.save_sha, &f.new_sha256) {
                        problems.push(format!("{} (the staged file does not match the record)", o.rel));
                        continue;
                    }
                    match rename_noreplace(&new_path, &path) {
                        Ok(()) => completed += 1,
                        Err(e) => problems.push(format!("{} ({e})", o.rel)),
                    }
                } else if o.cur {
                    if !hash_eq(&o.cur_sha, &f.new_sha256) {
                        problems.push(format!("{} (the file in place does not match the record)", o.rel));
                    }
                } else {
                    problems.push(format!("{} (neither the file nor its staged copy is there)", o.rel));
                }
            }
            remove_record(problems.is_empty());
            SaveRecovery::RolledForward { completed, problems }
        }
    }
}

/// What a read-only look at `root` finds: whether an interrupted save is there, and which state
/// the files on disk are in. Changes nothing on the disk.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SaveInspection {
    /// No record.
    None,
    /// The save had completed; the files on disk are the new state.
    Complete,
    /// The save was interrupted before it replaced anything; the files are the old state.
    OldStateInPlace,
    /// The save was interrupted mid-way; the old state is split between the files and their
    /// `<file>.old.tmp` copies and cannot be read without writing.
    Mixed,
    /// The record cannot be interpreted.
    Unknown(String),
    /// The record's owner may still be saving.
    Refused(String),
}

/// Whether every file the new project references is verifiably the new one (an optional file may
/// be the old one). Leftover old/staged copies do not change the readable state; a changed file
/// scheduled for removal is unclear and keeps the inspection from calling it complete.
fn complete_state_problems(o: &Observed) -> Vec<String> {
    let mut problems = Vec::new();
    if o.project_hash.as_deref() != Some(o.journal.project_new_sha256.as_str()) {
        problems.push(format!("{} (the project file is not the recorded new one)", o.journal.project));
    }
    for (f, file) in o.journal.files.iter().zip(o.files.iter()) {
        if file.rel == o.journal.project {
            continue;
        }
        let cur_new = hash_eq(&file.cur_sha, &f.new_sha256);
        let cur_old = hash_eq(&file.cur_sha, &f.old_sha256);
        if !cur_new && !(f.optional && cur_old) {
            problems.push(format!("{} (the file in place matches neither recorded version)", file.rel));
        }
    }
    for (r, (rel, present, hash)) in o.journal.removals.iter().zip(o.removals.iter()) {
        if *present && !hash_eq(hash, &r.old_sha256) {
            problems.push(format!("{rel} (a file scheduled for removal changed after the record)"));
        }
    }
    problems
}

/// Whether the old project can be read exactly as it lies, without moving anything. Any old copy
/// is conservatively a mixed state; staged new copies beside verified old current files are inert.
fn old_state_problems(o: &Observed) -> Vec<String> {
    let mut problems = Vec::new();
    let Some(old) = o.journal.project_old_sha256.as_deref() else {
        return vec!["there was no old project file".to_string()];
    };
    if o.project_hash.as_deref() != Some(old) {
        problems.push(format!("{} (the project file is not the recorded old one)", o.journal.project));
    }
    for (f, file) in o.journal.files.iter().zip(o.files.iter()) {
        if file.old {
            problems.push(format!("{} (its old state is split with an old copy)", file.rel));
            continue;
        }
        if f.had_old {
            if !hash_eq(&file.cur_sha, &f.old_sha256) {
                problems.push(format!("{} (the file in place is not the recorded old one)", file.rel));
            }
        } else if file.cur {
            problems.push(format!("{} (a file the old project did not have is in place)", file.rel));
        }
    }
    for (r, (rel, present, hash)) in o.journal.removals.iter().zip(o.removals.iter()) {
        if !present || !hash_eq(hash, &r.old_sha256) {
            problems.push(format!("{rel} (a file the old state needs is missing or changed)"));
        }
    }
    problems
}

/// [`SaveInspection`] for a read-only open: reads the old state where it lies in place, and says
/// so; where it does not, says that too. Writes nothing.
pub fn inspect_interrupted_save(root: &Path) -> SaveInspection {
    let (decision, observed) = evaluate(root, None);
    match decision {
        Decision::None | Decision::NothingToDo => SaveInspection::None,
        Decision::Unreadable(m) | Decision::Unknown(m) => SaveInspection::Unknown(m),
        Decision::Refused(m) => SaveInspection::Refused(m),
        Decision::Complete => match observed {
            Some(o) if complete_state_problems(&o).is_empty() => SaveInspection::Complete,
            Some(o) => SaveInspection::Unknown(complete_state_problems(&o).join("; ")),
            None => SaveInspection::Unknown("the save record could not be evaluated".into()),
        },
        Decision::RollForward => SaveInspection::Mixed,
        Decision::RollBack => match observed {
            Some(o) if old_state_problems(&o).is_empty() => SaveInspection::OldStateInPlace,
            _ => SaveInspection::Mixed,
        },
    }
}

#[derive(Default)]
struct StagedSet {
    /// (temporary file, its place), in the order written.
    written: Vec<(PathBuf, PathBuf)>,
    unused: Vec<PathBuf>,
    /// Of `written`: those whose failure does not fail the save.
    optional: Vec<PathBuf>,
    /// A journaled project save keeps every staged file on an error: any can be the only copy of
    /// a new scan. Plain [`all_or_nothing`] sets keep their older clean-up behaviour.
    preserve: bool,
}

/// Whether the set on this thread keeps its staged files when a write fails.
fn preserve_staged() -> bool {
    STAGED.with(|s| s.borrow().as_ref().is_some_and(|set| set.preserve))
}

thread_local! {
    static STAGED: std::cell::RefCell<Option<StagedSet>> = const { std::cell::RefCell::new(None) };
    static FAIL_AFTER: std::cell::Cell<Option<u64>> = const { std::cell::Cell::new(None) };
    static BLOCKED: std::cell::RefCell<Option<PathBuf>> = const { std::cell::RefCell::new(None) };
    static NO_LINKS: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    static WRITTEN: std::cell::RefCell<Vec<(PathBuf, u64)>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// Runs `save`, whose [`atomic_write`]s (on this thread) are all written and flushed beside their
/// places first and only then renamed into them, in the order written, and whose
/// [`remove_after`]s come last. A save that fails (a full disk, a lost network drive) or is cut
/// off while writing leaves every file as it was. When a file cannot be put in its place (another
/// program holds the old one open), those already replaced are put back; the error names any that
/// could not be. A folder made meanwhile stays.
pub fn all_or_nothing<T>(save: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
    all_or_nothing_inner(None, save)
}

/// [`all_or_nothing`] for a project save into `root`: before the first rename, a small record of
/// the save is written into `root` ([`SAVE_JOURNAL_FILE`]: what is renamed, which project file it
/// belongs to, the old and new hash of that file), and once every file is in place a done mark
/// ([`SAVE_DONE_FILE`]). An interrupted save can then be recovered on the next open —
/// [`recover_interrupted_save`] — instead of its leftovers being deleted unread. Both files are
/// removed when the save completes.
pub fn all_or_nothing_journaled<T>(root: &Path, save: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
    all_or_nothing_inner(Some(root), save)
}

fn all_or_nothing_inner<T>(root: Option<&Path>, save: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
    // Within another set: part of that one.
    if STAGED.with(|s| s.borrow().is_some()) {
        return save();
    }
    // While this guard lives, another thread of this process refuses to recover this folder.
    let _active = root.map(ActiveSave::new);
    /// Ends the set on every way out, also a panic. A plain set deletes what was not renamed; a
    /// journaled project save keeps it, because it may be the only copy of a new scan.
    struct Clear {
        preserve: bool,
    }
    impl Drop for Clear {
        fn drop(&mut self) {
            if let Some(set) = STAGED.with(|s| s.borrow_mut().take()) {
                if !self.preserve {
                    for (tmp, _) in set.written {
                        let _ = fs::remove_file(tmp);
                    }
                }
            }
        }
    }
    let preserve = root.is_some();
    STAGED.with(|s| *s.borrow_mut() = Some(StagedSet { preserve, ..StagedSet::default() }));
    let clear = Clear { preserve };
    let out = save()?;
    // The record of the save, in place before the first rename. While the set is still staged,
    // so a failure here cleans the staged files and replaces nothing.
    let mut save_id: Option<String> = None;
    if let Some(root) = root {
        let snapshot = STAGED.with(|s| s.borrow().as_ref().map(|set| (set.written.clone(), set.optional.clone(), set.unused.clone())));
        if let Some((written, optional, unused)) = snapshot {
            match write_save_journal(root, &written, &optional, &unused) {
                Ok(id) => save_id = id,
                Err(e) => return Err(format!("the save's record could not be written, so no file was replaced: {e}")),
            }
        }
    }
    let mut set = STAGED.with(|s| s.borrow_mut().take()).unwrap_or_default();
    drop(clear);
    // The last required file (the project file) needs no way back: once it is there the set is
    // complete. Optional files after it still need their old copy in a journaled save: when the
    // project bytes are unchanged, recovery conservatively rolls back and must be able to restore
    // an optional legacy `project.json` too.
    let last = set.written.iter().rposition(|(_, to)| !set.optional.contains(to));
    let mut replaced: Vec<(PathBuf, Before)> = Vec::new();
    let mut record_needed = false;
    for i in 0..set.written.len() {
        let (tmp, to) = &set.written[i];
        let put = match if last.is_some_and(|l| i < l) || (preserve && set.optional.contains(to)) { keep_old(to) } else { Ok(Before::NotKept) } {
            Ok(before) => match put_in_place(tmp, to) {
                Ok(()) => Ok(before),
                // A journaled save does not guess whether a failed rename reached the disk. Its
                // record and every file stay for the next open's hash-checked recovery.
                Err(e) if preserve => Err((e, None)),
                Err(e) => Err((e, before.put_back(to, false).err())),
            },
            Err(e) => Err((e, None)),
        };
        match put {
            Ok(before) => replaced.push((to.clone(), before)),
            Err((e, None)) if preserve && set.optional.contains(to) => {
                log::warn!("{} not written: {e}; its record stays for the next open", to.display());
                record_needed = true;
            }
            Err((e, None)) if set.optional.contains(to) => {
                log::warn!("{} not written: {e}", to.display());
                let _ = fs::remove_file(tmp);
            }
            Err((e, stuck)) => {
                if preserve {
                    return Err(format!(
                        "{}: {e}. The save record and every staged file were kept; open the project to recover the last complete state",
                        to.display()
                    ));
                }
                let mut why = format!("{}: {e}", to.display());
                let mut stuck: Vec<String> = stuck.map(|e| format!("{} ({e})", to.display())).into_iter().collect();
                for (to, before) in replaced.iter().rev() {
                    if let Err(e) = before.put_back(to, true) {
                        stuck.push(format!("{} ({e})", to.display()));
                    }
                }
                if !stuck.is_empty() {
                    why.push_str(&format!(". Not put back as before the save: {}", stuck.join(", ")));
                }
                for (tmp, _) in set.written.drain(i..) {
                    let _ = fs::remove_file(tmp);
                }
                // The save has ended. Its record goes too — unless files could not be put back:
                // the next open then retries them from the record.
                if stuck.is_empty() {
                    if let Some(root) = root {
                        let _ = fs::remove_file(save_journal_path(root));
                        let _ = fs::remove_file(save_done_path(root));
                    }
                }
                return Err(why);
            }
        }
    }
    // Every file is in place: the done mark says so, then the leftovers go. If the mark cannot be
    // written, nothing is cleaned up: with an unchanged project file the hashes alone cannot tell
    // a completed save from an interrupted one after its old copies were deleted.
    let mut cleanup_allowed = true;
    if let (Some(root), Some(id)) = (root, &save_id) {
        if let Err(e) = write_direct(&save_done_path(root), id.as_bytes()) {
            log::warn!("the done mark of the save in {} could not be written: {e}; nothing was cleaned up", root.display());
            cleanup_allowed = false;
            record_needed = true;
        }
    }
    if cleanup_allowed {
        for (_, before) in &replaced {
            if let Before::Linked(old) | Before::Moved(old) = before {
                if let Err(e) = op_hook().and_then(|()| after_op(remove_waiting(old))) {
                    log::warn!("{} could not be removed: {e}; the save record stays", old.display());
                    record_needed = true;
                }
            }
        }
        for path in &set.unused {
            // (Not one that was written after all.)
            if !set.written.iter().any(|(_, to)| to == path) && !remove_any(path) {
                record_needed = true;
            }
        }
    }
    // The record goes first, and the done mark only after the record is really gone. While any
    // cleanup failed both stay, so the next open can finish exactly the proven leftovers.
    if !record_needed {
        if let (Some(root), Some(_)) = (root, &save_id) {
            let journal_removed = match op_hook() {
                Ok(()) => match after_op(fs::remove_file(save_journal_path(root))) {
                    Ok(()) => true,
                    Err(e) if e.kind() == io::ErrorKind::NotFound => true,
                    Err(e) => {
                        log::warn!("{} could not be removed: {e}; the done mark stays", save_journal_path(root).display());
                        false
                    }
                },
                Err(e) => {
                    log::warn!("{} could not be removed: {e}; the done mark stays", save_journal_path(root).display());
                    false
                }
            };
            if journal_removed {
                if let Err(e) = op_hook().and_then(|()| after_op(fs::remove_file(save_done_path(root)))) {
                    if e.kind() != io::ErrorKind::NotFound {
                        log::warn!("{} could not be removed: {e}", save_done_path(root).display());
                    }
                }
            }
        }
    }
    let _ = op_hook();
    Ok(out)
}

/// What was in the place of a file of the set, until the whole set is in place.
enum Before {
    /// Nothing.
    New,
    /// The old file, under a second name beside it.
    Linked(PathBuf),
    /// The old file, renamed (a file system without hard links): its place is empty for a moment.
    Moved(PathBuf),
    /// Not looked at: nothing that comes after it can fail the set.
    NotKept,
}

/// Keeps the file at `to` under a name of its own beside it.
fn keep_old(to: &Path) -> io::Result<Before> {
    match fs::symlink_metadata(to) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(Before::New),
        Err(e) => return Err(e),
        // (A folder is not replaced by a file: the rename says so.)
        Ok(m) if m.is_dir() => return Ok(Before::NotKept),
        Ok(_) => {}
    }
    let old = staged_name(to, ".old");
    if fs::symlink_metadata(&old).is_ok() {
        // A leftover of an earlier interrupted save. It is never deleted here — it may be the
        // last copy of that file — so the save fails and says so; the open before it recovers
        // such leftovers from their record.
        return Err(io::Error::new(
            io::ErrorKind::AlreadyExists,
            format!("{} is still there from an earlier interrupted save", old.display()),
        ));
    }
    if !NO_LINKS.with(|n| n.get()) {
        op_hook()?;
        match after_op(fs::hard_link(to, &old)) {
            Ok(()) => return Ok(Before::Linked(old)),
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists || is_op_hook_error(&e) => return Err(e),
            Err(_) => {}
        }
    }
    op_hook()?;
    after_op(rename_replace(to, &old))?;
    Ok(Before::Moved(old))
}

impl Before {
    /// Takes the file at `to` back to what it was; `replaced`: the new one is there already.
    fn put_back(&self, to: &Path, replaced: bool) -> io::Result<()> {
        match self {
            Before::New if replaced => {
                op_hook()?;
                after_op(remove_waiting(to))
            }
            Before::Linked(old) if !replaced => {
                op_hook()?;
                after_op(remove_waiting(old))
            }
            Before::Linked(old) | Before::Moved(old) => {
                op_hook()?;
                after_op(rename_replace(old, to))
            }
            Before::New | Before::NotKept => Ok(()),
        }
    }
}

/// `fs::remove_file`, retried for a moment on Windows when another program briefly holds the
/// file open (the same errors [`rename_replace`] waits on).
fn remove_waiting(path: &Path) -> io::Result<()> {
    let mut wait = Duration::from_millis(20);
    for attempt in 0.. {
        match fs::remove_file(path) {
            Ok(()) => return Ok(()),
            Err(e) if attempt < 8 && cfg!(windows) && is_briefly_held(e.raw_os_error()) => {
                std::thread::sleep(wait);
                wait = (wait * 2).min(Duration::from_millis(500));
            }
            Err(e) => return Err(e),
        }
    }
    unreachable!()
}

fn put_in_place(tmp: &Path, to: &Path) -> io::Result<()> {
    if BLOCKED.with(|b| b.borrow().as_deref() == Some(to)) {
        return Err(io::Error::new(io::ErrorKind::PermissionDenied, "used by another program (test)"));
    }
    op_hook()?;
    after_op(rename_replace(tmp, to))
}

/// For tests of saving: the file `path` cannot be replaced by an [`all_or_nothing`] of this thread,
/// as one that another program holds open on Windows (`None`: every file can). `no_links`: as on a
/// file system without hard links.
#[doc(hidden)]
pub fn block_replacing(path: Option<&Path>, no_links: bool) {
    BLOCKED.with(|b| *b.borrow_mut() = path.map(Path::to_path_buf));
    NO_LINKS.with(|n| n.set(no_links));
}

/// The file [`atomic_write_with`] writes to.
pub struct OutFile(File);

impl Write for OutFile {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        op_hook()?;
        let result = match FAIL_AFTER.with(|f| f.get()) {
            None => self.0.write(buf),
            Some(room) => {
                if room == 0 && !buf.is_empty() {
                    Err(io::Error::new(io::ErrorKind::StorageFull, "No space left on device (test)"))
                } else {
                    match self.0.write(&buf[..buf.len().min(room as usize)]) {
                        Ok(n) => {
                            FAIL_AFTER.with(|f| f.set(Some(room - n as u64)));
                            Ok(n)
                        }
                        Err(e) => Err(e),
                    }
                }
            }
        };
        after_op(result)
    }

    fn flush(&mut self) -> io::Result<()> {
        op_hook()?;
        after_op(self.0.flush())
    }
}

/// For tests of saving: [`atomic_write`]s of this thread fail as on a full disk once `bytes` are
/// written (`None`: never). Returns the files (and their sizes) written completely under the
/// previous limit, in order.
#[doc(hidden)]
pub fn fail_writes_after(bytes: Option<u64>) -> Vec<(PathBuf, u64)> {
    FAIL_AFTER.with(|f| f.set(bytes));
    WRITTEN.with(|w| std::mem::take(&mut *w.borrow_mut()))
}

/// `<path>.tmp`.
pub fn tmp_path(path: &Path) -> PathBuf {
    let mut name = path.file_name().map(|n| n.to_os_string()).unwrap_or_default();
    name.push(".tmp");
    path.with_file_name(name)
}

/// `fs::rename` that replaces `to`, retried for a moment on Windows when another program (a virus
/// scanner, the Explorer preview, a sync client) briefly holds the target open. Waits on error 5
/// (access denied, renaming over a held target), 32 (sharing violation, renaming a held file
/// itself, as on a drive without hard links) and 33 (lock violation).
pub fn rename_replace(from: &Path, to: &Path) -> io::Result<()> {
    let mut wait = Duration::from_millis(20);
    for attempt in 0.. {
        match fs::rename(from, to) {
            Ok(()) => return Ok(()),
            Err(e) if attempt < 8 && cfg!(windows) && is_briefly_held(e.raw_os_error()) => {
                std::thread::sleep(wait);
                wait = (wait * 2).min(Duration::from_millis(500));
            }
            Err(e) => return Err(e),
        }
    }
    unreachable!()
}

/// Whether a Windows error says a file is briefly held by another program: 5 (access denied),
/// 32 (sharing violation) or 33 (lock violation). On other systems, `PermissionDenied`.
fn is_briefly_held(raw_os_error: Option<i32>) -> bool {
    if cfg!(windows) {
        matches!(raw_os_error, Some(5) | Some(32) | Some(33))
    } else {
        // (Not reached: the caller checks cfg!(windows); here for the tests.)
        raw_os_error.is_none()
    }
}

/// Bytes free for this user on the volume holding `path` (or its nearest existing ancestor).
pub fn free_space(path: &Path) -> io::Result<u64> {
    let mut p = path.to_path_buf();
    while !p.exists() {
        if !p.pop() {
            return Err(io::Error::new(io::ErrorKind::NotFound, format!("{} does not exist", path.display())));
        }
    }
    free_space_of(&p)
}

#[cfg(windows)]
fn free_space_of(path: &Path) -> io::Result<u64> {
    use std::os::windows::ffi::OsStrExt;
    use windows_sys::Win32::Storage::FileSystem::GetDiskFreeSpaceExW;
    let wide: Vec<u16> = path.as_os_str().encode_wide().chain(std::iter::once(0)).collect();
    let mut free = 0u64;
    // SAFETY: `wide` is NUL-terminated and outlives the call; the out-pointers are valid or null.
    let ok = unsafe { GetDiskFreeSpaceExW(wide.as_ptr(), &mut free, std::ptr::null_mut(), std::ptr::null_mut()) };
    if ok == 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(free)
}

#[cfg(unix)]
fn free_space_of(path: &Path) -> io::Result<u64> {
    use std::os::unix::ffi::OsStrExt;
    let c = std::ffi::CString::new(path.as_os_str().as_bytes()).map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
    // SAFETY: `c` is NUL-terminated; `stat` is plain data written by the call.
    let mut stat: libc::statvfs = unsafe { std::mem::zeroed() };
    if unsafe { libc::statvfs(c.as_ptr(), &mut stat) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(stat.f_bavail as u64 * stat.f_frsize as u64)
}

#[cfg(not(any(windows, unix)))]
fn free_space_of(_path: &Path) -> io::Result<u64> {
    Ok(u64::MAX)
}

/// Head room kept free on top of what a job needs.
pub const SPACE_MARGIN: u64 = 64 << 20;

/// `Err(IoError::NoSpace)` when the volume holding `dir` has less than `needed` (+ a margin) free.
pub fn check_free_space(dir: &Path, needed: u64) -> Result<(), IoError> {
    let free = free_space(dir)?;
    let needed = needed.saturating_add(SPACE_MARGIN);
    if free < needed {
        return Err(IoError::NoSpace { path: dir.to_path_buf(), needed, free });
    }
    Ok(())
}

/// One file found by [`walk_files`].
#[derive(Debug, Clone)]
pub struct WalkedFile {
    /// Path relative to the walked folder, `/`-separated.
    pub rel: String,
    pub path: PathBuf,
    pub size: u64,
    pub mtime_ns: u64,
}

/// Every regular file below `root`, sorted by relative path. Symbolic links are not followed.
/// An error names the folder that could not be read.
pub fn walk_files(root: &Path) -> io::Result<Vec<WalkedFile>> {
    let mut out = Vec::new();
    let mut stack = vec![(root.to_path_buf(), String::new())];
    while let Some((dir, prefix)) = stack.pop() {
        let entries = fs::read_dir(&dir).map_err(|e| io::Error::new(e.kind(), format!("{}: {e}", dir.display())))?;
        for entry in entries {
            let entry = entry.map_err(|e| io::Error::new(e.kind(), format!("{}: {e}", dir.display())))?;
            let name = entry.file_name().to_string_lossy().into_owned();
            let rel = if prefix.is_empty() { name } else { format!("{prefix}/{name}") };
            let kind = entry.file_type().map_err(|e| io::Error::new(e.kind(), format!("{}: {e}", entry.path().display())))?;
            if kind.is_dir() {
                stack.push((entry.path(), rel));
            } else if kind.is_file() {
                let meta = entry.metadata().map_err(|e| io::Error::new(e.kind(), format!("{}: {e}", entry.path().display())))?;
                out.push(WalkedFile { rel, path: entry.path(), size: meta.len(), mtime_ns: mtime_ns(&meta) });
            }
        }
    }
    out.sort_by(|a, b| a.rel.cmp(&b.rel));
    Ok(out)
}

/// Size and modification time of a file: when either differs from an earlier stamp, someone
/// changed (or replaced) the file meanwhile.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct FileStamp {
    pub size: u64,
    pub mtime_ns: u64,
}

/// The stamp of the file at `path`, `None` when it does not exist (or is not a file).
pub fn stamp(path: &Path) -> Option<FileStamp> {
    fs::metadata(path).ok().filter(|m| m.is_file()).map(|m| FileStamp { size: m.len(), mtime_ns: mtime_ns(&m) })
}

/// Modification time in nanoseconds since 1970 (0 when the platform has none).
pub fn mtime_ns(meta: &Metadata) -> u64 {
    meta.modified().ok().map(system_ns).unwrap_or(0)
}

pub fn system_ns(t: SystemTime) -> u64 {
    t.duration_since(UNIX_EPOCH).map(|d| d.as_nanos().min(u64::MAX as u128) as u64).unwrap_or(0)
}

/// Seconds since 1970.
pub fn unix_now() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0)
}

/// The user's local (not roaming) application data folder: `%LOCALAPPDATA%` on Windows,
/// `$XDG_DATA_HOME` or `~/.local/share` elsewhere, the temporary folder as a last resort.
pub fn local_data_dir() -> PathBuf {
    let env = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty()).map(PathBuf::from);
    if cfg!(windows) {
        if let Some(p) = env("LOCALAPPDATA") {
            return p;
        }
    }
    env("XDG_DATA_HOME").or_else(|| env("HOME").map(|h| h.join(".local").join("share"))).unwrap_or_else(std::env::temp_dir)
}

/// This computer's name, as other ScanCraft instances (on a shared folder) see it in a lock.
pub fn host_name() -> String {
    let from_env = std::env::var("COMPUTERNAME").or_else(|_| std::env::var("HOSTNAME")).ok();
    let from_file = || fs::read_to_string("/etc/hostname").ok().map(|s| s.trim().to_string());
    from_env.or_else(from_file).filter(|s| !s.is_empty()).unwrap_or_else(|| "unknown".into())
}

/// Calendar date (UTC) of a time in seconds since 1970: (year, month, day, hour, minute, second).
pub fn civil_utc(secs: u64) -> (i64, u32, u32, u32, u32, u32) {
    let days = (secs / 86_400) as i64;
    let rem = secs % 86_400;
    // Howard Hinnant's days_from_civil inverse.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let year = yoe + era * 400 + i64::from(month <= 2);
    (year, month, day, (rem / 3600) as u32, (rem / 60 % 60) as u32, (rem % 60) as u32)
}

/// "2026-11-26 10:15 UTC".
pub fn format_utc(secs: u64) -> String {
    let (y, mo, d, h, mi, _) = civil_utc(secs);
    format!("{y:04}-{mo:02}-{d:02} {h:02}:{mi:02} UTC")
}

/// "1.4 GB", "820 MB", "12 kB".
pub fn format_bytes(n: u64) -> String {
    let n = n as f64;
    if n >= 1e9 {
        format!("{:.1} GB", n / 1e9)
    } else if n >= 1e6 {
        format!("{:.0} MB", n / 1e6)
    } else {
        format!("{:.0} kB", (n / 1e3).ceil())
    }
}

/// Whether `rel` (a stored, `/`-separated path) stays inside the folder it is relative to: not
/// empty, not absolute, no drive letter, no `..` or `.` parts, no backslash or NUL.
pub fn is_safe_relative(rel: &str) -> bool {
    !rel.is_empty()
        && !rel.starts_with('/')
        && !rel.contains(['\\', ':', '\0'])
        && rel.split('/').all(|part| !part.is_empty() && part != "." && part != "..")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The Windows errors a briefly held file gives are the ones `rename_replace` waits on.
    #[test]
    fn briefly_held_errors_are_the_windows_sharing_ones() {
        if cfg!(windows) {
            assert!(is_briefly_held(Some(5)), "access denied");
            assert!(is_briefly_held(Some(32)), "sharing violation");
            assert!(is_briefly_held(Some(33)), "lock violation");
            assert!(!is_briefly_held(Some(2)), "not found is not waited on");
            assert!(!is_briefly_held(Some(3)), "path not found is not waited on");
            assert!(!is_briefly_held(None));
        }
    }

    #[test]
    fn a_set_of_files_is_written_whole_or_not_at_all() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-set-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("old")).unwrap();
        fs::write(dir.join("a"), b"old a").unwrap();
        fs::write(dir.join("old/x"), b"x").unwrap();
        let save = || {
            all_or_nothing(|| {
                atomic_write(&dir.join("a"), b"new a").map_err(|e| e.to_string())?;
                remove_after(&dir.join("old"));
                assert_eq!(fs::read(dir.join("a")).unwrap(), b"old a", "nothing is replaced before all is written");
                assert!(dir.join("old/x").exists());
                atomic_write(&dir.join("b"), b"new b").map_err(|e| e.to_string())
            })
        };
        for limit in 0..10 {
            fail_writes_after(Some(limit));
            let result = save();
            fail_writes_after(None);
            assert!(result.is_err(), "{limit} bytes are not enough");
            let mut names: Vec<_> = fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name()).collect();
            names.sort();
            assert_eq!(names, ["a", "old"], "no temporary file is left");
            assert_eq!(fs::read(dir.join("a")).unwrap(), b"old a");
        }
        save().unwrap();
        assert_eq!((fs::read(dir.join("a")).unwrap(), fs::read(dir.join("b")).unwrap()), (b"new a".to_vec(), b"new b".to_vec()));
        assert!(!dir.join("old").exists() && !dir.join("b.tmp").exists());
        // Outside a set each file is in place at once.
        atomic_write(&dir.join("a"), b"later").unwrap();
        assert_eq!(fs::read(dir.join("a")).unwrap(), b"later");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Another program holds one of the files open: those replaced before it are put back.
    #[test]
    fn a_file_that_cannot_be_replaced_takes_the_whole_set_back() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-back-{}", std::process::id()));
        for no_links in [false, true] {
            let _ = fs::remove_dir_all(&dir);
            fs::create_dir_all(&dir).unwrap();
            for name in ["a", "c", "d", "gone"] {
                fs::write(dir.join(name), format!("old {name}")).unwrap();
            }
            let state = || {
                let files = walk_files(&dir).unwrap().into_iter();
                files.map(|f| (fs::read_to_string(&f.path).unwrap(), f.rel, f.mtime_ns)).collect::<Vec<_>>()
            };
            let before = state();
            let save = || {
                all_or_nothing(|| {
                    for name in ["a", "b", "c", "d"] {
                        atomic_write(&dir.join(name), format!("new {name}").as_bytes()).map_err(|e| e.to_string())?;
                    }
                    remove_after(&dir.join("gone"));
                    Ok(())
                })
            };
            for blocked in ["a", "b", "c", "d"] {
                block_replacing(Some(&dir.join(blocked)), no_links);
                let result = save();
                block_replacing(None, false);
                let why = result.unwrap_err();
                assert!(why.contains(blocked) && !why.contains("Not put back"), "{why}");
                assert_eq!(state(), before, "{blocked} could not be replaced (no links: {no_links})");
            }
            block_replacing(None, no_links);
            save().unwrap();
            block_replacing(None, false);
            let now: Vec<_> = state().into_iter().map(|f| f.0).collect();
            assert_eq!(now, ["new a", "new b", "new c", "new d"], "nothing else is left");
        }
        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(any(target_os = "linux", windows))]
    #[test]
    fn a_no_replace_rename_keeps_an_existing_destination() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-noreplace-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let from = dir.join("from");
        let to = dir.join("to");
        fs::write(&from, b"the new copy").unwrap();
        fs::write(&to, b"the only old copy").unwrap();
        arm_op_hook(None, false);
        assert!(rename_noreplace(&from, &to).is_err());
        assert_eq!(fs::read(&from).unwrap(), b"the new copy");
        assert_eq!(fs::read(&to).unwrap(), b"the only old copy");
        fs::remove_file(&to).unwrap();
        rename_noreplace(&from, &to).unwrap();
        assert!(!from.exists());
        assert_eq!(fs::read(&to).unwrap(), b"the new copy");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn calendar_and_paths() {
        assert_eq!(civil_utc(0), (1970, 1, 1, 0, 0, 0));
        assert_eq!(civil_utc(1_795_679_696), (2026, 11, 26, 7, 54, 56));
        assert_eq!(civil_utc(951_782_400), (2000, 2, 29, 0, 0, 0));
        assert!(is_safe_relative("pass-1/keyframes.bin"));
        for bad in ["", "/etc/passwd", "../x", "a/../b", "a//b", "C:/x", "a\\b", "./a", "a/"] {
            assert!(!is_safe_relative(bad), "{bad}");
        }
        assert_eq!(format_bytes(1_400_000_000), "1.4 GB");
        assert!(free_space(&std::env::temp_dir().join("does/not/exist")).unwrap() > 0);
    }

    /// The pointer left in an old `project.json` is optional: when it cannot be put in place the
    /// save has still worked, and everything else is there.
    #[test]
    fn a_file_the_save_can_do_without_does_not_fail_it() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-optional-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let (needed, optional, last) = (dir.join("needed"), dir.join("optional"), dir.join("last"));
        for p in [&needed, &optional] {
            fs::write(p, b"old").unwrap();
        }
        let save = |optional_write: fn(&Path, &[u8]) -> Result<(), IoError>| {
            all_or_nothing(|| {
                atomic_write(&needed, b"new").map_err(|e| e.to_string())?;
                optional_write(&optional, b"new").map_err(|e| e.to_string())?;
                atomic_write(&last, b"new").map_err(|e| e.to_string())?;
                assert!(is_written(&needed) && !is_written(&dir));
                // Something in the way that a rename cannot replace.
                let _ = fs::remove_file(&optional);
                fs::create_dir_all(optional.join("in the way")).unwrap();
                Ok(())
            })
        };
        assert!(save(atomic_write).is_err());
        save(atomic_write_optional).expect("the project is saved");
        assert_eq!((fs::read(&needed).unwrap(), fs::read(&last).unwrap()), (b"new".to_vec(), b"new".to_vec()));
        assert!(!is_written(&needed) && !tmp_path(&optional).exists());
        let _ = fs::remove_dir_all(&dir);
    }

    /// A pass's capture files are also written by its scan worker: at any moment of a save.
    #[test]
    fn another_thread_writing_the_same_file_does_not_disturb_a_save() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-two-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let (log, project) = (dir.join("log"), dir.join("project"));
        all_or_nothing(|| {
            atomic_write(&log, b"of the save").map_err(|e| e.to_string())?;
            std::thread::scope(|s| s.spawn(|| atomic_write(&log, b"of the worker").unwrap()).join()).unwrap();
            assert_eq!(fs::read(&log).unwrap(), b"of the worker");
            atomic_write(&project, b"new").map_err(|e| e.to_string())
        })
        .expect("the save works");
        assert_eq!((fs::read(&log).unwrap(), fs::read(&project).unwrap()), (b"of the save".to_vec(), b"new".to_vec()));
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 2, "no temporary file is left");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A file streamed in pieces ([`AtomicFile`]) is put in place exactly as [`atomic_write`] puts
    /// one: beside its place while a set is assembled, renamed when the set completes.
    #[test]
    fn a_streamed_file_is_written_like_a_written_one() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-stream-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("a"), b"old a").unwrap();
        // Outside a set: in place when finished, byte for byte what atomic_write writes.
        let streamed = dir.join("s");
        let written = dir.join("w");
        let mut f = AtomicFile::create(&streamed).unwrap();
        f.writer().write_all(b"new ").unwrap();
        f.writer().write_all(b"a").unwrap();
        f.finish().unwrap();
        atomic_write(&written, b"new a").unwrap();
        assert_eq!(fs::read(&streamed).unwrap(), fs::read(&written).unwrap());
        assert!(!tmp_path(&streamed).exists(), "no temporary file is left");
        // Within a set: the old file stays until the whole set is in place.
        all_or_nothing(|| {
            let mut f = AtomicFile::create(&dir.join("a")).map_err(|e| e.to_string())?;
            f.writer().write_all(b"new ").map_err(|e| e.to_string())?;
            f.writer().write_all(b"a").map_err(|e| e.to_string())?;
            f.finish().map_err(|e| e.to_string())?;
            assert_eq!(fs::read(dir.join("a")).unwrap(), b"old a", "nothing is replaced before all is written");
            assert!(dir.join("a.save.tmp").exists(), "the streamed file waits under its set name");
            Ok(())
        })
        .expect("the set completes");
        assert_eq!(fs::read(dir.join("a")).unwrap(), b"new a");
        assert!(!dir.join("a.save.tmp").exists());
        let _ = fs::remove_dir_all(&dir);
    }

    /// A streamed write that fails or is dropped unfinished leaves the old file and no temporary
    /// file, as a failed [`atomic_write`] does (also when the failure shows only at the flush).
    #[test]
    fn an_unfinished_streamed_file_leaves_no_temporary_file() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-streamfail-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("a");
        // Dropped unfinished.
        fs::write(&path, b"old a").unwrap();
        {
            let mut f = AtomicFile::create(&path).unwrap();
            f.writer().write_all(b"half").unwrap();
        }
        assert_eq!(fs::read(&path).unwrap(), b"old a");
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 1, "no temporary file is left");
        // A full disk mid-stream (the error surfaces from a write or from the finish's flush).
        for limit in [0u64, 3, 4] {
            fs::write(&path, b"old a").unwrap();
            fail_writes_after(Some(limit));
            let result = (|| -> Result<(), String> {
                let mut f = AtomicFile::create(&path).map_err(|e| e.to_string())?;
                f.writer().write_all(b"new ").map_err(|e| e.to_string())?;
                f.writer().write_all(b"a").map_err(|e| e.to_string())?;
                f.finish().map_err(|e| e.to_string())
            })();
            fail_writes_after(None);
            assert!(result.is_err(), "{limit} bytes are not enough");
            assert_eq!(fs::read(&path).unwrap(), b"old a", "limit {limit}");
            assert_eq!(fs::read_dir(&dir).unwrap().count(), 1, "no temporary file is left (limit {limit})");
        }
        // Exactly enough room: the streamed write completes and puts the new file in place.
        fs::write(&path, b"old a").unwrap();
        fail_writes_after(Some(5));
        let result = (|| -> Result<(), String> {
            let mut f = AtomicFile::create(&path).map_err(|e| e.to_string())?;
            f.writer().write_all(b"new ").map_err(|e| e.to_string())?;
            f.writer().write_all(b"a").map_err(|e| e.to_string())?;
            f.finish().map_err(|e| e.to_string())
        })();
        fail_writes_after(None);
        assert!(result.is_ok(), "5 bytes fit: {result:?}");
        assert_eq!(fs::read(&path).unwrap(), b"new a");
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 1, "no temporary file is left");
        // A piece larger than the buffer writes straight through and fails mid-write.
        fs::write(&path, b"old a").unwrap();
        fail_writes_after(Some(1000));
        let big = vec![7u8; 2 << 20];
        let result = (|| -> Result<(), String> {
            let mut f = AtomicFile::create(&path).map_err(|e| e.to_string())?;
            f.writer().write_all(&big).map_err(|e| e.to_string())?;
            f.finish().map_err(|e| e.to_string())
        })();
        fail_writes_after(None);
        assert!(result.is_err(), "1000 bytes are not enough for 2 MB");
        assert_eq!(fs::read(&path).unwrap(), b"old a");
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 1, "no temporary file is left");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Leftover `<file>.save.tmp` / `<file>.old.tmp` files WITHOUT a save record are never
    /// deleted: without the record nothing proves they are leftovers (an older version's
    /// interrupted save looks exactly like this), and one of them may be the last copy of a file.
    /// The user's own similarly named files and a nested project stay untouched too.
    #[test]
    fn leftovers_without_a_record_are_never_touched() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-stale-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        for rel in ["keyframes.bin.save.tmp", "pass-1/views.bin.save.tmp", "pass-1/object.bin.old.tmp", "Part.scancraft.old.tmp"] {
            fs::write(dir.join(rel), b"half a file").unwrap();
        }
        // Not ScanCraft's temporary names: they stay.
        for rel in ["notes.tmp", "thesis.old.tmp", "pass-1/keyframes.bin.save.tmp.txt", "pass-1/raw.bin.partial.tmp"] {
            fs::write(dir.join(rel), b"another program's file").unwrap();
        }
        // A nested project with its own leftovers and its own lock.
        fs::create_dir_all(dir.join("nested/pass-1")).unwrap();
        fs::write(dir.join("nested/Nested.scancraft"), b"{}").unwrap();
        fs::write(dir.join("nested/.scancraft.lock"), b"lock").unwrap();
        fs::write(dir.join("nested/pass-1/keyframes.bin.old.tmp"), b"the nested project's only old copy").unwrap();
        match recover_interrupted_save(&dir) {
            SaveRecovery::None => {}
            other => panic!("no record: nothing should happen, got {other:?}"),
        }
        for rel in [
            "keyframes.bin.save.tmp",
            "pass-1/views.bin.save.tmp",
            "pass-1/object.bin.old.tmp",
            "Part.scancraft.old.tmp",
            "notes.tmp",
            "thesis.old.tmp",
            "pass-1/keyframes.bin.save.tmp.txt",
            "pass-1/raw.bin.partial.tmp",
            "nested/pass-1/keyframes.bin.old.tmp",
            "nested/.scancraft.lock",
        ] {
            assert!(dir.join(rel).exists(), "{rel} is gone although no record proves it is a leftover");
        }
        // A root that is not there: nothing removed, no error.
        assert!(matches!(recover_interrupted_save(&dir.join("gone")), SaveRecovery::None));
        let _ = fs::remove_dir_all(&dir);
    }

    /// A test record of a save, as [`write_save_journal`] writes it. Each file names its expected
    /// old and new bytes; the project entry takes them from the project-level arguments.
    fn write_journal(dir: &Path, project: &str, old: Option<&[u8]>, new: &[u8], files: &[(&str, bool, Option<&[u8]>, Option<&[u8]>)]) {
        write_journal_optional(dir, project, old, new, files, &[])
    }

    /// [`write_journal`], with the optional files named.
    fn write_journal_optional(dir: &Path, project: &str, old: Option<&[u8]>, new: &[u8], files: &[(&str, bool, Option<&[u8]>, Option<&[u8]>)], optional: &[&str]) {
        let hash = |b: &[u8]| Sha256::digest(b).iter().map(|b| format!("{b:02x}")).collect::<String>();
        let journal = SaveJournal {
            format: JOURNAL_FORMAT,
            save_id: "test-save".into(),
            owner: crate::lock::Owner::this_process(),
            project: project.into(),
            project_old_sha256: old.map(hash),
            project_new_sha256: hash(new),
            files: files
                .iter()
                .map(|(p, had_old, old_bytes, new_bytes)| {
                    let (old_bytes, new_bytes) = if *p == project { (old, Some(new)) } else { (*old_bytes, *new_bytes) };
                    JournalFile {
                        path: p.to_string(),
                        had_old: *had_old,
                        optional: optional.contains(p),
                        old_sha256: old_bytes.map(hash),
                        new_sha256: new_bytes.map(hash),
                    }
                })
                .collect(),
            removals: Vec::new(),
        };
        fs::write(save_journal_path(dir), serde_json::to_vec(&journal).unwrap()).unwrap();
    }

    /// An interrupted save whose project file is still the old one is rolled back: every
    /// `<file>.old.tmp` goes back to its place, the newer files are KEPT as `<file>.save.tmp`
    /// (never deleted), and the record goes. Both hard-link and no-hard-link kill points.
    #[test]
    fn an_interrupted_save_is_rolled_back_and_nothing_is_deleted() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-rollback-{}", std::process::id()));
        for no_links in [false, true] {
            let _ = fs::remove_dir_all(&dir);
            fs::create_dir_all(dir.join("pass-1")).unwrap();
            // The old state: project file + two pass files.
            fs::write(dir.join("Part.scancraft"), b"old project").unwrap();
            fs::write(dir.join("pass-1/keyframes.bin"), b"old keyframes").unwrap();
            fs::write(dir.join("pass-1/views.bin"), b"old views").unwrap();
            write_journal(
                &dir,
                "Part.scancraft",
                Some(b"old project"),
                b"new project",
                &[
                    ("pass-1/keyframes.bin", true, Some(b"old keyframes"), Some(b"new keyframes")),
                    ("pass-1/views.bin", true, Some(b"old views"), Some(b"new views")),
                    ("Part.scancraft", true, None, None),
                ],
            );
            // Killed mid-renames, hard links: keyframes.bin replaced (new in place, old beside),
            // views.bin not yet (old in place, new staged).
            fs::write(dir.join("pass-1/keyframes.bin"), b"new keyframes").unwrap();
            fs::write(dir.join("pass-1/keyframes.bin.old.tmp"), b"old keyframes").unwrap();
            fs::write(dir.join("pass-1/views.bin.save.tmp"), b"new views").unwrap();
            fs::write(dir.join("Part.scancraft.save.tmp"), b"new project").unwrap();
            let recovery = recover_interrupted_save(&dir);
            assert!(matches!(recovery, SaveRecovery::RolledBack { .. }), "{recovery:?} (no links: {no_links})");
            assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project");
            assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"old keyframes", "the old file is back (no links: {no_links})");
            assert_eq!(fs::read(dir.join("pass-1/views.bin")).unwrap(), b"old views");
            // The newer files are kept, not deleted.
            assert_eq!(fs::read(dir.join("pass-1/keyframes.bin.save.tmp")).unwrap(), b"new keyframes");
            assert_eq!(fs::read(dir.join("pass-1/views.bin.save.tmp")).unwrap(), b"new views");
            assert_eq!(fs::read(dir.join("Part.scancraft.save.tmp")).unwrap(), b"new project");
            assert!(!dir.join("pass-1/keyframes.bin.old.tmp").exists(), "the old copy moved back to its place");
            assert!(!save_journal_path(&dir).exists(), "the record is gone after the recovery");
            // No-hard-links kill point: the place is empty between the two renames.
            let _ = fs::remove_dir_all(&dir);
            fs::create_dir_all(dir.join("pass-1")).unwrap();
            fs::write(dir.join("Part.scancraft"), b"old project").unwrap();
            fs::write(dir.join("pass-1/keyframes.bin.old.tmp"), b"old keyframes").unwrap();
            fs::write(dir.join("pass-1/keyframes.bin.save.tmp"), b"new keyframes").unwrap();
            fs::write(dir.join("Part.scancraft.save.tmp"), b"new project").unwrap();
            write_journal(
                &dir,
                "Part.scancraft",
                Some(b"old project"),
                b"new project",
                &[
                    ("pass-1/keyframes.bin", true, Some(b"old keyframes"), Some(b"new keyframes")),
                    ("Part.scancraft", true, None, None),
                ],
            );
            let recovery = recover_interrupted_save(&dir);
            assert!(matches!(recovery, SaveRecovery::RolledBack { .. }), "{recovery:?}");
            assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"old keyframes", "the old file is back in the empty place");
            assert_eq!(fs::read(dir.join("pass-1/keyframes.bin.save.tmp")).unwrap(), b"new keyframes", "the new file is kept");
        }
        let _ = fs::remove_dir_all(&dir);
    }

    /// A completed save (done mark, project file is the new one): only the record's own
    /// `<file>.old.tmp` beside an intact file are removed. One whose place is empty stays (it may
    /// be the last copy), and so do the user's files and a nested project's leftovers.
    #[test]
    fn a_completed_save_removes_only_its_proven_leftovers() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-cleaned-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        fs::create_dir_all(dir.join("outputs")).unwrap();
        fs::write(dir.join("Part.scancraft"), b"new project").unwrap();
        fs::write(dir.join("pass-1/keyframes.bin"), b"new keyframes").unwrap();
        fs::write(dir.join("outputs/merged.ply"), b"new cloud").unwrap();
        write_journal(
            &dir,
            "Part.scancraft",
            Some(b"old project"),
            b"new project",
            &[
                ("pass-1/keyframes.bin", true, Some(b"old keyframes"), Some(b"new keyframes")),
                ("pass-1/views.bin", true, Some(b"the only copy of old views"), Some(b"new views")),
                ("outputs/merged.ply", true, Some(b"old cloud"), Some(b"new cloud")),
                ("Part.scancraft", true, None, None),
            ],
        );
        fs::write(save_done_path(&dir), b"test-save").unwrap();
        // Proven leftovers beside intact files.
        fs::write(dir.join("pass-1/keyframes.bin.old.tmp"), b"old keyframes").unwrap();
        fs::write(dir.join("outputs/merged.ply.old.tmp"), b"old cloud").unwrap();
        // One whose place is empty: kept.
        fs::write(dir.join("pass-1/views.bin.old.tmp"), b"the only copy of old views").unwrap();
        // Not the record's files: kept.
        fs::write(dir.join("thesis.old.tmp"), b"the user's file").unwrap();
        fs::create_dir_all(dir.join("nested")).unwrap();
        fs::write(dir.join("nested/x.old.tmp"), b"a nested project's file").unwrap();
        let recovery = recover_interrupted_save(&dir);
        match recovery {
            SaveRecovery::Cleaned { removed: 2, kept } => assert_eq!(kept.len(), 1, "{kept:?}"),
            other => panic!("{other:?}"),
        }
        assert!(!dir.join("pass-1/keyframes.bin.old.tmp").exists());
        assert!(!dir.join("outputs/merged.ply.old.tmp").exists());
        assert_eq!(fs::read(dir.join("pass-1/views.bin.old.tmp")).unwrap(), b"the only copy of old views", "kept: its place is empty");
        assert!(dir.join("thesis.old.tmp").exists() && dir.join("nested/x.old.tmp").exists(), "not the record's files");
        // Something was kept back: the record stays, so the next open says so again.
        assert!(save_journal_path(&dir).exists(), "the record stays while a file is kept back");
        // Once the place is intact again and the kept copy is moved away, the next recovery
        // clears the record.
        fs::write(dir.join("pass-1/views.bin"), b"new views").unwrap();
        fs::remove_file(dir.join("pass-1/views.bin.old.tmp")).unwrap();
        assert!(matches!(recover_interrupted_save(&dir), SaveRecovery::Cleaned { removed: 0, .. }));
        assert!(!save_journal_path(&dir).exists() && !save_done_path(&dir).exists(), "record and done mark are gone");
        let _ = fs::remove_dir_all(&dir);
    }

    /// An interrupted FIRST save (no old project file, no old files): it is completed from its
    /// staged files — rolling back would leave the only copy of the scan stranded without a
    /// project file.
    #[test]
    fn an_interrupted_first_save_is_completed() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-first-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        // Killed after the first file's rename, before the project file's.
        fs::write(dir.join("pass-1/keyframes.bin"), b"new keyframes").unwrap();
        fs::write(dir.join("pass-1/views.bin.save.tmp"), b"new views").unwrap();
        fs::write(dir.join("Part.scancraft.save.tmp"), b"new project").unwrap();
        write_journal(
            &dir,
            "Part.scancraft",
            None,
            b"new project",
            &[
                ("pass-1/keyframes.bin", false, None, Some(b"new keyframes")),
                ("pass-1/views.bin", false, None, Some(b"new views")),
                ("Part.scancraft", false, None, None),
            ],
        );
        let recovery = recover_interrupted_save(&dir);
        assert!(matches!(recovery, SaveRecovery::RolledForward { .. }), "{recovery:?}");
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes");
        assert_eq!(fs::read(dir.join("pass-1/views.bin")).unwrap(), b"new views");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
        assert!(!save_journal_path(&dir).exists());
        let _ = fs::remove_dir_all(&dir);
    }

    /// A record whose owner may still be saving (another computer, or a live process) is never
    /// acted on.
    #[test]
    fn a_record_of_a_maybe_running_save_is_not_touched() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-refused-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("Part.scancraft"), b"old project").unwrap();
        fs::write(dir.join("Part.scancraft.old.tmp"), b"older project").unwrap();
        write_journal(&dir, "Part.scancraft", Some(b"old project"), b"new project", &[("Part.scancraft", true, None, None)]);
        // Owner on another host: cannot be checked from here, so nothing is touched.
        let mut journal: SaveJournal = serde_json::from_slice(&fs::read(save_journal_path(&dir)).unwrap()).unwrap();
        journal.owner.host = "some-other-pc".into();
        fs::write(save_journal_path(&dir), serde_json::to_vec(&journal).unwrap()).unwrap();
        match recover_interrupted_save(&dir) {
            SaveRecovery::Kept { .. } => {}
            other => panic!("{other:?}"),
        }
        assert!(dir.join("Part.scancraft.old.tmp").exists(), "nothing is touched while the owner may be saving");
        assert!(save_journal_path(&dir).exists());
        // The same record read-only: refused, not mixed up.
        assert!(matches!(inspect_interrupted_save(&dir), SaveInspection::Refused(_)));
        let _ = fs::remove_dir_all(&dir);
    }

    /// This process's id does not make a journal safe while another thread is saving this folder.
    #[test]
    fn an_active_save_in_this_process_is_not_recovered() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-active-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("Part.scancraft"), b"old project").unwrap();
        fs::write(dir.join("Part.scancraft.save.tmp"), b"new project").unwrap();
        write_journal(&dir, "Part.scancraft", Some(b"old project"), b"new project", &[("Part.scancraft", true, None, None)]);
        let active = ActiveSave::new(&dir);
        assert!(ActiveSave::is_active(&dir));
        assert!(matches!(recover_interrupted_save(&dir), SaveRecovery::Kept { .. }));
        assert!(matches!(inspect_interrupted_save(&dir), SaveInspection::Refused(_)));
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project");
        assert_eq!(fs::read(dir.join("Part.scancraft.save.tmp")).unwrap(), b"new project");
        assert!(save_journal_path(&dir).exists());
        drop(active);
        assert!(!ActiveSave::is_active(&dir));
        assert!(matches!(recover_interrupted_save(&dir), SaveRecovery::RolledBack { .. }));
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project");
        assert_eq!(fs::read(dir.join("Part.scancraft.save.tmp")).unwrap(), b"new project");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn overlapping_active_saves_keep_the_folder_protected_until_both_end() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-active-twice-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("Part.scancraft"), b"old project").unwrap();
        fs::write(dir.join("Part.scancraft.save.tmp"), b"new project").unwrap();
        write_journal(&dir, "Part.scancraft", Some(b"old project"), b"new project", &[("Part.scancraft", true, None, None)]);
        let first = ActiveSave::new(&dir);
        let second = ActiveSave::new(&dir);
        drop(first);
        assert!(ActiveSave::is_active(&dir), "the second save is still running");
        assert!(matches!(recover_interrupted_save(&dir), SaveRecovery::Kept { .. }));
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project");
        assert_eq!(fs::read(dir.join("Part.scancraft.save.tmp")).unwrap(), b"new project");
        assert!(save_journal_path(&dir).exists());
        drop(second);
        assert!(!ActiveSave::is_active(&dir));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_project_version_outside_the_record_is_never_rolled_back() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-third-project-{}", std::process::id()));
        for current in [Some(b"third project".as_slice()), None] {
            let _ = fs::remove_dir_all(&dir);
            fs::create_dir_all(&dir).unwrap();
            if let Some(bytes) = current {
                fs::write(dir.join("Part.scancraft"), bytes).unwrap();
            }
            fs::write(dir.join("Part.scancraft.save.tmp"), b"new project").unwrap();
            write_journal(&dir, "Part.scancraft", Some(b"old project"), b"new project", &[("Part.scancraft", true, None, None)]);
            assert!(matches!(recover_interrupted_save(&dir), SaveRecovery::Kept { .. }), "current project: {current:?}");
            assert_eq!(fs::read(dir.join("Part.scancraft.save.tmp")).unwrap(), b"new project");
            assert_eq!(fs::read(dir.join("Part.scancraft")).ok(), current.map(|b| b.to_vec()));
            assert!(save_journal_path(&dir).exists(), "the unknown state keeps its record");
        }
        let _ = fs::remove_dir_all(&dir);
    }

    /// An optional file written after an unchanged project still needs its old copy: without a
    /// done mark recovery chooses the old state, and must be able to restore the legacy stub.
    #[test]
    fn an_optional_file_after_an_unchanged_project_is_rolled_back() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-optional-rollback-{}", std::process::id()));
        for no_links in [false, true] {
            let _ = fs::remove_dir_all(&dir);
            fs::create_dir_all(&dir).unwrap();
            let project = dir.join("Part.scancraft");
            let legacy = dir.join("project.json");
            fs::write(&project, b"same project").unwrap();
            fs::write(&legacy, b"old legacy").unwrap();
            // A directory at the done-mark path makes its rename fail after every project file
            // was put in place. The save keeps its record and does no cleanup.
            fs::create_dir(save_done_path(&dir)).unwrap();
            block_replacing(None, no_links);
            let result = all_or_nothing_journaled(&dir, || {
                atomic_write(&project, b"same project").map_err(|e| e.to_string())?;
                atomic_write_optional(&legacy, b"new legacy").map_err(|e| e.to_string())
            });
            block_replacing(None, false);
            assert!(result.is_ok(), "an optional done-mark failure does not fail the save: {:?}", result.err());
            fs::remove_dir(save_done_path(&dir)).unwrap();
            match recover_interrupted_save(&dir) {
                SaveRecovery::RolledBack { problems, .. } => assert!(problems.is_empty(), "{problems:?} (no links: {no_links})"),
                other => panic!("{other:?} (no links: {no_links})"),
            }
            assert_eq!(fs::read(&legacy).unwrap(), b"old legacy", "the old stub is back (no links: {no_links})");
            assert_eq!(fs::read(dir.join("project.json.save.tmp")).unwrap(), b"new legacy", "the new stub is kept");
            assert!(!save_journal_path(&dir).exists(), "the settled record goes");
        }
        let _ = fs::remove_dir_all(&dir);
    }

    /// A save with a record writes it before the first rename and removes it when it completes;
    /// the files are byte for byte what the same save without a record writes.
    #[test]
    fn a_journaled_save_leaves_the_same_files_as_a_plain_one() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-journal-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let (a, b) = (dir.join("a"), dir.join("b"));
        fs::create_dir_all(&a).unwrap();
        fs::create_dir_all(&b).unwrap();
        for d in [&a, &b] {
            fs::write(d.join("Part.scancraft"), b"old project").unwrap();
            fs::create_dir_all(d.join("pass-1")).unwrap();
            fs::write(d.join("pass-1/keyframes.bin"), b"old keyframes").unwrap();
        }
        let save = |d: &Path| {
            all_or_nothing(|| {
                atomic_write(&d.join("pass-1/keyframes.bin"), b"new keyframes").map_err(|e| e.to_string())?;
                atomic_write(&d.join("Part.scancraft"), b"new project").map_err(|e| e.to_string())
            })
        };
        let save_journaled = |d: &Path| {
            all_or_nothing_journaled(d, || {
                atomic_write(&d.join("pass-1/keyframes.bin"), b"new keyframes").map_err(|e| e.to_string())?;
                atomic_write(&d.join("Part.scancraft"), b"new project").map_err(|e| e.to_string())
            })
        };
        save(&a).unwrap();
        save_journaled(&b).unwrap();
        for rel in ["Part.scancraft", "pass-1/keyframes.bin"] {
            assert_eq!(fs::read(a.join(rel)).unwrap(), fs::read(b.join(rel)).unwrap(), "{rel} is byte for byte the same");
        }
        assert!(!save_journal_path(&b).exists() && !save_done_path(&b).exists(), "record and done mark are removed when the save completes");
        assert_eq!(fs::read_dir(&b).unwrap().count(), fs::read_dir(&a).unwrap().count(), "no extra file is left");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A save never deletes a `<file>.old.tmp` that is already there: it may be the last copy of
    /// that file. The save fails instead and says so.
    #[test]
    fn a_save_never_deletes_an_existing_old_file() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-keepold-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("a"), b"current a").unwrap();
        fs::write(dir.join("a.old.tmp"), b"the only old copy").unwrap();
        fs::write(dir.join("z"), b"current z").unwrap();
        // Two files, so the first is kept-aside before it is replaced (the last file of a set is
        // replaced in one step and never keeps an old copy).
        let result = all_or_nothing(|| {
            atomic_write(&dir.join("a"), b"new a").map_err(|e| e.to_string())?;
            atomic_write(&dir.join("z"), b"new z").map_err(|e| e.to_string())
        });
        assert!(result.is_err(), "the save refuses while an old copy lies there");
        assert_eq!(fs::read(dir.join("a")).unwrap(), b"current a", "the file is untouched");
        assert_eq!(fs::read(dir.join("a.old.tmp")).unwrap(), b"the only old copy", "the old copy is not deleted");
        assert_eq!(fs::read(dir.join("z")).unwrap(), b"current z", "the other file is untouched too");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A save never truncates a staged `<file>.save.tmp` that is already there: it may be the
    /// last copy of an interrupted save (the recovery keeps newer files under that name). The
    /// save fails and says so, and the staged file is untouched.
    #[test]
    fn a_save_never_truncates_a_staged_file_of_an_earlier_save() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-notruncate-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("a"), b"current a").unwrap();
        fs::write(dir.join("a.save.tmp"), b"the only copy of the interrupted save").unwrap();
        fs::write(dir.join("z"), b"current z").unwrap();
        let result = all_or_nothing(|| {
            atomic_write(&dir.join("a"), b"new a").map_err(|e| e.to_string())?;
            atomic_write(&dir.join("z"), b"new z").map_err(|e| e.to_string())
        });
        let why = result.unwrap_err();
        assert!(why.contains("a.save.tmp") && why.contains("nothing was deleted"), "{why}");
        assert_eq!(fs::read(dir.join("a.save.tmp")).unwrap(), b"the only copy of the interrupted save", "not truncated");
        assert_eq!(fs::read(dir.join("a")).unwrap(), b"current a");
        assert_eq!(fs::read(dir.join("z")).unwrap(), b"current z");
        // Outside a set the plain temporary name is used, as before.
        atomic_write(&dir.join("a"), b"later").unwrap();
        assert_eq!(fs::read(dir.join("a")).unwrap(), b"later");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A rollback sets aside a file the interrupted save ADDED and had already put in place
    /// (the old state had no file there), so the folder is the old state again and not a mix.
    /// States that match no stop of a save keep the record and say so.
    #[test]
    fn a_rolled_back_save_sets_aside_a_file_it_added() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-setaside-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        fs::create_dir_all(dir.join("pass-2")).unwrap();
        // Old state: project file + pass-1. The interrupted save had already replaced pass-1's
        // keyframes (new in place, old beside) and added pass-2, whose keyframes it had already
        // renamed into place, when it was stopped before the project file.
        fs::write(dir.join("Part.scancraft"), b"old project").unwrap();
        fs::write(dir.join("pass-1/keyframes.bin"), b"new keyframes").unwrap();
        fs::write(dir.join("pass-1/keyframes.bin.old.tmp"), b"old keyframes").unwrap();
        fs::write(dir.join("pass-2/keyframes.bin"), b"new pass-2 keyframes").unwrap();
        fs::write(dir.join("Part.scancraft.save.tmp"), b"new project").unwrap();
        write_journal(
            &dir,
            "Part.scancraft",
            Some(b"old project"),
            b"new project",
            &[
                ("pass-1/keyframes.bin", true, Some(b"old keyframes"), Some(b"new keyframes")),
                ("pass-2/keyframes.bin", false, None, Some(b"new pass-2 keyframes")),
                ("Part.scancraft", true, None, None),
            ],
        );
        let recovery = recover_interrupted_save(&dir);
        match recovery {
            SaveRecovery::RolledBack { restored: 2, problems } => assert!(problems.is_empty(), "{problems:?}"),
            other => panic!("{other:?}"),
        }
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project");
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"old keyframes", "the old file is back");
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin.save.tmp")).unwrap(), b"new keyframes", "the new one is kept");
        assert!(!dir.join("pass-2/keyframes.bin").exists(), "the added file is set aside, not left in place");
        assert_eq!(fs::read(dir.join("pass-2/keyframes.bin.save.tmp")).unwrap(), b"new pass-2 keyframes", "and kept, not deleted");
        assert!(!save_journal_path(&dir).exists());
        // Unclear state: a file the save found (had_old) without its old copy. Nothing is
        // touched and the record stays, so the next open says so again.
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        fs::write(dir.join("Part.scancraft"), b"old project").unwrap();
        fs::write(dir.join("pass-1/keyframes.bin"), b"some content").unwrap();
        fs::write(dir.join("Part.scancraft.save.tmp"), b"new project").unwrap();
        write_journal(
            &dir,
            "Part.scancraft",
            Some(b"old project"),
            b"new project",
            &[
                ("pass-1/keyframes.bin", true, Some(b"old keyframes"), Some(b"new keyframes")),
                ("Part.scancraft", true, None, None),
            ],
        );
        match recover_interrupted_save(&dir) {
            SaveRecovery::RolledBack { problems, .. } => assert_eq!(problems.len(), 1, "{problems:?}"),
            other => panic!("{other:?}"),
        }
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"some content", "untouched");
        assert!(save_journal_path(&dir).exists(), "the record stays while a state is unclear");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A completed save removes a staged copy only when it is proven to be a leftover: an
    /// optional file's beside an intact place. A needed file's staged copy is not proven and
    /// stays, with the record.
    #[test]
    fn a_completed_save_removes_only_proven_staged_copies() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-staged-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        fs::write(dir.join("Part.scancraft"), b"new project").unwrap();
        fs::write(dir.join("pass-1/keyframes.bin"), b"new keyframes").unwrap();
        fs::write(dir.join("project.json"), b"old stub").unwrap();
        write_journal_optional(
            &dir,
            "Part.scancraft",
            Some(b"old project"),
            b"new project",
            &[
                ("pass-1/keyframes.bin", true, Some(b"old keyframes"), Some(b"new keyframes")),
                ("project.json", true, Some(b"old stub"), Some(b"new stub")),
                ("Part.scancraft", true, None, None),
            ],
            &["project.json"],
        );
        fs::write(save_done_path(&dir), b"test-save").unwrap();
        // The optional file's rename never happened: its old content is in place, the staged
        // new one beside it — a proven leftover of the completed save.
        fs::write(dir.join("project.json.save.tmp"), b"new stub").unwrap();
        // A needed file's staged copy: not proven, stays.
        fs::write(dir.join("pass-1/keyframes.bin.save.tmp"), b"unclear").unwrap();
        match recover_interrupted_save(&dir) {
            SaveRecovery::Cleaned { removed: 1, kept } => assert_eq!(kept.len(), 1, "{kept:?}"),
            other => panic!("{other:?}"),
        }
        assert!(!dir.join("project.json.save.tmp").exists(), "the optional staged copy is removed");
        assert_eq!(fs::read(dir.join("project.json")).unwrap(), b"old stub", "the place is untouched");
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin.save.tmp")).unwrap(), b"unclear", "not proven: kept");
        assert!(save_journal_path(&dir).exists(), "the record stays while something is kept");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A failed cleanup must not take the record away with it: without the record the next open
    /// cannot prove that the old file beside the complete new one is a leftover, and the next save
    /// refuses to replace it. The done mark and record stay so the next open can finish the cleanup.
    #[test]
    fn a_failed_leftover_removal_keeps_the_record_for_the_next_open() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-cleanup-record-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let save = |d: &Path| {
            fs::create_dir_all(d.join("pass-1")).unwrap();
            fs::write(d.join("Part.scancraft"), b"old project").unwrap();
            fs::write(d.join("pass-1/keyframes.bin"), b"old keyframes").unwrap();
            all_or_nothing_journaled(d, || {
                atomic_write(&d.join("pass-1/keyframes.bin"), b"new keyframes").map_err(|e| e.to_string())?;
                atomic_write(&d.join("Part.scancraft"), b"new project").map_err(|e| e.to_string())
            })
        };
        // Count the operations of an identical save. With one replaced file and no removals, the
        // first old-file cleanup is followed by the record and done-mark removals (each with a
        // before and an after boundary) and the final hook.
        let probe = dir.join("probe");
        arm_op_hook(None, false);
        save(&probe).unwrap();
        let total = op_count();
        arm_op_hook(None, false);
        assert!(total >= 4, "{total} operations counted");
        let target = dir.join("target");
        arm_op_hook(Some(total - 7), false);
        let result = save(&target);
        arm_op_hook(None, false);
        assert!(result.is_ok(), "the project file is complete; only the leftover cleanup failed: {:?}", result.err());
        assert_eq!(fs::read(target.join("Part.scancraft")).unwrap(), b"new project");
        assert_eq!(fs::read(target.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes");
        assert!(target.join("pass-1/keyframes.bin.old.tmp").exists(), "the failed removal left the old file");
        assert!(save_journal_path(&target).exists(), "the record must stay while a proven leftover remains");
        assert!(save_done_path(&target).exists(), "the done mark stays with its record");
        // The next open finishes exactly that proven cleanup.
        match recover_interrupted_save(&target) {
            SaveRecovery::Cleaned { removed: 1, kept } => assert!(kept.is_empty(), "{kept:?}"),
            other => panic!("{other:?}"),
        }
        assert!(!target.join("pass-1/keyframes.bin.old.tmp").exists());
        assert!(!save_journal_path(&target).exists() && !save_done_path(&target).exists());
        let _ = fs::remove_dir_all(&dir);
    }

    /// A journaled save that fails after replacing files puts the old state back without
    /// destroying the new one: replaced and added files, and the files not reached yet, all stay
    /// under their `.save.tmp` names. Any of them can be the only copy of a new scan.
    #[test]
    fn a_failed_journaled_save_keeps_every_new_copy() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-failed-keep-{}", std::process::id()));
        for no_links in [false, true] {
            let _ = fs::remove_dir_all(&dir);
            fs::create_dir_all(dir.join("pass-1")).unwrap();
            fs::create_dir_all(dir.join("pass-2")).unwrap();
            fs::write(dir.join("Part.scancraft"), b"old project").unwrap();
            fs::write(dir.join("pass-1/keyframes.bin"), b"old keyframes").unwrap();
            let project = dir.join("Part.scancraft");
            block_replacing(Some(&project), no_links);
            let result = all_or_nothing_journaled(&dir, || {
                atomic_write(&dir.join("pass-1/keyframes.bin"), b"new keyframes").map_err(|e| e.to_string())?;
                atomic_write(&dir.join("pass-2/keyframes.bin"), b"new pass-2 keyframes").map_err(|e| e.to_string())?;
                atomic_write(&project, b"new project").map_err(|e| e.to_string())
            });
            block_replacing(None, false);
            assert!(result.is_err(), "the project file could not be replaced (no links: {no_links})");
            // The next open recovers from the record, without having to guess which operation
            // actually reached the disk.
            match recover_interrupted_save(&dir) {
                SaveRecovery::RolledBack { problems, .. } => assert!(problems.is_empty(), "{problems:?}"),
                other => panic!("{other:?}"),
            }
            // The old state is whole again.
            assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"old project");
            assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"old keyframes");
            assert!(!dir.join("pass-2/keyframes.bin").exists(), "the added file is set aside");
            // Every new byte is still there, including the file whose rename was refused.
            assert_eq!(fs::read(dir.join("pass-1/keyframes.bin.save.tmp")).unwrap(), b"new keyframes", "no links: {no_links}");
            assert_eq!(fs::read(dir.join("pass-2/keyframes.bin.save.tmp")).unwrap(), b"new pass-2 keyframes", "no links: {no_links}");
            assert_eq!(fs::read(dir.join("Part.scancraft.save.tmp")).unwrap(), b"new project", "no links: {no_links}");
        }
        let _ = fs::remove_dir_all(&dir);
    }

    /// An old temporary beside a file the save ADDED was not made by that save: `keep_old` never
    /// looked at it. Even a completed save must not delete it without proof of whose file it is.
    #[test]
    fn a_completed_save_keeps_an_unrelated_old_copy_beside_an_added_file() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-added-old-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("pass-2")).unwrap();
        fs::write(dir.join("Part.scancraft"), b"new project").unwrap();
        fs::write(dir.join("pass-2/keyframes.bin"), b"new keyframes").unwrap();
        fs::write(dir.join("pass-2/keyframes.bin.old.tmp"), b" somebody else's only copy ").unwrap();
        write_journal(
            &dir,
            "Part.scancraft",
            Some(b"old project"),
            b"new project",
            &[
                ("pass-2/keyframes.bin", false, None, Some(b"new keyframes")),
                ("Part.scancraft", true, None, None),
            ],
        );
        fs::write(save_done_path(&dir), b"test-save").unwrap();
        let _ = recover_interrupted_save(&dir);
        assert_eq!(fs::read(dir.join("pass-2/keyframes.bin.old.tmp")).unwrap(), b" somebody else's only copy ");
        assert!(save_journal_path(&dir).exists(), "the unproven old copy keeps its record");
        let _ = fs::remove_dir_all(&dir);
    }

    /// Roll-forward may remove its record only after every current or staged file matches the
    /// new hash in the record. An unverified current file is not enough, and the project file
    /// stays staged while any earlier file is unclear.
    #[test]
    fn a_first_save_recovery_verifies_every_file_before_completing_it() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-forward-hash-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        fs::write(dir.join("pass-1/keyframes.bin"), b"unverified current bytes").unwrap();
        fs::write(dir.join("pass-1/views.bin.save.tmp"), b"new views").unwrap();
        fs::write(dir.join("Part.scancraft.save.tmp"), b"new project").unwrap();
        write_journal(
            &dir,
            "Part.scancraft",
            None,
            b"new project",
            &[
                ("pass-1/keyframes.bin", false, None, Some(b"new keyframes")),
                ("pass-1/views.bin", false, None, Some(b"new views")),
                ("Part.scancraft", false, None, None),
            ],
        );
        let recovery = recover_interrupted_save(&dir);
        assert!(matches!(recovery, SaveRecovery::RolledForward { .. }), "{recovery:?}");
        assert_eq!(fs::read(dir.join("pass-1/keyframes.bin")).unwrap(), b"unverified current bytes", "untouched");
        assert!(!dir.join("Part.scancraft").exists(), "the project file is not put in place over an unclear set");
        assert!(save_journal_path(&dir).exists(), "the record stays until every file is proven");
        let _ = fs::remove_dir_all(&dir);
    }

    /// A removal belongs to the record too: after the project file is new, recovery finishes it
    /// only while the file still has the old hash the save recorded.
    #[test]
    fn a_completed_save_finishes_only_its_proven_removals() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-removals-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("outputs")).unwrap();
        fs::write(dir.join("Part.scancraft"), b"new project").unwrap();
        fs::write(dir.join("outputs/merged.ply"), b"old cloud").unwrap();
        write_journal(&dir, "Part.scancraft", Some(b"old project"), b"new project", &[("Part.scancraft", true, None, None)]);
        let mut journal: SaveJournal = serde_json::from_slice(&fs::read(save_journal_path(&dir)).unwrap()).unwrap();
        journal.removals.push(JournalRemoval {
            path: "outputs/merged.ply".into(),
            old_sha256: Some(Sha256::digest(b"old cloud").iter().map(|b| format!("{b:02x}")).collect()),
        });
        fs::write(save_journal_path(&dir), serde_json::to_vec(&journal).unwrap()).unwrap();
        fs::write(save_done_path(&dir), b"test-save").unwrap();
        match recover_interrupted_save(&dir) {
            SaveRecovery::Cleaned { removed: 1, kept } => assert!(kept.is_empty(), "{kept:?}"),
            other => panic!("{other:?}"),
        }
        assert!(!dir.join("outputs/merged.ply").exists(), "the proven old removal is finished");
        assert!(!save_journal_path(&dir).exists() && !save_done_path(&dir).exists());
        let _ = fs::remove_dir_all(&dir);
    }
}

