//! File utilities: atomic writes, the project save ([`save`]), replacing and no-replace renames,
//! free space, a sorted walk of a folder, time stamps and the host name.
//!
//! A project save ([`save::save_set`]) writes the whole new set of files into a folder of its own
//! inside the project folder, records them in `commit.json`, and only then swaps them in with
//! replacing renames, the project file last. **A save that cannot finish goes back at once** — an
//! unfinished swap exists after a crash or a power loss, or when a running save could not put
//! its files back either; an open or a save that finds a
//! record either finishes it (every staged file there and whole) or puts it back (every old file
//! there), finishing preferred, and a save whose project file is verifiably in place is never put
//! back ([`save::settle_save_folders`]). Anything unresolvable is set aside as
//! `unfinished-save-<date>-<n>/`, which never blocks a later save. `atomic_write` of a single file
//! outside a save keeps its own temporary name, as before.

use std::fs::{self, File, Metadata};
use std::io::{self, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use sha2::{Digest, Sha256};

use crate::IoError;

pub mod save;

pub use save::{inspect_save_folders_read_only, is_save_folder_name, save_record_may_exist, save_set, settle_save_folders, ReadOnlySave, Settled, SET_ASIDE_PREFIX};

/// Writes `bytes` to `<path>.tmp`, flushes it to disk and renames it over `path`. An interrupted
/// or failed write leaves the previous `path` untouched (at worst a stray `.tmp` beside it).
/// Within a [`save::save_set`] the file is written into the save's own folder instead and put in
/// place when the set is swapped in.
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
    static FAIL_AFTER: std::cell::Cell<Option<u64>> = const { std::cell::Cell::new(None) };
    static BLOCKED: std::cell::RefCell<Option<PathBuf>> = const { std::cell::RefCell::new(None) };
    static BLOCKED_REMOVAL: std::cell::RefCell<Option<PathBuf>> = const { std::cell::RefCell::new(None) };
    static WRITTEN: std::cell::RefCell<Vec<(PathBuf, u64)>> = const { std::cell::RefCell::new(Vec::new()) };
    /// Test hook: fail once, `after` operation boundaries past the first armed hook's failure
    /// (the put-back after a first failure). Counted from the first hook's failure.
    static SECOND_AFTER: std::cell::Cell<Option<u64>> = const { std::cell::Cell::new(None) };
    static SECOND_COUNT: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    static FIRST_FIRED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Whether a file operation of a save on this thread failed with a full drive since the save
    /// started (save-core-2; cleared when a save starts). A save writes all its files on the one
    /// thread that runs it; the bundle's ZIP, written after it, reads its error's kind instead.
    static FULL_DRIVE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Clears the note of a full-drive failure: called when a save starts (save-core-2).
pub(crate) fn clear_full_drive() {
    FULL_DRIVE.with(|c| c.set(false));
}

/// Whether a file operation of this thread failed with a full drive since the last
/// [`clear_full_drive`] (save-core-2).
pub(crate) fn full_drive() -> bool {
    FULL_DRIVE.with(std::cell::Cell::get)
}

/// What a save that ran out of room says after the system's text (save-core-2), about the
/// `thing` ("project" or "bundle") it was writing into `dir`: how much is free on that drive and
/// what to do. With an `old` copy there, also why the save needed room for two and that the old
/// one is unchanged; a first save has no old one to speak of. `more` goes before the advice.
pub(crate) fn full_drive_text(dir: &Path, thing: &str, old: bool, more: &str) -> String {
    let free = free_text(dir);
    let what = if old {
        format!("a save writes the whole {thing} a second time before it replaces the old one, so it needs room for two copies, and {free}. The {thing} on disk is unchanged.")
    } else {
        format!("there is not enough room on it for the {thing}, and {free}. No {thing} was written.")
    };
    format!("The drive is full: {what}{more} Free some room on this drive or use Save As… on another drive.")
}

/// How much is free on the drive of `dir`, as a part of a sentence.
pub(crate) fn free_text(dir: &Path) -> String {
    free_space(dir).map_or_else(|_| "its free room could not be read".to_string(), |f| format!("{} is free there now", format_bytes(f)))
}

/// The key of a project folder in the per-root lock registry: the canonical path when it can be
/// resolved, so two spellings of one folder share a lock.
pub(crate) fn save_root_key(root: &Path) -> PathBuf {
    fs::canonicalize(root).unwrap_or_else(|_| std::path::absolute(root).unwrap_or_else(|_| root.to_path_buf()))
}

/// Arms the test hook of this thread: the `at`-th operation boundary after this call (0-based)
/// stops the process (`stop`, as a save killed at that point: no clean-up runs) or fails. Every
/// operation has a before and an after boundary. `None` disarms. Used by the interrupted-save
/// tests (`docs/reports/2026-12-26-save-memory.md`).
#[doc(hidden)]
pub fn arm_op_hook(at: Option<u64>, stop: bool) {
    OP_COUNT.with(|c| c.set(0));
    OP_HOOK.with(|h| h.set(at.map(|at| (at, if stop { OpHook::Stop } else { OpHook::Fail }))));
    SECOND_AFTER.with(|h| h.set(None));
    SECOND_COUNT.with(|c| c.set(0));
    FIRST_FIRED.with(|f| f.set(false));
}

/// Arms a second, one-shot failure `after` operation boundaries past the first armed hook's
/// failure (without resetting the count): the put-back after a first failure. `None` disarms.
#[doc(hidden)]
pub fn arm_second_op_hook(after: Option<u64>) {
    SECOND_AFTER.with(|h| h.set(after));
    SECOND_COUNT.with(|c| c.set(0));
}

/// Counts one operation boundary; at the armed one, stops the process or fails the operation.
pub(crate) fn op_hook() -> io::Result<()> {
    let n = OP_COUNT.with(|c| {
        let n = c.get();
        c.set(n + 1);
        n
    });
    // The second hook: a one-shot failure a number of boundaries past the first hook's failure.
    if FIRST_FIRED.with(|f| f.get()) {
        if let Some(after) = SECOND_AFTER.with(|h| h.get()) {
            let count = SECOND_COUNT.with(|cell| {
                let n = cell.get() + 1;
                cell.set(n);
                n
            });
            if count >= after {
                SECOND_AFTER.with(|h| h.set(None));
                return Err(op_hook_error());
            }
        }
    }
    let Some((at, kind)) = OP_HOOK.with(|h| h.get()) else { return Ok(()) };
    if n != at {
        return Ok(());
    }
    match kind {
        OpHook::Stop => std::process::exit(86),
        OpHook::Fail => {
            FIRST_FIRED.with(|f| f.set(true));
            Err(op_hook_error())
        }
    }
}

/// The error of an injected failure, distinguished from a real operation error by its text.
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

/// Runs the after boundary of an operation, whether it succeeded or failed. If the operation
/// succeeded but this boundary fails, the caller sees an error although the bytes are on disk —
/// exactly the ambiguous result a network drive can give.
pub(crate) fn after_op<T>(result: io::Result<T>) -> io::Result<T> {
    let after = op_hook();
    match result {
        Ok(value) => after.map(|()| value),
        Err(e) => {
            // Every file operation of a save comes through here (save-core-2).
            if e.kind() == io::ErrorKind::StorageFull {
                FULL_DRIVE.with(|c| c.set(true));
            }
            Err(e)
        }
    }
}

/// How many file operations the hook has counted on this thread since it was armed (tests).
#[doc(hidden)]
pub fn op_count() -> u64 {
    OP_COUNT.with(|c| c.get())
}

/// A file written through a temporary file and renamed over `path` when finished: [`atomic_write_with`],
/// but the writer stays open between writes, so a large file can be streamed in pieces (a save writes
/// its keyframes one record at a time instead of copying them all first). Outside a save the
/// temporary file is `<path>.tmp`, renamed over `path` at [`AtomicFile::finish`]. Within a
/// [`save::save_set`] the file is created in the save's own folder under its relative path and
/// registered there; the swap puts it in place. Dropping it unfinished removes the temporary
/// file, as a failed write does.
pub struct AtomicFile {
    tmp: PathBuf,
    path: PathBuf,
    w: Option<BufWriter<OutFile>>,
    staged: bool,
}

impl AtomicFile {
    /// Creates the temporary file: beside `path` outside a save, in the save's own folder within
    /// one (parents created there; `create_new`, so a save never truncates a file that is already
    /// there — its own folder is fresh, so a collision means the save wrote the path twice).
    pub fn create(path: &Path) -> Result<Self, IoError> {
        match save::staged_destination(path) {
            Some(Ok(staged)) => {
                if let Some(parent) = staged.parent() {
                    op_hook()?;
                    after_op(fs::create_dir_all(parent))?;
                }
                op_hook()?;
                let file = after_op(fs::OpenOptions::new().write(true).create_new(true).open(&staged))?;
                Ok(Self { tmp: staged, path: path.to_path_buf(), w: Some(BufWriter::with_capacity(1 << 20, OutFile(file, Some(Sha256::new())))), staged: true })
            }
            Some(Err(e)) => Err(e),
            None => {
                let tmp = tmp_path(path);
                op_hook()?;
                let file = after_op(File::create(&tmp))?;
                Ok(Self { tmp, path: path.to_path_buf(), w: Some(BufWriter::with_capacity(1 << 20, OutFile(file, None))), staged: false })
            }
        }
    }

    /// The writer to put the file's content into.
    pub fn writer(&mut self) -> &mut BufWriter<OutFile> {
        self.w.as_mut().expect("an AtomicFile's writer is taken only by finish")
    }

    /// Flushes the file to disk and puts it in place (within a [`save::save_set`]: registers it in
    /// the save's own folder, renamed when the set is swapped in). An error removes the temporary
    /// file.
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
            let len = after_op(f.0.metadata())?.len();
            if FAIL_AFTER.with(|l| l.get()).is_some() {
                WRITTEN.with(|w| w.borrow_mut().push((self.path.clone(), len)));
            }
            // Finding E (run 5): the hash of what was written goes to the record with the file.
            let sha = f.1.take().map(hex_digest);
            drop(f);
            if self.staged {
                save::register_written(&self.path, len, sha);
                return Ok(());
            }
            op_hook()?;
            after_op(rename_replace(&self.tmp, &self.path)).map_err(IoError::from)
        })();
        if result.is_err() {
            let _ = fs::remove_file(&self.tmp);
        }
        result
    }
}

impl Drop for AtomicFile {
    fn drop(&mut self) {
        if self.w.is_some() {
            // Not finished: as a failed write, the temporary file goes. Discard the userspace
            // buffer without flushing it: after an ambiguous write error a Drop flush could
            // append the same bytes again. The file itself is dropped first on Windows.
            if let Some(w) = self.w.take() {
                let (_file, _buffer) = w.into_parts();
            }
            let _ = fs::remove_file(&self.tmp);
        }
    }
}

/// [`atomic_write`] of a file the save can do without: within a [`save::save_set`] a failure to
/// put it in place is logged and does not fail the save.
pub fn atomic_write_optional(path: &Path, bytes: &[u8]) -> Result<(), IoError> {
    atomic_write(path, bytes)?;
    save::mark_optional(path);
    Ok(())
}

/// Whether the running [`save::save_set`] has written `path` (it is staged, not in its place yet).
pub fn is_written(path: &Path) -> bool {
    save::is_written(path)
}

/// Creates the folder a file at `path` is written into. Within a [`save::save_set`]: nothing — the
/// save's own folder gets the parents when the file is created there and when it is swapped in,
/// so the project itself is not touched before the swap. Outside: the parent of `path`.
pub fn ensure_parent(path: &Path) -> Result<(), IoError> {
    if save::in_save() {
        return Ok(());
    }
    if let Some(parent) = path.parent() {
        op_hook()?;
        after_op(fs::create_dir_all(parent))?;
    }
    Ok(())
}

/// Deletes a file that a save no longer needs; within a [`save::save_set`] only once every new
/// file is in place (it is recorded and removed after the swap). One that is not there, or cannot
/// be deleted, is no error. A save never recursively removes a directory: its caller names the
/// individual files it owns, so a nested project and the user's own folders stay untouched.
pub fn remove_after(path: &Path) {
    if save::in_save() {
        if fs::symlink_metadata(path).is_ok_and(|m| m.is_dir()) {
            log::warn!("{} is a directory; a save leaves it and names its own files individually", path.display());
            return;
        }
        save::register_removal(path);
        return;
    }
    remove_any(path);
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

fn hex_digest(sha: Sha256) -> String {
    sha.finalize().iter().map(|b| format!("{b:02x}")).collect()
}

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
    Ok(hex_digest(sha))
}

/// A `/`-separated relative path.
pub fn rel_string(path: &Path) -> String {
    path.components().map(|c| c.as_os_str().to_string_lossy()).collect::<Vec<_>>().join("/")
}

/// The wide (verbatim) form of a path for the Windows API: absolute, normalised, and prefixed
/// with `\\?\` (UNC paths as `\\?\UNC\...`), so paths over 260 characters work (F9). Already
/// verbatim paths (`\\?\`, `\\.\`) pass through unchanged.
#[cfg(windows)]
fn verbatim_wide(path: &Path) -> io::Result<Vec<u16>> {
    use std::os::windows::ffi::OsStrExt;
    let absolute = absolutize(path)?;
    let wide: Vec<u16> = absolute.as_os_str().encode_wide().collect();
    if wide.iter().any(|&c| c == 0) {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("{} contains a NUL byte", path.display())));
    }
    let mut wide = to_verbatim_wide(&wide);
    wide.push(0);
    Ok(wide)
}

/// Makes `path` absolute (against the current directory) and removes `.` and `..` textually: the
/// `\\?\` form does not resolve them itself.
#[cfg(windows)]
fn absolutize(path: &Path) -> io::Result<PathBuf> {
    use std::path::Component;
    let joined = if path.is_absolute() { path.to_path_buf() } else { std::env::current_dir()?.join(path) };
    let mut out = PathBuf::new();
    for c in joined.components() {
        match c {
            Component::CurDir => {}
            Component::ParentDir => {
                out.pop();
            }
            other => out.push(other.as_os_str()),
        }
    }
    Ok(out)
}

/// The `\\?\` prefix added to an absolute wide path (no trailing NUL): already-verbatim paths
/// pass through, a UNC path (`\\server\share`) becomes `\\?\UNC\server\share`. Works on the wide
/// characters alone, so it is testable off Windows.
#[cfg(any(windows, test))]
fn to_verbatim_wide(wide: &[u16]) -> Vec<u16> {
    const BS: u16 = b'\\' as u16;
    let q = b'?' as u16;
    let dot = b'.' as u16;
    if wide.len() >= 4 && wide[0] == BS && wide[1] == BS && (wide[2] == q || wide[2] == dot) && wide[3] == BS {
        return wide.to_vec();
    }
    let unc = wide.len() >= 2 && wide[0] == BS && wide[1] == BS;
    let mut out = Vec::with_capacity(wide.len() + 8);
    out.extend_from_slice(&[BS, BS, q, BS]);
    if unc {
        out.extend_from_slice(&[b'U' as u16, b'N' as u16, b'C' as u16, BS]);
        out.extend_from_slice(&wide[2..]);
    } else {
        out.extend_from_slice(wide);
    }
    out
}

/// A no-replace rename: fails rather than replacing an existing destination. Linux has an atomic
/// no-replace rename; Windows' `MoveFileExW` without `MOVEFILE_REPLACE_EXISTING` has the same
/// guarantee (`fs::rename` explicitly replaces, so it must not be used here). On other platforms
/// fail closed: a check followed by Unix `rename` would have a destructive race.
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
/// of its `pass-<n>/` folders. Nothing else is ever touched by a save, so another project in a
/// subfolder and the user's own similarly named files stay untouched.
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

/// Whether a save of this thread may not touch `path` because a test holds it open as another
/// program would on Windows: [`block_replacing`] (no replace, no rename of it) or
/// [`block_removals`] (no removal). The save's own renames ask this before every move.
pub(crate) fn held_by_test(path: &Path) -> bool {
    BLOCKED.with(|b| b.borrow().as_deref() == Some(path)) || BLOCKED_REMOVAL.with(|b| b.borrow().as_deref() == Some(path))
}

/// `fs::remove_file`, retried for a moment on Windows when another program briefly holds the
/// file open (the same errors [`rename_replace`] waits on).
pub(crate) fn remove_waiting(path: &Path) -> io::Result<()> {
    if BLOCKED_REMOVAL.with(|b| b.borrow().as_deref() == Some(path)) {
        return Err(io::Error::new(io::ErrorKind::PermissionDenied, "used by another program (test)"));
    }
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

/// For tests of saving: the file `path` cannot be replaced by a save of this thread, as one that
/// another program holds open on Windows (`None`: every file can).
#[doc(hidden)]
pub fn block_replacing(path: Option<&Path>) {
    BLOCKED.with(|b| *b.borrow_mut() = path.map(Path::to_path_buf));
}

/// For tests of saving: the file `path` cannot be removed by a save of this thread, as one that
/// another program holds open on Windows (`None`: every file can be removed).
#[doc(hidden)]
pub fn block_removals(path: Option<&Path>) {
    BLOCKED_REMOVAL.with(|b| *b.borrow_mut() = path.map(Path::to_path_buf));
}

/// One write to `file`, under the full-drive test hook of [`fail_writes_after`].
fn write_to_drive(file: &mut File, buf: &[u8]) -> io::Result<usize> {
    match FAIL_AFTER.with(|f| f.get()) {
        None => file.write(buf),
        Some(0) if !buf.is_empty() => Err(io::Error::new(io::ErrorKind::StorageFull, "No space left on device (test)")),
        Some(room) => {
            let n = file.write(&buf[..buf.len().min(room as usize)])?;
            FAIL_AFTER.with(|f| f.set(Some(room - n as u64)));
            Ok(n)
        }
    }
}

/// The file a bundle's ZIP is written into: a plain file that the full-drive test hook reaches
/// too. (Not an [`OutFile`]: the ZIP writer seeks.)
pub(crate) struct ZipFile(pub(crate) File);

impl Write for ZipFile {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        write_to_drive(&mut self.0, buf)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.0.flush()
    }
}

impl io::Seek for ZipFile {
    fn seek(&mut self, pos: io::SeekFrom) -> io::Result<u64> {
        self.0.seek(pos)
    }
}

/// The file [`atomic_write_with`] writes to. Within a save it also hashes what it writes
/// (finding E, run 5), so the save's record does not read the staged file back.
pub struct OutFile(File, Option<Sha256>);

impl Write for OutFile {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        op_hook()?;
        let result = write_to_drive(&mut self.0, buf);
        // Only the bytes that reached the file are hashed.
        let n = after_op(result)?;
        if let Some(sha) = &mut self.1 {
            sha.update(&buf[..n]);
        }
        Ok(n)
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
/// itself) and 33 (lock violation).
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
    use windows_sys::Win32::Storage::FileSystem::GetDiskFreeSpaceExW;
    let wide = verbatim_wide(path)?;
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
        for bad in ["", "/etc/passwd", "../x", "a/../b", "a//b", "C:/x", "a\\\\b", "./a", "a/"] {
            assert!(!is_safe_relative(bad), "{bad}");
        }
        assert_eq!(format_bytes(1_400_000_000), "1.4 GB");
        assert!(free_space(&std::env::temp_dir().join("does/not/exist")).unwrap() > 0);
    }

    /// F9: paths over 260 characters. The hand-made Windows calls (`MoveFileExW`,
    /// `GetDiskFreeSpaceExW`) go through `verbatim_wide`, which puts the `\\?\` form in front
    /// (UNC as `\\?\UNC\`); the `std::fs` calls do that themselves. The unit test pins the
    /// conversion; the round trip walks a path longer than 260 characters through both renames
    /// and the free-space call.
    #[test]
    fn windows_paths_over_260_characters_use_the_verbatim_form() {
        let wide = |s: &str| s.encode_utf16().collect::<Vec<u16>>();
        let back = |w: &[u16]| String::from_utf16(w).unwrap();
        assert_eq!(back(&to_verbatim_wide(&wide(r"C:\a\b"))), r"\\?\C:\a\b");
        assert_eq!(back(&to_verbatim_wide(&wide(r"\\server\share\x"))), r"\\?\UNC\server\share\x");
        assert_eq!(back(&to_verbatim_wide(&wide(r"\\?\C:\already"))), r"\\?\C:\already");
        assert_eq!(back(&to_verbatim_wide(&wide(r"\\?\UNC\server\share"))), r"\\?\UNC\server\share");

        let root = std::env::temp_dir().join(format!("scancraft-long-path-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let mut deep = root.clone();
        for i in 0..12 {
            deep = deep.join(format!("directory-{i:02}-abcdefghijklmnopqrstuvwxyz"));
        }
        fs::create_dir_all(&deep).unwrap();
        let from = deep.join("raw.bin");
        let to = deep.join("moved.bin");
        fs::write(&from, b"recording").unwrap();
        assert!(from.to_string_lossy().len() > 260, "the path is really long: {}", from.display());
        rename_noreplace(&from, &to).unwrap();
        assert_eq!(fs::read(&to).unwrap(), b"recording");
        rename_replace(&to, &from).unwrap();
        assert_eq!(fs::read(&from).unwrap(), b"recording");
        assert!(free_space(&deep).unwrap() > 0);
        let _ = fs::remove_dir_all(&root);
    }

    /// A file streamed in pieces ([`AtomicFile`]) is put in place exactly as [`atomic_write`]
    /// puts one, outside a save and within one.
    #[test]
    fn a_streamed_file_is_written_like_a_written_one() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-stream-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("a"), b"old a").unwrap();
        // Outside a save: in place when finished, byte for byte what atomic_write writes.
        let streamed = dir.join("s");
        let written = dir.join("w");
        let mut f = AtomicFile::create(&streamed).unwrap();
        f.writer().write_all(b"new ").unwrap();
        f.writer().write_all(b"a").unwrap();
        f.finish().unwrap();
        atomic_write(&written, b"new a").unwrap();
        assert_eq!(fs::read(&streamed).unwrap(), fs::read(&written).unwrap());
        assert!(!tmp_path(&streamed).exists(), "no temporary file is left");
        // Within a save: the old file stays until the whole set is swapped in.
        save_set(&dir, || Ok("Part.scancraft".to_string()), || {
            let mut f = AtomicFile::create(&dir.join("a")).map_err(|e| e.to_string())?;
            f.writer().write_all(b"new ").map_err(|e| e.to_string())?;
            f.writer().write_all(b"a").map_err(|e| e.to_string())?;
            f.finish().map_err(|e| e.to_string())?;
            atomic_write(&dir.join("Part.scancraft"), b"new project").map_err(|e| e.to_string())?;
            assert_eq!(fs::read(dir.join("a")).unwrap(), b"old a", "nothing is replaced before the swap");
            Ok(())
        })
        .expect("the save completes");
        assert_eq!(fs::read(dir.join("a")).unwrap(), b"new a");
        assert_eq!(fs::read(dir.join("Part.scancraft")).unwrap(), b"new project");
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
}
