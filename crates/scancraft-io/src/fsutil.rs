//! File-system helpers shared by project files, bundles, working folders and locks: atomic
//! replace, free space, a sorted walk of a folder, time stamps and the host name.

use std::fs::{self, File, Metadata};
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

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
            let mut name = path.as_os_str().to_owned();
            name.push(".save");
            tmp_path(Path::new(&name))
        } else {
            tmp_path(path)
        };
        let w = BufWriter::with_capacity(1 << 20, OutFile(File::create(&tmp)?));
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
            let f = w.into_inner().map_err(|e| e.into_error())?;
            f.0.sync_all()?;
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
            rename_replace(&self.tmp, &self.path).map_err(IoError::from)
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
            // Not finished: as a failed write, the temporary file goes. The writer is dropped
            // first: a file still open cannot be removed on Windows.
            drop(self.w.take());
            let _ = fs::remove_file(&self.tmp);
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
/// every new file is in place. One that is not there, or cannot be deleted, is no error.
pub fn remove_after(path: &Path) {
    let waits = STAGED.with(|s| s.borrow_mut().as_mut().map(|set| set.unused.push(path.to_path_buf())).is_some());
    if !waits {
        remove_any(path);
    }
}

fn remove_any(path: &Path) {
    let removed = if path.is_dir() { fs::remove_dir_all(path) } else { fs::remove_file(path) };
    if let Err(e) = removed.or_else(|e| if e.kind() == io::ErrorKind::NotFound { Ok(()) } else { Err(e) }) {
        log::warn!("{} is no longer used and could not be deleted: {e}", path.display());
    }
}

/// Removes the temporary files a killed save left below `root`: `<file>.save.tmp` (written while a
/// set was assembled, [`all_or_nothing`]) and `<file>.old.tmp` (the replaced file kept beside its
/// place until the set completed). Only these ScanCraft names, only regular files below `root`
/// (links are neither followed nor removed), and only when this process holds the project's lock or
/// owns the working folder: a running save's temporary files must never be touched. Other `*.tmp`
/// files are not ScanCraft's save files and stay. Returns what was removed (for the log).
pub fn remove_stale_save_tmp(root: &Path) -> Vec<PathBuf> {
    let mut removed = Vec::new();
    let mut stack = vec![root.to_path_buf()];
    while let Some(dir) = stack.pop() {
        let Ok(entries) = fs::read_dir(&dir) else { continue };
        for entry in entries.flatten() {
            let Ok(kind) = entry.file_type() else { continue };
            if kind.is_dir() {
                stack.push(entry.path());
                continue;
            }
            // (file_type does not follow links: a link is neither walked nor removed.)
            if !kind.is_file() {
                continue;
            }
            let name = entry.file_name();
            let name = name.to_string_lossy();
            if name.ends_with(".save.tmp") || name.ends_with(".old.tmp") {
                if fs::remove_file(entry.path()).is_ok() {
                    removed.push(entry.path());
                }
            }
        }
    }
    removed
}

#[derive(Default)]
struct StagedSet {
    /// (temporary file, its place), in the order written.
    written: Vec<(PathBuf, PathBuf)>,
    unused: Vec<PathBuf>,
    /// Of `written`: those whose failure does not fail the save.
    optional: Vec<PathBuf>,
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
    // Within another set: part of that one.
    if STAGED.with(|s| s.borrow().is_some()) {
        return save();
    }
    /// Ends the set on every way out, also a panic: what was not renamed is deleted.
    struct Clear;
    impl Drop for Clear {
        fn drop(&mut self) {
            if let Some(set) = STAGED.with(|s| s.borrow_mut().take()) {
                for (tmp, _) in set.written {
                    let _ = fs::remove_file(tmp);
                }
            }
        }
    }
    STAGED.with(|s| *s.borrow_mut() = Some(StagedSet::default()));
    let clear = Clear;
    let out = save()?;
    let mut set = STAGED.with(|s| s.borrow_mut().take()).unwrap_or_default();
    drop(clear);
    // The last file that has to be put in place (a project file) needs no way back: once it is
    // there the set is complete. So it is always replaced in one step, whatever the file system.
    let last = set.written.iter().rposition(|(_, to)| !set.optional.contains(to));
    let mut replaced: Vec<(PathBuf, Before)> = Vec::new();
    for i in 0..set.written.len() {
        let (tmp, to) = &set.written[i];
        let put = match if last.is_some_and(|l| i < l) { keep_old(to) } else { Ok(Before::NotKept) } {
            Ok(before) => put_in_place(tmp, to).map_err(|e| (e, before.put_back(to, false).err())).map(|()| before),
            Err(e) => Err((e, None)),
        };
        match put {
            Ok(before) => replaced.push((to.clone(), before)),
            Err((e, None)) if set.optional.contains(to) => {
                log::warn!("{} not written: {e}", to.display());
                let _ = fs::remove_file(tmp);
            }
            Err((e, stuck)) => {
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
                return Err(why);
            }
        }
    }
    for (_, before) in &replaced {
        if let Before::Linked(old) | Before::Moved(old) = before {
            let _ = remove_waiting(old);
        }
    }
    for path in &set.unused {
        // (Not one that was written after all.)
        if !set.written.iter().any(|(_, to)| to == path) {
            remove_any(path);
        }
    }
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
    let mut name = to.as_os_str().to_owned();
    name.push(".old");
    let old = tmp_path(Path::new(&name));
    // (Left by a crash; the file in its place is newer.)
    let _ = fs::remove_file(&old);
    if !NO_LINKS.with(|n| n.get()) && fs::hard_link(to, &old).is_ok() {
        return Ok(Before::Linked(old));
    }
    rename_replace(to, &old)?;
    Ok(Before::Moved(old))
}

impl Before {
    /// Takes the file at `to` back to what it was; `replaced`: the new one is there already.
    fn put_back(&self, to: &Path, replaced: bool) -> io::Result<()> {
        match self {
            Before::New if replaced => remove_waiting(to),
            Before::Linked(old) if !replaced => remove_waiting(old),
            Before::Linked(old) | Before::Moved(old) => rename_replace(old, to),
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
    rename_replace(tmp, to)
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
        let room = FAIL_AFTER.with(|f| f.get());
        let Some(room) = room else { return self.0.write(buf) };
        if room == 0 && !buf.is_empty() {
            return Err(io::Error::new(io::ErrorKind::StorageFull, "No space left on device (test)"));
        }
        let n = self.0.write(&buf[..buf.len().min(room as usize)])?;
        FAIL_AFTER.with(|f| f.set(Some(room - n as u64)));
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.0.flush()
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

    /// The temporary files of a killed save are removed below the project folder: only ScanCraft's
    /// own names, only regular files, never through a link.
    #[test]
    fn killed_saves_temporary_files_are_removed_below_the_root_only() {
        let dir = std::env::temp_dir().join(format!("scancraft-fsutil-stale-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        for rel in ["keyframes.bin.save.tmp", "pass-1/views.bin.save.tmp", "pass-1/object.bin.old.tmp", "Part.scancraft.old.tmp"] {
            fs::write(dir.join(rel), b"half a file").unwrap();
        }
        // Not ScanCraft's temporary names: they stay.
        for rel in ["notes.tmp", "pass-1/keyframes.bin.save.tmp.txt", "pass-1/raw.bin.partial.tmp"] {
            fs::write(dir.join(rel), b"another program's file").unwrap();
        }
        let removed = remove_stale_save_tmp(&dir);
        assert_eq!(removed.len(), 4, "{removed:?}");
        for rel in ["keyframes.bin.save.tmp", "pass-1/views.bin.save.tmp", "pass-1/object.bin.old.tmp", "Part.scancraft.old.tmp"] {
            assert!(!dir.join(rel).exists(), "{rel} is gone");
        }
        for rel in ["notes.tmp", "pass-1/keyframes.bin.save.tmp.txt", "pass-1/raw.bin.partial.tmp"] {
            assert!(dir.join(rel).exists(), "{rel} is not ScanCraft's and stays");
        }
        // A link is neither followed nor removed, and nothing outside the root is touched.
        #[cfg(unix)]
        {
            let outside = dir.join("outside");
            fs::create_dir_all(&outside).unwrap();
            fs::write(outside.join("victim"), b"keep me").unwrap();
            std::os::unix::fs::symlink(outside.join("victim"), dir.join("link.save.tmp")).unwrap();
            std::os::unix::fs::symlink(&outside, dir.join("linked.save.tmp")).unwrap();
            let removed = remove_stale_save_tmp(&dir);
            assert!(removed.is_empty(), "{removed:?}");
            assert_eq!(fs::read(outside.join("victim")).unwrap(), b"keep me");
            assert!(dir.join("link.save.tmp").exists() && dir.join("linked.save.tmp").exists(), "the links stay");
        }
        // A root that is not there: nothing removed, no error.
        assert!(remove_stale_save_tmp(&dir.join("gone")).is_empty());
        let _ = fs::remove_dir_all(&dir);
    }
}
