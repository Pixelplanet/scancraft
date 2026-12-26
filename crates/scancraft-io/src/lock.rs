//! Lock files, so two ScanCraft instances (on one PC, or on two PCs through a shared folder) never
//! save over each other's project (`docs/open-issues.md` 4.1).
//!
//! ```text
//! <project>/.scancraft.lock     a project folder (form A) is open
//! <bundle>.scancraftz.lock      a bundle (form B) is open
//! ```
//!
//! A lock is a small JSON file naming its owner: process id, host, the process's start time and
//! when the lock was taken. It is created with `create_new`, so of two instances racing for it
//! only one wins. A lock whose owner is gone (same host, process no longer running, or the
//! process id now belongs to a later process) is stale and taken over; a live one is refused with
//! who holds it ([`IoError::Locked`]). A lock from another host cannot be checked and counts as
//! live; [`LockFile::take_over_from`] breaks it once the user confirmed (only from the holder the
//! user was shown, never from a process running on this computer, including a ScanCraft that cannot
//! be looked at, such as another Windows user's: [`Liveness::Unverifiable`]). A process id that
//! cannot be opened is looked up by name instead ([`ProcessProbe`]): a lock left by a crash whose
//! id a service or another program has taken since is stale. A taken-over lock remembers
//! whose it was ([`LockFile::replaced`]) so the app can say so. The lock is removed when its
//! [`LockFile`] is dropped (only if it is still ours).

use std::collections::HashMap;
use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};

use serde::{Deserialize, Serialize};

use crate::fsutil;
use crate::IoError;

/// The lock file inside a project folder.
pub const FOLDER_LOCK_FILE: &str = ".scancraft.lock";

/// A lock that cannot be read and is younger than this may be one being written right now.
const UNREADABLE_GRACE_SECS: u64 = 10;

/// Roots whose project lock this process holds (refcounted, canonicalized like the per-root save
/// locks). A save always runs under the project's lock, so a settle that knows the lock is held
/// treats a save record of another host as ended ([`project_lock_held`]); a working folder marks
/// itself while it holds its bundle's lock.
static HELD_ROOTS: OnceLock<Mutex<HashMap<PathBuf, usize>>> = OnceLock::new();

fn held_roots() -> &'static Mutex<HashMap<PathBuf, usize>> {
    HELD_ROOTS.get_or_init(|| Mutex::new(HashMap::new()))
}

/// Marks `root` as a project this process holds the lock for (refcounted; pair with
/// [`unmark_lock_held`]).
pub fn mark_lock_held(root: &Path) {
    let mut map = held_roots().lock().unwrap_or_else(|e| e.into_inner());
    *map.entry(fsutil::save_root_key(root)).or_insert(0) += 1;
}

/// Removes one mark of [`mark_lock_held`].
pub fn unmark_lock_held(root: &Path) {
    let mut map = held_roots().lock().unwrap_or_else(|e| e.into_inner());
    if let Some(n) = map.get_mut(&fsutil::save_root_key(root)) {
        *n -= 1;
        if *n == 0 {
            map.remove(&fsutil::save_root_key(root));
        }
    }
}

/// Whether this process holds the project lock for `root` (see [`mark_lock_held`]).
pub fn project_lock_held(root: &Path) -> bool {
    held_roots().lock().unwrap_or_else(|e| e.into_inner()).get(&fsutil::save_root_key(root)).is_some_and(|n| *n > 0)
}

/// Who holds a lock or a working folder.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Owner {
    #[serde(default)]
    pub app: String,
    pub pid: u32,
    pub host: String,
    /// Start of the owning process (ms since 1970), to tell a reused process id from the owner.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub process_started_ms: Option<u64>,
    /// When the lock was taken (s since 1970).
    pub since: u64,
    /// Distinguishes two locks of one process, so a lock is only ever removed by its taker.
    #[serde(default)]
    pub token: String,
}

/// Whether an owner is still running.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Liveness {
    Alive,
    Dead,
    /// On another host: cannot be checked from here.
    Unknown,
    /// On this computer, a ScanCraft process with the owner's id runs, but it cannot be looked at
    /// (another Windows user's ScanCraft: access denied), so a reused process id cannot be ruled
    /// out. Never taken over (it may well be the owner), never counted as ended: the lock stays
    /// until that process ends or its lock file is deleted by hand. A process of another program
    /// under that id is [`Liveness::Dead`] (the id was reused).
    Unverifiable,
}

impl Owner {
    /// Whether the user may be offered to take a lock of this owner over: it is on another
    /// computer (which cannot be checked from here). An owner on this computer is running or
    /// cannot be looked at (never taken over: two instances on one PC would both save) or ended
    /// (its lock is taken over without asking, see [`LockFile::acquire`]).
    pub fn may_be_taken_over(&self) -> bool {
        self.on_another_host()
    }

    /// Whether opening a project this owner holds shows the lock question (Open Read-Only /
    /// Cancel, and Take Over where [`Owner::may_be_taken_over`]): the holder is on another
    /// computer or a ScanCraft on this one that cannot be looked at. A holder that is running and
    /// readable (an instance that is really there) is refused without a question, an ended one
    /// is taken over without.
    pub fn lock_question_applies(&self) -> bool {
        self.on_another_host() || self.liveness() == Liveness::Unverifiable
    }

    /// Whether the owner runs on another computer.
    pub fn on_another_host(&self) -> bool {
        !self.host.eq_ignore_ascii_case(&fsutil::host_name())
    }

    /// This process, now.
    pub fn this_process() -> Owner {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let pid = std::process::id();
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        Owner {
            app: format!("ScanCraft {}", env!("CARGO_PKG_VERSION")),
            pid,
            host: fsutil::host_name(),
            process_started_ms: process_started_ms(pid),
            since: fsutil::unix_now(),
            token: format!("{pid:x}-{:x}-{n:x}", fsutil::system_ns(std::time::SystemTime::now())),
        }
    }

    /// Whether the owner is this very process.
    pub fn is_this_process(&self) -> bool {
        self.pid == std::process::id() && self.host.eq_ignore_ascii_case(&fsutil::host_name()) && same_start(self.process_started_ms, process_started_ms(self.pid))
    }

    pub fn liveness(&self) -> Liveness {
        self.liveness_with(&current_probe)
    }

    /// [`Owner::liveness`] with the process looked at by `probe` (what is known about a process
    /// id on this computer): the decision is [`liveness_from`], so every case can be driven
    /// without a real foreign process.
    pub fn liveness_with(&self, probe: &dyn Fn(u32) -> ProcessProbe) -> Liveness {
        if self.on_another_host() {
            return Liveness::Unknown;
        }
        liveness_from(&probe(self.pid), self.process_started_ms, &scancraft_exe_names())
    }

    /// "ScanCraft 0.2.0 (process 1234 on PC-2, since 2026-11-26 10:15 UTC)".
    pub fn describe(&self) -> String {
        let app = if self.app.is_empty() { "ScanCraft" } else { &self.app };
        format!("{app} (process {} on {}, since {})", self.pid, self.host, fsutil::format_utc(self.since))
    }
}

fn same_start(recorded: Option<u64>, now: Option<u64>) -> bool {
    match (recorded, now) {
        (Some(a), Some(b)) => a.abs_diff(b) <= 1000,
        _ => true,
    }
}

/// What the system tells about a process id on this computer.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ProcessProbe {
    /// A process with this id exists (also one that could not be opened).
    pub alive: bool,
    /// Its start time (ms since 1970); `None` when it cannot be read (no right to open it).
    pub started_ms: Option<u64>,
    /// The file name of its program (`scancraft.exe`), where the system tells it without a right
    /// to open the process (Windows: the process snapshot).
    pub exe_name: Option<String>,
}

impl ProcessProbe {
    pub fn gone() -> ProcessProbe {
        ProcessProbe::default()
    }

    /// A readable process.
    pub fn readable(started_ms: Option<u64>) -> ProcessProbe {
        ProcessProbe { alive: true, started_ms, exe_name: None }
    }

    /// A process that cannot be opened, found by name.
    pub fn unreadable(exe_name: Option<&str>) -> ProcessProbe {
        ProcessProbe { alive: true, started_ms: None, exe_name: exe_name.map(str::to_string) }
    }
}

/// File names a ScanCraft program can have: `scancraft.exe` and the running program's own name
/// (a renamed build).
pub fn scancraft_exe_names() -> Vec<String> {
    let mut names = vec!["scancraft.exe".to_string(), "scancraft".to_string()];
    if let Some(own) = std::env::current_exe().ok().and_then(|p| p.file_name().map(|n| n.to_string_lossy().to_string())) {
        names.push(own);
    }
    names
}

/// The decision, from what was probed: whether the process with the owner's id is the owner.
/// `recorded` is the start time the lock names, `scancraft` the program names that count as
/// ScanCraft (compared without case).
pub fn liveness_from(probe: &ProcessProbe, recorded: Option<u64>, scancraft: &[String]) -> Liveness {
    if !probe.alive {
        return Liveness::Dead;
    }
    match (recorded, probe.started_ms) {
        // A running process with the owner's id that started at another time is a later
        // process that got the id after the owner ended.
        (Some(a), Some(b)) if a.abs_diff(b) > 1000 => return Liveness::Dead,
        (Some(_), Some(_)) => return Liveness::Alive,
        _ => {}
    }
    // The start time cannot be compared (the process cannot be opened, or the lock names none):
    // the program name still tells a process of another program (a service that got the id after
    // a crash and a reboot) from a ScanCraft.
    if let Some(name) = &probe.exe_name {
        if !scancraft.iter().any(|n| n.eq_ignore_ascii_case(name)) {
            return Liveness::Dead;
        }
    }
    match (recorded, probe.started_ms) {
        // A recorded start time that can no longer be read (another user's ScanCraft, or a
        // process whose program cannot be named): we cannot tell whether the id was reused: not
        // "ended", and no Take Over.
        (Some(_), None) => Liveness::Unverifiable,
        _ => Liveness::Alive,
    }
}

/// A held lock; removed on drop.
#[derive(Debug)]
pub struct LockFile {
    path: PathBuf,
    owner: Owner,
    /// The holder whose lock this one replaced: a stale lock of an ended process taken over by
    /// [`LockFile::acquire`], or another holder broken by [`LockFile::take_over_from`].
    replaced: Option<Box<Owner>>,
}

impl LockFile {
    /// The lock of a project folder (or of the folder of a `.scancraft` file) or of a bundle (any
    /// other file, existing or not: `<file>.lock` beside it).
    pub fn path_for(project: &Path) -> PathBuf {
        let is_bundle = crate::project::has_extension(project, crate::project::BUNDLE_EXTENSION);
        let is_project_file = crate::project::has_extension(project, crate::project::PROJECT_EXTENSION) && !project.is_dir();
        if is_project_file {
            project.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new(".")).join(FOLDER_LOCK_FILE)
        } else if is_bundle || project.is_file() {
            let mut name = project.file_name().map(|n| n.to_os_string()).unwrap_or_default();
            name.push(".lock");
            project.with_file_name(name)
        } else {
            project.join(FOLDER_LOCK_FILE)
        }
    }

    /// Locks a project folder, a `.scancraft` file's folder or a bundle ([`LockFile::path_for`]).
    pub fn lock_project(project: &Path) -> Result<LockFile, IoError> {
        LockFile::acquire(&LockFile::path_for(project))
    }

    /// Takes the lock at `path`: creates it, or takes over a stale one. A live lock (also one of
    /// this process: the project is already open here) is refused with [`IoError::Locked`].
    pub fn acquire(path: &Path) -> Result<LockFile, IoError> {
        let mut replaced = None;
        for _ in 0..4 {
            match LockFile::create(path) {
                Ok(mut lock) => {
                    lock.replaced = replaced;
                    return Ok(lock);
                }
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => {}
                Err(e) => return Err(e.into()),
            }
            match read_holder(path) {
                Holder::Gone => continue,
                Holder::Owner(owner) if owner.liveness() == Liveness::Dead => {
                    log::info!("taking over the stale lock {} of {}", path.display(), owner.describe());
                    break_lock(path)?;
                    replaced = Some(Box::new(owner));
                }
                Holder::Unreadable { age_secs } if age_secs > UNREADABLE_GRACE_SECS => {
                    log::warn!("taking over the unreadable lock {}", path.display());
                    break_lock(path)?;
                }
                Holder::Owner(owner) => return Err(IoError::Locked { path: path.to_path_buf(), owner: Some(Box::new(owner)) }),
                Holder::Unreadable { .. } => return Err(IoError::Locked { path: path.to_path_buf(), owner: None }),
            }
        }
        Err(IoError::Locked { path: path.to_path_buf(), owner: holder(path).map(Box::new) })
    }

    /// Takes the lock whoever holds it (after the user confirmed that the other holder, for
    /// example on another PC, is not really using the project).
    pub fn take_over(path: &Path) -> Result<LockFile, IoError> {
        if path.exists() {
            break_lock(path)?;
        }
        LockFile::acquire(path)
    }

    /// Takes the lock from `expected`, the holder the user was shown and agreed to take it from.
    /// Refused ([`IoError::Locked`] naming the holder now) when another one holds it by now, and
    /// always for a live process on this computer (a ScanCraft that is running: never broken).
    /// A lock that is free by now is simply taken.
    pub fn take_over_from(path: &Path, expected: &Owner) -> Result<LockFile, IoError> {
        match read_holder(path) {
            Holder::Gone => {}
            Holder::Owner(now) if now.token == expected.token && now.pid == expected.pid && now.host == expected.host => {
                if now.is_this_process() || matches!(now.liveness(), Liveness::Alive | Liveness::Unverifiable) {
                    return Err(IoError::Locked { path: path.to_path_buf(), owner: Some(Box::new(now)) });
                }
                log::warn!("taking over the lock {} of {} (confirmed by the user)", path.display(), now.describe());
                break_lock(path)?;
            }
            Holder::Owner(now) => return Err(IoError::Locked { path: path.to_path_buf(), owner: Some(Box::new(now)) }),
            Holder::Unreadable { .. } => return Err(IoError::Locked { path: path.to_path_buf(), owner: None }),
        }
        let mut lock = LockFile::acquire(path)?;
        lock.replaced.get_or_insert_with(|| Box::new(expected.clone()));
        Ok(lock)
    }

    fn create(path: &Path) -> io::Result<LockFile> {
        let owner = Owner::this_process();
        let mut f = OpenOptions::new().write(true).create_new(true).open(path)?;
        let json = serde_json::to_vec_pretty(&owner).map_err(io::Error::other)?;
        let written = f.write_all(&json).and_then(|_| f.sync_all());
        if let Err(e) = written {
            drop(f);
            let _ = fs::remove_file(path);
            return Err(e);
        }
        mark_lock_held(&locked_target(path));
        Ok(LockFile { path: path.to_path_buf(), owner, replaced: None })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn owner(&self) -> &Owner {
        &self.owner
    }

    /// Whose lock this one replaced, if it replaced one (see the field): the app says so, a
    /// lock is never taken from someone silently.
    pub fn replaced(&self) -> Option<&Owner> {
        self.replaced.as_deref()
    }

    /// Whether the file on disk still names this lock (someone may have broken it).
    pub fn is_held(&self) -> bool {
        matches!(read_holder(&self.path), Holder::Owner(o) if o.token == self.owner.token)
    }

    /// Releases the lock now (the same as dropping it).
    pub fn release(self) {}
}

impl Drop for LockFile {
    fn drop(&mut self) {
        unmark_lock_held(&locked_target(&self.path));
        if self.is_held() {
            let _ = fs::remove_file(&self.path);
        }
    }
}

/// What a lock file locks: the project folder or the bundle.
pub fn locked_target(lock: &Path) -> PathBuf {
    match lock.file_name().and_then(|n| n.to_str()) {
        Some(FOLDER_LOCK_FILE) => lock.parent().map(Path::to_path_buf).unwrap_or_default(),
        Some(name) if name.ends_with(".lock") => lock.with_file_name(&name[..name.len() - 5]),
        _ => lock.to_path_buf(),
    }
}

/// Who holds the lock at `path`, if anyone (and the lock can be read).
pub fn holder(path: &Path) -> Option<Owner> {
    match read_holder(path) {
        Holder::Owner(o) => Some(o),
        _ => None,
    }
}

/// `Err(Locked)` when a live process other than this one holds the lock at `path`.
pub fn check_not_held_by_other(path: &Path) -> Result<(), IoError> {
    match read_holder(path) {
        Holder::Owner(o) if !o.is_this_process() && o.liveness() != Liveness::Dead => Err(IoError::Locked { path: path.to_path_buf(), owner: Some(Box::new(o)) }),
        _ => Ok(()),
    }
}

pub(crate) enum Holder {
    Gone,
    Owner(Owner),
    Unreadable { age_secs: u64 },
}

pub(crate) fn read_holder(path: &Path) -> Holder {
    let text = match fs::read(path) {
        Ok(t) => t,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Holder::Gone,
        Err(_) => return Holder::Unreadable { age_secs: 0 },
    };
    match serde_json::from_slice::<Owner>(&text) {
        Ok(o) => Holder::Owner(o),
        Err(_) => {
            let age = fs::metadata(path).and_then(|m| m.modified()).ok().and_then(|t| t.elapsed().ok()).map_or(0, |d| d.as_secs());
            Holder::Unreadable { age_secs: age }
        }
    }
}

/// Removes a lock file without racing another taker: it is first renamed to a unique name (only
/// one rename of the same file can succeed), then deleted.
fn break_lock(path: &Path) -> Result<(), IoError> {
    let mut name = path.file_name().map(|n| n.to_os_string()).unwrap_or_default();
    name.push(format!(".stale-{}", Owner::this_process().token));
    let aside = path.with_file_name(name);
    match fs::rename(path, &aside) {
        Ok(()) => {
            let _ = fs::remove_file(&aside);
            Ok(())
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
    }
}

std::thread_local! {
    static PROBE_OVERRIDE: std::cell::RefCell<Option<std::rc::Rc<dyn Fn(u32) -> ProcessProbe>>> = const { std::cell::RefCell::new(None) };
}

/// The probe in use: the system's, or the one [`override_probe`] put in place on this thread.
fn current_probe(pid: u32) -> ProcessProbe {
    match PROBE_OVERRIDE.with(|p| p.borrow().clone()) {
        Some(probe) => probe(pid),
        None => probe_process(pid),
    }
}

/// Puts `probe` in the place of the system's for [`Owner::liveness`] and [`process_alive`] on
/// this thread until the returned guard is dropped. For tests that need a process another user
/// owns, a service or a reused id (what is real depends on the PC and on being elevated).
#[doc(hidden)]
pub fn override_probe(probe: impl Fn(u32) -> ProcessProbe + 'static) -> ProbeOverride {
    let previous = PROBE_OVERRIDE.with(|p| p.borrow_mut().replace(std::rc::Rc::new(probe)));
    ProbeOverride { previous }
}

/// Restores the earlier probe when dropped ([`override_probe`]).
#[doc(hidden)]
pub struct ProbeOverride {
    previous: Option<std::rc::Rc<dyn Fn(u32) -> ProcessProbe>>,
}

impl Drop for ProbeOverride {
    fn drop(&mut self) {
        PROBE_OVERRIDE.with(|p| *p.borrow_mut() = self.previous.take());
    }
}

/// Whether a process with this id is running on this computer. A process that cannot be opened
/// counts as running unless the system's process list does not have it.
pub fn process_alive(pid: u32) -> bool {
    current_probe(pid).alive
}

/// What the system tells about the process `pid`.
#[cfg(windows)]
fn probe_process(pid: u32) -> ProcessProbe {
    use windows_sys::Win32::Foundation::{CloseHandle, ERROR_INVALID_PARAMETER, STILL_ACTIVE};
    use windows_sys::Win32::System::Threading::{GetExitCodeProcess, OpenProcess, PROCESS_QUERY_LIMITED_INFORMATION};
    // SAFETY: plain Win32 calls; the handle is closed before returning.
    unsafe {
        let h = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, 0, pid);
        if h.is_null() {
            if io::Error::last_os_error().raw_os_error() == Some(ERROR_INVALID_PARAMETER as i32) {
                return ProcessProbe::gone();
            }
            // Access denied (a service, an elevated process, another user's): no right to open
            // it, but the process list needs none.
            return match exe_name_in_snapshot(pid) {
                SnapshotLookup::Found(name) => ProcessProbe::unreadable(Some(&name)),
                SnapshotLookup::Absent => ProcessProbe::gone(),
                SnapshotLookup::Failed => ProcessProbe::unreadable(None),
            };
        }
        let mut code = 0u32;
        let ok = GetExitCodeProcess(h, &mut code);
        CloseHandle(h);
        if ok != 0 && code != STILL_ACTIVE as u32 {
            return ProcessProbe::gone();
        }
    }
    ProcessProbe::readable(process_started_ms(pid))
}

/// What the process list says about one process id.
#[cfg(windows)]
enum SnapshotLookup {
    Found(String),
    Absent,
    /// The list could not be taken: nothing is known.
    Failed,
}

/// The program file name of `pid` from a Toolhelp process snapshot (needs no right to open the
/// process).
#[cfg(windows)]
fn exe_name_in_snapshot(pid: u32) -> SnapshotLookup {
    use windows_sys::Win32::Foundation::{CloseHandle, INVALID_HANDLE_VALUE};
    use windows_sys::Win32::System::Diagnostics::ToolHelp::{CreateToolhelp32Snapshot, Process32FirstW, Process32NextW, PROCESSENTRY32W, TH32CS_SNAPPROCESS};
    // SAFETY: plain Win32 calls; the entry is plain data with `dwSize` set as the API asks, the
    // snapshot handle is closed before returning.
    unsafe {
        let snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
        if snapshot == INVALID_HANDLE_VALUE || snapshot.is_null() {
            return SnapshotLookup::Failed;
        }
        let mut entry: PROCESSENTRY32W = std::mem::zeroed();
        entry.dwSize = std::mem::size_of::<PROCESSENTRY32W>() as u32;
        let mut found = SnapshotLookup::Absent;
        let mut more = Process32FirstW(snapshot, &mut entry);
        while more != 0 {
            if entry.th32ProcessID == pid {
                let len = entry.szExeFile.iter().position(|&c| c == 0).unwrap_or(entry.szExeFile.len());
                found = SnapshotLookup::Found(String::from_utf16_lossy(&entry.szExeFile[..len]));
                break;
            }
            more = Process32NextW(snapshot, &mut entry);
        }
        CloseHandle(snapshot);
        found
    }
}

#[cfg(unix)]
fn probe_process(pid: u32) -> ProcessProbe {
    let Ok(id) = i32::try_from(pid) else { return ProcessProbe::gone() };
    // SAFETY: signal 0 only checks that the process exists.
    let alive = unsafe { libc::kill(id, 0) } == 0 || io::Error::last_os_error().raw_os_error() == Some(libc::EPERM);
    ProcessProbe { alive, started_ms: process_started_ms(pid), exe_name: None }
}

#[cfg(not(any(windows, unix)))]
fn probe_process(_pid: u32) -> ProcessProbe {
    ProcessProbe::unreadable(None)
}

/// Start time of a running process in ms since 1970, where the platform tells it.
#[cfg(windows)]
fn process_started_ms(pid: u32) -> Option<u64> {
    use windows_sys::Win32::Foundation::{CloseHandle, FILETIME};
    use windows_sys::Win32::System::Threading::{GetProcessTimes, OpenProcess, PROCESS_QUERY_LIMITED_INFORMATION};
    // SAFETY: plain Win32 calls; the handle is closed before returning.
    unsafe {
        let h = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, 0, pid);
        if h.is_null() {
            return None;
        }
        let zero = || FILETIME { dwLowDateTime: 0, dwHighDateTime: 0 };
        let (mut created, mut exited, mut kernel, mut user) = (zero(), zero(), zero(), zero());
        let ok = GetProcessTimes(h, &mut created, &mut exited, &mut kernel, &mut user);
        CloseHandle(h);
        if ok == 0 {
            return None;
        }
        // 100 ns ticks since 1601 -> ms since 1970.
        let ticks = (created.dwHighDateTime as u64) << 32 | created.dwLowDateTime as u64;
        (ticks / 10_000).checked_sub(11_644_473_600_000)
    }
}

#[cfg(not(windows))]
fn process_started_ms(_pid: u32) -> Option<u64> {
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("scancraft-lock-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// A process id that can never belong to a live process on Windows or Unix.
    const NEVER_A_PID: u32 = 0xFFFF_FFFC;

    fn dead_pid() -> u32 {
        NEVER_A_PID
    }

    #[test]
    fn a_live_lock_is_refused_and_released_on_drop() {
        let dir = temp("live");
        let lock = LockFile::lock_project(&dir).unwrap();
        assert!(dir.join(FOLDER_LOCK_FILE).is_file() && lock.is_held());
        assert!(lock.owner().is_this_process());
        assert_eq!(lock.owner().liveness(), Liveness::Alive);
        // This process holding it counts as live too: the project is already open here.
        match LockFile::lock_project(&dir) {
            Err(IoError::Locked { owner: Some(o), .. }) => assert_eq!(o.pid, std::process::id()),
            other => panic!("{other:?}"),
        }
        let message = LockFile::lock_project(&dir).unwrap_err().to_string();
        assert!(message.contains("already open in this window"), "{message}");
        // Another holder is named: process, computer, since when.
        let mut other = Owner::this_process();
        other.host = "SOME-OTHER-PC".into();
        let message = IoError::Locked { path: lock.path().to_path_buf(), owner: Some(Box::new(other)) }.to_string();
        assert!(message.contains(&format!("process {} on SOME-OTHER-PC, since", std::process::id())) && message.contains(&dir.display().to_string()), "{message}");
        drop(lock);
        assert!(!dir.join(FOLDER_LOCK_FILE).exists());
        let again = LockFile::lock_project(&dir.join("Part.scancraft")).unwrap();
        assert_eq!(again.path(), dir.join(FOLDER_LOCK_FILE));
        drop(again);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_stale_lock_is_taken_over() {
        let dir = temp("stale");
        let path = LockFile::path_for(&dir.join("Part.scancraftz"));
        assert_eq!(path, dir.join("Part.scancraftz.lock"));
        let mut dead = Owner::this_process();
        dead.pid = dead_pid();
        dead.process_started_ms = Some(1);
        assert_eq!(dead.liveness(), Liveness::Dead);
        fs::write(&path, serde_json::to_vec(&dead).unwrap()).unwrap();
        let lock = LockFile::acquire(&path).unwrap();
        assert!(lock.is_held());
        drop(lock);
        // A reused process id: our own pid, but a different start time.
        let mut reused = Owner::this_process();
        if let Some(t) = reused.process_started_ms.as_mut() {
            *t -= 60_000;
            fs::write(&path, serde_json::to_vec(&reused).unwrap()).unwrap();
            assert_eq!(reused.liveness(), Liveness::Dead);
            drop(LockFile::acquire(&path).unwrap());
        }
        // Another host cannot be checked: refused, but can be broken on purpose.
        let mut remote = Owner::this_process();
        remote.host = "SOME-OTHER-PC".into();
        fs::write(&path, serde_json::to_vec(&remote).unwrap()).unwrap();
        assert!(matches!(LockFile::acquire(&path), Err(IoError::Locked { .. })));
        let taken = LockFile::take_over(&path).unwrap();
        assert!(taken.is_held());
        drop(taken);
        // A fresh unreadable lock may be one being written: refused. An old one is taken over.
        fs::write(&path, b"").unwrap();
        assert!(matches!(LockFile::acquire(&path), Err(IoError::Locked { owner: None, .. })));
        let old = std::time::SystemTime::now() - std::time::Duration::from_secs(60);
        fs::File::options().write(true).open(&path).unwrap().set_modified(old).unwrap();
        drop(LockFile::acquire(&path).unwrap());
        assert!(!path.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_lock_is_taken_over_only_from_the_holder_shown() {
        let dir = temp("take-over");
        let path = dir.join(FOLDER_LOCK_FILE);
        let mut remote = Owner::this_process();
        remote.host = "SOME-OTHER-PC".into();
        remote.pid = 4242;
        assert!(remote.may_be_taken_over());
        fs::write(&path, serde_json::to_vec(&remote).unwrap()).unwrap();
        // Another holder by now (the other PC closed and a third opened it): refused, naming it.
        let mut shown = remote.clone();
        shown.token = "another".into();
        shown.host = "THIRD-PC".into();
        match LockFile::take_over_from(&path, &shown) {
            Err(IoError::Locked { owner: Some(o), .. }) => assert_eq!(o.host, "SOME-OTHER-PC"),
            other => panic!("{other:?}"),
        }
        // From the holder shown: taken, and the lock says whose it was.
        let lock = LockFile::take_over_from(&path, &remote).unwrap();
        assert!(lock.is_held() && lock.replaced() == Some(&remote));
        drop(lock);
        // Free by now: simply taken.
        drop(LockFile::take_over_from(&path, &remote).unwrap());
        // A live process on this computer is never broken, even when it is the one shown.
        let live = LockFile::acquire(&path).unwrap();
        let mut running = live.owner().clone();
        assert!(!running.may_be_taken_over());
        assert!(matches!(LockFile::take_over_from(&path, &running), Err(IoError::Locked { .. })));
        assert!(live.is_held());
        drop(live);
        // A stale lock of an ended process is taken without asking, but not silently.
        running.pid = dead_pid();
        running.process_started_ms = Some(1);
        assert!(!running.may_be_taken_over(), "an ended process's lock needs no question");
        fs::write(&path, serde_json::to_vec(&running).unwrap()).unwrap();
        let lock = LockFile::acquire(&path).unwrap();
        assert_eq!(lock.replaced().map(|o| o.pid), Some(running.pid));
        drop(lock);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_broken_lock_is_not_removed_by_its_old_holder() {
        let dir = temp("broken");
        let path = dir.join(FOLDER_LOCK_FILE);
        let first = LockFile::acquire(&path).unwrap();
        let second = LockFile::take_over(&path).unwrap();
        assert!(!first.is_held() && second.is_held());
        drop(first);
        assert!(path.is_file(), "the second holder's lock stays");
        drop(second);
        assert!(!path.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    fn names() -> Vec<String> {
        vec!["scancraft.exe".into(), "My-Renamed-Build.exe".into()]
    }

    #[test]
    fn never_a_pid_is_not_alive() {
        assert!(!process_alive(NEVER_A_PID));
        assert!(!probe_process(NEVER_A_PID).alive);
    }

    /// The decision for every kind of process the system can show for the owner's id.
    #[test]
    fn what_holds_the_process_id_decides_the_liveness() {
        let n = names();
        // Gone.
        assert_eq!(liveness_from(&ProcessProbe::gone(), Some(1000), &n), Liveness::Dead);
        assert_eq!(liveness_from(&ProcessProbe::gone(), None, &n), Liveness::Dead);
        // Readable: by start time (within a second = the owner, otherwise a reused id).
        assert_eq!(liveness_from(&ProcessProbe::readable(Some(1500)), Some(1000), &n), Liveness::Alive);
        assert_eq!(liveness_from(&ProcessProbe::readable(Some(61_000)), Some(1000), &n), Liveness::Dead);
        assert_eq!(liveness_from(&ProcessProbe::readable(None), None, &n), Liveness::Alive);
        // The start time wins over the name (a probe that knows both).
        let readable_named = ProcessProbe { alive: true, started_ms: Some(1000), exe_name: Some("svchost.exe".into()) };
        assert_eq!(liveness_from(&readable_named, Some(1000), &n), Liveness::Alive);
        // Not openable: another program under the id (a service after a reboot) is a reused id,
        // whatever the case of its name; the lock may record a start time or not (old locks).
        for recorded in [Some(1000), None] {
            assert_eq!(liveness_from(&ProcessProbe::unreadable(Some("svchost.exe")), recorded, &n), Liveness::Dead);
            assert_eq!(liveness_from(&ProcessProbe::unreadable(Some("MsMpEng.exe")), recorded, &n), Liveness::Dead);
        }
        // Not openable and a ScanCraft (by name in any case, or the renamed running exe): it
        // cannot be told from the owner.
        for name in ["scancraft.exe", "ScanCraft.EXE", "my-renamed-build.exe"] {
            assert_eq!(liveness_from(&ProcessProbe::unreadable(Some(name)), Some(1000), &n), Liveness::Unverifiable, "{name}");
            assert_eq!(liveness_from(&ProcessProbe::unreadable(Some(name)), None, &n), Liveness::Alive, "{name}");
        }
        // Not openable and not named (the list could not be taken): not ended.
        assert_eq!(liveness_from(&ProcessProbe::unreadable(None), Some(1000), &n), Liveness::Unverifiable);
        assert_eq!(liveness_from(&ProcessProbe::unreadable(None), None, &n), Liveness::Alive);
    }

    fn owner_on_this_pc(pid: u32, started: Option<u64>, token: &str) -> Owner {
        let mut o = Owner::this_process();
        o.pid = pid;
        o.process_started_ms = started;
        o.token = token.into();
        o
    }

    /// Every case through `Owner::liveness_with`, with stubs standing in for the system, so the
    /// result does not depend on the PC or on being elevated.
    #[test]
    fn owner_liveness_follows_the_probe_not_the_pc() {
        let owner = owner_on_this_pc(7777, Some(5_000), "t");
        assert_eq!(owner.liveness_with(&|_| ProcessProbe::gone()), Liveness::Dead);
        assert_eq!(owner.liveness_with(&|_| ProcessProbe::readable(Some(5_200))), Liveness::Alive);
        assert_eq!(owner.liveness_with(&|_| ProcessProbe::readable(Some(500_000))), Liveness::Dead, "reused id, by start time");
        assert_eq!(owner.liveness_with(&|_| ProcessProbe::unreadable(Some("svchost.exe"))), Liveness::Dead, "reused id, by program");
        assert_eq!(owner.liveness_with(&|_| ProcessProbe::unreadable(Some("scancraft.exe"))), Liveness::Unverifiable);
        // The id asked about is the owner's.
        assert_eq!(owner.liveness_with(&|pid| if pid == 7777 { ProcessProbe::gone() } else { ProcessProbe::readable(None) }), Liveness::Dead);
        // Another host is never probed.
        let mut remote = owner.clone();
        remote.host = "SOME-OTHER-PC".into();
        assert_eq!(remote.liveness_with(&|_| panic!("probed")), Liveness::Unknown);
        // The hook behind `liveness()`: restored when the guard goes.
        {
            let _g = override_probe(|_| ProcessProbe::unreadable(Some("scancraft.exe")));
            assert_eq!(owner.liveness(), Liveness::Unverifiable);
            assert!(process_alive(7777));
            let _inner = override_probe(|_| ProcessProbe::gone());
            assert_eq!(owner.liveness(), Liveness::Dead);
        }
        assert_eq!(owner.liveness(), owner.liveness_with(&probe_process), "the system's probe is back");
    }

    /// A ScanCraft of another Windows user on this PC (running, not openable, recorded start
    /// time): nothing may break that lock, the lock question applies without a Take Over.
    #[test]
    fn an_unreadable_scancraft_on_this_pc_is_never_taken_over() {
        let _g = override_probe(|_| ProcessProbe::unreadable(Some("scancraft.exe")));
        let dir = temp("unverifiable");
        let path = dir.join(FOLDER_LOCK_FILE);
        let other_user = owner_on_this_pc(31_337, Some(5_000), "other-user");
        assert!(!other_user.may_be_taken_over(), "same PC: no Take Over");
        assert!(!other_user.on_another_host());
        fs::write(&path, serde_json::to_vec(&other_user).unwrap()).unwrap();
        assert_eq!(other_user.liveness(), Liveness::Unverifiable);
        assert!(other_user.lock_question_applies(), "the question (read-only / cancel) is shown");
        assert!(matches!(LockFile::acquire(&path), Err(IoError::Locked { owner: Some(_), .. })), "not taken as stale");
        assert!(matches!(LockFile::take_over_from(&path, &other_user), Err(IoError::Locked { .. })), "not broken on request");
        assert!(path.is_file());
        assert!(check_not_held_by_other(&path).is_err());
        let message = IoError::Locked { path: path.clone(), owner: Some(Box::new(other_user.clone())) }.to_string();
        assert!(message.contains("cannot be checked") && message.contains(&format!("delete {}", path.display())) && !message.contains("another Windows user"), "{message}");
        // Another host stays the only case that may be taken over.
        let mut remote = other_user.clone();
        remote.host = "SOME-OTHER-PC".into();
        remote.token = "remote".into();
        assert!(remote.may_be_taken_over() && remote.lock_question_applies() && remote.liveness() == Liveness::Unknown);
        let _ = fs::remove_dir_all(&dir);
    }

    /// `IoError::Locked` is also raised for a bundle's working folder (recover / discard), which
    /// holds unsaved edits: its message never tells the user to delete it.
    #[test]
    fn the_locked_message_never_says_to_delete_a_working_folder() {
        let _g = override_probe(|_| ProcessProbe::unreadable(Some("scancraft.exe")));
        let work_dir = temp("unverifiable-workdir").join("Part-1a2b3c");
        let owner = owner_on_this_pc(31_337, Some(5_000), "other-user");
        let message = IoError::Locked { path: work_dir.clone(), owner: Some(Box::new(owner.clone())) }.to_string();
        assert!(message.contains("cannot be checked"), "{message}");
        assert!(!message.contains("delete"), "{message}");
        // A lock file may be deleted, and is named.
        let lock_path = work_dir.join("Part.scancraftz.lock");
        let message = IoError::Locked { path: lock_path.clone(), owner: Some(Box::new(owner)) }.to_string();
        assert!(message.contains(&format!("delete {}", lock_path.display())), "{message}");
        let _ = fs::remove_dir_all(work_dir.parent().unwrap());
    }

    /// The crash case: the lock's process id now belongs to a service or another program that
    /// cannot be opened. The lock is stale: taken over without a question, not refused.
    #[test]
    fn a_crash_left_lock_whose_id_a_service_took_is_taken_over() {
        let _g = override_probe(|_| ProcessProbe::unreadable(Some("svchost.exe")));
        let dir = temp("service");
        let path = dir.join(FOLDER_LOCK_FILE);
        for started in [Some(5_000), None] {
            let crashed = owner_on_this_pc(31_337, started, "crashed");
            fs::write(&path, serde_json::to_vec(&crashed).unwrap()).unwrap();
            assert_eq!(crashed.liveness(), Liveness::Dead);
            assert!(!crashed.lock_question_applies());
            assert!(check_not_held_by_other(&path).is_ok());
            let lock = LockFile::acquire(&path).unwrap();
            assert_eq!(lock.replaced().map(|o| o.token.as_str()), Some("crashed"));
            assert!(lock.is_held());
        }
        let _ = fs::remove_dir_all(&dir);
    }
}
