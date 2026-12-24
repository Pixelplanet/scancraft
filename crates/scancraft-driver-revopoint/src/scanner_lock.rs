//! Cross-process lock for the physical scanner. Only one process may stream from a POP 4 at a
//! time: a second client reconfigures the sensor and silently breaks the first one's stream.
//!
//! The lock is a file in the temp directory created exclusively. Its first line names the holder
//! for people (`ScanCraft streaming POP 4 … (pid 1234)`), its second line is the holder as
//! [`scancraft_io::lock::Owner`] writes it (process, its start time, computer), so a lock whose
//! process is gone is taken over at once, also when its process number belongs to another process
//! by now. The lock of a running process and one of another computer are never taken over.
//! Shell scripts can take it too, e.g. bash: `set -o noclobber; echo "me" > "$TEMP/scancraft-scanner.lock"`
//! (fails if held) and `rm` it when done; such a file says nothing about its process and counts
//! as abandoned after 20 minutes.

use scancraft_io::lock::{process_alive, Liveness, Owner};
use std::fs::OpenOptions;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, SystemTime};

/// A lock whose holder cannot be checked is considered abandoned when it is older than this (a
/// streaming holder touches it every minute).
const STALE_AFTER: Duration = Duration::from_secs(20 * 60);

pub fn lock_path() -> PathBuf {
    std::env::temp_dir().join("scancraft-scanner.lock")
}

/// Whether the holder of a lock still has it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Held {
    /// Its process is gone.
    Gone,
    /// Its process runs, or it is on another computer.
    Yes,
    /// Nothing is known about it: only its age tells.
    Unknown,
}

/// The holder's line for people (the first one).
fn holder_name(content: &str) -> &str {
    content.lines().next().unwrap_or("").trim()
}

/// What the lock file's `content` says about its holder.
fn held(content: &str) -> Held {
    if let Some(owner) = content.lines().nth(1).and_then(|l| serde_json::from_str::<Owner>(l).ok()) {
        if owner.on_another_host() {
            return Held::Yes;
        }
        return match owner.liveness() {
            Liveness::Alive | Liveness::Unknown => Held::Yes,
            Liveness::Dead if !process_alive(owner.pid) => Held::Gone,
            // The process number is in use. `liveness` says "dead" for a process that started at
            // another time, which is certain, and for one that may not be looked at and is no
            // ScanCraft by name, which is not: the check tools take this lock too.
            Liveness::Dead if Owner { process_started_ms: None, ..owner }.liveness() == Liveness::Alive => Held::Gone,
            Liveness::Dead | Liveness::Unverifiable => Held::Unknown,
        };
    }
    // An older ScanCraft wrote the process number only.
    let pid = holder_name(content).rsplit_once("(pid ").and_then(|(_, n)| n.strip_suffix(')')).and_then(|n| n.parse::<u32>().ok());
    match pid {
        Some(pid) if !process_alive(pid) => Held::Gone,
        _ => Held::Unknown,
    }
}

/// Removes the lock file at `path` if it still holds `content` (what was judged). One process at
/// a time does so (the system lets go of the guard's lock when a process dies): of two that
/// judged the same dead lock, the slower one must not remove the lock the faster one has taken.
fn remove_judged(path: &Path, content: &[u8]) {
    let guard_path = path.with_extension("takeover");
    let Ok(guard) = OpenOptions::new().write(true).create(true).truncate(false).open(&guard_path) else { return };
    if guard.lock().is_ok() {
        if std::fs::read(path).is_ok_and(|now| now == content) {
            let _ = std::fs::remove_file(path);
        }
        let _ = std::fs::remove_file(&guard_path);
    }
}

#[derive(Debug)]
pub struct ScannerLock {
    path: PathBuf,
    /// What this lock wrote, so only its own file is ever removed.
    content: String,
    released: AtomicBool,
}

impl ScannerLock {
    /// Takes the lock or reports who holds it.
    pub fn try_acquire(owner: &str) -> Result<Self, String> {
        Self::try_acquire_at(&lock_path(), owner)
    }

    /// [`Self::try_acquire`] with the lock file at `path`.
    pub(crate) fn try_acquire_at(path: &Path, owner: &str) -> Result<Self, String> {
        let path = path.to_path_buf();
        for _ in 0..3 {
            match OpenOptions::new().write(true).create_new(true).open(&path) {
                Ok(mut f) => {
                    let machine = serde_json::to_string(&Owner::this_process()).unwrap_or_default();
                    let content = format!("{owner} (pid {})\n{machine}\n", std::process::id());
                    let _ = f.write_all(content.as_bytes());
                    return Ok(Self { path, content, released: AtomicBool::new(false) });
                }
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
                    let bytes = std::fs::read(&path).unwrap_or_default();
                    let content = String::from_utf8_lossy(&bytes);
                    let holder = holder_name(&content);
                    let old = std::fs::metadata(&path)
                        .and_then(|m| m.modified())
                        .ok()
                        .and_then(|t| SystemTime::now().duration_since(t).ok())
                        .is_some_and(|age| age > STALE_AFTER);
                    let why = match held(&content) {
                        Held::Gone => "its process is gone",
                        Held::Unknown if old => "not touched for 20 minutes",
                        _ => return Err(format!("the scanner is in use by {holder} ({})", path.display())),
                    };
                    log::warn!("taking over the scanner lock of {holder}: {why}");
                    remove_judged(&path, &bytes);
                }
                Err(e) => return Err(format!("cannot create {}: {e}", path.display())),
            }
        }
        Err("could not take the scanner lock".into())
    }

    /// Lets the scanner go now; dropping does the same.
    pub(crate) fn release(&self) {
        if !self.released.swap(true, Ordering::SeqCst) && std::fs::read(&self.path).is_ok_and(|now| now == self.content.as_bytes()) {
            let _ = std::fs::remove_file(&self.path);
        }
    }

    /// Waits up to `timeout` for the lock.
    pub fn acquire(owner: &str, timeout: Duration) -> Result<Self, String> {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            match Self::try_acquire(owner) {
                Ok(lock) => return Ok(lock),
                Err(e) if std::time::Instant::now() >= deadline => return Err(e),
                Err(_) => std::thread::sleep(Duration::from_millis(500)),
            }
        }
    }
}

/// Marks the lock as still in use, for programs that go by its age (older versions).
pub fn touch() {
    if let Ok(file) = OpenOptions::new().write(true).open(lock_path()) {
        let _ = file.set_modified(SystemTime::now());
    }
}

impl Drop for ScannerLock {
    fn drop(&mut self) {
        self.release();
    }
}

/// A lock file for one test device, named after its fake scanner's address.
#[cfg(test)]
pub(crate) fn test_lock_path(name: &str) -> PathBuf {
    let name: String = name.chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '-' }).collect();
    std::env::temp_dir().join(format!("scancraft-scanner-test-{}-{name}.lock", std::process::id()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_io::lock::{override_probe, ProcessProbe};

    fn owner(pid: u32, started: Option<u64>) -> Owner {
        Owner { pid, process_started_ms: started, ..Owner::this_process() }
    }

    fn file(owner: &Owner) -> String {
        format!("ScanCraft streaming POP 4 (pid {})\n{}\n", owner.pid, serde_json::to_string(owner).unwrap())
    }

    /// The process number of a process that has ended.
    fn ended_pid() -> u32 {
        let mut child = std::process::Command::new(std::env::current_exe().unwrap()).arg("--list").stdout(std::process::Stdio::null()).spawn().unwrap();
        let pid = child.id();
        child.wait().unwrap();
        pid
    }

    fn set_age(path: &Path, age: Duration) {
        std::fs::File::options().write(true).open(path).unwrap().set_modified(SystemTime::now() - age).unwrap();
    }

    #[test]
    fn second_holder_is_refused_until_release() {
        let path = test_lock_path("second-holder");
        let first = ScannerLock::try_acquire_at(&path, "first").unwrap();
        let refused = ScannerLock::try_acquire_at(&path, "second").unwrap_err();
        assert!(refused.contains(&format!("in use by first (pid {})", std::process::id())), "{refused}");
        assert!(!refused.contains('{') && !refused.contains("host"), "only the line for people: {refused}");
        // This process runs: its lock stays its own however old the file is.
        set_age(&path, Duration::from_secs(10 * 3600));
        assert!(ScannerLock::try_acquire_at(&path, "second").is_err(), "the lock of a running process is never taken over");
        drop(first);
        drop(ScannerLock::try_acquire_at(&path, "second").expect("free after the release"));
        assert!(!path.exists());
    }

    /// Finding 4: after a crash the next start takes the lock at once, whichever version wrote it.
    #[test]
    fn a_lock_whose_process_is_gone_is_taken_over_at_once() {
        let path = test_lock_path("gone");
        let pid = ended_pid();
        for content in [format!("ScanCraft streaming POP 4 (pid {pid})\n"), file(&owner(pid, None)), file(&owner(pid, Some(1_000_000)))] {
            std::fs::write(&path, &content).unwrap();
            let lock = ScannerLock::try_acquire_at(&path, "next").unwrap_or_else(|e| panic!("{content}: {e}"));
            drop(lock);
            assert!(!path.exists());
        }
    }

    /// Process numbers are reused: the start time tells the holder from a later process.
    #[test]
    fn a_reused_process_number_does_not_keep_the_lock() {
        let path = test_lock_path("reused");
        let _probe = override_probe(|_| ProcessProbe::readable(Some(5_000_000)));
        std::fs::write(&path, file(&owner(4242, Some(1_000_000)))).unwrap();
        drop(ScannerLock::try_acquire_at(&path, "next").expect("the holder ended, another process has its number"));
        // The same start time: the holder itself.
        std::fs::write(&path, file(&owner(4242, Some(5_000_000)))).unwrap();
        set_age(&path, Duration::from_secs(10 * 3600));
        assert!(ScannerLock::try_acquire_at(&path, "next").is_err());
        std::fs::remove_file(&path).unwrap();
    }

    /// Without certainty only the age decides, as before; another computer's lock is never taken.
    #[test]
    fn an_uncheckable_holder_keeps_the_lock_while_it_is_fresh_and_another_computers_always() {
        let path = test_lock_path("uncheckable");
        // A check tool under another account: running, but it may not be looked at.
        let _probe = override_probe(|_| ProcessProbe::unreadable(Some("mode_check.exe")));
        for content in [file(&owner(4242, Some(1_000_000))), "me\n".to_string(), "mode_check (pid 4242)\n".to_string(), String::new()] {
            std::fs::write(&path, &content).unwrap();
            assert!(ScannerLock::try_acquire_at(&path, "next").is_err(), "{content}");
            set_age(&path, STALE_AFTER + Duration::from_secs(5));
            drop(ScannerLock::try_acquire_at(&path, "next").unwrap_or_else(|e| panic!("{content}: {e}")));
        }
        std::fs::write(&path, file(&Owner { host: "SOME-OTHER-PC".into(), ..owner(4242, None) })).unwrap();
        set_age(&path, Duration::from_secs(10 * 3600));
        assert!(ScannerLock::try_acquire_at(&path, "next").is_err(), "a lock of another computer cannot be judged from here");
        std::fs::remove_file(&path).unwrap();
    }

    /// A holder whose lock was taken over (it hung for long) leaves the new holder's file alone,
    /// and a slow second taker does not remove the lock of the first.
    #[test]
    fn only_the_own_lock_file_is_removed() {
        let path = test_lock_path("own");
        let first = ScannerLock::try_acquire_at(&path, "first").unwrap();
        let judged = std::fs::read(&path).unwrap();
        std::fs::write(&path, "another holder\n").unwrap();
        drop(first);
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "another holder\n");
        remove_judged(&path, &judged);
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "another holder\n", "not the file that was judged");
        remove_judged(&path, b"another holder\n");
        assert!(!path.exists());
    }

    #[test]
    fn many_takers_of_a_dead_lock_get_one_lock() {
        let path = test_lock_path("race");
        let dead = format!("ScanCraft (pid {})\n", ended_pid());
        for _ in 0..20 {
            std::fs::write(&path, &dead).unwrap();
            let start = std::sync::Barrier::new(6);
            let taken: Vec<_> = std::thread::scope(|s| {
                let threads: Vec<_> = (0..6)
                    .map(|i| {
                        let (path, start) = (&path, &start);
                        s.spawn(move || {
                            start.wait();
                            ScannerLock::try_acquire_at(path, &format!("taker {i}")).ok()
                        })
                    })
                    .collect();
                threads.into_iter().filter_map(|t| t.join().unwrap()).collect()
            });
            assert_eq!(taken.len(), 1, "{taken:?}");
            drop(taken);
            assert!(!path.exists());
        }
    }
}
