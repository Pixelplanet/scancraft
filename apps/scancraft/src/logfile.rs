//! The app's log: what `RUST_LOG` asks for goes to the console as before (`env_logger`), and
//! warnings plus ScanCraft's own information messages (scanner setup, stream stalls, recording
//! problems) also go to a file, `<local app data>/ScanCraft/logs/scancraft-<UTC time>-<pid>.log`.
//! Capture records name the file (`CaptureRecord::app_log`), so a scan's log can be found later.
//! A crash (a Rust panic) is written there too: a Windows release build has no console to show it.
//! The 30 newest files are kept.

use std::io::Write;
use std::path::PathBuf;
use std::sync::{Mutex, OnceLock};

static LOG_FILE: OnceLock<PathBuf> = OnceLock::new();
const KEEP: usize = 30;

/// The log file of this run, when there is one.
pub fn path() -> Option<PathBuf> {
    LOG_FILE.get().cloned()
}

struct Logger {
    console: env_logger::Logger,
    file: Mutex<std::io::LineWriter<std::fs::File>>,
}

/// A log line's time, "2026-12-04 09:01:37.537 UTC" (it had no seconds before: "09:01 UTC.537",
/// so the gap between two session-end messages could not be read from the log).
fn stamp(since_epoch: std::time::Duration) -> String {
    let (y, mo, d, h, mi, sec) = scancraft_io::fsutil::civil_utc(since_epoch.as_secs());
    format!("{y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{sec:02}.{:03} UTC", since_epoch.subsec_millis())
}

fn to_file(meta: &log::Metadata) -> bool {
    meta.level() <= log::Level::Warn || (meta.level() <= log::Level::Info && meta.target().starts_with("scancraft"))
}

impl log::Log for Logger {
    fn enabled(&self, meta: &log::Metadata) -> bool {
        to_file(meta) || self.console.enabled(meta)
    }

    fn log(&self, record: &log::Record) {
        if self.console.matches(record) {
            self.console.log(record);
        }
        if to_file(record.metadata()) {
            let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
            let stamp = stamp(now);
            if let Ok(mut f) = self.file.lock() {
                let _ = writeln!(f, "{stamp} {:<5} {}: {}", record.level(), record.target(), record.args());
            }
        }
    }

    fn flush(&self) {
        self.console.flush();
        if let Ok(mut f) = self.file.lock() {
            let _ = f.flush();
        }
    }
}

/// Sets up logging (call once at start). Without a writable log folder only the console logs.
pub fn init() {
    let console = env_logger::Builder::from_default_env().build();
    let dir = scancraft_io::fsutil::local_data_dir().join("ScanCraft").join("logs");
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
    let name = format!("scancraft-{}-{}.log", scancraft_io::fsutil::format_utc(secs).replace([' ', ':'], "-"), std::process::id());
    let file = std::fs::create_dir_all(&dir).and_then(|_| open_log(&dir.join(&name)));
    let max = console.filter().max(log::LevelFilter::Info);
    match file {
        Ok(f) => {
            let _ = LOG_FILE.set(dir.join(&name));
            if log::set_boxed_logger(Box::new(Logger { console, file: Mutex::new(std::io::LineWriter::new(f)) })).is_ok() {
                log::set_max_level(max);
            }
            log_panics();
            prune(&dir);
            log::info!("ScanCraft {}", crate::capture::version_label());
        }
        Err(_) => {
            let filter = console.filter();
            if log::set_boxed_logger(Box::new(console)).is_ok() {
                log::set_max_level(filter);
            }
        }
    }
}

/// Opened to append: the crash line below is written through a handle of its own, and a handle
/// that keeps its own place would write over it.
fn open_log(path: &std::path::Path) -> std::io::Result<std::fs::File> {
    std::fs::OpenOptions::new().create(true).append(true).open(path)
}

/// Writes every panic to the log file, then lets the hook before it run (the console's message).
/// Not through the logger: a panic inside a log call holds its lock.
fn log_panics() {
    let before = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        if let Some(path) = LOG_FILE.get() {
            let what = info.payload().downcast_ref::<&str>().map(|s| s.to_string()).or_else(|| info.payload().downcast_ref::<String>().cloned());
            write_panic(path, std::thread::current().name(), &info.location().map(|l| l.to_string()).unwrap_or_default(), what.as_deref());
        }
        before(info);
    }));
}

fn write_panic(path: &std::path::Path, thread: Option<&str>, place: &str, what: Option<&str>) {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
    if let Ok(mut f) = open_log(path) {
        let _ = f.write_all(format!("{} PANIC thread {} at {place}: {}\n", stamp(now), thread.unwrap_or("without a name"), what.unwrap_or("no message")).as_bytes());
    }
}

/// Keeps the newest [`KEEP`] log files.
fn prune(dir: &std::path::Path) {
    let mut logs: Vec<(std::time::SystemTime, PathBuf)> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter(|e| e.file_name().to_string_lossy().starts_with("scancraft-") && e.file_name().to_string_lossy().ends_with(".log"))
        .filter_map(|e| Some((e.metadata().ok()?.modified().ok()?, e.path())))
        .collect();
    logs.sort_by(|a, b| b.0.cmp(&a.0));
    for (_, p) in logs.into_iter().skip(KEEP) {
        let _ = std::fs::remove_file(p);
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_log_line_carries_seconds_and_milliseconds() {
        // 2026-12-04 09:01:37.537 UTC
        let t = std::time::Duration::from_millis(1_796_374_897_537);
        assert_eq!(super::stamp(t), "2026-12-04 09:01:37.537 UTC");
    }

    /// A crash of the Windows build left no trace (2026-12-25): it has no console, and the log
    /// had nothing about it. The line stands between the logger's own, none written over.
    #[test]
    fn a_panic_is_written_between_the_loggers_lines() {
        use std::io::Write;
        let path = std::env::temp_dir().join(format!("scancraft-panic-log-{}.log", std::process::id()));
        let _ = std::fs::remove_file(&path);
        let mut logger = std::io::LineWriter::new(super::open_log(&path).unwrap());
        writeln!(logger, "before").unwrap();
        super::write_panic(&path, Some("scan worker"), "src/worker.rs:1:2", Some("index out of bounds"));
        writeln!(logger, "after").unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!((lines.len(), lines[0], lines[2]), (3, "before", "after"), "{text}");
        assert!(lines[1].ends_with("PANIC thread scan worker at src/worker.rs:1:2: index out of bounds"), "{text}");
        let _ = std::fs::remove_file(&path);
    }
}
