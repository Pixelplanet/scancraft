//! Shared part of the read-only scanner tools `usb_shell_ro` and `usb_scdiag` (included with
//! `#[path]`; not an example of its own). Windows only, like the USB link.
//!
//! Safety (docs/HANDOFF.md section 3):
//! - [`guard`] refuses while ScanCraft or Revo Scan runs (a connected app that is idle may hold a
//!   scanner lock older than its 20 min staleness limit, which `ScannerLock` would take over) and
//!   then takes the scanner lock, so no stream can be open while a tool talks to the scanner;
//! - [`run_script`] writes a script to `/tmp` (RAM disk), checks that it reads back exactly as
//!   written before it runs it (the device runs every block asynchronously), and runs it with one
//!   short command block; its output goes to [`OUT`] and ends with a fresh token, so a stale
//!   output file is never taken for the new one.

#![allow(dead_code)]

use scancraft_driver_revopoint::scanner_lock::ScannerLock;
use scancraft_driver_revopoint::usb::windows::{self, KsXu, UsbLink};
use scancraft_driver_revopoint::usb::UsbShell;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Output file of [`run_script`] on the scanner (RAM disk).
pub const OUT: &str = "/tmp/k.txt";

pub type Shell = UsbShell<Arc<KsXu>>;

/// Host programs that talk to the scanner. While one of them runs, the tools refuse.
const SCANNER_CLIENTS: [&str; 3] = ["scancraft.exe", "3dgsscene.exe", "revoscan6.exe"];

/// The names of [`SCANNER_CLIENTS`] that are running. An error when the process list cannot be
/// read (then the caller refuses: fail closed).
pub fn running_scanner_clients() -> Result<Vec<String>, String> {
    let out = std::process::Command::new("tasklist")
        .args(["/FO", "CSV", "/NH"])
        .output()
        .map_err(|e| format!("cannot list processes (tasklist): {e}"))?;
    if !out.status.success() {
        return Err(format!("tasklist failed: {}", out.status));
    }
    let text = String::from_utf8_lossy(&out.stdout).to_lowercase();
    let mut found: Vec<String> = text
        .lines()
        .filter_map(|l| l.split(',').next())
        .map(|n| n.trim_matches('"').to_string())
        .filter(|n| SCANNER_CLIENTS.contains(&n.as_str()))
        .collect();
    found.sort();
    found.dedup();
    Ok(found)
}

/// Refuses (exit code 2) while a scanner client runs, then takes the scanner lock.
pub fn guard(tool: &str) -> ScannerLock {
    match running_scanner_clients() {
        Ok(found) if found.is_empty() => {}
        Ok(found) => {
            eprintln!("{tool}: refused: {} is running. Close it first (Disconnect, then quit); one client at a time (HANDOFF §3).", found.join(", "));
            std::process::exit(2);
        }
        Err(e) => {
            eprintln!("{tool}: refused: {e}");
            std::process::exit(2);
        }
    }
    if std::env::var("SCANCRAFT_USB_COMMANDS").is_ok_and(|v| v.eq_ignore_ascii_case("xu")) {
        eprintln!("{tool}: refused: SCANCRAFT_USB_COMMANDS=xu sends shell commands over selector 7 (laser-start wedges); unset it");
        std::process::exit(2);
    }
    ScannerLock::try_acquire(tool).unwrap_or_else(|holder| {
        eprintln!("{tool}: refused: {holder}");
        std::process::exit(2);
    })
}

/// Opens the scanner over USB. Refuses when the HID command route is not available (the tools
/// only send commands the way Revo Scan does).
pub fn open(tool: &str) -> Result<UsbLink, String> {
    let link = windows::open(None).map_err(|e| format!("open the scanner over USB: {e}"))?;
    if link.hid.is_none() {
        return Err(format!("{tool}: the HID command interface could not be opened; not sending shell commands over selector 7"));
    }
    Ok(link)
}

/// A token unique to this run (time and process id), for script names and end markers.
pub fn token() -> String {
    let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_millis()).unwrap_or(0);
    format!("{}{:05}", std::process::id() % 100, t % 100000)
}

/// Writes `body` to `path` on the scanner and waits until it reads back exactly as written.
pub fn write_checked(shell: &Shell, path: &str, body: &str) -> Result<(), String> {
    if !(path.starts_with("/tmp/") || path.starts_with("/data/scdiag/")) {
        return Err(format!("refusing to write {path}: the tools write only under /tmp and /data/scdiag"));
    }
    shell.write_file(path, body).map_err(|e| format!("write {path}: {e}"))?;
    let deadline = Instant::now() + Duration::from_secs(4);
    loop {
        std::thread::sleep(Duration::from_millis(150));
        let back = shell.read_file(path).map_err(|e| format!("read back {path}: {e}"))?;
        if back == body.as_bytes() {
            // A second look past a possible retried block (see `UsbShell::command`).
            std::thread::sleep(Duration::from_millis(300));
            if shell.read_file(path).map_err(|e| format!("read back {path}: {e}"))? == body.as_bytes() {
                return Ok(());
            }
            return Err(format!("{path} changed after it read back complete; not run"));
        }
        let growing = back.len() < body.len() && body.as_bytes().starts_with(&back);
        if !growing || Instant::now() > deadline {
            return Err(format!("{path} reads back wrong ({} of {} bytes); not run", back.len(), body.len()));
        }
    }
}

/// Sends one command block (must be shorter than 60 bytes: no script route behind the caller's back).
pub fn short(shell: &Shell, cmd: &str) -> Result<(), String> {
    if cmd.len() >= 60 {
        return Err(format!("internal: command longer than one block: {cmd}"));
    }
    shell.command(cmd).map_err(|e| format!("command {cmd:?}: {e}"))
}

/// Runs the read-only script `body` on the scanner and returns its output (stdout and stderr),
/// without the end marker. Waits up to `limit` for the marker.
pub fn run_script(shell: &Shell, body: &str, limit: Duration) -> Result<String, String> {
    let tok = token();
    let marker = format!("__END_{tok}__");
    let script = format!("/tmp/r{tok}");
    let full = format!("{body}\necho {marker}\n");
    write_checked(shell, &script, &full)?;
    // `sh <script> >OUT 2>&1;rm -f <script>`: at most 53 characters (one block).
    short(shell, &format!("sh {script} >{OUT} 2>&1;rm -f {script}"))?;
    let t = Instant::now();
    loop {
        std::thread::sleep(Duration::from_millis(250));
        let got = shell.read_file(OUT).map_err(|e| format!("read {OUT}: {e}"))?;
        let text = String::from_utf8_lossy(&got).into_owned();
        if let Some(pos) = text.find(&marker) {
            return Ok(text[..pos].to_string());
        }
        if t.elapsed() > limit {
            return Err(format!("no end marker in {OUT} after {} s ({} bytes so far):\n{text}", limit.as_secs(), got.len()));
        }
    }
}

/// Replaces anything that looks like a POP 4 serial (`[0-9A-Z]{8,}S00E1B`) with the placeholder,
/// so tool output can go into notes as it is (public repository).
pub fn redact(text: &str) -> String {
    let b = text.as_bytes();
    let mut out = String::with_capacity(text.len());
    let mut i = 0;
    while i < b.len() {
        if let Some(end) = serial_at(b, i) {
            out.push_str("D00000000B0S00E1B");
            i = end;
        } else {
            let c = text[i..].chars().next().unwrap();
            out.push(c);
            i += c.len_utf8();
        }
    }
    out
}

/// End of a serial-like run starting at `i` (only at the start of an alphanumeric run).
fn serial_at(b: &[u8], i: usize) -> Option<usize> {
    let ok = |c: u8| c.is_ascii_digit() || c.is_ascii_uppercase();
    if i > 0 && ok(b[i - 1]) {
        return None;
    }
    let mut j = i;
    while j < b.len() && ok(b[j]) {
        j += 1;
    }
    let run = &b[i..j];
    (run.len() >= 8 + 6 && run.ends_with(b"S00E1B")).then_some(j)
}
