//! Closing ScanCraft for a Windows installer, a logoff or a shutdown.
//!
//! **Installers.** Setup's "CloseApplications" (Inno Setup, through the Windows Restart Manager)
//! asks a running GUI app to close the way Microsoft documents for the Restart Manager:
//! `WM_QUERYENDSESSION` with `ENDSESSION_CLOSEAPP` in `lParam`, and when every top-level window of
//! the process answers yes, **`WM_ENDSESSION`** with `wParam` TRUE and the same `lParam`. The app
//! is expected to save what it must and exit on `WM_ENDSESSION`; the manager then waits for the
//! process to end. A window that answers no, or that does not answer at all because its thread
//! does not handle messages (Windows takes the app for hung), fails `RmShutdown` **at once** with
//! `ERROR_FAIL_SHUTDOWN` (351).
//!
//! That second case was the cause of the failing installs (measured on Windows 2026-12-03): wgpu's
//! OpenGL (WGL) backend keeps a hidden top-level window ("wgpu Device Class …", plus its IME
//! window) on a thread that never handles messages (wgpu-hal 30.0.1 `src/gles/wgl.rs`). With the
//! GL backend loaded `RmShutdown` returned 351 at once; with DX12 alone and with DX12 + Vulkan (the
//! default now) it returned 0, `WM_ENDSESSION` came with `wParam` 1 and the app quit through its
//! normal quit path. The window therefore never starts the GL backend on Windows unless asked
//! (`main.rs`, `window_backends`). This module is the other half: winit answers none of these
//! messages (`DefWindowProc` says yes and does nothing), so it subclasses the window procedure.
//!
//! **What the app answers** (every message is logged, one `log::info!` line each, with `lParam`,
//! the app's state and the answer, so a run on Windows can be read from the log file):
//!
//! - `WM_QUERYENDSESSION` from an installer (`ENDSESSION_CLOSEAPP`): yes only when no capture
//!   runs, no operation runs and no project has unsaved changes ([`hold`]). Otherwise no, and the
//!   app starts its normal close flow (a running capture is stopped through the normal stop, then
//!   the Save / Discard / Cancel question if something is unsaved), or, while an operation runs,
//!   says so in the status line and leaves the quit to the user ([`Response`]). The installer
//!   gives up at once after a no (`WM_ENDSESSION` FALSE follows straight away), so the close flow
//!   goes on regardless and Setup's Retry finds the app closed.
//! - `WM_QUERYENDSESSION` for a logoff, shutdown or restart (no `ENDSESSION_CLOSEAPP`): the same
//!   holds, and a running scanner stream (a preview) also holds it, since the process may be ended
//!   as soon as it says yes. A no comes with `ShutdownBlockReasonCreate` on the app window, so
//!   Windows' "apps are preventing shutdown" screen names the reason ("A scan is running", "An
//!   operation is running", "Unsaved changes", "Stopping the scanner"); the reason follows the
//!   app's state every frame and is removed with `ShutdownBlockReasonDestroy` once nothing holds
//!   the session any more. Here Windows waits for the user, who may still cancel, so a capture or
//!   an operation is left running ([`response`]): the user stops it, or chooses "Shut down
//!   anyway", which stops the scanner (below). Unsaved changes get the Quit question; a preview
//!   alone is stopped by the normal quit. When a capture or operation that held the logoff ends
//!   while Windows still waits, the close flow starts ([`hands_over`]); a cancelled logoff
//!   (`WM_ENDSESSION` FALSE) ends that wait.
//! - `WM_ENDSESSION` (TRUE, no `ENDSESSION_CLOSEAPP`: the logoff or shutdown goes ahead, also after
//!   "Shut down anyway"): Windows ends the process as soon as the message returns, so a running
//!   capture or preview is stopped right there, through the same stop as the app's quit
//!   ([`ScannerStops`], at most [`SCANNER_STOP_WAIT`]: [`SessionClose::set_scanner_stop`]). A
//!   start that still runs is called off first.
//! - `WM_ENDSESSION` (TRUE, `ENDSESSION_CLOSEAPP`): the app quits through its normal quit path
//!   ([`SessionClose::take_end_requested`]); a quit never confirms itself while a capture runs
//!   (`quit_without_saving`), and if something changed since the query the live state decides
//!   again ([`response`]).
//!
//! **What stays unprotected.** A forced logoff or shutdown (`EWX_FORCE`, "Shut down anyway" on
//! Windows' screen, `ENDSESSION_CRITICAL` when the battery runs out) ends the process whatever the
//! app answers: unsaved changes are lost. The scanner is stopped in `WM_ENDSESSION` when Windows
//! sends it (it does for "Shut down anyway"); a stop that takes longer than Windows waits for the
//! message, or an end without that message, still cuts the stream off. A logoff the app agreed to (clean, idle) ends the
//! process right after `WM_ENDSESSION` returns, without the app's `on_exit`: nothing is lost, but
//! locks and the working folders of open bundles stay behind (the next start cleans them up: a
//! working folder with no changed files is removed quietly). A background operation that is
//! still running when the user quits keeps the process alive until it returns (tokio waits for
//! blocking work when the runtime is dropped); that wait is what keeps a running save from being
//! cut off half-way, so the session end answers no while an operation runs rather than quitting
//! under it, and an operation ranks before unsaved changes (the Quit question, whose Quit Without
//! Saving would end the app under the operation, waits until it is done).
//!
//! winit also creates a second, visible top-level window per event loop (zero size, layered, class
//! "Winit Thread Event Target"). It is subclassed with the same procedure. This is defensive, not
//! the fix: whichever window the Restart Manager talks to gives the same answer, and a `WM_CLOSE`
//! sent to it starts the app's close flow instead of destroying winit's helper window. Other
//! windows of the thread (its IME window) are only logged and keep their own procedure.
//!
//! The main window still handles `WM_CLOSE` itself, so an unsaved project is never closed
//! without the question, however the close was asked for.

use crate::model::{Connection, SharedDevice};
use scancraft_driver::DriverError;
use std::future::Future;
use std::sync::atomic::{AtomicBool, AtomicIsize, AtomicU64, AtomicU8, Ordering};
use std::sync::{Arc, Mutex, Weak};
use std::time::Duration;

/// What the app is doing, as far as ending it is concerned (published every frame).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AppState {
    /// A project has unsaved changes.
    pub dirty: bool,
    /// A capture runs (starting, running, paused or stopping).
    pub capture: bool,
    /// The scanner streams a preview, one is starting, or a stop still runs.
    pub streaming: bool,
    /// A background operation runs (saving, Make Solid, …).
    pub busy: bool,
}

impl AppState {
    fn bits(self) -> u8 {
        self.dirty as u8 | (self.capture as u8) << 1 | (self.streaming as u8) << 2 | (self.busy as u8) << 3
    }

    fn from_bits(b: u8) -> Self {
        Self { dirty: b & 1 != 0, capture: b & 2 != 0, streaming: b & 4 != 0, busy: b & 8 != 0 }
    }
}

impl std::fmt::Display for AppState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "dirty={} capture={} streaming={} busy={}", self.dirty, self.capture, self.streaming, self.busy)
    }
}

/// Which kind of session end Windows asks about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EndKind {
    /// An installer through the Restart Manager (`ENDSESSION_CLOSEAPP`).
    CloseApp,
    /// A logoff, shutdown or restart.
    Session,
}

impl EndKind {
    fn code(self) -> u8 {
        match self {
            EndKind::CloseApp => 1,
            EndKind::Session => 2,
        }
    }

    fn from_code(c: u8) -> Option<Self> {
        match c {
            1 => Some(EndKind::CloseApp),
            2 => Some(EndKind::Session),
            _ => None,
        }
    }
}

/// The installer's session end (`ENDSESSION_CLOSEAPP` in `lParam`).
pub const ENDSESSION_CLOSEAPP: usize = 1;

/// The kind of a `WM_QUERYENDSESSION` / `WM_ENDSESSION` from its `lParam`.
pub fn end_kind(lparam: usize) -> EndKind {
    if lparam & ENDSESSION_CLOSEAPP != 0 {
        EndKind::CloseApp
    } else {
        EndKind::Session
    }
}

/// Why the app holds up the end of the session (the reason Windows shows for a logoff).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hold {
    /// A capture runs: it is stopped through the normal stop first.
    Capture,
    /// A project has unsaved changes: the Save / Discard / Cancel question.
    Unsaved,
    /// A background operation runs: the user quits when it is done.
    Operation,
    /// The scanner streams a preview (logoff / shutdown only): stopped by the normal quit.
    Scanner,
}

impl Hold {
    /// The short reason for Windows' shutdown screen.
    pub fn reason(self) -> &'static str {
        match self {
            Hold::Capture => "A scan is running",
            Hold::Unsaved => "Unsaved changes",
            Hold::Operation => "An operation is running",
            Hold::Scanner => "Stopping the scanner",
        }
    }

    /// Whether a logoff held by this waits for the user (a capture or an operation goes on until
    /// the user ends it or Windows ends the session) rather than starting the close flow.
    pub fn waits(self) -> bool {
        matches!(self, Hold::Capture | Hold::Operation)
    }
}

/// Whether the close flow starts for a logoff Windows still waits on, when the hold changes from
/// `before` to `after`: a capture or operation that held it has ended and what is left (unsaved
/// changes, a preview, or nothing) is the close flow's.
pub fn hands_over(before: Hold, after: Option<Hold>) -> bool {
    before.waits() && !after.is_some_and(Hold::waits)
}

/// What holds up a session end of `kind` in `state` (`None`: the app may end now). A capture
/// comes first (it must be stopped before anything else), then a running operation (the Quit
/// question for unsaved changes waits until it is done: quitting under it could cut a save off),
/// then unsaved changes; a preview stream holds only a logoff or shutdown (an installer waits for
/// the normal quit, which stops it).
pub fn hold(kind: EndKind, state: AppState) -> Option<Hold> {
    if state.capture {
        Some(Hold::Capture)
    } else if state.busy {
        Some(Hold::Operation)
    } else if state.dirty {
        Some(Hold::Unsaved)
    } else if state.streaming && kind == EndKind::Session {
        Some(Hold::Scanner)
    } else {
        None
    }
}

/// The answer to `WM_QUERYENDSESSION`: yes only when nothing holds the session end (what
/// `SessionClose::on_query_end_session` answers; the tests' short form).
#[cfg(test)]
pub fn query_answer(lparam: usize, state: AppState) -> bool {
    hold(end_kind(lparam), state).is_none()
}

/// Whether `WM_ENDSESSION` tells the app to quit now: `wParam` TRUE (the session does end; FALSE
/// says it was cancelled and the app carries on) with `ENDSESSION_CLOSEAPP`. A logoff or shutdown
/// that goes ahead ends the process right after the message returns: there is no quit to start.
pub fn end_requests_quit(wparam: usize, lparam: usize) -> bool {
    wparam != 0 && lparam & ENDSESSION_CLOSEAPP != 0
}

/// What the main loop does about a session end, from the live state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response {
    /// Nothing holds it and the session ends (`WM_ENDSESSION`): quit through the normal path.
    Quit,
    /// The normal close flow: stop a running capture first, then ask Save / Discard / Cancel if
    /// something is unsaved, then close.
    CloseFlow,
    /// An operation runs: say so in the status line; the user quits when it is done (quitting
    /// under it could cut a save off half-way).
    TellOperationRuns,
    /// A logoff or shutdown while a capture runs: the capture goes on, since the user may still
    /// cancel on Windows' screen; "Shut down anyway" stops the scanner in `WM_ENDSESSION`. Said
    /// in the status line.
    TellCaptureRuns,
}

/// The response to a refused query of `kind` (`ended` false) or to the installer's
/// `WM_ENDSESSION` (`ended` true), from the hold of the live state. A refused query whose hold is
/// gone by now still closes (Windows or the installer asked for it), through the close flow,
/// which checks again. An installer gives up at once after a no, so its close flow stops a
/// capture first; a logoff waits for the user, who may cancel, so a capture is left running.
pub fn response(kind: EndKind, hold: Option<Hold>, ended: bool) -> Response {
    match hold {
        None if ended => Response::Quit,
        None => Response::CloseFlow,
        Some(Hold::Operation) => Response::TellOperationRuns,
        Some(Hold::Capture) if kind == EndKind::Session && !ended => Response::TellCaptureRuns,
        Some(_) => Response::CloseFlow,
    }
}

/// Whether `WM_ENDSESSION` ends the process with the scanner to stop first: the session does end
/// (`wParam` TRUE) without `ENDSESSION_CLOSEAPP` (a logoff or shutdown: the process ends when the
/// message returns), and a capture or preview runs.
pub fn stop_scanner_now(wparam: usize, lparam: usize, state: AppState) -> bool {
    wparam != 0 && end_kind(lparam) == EndKind::Session && (state.capture || state.streaming)
}

/// Stops the scanner before Windows ends the process; true when it stopped in time.
pub type ScannerStop = Arc<dyn Fn() -> bool + Send + Sync>;

/// How long quitting (and a session end) waits for the scanner: a start that still runs is called
/// off, but may wait 20 s for the first frame, before which the scanner takes no stop; the stop
/// itself takes under a second, and up to 22 s for a scanner that answers nothing (USB: 6 s of them
/// for the stream readers), tried twice.
pub const SCANNER_STOP_WAIT: Duration = Duration::from_secs(60);

/// What an unconfirmed stop may leave: the app does not learn whether the light-off messages or
/// only the closing of the streams went unconfirmed (review device-2), so it names both.
macro_rules! may_still_be_on {
    () => {
        "its light or its stream may still be on"
    };
}
pub const MAY_STILL_BE_ON: &str = may_still_be_on!();

/// The viewport's alert while a stop is not confirmed.
pub const LIGHT_MAY_BE_ON: &str = "Scanner did not confirm the stop · Its light or its stream may still be on";


/// The scanner stops that run in the background, the starts they may call off, and the scanner
/// whose last stop was not confirmed.
#[derive(Default)]
pub struct ScannerStops {
    shared: Arc<StopsShared>,
    /// The app is on its way to closing: no preview starts on its own.
    closing: bool,
    /// One would have started: it does when the close is called off.
    preview_held: bool,
    preview_start: Weak<AtomicBool>,
}

#[derive(Default)]
struct StopsShared {
    running: Mutex<Vec<u64>>,
    next: AtomicU64,
    /// The cancel flags of starts, set to call them off.
    starts: Mutex<Vec<Weak<AtomicBool>>>,
    /// The scanners whose last stop was not confirmed: identity (serial, never shown) -> the name
    /// the app shows (model and link). One scanner's confirmed stop clears only its own entry.
    unconfirmed: Mutex<std::collections::BTreeMap<String, String>>,
}

/// The scanner of a connection, as a stop needs it.
#[derive(Clone)]
pub struct Scanner {
    device: SharedDevice,
    /// Identity only (which scanner a stop belongs to); never shown to the user.
    serial: String,
    /// The name the app shows (model and link, never the serial number).
    name: String,
}

impl From<&Connection> for Scanner {
    fn from(conn: &Connection) -> Self {
        Self { device: conn.device.clone(), serial: conn.info.serial_number.clone(), name: scanner_name(&conn.info) }
    }
}

/// The name the app shows for a scanner (model and link, never the serial number).
pub fn scanner_name(info: &scancraft_driver::DeviceInfo) -> String {
    format!("{} ({})", info.model, info.active_transport.description())
}

/// Where a task that stops or starts a scanner reports what came of it.
pub struct StopReport {
    shared: Arc<StopsShared>,
    scanner: String,
    name: String,
}

impl StopReport {
    /// A stop that starts now; it runs until the returned value is dropped.
    pub fn begin(&self) -> RunningStop {
        self.shared.begin(self.scanner.clone(), self.name.clone())
    }

    /// `Err`: the scanner did not confirm that its light is off. `Ok`: it did, or it streams for
    /// us again, so the next stop decides. Only this scanner's entry changes.
    pub fn done(&self, result: Result<(), DriverError>) {
        let mut unconfirmed = lock(&self.shared.unconfirmed);
        match result {
            Err(e) => {
                log::error!("the scanner did not confirm its stop, {MAY_STILL_BE_ON}: {e}");
                unconfirmed.insert(self.scanner.clone(), self.name.clone());
            }
            Ok(()) if unconfirmed.contains_key(&self.scanner) => {
                log::info!("the scanner has taken its stop now");
                unconfirmed.remove(&self.scanner);
            }
            Ok(()) => {}
        }
    }
}

/// A stop that runs, until this is dropped.
pub struct RunningStop {
    report: StopReport,
    id: u64,
}

impl RunningStop {
    /// Ends whatever `device` streams and disconnects it, once the stops asked for before this one
    /// are done. The first call sends the whole stop sequence. When it does not get through, the
    /// disconnect is the one more try, else it finds nothing to do; after a stop that failed just
    /// before, it is the only one.
    pub async fn disconnect(&self, device: &SharedDevice) {
        while lock(&self.report.shared.running).iter().any(|id| *id < self.id) {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        let mut dev = device.lock().await;
        let failed_before = lock(&self.report.shared.unconfirmed).contains_key(&self.report.scanner);
        if !failed_before {
            match dev.stop_scan().await {
                Ok(()) => {
                    let _ = dev.stop_preview().await;
                }
                Err(e) => log::warn!("scanner stop: {e}; trying once more"),
            }
        }
        self.done(dev.disconnect().await);
    }
}

impl std::ops::Deref for RunningStop {
    type Target = StopReport;
    fn deref(&self) -> &StopReport {
        &self.report
    }
}

impl Drop for RunningStop {
    fn drop(&mut self) {
        lock(&self.report.shared.running).retain(|id| *id != self.id);
    }
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl StopsShared {
    fn begin(self: &Arc<Self>, scanner: String, name: String) -> RunningStop {
        let id = self.next.fetch_add(1, Ordering::SeqCst);
        lock(&self.running).push(id);
        RunningStop { report: StopReport { shared: self.clone(), scanner, name }, id }
    }

    fn cancel_starts(&self) {
        lock(&self.starts).drain(..).filter_map(|s| s.upgrade()).for_each(|s| s.store(true, Ordering::SeqCst));
    }
}

/// The scanner's part of quitting ([`ScannerStops::quit`]).
pub struct QuitStop {
    shared: Arc<StopsShared>,
    scanner: Option<(SharedDevice, RunningStop)>,
}

impl QuitStop {
    /// Stops and disconnects the scanner after `first` and waits for the stops that run, at most
    /// [`SCANNER_STOP_WAIT`]; true when no scanner's stop is still unconfirmed.
    pub async fn stop_all(self, first: impl Future<Output = ()>) -> bool {
        let (shared, scanner) = (self.shared, self.scanner);
        let name = scanner.as_ref().map(|(_, stop)| (stop.scanner.clone(), stop.name.clone()));
        let all = async {
            first.await;
            if let Some((device, stop)) = scanner {
                stop.disconnect(&device).await;
            }
            while !lock(&shared.running).is_empty() {
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        };
        if tokio::time::timeout(SCANNER_STOP_WAIT, all).await.is_err() {
            log::error!("the scanner did not stop within {} s; {MAY_STILL_BE_ON}", SCANNER_STOP_WAIT.as_secs());
            if let Some((serial, name)) = name {
                lock(&shared.unconfirmed).insert(serial, name);
            }
        }
        let confirmed = lock(&shared.unconfirmed).is_empty();
        confirmed
    }
}

/// [`ScannerStops`] for the window procedure.
#[derive(Clone)]
pub struct StopsHandle(Arc<StopsShared>);

impl StopsHandle {
    /// The scanner's part of a quit: starts are called off now, the rest is [`QuitStop::stop_all`].
    pub fn quit(&self, scanner: Option<Scanner>) -> QuitStop {
        self.0.cancel_starts();
        QuitStop { shared: self.0.clone(), scanner: scanner.map(|s| (s.device, self.0.begin(s.serial, s.name))) }
    }

    /// One more stop at connect, run before the connected event and the live preview that
    /// follows it (second review, finding 10). The driver re-sent a stop the last connection
    /// left unconfirmed when it opened; if nothing is owed now, this sends nothing, and the
    /// report clears the app's warning for a stop that did get through — it kept showing until
    /// a preview ran. A stop that still does not get through keeps the warning, with the
    /// scanner named. Only when it can matter: the device still owes a stop, or the app has a
    /// warning for this scanner — otherwise every connect would be an extra stop call.
    pub async fn stop_at_connect(&self, device: SharedDevice, serial: String, name: String) {
        let mut dev = device.lock().await;
        if !dev.stop_owed() && !lock(&self.0.unconfirmed).contains_key(&serial) {
            return;
        }
        let report = StopReport { shared: self.0.clone(), scanner: serial, name };
        report.begin().done(dev.stop_preview().await);
    }
}

impl ScannerStops {
    /// A stop of `conn` that starts now; it runs until the returned value is dropped.
    pub fn begin(&self, conn: &Connection) -> RunningStop {
        let scanner = Scanner::from(conn);
        self.shared.begin(scanner.serial, scanner.name)
    }

    pub fn report(&self, conn: &Connection) -> StopReport {
        let scanner = Scanner::from(conn);
        StopReport { shared: self.shared.clone(), scanner: scanner.serial, name: scanner.name }
    }

    /// Whether a stop still runs.
    pub fn running(&self) -> bool {
        !lock(&self.shared.running).is_empty()
    }

    /// A start that `cancel` calls off: a quit sets it.
    pub fn new_start(&self, cancel: &Arc<AtomicBool>) {
        let mut starts = lock(&self.shared.starts);
        starts.retain(|s| s.strong_count() > 0);
        starts.push(Arc::downgrade(cancel));
    }

    /// [`Self::new_start`] for a preview; its flag is also set by [`Self::cancel_preview_start`].
    pub fn new_preview_start(&mut self) -> Arc<AtomicBool> {
        let cancel = Arc::new(AtomicBool::new(false));
        self.new_start(&cancel);
        self.preview_start = Arc::downgrade(&cancel);
        cancel
    }

    pub fn cancel_preview_start(&self) {
        if let Some(cancel) = self.preview_start.upgrade() {
            cancel.store(true, Ordering::SeqCst);
        }
    }

    /// [`StopsHandle::quit`].
    pub fn quit(&self, conn: Option<Connection>) -> QuitStop {
        self.handle().quit(conn.as_ref().map(Scanner::from))
    }

    pub fn handle(&self) -> StopsHandle {
        StopsHandle(self.shared.clone())
    }

    /// Whether the app is closing, once a frame before its events are handled. True when a preview
    /// that was held back is to start after all: the close was called off.
    pub fn set_closing(&mut self, closing: bool) -> bool {
        self.closing = closing;
        !closing && std::mem::take(&mut self.preview_held)
    }

    /// Whether a preview may not start on its own now, because the app is closing.
    pub fn hold_preview(&mut self) -> bool {
        self.preview_held |= self.closing;
        self.closing
    }

    /// A stop was not confirmed, and none since.
    pub fn unconfirmed(&self) -> bool {
        !lock(&self.shared.unconfirmed).is_empty()
    }

    /// The names (as the app shows them, never serial numbers) of the scanners whose stop is
    /// still unconfirmed.
    pub fn unconfirmed_names(&self) -> Vec<String> {
        lock(&self.shared.unconfirmed).values().cloned().collect()
    }

    /// Marks a stop of `scanner` unconfirmed (tests; a failed stop does it through
    /// [`StopReport::done`]). `scanner` is the identity, `name` what the app shows.
    #[cfg(test)]
    pub fn set_unconfirmed_for_test(&self, scanner: &str, name: &str) {
        lock(&self.shared.unconfirmed).insert(scanner.to_string(), name.to_string());
    }

    /// The user says the scanners are off (the light alert's "Scanner Is Off" action): the
    /// entries are removed, so the alert and the quit question end. A stop that fails again
    /// re-adds its own entry; the driver's owed stop is untouched and still sent at the next
    /// connect (warnings review, second reader: the alert could not be ended by following its
    /// own advice).
    pub fn scanners_are_off(&self) {
        let removed = lock(&self.shared.unconfirmed).len();
        if removed > 0 {
            log::info!("the user says the scanner is off: {removed} stop warning(s) ended");
            lock(&self.shared.unconfirmed).clear();
        }
    }

    /// What to tell the user about an unconfirmed stop; names the scanner it belongs to.
    /// `connected` is the serial of the scanner the app is connected to (never shown): the
    /// "Disconnect" advice goes only to the scanner it would reach, another scanner's open stop
    /// says to connect to it or switch it off (warnings review, scanner-5).
    pub fn warning(&self, connected: Option<&str>) -> Option<String> {
        let unconfirmed = lock(&self.shared.unconfirmed);
        if unconfirmed.is_empty() {
            return None;
        }
        let mut own: Vec<&String> = Vec::new();
        let mut other: Vec<&String> = Vec::new();
        for (serial, name) in unconfirmed.iter() {
            if connected.is_some_and(|c| c == serial) {
                own.push(name);
            } else {
                other.push(name);
            }
        }
        let mut parts: Vec<String> = Vec::new();
        if !own.is_empty() {
            parts.push(format!(
                "{} did not confirm the stop: {MAY_STILL_BE_ON}. Disconnect to send the stop again, or switch the scanner off",
                own.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", ")
            ));
        }
        if !other.is_empty() {
            parts.push(format!(
                "{} did not confirm the stop: {MAY_STILL_BE_ON}. Connect to it to send the stop again, or switch it off",
                other.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", ")
            ));
        }
        Some(parts.join(" · "))
    }

    /// Whether the stop of the connected scanner (`serial`) is still unconfirmed: after a
    /// capture's stop the live preview waits only for the connected scanner's own open stop,
    /// another scanner's does not hold the present one back (warnings review, scanner-5).
    pub fn own_stop_open(&self, serial: Option<&str>) -> bool {
        let Some(serial) = serial else { return false };
        lock(&self.shared.unconfirmed).contains_key(serial)
    }
}

/// Keeps Windows from going to sleep by itself while the scanner is used: a sleep cuts the stream
/// off without a stop. Used on the UI thread only (Windows keeps the request per thread, and drops
/// it when the thread ends). Closing a laptop's lid or choosing Sleep still sleeps.
pub struct KeepAwake {
    on: bool,
    ask: Box<dyn Fn(bool)>,
}

impl KeepAwake {
    pub fn system() -> Self {
        Self::with(|on| {
            #[cfg(windows)]
            {
                use windows_sys::Win32::System::Power::{SetThreadExecutionState, ES_CONTINUOUS, ES_SYSTEM_REQUIRED};
                // SAFETY: plain Win32 call without pointers.
                let before = unsafe { SetThreadExecutionState(if on { ES_CONTINUOUS | ES_SYSTEM_REQUIRED } else { ES_CONTINUOUS }) };
                if before == 0 {
                    log::warn!("Windows did not take the request to {}", if on { "stay awake" } else { "sleep again" });
                }
                log::info!("scanner {}: Windows may {}", if on { "in use" } else { "idle" }, if on { "not go to sleep by itself" } else { "sleep again" });
            }
            #[cfg(not(windows))]
            let _ = on;
        })
    }

    pub(crate) fn with(ask: impl Fn(bool) + 'static) -> Self {
        Self { on: false, ask: Box::new(ask) }
    }

    pub fn on(&self) -> bool {
        self.on
    }

    /// Asks Windows only when `on` changes.
    pub fn set(&mut self, on: bool) {
        if self.on != on {
            self.on = on;
            (self.ask)(on);
        }
    }
}

impl Drop for KeepAwake {
    fn drop(&mut self) {
        self.set(false);
    }
}

/// A change of the shutdown block reason: `Some(new)` (`None` inside: remove it) or nothing.
pub fn block_change(current: Option<Hold>, wanted: Option<Hold>) -> Option<Option<Hold>> {
    match current {
        // Only a refused logoff sets a reason; it then follows the state until nothing holds.
        None => None,
        Some(c) if wanted == Some(c) => None,
        Some(_) => Some(wanted),
    }
}

/// What Windows' session messages and the app's main loop share: the app's state (updated every
/// frame), the requests the window procedure leaves for the main loop, the shutdown block reason
/// that is set, the app window, and the egui context, so a request can wake the event loop.
#[derive(Default)]
pub struct SessionClose {
    state: AtomicU8,
    /// A refused query's kind (`EndKind::code`), 0 for none.
    refused: AtomicU8,
    /// `WM_ENDSESSION` (TRUE, `ENDSESSION_CLOSEAPP`) arrived: the app is to quit now.
    end_requested: AtomicBool,
    /// `WM_CLOSE` on winit's helper window: the app's close flow.
    close_asked: AtomicBool,
    /// The shutdown block reason set on the app window (a refused logoff).
    blocked: Mutex<Option<Hold>>,
    /// A logoff or shutdown refused for a capture or an operation ([`Hold::waits`]) that Windows
    /// still waits on (until its `WM_ENDSESSION`): the close flow takes over once that capture or
    /// operation ends ([`Self::take_hand_over`]). A refusal for unsaved changes or a preview does
    /// not wait: the close flow starts at once, and its question's answer closes the app.
    session_waits: AtomicBool,
    /// `WM_ENDSESSION` FALSE of a logoff or shutdown: Windows cancelled it, so the app's note
    /// "quit when … is done" goes ([`Self::take_session_cancelled`]).
    session_cancelled: AtomicBool,
    /// Stops the scanner synchronously (the app's connection; none when not connected).
    scanner_stop: Mutex<Option<ScannerStop>>,
    /// The app window (`HWND`), 0 before `install`.
    window: AtomicIsize,
    ctx: Mutex<Option<egui::Context>>,
}

impl SessionClose {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    /// The app's egui context: a request arrives on the UI thread between frames (the window
    /// procedure answers without passing the message to winit), so nothing else would repaint
    /// the window and run the close flow.
    pub fn attach(&self, ctx: egui::Context) {
        *self.ctx.lock().unwrap_or_else(|e| e.into_inner()) = Some(ctx);
    }

    /// The app's state, once a frame (on the UI thread). A shutdown block reason that is set
    /// follows it, and goes once nothing holds the session; the change is returned as (before,
    /// after), so the main loop can start the close flow when an operation that held a logoff is
    /// done and a stream is left to stop.
    pub fn publish(&self, state: AppState) -> Option<(Hold, Option<Hold>)> {
        self.state.store(state.bits(), Ordering::SeqCst);
        let mut blocked = self.blocked.lock().unwrap_or_else(|e| e.into_inner());
        let before = (*blocked)?;
        let wanted = block_change(Some(before), hold(EndKind::Session, state))?;
        *blocked = wanted;
        let ok = self.set_block_reason(wanted);
        match wanted {
            Some(h) => log::info!("session end: block reason now \"{}\" ({state}, taken: {ok})", h.reason()),
            None => log::info!("session end: nothing holds it any more, block reason removed ({state}, removed: {ok})"),
        }
        Some((before, wanted))
    }

    fn state(&self) -> AppState {
        AppState::from_bits(self.state.load(Ordering::SeqCst))
    }

    /// Whether a logoff or shutdown refused for a capture or an operation is still waiting (no
    /// `WM_ENDSESSION` yet, no hand-over yet). The main loop asks [`Self::take_hand_over`].
    #[cfg(test)]
    pub fn session_waits(&self) -> bool {
        self.session_waits.load(Ordering::SeqCst)
    }

    /// Whether the close flow takes over now, for a block reason that changed from `before` to
    /// `after` ([`Self::publish`]): a logoff waits for the capture or operation that held it
    /// ([`Self::session_waits`]) and that has ended ([`hands_over`]). Ends the wait when it does,
    /// so a later save (the block reason goes Unsaved -> Operation -> none) never closes the app
    /// by itself; neither does a save after a logoff held only by unsaved changes, which never
    /// waited.
    pub fn take_hand_over(&self, before: Hold, after: Option<Hold>) -> bool {
        hands_over(before, after) && self.session_waits.swap(false, Ordering::SeqCst)
    }

    /// How to stop the scanner when Windows ends the process (`None`: not connected). Set by the
    /// main loop whenever the connection changes.
    pub fn set_scanner_stop(&self, stop: Option<ScannerStop>) {
        *self.scanner_stop.lock().unwrap_or_else(|e| e.into_inner()) = stop;
    }

    /// Runs the scanner stop (no lock held while it runs; a panic in it is caught: this runs in
    /// the window procedure). `None` when no stop is set.
    pub(crate) fn stop_scanner(&self) -> Option<bool> {
        let stop = self.scanner_stop.lock().unwrap_or_else(|e| e.into_inner()).clone()?;
        Some(std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| stop())).unwrap_or(false))
    }

    /// A refused query (its kind), taken once: the main loop responds ([`response`]).
    pub fn take_refused(&self) -> Option<EndKind> {
        EndKind::from_code(self.refused.swap(0, Ordering::SeqCst))
    }

    /// A logoff or shutdown that Windows cancelled (`WM_ENDSESSION` FALSE), taken once: the main
    /// loop drops the note that asked the user to quit (`ScanCraftApp::drop_session_note`).
    pub fn take_session_cancelled(&self) -> bool {
        self.session_cancelled.swap(false, Ordering::SeqCst)
    }

    /// The Restart Manager told the app to end (`WM_ENDSESSION`): the main loop responds.
    pub fn take_end_requested(&self) -> bool {
        self.end_requested.swap(false, Ordering::SeqCst)
    }

    /// A `WM_CLOSE` on winit's helper window: the main loop runs the close flow.
    pub fn take_close_asked(&self) -> bool {
        self.close_asked.swap(false, Ordering::SeqCst)
    }

    /// Whether a session request waits that only the main loop handles (a refused query, the
    /// Restart Manager's end request, a close Windows asked for). `logic` of a minimised window
    /// asks this — without consuming the request — to bring the window forward, since `ui`,
    /// which takes the requests, is not called while the window is hidden (window-close review,
    /// second reader).
    pub fn request_pending(&self) -> bool {
        self.refused.load(Ordering::SeqCst) != 0 || self.end_requested.load(Ordering::SeqCst) || self.close_asked.load(Ordering::SeqCst)
    }

    fn wake(&self) {
        if let Some(ctx) = self.ctx.lock().unwrap_or_else(|e| e.into_inner()).as_ref() {
            ctx.request_repaint();
        }
    }

    /// Sets (`Some`) or removes the shutdown block reason on the app window. True when Windows
    /// took it (always false off Windows and before `install`).
    fn set_block_reason(&self, hold: Option<Hold>) -> bool {
        let window = self.window.load(Ordering::SeqCst);
        #[cfg(windows)]
        {
            if window != 0 {
                return win32::set_block_reason(window, hold.map(Hold::reason));
            }
        }
        let _ = (window, hold);
        false
    }

    /// `WM_QUERYENDSESSION`: the answer for the window procedure, logged with what it was based
    /// on. A no to a logoff sets the shutdown block reason; every no asks the main loop to respond.
    #[cfg_attr(not(any(windows, test)), allow(dead_code))] // the window procedure (Windows) and the tests
    pub(crate) fn on_query_end_session(&self, window: isize, lparam: usize) -> bool {
        let state = self.state();
        let kind = end_kind(lparam);
        let held = hold(kind, state);
        let answer = match held {
            None => "yes (nothing holds it)".to_string(),
            Some(h) => format!("no ({})", h.reason()),
        };
        log::info!("WM_QUERYENDSESSION window={window:#x} lParam={lparam:#x} kind={kind:?} {state} answer={answer}");
        if let Some(h) = held {
            if kind == EndKind::Session {
                // Only a capture or an operation makes the logoff wait for its end; unsaved
                // changes and a preview go to the close flow at once.
                if h.waits() {
                    self.session_waits.store(true, Ordering::SeqCst);
                }
                let mut blocked = self.blocked.lock().unwrap_or_else(|e| e.into_inner());
                if *blocked != Some(h) {
                    *blocked = Some(h);
                    let ok = self.set_block_reason(Some(h));
                    log::info!("session end: block reason \"{}\" set (taken: {ok})", h.reason());
                }
            }
            // A new refusal overrides a cancel of an earlier query the main loop has not taken
            // yet: the note this refusal sets must not be dropped by that older cancel.
            self.session_cancelled.store(false, Ordering::SeqCst);
            self.refused.store(kind.code(), Ordering::SeqCst);
            self.wake();
        }
        held.is_none()
    }

    /// `WM_ENDSESSION`: whether the app is to quit now, logged. The quit itself is the main
    /// loop's ([`Self::take_end_requested`]), which has the live state. A logoff or shutdown that
    /// goes ahead stops a running capture or preview here, before the process is ended; one that
    /// was cancelled ends the wait of a refused logoff.
    #[cfg_attr(not(any(windows, test)), allow(dead_code))] // the window procedure (Windows) and the tests
    pub(crate) fn on_end_session(&self, window: isize, wparam: usize, lparam: usize) -> bool {
        let state = self.state();
        let kind = end_kind(lparam);
        let quit = end_requests_quit(wparam, lparam);
        if kind == EndKind::Session {
            self.session_waits.store(false, Ordering::SeqCst);
            if wparam == 0 {
                // Windows no longer asks: a refused logoff the main loop has not answered yet
                // (both messages came before its next frame) needs no answer, else its "quit
                // when … is done" would be set after the cancel dropped it.
                let _ = self.refused.compare_exchange(EndKind::Session.code(), 0, Ordering::SeqCst, Ordering::SeqCst);
                self.session_cancelled.store(true, Ordering::SeqCst);
                self.wake();
            }
        }
        let action = if quit {
            "quit through the normal quit path"
        } else if wparam == 0 {
            "none (the session end was cancelled; the app carries on)"
        } else if stop_scanner_now(wparam, lparam, state) {
            "stop the scanner now (Windows ends the process when this returns)"
        } else {
            "none (Windows ends the session; the process ends when this returns)"
        };
        log::info!("WM_ENDSESSION window={window:#x} wParam={wparam:#x} lParam={lparam:#x} kind={kind:?} {state} action={action}");
        if stop_scanner_now(wparam, lparam, state) {
            match self.stop_scanner() {
                Some(true) => log::info!("session end: the scanner was stopped before Windows ends the process"),
                Some(false) => log::warn!("session end: the scanner did not confirm its stop; {MAY_STILL_BE_ON}"),
                None => log::warn!("session end: no scanner stop is set"),
            }
        }
        if quit {
            self.end_requested.store(true, Ordering::SeqCst);
            self.wake();
        }
        quit
    }

    /// `WM_CLOSE` on winit's helper window: the app's normal close flow, like for its window.
    #[cfg_attr(not(any(windows, test)), allow(dead_code))] // the window procedure (Windows) and the tests
    fn on_helper_close(&self, window: isize) {
        log::info!("WM_CLOSE on winit's helper window {window:#x} ({}): handled as a close of the app", self.state());
        self.close_asked.store(true, Ordering::SeqCst);
        self.wake();
    }
}

/// Subclasses the app window's procedure (§ module docs). Without a window (tests) or off
/// Windows this does nothing.
pub fn install(cc: &eframe::CreationContext<'_>, state: Arc<SessionClose>) {
    state.attach(cc.egui_ctx.clone());
    #[cfg(windows)]
    {
        use raw_window_handle::{HasWindowHandle, RawWindowHandle};
        let Ok(handle) = cc.window_handle() else { return };
        let RawWindowHandle::Win32(win32) = handle.as_raw() else { return };
        state.window.store(win32.hwnd.get(), Ordering::SeqCst);
        win32::win32_install(win32.hwnd.get() as _, state);
    }
    #[cfg(not(windows))]
    {
        let _ = (cc, state);
    }
}

/// winit's per-thread helper window ("thread event target", winit 0.30), the only other window
/// subclassed.
#[cfg_attr(not(any(windows, test)), allow(dead_code))]
const WINIT_HELPER_CLASS: &str = "Winit Thread Event Target";

/// Whether a window of the UI thread with this class is winit's helper window.
#[cfg_attr(not(any(windows, test)), allow(dead_code))]
fn is_winit_helper(class: &str) -> bool {
    class == WINIT_HELPER_CLASS
}

#[cfg(windows)]
mod win32 {
    use super::*;
    use std::sync::Mutex;
    use windows_sys::Win32::Foundation::{HWND, LPARAM, LRESULT, WPARAM};
    use windows_sys::Win32::System::Shutdown::{ShutdownBlockReasonCreate, ShutdownBlockReasonDestroy};
    use windows_sys::Win32::System::Threading::{GetCurrentProcessId, GetCurrentThreadId};
    use windows_sys::Win32::UI::WindowsAndMessaging::{
        CallWindowProcW, DefWindowProcW, EnumThreadWindows, EnumWindows, GWLP_WNDPROC, GetClassNameW, GetWindowThreadProcessId, IsWindowVisible, SetWindowLongPtrW,
        WM_CLOSE, WM_ENDSESSION, WM_QUERYENDSESSION, WNDPROC,
    };

    /// One subclassed window: its handle, the procedure it had before, and whether it is the
    /// app's own window (else winit's helper window).
    struct Subclass {
        hwnd: isize,
        previous: WNDPROC,
        main: bool,
    }

    /// The subclassed windows (the app window and winit's helper) and the shared state.
    static SUBCLASSES: Mutex<Vec<Subclass>> = Mutex::new(Vec::new());
    static STATE: Mutex<Option<Arc<SessionClose>>> = Mutex::new(None);

    enum Verdict {
        /// Answered here: the message's result.
        Answer(LRESULT),
        /// Passed on to the previous procedure.
        Forward(WNDPROC),
    }

    /// Answers the session messages and forwards everything else, `WM_CLOSE` of the main window
    /// included, to winit. No lock is held while a previous procedure runs: it may send messages
    /// that come back here.
    unsafe extern "system" fn window_proc(hwnd: HWND, msg: u32, wparam: WPARAM, lparam: LPARAM) -> LRESULT {
        // The app window's query also lists every window of the process (after the lock is let go).
        let mut list_windows = false;
        let verdict = {
            let table = SUBCLASSES.lock().unwrap_or_else(|e| e.into_inner());
            let state = STATE.lock().unwrap_or_else(|e| e.into_inner()).clone();
            match (table.iter().find(|s| s.hwnd == hwnd as isize), state) {
                (Some(sub), Some(state)) => {
                    let id = hwnd as isize;
                    match msg {
                        WM_QUERYENDSESSION => {
                            list_windows = sub.main;
                            Verdict::Answer(state.on_query_end_session(id, lparam as usize) as LRESULT)
                        }
                        // Handled (result 0) for a request to quit; anything else is logged and
                        // left to the default.
                        WM_ENDSESSION if state.on_end_session(id, wparam as usize, lparam as usize) => Verdict::Answer(0),
                        // winit's helper window would be destroyed by this; the app is asked to close.
                        WM_CLOSE if !sub.main => {
                            state.on_helper_close(id);
                            Verdict::Answer(0)
                        }
                        _ => Verdict::Forward(sub.previous),
                    }
                }
                (Some(sub), None) => Verdict::Forward(sub.previous),
                (None, _) => Verdict::Forward(None),
            }
        };
        if list_windows {
            log_process_windows("at WM_QUERYENDSESSION");
        }
        match verdict {
            Verdict::Answer(r) => r,
            Verdict::Forward(Some(prev)) => unsafe { CallWindowProcW(Some(prev), hwnd, msg, wparam, lparam) },
            Verdict::Forward(None) => unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) },
        }
    }

    fn class_name(hwnd: HWND) -> String {
        let mut class = [0u16; 128];
        // SAFETY: the buffer is as long as the length passed.
        let n = unsafe { GetClassNameW(hwnd, class.as_mut_ptr(), class.len() as i32) }.max(0) as usize;
        String::from_utf16_lossy(&class[..n])
    }

    /// Puts `window_proc` in front of `hwnd`'s procedure.
    fn subclass(hwnd: HWND, main: bool, class: &str) {
        let mut table = SUBCLASSES.lock().unwrap_or_else(|e| e.into_inner());
        if table.iter().any(|s| s.hwnd == hwnd as isize) {
            return;
        }
        // SAFETY: `hwnd` is a live window of this thread; the new procedure forwards to the old.
        let previous = unsafe { SetWindowLongPtrW(hwnd, GWLP_WNDPROC, window_proc as *const () as usize as isize) };
        // The previous procedure is a plain function pointer (0 when the call failed).
        let previous: WNDPROC = unsafe { std::mem::transmute::<isize, WNDPROC>(previous) };
        log::info!("session close: window {:#x} class {class:?} subclassed {}", hwnd as isize, if main { "(the app window)" } else { "(winit's helper window)" });
        table.push(Subclass { hwnd: hwnd as isize, previous, main });
    }

    /// The other top-level windows of the UI thread: winit's helper is subclassed, the rest
    /// (the IME window) only logged.
    unsafe extern "system" fn enum_helper(hwnd: HWND, _: LPARAM) -> i32 {
        let class = class_name(hwnd);
        let known = SUBCLASSES.lock().unwrap_or_else(|e| e.into_inner()).iter().any(|s| s.hwnd == hwnd as isize);
        if is_winit_helper(&class) {
            subclass(hwnd, false, &class);
        } else if !known {
            log::info!("session close: window {:#x} class {class:?} of the UI thread left alone", hwnd as isize);
        }
        1
    }

    /// A top-level window of this process, for the log.
    #[derive(Debug)]
    pub(super) struct ProcessWindow {
        pub hwnd: isize,
        pub class: String,
        pub thread: u32,
        pub visible: bool,
    }

    /// Every top-level window of this process, on any thread. A window on another thread that
    /// never handles messages (wgpu's GL "wgpu Device Class" window) makes the Restart Manager fail
    /// with 351 although our windows answer yes; `EnumThreadWindows` of the UI thread never showed
    /// it (Windows check 2026-12-04). Only calls that send no message to the windows (a hung
    /// window would block a `GetWindowText`).
    pub(super) fn process_windows() -> Vec<ProcessWindow> {
        unsafe extern "system" fn collect(hwnd: HWND, list: LPARAM) -> i32 {
            // SAFETY: `list` is the `Vec` passed below, alive for the whole `EnumWindows` call.
            let list = unsafe { &mut *(list as *mut Vec<ProcessWindow>) };
            let mut pid = 0u32;
            // SAFETY: plain queries on a window handle EnumWindows gave us; they send no messages.
            let thread = unsafe { GetWindowThreadProcessId(hwnd, &mut pid) };
            if pid == unsafe { GetCurrentProcessId() } {
                list.push(ProcessWindow { hwnd: hwnd as isize, class: class_name(hwnd), thread, visible: unsafe { IsWindowVisible(hwnd) } != 0 });
            }
            1
        }
        let mut list: Vec<ProcessWindow> = Vec::new();
        // SAFETY: the callback only reads the windows and pushes to `list`, before this returns.
        unsafe { EnumWindows(Some(collect), &mut list as *mut Vec<ProcessWindow> as LPARAM) };
        list
    }

    /// Logs every top-level window of the process: class, thread (the UI thread or another),
    /// visible or hidden, and whether it is subclassed.
    fn log_process_windows(when: &str) {
        let ui = unsafe { GetCurrentThreadId() };
        let subclassed: Vec<isize> = SUBCLASSES.lock().unwrap_or_else(|e| e.into_inner()).iter().map(|s| s.hwnd).collect();
        for w in process_windows() {
            log::info!(
                "session close: {when}: process window {:#x} class {:?} thread {} ({}), {}{}",
                w.hwnd,
                w.class,
                w.thread,
                if w.thread == ui { "the UI thread" } else { "another thread" },
                if w.visible { "visible" } else { "hidden" },
                if subclassed.contains(&w.hwnd) { ", subclassed" } else { "" }
            );
        }
    }

    pub(super) fn win32_install(hwnd: HWND, state: Arc<SessionClose>) {
        *STATE.lock().unwrap_or_else(|e| e.into_inner()) = Some(state);
        subclass(hwnd, true, &class_name(hwnd));
        // winit's other top-level window of this thread (the thread event target).
        // SAFETY: the callback only subclasses or logs; it runs on this thread, before this call
        // returns.
        unsafe { EnumThreadWindows(GetCurrentThreadId(), Some(enum_helper), 0) };
        // Windows of other threads too: one that does not answer fails the Restart Manager.
        log_process_windows("at start");
    }

    /// Sets or removes the shutdown block reason of `hwnd` (a window of this thread: Windows
    /// refuses the call from another thread). True when Windows took it.
    pub(super) fn set_block_reason(hwnd: isize, reason: Option<&str>) -> bool {
        // SAFETY: `hwnd` is the app window, created on this (the UI) thread; the reason is a
        // NUL-terminated UTF-16 string that lives for the call.
        unsafe {
            match reason {
                Some(text) => {
                    let wide: Vec<u16> = text.encode_utf16().chain(std::iter::once(0)).collect();
                    ShutdownBlockReasonCreate(hwnd as HWND, wide.as_ptr()) != 0
                }
                None => ShutdownBlockReasonDestroy(hwnd as HWND) != 0,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    const LOGOFF: usize = 0x8000_0000;
    const CRITICAL: usize = 0x4000_0000;

    fn st(dirty: bool, capture: bool, streaming: bool, busy: bool) -> AppState {
        AppState { dirty, capture, streaming, busy }
    }

    #[test]
    fn an_installer_may_close_only_an_app_with_nothing_unsaved_no_capture_and_no_operation() {
        let clean = AppState::default();
        assert!(query_answer(ENDSESSION_CLOSEAPP, clean), "a clean, idle app closes for the installer");
        assert!(!query_answer(ENDSESSION_CLOSEAPP, st(true, false, false, false)), "unsaved work is never closed without the question");
        // A capture is not clean, also when the project counts as saved (Continue on a saved
        // project changes nothing until the capture ends).
        assert!(!query_answer(ENDSESSION_CLOSEAPP, st(false, true, false, false)));
        assert!(!query_answer(ENDSESSION_CLOSEAPP, st(false, false, false, true)), "a running operation (a save) is never cut off");
        // A preview: the installer waits for the normal quit, which stops it.
        assert!(query_answer(ENDSESSION_CLOSEAPP, st(false, false, true, false)));
        // Other flags next to ENDSESSION_CLOSEAPP do not change the answer.
        assert!(query_answer(ENDSESSION_CLOSEAPP | CRITICAL, clean));
    }

    #[test]
    fn a_logoff_or_shutdown_is_held_by_unsaved_work_a_capture_an_operation_and_a_stream() {
        let clean = AppState::default();
        assert!(query_answer(0, clean), "a clean, idle app lets Windows log off");
        assert!(query_answer(LOGOFF, clean));
        assert_eq!(hold(EndKind::Session, st(true, false, false, false)), Some(Hold::Unsaved));
        assert_eq!(hold(EndKind::Session, st(false, true, true, false)), Some(Hold::Capture));
        assert_eq!(hold(EndKind::Session, st(false, false, false, true)), Some(Hold::Operation));
        // A logoff ends the process as soon as the app says yes: a stream must be stopped first.
        assert_eq!(hold(EndKind::Session, st(false, false, true, false)), Some(Hold::Scanner));
        assert!(!query_answer(LOGOFF, st(false, false, true, false)));
        // A capture comes first, then an operation, then unsaved changes: the Quit question (whose
        // Quit Without Saving would end the app under a running save) waits for the operation.
        assert_eq!(hold(EndKind::Session, st(true, true, true, true)), Some(Hold::Capture));
        assert_eq!(hold(EndKind::Session, st(true, false, true, true)), Some(Hold::Operation));
        assert_eq!(hold(EndKind::CloseApp, st(true, false, false, true)), Some(Hold::Operation));
        assert_eq!(hold(EndKind::Session, st(false, false, true, true)), Some(Hold::Operation));
        assert_eq!(hold(EndKind::Session, st(true, false, true, false)), Some(Hold::Unsaved));
        assert_eq!(end_kind(LOGOFF), EndKind::Session);
        assert_eq!(end_kind(ENDSESSION_CLOSEAPP | LOGOFF), EndKind::CloseApp);
    }

    #[test]
    fn the_reasons_are_short_and_say_what_holds_the_session() {
        assert_eq!(Hold::Unsaved.reason(), "Unsaved changes");
        assert_eq!(Hold::Capture.reason(), "A scan is running");
        assert_eq!(Hold::Scanner.reason(), "Stopping the scanner");
        for h in [Hold::Capture, Hold::Unsaved, Hold::Operation, Hold::Scanner] {
            assert!(h.reason().len() <= 32, "{}", h.reason());
        }
        assert!(Hold::Operation.waits() && Hold::Capture.waits(), "the user ends a capture or an operation, or Windows does");
        assert!(!Hold::Unsaved.waits() && !Hold::Scanner.waits());
    }

    #[test]
    fn the_main_loop_quits_only_when_nothing_holds_and_otherwise_runs_the_close_flow() {
        use EndKind::{CloseApp, Session};
        assert_eq!(response(CloseApp, None, true), Response::Quit);
        assert_eq!(response(CloseApp, Some(Hold::Capture), true), Response::CloseFlow, "a capture that started since the query is stopped first");
        assert_eq!(response(CloseApp, Some(Hold::Unsaved), true), Response::CloseFlow, "changes since the query: the question, never a quit");
        assert_eq!(response(CloseApp, Some(Hold::Operation), true), Response::TellOperationRuns);
        // A refused installer query (the installer has given up already): the close flow (stop,
        // ask), or a word about the operation.
        assert_eq!(response(CloseApp, Some(Hold::Capture), false), Response::CloseFlow);
        assert_eq!(response(CloseApp, Some(Hold::Unsaved), false), Response::CloseFlow);
        assert_eq!(response(CloseApp, Some(Hold::Operation), false), Response::TellOperationRuns);
        assert_eq!(response(CloseApp, None, false), Response::CloseFlow, "a hold gone by now still closes, through the checks");
        // A refused logoff: Windows waits for the user, who may cancel, so a capture goes on.
        assert_eq!(response(Session, Some(Hold::Capture), false), Response::TellCaptureRuns, "never stopped while the logoff may still be cancelled");
        assert_eq!(response(Session, Some(Hold::Operation), false), Response::TellOperationRuns);
        assert_eq!(response(Session, Some(Hold::Unsaved), false), Response::CloseFlow, "the question; nothing is stopped");
        assert_eq!(response(Session, Some(Hold::Scanner), false), Response::CloseFlow, "a preview alone: the normal quit stops it");
        assert_eq!(response(Session, None, false), Response::CloseFlow);
    }

    #[test]
    fn a_logoff_that_goes_ahead_stops_a_running_capture_or_preview_before_the_process_ends() {
        let capture = st(false, true, false, false);
        let preview = st(false, false, true, false);
        assert!(stop_scanner_now(1, 0, capture));
        assert!(stop_scanner_now(1, LOGOFF, preview));
        assert!(stop_scanner_now(1, CRITICAL, capture), "a critical end too");
        assert!(!stop_scanner_now(0, LOGOFF, capture), "a cancelled end: the capture goes on");
        assert!(!stop_scanner_now(1, ENDSESSION_CLOSEAPP, capture), "an installer: the main loop's normal stop");
        assert!(!stop_scanner_now(1, 0, st(true, false, false, true)), "nothing streams");

        let state = SessionClose::new();
        let stops = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let count = stops.clone();
        state.set_scanner_stop(Some(Arc::new(move || {
            count.fetch_add(1, Ordering::SeqCst);
            true
        })));
        // "Shut down anyway" on Windows' screen while a capture runs.
        state.publish(capture);
        assert!(!state.on_query_end_session(0x10, 0));
        assert!(state.session_waits());
        assert!(!state.on_end_session(0x10, 1, 0), "no quit to start: the process ends");
        assert_eq!(stops.load(Ordering::SeqCst), 1, "stopped inside WM_ENDSESSION");
        assert!(!state.session_waits());
        // A cancelled logoff stops nothing.
        assert!(!state.on_end_session(0x10, 0, 0));
        assert_eq!(stops.load(Ordering::SeqCst), 1);
        // An installer's WM_ENDSESSION leaves the stop to the main loop's normal path.
        assert!(state.on_end_session(0x10, 1, ENDSESSION_CLOSEAPP));
        assert_eq!(stops.load(Ordering::SeqCst), 1);
        // A stop that panics is caught (it runs in the window procedure).
        state.set_scanner_stop(Some(Arc::new(|| panic!("driver"))));
        assert_eq!(state.stop_scanner(), Some(false));
        state.set_scanner_stop(None);
        assert_eq!(state.stop_scanner(), None);
    }

    #[test]
    fn the_end_of_the_session_quits_only_when_it_is_going_ahead_for_a_close_request() {
        assert!(end_requests_quit(1, ENDSESSION_CLOSEAPP));
        // wParam FALSE: the session end was cancelled, the app carries on.
        assert!(!end_requests_quit(0, ENDSESSION_CLOSEAPP));
        // A logoff / shutdown going ahead ends the process when the message returns.
        assert!(!end_requests_quit(1, 0));
        assert!(!end_requests_quit(1, LOGOFF));
    }

    #[test]
    fn the_block_reason_follows_the_state_and_goes_when_nothing_holds() {
        // Nothing set: nothing changes (only a refused logoff sets a reason).
        assert_eq!(block_change(None, Some(Hold::Unsaved)), None);
        assert_eq!(block_change(Some(Hold::Capture), Some(Hold::Capture)), None);
        // The capture stopped and left unsaved changes: the reason says so.
        assert_eq!(block_change(Some(Hold::Capture), Some(Hold::Unsaved)), Some(Some(Hold::Unsaved)));
        // Saved: removed.
        assert_eq!(block_change(Some(Hold::Unsaved), None), Some(None));
    }

    #[test]
    fn the_window_procedure_logic_answers_queries_and_ends_the_app_on_wm_endsession() {
        let state = SessionClose::new();
        // Clean: yes to the query, and WM_ENDSESSION asks the app to quit (once).
        assert!(state.on_query_end_session(0x10, ENDSESSION_CLOSEAPP));
        assert!(state.take_refused().is_none() && !state.take_end_requested(), "a yes asks for nothing yet");
        assert!(state.on_end_session(0x10, 1, ENDSESSION_CLOSEAPP));
        assert!(state.take_end_requested());
        assert!(!state.take_end_requested(), "the quit is started once");
        // A cancelled end does nothing.
        assert!(!state.on_end_session(0x10, 0, ENDSESSION_CLOSEAPP));
        assert!(!state.take_end_requested());
        // A capture of a project that counts as saved: no, and the main loop responds.
        state.publish(st(false, true, false, false));
        assert!(!state.on_query_end_session(0x10, ENDSESSION_CLOSEAPP));
        assert_eq!(state.take_refused(), Some(EndKind::CloseApp));
        assert_eq!(*state.blocked.lock().unwrap(), None, "an installer gets no block reason");
        // Dirty: no.
        state.publish(st(true, false, false, false));
        assert!(!state.on_query_end_session(0x10, ENDSESSION_CLOSEAPP));
        assert_eq!(state.take_refused(), Some(EndKind::CloseApp));
        assert_eq!(state.take_refused(), None, "the response is started once");
        // A logoff with unsaved work: no, with a block reason that follows the state.
        assert!(!state.on_query_end_session(0x10, LOGOFF));
        assert_eq!(state.take_refused(), Some(EndKind::Session));
        assert_eq!(*state.blocked.lock().unwrap(), Some(Hold::Unsaved));
        assert_eq!(state.publish(st(true, false, false, false)), None, "unchanged");
        assert_eq!(state.publish(AppState::default()), Some((Hold::Unsaved, None)), "saved: the reason goes");
        assert_eq!(*state.blocked.lock().unwrap(), None);
        assert_eq!(state.publish(st(true, false, false, false)), None, "gone for good until the next refused logoff");
        // A logoff of a clean app: yes, the process ends after WM_ENDSESSION; no quit request.
        state.publish(AppState::default());
        assert!(state.on_query_end_session(0x10, LOGOFF));
        assert!(!state.on_end_session(0x10, 1, LOGOFF));
        assert!(state.take_refused().is_none() && !state.take_end_requested());
        // A close sent to winit's helper window runs the app's close flow.
        state.on_helper_close(0x20);
        assert!(state.take_close_asked());
        assert!(!state.take_close_asked());
    }

    #[test]
    fn an_operation_that_held_a_logoff_hands_over_to_the_stream_it_leaves() {
        let state = SessionClose::new();
        state.publish(st(false, false, true, true));
        assert!(!state.on_query_end_session(0x10, 0));
        assert_eq!(*state.blocked.lock().unwrap(), Some(Hold::Operation));
        assert!(state.session_waits());
        // The operation ended; the preview still streams: the reason changes, and the main loop
        // sees an operation hand over to a hold that starts the close flow.
        let (before, after) = state.publish(st(false, false, true, false)).unwrap();
        assert_eq!((before, after), (Hold::Operation, Some(Hold::Scanner)));
        assert!(hands_over(before, after));
        // An operation (a save) that leaves nothing at all: the close flow closes the clean app,
        // so Windows can go on (else its screen would keep listing ScanCraft).
        let state = SessionClose::new();
        state.publish(st(true, false, false, true));
        assert!(!state.on_query_end_session(0x10, 0));
        let (before, after) = state.publish(AppState::default()).unwrap();
        assert_eq!((before, after), (Hold::Operation, None));
        assert!(hands_over(before, after));
        // A capture that held it and left unsaved changes: the Quit question.
        assert!(hands_over(Hold::Capture, Some(Hold::Unsaved)));
        assert!(!hands_over(Hold::Capture, Some(Hold::Operation)), "a save started after the stop: still waiting");
        assert!(!hands_over(Hold::Unsaved, None), "the question's own answer closes the app");
        // A cancelled logoff ends the wait: nothing hands over any more.
        let state = SessionClose::new();
        state.publish(st(false, false, false, true));
        assert!(!state.on_query_end_session(0x10, 0));
        assert!(!state.on_end_session(0x10, 0, 0));
        assert!(!state.session_waits(), "Windows no longer waits");
    }

    #[test]
    fn a_cancelled_logoff_is_reported_once_to_drop_the_apps_note() {
        // The note "Windows asked to close ScanCraft · quit when … is done" stayed for the rest
        // of the operation after Windows cancelled the logoff (review finding): the main loop
        // takes this flag and drops it.
        let state = SessionClose::new();
        state.publish(st(false, false, false, true));
        assert!(!state.on_query_end_session(0x10, LOGOFF));
        assert!(!state.take_session_cancelled(), "refused, not cancelled yet");
        assert!(!state.on_end_session(0x10, 0, LOGOFF));
        assert!(state.take_session_cancelled());
        assert!(!state.take_session_cancelled(), "taken once");
        // A logoff or shutdown that goes ahead, and an installer's answer, cancel nothing.
        assert!(!state.on_end_session(0x10, 1, LOGOFF));
        state.on_end_session(0x10, 0, ENDSESSION_CLOSEAPP);
        state.on_end_session(0x10, 1, ENDSESSION_CLOSEAPP);
        assert!(!state.take_session_cancelled());
    }

    /// The main loop's order for these flags (`main.rs`): drop the note on a cancel, then
    /// answer a refusal (which sets the note again for an operation). Returns (note dropped,
    /// refusal answered).
    fn main_loop_frame(state: &SessionClose) -> (bool, Option<EndKind>) {
        (state.take_session_cancelled(), state.take_refused())
    }

    #[test]
    fn a_logoff_refused_and_cancelled_before_one_frame_leaves_nothing_to_answer() {
        // Review finding: a refused WM_QUERYENDSESSION and the cancelling WM_ENDSESSION(FALSE)
        // both handled before the next frame; the main loop dropped the (not yet set) note and
        // then answered the refusal, which set "quit when … is done" again for good.
        let state = SessionClose::new();
        state.publish(st(false, false, false, true));
        assert!(!state.on_query_end_session(0x10, LOGOFF));
        assert!(!state.on_end_session(0x10, 0, LOGOFF));
        assert_eq!(main_loop_frame(&state), (true, None), "cancelled: no answer, so no note");
        assert_eq!(main_loop_frame(&state), (false, None));
        // A new refused query after a cancel the main loop has not taken yet: the new query is
        // answered, and the older cancel does not drop the note that answer sets.
        assert!(!state.on_query_end_session(0x10, LOGOFF));
        assert!(!state.on_end_session(0x10, 0, LOGOFF));
        assert!(!state.on_query_end_session(0x10, LOGOFF));
        assert_eq!(main_loop_frame(&state), (false, Some(EndKind::Session)));
        // A cancelled logoff leaves a refused installer query alone (the installer still waits).
        assert!(!state.on_query_end_session(0x10, ENDSESSION_CLOSEAPP));
        assert!(!state.on_end_session(0x10, 0, LOGOFF));
        assert_eq!(main_loop_frame(&state), (true, Some(EndKind::CloseApp)));
    }

    #[test]
    fn a_save_after_a_logoff_held_only_by_unsaved_changes_never_closes_the_app() {
        // A logoff held by unsaved changes does not wait: the Quit question's own answer closes
        // the app. The user cancels that question (Windows may still wait on its screen) and saves
        // with Ctrl+S: the block reason goes Unsaved -> Operation (the save) -> none. The main
        // loop's hand-over must not close the app then (Windows check 2026-12-04, review).
        let state = SessionClose::new();
        state.publish(st(true, false, false, false));
        assert!(!state.on_query_end_session(0x10, 0));
        let (before, after) = state.publish(st(true, false, false, true)).unwrap();
        assert_eq!((before, after), (Hold::Unsaved, Some(Hold::Operation)));
        assert!(!(state.session_waits() && hands_over(before, after)));
        let (before, after) = state.publish(AppState::default()).unwrap();
        assert_eq!((before, after), (Hold::Operation, None));
        assert!(!(state.session_waits() && hands_over(before, after)), "a save the user started closed the app by itself");
        assert!(!state.take_hand_over(before, after));
    }

    #[test]
    fn the_close_flow_takes_over_once_and_a_later_save_never_closes_the_app() {
        // A capture held the logoff and left unsaved changes: the close flow takes over (the Quit
        // question). The user cancels it and saves: that save must not close the app.
        let state = SessionClose::new();
        state.publish(st(false, true, false, false));
        assert!(!state.on_query_end_session(0x10, 0));
        let (before, after) = state.publish(st(true, false, false, false)).unwrap();
        assert!(state.take_hand_over(before, after), "the capture ended: the Quit question");
        assert!(!state.session_waits(), "the close flow has it now");
        let (before, after) = state.publish(st(true, false, false, true)).unwrap();
        assert!(!state.take_hand_over(before, after));
        let (before, after) = state.publish(AppState::default()).unwrap();
        assert_eq!((before, after), (Hold::Operation, None));
        assert!(!state.take_hand_over(before, after), "the user's save closed the app");
        // A capture, then a save started after its stop, then nothing: one hand-over at the end.
        let state = SessionClose::new();
        state.publish(st(false, true, false, false));
        assert!(!state.on_query_end_session(0x10, 0));
        let (before, after) = state.publish(st(true, false, false, true)).unwrap();
        assert!(!state.take_hand_over(before, after), "still an operation: Windows keeps waiting");
        let (before, after) = state.publish(AppState::default()).unwrap();
        assert!(state.take_hand_over(before, after));
        // An installer's refusal never waits.
        let state = SessionClose::new();
        state.publish(st(false, false, false, true));
        assert!(!state.on_query_end_session(0x10, ENDSESSION_CLOSEAPP));
        assert!(!state.session_waits());
    }

    /// Warnings review, scanner-5: the warning belongs to its scanner. Scanner A's unconfirmed
    /// stop is not cleared by scanner B's confirmed stop, the text names the scanner (never its
    /// serial number), and the advice fits the scanner that is connected: "Disconnect" only
    /// reaches the connected one, for another scanner it says to connect to it or switch it off.
    #[test]
    fn an_unconfirmed_stop_belongs_to_its_scanner() {
        let stops = ScannerStops::default();
        // Scanner A's stop is not confirmed.
        let a = StopReport { shared: stops.shared.clone(), scanner: "serial-A".into(), name: "POP 4 (Wi-Fi 192.168.1.20)".into() };
        a.done(Err(DriverError::Other("no answer".into())));
        assert!(stops.unconfirmed());
        // A is connected: Disconnect sends its stop again.
        let warning = stops.warning(Some("serial-A")).expect("A's stop is open");
        assert!(warning.contains("POP 4 (Wi-Fi 192.168.1.20)"), "it names the scanner: {warning}");
        assert!(warning.contains("Disconnect to send the stop again"), "{warning}");
        assert!(!warning.contains("serial-A"), "never the serial number: {warning}");
        // Scanner B is connected, used and stopped correctly: A's warning stays, and its advice
        // does not point at B's Disconnect (that would reach B, not A).
        let b = StopReport { shared: stops.shared.clone(), scanner: "serial-B".into(), name: "POP 4 (USB)".into() };
        b.done(Ok(()));
        assert!(stops.unconfirmed(), "B's stop does not clear A's");
        assert_eq!(stops.unconfirmed_names(), vec!["POP 4 (Wi-Fi 192.168.1.20)".to_string()]);
        let warning = stops.warning(Some("serial-B")).expect("A's stop is still open");
        assert!(warning.contains("POP 4 (Wi-Fi 192.168.1.20)"), "{warning}");
        assert!(!warning.contains("Disconnect to send the stop again"), "B's Disconnect would not reach A: {warning}");
        assert!(warning.contains("Connect to it"), "{warning}");
        // B's own stop open while B is connected: its advice is Disconnect again.
        b.done(Err(DriverError::Other("no answer".into())));
        let warning = stops.warning(Some("serial-B")).expect("both open");
        assert!(warning.contains("POP 4 (Wi-Fi 192.168.1.20)") && warning.contains("POP 4 (USB)"), "{warning}");
        assert!(warning.contains("Disconnect to send the stop again") && warning.contains("Connect to it"), "one advice per scanner: {warning}");
        // Nothing connected: connect to the scanner or switch it off.
        let warning = stops.warning(None).expect("both open");
        assert!(warning.contains("POP 4 (Wi-Fi 192.168.1.20)") && warning.contains("POP 4 (USB)"), "{warning}");
        assert!(!warning.contains("Disconnect"), "{warning}");
        // A's own confirmed stop clears only A's entry.
        a.done(Ok(()));
        assert!(stops.unconfirmed());
        assert!(!stops.own_stop_open(Some("serial-A")), "A's own entry is gone");
        assert!(stops.own_stop_open(Some("serial-B")), "B's stays");
        let warning = stops.warning(Some("serial-A")).expect("B's stop is still open");
        assert!(!warning.contains("POP 4 (Wi-Fi 192.168.1.20)"), "A is no longer named: {warning}");
        assert!(warning.contains("POP 4 (USB)") && warning.contains("Connect to it"), "{warning}");
        b.done(Ok(()));
        assert!(!stops.unconfirmed());
        assert!(stops.warning(Some("serial-B")).is_none());
    }

/// Second review, finding 12: "a disconnect waits for the stops asked for before it" had no
/// test — taking the rule out left every test green. A later stop's disconnect must not touch
/// its scanner while an earlier stop still runs (here: on another scanner, whose device lock
/// would not serialize them).
#[test]
fn a_disconnect_waits_for_the_stops_asked_before_it() {
    /// A simulator that logs every call and whose first `stop_scan` blocks until released.
    struct LoggingDevice {
        inner: scancraft_driver::MockDevice,
        log: Arc<std::sync::Mutex<Vec<String>>>,
        label: String,
        release: Arc<tokio::sync::Notify>,
        block_first_stop: Arc<AtomicBool>,
    }

    #[async_trait::async_trait]
    impl scancraft_driver::ScannerDevice for LoggingDevice {
        fn info(&self) -> &scancraft_driver::DeviceInfo {
            self.inner.info()
        }
        fn capabilities(&self) -> &scancraft_driver::ScannerCapabilities {
            self.inner.capabilities()
        }
        async fn start_preview(&mut self) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::PreviewFrame>, DriverError> {
            self.inner.start_preview().await
        }
        async fn stop_preview(&mut self) -> Result<(), DriverError> {
            self.log.lock().unwrap().push(format!("{}:stop_preview", self.label));
            self.inner.stop_preview().await
        }
        async fn start_scan(&mut self, c: &scancraft_driver::ScanConfig) -> Result<scancraft_driver::ScanFrames, DriverError> {
            self.inner.start_scan(c).await
        }
        async fn pause_scan(&mut self) -> Result<(), DriverError> {
            self.inner.pause_scan().await
        }
        async fn resume_scan(&mut self) -> Result<(), DriverError> {
            self.inner.resume_scan().await
        }
        async fn stop_scan(&mut self) -> Result<(), DriverError> {
            self.log.lock().unwrap().push(format!("{}:stop_scan", self.label));
            if self.block_first_stop.swap(false, Ordering::SeqCst) {
                self.release.notified().await;
            }
            self.inner.stop_scan().await
        }
        fn imu_stream(&mut self) -> Option<tokio::sync::broadcast::Receiver<scancraft_core::ImuSample>> {
            self.inner.imu_stream()
        }
        async fn set_parameter(&mut self, p: scancraft_driver::DeviceParam) -> Result<(), DriverError> {
            self.inner.set_parameter(p).await
        }
        async fn disconnect(&mut self) -> Result<(), DriverError> {
            self.log.lock().unwrap().push(format!("{}:disconnect", self.label));
            self.inner.disconnect().await
        }
    }

    fn logging_device(label: &str, block_first_stop: bool) -> (SharedDevice, Arc<std::sync::Mutex<Vec<String>>>, Arc<tokio::sync::Notify>) {
        let log = Arc::new(std::sync::Mutex::new(Vec::new()));
        let release = Arc::new(tokio::sync::Notify::new());
        let inner = scancraft_driver::MockDevice::new(scancraft_driver::DeviceTransport::Virtual { name: label.into() });
        let dev = LoggingDevice { inner, log: log.clone(), label: label.into(), release: release.clone(), block_first_stop: Arc::new(AtomicBool::new(block_first_stop)) };
        (Arc::new(tokio::sync::Mutex::new(Box::new(dev) as Box<dyn scancraft_driver::ScannerDevice>)), log, release)
    }

    let rt = tokio::runtime::Builder::new_multi_thread().worker_threads(2).enable_all().build().unwrap();
    let stops = ScannerStops::default();
    let report = |scanner: &str| StopReport { shared: stops.shared.clone(), scanner: scanner.into(), name: scanner.into() };
    let (device_a, log_a, release_a) = logging_device("A", true);
    let (device_b, log_b, _) = logging_device("B", false);
    // The first stop runs and blocks inside scanner A's stop.
    let first = report("A").begin();
    let a_done = Arc::new(AtomicBool::new(false));
    let task_a = {
        let (device, done) = (device_a.clone(), a_done.clone());
        rt.spawn(async move {
            first.disconnect(&device).await;
            done.store(true, Ordering::SeqCst);
        })
    };
    let t0 = Instant::now();
    while log_a.lock().unwrap().is_empty() {
        assert!(t0.elapsed() < Duration::from_secs(10), "the first stop never reached the scanner");
        std::thread::sleep(Duration::from_millis(2));
    }
    // A later stop's disconnect (scanner B) must wait for it, not touch B meanwhile.
    let second = report("B").begin();
    let b_done = Arc::new(AtomicBool::new(false));
    let task_b = {
        let (device, done) = (device_b.clone(), b_done.clone());
        rt.spawn(async move {
            second.disconnect(&device).await;
            done.store(true, Ordering::SeqCst);
        })
    };
    std::thread::sleep(Duration::from_millis(200));
    assert!(log_b.lock().unwrap().is_empty(), "B's disconnect overtook the earlier stop: {:?}", log_b.lock().unwrap());
    assert!(!b_done.load(Ordering::SeqCst));
    // The first stop ends: B's disconnect runs now, after it.
    release_a.notify_one();
    rt.block_on(task_a).unwrap();
    rt.block_on(task_b).unwrap();
    assert!(a_done.load(Ordering::SeqCst) && b_done.load(Ordering::SeqCst));
    assert_eq!(log_a.lock().unwrap().as_slice(), &["A:stop_scan", "A:stop_preview", "A:disconnect"]);
    assert_eq!(log_b.lock().unwrap().as_slice(), &["B:stop_scan", "B:stop_preview", "B:disconnect"]);
}

    #[test]
    fn only_winits_helper_window_is_subclassed_next_to_the_app_window() {
        assert!(is_winit_helper("Winit Thread Event Target"));
        assert!(!is_winit_helper("IME"), "the thread's IME window keeps its own procedure");
        assert!(!is_winit_helper("Window Class"));
    }

    /// The window list names windows of every thread of the process, not just the UI thread's:
    /// wgpu's GL window lives on a thread of its own (Windows check 2026-12-04, item 5).
    #[cfg(windows)]
    #[test]
    fn the_window_list_names_windows_of_other_threads_of_the_process() {
        use windows_sys::Win32::System::Threading::GetCurrentThreadId;
        use windows_sys::Win32::UI::WindowsAndMessaging::{CreateWindowExW, DestroyWindow, WS_POPUP};
        let (tx, rx) = std::sync::mpsc::channel();
        let (done_tx, done_rx) = std::sync::mpsc::channel::<()>();
        let owner = std::thread::spawn(move || {
            let class: Vec<u16> = "STATIC\0".encode_utf16().collect();
            // SAFETY: a hidden pop-up of the system class STATIC, destroyed on this thread below.
            let hwnd = unsafe {
                CreateWindowExW(0, class.as_ptr(), std::ptr::null(), WS_POPUP, 0, 0, 1, 1, std::ptr::null_mut(), std::ptr::null_mut(), std::ptr::null_mut(), std::ptr::null())
            };
            tx.send((hwnd as isize, unsafe { GetCurrentThreadId() })).unwrap();
            done_rx.recv().unwrap();
            unsafe { DestroyWindow(hwnd) };
        });
        let (hwnd, thread) = rx.recv().unwrap();
        assert_ne!(hwnd, 0, "the window was not created");
        let list = win32::process_windows();
        let found = list.iter().find(|w| w.hwnd == hwnd);
        done_tx.send(()).unwrap();
        owner.join().unwrap();
        let found = found.unwrap_or_else(|| panic!("the other thread's window is missing: {list:?}"));
        assert!(found.class.eq_ignore_ascii_case("static"), "{found:?}");
        assert_eq!(found.thread, thread);
        assert_ne!(found.thread, unsafe { GetCurrentThreadId() });
        assert!(!found.visible);
    }

    #[test]
    fn the_state_survives_the_trip_through_the_atomic() {
        for b in 0..16u8 {
            assert_eq!(AppState::from_bits(b).bits(), b);
        }
    }

    #[test]
    fn an_end_request_wakes_the_event_loop() {
        // WM_ENDSESSION arrives in the window procedure between frames: without a repaint
        // request an idle app would not take its quit path until the next mouse movement.
        let ctx = egui::Context::default();
        let wakes = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let count = wakes.clone();
        ctx.set_request_repaint_callback(move |_| {
            count.fetch_add(1, Ordering::SeqCst);
        });
        let state = SessionClose::new();
        state.attach(ctx);
        assert!(state.on_end_session(1, 1, ENDSESSION_CLOSEAPP));
        assert!(wakes.load(Ordering::SeqCst) > 0);
    }

    #[test]
    fn a_refused_query_wakes_the_event_loop_for_its_close_flow() {
        // The window procedure answers "no" and returns without passing the message to winit,
        // so without a repaint request the close flow would only start on the next mouse or
        // keyboard event.
        let ctx = egui::Context::default();
        let wakes = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let count = wakes.clone();
        ctx.set_request_repaint_callback(move |_| {
            count.fetch_add(1, Ordering::SeqCst);
        });
        let state = SessionClose::new();
        state.attach(ctx.clone());
        state.publish(st(true, false, false, false));
        assert!(!state.on_query_end_session(1, ENDSESSION_CLOSEAPP));
        assert_eq!(state.take_refused(), Some(EndKind::CloseApp));
        assert!(wakes.load(Ordering::SeqCst) > 0, "the close flow starts now, not at the next click");
    }
}
