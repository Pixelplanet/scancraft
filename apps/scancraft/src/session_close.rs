//! Closing ScanCraft for a Windows installer.
//!
//! Setup's "CloseApplications" (Inno Setup, through the Windows Restart Manager) asks a running
//! GUI app to close the way Microsoft documents for the Restart Manager: `WM_QUERYENDSESSION`
//! with `ENDSESSION_CLOSEAPP` in `lParam`, and when the app answers yes, **`WM_ENDSESSION`** with
//! `wParam` TRUE and the same `lParam`. The app is expected to save what it must and exit on
//! `WM_ENDSESSION`; the manager then waits for the process to end. An answer of no fails
//! `RmShutdown` **at once** with `ERROR_FAIL_SHUTDOWN` (351), without any waiting.
//! winit answers none of these messages (`DefWindowProc` says yes and does nothing), so this
//! module subclasses the window procedure:
//!
//! - `WM_QUERYENDSESSION`: yes when no project has unsaved changes, else no, and the app opens
//!   its normal Save / Discard / Cancel question ([`SessionClose::take_refused`]);
//! - `WM_ENDSESSION` (TRUE, `ENDSESSION_CLOSEAPP`): the app quits through its normal quit path
//!   ([`SessionClose::take_end_requested`], then `quit_without_saving`): a running capture is
//!   stopped through the normal stop first, never by dropping the stream. If something changed
//!   between the query and this message the app asks instead of quitting ([`end_action`]);
//! - every one of these messages is logged (`log::info!`, one line each) with `lParam`, the
//!   dirty state and the answer, so a run on Windows can be read from the log file.
//!
//! winit also creates a second, visible top-level window per event loop (zero size, layered, the
//! "thread event target"). It is subclassed with the same procedure, so whichever window the
//! Restart Manager talks to gives the same answer, and a `WM_CLOSE` sent to it is treated like
//! the one for the main window instead of destroying winit's helper window.
//!
//! The main window still handles `WM_CLOSE` itself, so an unsaved project is never closed
//! without the question, however the close was asked for.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

/// What Windows' session query and the window's close request share: whether there is unsaved
/// work (updated every frame), whether an installer was told "not now", and the app's egui
/// context, so a refused close can wake the event loop for the question.
#[derive(Default)]
pub struct SessionClose {
    dirty: AtomicBool,
    refused: AtomicBool,
    /// `WM_ENDSESSION` (TRUE, `ENDSESSION_CLOSEAPP`) arrived: the app is to quit now.
    end_requested: AtomicBool,
    ctx: Mutex<Option<egui::Context>>,
}

impl SessionClose {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    /// The app's egui context: a refused close request arrives on the UI thread between frames
    /// (the window procedure returns "no" without passing the message to winit), so nothing else
    /// would repaint the window and show the Save / Discard / Cancel question.
    pub fn attach(&self, ctx: egui::Context) {
        *self.ctx.lock().unwrap_or_else(|e| e.into_inner()) = Some(ctx);
    }

    /// Records whether any open project has unsaved changes (read by the window procedure when
    /// an installer asks to close).
    pub fn set_dirty(&self, dirty: bool) {
        self.dirty.store(dirty, Ordering::SeqCst);
    }

    /// Tells an installer "not now" and wakes the event loop so the app asks its normal question.
    #[cfg_attr(not(any(windows, test)), allow(dead_code))] // the window procedure (Windows) and the test
    fn refuse(&self) {
        self.refused.store(true, Ordering::SeqCst);
        self.wake();
    }

    /// A close request was refused because of unsaved changes: the app asks its normal question.
    pub fn take_refused(&self) -> bool {
        self.refused.swap(false, Ordering::SeqCst)
    }

    /// The Restart Manager told the app to end (`WM_ENDSESSION`): the app takes its normal quit
    /// path ([`end_action`] says which).
    pub fn take_end_requested(&self) -> bool {
        self.end_requested.swap(false, Ordering::SeqCst)
    }

    fn wake(&self) {
        if let Some(ctx) = self.ctx.lock().unwrap_or_else(|e| e.into_inner()).as_ref() {
            ctx.request_repaint();
        }
    }

    /// `WM_QUERYENDSESSION`: the answer for the window procedure (`None`: not a request to close
    /// the app, leave it to the default), logged with what it was based on. A no also asks the
    /// app to show its question.
    #[cfg_attr(not(any(windows, test)), allow(dead_code))] // the window procedure (Windows) and the tests
    fn on_query_end_session(&self, window: isize, lparam: usize) -> Option<bool> {
        let dirty = self.dirty.load(Ordering::SeqCst);
        let answer = query_answer(lparam, dirty);
        log::info!("WM_QUERYENDSESSION window={window:#x} lParam={lparam:#x} dirty={dirty} answer={}", answer_text(answer));
        if answer == Some(false) {
            self.refuse();
        }
        answer
    }

    /// `WM_ENDSESSION`: whether the app is to quit now, logged. The quit itself is the main
    /// loop's ([`Self::take_end_requested`]), which has the live state.
    #[cfg_attr(not(any(windows, test)), allow(dead_code))] // the window procedure (Windows) and the tests
    fn on_end_session(&self, window: isize, wparam: usize, lparam: usize) -> bool {
        let dirty = self.dirty.load(Ordering::SeqCst);
        let quit = end_requests_quit(wparam, lparam);
        log::info!("WM_ENDSESSION window={window:#x} wParam={wparam:#x} lParam={lparam:#x} dirty={dirty} action={}", if quit { "quit through the normal quit path" } else { "none" });
        if quit {
            self.end_requested.store(true, Ordering::SeqCst);
            self.wake();
        }
        quit
    }

    /// `WM_CLOSE` on one of winit's helper windows: the app is asked to close like for its main
    /// window (a close request is routed by the main loop; here the dirty state decides).
    #[cfg_attr(not(any(windows, test)), allow(dead_code))] // the window procedure (Windows) and the tests
    fn on_helper_close(&self, window: isize) {
        let dirty = self.dirty.load(Ordering::SeqCst);
        log::info!("WM_CLOSE on a helper window {window:#x} dirty={dirty}: handled as a close of the app");
        if dirty {
            self.refuse();
        } else {
            self.end_requested.store(true, Ordering::SeqCst);
            self.wake();
        }
    }
}

/// The installer's session end (`ENDSESSION_CLOSEAPP` in `lParam`).
#[cfg_attr(not(any(windows, test)), allow(dead_code))]
pub const ENDSESSION_CLOSEAPP: usize = 1;

/// What the app does when the Restart Manager's `WM_ENDSESSION` says to end.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EndAction {
    /// Nothing is unsaved: quit through the normal path (a running capture stopped first).
    Quit,
    /// Something changed since the query said yes: the normal Save / Discard / Cancel question
    /// instead, never a quit that loses work (the manager then reports the app as still
    /// running).
    AskToSave,
}

/// The answer to `WM_QUERYENDSESSION`: `None` when it is not a request to close the app
/// (`ENDSESSION_CLOSEAPP` not set: a logoff or shutdown stays with the system's default),
/// otherwise yes only when closing now loses nothing. With unsaved changes the answer is no, so
/// the Restart Manager fails at once and the app asks the normal Save / Discard / Cancel
/// question instead.
pub fn query_answer(lparam: usize, dirty: bool) -> Option<bool> {
    (lparam & ENDSESSION_CLOSEAPP != 0).then_some(!dirty)
}

/// Whether `WM_ENDSESSION` says the app is to end now: `wParam` TRUE (the session does end; FALSE
/// says an earlier "yes" was overruled and the app carries on) with `ENDSESSION_CLOSEAPP`.
pub fn end_requests_quit(wparam: usize, lparam: usize) -> bool {
    wparam != 0 && lparam & ENDSESSION_CLOSEAPP != 0
}

/// What the main loop does with an end request, from the live dirty state.
pub fn end_action(dirty: bool) -> EndAction {
    if dirty {
        EndAction::AskToSave
    } else {
        EndAction::Quit
    }
}

fn answer_text(answer: Option<bool>) -> &'static str {
    match answer {
        Some(true) => "yes (nothing unsaved)",
        Some(false) => "no (unsaved changes)",
        None => "default (not a close-application request)",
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
        win32_install(win32.hwnd.get() as _, state);
    }
    #[cfg(not(windows))]
    {
        let _ = (cc, state);
    }
}

#[cfg(windows)]
mod win32 {
    use super::*;
    use std::sync::Mutex;
    use windows_sys::Win32::Foundation::{HWND, LPARAM, LRESULT, WPARAM};
    use windows_sys::Win32::System::Threading::GetCurrentThreadId;
    use windows_sys::Win32::UI::WindowsAndMessaging::{
        CallWindowProcW, DefWindowProcW, EnumThreadWindows, GWLP_WNDPROC, GetClassNameW, SetWindowLongPtrW, WM_CLOSE, WM_ENDSESSION, WM_QUERYENDSESSION,
        WNDPROC,
    };

    /// One subclassed window: its handle, the procedure it had before, and whether it is the
    /// app's own window (else one of winit's helper windows).
    struct Subclass {
        hwnd: isize,
        previous: WNDPROC,
        main: bool,
    }

    /// The subclassed windows (a GUI app has one window and winit's helper) and the shared state.
    static SUBCLASSES: Mutex<Vec<Subclass>> = Mutex::new(Vec::new());
    static STATE: Mutex<Option<Arc<SessionClose>>> = Mutex::new(None);

    enum Verdict {
        /// Answered here: the message's result.
        Answer(LRESULT),
        /// Passed on to the previous procedure.
        Forward(WNDPROC),
    }

    /// Answers the Restart Manager's messages and forwards everything else, `WM_CLOSE` of the
    /// main window included, to winit. No lock is held while a previous procedure runs: it may
    /// send messages that come back here.
    unsafe extern "system" fn window_proc(hwnd: HWND, msg: u32, wparam: WPARAM, lparam: LPARAM) -> LRESULT {
        let verdict = {
            let table = SUBCLASSES.lock().unwrap_or_else(|e| e.into_inner());
            let state = STATE.lock().unwrap_or_else(|e| e.into_inner()).clone();
            match (table.iter().find(|s| s.hwnd == hwnd as isize), state) {
                (Some(sub), Some(state)) => {
                    let id = hwnd as isize;
                    match msg {
                        WM_QUERYENDSESSION => match state.on_query_end_session(id, lparam as usize) {
                            Some(yes) => Verdict::Answer(yes as LRESULT),
                            None => Verdict::Forward(sub.previous),
                        },
                        // Handled (result 0) for a request to end; anything else is the default's.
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
        match verdict {
            Verdict::Answer(r) => r,
            Verdict::Forward(Some(prev)) => unsafe { CallWindowProcW(Some(prev), hwnd, msg, wparam, lparam) },
            Verdict::Forward(None) => unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) },
        }
    }

    /// Puts `window_proc` in front of `hwnd`'s procedure.
    fn subclass(hwnd: HWND, main: bool) {
        let mut table = SUBCLASSES.lock().unwrap_or_else(|e| e.into_inner());
        if table.iter().any(|s| s.hwnd == hwnd as isize) {
            return;
        }
        // SAFETY: `hwnd` is a live window of this thread; the new procedure forwards to the old.
        let previous = unsafe { SetWindowLongPtrW(hwnd, GWLP_WNDPROC, window_proc as *const () as usize as isize) };
        // The previous procedure is a plain function pointer (0 when the call failed).
        let previous: WNDPROC = unsafe { std::mem::transmute::<isize, WNDPROC>(previous) };
        let mut class = [0u16; 128];
        let n = unsafe { GetClassNameW(hwnd, class.as_mut_ptr(), class.len() as i32) }.max(0) as usize;
        log::info!("session close: window {:#x} class {:?} {}", hwnd as isize, String::from_utf16_lossy(&class[..n]), if main { "(the app window)" } else { "(helper window)" });
        table.push(Subclass { hwnd: hwnd as isize, previous, main });
    }

    unsafe extern "system" fn enum_helper(hwnd: HWND, _: LPARAM) -> i32 {
        subclass(hwnd, false);
        1
    }

    pub(super) fn win32_install(hwnd: HWND, state: Arc<SessionClose>) {
        *STATE.lock().unwrap_or_else(|e| e.into_inner()) = Some(state);
        subclass(hwnd, true);
        // winit's other top-level window of this thread (the thread event target).
        // SAFETY: the callback only subclasses; it runs on this thread, before this call returns.
        unsafe { EnumThreadWindows(GetCurrentThreadId(), Some(enum_helper), 0) };
    }
}

#[cfg(windows)]
use win32::win32_install;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_installer_may_close_only_a_project_with_nothing_unsaved() {
        assert_eq!(query_answer(ENDSESSION_CLOSEAPP, false), Some(true), "a clean project closes for the installer");
        assert_eq!(query_answer(ENDSESSION_CLOSEAPP, true), Some(false), "unsaved work is never closed without the question");
        // Not a close-application request (a logoff or shutdown): left to the system's default.
        assert_eq!(query_answer(0, false), None);
        assert_eq!(query_answer(0x8000_0000, true), None, "ENDSESSION_LOGOFF alone");
        // Other flags next to ENDSESSION_CLOSEAPP do not change the answer.
        assert_eq!(query_answer(ENDSESSION_CLOSEAPP | 0x4000_0000, false), Some(true));
    }

    #[test]
    fn the_end_of_the_session_quits_only_when_it_is_going_ahead_for_a_close_request() {
        // The Restart Manager's WM_ENDSESSION: wParam TRUE, ENDSESSION_CLOSEAPP.
        assert!(end_requests_quit(1, ENDSESSION_CLOSEAPP));
        // wParam FALSE: the session end was cancelled, the app carries on.
        assert!(!end_requests_quit(0, ENDSESSION_CLOSEAPP));
        // A logoff / shutdown (no CLOSEAPP) is the system's business, not the installer's.
        assert!(!end_requests_quit(1, 0));
        assert!(!end_requests_quit(1, 0x8000_0000));
        // At the end the live state decides: never a quit that loses work.
        assert_eq!(end_action(false), EndAction::Quit);
        assert_eq!(end_action(true), EndAction::AskToSave);
    }

    #[test]
    fn the_window_procedure_logic_answers_queries_and_ends_the_app_on_wm_endsession() {
        let state = SessionClose::new();
        // Clean: yes to the query, and WM_ENDSESSION asks the app to quit (once).
        assert_eq!(state.on_query_end_session(0x10, ENDSESSION_CLOSEAPP), Some(true));
        assert!(!state.take_refused() && !state.take_end_requested(), "a yes asks for nothing yet");
        assert!(state.on_end_session(0x10, 1, ENDSESSION_CLOSEAPP));
        assert!(state.take_end_requested());
        assert!(!state.take_end_requested(), "the quit is started once");
        // A cancelled end does nothing.
        assert!(!state.on_end_session(0x10, 0, ENDSESSION_CLOSEAPP));
        assert!(!state.take_end_requested());
        // Dirty: no to the query, and the app is asked to show its question.
        state.set_dirty(true);
        assert_eq!(state.on_query_end_session(0x10, ENDSESSION_CLOSEAPP), Some(false));
        assert!(state.take_refused());
        // A logoff query is not answered here.
        assert_eq!(state.on_query_end_session(0x10, 0), None);
        assert!(!state.take_refused());
        // A close sent to winit's helper window is a close of the app: a quit when clean, the
        // question when not.
        state.on_helper_close(0x20);
        assert!(state.take_refused() && !state.take_end_requested());
        state.set_dirty(false);
        state.on_helper_close(0x20);
        assert!(state.take_end_requested() && !state.take_refused());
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
    fn a_refused_close_request_is_taken_once() {
        let state = SessionClose::new();
        assert!(!state.take_refused());
        state.refused.store(true, Ordering::SeqCst);
        assert!(state.take_refused());
        assert!(!state.take_refused(), "the question is asked once");
    }

    #[test]
    fn a_refused_close_request_wakes_the_event_loop_for_its_question() {
        // The window procedure answers "no" and returns without passing the message to winit,
        // so without a repaint request the Save / Discard / Cancel question would only appear on
        // the next mouse or keyboard event.
        let ctx = egui::Context::default();
        let wakes = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let count = wakes.clone();
        ctx.set_request_repaint_callback(move |_| {
            count.fetch_add(1, Ordering::SeqCst);
        });
        let state = SessionClose::new();
        state.attach(ctx.clone());
        state.refuse();
        assert!(state.take_refused());
        assert!(wakes.load(Ordering::SeqCst) > 0, "the question is asked now, not at the next click");
    }
}
