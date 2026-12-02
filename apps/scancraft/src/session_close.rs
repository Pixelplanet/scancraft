//! Closing ScanCraft for a Windows installer.
//!
//! Setup's "CloseApplications" (Inno Setup, through the Windows Restart Manager) asks a running
//! app to close: `WM_QUERYENDSESSION` with `ENDSESSION_CLOSEAPP` in `lParam`, then, when the app
//! answers yes, `WM_CLOSE`. winit answers `WM_CLOSE` with its normal close request, but leaves
//! `WM_QUERYENDSESSION` to `DefWindowProc`, which says yes and does nothing: the app ignores the
//! request, the wizard asks the user to close it, and a silent setup aborts.
//!
//! This module subclasses the window procedure to answer the session query:
//!
//! - no unsaved changes: yes, so the manager follows with `WM_CLOSE`, which takes the app's
//!   normal quit path (a running capture is stopped through the normal stop first, never by
//!   dropping the stream);
//! - unsaved changes: no, so the manager reports ScanCraft as still running (which is right
//!   while the user has to decide), and the app opens its normal Save / Discard / Cancel
//!   question ([`SessionClose::take_refused`]).
//!
//! The window still handles `WM_CLOSE` itself, so an unsaved project is never closed without the
//! question, however the close was asked for.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

/// What Windows' session query and the window's close request share: whether there is unsaved
/// work (updated every frame) and whether an installer was told "not now".
#[derive(Debug, Default)]
pub struct SessionClose {
    dirty: AtomicBool,
    refused: AtomicBool,
}

impl SessionClose {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    /// Records whether any open project has unsaved changes (read by the window procedure when
    /// an installer asks to close).
    pub fn set_dirty(&self, dirty: bool) {
        self.dirty.store(dirty, Ordering::SeqCst);
    }

    /// A close request was refused because of unsaved changes: the app asks its normal question.
    pub fn take_refused(&self) -> bool {
        self.refused.swap(false, Ordering::SeqCst)
    }
}

/// The answer to an installer's `WM_QUERYENDSESSION` (`ENDSESSION_CLOSEAPP`): yes only when
/// closing now loses nothing. With unsaved changes the answer is no, so the Restart Manager
/// reports ScanCraft as still running, and the app asks the normal Save / Discard / Cancel
/// question instead.
#[cfg_attr(not(windows), allow(dead_code))] // the window procedure (Windows) and the test
pub fn allow_session_close(dirty: bool) -> bool {
    !dirty
}

/// Subclasses the app window's procedure (§ module docs). Without a window (tests) or off
/// Windows this does nothing.
pub fn install(cc: &eframe::CreationContext<'_>, state: Arc<SessionClose>) {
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
    use windows_sys::Win32::UI::WindowsAndMessaging::{
        CallWindowProcW, DefWindowProcW, GWLP_WNDPROC, SetWindowLongPtrW, WM_QUERYENDSESSION, WNDPROC,
    };

    /// The installer's session end (`ENDSESSION_CLOSEAPP` in `lParam`).
    const ENDSESSION_CLOSEAPP: usize = 1;

    struct Subclass {
        previous: WNDPROC,
        state: Arc<SessionClose>,
    }

    /// The one window's procedure and state (a GUI app has one window).
    static SUBCLASS: Mutex<Option<Subclass>> = Mutex::new(None);

    /// Answers `WM_QUERYENDSESSION` for an installer and forwards everything else, `WM_CLOSE`
    /// included, to winit.
    unsafe extern "system" fn window_proc(hwnd: HWND, msg: u32, wparam: WPARAM, lparam: LPARAM) -> LRESULT {
        let previous = {
            let guard = SUBCLASS.lock().unwrap_or_else(|e| e.into_inner());
            let Some(subclass) = guard.as_ref() else {
                return unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) };
            };
            if msg == WM_QUERYENDSESSION && (lparam as usize) & ENDSESSION_CLOSEAPP != 0 {
                if allow_session_close(subclass.state.dirty.load(Ordering::SeqCst)) {
                    // Yes: the Restart Manager sends WM_CLOSE next, which winit turns into the
                    // app's normal close request.
                    return 1;
                }
                // No: Setup reports the app as still running; the app asks about saving.
                subclass.state.refused.store(true, Ordering::SeqCst);
                return 0;
            }
            subclass.previous
        };
        match previous {
            Some(prev) => unsafe { CallWindowProcW(Some(prev), hwnd, msg, wparam, lparam) },
            None => unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) },
        }
    }

    pub(super) fn win32_install(hwnd: HWND, state: Arc<SessionClose>) {
        // SAFETY: `hwnd` is the live app window; the new procedure forwards to the previous one.
        let previous = unsafe { SetWindowLongPtrW(hwnd, GWLP_WNDPROC, window_proc as *const () as usize as isize) };
        // The previous procedure is a plain function pointer (0 when the call failed).
        let previous: WNDPROC = unsafe { std::mem::transmute::<isize, WNDPROC>(previous) };
        let mut guard = SUBCLASS.lock().unwrap_or_else(|e| e.into_inner());
        *guard = Some(Subclass { previous, state });
    }
}

#[cfg(windows)]
use win32::win32_install;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_installer_may_close_only_a_project_with_nothing_unsaved() {
        assert!(allow_session_close(false), "a clean project closes for the installer");
        assert!(!allow_session_close(true), "unsaved work is never closed without the question");
    }

    #[test]
    fn a_refused_close_request_is_taken_once() {
        let state = SessionClose::new();
        assert!(!state.take_refused());
        state.refused.store(true, Ordering::SeqCst);
        assert!(state.take_refused());
        assert!(!state.take_refused(), "the question is asked once");
    }
}
