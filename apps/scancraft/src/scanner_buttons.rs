//! What the scanner's own buttons do (decided by the user on 2026-12-11; the codes and the
//! press / release reports are in `docs/protocol/frame-header.md`):
//!
//! - **Play**: during the live preview it does what Start Capture does (the same setup and
//!   next-pass choice); when Start Capture would not start or would first ask for the setup, it
//!   starts nothing and the toast gives the reason. During a capture it is Stop Capture. While a
//!   stream starts or stops it is ignored. A second Play within [`PLAY_DEBOUNCE_MS`] of the last
//!   one (by the scanner's own press time) is ignored, so a double press does not start and stop.
//! - **+ / −**: one exposure step up / down ([`EXPOSURE_STEPS_US`]) through the same path as the
//!   Camera View's Exposure slider ([`ScanCraftApp::change_camera`]): live where the link takes
//!   it, else at the next start; nothing where the mode keeps its preset or the scanner exposes
//!   itself (the toast says so). Holding the button is one step.
//! - **M**: no action yet ([`ScanCraftApp::scanner_m`] is where it goes).
//!
//! Only the press (button down) acts; the release only goes to the log. Buttons arrive only while
//! a stream (preview or capture) runs.

use crate::app::{Capture, ScanCraftApp};
use crate::model::Stage;
use scancraft_driver::{CameraControl, DeviceParam, ScannerButton, ScannerKey};
use std::time::{Duration, Instant};

/// A second Play within this time (scanner press times) is ignored.
pub const PLAY_DEBOUNCE_MS: u32 = 1000;

/// The exposures + and − step through, µs. Inside the Camera View slider's range (0.05–20 ms) and
/// the POP 4's (0.1–42 ms); a value between two steps moves to the next one in the button's
/// direction.
pub const EXPOSURE_STEPS_US: [u32; 17] = [100, 200, 300, 500, 750, 1000, 1500, 2000, 3000, 4000, 5000, 6000, 8000, 10000, 12000, 15000, 20000];

/// The exposure one step up (`up`) or down from `us`; `None` at the end of the steps.
pub fn exposure_step(us: u32, up: bool) -> Option<u32> {
    if up {
        EXPOSURE_STEPS_US.iter().copied().find(|&s| s > us)
    } else {
        EXPOSURE_STEPS_US.iter().rev().copied().find(|&s| s < us)
    }
}

/// An exposure as the Camera View shows it: "4.00 ms".
fn exposure_text(us: u32) -> String {
    format!("{:.2} ms", us as f32 / 1000.0)
}

impl ScanCraftApp {
    /// A press or release of one of the scanner's buttons (from the driver, through
    /// `poll_stream_notes`). Always logged; only a press (down) acts.
    pub(crate) fn on_scanner_key(&mut self, key: ScannerKey) {
        let name = crate::stream_status::button_name(&key);
        let raw: Vec<String> = key.raw.iter().map(|b| format!("{b:02x}")).collect();
        let level = if key.is_down() { "down" } else { "up" };
        log::info!("scanner button: {name} {level} (code 0x{:02x}, field {}, key time {} ms, device {} ms)", key.code, raw.join(" "), key.key_time_ms(), key.device_ms);
        if key.code == 0 || !key.is_down() {
            return;
        }
        match key.button() {
            Some(ScannerButton::Play) => self.scanner_play(&key),
            Some(ScannerButton::Plus) => self.scanner_exposure_step(true),
            Some(ScannerButton::Minus) => self.scanner_exposure_step(false),
            Some(ScannerButton::M) => self.scanner_m(),
            None => self.scanner_key_without_action(&name),
        }
    }

    /// A toast about a scanner button, unless a toast offers a choice (it would take the choice
    /// away): then only the log has it.
    fn key_toast(&mut self, message: String) {
        log::info!("scanner button: {message}");
        if self.toast_action.is_some() && self.current_toast().is_some() {
            return;
        }
        self.show_toast(message);
    }

    /// Play: Start Capture during the preview, Stop Capture during a capture.
    fn scanner_play(&mut self, key: &ScannerKey) {
        let at = key.key_time_ms();
        if self.last_play_key_ms.is_some_and(|last| at.wrapping_sub(last) < PLAY_DEBOUNCE_MS) {
            log::info!("scanner button: Play ignored ({} ms after the last Play)", at.wrapping_sub(self.last_play_key_ms.unwrap_or(at)));
            return;
        }
        self.last_play_key_ms = Some(at);
        match self.capture {
            Capture::Running | Capture::Paused => {
                self.stop_scan();
                self.key_toast("Scanner button: Play · stopping the capture".into());
            }
            Capture::Starting => self.key_toast("Scanner button: Play ignored: the capture is still starting".into()),
            Capture::Stopping => self.key_toast("Scanner button: Play ignored: the capture is still stopping".into()),
            Capture::Idle => {
                if self.preview_starting {
                    self.key_toast("Scanner button: Play ignored: the live preview is still starting".into());
                } else if !self.previewing {
                    self.key_toast("Scanner button: Play ignored: the live preview is not running".into());
                } else if let Some(why) = self.play_refusal() {
                    self.key_toast(format!("Scanner button: Play starts nothing: {why}"));
                } else {
                    // What Start Capture and Space do.
                    self.stage = Stage::Scan;
                    let status_before = self.status.clone();
                    self.start_scan_from_ui();
                    if self.capture == Capture::Starting {
                        self.key_toast("Scanner button: Play · starting the capture".into());
                    } else if self.capture == Capture::Idle {
                        // A refusal of the start itself (an AI model job replacing the engines,
                        // a mode the start path refuses): its reason is only in the status line,
                        // which someone at the scanner may not see.
                        let why = if self.status != status_before && !self.status.is_empty() { self.status.clone() } else { "the capture did not start (see the status line)".to_string() };
                        self.key_toast(format!("Scanner button: Play starts nothing: {why}"));
                    }
                }
            }
        }
    }

    /// Why Play cannot start a capture now: Start Capture's own reason (`start_blocked`), the
    /// open Scan Setup (Space does nothing behind it), or the first capture, for which Start
    /// Capture first opens the setup.
    fn play_refusal(&self) -> Option<String> {
        if self.setup_open {
            return Some("Scan Setup is open; start from there".to_string());
        }
        // Behind any other dialog or question the mouse cannot reach Start Capture either; a
        // capture started there could run into a project the answer then closes.
        if let Some(why) = self.question_open() {
            return Some(why.to_string());
        }
        if let Some(why) = self.start_blocked() {
            return Some(why);
        }
        if !self.setup_seen && self.passes.is_empty() {
            return Some("choose the setup first (Start Capture opens Scan Setup)".to_string());
        }
        None
    }

    /// The open dialog or question that holds the window (the egui modals block Start Capture
    /// for the mouse), or another operation that holds the tabs.
    fn question_open(&self) -> Option<&'static str> {
        let question = self.close_prompt.is_some()
            || self.lock_prompt.is_some()
            || self.save_conflict.is_some()
            || self.recovery.is_some()
            || !self.orphan_captures.is_empty()
            || self.ai_pack_modal
            || self.marker_maps.confirm_delete.is_some()
            || self.tool == Some(crate::model::Tool::SaveProject);
        if question {
            return Some("answer the question on the screen first");
        }
        if self.picker.is_open() {
            return Some("close the file dialog first");
        }
        if self.busy.is_some() {
            return Some("another operation is running");
        }
        None
    }

    /// + / −: one exposure step, as the Camera View's Exposure slider sets it.
    fn scanner_exposure_step(&mut self, up: bool) {
        let name = if up { "+" } else { "−" };
        if self.connection.is_none() {
            return;
        }
        let control = self.camera_control();
        if let CameraControl::Preset { why } = &control {
            self.key_toast(format!("Scanner button {name} does nothing in this mode: {why}"));
            return;
        }
        if self.connection.as_ref().is_some_and(|c| !c.capabilities.manual_exposure) {
            self.key_toast(format!("Scanner button {name} does nothing in this mode: the scanner sets the exposure itself"));
            return;
        }
        let now = self.scan_config.depth_exposure_us;
        let Some(next) = exposure_step(now, up) else {
            let end = if up { "the highest" } else { "the lowest" };
            self.key_toast(format!("Scanner button {name}: Exposure {}, {end}", exposure_text(now)));
            return;
        };
        self.change_camera(DeviceParam::DepthExposure(next));
        let when = match (self.capture, control) {
            (Capture::Idle, _) => " · applies when the capture starts",
            (_, CameraControl::NextStart) => " · applies when the next scan starts",
            _ => "",
        };
        self.key_toast(format!("Scanner button {name}: Exposure {}{when}", exposure_text(next)));
    }

    /// M: not decided yet (2026-12-11). Its action goes here.
    fn scanner_m(&mut self) {
        self.scanner_key_without_action("M");
    }

    /// A button without an action: a toast, at most one a second.
    fn scanner_key_without_action(&mut self, name: &str) {
        if self.key_toast_at.is_some_and(|at| at.elapsed() < Duration::from_secs(1)) {
            return;
        }
        self.key_toast_at = Some(Instant::now());
        self.key_toast(format!("Scanner button: {name} (no action yet)"));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exposure_steps_go_to_the_next_value_and_stop_at_the_ends() {
        assert_eq!(exposure_step(3000, true), Some(4000));
        assert_eq!(exposure_step(3000, false), Some(2000));
        assert_eq!(exposure_step(3500, true), Some(4000), "between two steps: the next one up");
        assert_eq!(exposure_step(3500, false), Some(3000));
        assert_eq!(exposure_step(20000, true), None);
        assert_eq!(exposure_step(25000, false), Some(20000));
        assert_eq!(exposure_step(100, false), None);
        assert_eq!(exposure_step(50, false), None, "the slider's 0.05 ms is below the lowest step");
        assert_eq!(exposure_step(50, true), Some(100));
        assert!(EXPOSURE_STEPS_US.windows(2).all(|w| w[0] < w[1]));
        assert_eq!(exposure_text(4000), "4.00 ms");
    }
}
