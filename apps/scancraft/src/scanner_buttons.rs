//! What the scanner's own buttons do (decided by the user on 2026-12-11; the codes and the
//! press / release reports are in `docs/protocol/frame-header.md`):
//!
//! - **Play**: during the live preview it does what Start Capture does (the same setup and
//!   next-pass choice); when Start Capture would not start or would first ask for the setup, it
//!   starts nothing and the toast gives the reason. During a capture it is Stop Capture. While a
//!   stream starts or stops it is ignored. A second Play within [`PLAY_DEBOUNCE_MS`] of the last
//!   one that started or stopped a capture (by the scanner's own press time) is ignored, so a
//!   double press does not start and stop; an ignored or refused Play starts no such window.
//! - **+ / −**: one step up / down of the setting they change now ([`StepTarget`]), through the
//!   same path as that setting's slider in the Camera View ([`ScanCraftApp::change_camera`],
//!   [`ScanCraftApp::change_laser`]): live where the link takes it during a capture, else at the
//!   next start (never sent during a USB stream); nothing in a mode without a setting they can
//!   change (the toast says why). Holding the button is one step.
//! - **M**: + and − change the next of the settings the mode offers in the Camera View (Exposure
//!   → Gain → laser → back), with a toast "+/− now change: Laser exposure (0.95 ms)"; the Camera
//!   View marks that row. The default, and the setting after every stream start or change of
//!   scan mode, is what captures the points: the laser in the laser-line modes, the exposure in
//!   the others; where that cannot change, the first setting that can (decided 2026-12-11).
//!
//! Only the press (button down) acts; the release only goes to the log. Buttons arrive only while
//! a stream (preview or capture) runs: over Wi-Fi the live preview does not restart on its own
//! after a laser, VCSEL or Hybrid capture, so Play does nothing until Live Preview is clicked
//! (the app says so in a toast at the stop, [`ScanCraftApp::preview_after_stop`]).

use crate::app::{Capture, ScanCraftApp};
use crate::model::Stage;
use scancraft_driver::{CameraControl, DeviceParam, LaserSetting, LightSource, ScannerButton, ScannerKey, TrackingMode};
use std::time::{Duration, Instant};

/// A second Play within this time (scanner press times) is ignored.
pub const PLAY_DEBOUNCE_MS: u32 = 1000;

/// The exposures + and − step through, µs. Inside the Camera View slider's range (0.05–20 ms) and
/// the POP 4's (0.1–42 ms); a value between two steps moves to the next one in the button's
/// direction.
pub const EXPOSURE_STEPS_US: [u32; 17] = [100, 200, 300, 500, 750, 1000, 1500, 2000, 3000, 4000, 5000, 6000, 8000, 10000, 12000, 15000, 20000];

/// The laser exposures + and − step through, µs (Revo's start value 950 among them), limited to
/// the range the driver reports (`LaserSetting::Exposure`).
pub const LASER_EXPOSURE_STEPS_US: [u32; 13] = [200, 300, 400, 500, 600, 750, 950, 1200, 1500, 1900, 2400, 3000, 4000];

/// The exposure one step up (`up`) or down from `us`; `None` at the end of the steps.
pub fn exposure_step(us: u32, up: bool) -> Option<u32> {
    step_in(&EXPOSURE_STEPS_US, us, up)
}

/// The laser exposure one step up or down from `us` inside `min..=max`; `None` at the ends.
pub fn laser_exposure_step(us: u32, up: bool, (min, max): (u32, u32)) -> Option<u32> {
    let steps: Vec<u32> = LASER_EXPOSURE_STEPS_US.iter().copied().filter(|s| (min..=max).contains(s)).collect();
    step_in(&steps, us, up)
}

/// A level (gain, laser power, 1..=10) one up or down; `None` at the ends.
pub fn level_step(level: u8, up: bool) -> Option<u8> {
    let next = if up { level.checked_add(1)? } else { level.checked_sub(1)? };
    (1..=10).contains(&next).then_some(next)
}

fn step_in(steps: &[u32], v: u32, up: bool) -> Option<u32> {
    if up {
        steps.iter().copied().find(|&s| s > v)
    } else {
        steps.iter().rev().copied().find(|&s| s < v)
    }
}

/// The laser-line light sources: there the lasers capture the points.
pub fn is_laser_light(light: LightSource) -> bool {
    matches!(light, LightSource::CrossLines | LightSource::SingleLine)
}

/// What the scanner's + and − change (M steps through the ones the mode offers).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StepTarget {
    Exposure,
    Gain,
    LaserPower,
    LaserExposure,
}

impl StepTarget {
    /// Its name in toasts (the Camera View row says the same, shorter where needed).
    pub fn label(self) -> &'static str {
        match self {
            StepTarget::Exposure => "Exposure",
            StepTarget::Gain => "Gain",
            StepTarget::LaserPower => "Laser power",
            StepTarget::LaserExposure => "Laser exposure",
        }
    }

    pub fn is_laser(self) -> bool {
        matches!(self, StepTarget::LaserPower | StepTarget::LaserExposure)
    }
}

/// An exposure as the Camera View shows it: "4.00 ms".
pub(crate) fn exposure_text(us: u32) -> String {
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
            Some(ScannerButton::Plus) => self.scanner_step(true),
            Some(ScannerButton::Minus) => self.scanner_step(false),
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
        // The guard starts only at a Play that starts or stops a capture: a Play that was ignored
        // or refused (still starting, a question open) must not swallow the retry a moment later.
        match self.capture {
            Capture::Running | Capture::Paused => {
                self.last_play_key_ms = Some(at);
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
                        self.last_play_key_ms = Some(at);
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
        // The Settings window is not a modal, so the mouse could reach Start Capture behind it;
        // a capture started there would run while its settings may still change (F9/N1).
        if self.settings_window.open {
            return Some("Close Settings first");
        }
        if self.picker.is_open() {
            return Some("close the file dialog first");
        }
        if self.busy.is_some() {
            return Some("another operation is running");
        }
        None
    }

    /// The scan mode (light source, tracking) the camera settings are for: the capture's own
    /// during a capture (Continue This Pass runs on the pass's mode, which the card may not show;
    /// kept from the start in `capture_mode`, since the continue choice is used up when the
    /// capture runs), else the chosen one.
    pub(crate) fn settings_mode(&self) -> (LightSource, TrackingMode) {
        if self.capture == Capture::Idle {
            return (self.scan_config.light, self.scan_config.tracking);
        }
        self.capture_mode.unwrap_or_else(|| {
            let c = self.capture_config();
            (c.light, c.tracking)
        })
    }

    /// The light source of [`Self::settings_mode`].
    pub(crate) fn settings_light(&self) -> LightSource {
        self.settings_mode().0
    }

    /// Whether the camera's exposure and gain change anything in this mode on this link (the
    /// scanner takes manual exposure and the mode does not keep its preset).
    pub(crate) fn camera_adjustable(&self) -> bool {
        let manual = self.connection.as_ref().is_none_or(|c| c.capabilities.manual_exposure);
        manual && !matches!(self.camera_control(), CameraControl::Preset { .. })
    }

    /// The laser settings the driver offers for the scan mode that runs, with when they apply.
    pub(crate) fn laser_settings(&self) -> Vec<(LaserSetting, CameraControl)> {
        let (light, tracking) = self.settings_mode();
        self.connection.as_ref().map_or_else(Vec::new, |c| c.capabilities.laser_settings(light, tracking))
    }

    /// When a change of `target` reaches the scanner; `None` where it changes nothing in this mode.
    pub(crate) fn step_control(&self, target: StepTarget) -> Option<CameraControl> {
        let laser = |want: fn(&LaserSetting) -> bool| {
            self.laser_settings().into_iter().find(|(s, _)| want(s)).map(|(_, c)| c).filter(|c| !matches!(c, CameraControl::Preset { .. }))
        };
        match target {
            StepTarget::Exposure | StepTarget::Gain => self.camera_adjustable().then(|| self.camera_control()),
            StepTarget::LaserPower => laser(|s| *s == LaserSetting::Power),
            StepTarget::LaserExposure => laser(|s| matches!(s, LaserSetting::Exposure { .. })),
        }
    }

    /// The settings + and − can change in this mode, in the Camera View's order (exposure, gain,
    /// then the laser settings as the driver lists them).
    pub(crate) fn step_targets(&self) -> Vec<StepTarget> {
        let mut targets: Vec<StepTarget> = [StepTarget::Exposure, StepTarget::Gain].into_iter().filter(|t| self.step_control(*t).is_some()).collect();
        for (setting, _) in self.laser_settings() {
            let t = match setting {
                LaserSetting::Power => StepTarget::LaserPower,
                LaserSetting::Exposure { .. } => StepTarget::LaserExposure,
            };
            if self.step_control(t).is_some() && !targets.contains(&t) {
                targets.push(t);
            }
        }
        targets
    }

    /// What + and − change unless M chose otherwise: the setting of whatever captures the points
    /// (the laser in the laser-line modes, the exposure in the others), else the first that can
    /// change.
    pub(crate) fn default_step_target(&self) -> Option<StepTarget> {
        let targets = self.step_targets();
        let first_laser = targets.iter().copied().find(|t| t.is_laser());
        let preferred = if is_laser_light(self.settings_light()) { first_laser } else { targets.contains(&StepTarget::Exposure).then_some(StepTarget::Exposure) };
        preferred.or_else(|| targets.first().copied())
    }

    /// What + and − change now: M's choice while it holds (same scan mode, still offered),
    /// else the default.
    pub(crate) fn step_target(&self) -> Option<StepTarget> {
        match self.step_choice {
            Some((t, mode)) if mode == self.settings_mode() && self.step_targets().contains(&t) => Some(t),
            _ => self.default_step_target(),
        }
    }

    /// The laser exposure's range on this scanner (`LaserSetting::Exposure`).
    pub(crate) fn laser_exposure_range(&self) -> Option<(u32, u32)> {
        self.laser_settings().into_iter().find_map(|(s, _)| match s {
            LaserSetting::Exposure { min_us, max_us } => Some((min_us, max_us)),
            LaserSetting::Power => None,
        })
    }

    /// The laser exposure the Camera View shows: the user's; else, while the automatic laser
    /// exposure runs in a capture, the value the stream holds now (`laser_exposure_now`); else the
    /// preset's start value (the POP 4's line presets), else Revo's 950 µs, inside the scanner's
    /// range.
    pub(crate) fn laser_exposure_shown(&self) -> u32 {
        let preset = crate::scan_modes::laser_exposure_preset(self.settings_light(), self.scan_config.object);
        let us = self.scan_config.laser_exposure_us.or_else(|| self.laser_exposure_now()).or(preset).unwrap_or(950);
        self.laser_exposure_range().map_or(us, |(min, max)| us.clamp(min, max))
    }

    /// The laser exposure the running capture's automatic laser exposure holds now, read from the
    /// driver without waiting (`None` when the device is busy for a moment, or none runs).
    fn laser_exposure_now(&self) -> Option<u32> {
        if self.capture == Capture::Idle || !self.laser_exposure_automatic() {
            return None;
        }
        let conn = self.connection.as_ref()?;
        conn.device.try_lock().ok()?.laser_exposure_now()
    }

    /// Whether the laser exposure is still the mode's own (no value of the user's) and moved by
    /// the stream's automatic laser exposure during the capture: only where the driver says the
    /// stream has one (`ScannerCapabilities::laser_exposure_auto`: the POP 4's plain laser stream
    /// over Wi-Fi, not Cross Lines + Color).
    pub(crate) fn laser_exposure_automatic(&self) -> bool {
        let (light, tracking) = self.settings_mode();
        self.scan_config.laser_exposure_us.is_none()
            && self.step_control(StepTarget::LaserExposure).is_some()
            && self.connection.as_ref().is_some_and(|c| c.capabilities.laser_exposure_automatic(light, tracking))
    }

    /// Why Reset cannot put the laser exposure back now, if it cannot: during a capture on a link
    /// that took the user's value live, the stream's automatic laser exposure is off for the rest
    /// of the capture and the scanner keeps that value, so a Reset would only make the panel
    /// disagree with the scanner.
    pub(crate) fn laser_reset_blocked(&self) -> Option<&'static str> {
        let live = self.capture != Capture::Idle && self.step_control(StepTarget::LaserExposure) == Some(CameraControl::Live);
        (live && self.scan_config.laser_exposure_us.is_some())
            .then_some("The scanner keeps the laser exposure you set until this capture ends; Reset works when it has stopped.")
    }

    /// `target`'s value as the Camera View shows it: "4.00 ms", "4", "6", "0.95 ms".
    pub(crate) fn step_value_text(&self, target: StepTarget) -> String {
        match target {
            StepTarget::Exposure => exposure_text(self.scan_config.depth_exposure_us),
            StepTarget::Gain => self.scan_config.depth_gain.clamp(1, 10).to_string(),
            StepTarget::LaserPower => self.scan_config.laser_power.to_string(),
            StepTarget::LaserExposure if self.laser_exposure_automatic() => "automatic".to_string(),
            StepTarget::LaserExposure => exposure_text(self.laser_exposure_shown()),
        }
    }

    /// Why + and − change nothing in this mode.
    fn no_step_reason(&self) -> String {
        if let CameraControl::Preset { why } = self.camera_control() {
            return why;
        }
        if self.connection.as_ref().is_some_and(|c| !c.capabilities.manual_exposure) {
            return "the scanner sets the exposure itself".to_string();
        }
        "this mode has no setting they can change".to_string()
    }

    /// + / −: one step of the setting they change now, as its slider in the Camera View sets it.
    fn scanner_step(&mut self, up: bool) {
        let name = if up { "+" } else { "−" };
        if self.connection.is_none() {
            return;
        }
        let Some(target) = self.step_target() else {
            let why = self.no_step_reason();
            self.key_toast(format!("Scanner button {name} does nothing in this mode: {why}"));
            return;
        };
        let control = self.step_control(target).unwrap_or_default();
        let next = match target {
            StepTarget::Exposure => exposure_step(self.scan_config.depth_exposure_us, up).map(DeviceParam::DepthExposure),
            StepTarget::Gain => level_step(self.scan_config.depth_gain.clamp(1, 10), up).map(DeviceParam::DepthGain),
            StepTarget::LaserPower => level_step(self.scan_config.laser_power.clamp(1, 10), up).map(DeviceParam::LaserPower),
            StepTarget::LaserExposure => {
                let range = self.laser_exposure_range().unwrap_or((LASER_EXPOSURE_STEPS_US[0], LASER_EXPOSURE_STEPS_US[LASER_EXPOSURE_STEPS_US.len() - 1]));
                laser_exposure_step(self.laser_exposure_shown(), up, range).map(DeviceParam::LaserExposure)
            }
        };
        let stepped = next.is_some();
        // The sliders' paths: they keep the value and send it only where the link takes it
        // during a capture (never during a USB stream).
        match next {
            Some(p @ (DeviceParam::DepthExposure(_) | DeviceParam::DepthGain(_))) => self.change_camera(p),
            Some(p) => self.change_laser(p),
            None => {}
        }
        let value = self.step_value_text(target);
        if !stepped {
            let end = if up { "the highest" } else { "the lowest" };
            self.key_toast(format!("Scanner button {name}: {} {value}, {end}", target.label()));
            return;
        }
        let when = match (self.capture, control) {
            (Capture::Idle, _) => " · applies when the capture starts",
            (_, CameraControl::NextStart) => " · applies when the next scan starts",
            _ => "",
        };
        self.key_toast(format!("Scanner button {name}: {} {value}{when}", target.label()));
    }

    /// M: + and − change the next setting the mode offers (wrapping round); the toast names it
    /// with its value and the Camera View marks its row.
    fn scanner_m(&mut self) {
        if self.connection.is_none() {
            return;
        }
        let targets = self.step_targets();
        let Some(current) = self.step_target() else {
            let why = self.no_step_reason();
            self.key_toast(format!("Scanner button M: + / − change nothing in this mode: {why}"));
            return;
        };
        let at = targets.iter().position(|t| *t == current).unwrap_or(0);
        let next = targets[(at + 1) % targets.len()];
        self.step_choice = Some((next, self.settings_mode()));
        let only = if targets.len() == 1 { " · the only setting in this mode" } else { "" };
        self.key_toast(format!("Scanner button M · +/− now change: {} ({}){only}", next.label(), self.step_value_text(next)));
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

    #[test]
    fn laser_exposure_and_level_steps_stay_in_their_range() {
        assert_eq!(laser_exposure_step(950, true, (200, 4000)), Some(1200));
        assert_eq!(laser_exposure_step(950, false, (200, 4000)), Some(750));
        assert_eq!(laser_exposure_step(1000, false, (200, 4000)), Some(950), "between two steps");
        assert_eq!(laser_exposure_step(4000, true, (200, 4000)), None);
        assert_eq!(laser_exposure_step(1500, true, (200, 1500)), None, "the scanner's range limits the steps");
        assert_eq!(laser_exposure_step(200, false, (200, 4000)), None);
        assert_eq!(level_step(5, true), Some(6));
        assert_eq!(level_step(10, true), None);
        assert_eq!(level_step(1, false), None);
        assert!(LASER_EXPOSURE_STEPS_US.windows(2).all(|w| w[0] < w[1]));
    }
}
