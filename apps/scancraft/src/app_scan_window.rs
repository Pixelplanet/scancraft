//! The depth window and the camera settings as they follow the scan mode and the pass: each scan
//! mode's own window, what New Pass, Same Settings starts with, and where the window counts.

use scancraft_driver::{LightSource, ObjectType, TrackingMode, TurntableMode};

use super::{Capture, ScanCraftApp};
use crate::model::ScanPass;
use crate::scan_modes;

/// The settings the Camera View changes: the depth window, exposure and gain, and the laser's.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CameraSettings {
    pub window_mm: (f32, f32),
    pub exposure_us: u32,
    pub gain: u8,
    pub camera_override: bool,
    pub laser_power: u8,
    pub laser_exposure_us: Option<u32>,
}

impl ScanCraftApp {
    /// The depth window a scan mode starts with (the preset's, else the scanner's working distance
    /// for it); `None` where the scanner names none.
    pub(crate) fn default_window(&self, light: LightSource, object: ObjectType) -> Option<(f32, f32)> {
        if light == LightSource::HybridHd {
            let (near, far) = scancraft_driver_revopoint::streams::hybrid::WINDOW_MM;
            return Some((near as f32, far as f32));
        }
        if let Some((_, _, window)) = scan_modes::preset(light, object) {
            return Some(window);
        }
        self.modes().and_then(|m| m.info.light(light)).and_then(|t| t.distance_mm).map(|(near, far)| (near as f32, far as f32))
    }

    /// The Camera View's settings as they are now.
    pub(crate) fn camera_settings(&self) -> CameraSettings {
        let c = &self.scan_config;
        CameraSettings {
            window_mm: (self.settings.min_mm, self.settings.max_mm),
            exposure_us: c.depth_exposure_us,
            gain: c.depth_gain,
            camera_override: c.camera_override,
            laser_power: c.laser_power,
            laser_exposure_us: c.laser_exposure_us,
        }
    }

    /// The Camera View's settings changed while a capture runs: they are the pass's now, also
    /// where they only apply to the next start (its record holds what it started with).
    pub(crate) fn note_camera_in_capture(&mut self) {
        if self.capture != Capture::Idle {
            self.camera_in_capture = Some(self.camera_settings());
        }
    }

    /// The Camera View's settings of the last capture of `pass`: what was changed while it ran,
    /// else its capture record's. `None` for a pass without a record.
    fn camera_of_pass(&self, pass: &ScanPass) -> Option<CameraSettings> {
        if let Some(changed) = self.camera_in_capture.as_ref().filter(|_| self.last_capture.as_ref().is_some_and(|l| l.pass == Some(pass.id))) {
            return Some(changed.clone());
        }
        let log = pass.meta.capture.as_ref()?.lock().ok()?;
        let last = log.record.captures.last()?;
        let now = self.camera_settings();
        let number = |v: &serde_json::Value| v.as_u64().and_then(|n| u32::try_from(n).ok());
        let config = &last.scan_config;
        let mm = |field: &str| last.settings[field].as_f64().map(|v| v as f32).filter(|v| v.is_finite() && *v > 0.0);
        Some(CameraSettings {
            window_mm: mm("min_mm").zip(mm("max_mm")).filter(|(near, far)| near < far).unwrap_or(now.window_mm),
            exposure_us: number(&config["depth_exposure_us"]).unwrap_or(now.exposure_us),
            gain: number(&config["depth_gain"]).and_then(|n| u8::try_from(n).ok()).unwrap_or(now.gain),
            camera_override: config["camera_override"].as_bool().unwrap_or(now.camera_override),
            laser_power: number(&config["laser_power"]).and_then(|n| u8::try_from(n).ok()).unwrap_or(now.laser_power),
            laser_exposure_us: config.get("laser_exposure_us").map_or(now.laser_exposure_us, number),
        })
    }

    /// Takes over the setup of the pass the strip shows: its scan mode, tracking, object, colour
    /// and detail, and the depth window, exposure, gain and laser settings it was captured with.
    /// Motion stays the card's (a new pass is asked for it again). Without a capture record the
    /// card's camera settings stay.
    pub(crate) fn take_setup_of_strip_pass(&mut self) {
        let Some(p) = self.strip_pass() else { return };
        let config = self.new_pass_config(p);
        let camera = self.camera_of_pass(p);
        self.scan_config = config;
        let Some(c) = camera else { return };
        self.scan_config.depth_exposure_us = c.exposure_us;
        self.scan_config.depth_gain = c.gain;
        self.scan_config.camera_override = c.camera_override;
        self.scan_config.laser_power = c.laser_power;
        self.scan_config.laser_exposure_us = c.laser_exposure_us;
        (self.settings.min_mm, self.settings.max_mm) = c.window_mm;
        self.camera_from_preset = !c.camera_override && scan_modes::preset(self.scan_config.light, self.scan_config.object).is_some();
    }

    /// The depth range of the scan mode (the running capture's) where Near and Far change nothing:
    /// the laser lines are measured over their own fixed range, whatever the window says.
    /// Cross Lines + Color / Feature on a turntable use the window, for the dots they are tracked by.
    pub(crate) fn fixed_range(&self) -> Option<(f32, f32)> {
        let (light, tracking) = self.settings_mode();
        fixed_range_of(light, tracking, self.capture_config().turntable_mode)
    }

    /// Near and Far as they count in the scan mode: the fixed range or the depth window.
    pub(crate) fn shown_window(&self) -> (f32, f32) {
        self.fixed_range().unwrap_or((self.settings.min_mm, self.settings.max_mm))
    }

    /// Why Near and Far are grey in the laser modes.
    pub(crate) fn fixed_range_reason(&self) -> Option<String> {
        self.fixed_range().map(fixed_range_text)
    }

    /// What Near and Far do in Cross Lines + Color / Feature on a turntable.
    pub(crate) fn dots_window_reason(&self) -> String {
        let (near, far) = laser_range();
        format!("Limits the dots the scan is tracked by; the laser lines use a fixed range of {near:.0}–{far:.0} mm")
    }
}

/// The fixed range of a scan mode in which Near and Far change nothing.
/// The laser lines are measured over their own fixed range. Cross Lines + Color / Feature are
/// tracked by the dot pattern: a scanner moved by hand uses all the dots it sees
/// (`scancraft_pipeline::PipelineOptions::wide_dots`), but with a turntable the window limits them, so
/// there Near and Far do count.
pub(crate) fn fixed_range_of(light: LightSource, tracking: TrackingMode, motion: TurntableMode) -> Option<(f32, f32)> {
    let dots_tracked = light == LightSource::CrossLines && matches!(tracking, TrackingMode::Color | TrackingMode::Feature);
    let window_counts = dots_tracked && motion != TurntableMode::HandheldFreeform;
    (crate::scanner_buttons::is_laser_light(light) && !window_counts).then(laser_range)
}

pub(crate) fn fixed_range_text((near, far): (f32, f32)) -> String {
    format!("The laser modes use a fixed range of {near:.0}–{far:.0} mm")
}

/// The range the laser line source measures in (`scancraft_laser`; it is given no window).
fn laser_range() -> (f32, f32) {
    let p = scancraft_laser::LaserParams::default();
    (p.z_min, p.z_max)
}
