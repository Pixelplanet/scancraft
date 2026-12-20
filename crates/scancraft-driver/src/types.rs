use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Error, Debug)]
pub enum DriverError {
    #[error("Device not found: {0}")]
    DeviceNotFound(String),
    #[error("Connection failed: {0}")]
    ConnectionFailed(String),
    #[error("IO error: {0}")]
    Io(#[from] std::io::Error),
    #[error("Protocol error: {0}")]
    Protocol(String),
    #[error("Parameter unsupported or invalid: {0}")]
    InvalidParameter(String),
    #[error("Device busy or streaming")]
    DeviceBusy,
    #[error("Operation timeout")]
    Timeout,
    #[error("Custom driver error: {0}")]
    Other(String),
}

/// Transport protocol connection details
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum DeviceTransport {
    /// Network connection over Wi-Fi or Ethernet
    WiFi {
        ip: String,
        control_port: u16,
        data_port: u16,
        imu_port: u16,
    },
    /// Local USB connection (HID command / UVC or Bulk stream)
    Usb {
        vid: u16,
        pid: u16,
        serial: Option<String>,
        control_interface: u8,
        stream_endpoint: u8,
    },
    /// Simulated / mock virtual device
    Virtual {
        name: String,
    },
}

impl DeviceTransport {
    pub fn description(&self) -> String {
        match self {
            DeviceTransport::WiFi { ip, .. } => format!("Wi-Fi ({})", ip),
            DeviceTransport::Usb { vid, pid, .. } => format!("USB ({:04X}:{:04X})", vid, pid),
            DeviceTransport::Virtual { name } => format!("Virtual ({})", name),
        }
    }
}

/// A discovered physical or virtual scanner, which may support multiple transports (e.g. WiFi and USB)
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DiscoveredDevice {
    pub driver_id: String,
    pub model_name: String,
    pub serial_number: String,
    pub available_transports: Vec<DeviceTransport>,
    pub selected_transport: DeviceTransport,
}

/// Static and firmware information about a connected scanner
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DeviceInfo {
    pub vendor: String,
    pub model: String,
    pub serial_number: String,
    pub firmware_version: String,
    pub active_transport: DeviceTransport,
    pub depth_resolution: (u32, u32),
    pub rgb_resolution: Option<(u32, u32)>,
    pub recommended_distance_range_mm: (f32, f32),
    /// Rotation (quaternion x, y, z, w) taking the IMU's body axes to the scanner frame used by
    /// depth point clouds (+X right, +Y forward, +Z up), when the device has an IMU whose
    /// orientation arrives in `ImuSample`. Lets tracking use the IMU as a motion prior.
    pub imu_to_sensor: Option<[f32; 4]>,
}

/// Hardware features supported by the scanner
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ScannerCapabilities {
    pub has_rgb_camera: bool,
    pub has_imu: bool,
    pub has_hardware_turntable_control: bool,
    pub supported_laser_modes: Vec<String>,
    pub supports_single_shot: bool,
    pub supports_continuous_scan: bool,
    pub supports_marker_tracking: bool,
    pub supports_feature_tracking: bool,
    pub supported_transports: Vec<String>, // e.g. ["WiFi", "USB"]
    /// Scan/tracking modes and object presets with their availability.
    pub modes: crate::modes::ModeSupport,
    /// Whether `DeviceParam::DepthExposure` / `DepthGain` actually change the depth images. `false`
    /// for devices that expose automatically (e.g. the POP 4 in Full-field HD).
    pub manual_exposure: bool,
    /// Light sources whose exposure / gain do not follow `DeviceParam::DepthExposure` /
    /// `DepthGain` at once (on this link). Every light source not listed is
    /// [`CameraControl::Live`]; read it with [`ScannerCapabilities::camera_control`].
    #[serde(default)]
    pub camera_control: Vec<(crate::modes::LightSource, CameraControl)>,
    /// Light source + tracking pairs that scan without colour frames on this link although the
    /// device has a colour camera, each with the reason in the user's words (to follow a "·",
    /// e.g. "Cross Lines + Marker over USB sends no colour"). Read it with
    /// [`ScannerCapabilities::scan_color_refusal`]; the app decides before a scan starts whether
    /// anything that needs colour (the live AI mask) can work, instead of waiting for frames.
    #[serde(default)]
    pub color_off: Vec<(crate::modes::LightSource, crate::modes::TrackingMode, String)>,
    /// The laser settings each laser light source offers with each tracking mode on this link
    /// (the stream may differ by tracking: the POP 4's Cross Lines + Color runs the lines + dots
    /// stream), with when a change takes effect (a [`CameraControl::Preset`] entry is shown
    /// read-only with its reason). A pair not listed has no laser setting. Read it with
    /// [`ScannerCapabilities::laser_settings`].
    #[serde(default)]
    pub laser_settings: Vec<(crate::modes::LightSource, crate::modes::TrackingMode, LaserSetting, CameraControl)>,
    /// Light source + tracking pairs whose stream adjusts the laser exposure itself during a
    /// scan until a value is set (`ScanConfig::laser_exposure_us`, `DeviceParam::LaserExposure`).
    /// Read it with [`ScannerCapabilities::laser_exposure_automatic`].
    #[serde(default)]
    pub laser_exposure_auto: Vec<(crate::modes::LightSource, crate::modes::TrackingMode)>,
}

impl ScannerCapabilities {
    /// When a change of exposure / gain reaches the depth images in `light`.
    pub fn camera_control(&self, light: crate::modes::LightSource) -> CameraControl {
        self.camera_control.iter().find(|(l, _)| *l == light).map_or(CameraControl::Live, |(_, c)| c.clone())
    }

    /// The laser settings `light` with `tracking` offers on this link, in the order the app
    /// shows them.
    pub fn laser_settings(&self, light: crate::modes::LightSource, tracking: crate::modes::TrackingMode) -> Vec<(LaserSetting, CameraControl)> {
        self.laser_settings.iter().filter(|(l, t, _, _)| *l == light && *t == tracking).map(|(_, _, s, c)| (*s, c.clone())).collect()
    }

    /// Whether a scan in `light` with `tracking` adjusts the laser exposure itself while no value
    /// is set (`laser_exposure_auto`).
    pub fn laser_exposure_automatic(&self, light: crate::modes::LightSource, tracking: crate::modes::TrackingMode) -> bool {
        self.laser_exposure_auto.contains(&(light, tracking))
    }

    /// Why `light` with `tracking` scans without colour frames on this link (`color_off`), if it does.
    pub fn color_off_reason(&self, light: crate::modes::LightSource, tracking: crate::modes::TrackingMode) -> Option<&str> {
        self.color_off.iter().find(|(l, t, _)| *l == light && *t == tracking).map(|(_, _, why)| why.as_str())
    }

    /// `None` when a scan with `config` delivers colour frames (`SensorFrame::color`), else why
    /// not, in the user's words (to follow a "·").
    pub fn scan_color_refusal(&self, config: &ScanConfig) -> Option<String> {
        if !self.has_rgb_camera {
            return Some("this scanner has no colour camera".to_string());
        }
        if let Some(why) = self.color_off_reason(config.light, config.tracking) {
            return Some(why.to_string());
        }
        if !(config.color_texture || config.tracking == crate::modes::TrackingMode::Color) {
            return Some("colour is off for this scan".to_string());
        }
        None
    }
}

/// A laser setting a driver offers ([`ScannerCapabilities::laser_settings`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LaserSetting {
    /// `DeviceParam::LaserPower` / `ScanConfig::laser_power`, 1..=10.
    Power,
    /// `DeviceParam::LaserExposure` / `ScanConfig::laser_exposure_us`: how long the lasers are lit
    /// per frame, µs, within `min_us..=max_us`.
    Exposure { min_us: u32, max_us: u32 },
}

/// When `DeviceParam::DepthExposure` / `DepthGain` take effect.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum CameraControl {
    /// Sent to the scanner at once, also while it streams.
    #[default]
    Live,
    /// Used when a scan starts (`ScanConfig::camera_override`). A change while the scanner streams
    /// is not sent (the link takes no settings during a stream); it applies at the next start.
    NextStart,
    /// The mode keeps its preset exposure and gain on this link; changes do nothing. `why` says so
    /// in the user's words.
    Preset { why: String },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TurntableMode {
    TurntableContinuous,
    TurntableStep,
    HandheldFreeform,
    /// Start handheld and discard provisional fusion if independent marker motion is confirmed.
    Auto,
}

impl TurntableMode {
    pub fn is_turntable(self) -> bool {
        matches!(self, Self::TurntableContinuous | Self::TurntableStep)
    }

    pub fn label(&self) -> &'static str {
        match self {
            TurntableMode::TurntableContinuous => "Turntable (Continuous 360°)",
            TurntableMode::TurntableStep => "Turntable (Step-by-Step)",
            TurntableMode::HandheldFreeform => "Handheld (Freeform)",
            TurntableMode::Auto => "Auto",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum AccuracyPreset {
    HighDetail,  // 0.3 mm
    Standard,    // 0.5 mm
    FastPreview, // 1.0 mm
}

impl AccuracyPreset {
    /// Spacing of the fused surface points. Pitches finer than the sensor's depth noise
    /// (~0.25 mm RMS on the POP 4) only add noise, so the finest preset is 0.3 mm.
    pub fn point_pitch_mm(&self) -> f32 {
        match self {
            AccuracyPreset::HighDetail => 0.3,
            AccuracyPreset::Standard => 0.5,
            AccuracyPreset::FastPreview => 1.0,
        }
    }

    pub fn label(&self) -> &'static str {
        match self {
            AccuracyPreset::HighDetail => "High Detail (0.3 mm)",
            AccuracyPreset::Standard => "Standard (0.5 mm)",
            AccuracyPreset::FastPreview => "Fast Preview (1.0 mm)",
        }
    }
}

/// Configuration submitted to start a scanning session
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScanConfig {
    /// Light source / depth method (Revo's "scan mode").
    pub light: crate::modes::LightSource,
    /// Frame alignment method.
    pub tracking: crate::modes::TrackingMode,
    /// Material / subject preset (exposure, gain, depth range, filtering).
    pub object: crate::modes::ObjectType,
    pub turntable_mode: TurntableMode,
    pub accuracy: AccuracyPreset,
    pub color_texture: bool,
    pub fps: u32,
    pub laser_power: u8, // 1..10
    pub depth_exposure_us: u32,
    pub depth_gain: u8,
    pub rgb_exposure_us: Option<u32>,
    pub rgb_gain: Option<u8>,
    /// The user changed exposure/gain from the object preset: drivers use `depth_exposure_us`
    /// and `depth_gain` at stream start instead of the preset values.
    pub camera_override: bool,
    /// The user's laser exposure (µs) for the laser-line modes, where the driver offers
    /// [`LaserSetting::Exposure`]. `None`: the mode's preset start value, adjusted automatically
    /// where the mode does that; a value: this one, not adjusted.
    #[serde(default)]
    pub laser_exposure_us: Option<u32>,
}

impl Default for ScanConfig {
    fn default() -> Self {
        Self {
            // Handheld unless the user picks a turntable: turntable capture removes everything
            // but the object on the turntable (scancraft-pipeline `TurntableFilter`).
            turntable_mode: TurntableMode::HandheldFreeform,
            light: crate::modes::LightSource::FullFieldHd,
            tracking: crate::modes::TrackingMode::Feature,
            object: crate::modes::ObjectType::General,
            accuracy: AccuracyPreset::Standard,
            color_texture: false,
            fps: 15,
            laser_power: 5,
            depth_exposure_us: 10000,
            depth_gain: 2,
            rgb_exposure_us: Some(15000),
            rgb_gain: Some(1),
            camera_override: false,
            laser_exposure_us: None,
        }
    }
}

/// Runtime parameters adjustable while connected or scanning
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum DeviceParam {
    DepthExposure(u32),
    DepthGain(u8),
    LaserPower(u8),
    /// Laser exposure, µs ([`LaserSetting::Exposure`]).
    LaserExposure(u32),
    LaserMode(String),
    RgbExposure(u32),
    RgbGain(u8),
    TurntableSpeed(u8),
    TurntableRotationAngle(f32),
}

/// Frames a driver lost before they reached the app's scan worker. The app writes a snapshot
/// into the capture record (`capture.json`, `frames`) and its log, so a pass that looks sparse
/// says whether the scanner delivered fewer frames or the host dropped them.
#[derive(Debug, Default)]
pub struct FrameDropCounters {
    weak_signal: std::sync::atomic::AtomicU64,
    weak_streak: std::sync::atomic::AtomicU64,
    device_unsent: std::sync::atomic::AtomicU64,
    latest_replaced: std::sync::atomic::AtomicU64,
    packet_replaced: std::sync::atomic::AtomicU64,
}

/// A [`FrameDropCounters`] reading.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct FrameDrops {
    pub weak_signal: u64,
    pub weak_streak: u64,
    /// Frames handed to the app's latest-frame slot that a newer frame replaced before the scan
    /// worker took them (`latest_frames`: the scan was not keeping up, and works on the newest).
    pub device_unsent: u64,
    /// Decoded frames replaced in the newest-frame slot before the frame thread took them (only
    /// the newest frame is turned into a sensor frame; an older one is dropped here).
    pub latest_replaced: u64,
    /// Received packets replaced in the packet slot before the decode thread took them (links
    /// that decode on a thread of their own after the read, POP 4 over Wi-Fi; 0 elsewhere). Such
    /// a packet is in the raw recording but was never decoded.
    pub packet_replaced: u64,
}

impl FrameDropCounters {
    /// Called on complete stripe packets even when the signal veto prevents delivery.
    pub fn observe_signal(&self, usable: bool) {
        use std::sync::atomic::Ordering::Relaxed;
        if usable {
            self.weak_streak.store(0, Relaxed);
        } else {
            self.weak_signal.fetch_add(1, Relaxed);
            self.weak_streak.fetch_add(1, Relaxed);
        }
    }


    /// Zeroes every counter (a new stream start starts a new session).
    pub fn reset(&self) {
        use std::sync::atomic::Ordering::Relaxed;
        self.weak_signal.store(0, Relaxed);
        self.weak_streak.store(0, Relaxed);
        self.device_unsent.store(0, Relaxed);
        self.latest_replaced.store(0, Relaxed);
        self.packet_replaced.store(0, Relaxed);
    }

    /// A frame waiting for the scan worker was replaced by a newer one (`latest_frames`).
    pub fn count_unsent(&self) {
        self.device_unsent.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }

    /// One decoded frame was replaced in the newest-frame slot.
    pub fn count_latest_replaced(&self) {
        self.latest_replaced.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }

    /// One received packet was replaced before it was decoded.
    pub fn count_packet_replaced(&self) {
        self.packet_replaced.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }

    pub fn snapshot(&self) -> FrameDrops {
        use std::sync::atomic::Ordering::Relaxed;
        FrameDrops {
            weak_signal: self.weak_signal.load(Relaxed),
            weak_streak: self.weak_streak.load(Relaxed),
            device_unsent: self.device_unsent.load(Relaxed),
            latest_replaced: self.latest_replaced.load(Relaxed),
            packet_replaced: self.packet_replaced.load(Relaxed),
        }
    }
}
