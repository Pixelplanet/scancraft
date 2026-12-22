//! Driver conformance kit: a transport-agnostic check of a [`ScannerDevice`] against the contract
//! `scancraft-driver` makes with the app, the pipeline and the tracker.
//!
//! Run it while bringing up a driver (`docs/guides/adding-a-scanner.md`, phase 4):
//!
//! ```no_run
//! # async fn run(driver: &dyn scancraft_driver::ScannerDriver, transport: &scancraft_driver::DeviceTransport) {
//! use scancraft_driver::conformance::{connect_and_run, ConformanceOptions};
//! let report = connect_and_run(driver, transport, &ConformanceOptions::default()).await;
//! println!("{report}");
//! assert!(report.is_ok(), "the driver failed the conformance kit");
//! # }
//! ```
//!
//! The kit talks to the device only through [`ScannerDevice`], so it works over Wi-Fi, USB or a
//! fake. Which checks run is configurable ([`ConformanceOptions`]); each result is
//! pass / fail / skipped with a reason, and every check that opens a stream closes it again before
//! returning — also when it fails (there is a safety net between checks and the scan check itself
//! stops the stream it opened).
//!
//! What it does *not* check: that the depth is geometrically correct. A flat target's plane RMS
//! and a known object's size need a scene and belong in the driver's own example tool (phase 2 of
//! the guide). The kit checks the contract: sizes, units in the declared working range, monotonic
//! time, capabilities vs behaviour, clean stop paths and recording.

use crate::modes::{Availability, LightSource, ModeSupport, ObjectType, TrackingMode};
use crate::recording::RecordingTarget;
use crate::traits::{ScannerDevice, ScannerDriver};
use crate::types::{
    DeviceInfo, DeviceParam, DeviceTransport, ScanConfig, ScannerCapabilities, TurntableMode,
};
use scancraft_core::{DepthMap, PreviewFrame, RgbImage, SensorFrame};
use std::path::PathBuf;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};
#[cfg(test)]
use tokio::sync::mpsc;
use tokio::time::timeout;

/// Outcome of one check.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckOutcome {
    Pass,
    Fail,
    /// Not applicable to this device, or turned off in the options; `detail` says why.
    Skipped,
}

impl CheckOutcome {
    pub fn label(self) -> &'static str {
        match self {
            Self::Pass => "PASS",
            Self::Fail => "FAIL",
            Self::Skipped => "SKIP",
        }
    }
}

/// One line of a [`ConformanceReport`].
#[derive(Debug, Clone)]
pub struct CheckResult {
    /// Stable check name (`device_info`, `scan_stream`, ...), for scripts and grep.
    pub name: &'static str,
    pub outcome: CheckOutcome,
    /// What was observed: counts, frame rate, the reason for a failure.
    pub detail: String,
    pub elapsed: Duration,
}

/// What the kit found. `is_ok()` only if no check failed.
#[derive(Debug, Clone, Default)]
pub struct ConformanceReport {
    pub driver_id: String,
    /// `DeviceInfo::model` of the device that was checked.
    pub model: String,
    pub checks: Vec<CheckResult>,
}

impl ConformanceReport {
    pub fn passed(&self) -> usize {
        self.checks.iter().filter(|c| c.outcome == CheckOutcome::Pass).count()
    }

    pub fn failed(&self) -> usize {
        self.checks.iter().filter(|c| c.outcome == CheckOutcome::Fail).count()
    }

    pub fn skipped(&self) -> usize {
        self.checks.iter().filter(|c| c.outcome == CheckOutcome::Skipped).count()
    }

    pub fn is_ok(&self) -> bool {
        self.failed() == 0
    }

    pub fn failures(&self) -> impl Iterator<Item = &CheckResult> {
        self.checks.iter().filter(|c| c.outcome == CheckOutcome::Fail)
    }

    pub fn check(&self, name: &str) -> Option<&CheckResult> {
        self.checks.iter().find(|c| c.name == name)
    }
}

impl std::fmt::Display for ConformanceReport {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        writeln!(
            f,
            "Conformance of {}{}: {} passed, {} failed, {} skipped",
            if self.model.is_empty() { "the device" } else { &self.model },
            if self.driver_id.is_empty() { String::new() } else { format!(" (driver '{}')", self.driver_id) },
            self.passed(),
            self.failed(),
            self.skipped()
        )?;
        for c in &self.checks {
            writeln!(
                f,
                "  [{:<4}] {:<24} {:>6.2} s  {}",
                c.outcome.label(),
                c.name,
                c.elapsed.as_secs_f32(),
                c.detail
            )?;
        }
        Ok(())
    }
}

/// Knobs of the kit. The defaults are meant for a real device: five frames, generous timeouts,
/// every check on. Tests and quick iterations shorten the timeouts and turn checks off.
#[derive(Debug, Clone)]
pub struct ConformanceOptions {
    /// Configuration used for the scan checks (light / tracking / object / colour). If it is not
    /// available on the device, the kit picks the first available mode instead.
    pub config: ScanConfig,
    /// Frames the scan check requires.
    pub frames: usize,
    /// Preview frames the preview check requires.
    pub preview_frames: usize,
    /// How long to wait for one frame.
    pub frame_timeout: Duration,
    /// How long start / stop / pause / disconnect may take.
    pub operation_timeout: Duration,
    /// How long a stopped stream may take to close its receiver (after the last frame).
    pub close_timeout: Duration,
    /// After pause, frames already in flight are drained for this long...
    pub pause_settle: Duration,
    /// ...then no frame may arrive for this long.
    pub pause_quiet: Duration,
    /// Start every declared light source once (available modes must start, `NotImplemented` ones
    /// must return an error without hanging). On real hardware this powers the emitters.
    pub check_declared_modes: bool,
    /// Record a short scan and check the files and `recording_info`.
    pub check_recording: bool,
    /// Checks to leave out (stable names from [`CHECK_NAMES`]). They are reported as skipped.
    /// `connect` runs before the others and cannot be skipped.
    pub skip_checks: Vec<String>,
    /// Extra parameters the driver author knows this device cannot honour, with a label.
    /// [`check_set_parameter`](run_device) derives some from the capabilities already.
    pub extra_unsupported_params: Vec<(String, DeviceParam)>,
    /// Record into this folder instead of a fresh temporary one (kept, not deleted).
    pub record_dir: Option<PathBuf>,
}

impl Default for ConformanceOptions {
    fn default() -> Self {
        Self {
            config: ScanConfig::default(),
            frames: 5,
            preview_frames: 2,
            frame_timeout: Duration::from_secs(5),
            operation_timeout: Duration::from_secs(10),
            close_timeout: Duration::from_secs(3),
            pause_settle: Duration::from_millis(300),
            pause_quiet: Duration::from_millis(400),
            check_declared_modes: true,
            check_recording: true,
            skip_checks: Vec::new(),
            extra_unsupported_params: Vec::new(),
            record_dir: None,
        }
    }
}

/// Stable check names, in report order. `connect` runs before the others and cannot be skipped.
pub const CHECK_NAMES: &[&str] = &[
    "connect",
    "device_info",
    "capabilities",
    "declared_modes",
    "preview_start_stop",
    "scan_stream",
    "pause_resume",
    "stop_during_start",
    "set_parameter_unsupported",
    "recording",
    "disconnect_after_errors",
];

impl ConformanceOptions {
    /// The first run on hardware whose stop paths are not proven yet. One scan start and one stop
    /// after frames (`scan_stream`); no emitter switching, no `stop_during_start` (stop before
    /// the first frame) and no disconnect while a stream is live — those are the host-side
    /// actions that wedged the POP 4's media server. Pause, recording and disconnect are left
    /// out too, so there is no second start and no mid-stream close. The frame timeout is raised
    /// to 15 s: a device whose first frame takes several seconds (the MetroX needs 7-9 s from
    /// stream start) must not fail the kit on the default 5 s.
    pub fn gentle() -> Self {
        Self {
            frame_timeout: Duration::from_secs(15),
            check_declared_modes: false,
            skip_checks: ["pause_resume", "stop_during_start", "recording", "disconnect_after_errors"]
                .iter()
                .map(|name| name.to_string())
                .collect(),
            ..Self::default()
        }
    }
}

/// Connect through `driver`, then run every check on the device. A failed or hanging connect is
/// reported as the `connect` check; there is nothing to check after that.
pub async fn connect_and_run(
    driver: &dyn ScannerDriver,
    transport: &DeviceTransport,
    options: &ConformanceOptions,
) -> ConformanceReport {
    let mut report = ConformanceReport {
        driver_id: driver.id().to_string(),
        model: String::new(),
        checks: Vec::new(),
    };
    let started = Instant::now();
    match timeout(options.operation_timeout, driver.connect(transport)).await {
        Ok(Ok(mut device)) => {
            record(&mut report, "connect", started, Step::Pass(format!("connected over {}", transport.description())));
            let mut device_report = run_device(&mut *device, options).await;
            device_report.driver_id = std::mem::take(&mut report.driver_id);
            report.checks.append(&mut device_report.checks);
            report.model = device_report.model;
        }
        Ok(Err(e)) => record(&mut report, "connect", started, Step::Fail(format!("connect failed: {e}"))),
        Err(_) => record(
            &mut report,
            "connect",
            started,
            Step::Fail(format!("connect did not return within {:?}", options.operation_timeout)),
        ),
    }
    report
}

/// Run every check on an already connected device (tests, or a driver that opens its connection
/// itself). The device is disconnected by the last check.
pub async fn run_device(device: &mut dyn ScannerDevice, options: &ConformanceOptions) -> ConformanceReport {
    let mut report = ConformanceReport {
        driver_id: String::new(),
        model: device.info().model.clone(),
        checks: Vec::new(),
    };
    // Each check gets a safety net: whatever happened, do not leave a stream running for the next
    // check (or for the scanner after the kit ends).
    macro_rules! check {
        ($name:literal, $future:expr) => {{
            let started = Instant::now();
            let step = if options.skip_checks.iter().any(|skip| skip == $name) {
                Step::Skip("left out in the options (see the safety section of the guide)".into())
            } else {
                let step = $future;
                stop_quietly(device, options).await;
                step
            };
            record(&mut report, $name, started, step);
        }};
    }
    check!("device_info", check_device_info(device, options).await);
    check!("capabilities", check_capabilities(device, options).await);
    if options.check_declared_modes {
        check!("declared_modes", check_declared_modes(device, options).await);
    } else {
        record(&mut report, "declared_modes", Instant::now(), Step::Skip("turned off in the options".into()));
    }
    check!("preview_start_stop", check_preview(device, options).await);
    check!("scan_stream", check_scan(device, options).await);
    check!("pause_resume", check_pause_resume(device, options).await);
    check!("stop_during_start", check_stop_during_start(device, options).await);
    check!("set_parameter_unsupported", check_set_parameter(device, options).await);
    if options.check_recording {
        check!("recording", check_recording(device, options).await);
    } else {
        record(&mut report, "recording", Instant::now(), Step::Skip("turned off in the options".into()));
    }
    check!("disconnect_after_errors", check_disconnect(device, options).await);
    report
}

/// Result of one check before it becomes a [`CheckResult`].
#[derive(Debug)]
enum Step {
    Pass(String),
    Fail(String),
    Skip(String),
}

fn record(report: &mut ConformanceReport, name: &'static str, started: Instant, step: Step) {
    let (outcome, detail) = match step {
        Step::Pass(d) => (CheckOutcome::Pass, d),
        Step::Fail(d) => (CheckOutcome::Fail, d),
        Step::Skip(d) => (CheckOutcome::Skipped, d),
    };
    report.checks.push(CheckResult { name, outcome, detail, elapsed: started.elapsed() });
}

/// Stop preview and scan after a check, ignoring errors: some checks already disconnected.
async fn stop_quietly(device: &mut dyn ScannerDevice, options: &ConformanceOptions) {
    let limit = options.operation_timeout.min(Duration::from_secs(2));
    let _ = timeout(limit, device.stop_preview()).await;
    let _ = timeout(limit, device.stop_scan()).await;
}

/// Join failure reasons, capped so one broken frame does not fill the report.
fn problems(list: &[String]) -> String {
    const SHOWN: usize = 6;
    if list.len() <= SHOWN {
        return list.join("; ");
    }
    format!("{}; and {} more", list[..SHOWN].join("; "), list.len() - SHOWN)
}

// ---------------------------------------------------------------------------------- device_info

async fn check_device_info(device: &dyn ScannerDevice, _options: &ConformanceOptions) -> Step {
    let info = device.info();
    let mut bad = Vec::new();
    for (what, value) in [
        ("vendor", &info.vendor),
        ("model", &info.model),
        ("serial_number", &info.serial_number),
        ("firmware_version", &info.firmware_version),
    ] {
        if value.trim().is_empty() {
            bad.push(format!("{what} is empty"));
        }
    }
    let (width, height) = info.depth_resolution;
    if width == 0 || height == 0 {
        bad.push(format!("depth_resolution is {width}x{height}"));
    }
    let (near, far) = info.recommended_distance_range_mm;
    if !(near.is_finite() && far.is_finite() && near > 0.0 && far > near) {
        bad.push(format!("recommended_distance_range_mm is {near}..{far} (needs 0 < near < far)"));
    }
    if let Some(q) = info.imu_to_sensor {
        let norm_sq: f32 = q.iter().map(|x| x * x).sum();
        if q.iter().any(|x| !x.is_finite()) {
            bad.push("imu_to_sensor is not finite".into());
        } else if (norm_sq - 1.0).abs() > 0.01 {
            bad.push(format!("imu_to_sensor is not a unit quaternion (length^2 {norm_sq:.4})"));
        }
    }
    if bad.is_empty() {
        Step::Pass(format!(
            "{} {} firmware {}, depth {}x{}",
            info.vendor, info.model, info.firmware_version, width, height
        ))
    } else {
        Step::Fail(problems(&bad))
    }
}

// -------------------------------------------------------------------------------- capabilities

async fn check_capabilities(device: &mut dyn ScannerDevice, _options: &ConformanceOptions) -> Step {
    let caps: ScannerCapabilities = device.capabilities().clone();
    let info = device.info().clone();
    let imu_stream = device.imu_stream().is_some();
    let mut bad = Vec::new();

    // The declared transports must include the one the device is connected over: the Connect card
    // shows what a device offers, and a user reads it.
    let family = transport_family(&info.active_transport);
    if caps.supported_transports.iter().all(|t| t.trim().is_empty()) {
        bad.push("supported_transports is empty".into());
    } else if family != "virtual" && !caps.supported_transports.iter().any(|t| transport_matches(t, family)) {
        // A real transport must be listed under its family name. Virtual devices (replays,
        // simulators) may name their transport freely, e.g. "Recording".
        bad.push(format!(
            "supported_transports {:?} does not include the active transport ({})",
            caps.supported_transports,
            info.active_transport.description()
        ));
    }

    if caps.has_rgb_camera != info.rgb_resolution.is_some() {
        bad.push(format!(
            "has_rgb_camera is {} but rgb_resolution is {}",
            caps.has_rgb_camera,
            if info.rgb_resolution.is_some() { "set" } else { "None" }
        ));
    }
    if caps.has_imu && !imu_stream {
        bad.push("has_imu is true but imu_stream() returned None".into());
    }
    // A device may return a receiver even while it reports the IMU off (the POP 4 does on
    // firmware v5.3.99: the channel exists, the hardware is not enabled). That is not a
    // contradiction; only a promised-but-missing stream is.
    for name in &caps.supported_laser_modes {
        if name.trim().is_empty() {
            bad.push("supported_laser_modes has an empty name".into());
            break;
        }
    }

    // Mode lists: no duplicates, every combination names listed modes, at least one usable mode.
    for (i, (light, _)) in caps.modes.light_sources.iter().enumerate() {
        if caps.modes.light_sources[..i].iter().any(|(other, _)| other == light) {
            bad.push(format!("light source {} is listed twice", light.label()));
        }
    }
    for (i, (tracking, _)) in caps.modes.tracking_modes.iter().enumerate() {
        if caps.modes.tracking_modes[..i].iter().any(|(other, _)| other == tracking) {
            bad.push(format!("tracking mode {} is listed twice", tracking.label()));
        }
    }
    for (i, (object, _)) in caps.modes.object_types.iter().enumerate() {
        if caps.modes.object_types[..i].iter().any(|(other, _)| other == object) {
            bad.push(format!("object preset {} is listed twice", object.label()));
        }
    }
    for (light, tracking, object) in &caps.modes.combinations {
        if !caps.modes.light_sources.iter().any(|(x, _)| x == light) {
            bad.push(format!("combination names unlisted light source {}", light.label()));
        }
        if !caps.modes.tracking_modes.iter().any(|(x, _)| x == tracking) {
            bad.push(format!("combination names unlisted tracking mode {}", tracking.label()));
        }
        if !caps.modes.object_types.iter().any(|(x, _)| x == object) {
            bad.push(format!("combination names unlisted object preset {}", object.label()));
        }
    }
    let usable = if caps.modes.combinations.is_empty() {
        caps.modes.light_sources.iter().any(|(_, a)| a.is_available())
            && caps.modes.tracking_modes.iter().any(|(_, a)| a.is_available())
            && caps.modes.object_types.iter().any(|(_, a)| a.is_available())
    } else {
        caps.modes.combinations.iter().any(|(l, t, o)| caps.modes.can_scan(*l, *t, *o))
    };
    if !usable {
        bad.push("no scan mode is available".into());
    }
    if caps.modes.light(LightSource::Turntable).is_available() && !caps.has_hardware_turntable_control {
        bad.push("Auto Turntable is available but has_hardware_turntable_control is false".into());
    }
    if caps.modes.tracking(TrackingMode::Marker).is_available() && !caps.supports_marker_tracking {
        bad.push("Marker tracking is available but supports_marker_tracking is false".into());
    }
    if caps.modes.tracking(TrackingMode::Feature).is_available() && !caps.supports_feature_tracking {
        bad.push("Feature tracking is available but supports_feature_tracking is false".into());
    }

    // Texts for the Scan Setup dialog are optional. When a driver gives some: they name listed
    // options only, the "use for" line is never empty, and the recommended start can be started.
    let texts = &caps.modes.info;
    for (light, t) in &texts.lights {
        if !caps.modes.light_sources.iter().any(|(x, _)| x == light) {
            bad.push(format!("mode text for unlisted light source {}", light.label()));
        } else if t.use_for.trim().is_empty() {
            bad.push(format!("the text of light source {} has no use_for line", light.label()));
        }
    }
    for (tracking, t) in &texts.tracking {
        if !caps.modes.tracking_modes.iter().any(|(x, _)| x == tracking) {
            bad.push(format!("mode text for unlisted tracking mode {}", tracking.label()));
        } else if t.use_for.trim().is_empty() {
            bad.push(format!("the text of tracking mode {} has no use_for line", tracking.label()));
        }
    }
    for (object, t) in &texts.objects {
        if !caps.modes.object_types.iter().any(|(x, _)| x == object) {
            bad.push(format!("mode text for unlisted object preset {}", object.label()));
        } else if t.use_for.trim().is_empty() {
            bad.push(format!("the text of object preset {} has no use_for line", object.label()));
        }
    }
    // A text that states a status, a speed or a distance names the document it comes from.
    let texts_all = texts.lights.iter().map(|(l, t)| (l.label().to_string(), t)).chain(texts.tracking.iter().map(|(x, t)| (x.label().to_string(), t))).chain(texts.objects.iter().map(|(o, t)| (o.label().to_string(), t)));
    for (name, t) in texts_all {
        let claims = !t.status.trim().is_empty() || !t.speed.trim().is_empty() || t.distance_mm.is_some();
        if claims && t.source.trim().is_empty() {
            bad.push(format!("the text of {name} states a status, speed or distance but names no source"));
        }
    }
    if let Some(r) = &texts.recommended {
        if !caps.modes.can_scan(r.light, r.tracking, r.object) {
            bad.push(format!("the recommended start ({} / {} / {}) cannot be started", r.light.label(), r.tracking.label(), r.object.label()));
        }
    }

    if bad.is_empty() {
        Step::Pass(format!(
            "{} light source(s), {} tracking mode(s), {} object preset(s); transports {:?}",
            caps.modes.light_sources.len(),
            caps.modes.tracking_modes.len(),
            caps.modes.object_types.len(),
            caps.supported_transports
        ))
    } else {
        Step::Fail(problems(&bad))
    }
}

fn transport_family(transport: &DeviceTransport) -> &'static str {
    match transport {
        DeviceTransport::WiFi { .. } => "wifi",
        DeviceTransport::Usb { .. } => "usb",
        DeviceTransport::Virtual { .. } => "virtual",
    }
}

fn transport_matches(declared: &str, family: &str) -> bool {
    let normalized: String = declared.to_lowercase().chars().filter(|c| c.is_alphanumeric()).collect();
    normalized.contains(family)
}

// ------------------------------------------------------------------------------ declared_modes

async fn check_declared_modes(device: &mut dyn ScannerDevice, options: &ConformanceOptions) -> Step {
    let modes = device.capabilities().modes.clone();
    let mut started = Vec::new();
    let mut rejected_as_declared = Vec::new();
    let mut bad = Vec::new();
    let mut declared = 0usize;
    for light in LightSource::ALL {
        let availability = modes.light(light);
        if matches!(availability, Availability::Unsupported) {
            continue;
        }
        declared += 1;
        let Some((tracking, object)) = choose_combination(&modes, light) else {
            bad.push(format!("{}: no available tracking mode and object preset to start it with", light.label()));
            continue;
        };
        let mut config = options.config.clone();
        config.light = light;
        config.tracking = tracking;
        config.object = object;
        config.turntable_mode = if light == LightSource::Turntable {
            TurntableMode::TurntableContinuous
        } else {
            TurntableMode::HandheldFreeform
        };
        match timeout(options.operation_timeout, device.start_scan(&config)).await {
            Err(_) => bad.push(format!(
                "{}: start_scan did not return within {:?}",
                light.label(),
                options.operation_timeout
            )),
            Ok(Ok(receiver)) => {
                // It started: stop it before the next mode (lasers must not stay on).
                let _ = timeout(options.operation_timeout, device.stop_scan()).await;
                drop(receiver);
                match availability {
                    Availability::Available => started.push(light.label()),
                    Availability::NotImplemented(reason) => bad.push(format!(
                        "{}: declared NotImplemented ({reason}) but start_scan succeeded",
                        light.label()
                    )),
                    Availability::Unsupported => {}
                }
            }
            Ok(Err(e)) => match availability {
                Availability::Available => {
                    bad.push(format!("{}: declared Available but start_scan failed: {e}", light.label()))
                }
                Availability::NotImplemented(_) => rejected_as_declared.push(light.label()),
                Availability::Unsupported => {}
            },
        }
    }
    if declared == 0 {
        return Step::Skip("no light source is declared".into());
    }
    if bad.is_empty() {
        Step::Pass(format!(
            "started: {}; returned an error as declared: {}",
            if started.is_empty() { "none".to_string() } else { started.join(", ") },
            if rejected_as_declared.is_empty() { "none".to_string() } else { rejected_as_declared.join(", ") }
        ))
    } else {
        Step::Fail(problems(&bad))
    }
}

/// A tracking mode and object preset that can be started with `light`: a declared combination if
/// there is one, else the first available of each.
fn choose_combination(modes: &ModeSupport, light: LightSource) -> Option<(TrackingMode, ObjectType)> {
    if let Some((_, tracking, object)) = modes.combinations.iter().find(|(l, _, _)| *l == light) {
        return Some((*tracking, *object));
    }
    let tracking = TrackingMode::ALL.into_iter().find(|t| modes.tracking(*t).is_available())?;
    let object = ObjectType::ALL.into_iter().find(|o| modes.object(*o).is_available())?;
    Some((tracking, object))
}

/// `options.config` if the device can scan it, else the first combination it can scan.
fn working_config(modes: &ModeSupport, base: &ScanConfig) -> Option<ScanConfig> {
    let pick = |light: LightSource, tracking: TrackingMode, object: ObjectType| {
        if !modes.can_scan(light, tracking, object) {
            return None;
        }
        let mut config = base.clone();
        config.light = light;
        config.tracking = tracking;
        config.object = object;
        config.turntable_mode = if light == LightSource::Turntable {
            TurntableMode::TurntableContinuous
        } else {
            TurntableMode::HandheldFreeform
        };
        Some(config)
    };
    if let Some(config) = pick(base.light, base.tracking, base.object) {
        return Some(config);
    }
    for (light, tracking, object) in &modes.combinations {
        if let Some(config) = pick(*light, *tracking, *object) {
            return Some(config);
        }
    }
    let light = LightSource::ALL.into_iter().find(|l| modes.light(*l).is_available())?;
    let tracking = TrackingMode::ALL.into_iter().find(|t| modes.tracking(*t).is_available())?;
    let object = ObjectType::ALL.into_iter().find(|o| modes.object(*o).is_available())?;
    pick(light, tracking, object)
}

// -------------------------------------------------------------------------------------- preview

async fn check_preview(device: &mut dyn ScannerDevice, options: &ConformanceOptions) -> Step {
    let mut bad = Vec::new();
    let mut receiver = match timeout(options.operation_timeout, device.start_preview()).await {
        Ok(Ok(receiver)) => receiver,
        Ok(Err(e)) => return Step::Fail(format!("start_preview failed: {e}")),
        Err(_) => {
            return Step::Fail(format!(
                "start_preview did not return within {:?}",
                options.operation_timeout
            ))
        }
    };
    let mut previous_timestamp: Option<u64> = None;
    let mut received = 0usize;
    for _ in 0..options.preview_frames.max(1) {
        match timeout(options.frame_timeout, receiver.recv()).await {
            Ok(Some(frame)) => {
                received += 1;
                validate_preview(&frame, &mut previous_timestamp, &mut bad);
            }
            Ok(None) => {
                bad.push("the preview stream closed before the required frames arrived".into());
                break;
            }
            Err(_) => {
                bad.push(format!("no preview frame within {:?}", options.frame_timeout));
                break;
            }
        }
    }
    match timeout(options.operation_timeout, device.stop_preview()).await {
        Ok(Ok(())) => {}
        Ok(Err(e)) => bad.push(format!("stop_preview failed: {e}")),
        Err(_) => bad.push(format!("stop_preview did not return within {:?}", options.operation_timeout)),
    }
    if let Err(e) = wait_closed(async || receiver.recv().await, options.close_timeout).await {
        bad.push(format!("after stop_preview the preview stream {e}"));
    }
    if bad.is_empty() {
        Step::Pass(format!("{received} preview frame(s), stop closed the stream"))
    } else {
        Step::Fail(problems(&bad))
    }
}

fn validate_preview(frame: &PreviewFrame, previous_timestamp: &mut Option<u64>, bad: &mut Vec<String>) {
    if let Some(previous) = *previous_timestamp {
        if frame.timestamp_ms < previous {
            bad.push(format!(
                "preview timestamp went backwards: {} ms after {previous} ms",
                frame.timestamp_ms
            ));
        }
    }
    *previous_timestamp = Some(frame.timestamp_ms);
    if frame.ir_image.is_none() && frame.rgb_image.is_none() {
        bad.push("a preview frame has neither an IR nor an RGB image".into());
    }
    if let Some(image) = &frame.ir_image {
        validate_image(image, "preview IR", bad);
    }
    if let Some(image) = &frame.rgb_image {
        validate_image(image, "preview RGB", bad);
    }
    if let Some(distance) = frame.average_distance_mm {
        if !distance.is_finite() || distance <= 0.0 {
            bad.push(format!("average_distance_mm is {distance}"));
        }
    }
}

fn validate_image(image: &RgbImage, what: &str, bad: &mut Vec<String>) {
    if image.width == 0 || image.height == 0 {
        bad.push(format!("{what} image is {}x{}", image.width, image.height));
        return;
    }
    if !matches!(image.channels, 1 | 3 | 4) {
        bad.push(format!("{what} image has {} channels", image.channels));
        return;
    }
    let expected = image.width as usize * image.height as usize * image.channels as usize;
    if image.data.len() != expected {
        bad.push(format!(
            "{what} image is {}x{}x{}, so its data must be {expected} bytes, not {}",
            image.width,
            image.height,
            image.channels,
            image.data.len()
        ));
    }
}

/// Wait until a stopped stream's receiver closes. Returns `Err(what happened)` if frames keep
/// coming past `limit`.
async fn wait_closed<T>(mut recv: impl std::ops::AsyncFnMut() -> Option<T>, limit: Duration) -> Result<(), String> {
    let deadline = Instant::now() + limit;
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Err(format!("kept sending frames for more than {limit:?}"));
        }
        match timeout(left, recv()).await {
            Ok(Some(_)) => continue,
            Ok(None) => return Ok(()),
            Err(_) => return Err(format!("kept sending frames for more than {limit:?}")),
        }
    }
}

// ----------------------------------------------------------------------------------------- scan

async fn check_scan(device: &mut dyn ScannerDevice, options: &ConformanceOptions) -> Step {
    let info = device.info().clone();
    let modes = device.capabilities().modes.clone();
    let Some(config) = working_config(&modes, &options.config) else {
        return Step::Skip("no scan mode is available on this device".into());
    };
    let mut bad = Vec::new();
    let mut receiver = match timeout(options.operation_timeout, device.start_scan(&config)).await {
        Ok(Ok(receiver)) => receiver,
        Ok(Err(e)) => return Step::Fail(format!("start_scan failed: {e}")),
        Err(_) => {
            return Step::Fail(format!(
                "start_scan did not return within {:?}",
                options.operation_timeout
            ))
        }
    };
    let started = Instant::now();
    let mut previous_timestamp: Option<u64> = None;
    let mut previous_index: Option<u64> = None;
    let mut depth_frames = 0usize;
    let mut received = 0usize;
    let mut first_timestamp = 0u64;
    let mut last_timestamp = 0u64;
    let required = options.frames.max(1);
    for _ in 0..required {
        match timeout(options.frame_timeout, receiver.recv()).await {
            Ok(Some(frame)) => {
                received += 1;
                if received == 1 {
                    first_timestamp = frame.timestamp_ms;
                }
                last_timestamp = frame.timestamp_ms;
                validate_sensor_frame(
                    &frame,
                    &info,
                    &mut previous_timestamp,
                    &mut previous_index,
                    &mut depth_frames,
                    &mut bad,
                );
            }
            Ok(None) => {
                bad.push(format!("the stream closed after {received} of {required} frames"));
                break;
            }
            Err(_) => {
                bad.push(format!("frame {} did not arrive within {:?}", received + 1, options.frame_timeout));
                break;
            }
        }
    }
    let elapsed = started.elapsed();
    match timeout(options.operation_timeout, device.stop_scan()).await {
        Ok(Ok(())) => {}
        Ok(Err(e)) => bad.push(format!("stop_scan failed: {e}")),
        Err(_) => bad.push(format!("stop_scan did not return within {:?}", options.operation_timeout)),
    }
    if let Err(e) = wait_closed(async || receiver.recv().await, options.close_timeout).await {
        bad.push(format!("after stop_scan the stream {e}"));
    }
    if config.light == LightSource::FullFieldHd && depth_frames == 0 {
        bad.push("no frame carried a depth map, but this mode computes depth on the device".into());
    }
    if bad.is_empty() {
        let fps = if last_timestamp > first_timestamp {
            (received.saturating_sub(1)) as f32 * 1000.0 / (last_timestamp - first_timestamp) as f32
        } else {
            0.0
        };
        Step::Pass(format!(
            "{received} frame(s) in {:.2} s ({fps:.1} fps from device timestamps), {depth_frames} with depth",
            elapsed.as_secs_f32()
        ))
    } else {
        Step::Fail(problems(&bad))
    }
}

fn validate_sensor_frame(
    frame: &SensorFrame,
    info: &DeviceInfo,
    previous_timestamp: &mut Option<u64>,
    previous_index: &mut Option<u64>,
    depth_frames: &mut usize,
    bad: &mut Vec<String>,
) {
    if let Some(previous) = *previous_timestamp {
        if frame.timestamp_ms < previous {
            bad.push(format!(
                "frame {}: device timestamp {} ms is older than the previous {previous} ms",
                frame.frame_index, frame.timestamp_ms
            ));
        }
    }
    *previous_timestamp = Some(frame.timestamp_ms);
    if let Some(previous) = *previous_index {
        if frame.frame_index <= previous {
            bad.push(format!(
                "frame_index did not increase: {} after {previous}",
                frame.frame_index
            ));
        }
    }
    *previous_index = Some(frame.frame_index);

    let mut payload = false;
    if let Some(depth) = &frame.depth {
        payload = true;
        *depth_frames += 1;
        validate_depth(depth, info, bad);
    }
    if let Some(ir) = &frame.ir {
        payload = true;
        validate_image(&ir.left, "left IR", bad);
        if let Some(right) = &ir.right {
            validate_image(right, "right IR", bad);
        }
    }
    if let Some(color) = &frame.color {
        payload = true;
        validate_image(&color.image, "colour", bad);
    }
    if frame.fringes.is_some() || frame.dots.is_some() {
        payload = true;
    }
    if !payload {
        bad.push(format!("frame {} carries no depth, IR, colour or fringe image", frame.frame_index));
    }
}

fn validate_depth(depth: &DepthMap, info: &DeviceInfo, bad: &mut Vec<String>) {
    if depth.width == 0 || depth.height == 0 {
        bad.push(format!("depth map is {}x{}", depth.width, depth.height));
        return;
    }
    if (depth.width, depth.height) != info.depth_resolution {
        bad.push(format!(
            "depth frame is {}x{} but DeviceInfo.depth_resolution is {}x{} (report the resolution the stream really delivers)",
            depth.width, depth.height, info.depth_resolution.0, info.depth_resolution.1
        ));
    }
    let expected = depth.width as usize * depth.height as usize;
    if depth.data.len() != expected {
        bad.push(format!(
            "depth map is {}x{}= {expected} pixels but its data has {} values",
            depth.width,
            depth.height,
            depth.data.len()
        ));
        return;
    }
    if !depth.scale_mm.is_finite() || depth.scale_mm <= 0.0 {
        bad.push(format!("depth scale_mm is {}", depth.scale_mm));
    }
    match depth.intrinsics {
        None => bad.push("depth map has no intrinsics; depth cannot be back-projected".into()),
        Some(k) => {
            if !(k.fx.is_finite() && k.fy.is_finite() && k.cx.is_finite() && k.cy.is_finite())
                || k.fx <= 0.0
                || k.fy <= 0.0
            {
                bad.push(format!("depth intrinsics are not usable: {k:?}"));
            }
        }
    }
    // Units: the median measured depth must lie in the working range the driver declared. A
    // driver sending raw counts, metres or the wrong depth scale lands far outside it.
    let mut sample: Vec<f32> = depth
        .data
        .iter()
        .filter(|value| **value != 0)
        .map(|value| *value as f32 * depth.scale_mm)
        .collect();
    if sample.is_empty() {
        bad.push("depth map has no measured pixels".into());
        return;
    }
    if sample.len() > 20_000 {
        let step = sample.len() / 20_000 + 1;
        sample = sample.into_iter().step_by(step).collect();
    }
    sample.sort_by(f32::total_cmp);
    let median = sample[sample.len() / 2];
    let (near, far) = info.recommended_distance_range_mm;
    if near > 0.0 && far > near && !(near..=far).contains(&median) {
        bad.push(format!(
            "median depth {median:.1} mm is outside the declared working range {near}..{far} mm (depth units or scale_mm wrong?)"
        ));
    }
}

// -------------------------------------------------------------------------------- pause / stop

async fn check_pause_resume(device: &mut dyn ScannerDevice, options: &ConformanceOptions) -> Step {
    let modes = device.capabilities().modes.clone();
    let Some(config) = working_config(&modes, &options.config) else {
        return Step::Skip("no scan mode is available on this device".into());
    };
    let mut bad = Vec::new();
    let mut receiver = match timeout(options.operation_timeout, device.start_scan(&config)).await {
        Ok(Ok(receiver)) => receiver,
        Ok(Err(e)) => return Step::Fail(format!("start_scan failed: {e}")),
        Err(_) => {
            return Step::Fail(format!(
                "start_scan did not return within {:?}",
                options.operation_timeout
            ))
        }
    };
    for _ in 0..2 {
        match timeout(options.frame_timeout, receiver.recv()).await {
            Ok(Some(_)) => {}
            Ok(None) => return Step::Fail("the stream closed before pause".into()),
            Err(_) => return Step::Fail(format!("no frame within {:?} before pause", options.frame_timeout)),
        }
    }
    let mut pause_ok = true;
    for attempt in ["pause_scan", "pause_scan again"] {
        match timeout(options.operation_timeout, device.pause_scan()).await {
            Ok(Ok(())) => {}
            Ok(Err(e)) => {
                bad.push(format!("{attempt} failed: {e}"));
                pause_ok = false;
            }
            Err(_) => {
                bad.push(format!("{attempt} did not return within {:?}", options.operation_timeout));
                pause_ok = false;
            }
        }
    }
    if pause_ok {
        // Let frames that were already in flight pass; then the stream must be quiet.
        let drain_until = Instant::now() + options.pause_settle;
        let mut closed = false;
        loop {
            let left = drain_until.saturating_duration_since(Instant::now());
            if left.is_zero() {
                break;
            }
            match timeout(left, receiver.recv()).await {
                Ok(Some(_)) => continue,
                Ok(None) => {
                    closed = true;
                    break;
                }
                Err(_) => break,
            }
        }
        if closed {
            bad.push("the stream closed while paused".into());
        } else {
            match timeout(options.pause_quiet, receiver.recv()).await {
                Ok(Some(frame)) => bad.push(format!(
                    "frame {} arrived {:?} after pause_scan; a paused stream must stop sending",
                    frame.frame_index, options.pause_quiet
                )),
                Ok(None) => bad.push("the stream closed while paused".into()),
                Err(_) => {}
            }
        }
    }
    let mut resume_ok = true;
    for attempt in ["resume_scan", "resume_scan again"] {
        match timeout(options.operation_timeout, device.resume_scan()).await {
            Ok(Ok(())) => {}
            Ok(Err(e)) => {
                bad.push(format!("{attempt} failed: {e}"));
                resume_ok = false;
            }
            Err(_) => {
                bad.push(format!("{attempt} did not return within {:?}", options.operation_timeout));
                resume_ok = false;
            }
        }
    }
    if resume_ok {
        match timeout(options.frame_timeout, receiver.recv()).await {
            Ok(Some(_)) => {}
            Ok(None) => bad.push("the stream closed instead of resuming".into()),
            Err(_) => bad.push(format!("no frame within {:?} after resume_scan", options.frame_timeout)),
        }
    }
    for attempt in ["stop_scan", "stop_scan again"] {
        match timeout(options.operation_timeout, device.stop_scan()).await {
            Ok(Ok(())) => {}
            Ok(Err(e)) => bad.push(format!("{attempt} failed: {e}")),
            Err(_) => bad.push(format!("{attempt} did not return within {:?}", options.operation_timeout)),
        }
    }
    if let Err(e) = wait_closed(async || receiver.recv().await, options.close_timeout).await {
        bad.push(format!("after stop_scan the stream {e}"));
    }
    if bad.is_empty() {
        Step::Pass(format!(
            "paused without frames for {:?}, resumed and delivered a frame, stop closed the stream",
            options.pause_quiet
        ))
    } else {
        Step::Fail(problems(&bad))
    }
}

async fn check_stop_during_start(device: &mut dyn ScannerDevice, options: &ConformanceOptions) -> Step {
    let modes = device.capabilities().modes.clone();
    let Some(config) = working_config(&modes, &options.config) else {
        return Step::Skip("no scan mode is available on this device".into());
    };
    let mut receiver = match timeout(options.operation_timeout, device.start_scan(&config)).await {
        Ok(Ok(receiver)) => receiver,
        Ok(Err(e)) => return Step::Fail(format!("start_scan failed: {e}")),
        Err(_) => {
            return Step::Fail(format!(
                "start_scan did not return within {:?}",
                options.operation_timeout
            ))
        }
    };
    let started = Instant::now();
    // Stop without reading a frame: the app does exactly this when Stop is pressed while a start
    // is in flight, and the stream must not survive it.
    let mut bad = Vec::new();
    for attempt in ["stop_scan", "stop_scan again"] {
        match timeout(options.operation_timeout, device.stop_scan()).await {
            Ok(Ok(())) => {}
            Ok(Err(e)) => bad.push(format!("{attempt} failed: {e}")),
            Err(_) => bad.push(format!("{attempt} did not return within {:?}", options.operation_timeout)),
        }
    }
    if let Err(e) = wait_closed(async || receiver.recv().await, options.close_timeout).await {
        bad.push(format!("after stop_scan the stream {e}"));
    }
    if bad.is_empty() {
        Step::Pass(format!(
            "started and stopped again before reading a frame; the stream closed in {:.0} ms",
            started.elapsed().as_secs_f32() * 1000.0
        ))
    } else {
        Step::Fail(problems(&bad))
    }
}

// ------------------------------------------------------------------------------- set_parameter

async fn check_set_parameter(device: &mut dyn ScannerDevice, options: &ConformanceOptions) -> Step {
    let caps = device.capabilities().clone();
    let mut unsupported: Vec<(String, DeviceParam)> = Vec::new();
    if !caps.has_rgb_camera {
        unsupported.push(("RgbExposure without an RGB camera".into(), DeviceParam::RgbExposure(1000)));
        unsupported.push(("RgbGain without an RGB camera".into(), DeviceParam::RgbGain(1)));
    }
    if !caps.has_hardware_turntable_control {
        unsupported.push(("TurntableSpeed without a turntable".into(), DeviceParam::TurntableSpeed(1)));
        unsupported.push((
            "TurntableRotationAngle without a turntable".into(),
            DeviceParam::TurntableRotationAngle(15.0),
        ));
    }
    if caps.supported_laser_modes.is_empty() {
        unsupported.push(("LaserPower without lasers".into(), DeviceParam::LaserPower(5)));
        unsupported.push(("LaserMode without lasers".into(), DeviceParam::LaserMode("conformance".into())));
    } else {
        // A name no device declares: accepting it would mean silently doing nothing.
        unsupported.push((
            "an unknown LaserMode".into(),
            DeviceParam::LaserMode("scancraft-conformance-unknown".into()),
        ));
    }
    if !caps.laser_settings.iter().any(|(_, _, s, _)| matches!(s, crate::LaserSetting::Exposure { .. })) {
        unsupported.push(("LaserExposure without a laser exposure setting".into(), DeviceParam::LaserExposure(1000)));
    }
    unsupported.extend(options.extra_unsupported_params.iter().cloned());
    if unsupported.is_empty() {
        return Step::Skip("the device declares no unsupported parameter to try".into());
    }
    let mut bad = Vec::new();
    for (what, param) in &unsupported {
        match timeout(options.operation_timeout, device.set_parameter(param.clone())).await {
            Ok(Ok(())) => bad.push(format!("{what} was accepted, should be an error")),
            Ok(Err(_)) => {}
            Err(_) => bad.push(format!("{what}: set_parameter did not return within {:?}", options.operation_timeout)),
        }
    }
    if bad.is_empty() {
        Step::Pass(format!("{} unsupported parameter(s) rejected", unsupported.len()))
    } else {
        Step::Fail(problems(&bad))
    }
}

// ------------------------------------------------------------------------------------ recording

async fn check_recording(device: &mut dyn ScannerDevice, options: &ConformanceOptions) -> Step {
    let modes = device.capabilities().modes.clone();
    let Some(config) = working_config(&modes, &options.config) else {
        return Step::Skip("no scan mode is available on this device".into());
    };
    let temporary = options.record_dir.is_none();
    let dir = options.record_dir.clone().unwrap_or_else(|| {
        let stamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        std::env::temp_dir().join(format!("scancraft-conformance-{}-{stamp}", std::process::id()))
    });
    if let Err(e) = std::fs::create_dir_all(&dir) {
        return Step::Fail(format!("cannot create the recording folder {}: {e}", dir.display()));
    }
    let target = RecordingTarget::new(dir.join("main.bin"), dir.join("rgb.bin"), false);
    let stats = target.main_stats.clone();
    if !device.set_recording(Some(target)) {
        if temporary {
            let _ = std::fs::remove_dir_all(&dir);
        }
        return Step::Skip("the device reports no stream to record".into());
    }
    let mut bad = Vec::new();
    let started = timeout(options.operation_timeout, device.start_scan(&config)).await;
    let mut receiver = match started {
        Ok(Ok(receiver)) => Some(receiver),
        Ok(Err(e)) => {
            bad.push(format!("start_scan failed: {e}"));
            None
        }
        Err(_) => {
            bad.push(format!("start_scan did not return within {:?}", options.operation_timeout));
            None
        }
    };
    if let Some(receiver) = receiver.as_mut() {
        let required = options.frames.clamp(1, 3);
        for _ in 0..required {
            match timeout(options.frame_timeout, receiver.recv()).await {
                Ok(Some(_)) => {}
                Ok(None) => {
                    bad.push("the stream closed before the recording frames arrived".into());
                    break;
                }
                Err(_) => {
                    bad.push(format!("no frame within {:?}", options.frame_timeout));
                    break;
                }
            }
        }
    }
    match timeout(options.operation_timeout, device.stop_scan()).await {
        Ok(Ok(())) => {}
        Ok(Err(e)) => bad.push(format!("stop_scan failed: {e}")),
        Err(_) => bad.push(format!("stop_scan did not return within {:?}", options.operation_timeout)),
    }
    if let Some(mut receiver) = receiver {
        let _ = wait_closed(async || receiver.recv().await, options.close_timeout).await;
    }
    let _ = device.set_recording(None);
    // The writer runs on its own thread: wait for it to write out its queue.
    let deadline = Instant::now() + options.operation_timeout;
    while !stats.finished.load(Ordering::Relaxed) && Instant::now() < deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    if !stats.finished.load(Ordering::Relaxed) {
        bad.push("the recording writer did not finish after stop_scan".into());
    }
    let bytes = stats.bytes_written.load(Ordering::Relaxed);
    // File bytes alone say nothing: a recorder that was opened writes no bytes until a record
    // arrives, but a header-only file must never count as a recording either.
    if stats.records_written.load(Ordering::Relaxed) == 0 {
        bad.push("the recording is empty".into());
    }
    let info = device.recording_info(&config);
    let files = match &info {
        None => {
            bad.push("recording_info() returned None although the device records".into());
            Vec::new()
        }
        Some(info) => {
            if info.stream.is_null() {
                bad.push("recording_info().stream is null; describe the stream layout there".into());
            }
            if info.files.is_empty() {
                bad.push("recording_info().files is empty; list the files the recording wrote".into());
            }
            for file in &info.files {
                match std::fs::metadata(file) {
                    Ok(meta) if meta.len() > 0 => {}
                    Ok(_) => bad.push(format!("recorded file {} is empty", file.display())),
                    Err(e) => bad.push(format!("recorded file {} cannot be read: {e}", file.display())),
                }
            }
            info.files.clone()
        }
    };
    if temporary {
        let _ = std::fs::remove_dir_all(&dir);
    }
    if bad.is_empty() {
        Step::Pass(format!(
            "wrote {bytes} bytes to {} file(s); recording_info describes the stream",
            files.len()
        ))
    } else {
        Step::Fail(problems(&bad))
    }
}

// ----------------------------------------------------------------------------------- disconnect

async fn check_disconnect(device: &mut dyn ScannerDevice, options: &ConformanceOptions) -> Step {
    let modes = device.capabilities().modes.clone();
    let config = working_config(&modes, &options.config);
    let mut bad = Vec::new();
    let mut receiver = None;
    if let Some(config) = config {
        match timeout(options.operation_timeout, device.start_scan(&config)).await {
            Ok(Ok(frames)) => {
                let mut frames = frames;
                let _ = timeout(options.frame_timeout, frames.recv()).await;
                receiver = Some(frames);
            }
            Ok(Err(e)) => bad.push(format!("start_scan before disconnect failed: {e}")),
            Err(_) => bad.push(format!(
                "start_scan before disconnect did not return within {:?}",
                options.operation_timeout
            )),
        }
    }
    let live = receiver.is_some();
    for attempt in ["disconnect", "disconnect again"] {
        match timeout(options.operation_timeout, device.disconnect()).await {
            Ok(Ok(())) => {}
            Ok(Err(e)) => bad.push(format!("{attempt} failed: {e}")),
            Err(_) => bad.push(format!("{attempt} did not return within {:?}", options.operation_timeout)),
        }
    }
    if let Some(mut receiver) = receiver {
        if let Err(e) = wait_closed(async || receiver.recv().await, options.close_timeout).await {
            bad.push(format!("after disconnect the stream {e}"));
        }
    }
    if bad.is_empty() {
        Step::Pass(if live {
            "disconnected during a live stream; the stream closed and disconnect is idempotent".into()
        } else {
            "disconnected while idle; disconnect is idempotent".to_string()
        })
    } else {
        Step::Fail(problems(&bad))
    }
}

// ----------------------------------------------------------------------------------------- tests

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mock::{MockDevice, MockDriver};
    use crate::recording::{RecordingInfo, RecordingTarget};
    use crate::types::{DiscoveredDevice, DriverError};
    use async_trait::async_trait;
    use scancraft_core::ImuSample;
    use std::sync::atomic::AtomicBool;
    use std::sync::Arc;
    use tokio::sync::broadcast;

    fn virtual_transport() -> DeviceTransport {
        DeviceTransport::Virtual { name: "conformance".into() }
    }

    fn fast_options() -> ConformanceOptions {
        ConformanceOptions {
            frames: 2,
            preview_frames: 2,
            frame_timeout: Duration::from_secs(5),
            operation_timeout: Duration::from_secs(5),
            close_timeout: Duration::from_millis(700),
            pause_settle: Duration::from_millis(150),
            pause_quiet: Duration::from_millis(250),
            check_declared_modes: false,
            check_recording: false,
            ..ConformanceOptions::default()
        }
    }

    /// For runs that must pass: the waits for a frame, an operation and a close get a generous
    /// limit, since they return as soon as the condition is met and a loaded machine can take
    /// seconds for one simulator render. The pause windows stay as they are: there silence is
    /// the expected result, so a longer window would only cost time.
    fn patient(mut options: ConformanceOptions) -> ConformanceOptions {
        options.frame_timeout = Duration::from_secs(60);
        options.operation_timeout = Duration::from_secs(60);
        options.close_timeout = Duration::from_secs(60);
        options
    }

    fn outcome<'a>(report: &'a ConformanceReport, name: &str) -> &'a CheckResult {
        report
            .check(name)
            .unwrap_or_else(|| panic!("no {name} check in\n{report}"))
    }

    #[tokio::test]
    async fn the_simulator_passes_the_conformance_kit() {
        let report = connect_and_run(&MockDriver::new(), &virtual_transport(), &patient(ConformanceOptions::default())).await;
        assert!(report.is_ok(), "{report}");
        // Every check must have run: the simulator offers modes, a parameter it can reject and a
        // recordable stream, so none is allowed to be skipped.
        for check in &report.checks {
            assert_ne!(check.outcome, CheckOutcome::Skipped, "{}: {}", check.name, check.detail);
        }
    }

    #[tokio::test]
    async fn skipped_checks_are_reported_and_do_not_run() {
        let mut options = patient(fast_options());
        options.skip_checks = vec!["stop_during_start".to_string(), "pause_resume".to_string()];
        let report = run_device(&mut MockDevice::new(virtual_transport()), &options).await;
        for name in ["stop_during_start", "pause_resume"] {
            assert_eq!(outcome(&report, name).outcome, CheckOutcome::Skipped, "{report}");
            assert!(outcome(&report, name).detail.contains("left out"), "{report}");
        }
        assert!(report.is_ok(), "{report}");
    }

    /// The gentle preset is the first real-hardware run: one start and stop after frames, no
    /// emitter switching, no stop before the first frame, no disconnect while streaming.
    #[tokio::test]
    async fn the_gentle_preset_leaves_out_the_risky_checks() {
        let report = connect_and_run(&MockDriver::new(), &virtual_transport(), &patient(ConformanceOptions::gentle())).await;
        assert!(report.is_ok(), "{report}");
        for name in ["pause_resume", "stop_during_start", "recording", "disconnect_after_errors"] {
            assert_eq!(outcome(&report, name).outcome, CheckOutcome::Skipped, "{report}");
        }
        assert_eq!(outcome(&report, "declared_modes").outcome, CheckOutcome::Skipped, "{report}");
        assert_eq!(outcome(&report, "scan_stream").outcome, CheckOutcome::Pass, "{report}");
    }

    /// A driver whose `connect` fails: the kit reports it and stops there.
    struct FailingDriver;

    #[async_trait]
    impl ScannerDriver for FailingDriver {
        fn id(&self) -> &'static str {
            "failing"
        }

        fn name(&self) -> &'static str {
            "Failing test driver"
        }

        async fn discover(&self) -> Result<Vec<DiscoveredDevice>, DriverError> {
            Ok(Vec::new())
        }

        async fn connect(&self, _transport: &DeviceTransport) -> Result<Box<dyn ScannerDevice>, DriverError> {
            Err(DriverError::ConnectionFailed("nothing at that address".into()))
        }
    }

    #[tokio::test]
    async fn a_failing_connect_is_reported() {
        let report = connect_and_run(&FailingDriver, &virtual_transport(), &fast_options()).await;
        assert_eq!(outcome(&report, "connect").outcome, CheckOutcome::Fail, "{report}");
        assert_eq!(report.checks.len(), 1, "nothing can be checked after a failed connect:\n{report}");
    }

    #[tokio::test]
    async fn an_empty_model_is_caught() {
        let report = run_device(&mut FlawedDevice::new(Flaw::EmptyModel), &fast_options()).await;
        assert_eq!(outcome(&report, "device_info").outcome, CheckOutcome::Fail, "{report}");
    }

    #[tokio::test]
    async fn a_missing_transport_is_caught() {
        let report = run_device(&mut FlawedDevice::new(Flaw::NoTransports), &fast_options()).await;
        assert_eq!(outcome(&report, "capabilities").outcome, CheckOutcome::Fail, "{report}");
    }

    /// The POP 4 on firmware v5.3.99 reports the IMU off but still hands out the channel. That is
    /// allowed; only `has_imu: true` without a stream is a broken promise.
    #[tokio::test]
    async fn an_imu_channel_with_the_imu_reported_off_is_allowed() {
        let mut device = FlawedDevice::new(Flaw::ImuChannelWhileOff);
        let step = check_capabilities(&mut device, &fast_options()).await;
        assert!(matches!(step, Step::Pass(_)), "{step:?}");
    }

    /// A virtual device (a replay, a simulator) may call its transport what it likes; only real
    /// transports have to be listed under their family name.
    #[tokio::test]
    async fn a_virtual_device_may_name_its_transport_freely() {
        let mut device = FlawedDevice::new(Flaw::VirtualTransportName);
        let step = check_capabilities(&mut device, &fast_options()).await;
        assert!(matches!(step, Step::Pass(_)), "{step:?}");
    }

    #[tokio::test]
    async fn a_mode_declared_available_that_does_not_start_is_caught() {
        let mut options = fast_options();
        options.check_declared_modes = true;
        let report = run_device(&mut FlawedDevice::new(Flaw::AdvertiseVcsel), &options).await;
        assert_eq!(outcome(&report, "declared_modes").outcome, CheckOutcome::Fail, "{report}");
    }

    #[tokio::test]
    async fn a_mode_text_with_a_status_but_no_source_is_caught() {
        let mut device = FlawedDevice::new(Flaw::StatusWithoutSource);
        let step = check_capabilities(&mut device, &fast_options()).await;
        assert!(matches!(&step, Step::Fail(m) if m.contains("names no source")), "{step:?}");
    }

    #[tokio::test]
    async fn a_preview_that_does_not_stop_is_caught() {
        let report = run_device(&mut FlawedDevice::new(Flaw::PreviewStopIgnored), &fast_options()).await;
        assert_eq!(outcome(&report, "preview_start_stop").outcome, CheckOutcome::Fail, "{report}");
    }

    #[tokio::test]
    async fn a_wrong_depth_scale_is_caught() {
        let report = run_device(&mut FlawedDevice::new(Flaw::DepthDoubleScale), &fast_options()).await;
        assert_eq!(outcome(&report, "scan_stream").outcome, CheckOutcome::Fail, "{report}");
        assert!(outcome(&report, "scan_stream").detail.contains("working range"), "{report}");
    }

    #[tokio::test]
    async fn missing_intrinsics_are_caught() {
        let report = run_device(&mut FlawedDevice::new(Flaw::DepthNoIntrinsics), &fast_options()).await;
        assert_eq!(outcome(&report, "scan_stream").outcome, CheckOutcome::Fail, "{report}");
        assert!(outcome(&report, "scan_stream").detail.contains("intrinsics"), "{report}");
    }

    #[tokio::test]
    async fn a_depth_buffer_of_the_wrong_length_is_caught() {
        let report = run_device(&mut FlawedDevice::new(Flaw::DepthTruncated), &fast_options()).await;
        assert_eq!(outcome(&report, "scan_stream").outcome, CheckOutcome::Fail, "{report}");
        // The right reason, not just some failure: the length must be checked before sampling.
        assert!(outcome(&report, "scan_stream").detail.contains("its data has"), "{report}");
    }

    #[tokio::test]
    async fn timestamps_going_backwards_are_caught() {
        let report = run_device(&mut FlawedDevice::new(Flaw::TimestampsBackwards), &fast_options()).await;
        assert_eq!(outcome(&report, "scan_stream").outcome, CheckOutcome::Fail, "{report}");
        assert!(outcome(&report, "scan_stream").detail.contains("older than the previous"), "{report}");
    }

    #[tokio::test]
    async fn a_pause_that_keeps_sending_is_caught() {
        // The ignored pause sends its next frame within one render, so the quiet window returns
        // at once; it is long only so that a slow render on a loaded machine still lands in it.
        let mut options = fast_options();
        options.pause_quiet = Duration::from_secs(60);
        let report = run_device(&mut FlawedDevice::new(Flaw::PauseIgnored), &options).await;
        assert_eq!(outcome(&report, "pause_resume").outcome, CheckOutcome::Fail, "{report}");
        assert!(outcome(&report, "pause_resume").detail.contains("must stop sending"), "{report}");
    }

    #[tokio::test]
    async fn a_stop_that_leaves_the_stream_open_is_caught() {
        let report = run_device(&mut FlawedDevice::new(Flaw::StopIgnored), &fast_options()).await;
        assert_eq!(outcome(&report, "stop_during_start").outcome, CheckOutcome::Fail, "{report}");
        assert!(outcome(&report, "stop_during_start").detail.contains("kept sending frames"), "{report}");
    }

    #[tokio::test]
    async fn accepting_an_unsupported_parameter_is_caught() {
        let report = run_device(&mut FlawedDevice::new(Flaw::ParameterAlwaysOk), &fast_options()).await;
        assert_eq!(outcome(&report, "set_parameter_unsupported").outcome, CheckOutcome::Fail, "{report}");
    }

    #[tokio::test]
    async fn a_recording_that_writes_nothing_is_caught() {
        let mut options = fast_options();
        options.check_recording = true;
        let report = run_device(&mut FlawedDevice::new(Flaw::RecordingLost), &options).await;
        assert_eq!(outcome(&report, "recording").outcome, CheckOutcome::Fail, "{report}");
        assert!(outcome(&report, "recording").detail.contains("recording"), "{report}");
    }

    /// An opened recorder that never gets a record writes nothing: no bytes, and the check says so.
    #[tokio::test]
    async fn an_open_but_silent_recorder_is_caught() {
        let mut options = fast_options();
        options.check_recording = true;
        let report = run_device(&mut FlawedDevice::new(Flaw::RecordingSilent), &options).await;
        assert_eq!(outcome(&report, "recording").outcome, CheckOutcome::Fail, "{report}");
        assert!(outcome(&report, "recording").detail.contains("the recording is empty"), "{report}");
    }

    #[tokio::test]
    async fn a_disconnect_that_leaves_the_stream_open_is_caught() {
        let report = run_device(&mut FlawedDevice::new(Flaw::DisconnectIgnored), &fast_options()).await;
        assert_eq!(outcome(&report, "disconnect_after_errors").outcome, CheckOutcome::Fail, "{report}");
        assert!(outcome(&report, "disconnect_after_errors").detail.contains("after disconnect the stream"), "{report}");
    }

    /// The scan check must stop the stream it opened when it fails, not leave the scanner
    /// streaming. The probe is the simulator's own "a scan stream is open" flag.
    #[tokio::test]
    async fn a_failed_scan_check_stops_the_stream_it_opened() {
        let probe = Arc::new(AtomicBool::new(false));
        let inner = MockDevice::new(virtual_transport()).with_stream_probe(probe.clone());
        let mut device = FlawedDevice::with_inner(Flaw::DepthDoubleScale, inner);
        let step = check_scan(&mut device, &fast_options()).await;
        assert!(matches!(step, Step::Fail(_)), "the broken depth must fail the check");
        assert!(!probe.load(Ordering::SeqCst), "check_scan left the scanner streaming");
    }

    // ------------------------------------------------------------------ a device with one defect

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Flaw {
        EmptyModel,
        NoTransports,
        VirtualTransportName,
        ImuChannelWhileOff,
        AdvertiseVcsel,
        StatusWithoutSource,
        PreviewStopIgnored,
        DepthDoubleScale,
        DepthNoIntrinsics,
        DepthTruncated,
        TimestampsBackwards,
        PauseIgnored,
        StopIgnored,
        ParameterAlwaysOk,
        RecordingLost,
        /// Opens the recorder but never pushes a record.
        RecordingSilent,
        DisconnectIgnored,
    }

    /// The simulator with one promise broken. Each variant is the defect one check must catch.
    struct FlawedDevice {
        inner: MockDevice,
        flaw: Flaw,
        info: DeviceInfo,
        capabilities: ScannerCapabilities,
        /// The recorder `Flaw::RecordingSilent` opens and never feeds.
        silent: Option<crate::recording::RawRecorder>,
    }

    impl FlawedDevice {
        fn new(flaw: Flaw) -> Self {
            Self::with_inner(flaw, MockDevice::new(virtual_transport()))
        }

        fn with_inner(flaw: Flaw, inner: MockDevice) -> Self {
            let mut info = inner.info().clone();
            let mut capabilities = inner.capabilities().clone();
            match flaw {
                Flaw::EmptyModel => info.model.clear(),
                Flaw::NoTransports => capabilities.supported_transports.clear(),
                Flaw::VirtualTransportName => capabilities.supported_transports = vec!["Recording".to_string()],
                Flaw::ImuChannelWhileOff => capabilities.has_imu = false,
                Flaw::StatusWithoutSource => capabilities.modes.info.lights.push((
                    LightSource::FullFieldHd,
                    crate::mode_info::ModeText { use_for: "x".into(), status: "Works".into(), ..Default::default() },
                )),
                Flaw::AdvertiseVcsel => capabilities
                    .modes
                    .light_sources
                    .push((LightSource::VcselRapid, Availability::Available)),
                _ => {}
            }
            Self { inner, flaw, info, capabilities, silent: None }
        }
    }

    #[async_trait]
    impl ScannerDevice for FlawedDevice {
        fn info(&self) -> &DeviceInfo {
            &self.info
        }

        fn capabilities(&self) -> &ScannerCapabilities {
            &self.capabilities
        }

        async fn start_preview(&mut self) -> Result<mpsc::Receiver<PreviewFrame>, DriverError> {
            self.inner.start_preview().await
        }

        async fn stop_preview(&mut self) -> Result<(), DriverError> {
            if self.flaw == Flaw::PreviewStopIgnored {
                Ok(())
            } else {
                self.inner.stop_preview().await
            }
        }

        async fn start_scan(&mut self, config: &ScanConfig) -> Result<crate::ScanFrames, DriverError> {
            let receiver = self.inner.start_scan(config).await?;
            match self.flaw {
                Flaw::DepthDoubleScale | Flaw::DepthNoIntrinsics | Flaw::DepthTruncated | Flaw::TimestampsBackwards => {
                    let (sender, out) = mpsc::channel(8);
                    let flaw = self.flaw;
                    tokio::spawn(async move {
                        let mut receiver = receiver;
                        while let Some(mut frame) = receiver.recv().await {
                            match flaw {
                                Flaw::DepthDoubleScale => {
                                    if let Some(depth) = &mut frame.depth {
                                        depth.scale_mm *= 2.0;
                                    }
                                }
                                Flaw::DepthNoIntrinsics => {
                                    if let Some(depth) = &mut frame.depth {
                                        depth.intrinsics = None;
                                    }
                                }
                                Flaw::DepthTruncated => {
                                    if let Some(depth) = &mut frame.depth {
                                        depth.data.pop();
                                    }
                                }
                                Flaw::TimestampsBackwards => {
                                    if frame.frame_index % 2 == 0 {
                                        frame.timestamp_ms = 0;
                                    }
                                }
                                _ => {}
                            }
                            if sender.send(frame).await.is_err() {
                                break;
                            }
                        }
                    });
                    Ok(out.into())
                }
                _ => Ok(receiver),
            }
        }

        async fn pause_scan(&mut self) -> Result<(), DriverError> {
            if self.flaw == Flaw::PauseIgnored {
                Ok(())
            } else {
                self.inner.pause_scan().await
            }
        }

        async fn resume_scan(&mut self) -> Result<(), DriverError> {
            self.inner.resume_scan().await
        }

        async fn stop_scan(&mut self) -> Result<(), DriverError> {
            if self.flaw == Flaw::StopIgnored {
                Ok(())
            } else {
                self.inner.stop_scan().await
            }
        }

        fn imu_stream(&mut self) -> Option<broadcast::Receiver<ImuSample>> {
            self.inner.imu_stream()
        }

        async fn set_parameter(&mut self, param: DeviceParam) -> Result<(), DriverError> {
            if self.flaw == Flaw::ParameterAlwaysOk {
                Ok(())
            } else {
                self.inner.set_parameter(param).await
            }
        }

        async fn disconnect(&mut self) -> Result<(), DriverError> {
            if self.flaw == Flaw::DisconnectIgnored {
                Ok(())
            } else {
                self.inner.disconnect().await
            }
        }

        fn set_recording(&mut self, target: Option<RecordingTarget>) -> bool {
            if self.flaw == Flaw::RecordingLost {
                target.is_some()
            } else if self.flaw == Flaw::RecordingSilent {
                match target {
                    Some(t) => {
                        self.silent = crate::recording::RawRecorder::open(&t.main, t.append, t.main_stats.clone(), t.queue_bytes).ok();
                        self.silent.is_some()
                    }
                    None => {
                        self.silent = None;
                        true
                    }
                }
            } else {
                self.inner.set_recording(target)
            }
        }

        fn recording_info(&self, config: &ScanConfig) -> Option<RecordingInfo> {
            if self.flaw == Flaw::RecordingLost {
                None
            } else {
                self.inner.recording_info(config)
            }
        }
    }
}
