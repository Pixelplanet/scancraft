use crate::calibration::{DeviceCalibration, StereoCalibration};
use crate::control::Control;
use crate::imu::{parse_imu_packet, IMU_PACKET_SIZE};
use crate::media::DecodedFrame;
use crate::streams::{self, ModeStream};
use crate::transport::{latest_slot_counted, FrameSender, HttpMedia, MediaTransport};
use async_trait::async_trait;
use glam::{Mat3, Quat, Vec3};
use scancraft_core::{ImuSample, PinholeIntrinsics, PreviewFrame, SensorFrame};
use scancraft_driver::{
    Availability, DeviceInfo, DeviceParam, DeviceTransport, DriverError, LightSource, ObjectType, Progress, ProgressSink, ScanConfig,
    ScannerCapabilities, ScannerDevice, ScannerKey, StartStage, TrackingMode,
};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use tokio::io::AsyncReadExt;
use tokio::net::TcpStream;
use tokio::sync::{broadcast, mpsc};
use tokio::task::JoinHandle;
use tokio::time::Duration;

pub struct RevopointDevice {
    info: DeviceInfo,
    capabilities: ScannerCapabilities,
    ctl: Control,
    media: Arc<dyn MediaTransport>,
    calibration: Arc<DeviceCalibration>,
    imu_tx: broadcast::Sender<ImuSample>,
    imu_task: Option<JoinHandle<()>>,
    stream_task: Option<JoinHandle<()>>,
    /// RGB stream running next to the depth stream (colour scans, Color tracking).
    color_task: Option<JoinHandle<()>>,
    paused: Arc<AtomicBool>,
    /// Scan configuration of the last scan; preview reuses its object preset.
    last_config: ScanConfig,
    /// Held while streaming so no other process reconfigures the scanner under us.
    lock: Option<Arc<crate::scanner_lock::ScannerLock>>,
    /// The file of that lock; each test device has its own.
    lock_path: std::path::PathBuf,
    /// A stream was opened and the scanner has not confirmed its stop sequence yet: its light may
    /// be on. Only then does a stop, disconnect or restart send the sequence; without it, it would
    /// end the stream of another program. Shared with the watcher of [`Abandoned`] streams.
    stop_owed: Arc<AtomicBool>,
    /// The watcher that ends the open stream when nobody takes its frames any more.
    abandoned: Option<Abandoned>,
    /// How long such a stream is read on ([`ABANDONED_WAIT`]; shorter in tests).
    abandoned_wait: Duration,
    /// Set by the app when the start that runs (or the next one) is not wanted any more.
    start_cancel: Option<Arc<AtomicBool>>,
    /// The calibration files as downloaded (name in a pass's calibration folder, bytes).
    calibration_files: Vec<(String, Vec<u8>)>,
    /// Algorithm version from the scanner's announcement.
    algo_version: String,
    /// Where the next scan is recorded (`set_recording`), and what the running one records to.
    recording: Option<scancraft_driver::RecordingTarget>,
    recording_files: Vec<std::path::PathBuf>,
    /// The stream setup of the last scan (format, display type, ...) and the control queries
    /// sent to start it.
    last_stream: serde_json::Value,
    /// Exposure / gain set while a stream ran on a link that takes no control queries during a
    /// stream (USB): kept for the next scan start ([`HeldCamera::apply`]).
    held_camera: HeldCamera,
    /// Light source of the running (or last) stream: preview is Full-field HD.
    stream_light: LightSource,
    /// Tracking mode of the running (or last) scan stream; `None` for the preview (a plain
    /// Full-field stream). Full-field + Marker / Global Marker runs `MarkerStream`, whose setup
    /// lights the markers with the fill LED (`0xb07 34`, `0xb13 1`, `0xb01 1`).
    stream_tracking: Option<TrackingMode>,
    /// The laser exposure of the running laser-line stream (`None` for other streams): a
    /// `DeviceParam::LaserExposure` during a Wi-Fi stream goes to it and out as `0xb08`.
    laser_exposure: Option<streams::laser::LaserExposure>,
    /// A laser exposure set while no laser stream ran, or during a USB stream (not sent then):
    /// used by the next laser start that brings none of its own.
    held_laser_exposure: Option<u32>,
    /// Frames lost inside the driver before the app's scan worker (replaced in the decoder's or
    /// the scan worker's newest-frame slot), reset at each stream start and written to the
    /// capture record.
    frame_drops: Arc<scancraft_driver::FrameDropCounters>,
    /// Where the stages of connects, starts and stops go (`set_progress`); they are logged too.
    progress: Progress,
    /// Changes of the scanner's button field during a stream ([`crate::keys`]).
    key_tx: broadcast::Sender<ScannerKey>,
    /// Stream format (output format, display type, width, rows) this connection selected last;
    /// a start with another one makes the scanner reload its DSP (the long wait of a mode change).
    applied_format: Option<(u32, u32, u32, u32)>,
    /// Light source of the stream that is open now (`None` when none is), for the stop sequence.
    open_light: Option<LightSource>,
}

/// How long a stream nobody takes frames of any more is read on before the driver ends it itself.
/// The stop normally comes at once; a stream may not be cut meanwhile, that can hang the
/// scanner's media server.
const ABANDONED_WAIT: Duration = Duration::from_secs(30);

/// The task that waits for a stream to be abandoned, and ends it with its stop sequence when no
/// stop comes within [`ABANDONED_WAIT`].
struct Abandoned {
    task: JoinHandle<()>,
    /// Held while the task ends the stream: a stop that comes meanwhile waits for it.
    ending: Arc<tokio::sync::Mutex<()>>,
    /// The task has ended the stream and let the scanner go.
    ended: Arc<AtomicBool>,
    /// The stream tasks to end.
    streams: Arc<std::sync::Mutex<Vec<tokio::task::AbortHandle>>>,
}

/// The scanners (by serial number, which both links read from the scanner before the device is
/// built) whose last stop was not confirmed, for the next connection to them: a disconnect
/// forgets the device but the light may still be on. Keyed by serial, not by the control link's
/// address: the same scanner answers under another address or over USB ('usb' for every USB
/// scanner), and a reconnect under another name must still find its stop owed (warnings review,
/// scanner-4).
static UNCONFIRMED_STOPS: std::sync::Mutex<std::collections::BTreeSet<String>> = std::sync::Mutex::new(std::collections::BTreeSet::new());

/// A test scanner's serial number, derived from its address: the list above is shared by the
/// whole test process, and tests run in parallel, so every fake scanner needs its own serial or
/// one test's owed stop would be sent into another test's scanner. Sanitised like
/// [`crate::scanner_lock::test_lock_path`] names its files, so both name the same test lock.
#[cfg(test)]
pub(crate) fn test_serial(addr: &str) -> String {
    addr.chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '-' }).collect()
}

/// Test switch `SCANCRAFT_LASER_RESTORE_RATE=1` (session plan 2026-12-11, P5): the stop sequence of a
/// laser stream sends `0x910` with the link's default laser frame time (USB 33000 µs) after the
/// trigger stop and before `close_stream_all`, so a fast rate set with `SCANCRAFT_LASER_FRAME_US`
/// does not stay on the device into the next start. Off by default.
fn laser_restore_rate() -> bool {
    env_flag(std::env::var("SCANCRAFT_LASER_RESTORE_RATE").ok().as_deref())
}

/// `1` / `true` / `yes` / `on` (any case, spaces ignored) switch a test flag on; anything else,
/// including no value, leaves it off.
fn env_flag(value: Option<&str>) -> bool {
    value.is_some_and(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "1" | "true" | "yes" | "on"))
}

use crate::usb::first_frame_timeout;

/// Exposure / gain the user set during a USB stream, not sent then (a control query during a USB
/// stream can wedge the scanner, `docs/protocol/captures/2026-12-04-usb-modes.md` §6) and applied
/// when the next scan starts.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct HeldCamera {
    exposure_us: Option<u32>,
    gain: Option<u8>,
}

impl HeldCamera {
    fn is_empty(&self) -> bool {
        self.exposure_us.is_none() && self.gain.is_none()
    }

    /// `config` with the held values in it. A start that brings its own values
    /// (`camera_override`) keeps them: they are the caller's newest choice (the app sets them with
    /// every slider move). Only Full-field HD starts with the user's exposure / gain; the other
    /// modes keep their preset and the held values are dropped.
    fn apply(self, config: &ScanConfig) -> ScanConfig {
        let mut config = config.clone();
        if self.is_empty() || config.camera_override {
            return config;
        }
        let Some(preset) = crate::modes::full_field_preset(config.object).filter(|_| config.light == LightSource::FullFieldHd) else {
            log::info!("{}: exposure / gain set during the last stream are not used (this mode keeps its preset over USB)", config.light.label());
            return config;
        };
        config.depth_exposure_us = self.exposure_us.unwrap_or(preset.exposure_us);
        config.depth_gain = self.gain.unwrap_or(preset.gain);
        config.camera_override = true;
        config
    }
}

/// How exposure / gain changes reach the images on a link (`ScannerCapabilities::camera_control`):
/// live on Wi-Fi for the structured-light modes; over USB nothing is sent during a stream,
/// Full-field HD takes the values at the next start ([`crate::streams::for_config`]'s
/// `camera_override`), and the other modes keep their preset (the laser exposure as well: its
/// auto-exposure is off over USB).
///
/// The laser-line modes never use these values: their exposure is `0xb08`, which the laser setup
/// sets from the preset and the laser auto-exposure moves during a Wi-Fi stream
/// (`streams/laser.rs`); `0x911` there is the preset's return-scan exposure with `0x488 0`. Sending
/// the Exposure slider's `0x488 1` / `0x911` into a laser stream would only switch the scanner to
/// manual return-scan control (review of 2026-12-11), so they count as preset on Wi-Fi too.
#[cfg(test)]
fn camera_control(control_safe_during_stream: bool) -> Vec<(LightSource, scancraft_driver::CameraControl)> {
    camera_control_for(control_safe_during_stream, control_safe_during_stream)
}

/// [`camera_control`] with `full_field_live`: over USB with `SCANCRAFT_USB_LIVE_EXPOSURE` and the
/// HID route, Full-field HD takes the exposure during the stream as Revo does
/// ([`Control::full_field_camera_live`]); every other mode stays as on a plain USB link. Known
/// gap: the capability is per light source, so it also says `Live` for the gain and for
/// Full-field + Marker / Global Marker, where `set_parameter` keeps the value for the next start
/// instead (no `0x903` in Revo's USB log; Revo's `0xb07 0` would turn off the marker light).
fn camera_control_for(control_safe_during_stream: bool, full_field_live: bool) -> Vec<(LightSource, scancraft_driver::CameraControl)> {
    use scancraft_driver::CameraControl;
    let preset = |why: &str| CameraControl::Preset { why: why.to_string() };
    let laser = "In the laser modes the laser exposure counts; the camera's exposure and gain stay at the preset.";
    if control_safe_during_stream {
        return vec![(LightSource::CrossLines, preset(laser)), (LightSource::SingleLine, preset(laser))];
    }
    vec![
        (LightSource::FullFieldHd, if full_field_live { CameraControl::Live } else { CameraControl::NextStart }),
        (LightSource::HybridHd, preset("Over USB, Hybrid HD keeps its preset exposure and gain.")),
        (LightSource::VcselRapid, preset("Over USB, VCSEL keeps its preset exposure and gain.")),
        (LightSource::CrossLines, preset(laser)),
        (LightSource::SingleLine, preset(laser)),
    ]
}

/// The laser settings of the laser-line modes (`ScannerCapabilities::laser_settings`): the laser
/// exposure `0xb08` only. Wi-Fi takes it during the plain laser stream (Cross Lines / Single Line
/// with Feature or Marker tracking: Revo's laser auto-exposure and ours send it there, laser.md
/// §3 [C]). The lines + dots stream of Cross Lines + Color sends it once at its setup; a `0xb08`
/// into that running stream was never seen from Revo [I], so there it applies at the next start
/// on every link (the Wi-Fi media server has wedged on unusual traffic mid-stream before). Over
/// USB nothing goes out during a stream (a runtime `0xb08` stopped the stream on 2026-12-04), so
/// it applies at the next start, whose setup sends it anyway. Not offered: a laser power. `0x48d`
/// (laser luminance, [I] by value match only) is at its highest (255) in Cross Lines already and
/// its effect on the lines was never measured; the IR fill LED `0xb07` lights the markers, not
/// the lines.
fn laser_settings(control_safe_during_stream: bool) -> Vec<(LightSource, TrackingMode, scancraft_driver::LaserSetting, scancraft_driver::CameraControl)> {
    use scancraft_driver::{CameraControl, LaserSetting};
    let (min_us, max_us) = streams::laser::LASER_EXPOSURE_RANGE_US;
    let mut out = Vec::new();
    for light in [LightSource::CrossLines, LightSource::SingleLine] {
        for tracking in TrackingMode::ALL {
            let when = if control_safe_during_stream && !lines_with_dots(light, tracking) { CameraControl::Live } else { CameraControl::NextStart };
            out.push((light, tracking, LaserSetting::Exposure { min_us, max_us }, when));
        }
    }
    out
}

/// The laser modes whose stream moves the laser exposure itself until the user sets one
/// (`ScannerCapabilities::laser_exposure_auto`): the plain laser stream's auto-exposure, which
/// runs only where control queries are safe during a stream (Wi-Fi) and not with the test switch
/// `SCANCRAFT_LASER_AUTO_EXPOSURE=0` (the probe switch turns it on over USB too). The lines + dots
/// stream has none.
fn laser_exposure_auto(control_safe_during_stream: bool) -> Vec<(LightSource, TrackingMode)> {
    if !streams::laser::auto_exposure_runs(control_safe_during_stream) {
        return Vec::new();
    }
    [LightSource::CrossLines, LightSource::SingleLine]
        .into_iter()
        .flat_map(|light| TrackingMode::ALL.map(|tracking| (light, tracking)))
        .filter(|(light, tracking)| !lines_with_dots(*light, *tracking))
        .collect()
}

/// Cross Lines + Color / Feature: the lines + dots stream (`streams::kind`), not the plain
/// laser stream. Both run the same stream, so both get its rules (the laser exposure at the
/// next start, no auto-exposure).
fn lines_with_dots(light: LightSource, tracking: TrackingMode) -> bool {
    light == LightSource::CrossLines && matches!(tracking, TrackingMode::Color | TrackingMode::Feature)
}

/// Whether `light` is one of the laser-line modes.
fn is_laser(light: LightSource) -> bool {
    matches!(light, LightSource::CrossLines | LightSource::SingleLine)
}

/// The scanner lock for a USB connect, or the holder's name as the error.
fn connect_lock() -> Result<crate::scanner_lock::ScannerLock, DriverError> {
    crate::scanner_lock::ScannerLock::try_acquire("ScanCraft connecting a POP 4 over USB")
        .map_err(|holder| DriverError::ConnectionFailed(format!("not connecting over USB: {holder}")))
}

impl RevopointDevice {
    /// Builds the Wi-Fi link (HTTP control + HTTP media) and the device on top of it.
    pub async fn new_wifi(ip: &str, sn: String) -> Result<Self, DriverError> {
        Self::new_wifi_with(ip, sn, None).await
    }

    /// [`Self::new_wifi`] that reports its stages to `progress` (kept for the device's starts).
    pub async fn new_wifi_with(ip: &str, sn: String, progress: Option<ProgressSink>) -> Result<Self, DriverError> {
        let progress = Progress::new(progress);
        progress.report(StartStage::Connecting { link: "Wi-Fi".into() });
        let ctl = Control::new(ip)?;
        let media: Arc<dyn MediaTransport> = Arc::new(HttpMedia::new(ip));

        // Firmware and algorithm versions from the scanner's announcement (best effort).
        let announcement = match ip.parse::<std::net::Ipv4Addr>() {
            Ok(addr) => crate::discovery::query(addr, Duration::from_millis(1200)).await,
            Err(_) => None,
        };
        let (firmware, algo_version) = announcement.map(|a| (a.firmware, a.algo)).unwrap_or_default();
        if firmware.is_empty() {
            log::warn!("POP 4: the scanner did not say its firmware version");
        } else {
            log::info!("POP 4 firmware {firmware}, algorithm {algo_version}");
        }
        let transport = DeviceTransport::WiFi { ip: ip.to_string(), control_port: 80, data_port: 8871, imu_port: 9999 };
        let (imu_tx, _) = broadcast::channel(256);
        // The IMU listener is started only after the calibration has been downloaded and parsed:
        // if `new` fails, a listener spawned beforehand would be detached (not aborted) and would
        // keep its TCP connection to the scanner's IMU port open.
        let mut device = Self::new(ctl, media, sn, transport, firmware, algo_version, imu_tx, None, progress).await?;
        device.imu_task = Some(tokio::spawn(imu_listener(ip.to_string(), device.imu_tx.clone())));
        device.progress.report(StartStage::Connected);
        Ok(device)
    }

    /// Uses `path` as the scanner lock instead of this PC's: tests with a fake scanner of their own.
    #[doc(hidden)]
    pub fn set_lock_path(&mut self, path: std::path::PathBuf) {
        self.lock_path = path;
    }

    /// Builds the USB link (control through the scanner's CGI over the extension unit's shell,
    /// depth through Media Foundation) for the scanner with `serial` (the first one on USB when
    /// `None`), and the device on top of it. Windows only.
    #[cfg(windows)]
    pub async fn new_usb(serial: Option<String>) -> Result<Self, DriverError> {
        Self::new_usb_with(serial, None).await
    }

    /// [`Self::new_usb`] that reports its stages to `progress` (kept for the device's starts).
    #[cfg(windows)]
    pub async fn new_usb_with(serial: Option<String>, progress: Option<ProgressSink>) -> Result<Self, DriverError> {
        use crate::usb::windows as usbwin;
        // Connecting runs shell commands over the extension unit (serial number, calibration
        // downloads, IMU status). During another program's USB stream that is control traffic
        // outside the USB rule (HANDOFF §3), so the connect holds the scanner lock and refuses with
        // the holder's name. The lock is let go once the device is built; a stream takes it again.
        let _connect_lock = connect_lock()?;
        let progress = Progress::new(progress);
        progress.report(StartStage::Connecting { link: "USB".into() });
        let wanted = serial.clone();
        let link = tokio::task::spawn_blocking(move || usbwin::open(wanted.as_deref()))
            .await
            .map_err(|e| DriverError::Other(format!("USB open worker: {e}")))?
            .map_err(|e| DriverError::ConnectionFailed(e.to_string()))?;
        let has_rgb = link.has_rgb();
        let media: Arc<dyn MediaTransport> = Arc::new(link.media());
        // Revo's Full-field exposure writes into a running stream over HID: test switch until a
        // live check (`usb::live_exposure_switch`); without HID they never go.
        let live_camera = link.commands_on_hid() && crate::usb::live_exposure_switch();
        if live_camera {
            log::info!("SCANCRAFT_USB_LIVE_EXPOSURE: Full-field exposure / gain go into the running stream over HID");
        }
        let ctl = Control::with_transport(crate::usb::UsbControl::new(link.shell()).with_live_camera(live_camera), "usb");
        let sn = ctl.cgi("get_sn").await.map_err(|e| DriverError::ConnectionFailed(format!("serial number over USB: {e}")))?.trim().to_string();
        // Selector 6 says "<firmware>|<algorithm>", the two versions the Wi-Fi announcement carries.
        let (firmware, algo_version) = match link.firmware.split_once('|') {
            Some((f, a)) => (f.trim().to_string(), a.trim().to_string()),
            None => (link.firmware.clone(), String::new()),
        };
        log::info!("POP 4 on USB: firmware {firmware}, algorithm {algo_version}");
        let transport = DeviceTransport::Usb { vid: usbwin::VID, pid: usbwin::PID, serial: Some(sn.clone()), control_interface: 0, stream_endpoint: 0 };
        // No IMU over USB (it is off on firmware v5.3.99 anyway; Wi-Fi reads it from TCP 9999).
        let (imu_tx, _) = broadcast::channel(256);
        let mut device = Self::new(ctl, media, sn, transport, firmware, algo_version, imu_tx, None, progress).await?;
        // The colour camera streams over USB while a depth stream runs (the driver always opens it
        // second; opened alone it sent nothing, 2026-12-01). Without it, or with
        // `SCANCRAFT_USB_NO_COLOR` set, the link reports no RGB camera.
        let use_color = has_rgb && std::env::var_os("SCANCRAFT_USB_NO_COLOR").is_none();
        if !use_color {
            device.capabilities.has_rgb_camera = false;
            device.info.rgb_resolution = None;
        }
        // The laser modes are offered only with shell commands on HID (`pop4_modes_usb_for`); the
        // reason reaches the user through the mode list and the connect message.
        let commands_on_hid = link.commands_on_hid();
        if !commands_on_hid {
            log::warn!("POP 4 on USB: HID command interface not in use; Cross Lines and Single Line are not offered");
        }
        device.capabilities.modes = crate::modes::pop4_modes_usb_for(commands_on_hid);
        device.progress.report(StartStage::Connected);
        Ok(device)
    }

    /// Shared setup on any link: downloads and parses the calibration through `ctl`, reads the
    /// IMU status and reports the capabilities, around the injected control and media transports.
    /// `transport`, `firmware`, `algo_version`, `imu_tx` and `imu_task` are link-specific (Wi-Fi
    /// discovers the firmware over UDP and runs an IMU listener; USB reads the firmware from the
    /// device and has no IMU).
    #[allow(clippy::too_many_arguments)]
    async fn new(
        ctl: Control,
        media: Arc<dyn MediaTransport>,
        sn: String,
        transport: DeviceTransport,
        firmware: String,
        algo_version: String,
        imu_tx: broadcast::Sender<ImuSample>,
        imu_task: Option<JoinHandle<()>>,
        progress: Progress,
    ) -> Result<Self, DriverError> {
        progress.report(StartStage::ReadingCalibration);
        // Without the device's own calibration every point would be in the wrong place,
        // so a failed download is a connection failure rather than a silent fallback.
        let yaml = ctl
            .cgi("download=/data/camparam/camparam.yaml")
            .await
            .map_err(|e| DriverError::ConnectionFailed(format!("calibration download: {e}")))?;
        let red = StereoCalibration::parse(&yaml).ok_or_else(|| DriverError::Protocol("camparam.yaml is missing pL/pR".into()))?;
        let mut calibration = DeviceCalibration::new(red);
        // The files are kept as received: a recorded scan is decoded offline with them.
        let mut calibration_files = vec![("camparam.yaml".to_string(), yaml.clone().into_bytes())];
        match crate::color_stream::download_calibration_files(&ctl).await {
            Ok((color, files)) => {
                calibration = calibration.with_color(color);
                calibration_files.extend(files);
            }
            Err(e) => log::warn!("POP 4 {sn}: no RGB calibration ({e}); colour scanning disabled"),
        }
        match crate::calibration::download_blue_files(&ctl).await {
            Ok((blue, files)) => {
                calibration = calibration.with_blue(blue);
                calibration_files.extend(files);
            }
            Err(e) => log::warn!("POP 4 {sn}: blue (laser) calibration unavailable, laser modes disabled: {e}"),
        }
        // The copies kept for capture records must not carry the serial number (projects are
        // shared as test data): `camparam.yaml` names it as `deviceID`, `metroExtra.bin` in its
        // header.
        let calibration_files = calibration_files.into_iter().map(|(name, bytes)| (name, crate::calibration::redact_serial(&bytes, &sn))).collect();
        let has_rgb = calibration.color.is_some();
        let calibration = Arc::new(calibration);
        let rig = calibration.red_rig(streams::full_field::WIDTH, streams::full_field::HEIGHT);
        log::info!("POP 4 {sn}: rectified intrinsics {:?}, baseline {:.1} mm", rig.intrinsics, rig.baseline_mm);

        let transport_label = match &transport {
            DeviceTransport::WiFi { .. } => "WiFi",
            DeviceTransport::Usb { .. } => "USB",
            DeviceTransport::Virtual { .. } => "Virtual",
        };
        let info = DeviceInfo {
            vendor: "Revopoint".to_string(),
            model: "POP 4".to_string(),
            serial_number: sn,
            firmware_version: if firmware.is_empty() { "—".to_string() } else { firmware },
            active_transport: transport,
            depth_resolution: (rig.width, rig.height),
            rgb_resolution: has_rgb.then_some((crate::color_stream::WIDTH, crate::color_stream::HEIGHT)),
            recommended_distance_range_mm: (150.0, 400.0),
            // IMU x, y, z -> scanner +X, +Z, -Y: found by matching the accelerometer's "up" to
            // the table normal over a handheld recording (`examples/imu_extrinsic_search.rs`).
            imu_to_sensor: Some(Quat::from_mat3(&Mat3::from_cols(Vec3::X, Vec3::Z, -Vec3::Y)).to_array()),
        };

        // Firmware v5.3.99 reports IMU status 0 (Revo Scan gets the same), sends no IMU data in
        // the frame header and does not listen on the IMU port; v5.3.94 reported 1 and did both.
        // Over USB this query has taken the shell's full 10 s timeout at some connects (4 of 20,
        // session plan 2026-12-11): its time and any error are logged.
        progress.report(StartStage::CheckingImu);
        let imu_started = std::time::Instant::now();
        let imu_reply = ctl.cgi_once("cam_type=imu&get_IMUStatus").await;
        let imu_ms = imu_started.elapsed().as_millis();
        match &imu_reply {
            Ok(Some(r)) => log::info!("get_IMUStatus: {} ms, reply {}", imu_ms, r.trim()),
            Ok(None) => log::warn!("get_IMUStatus: {imu_ms} ms, the scanner said it is busy"),
            Err(e) => log::warn!("get_IMUStatus: {imu_ms} ms, failed: {e}"),
        }
        let has_imu = imu_reply.ok().flatten().is_some_and(|r| r.replace(' ', "").contains("\"result\":1"));
        if !has_imu {
            log::warn!("POP 4 reports its IMU as off (get_IMUStatus); tracking runs without the motion prior");
        }
        let capabilities = ScannerCapabilities {
            has_rgb_camera: has_rgb,
            has_imu,
            has_hardware_turntable_control: false,
            supported_laser_modes: vec![LightSource::FullFieldHd.label().to_string()],
            supports_single_shot: true,
            supports_continuous_scan: true,
            supports_marker_tracking: true,
            supports_feature_tracking: true,
            supported_transports: vec![transport_label.to_string()],
            modes: crate::modes::pop4_modes(),
            // Measured 2026-11-10 (firmware v5.3.99, Full-field HD, static scene): IR mean 27 at
            // 0.7 ms, 100 at 6 ms, 162 at 6 ms with gain 5; depth coverage 25 % / 34 % / 14 %.
            // (The 2026-11-01 "no effect" result predates the fix of the register writes.)
            manual_exposure: true,
            camera_control: camera_control_for(ctl.safe_during_stream(), ctl.full_field_camera_live()),
            color_off: color_off(ctl.safe_during_stream()),
            laser_settings: laser_settings(ctl.safe_during_stream()),
            laser_exposure_auto: laser_exposure_auto(ctl.safe_during_stream()),
        };

        // The last connection to this scanner ended without a confirmed stop: its light may still
        // be on, so the stop is made up for now that the scanner answers again.
        let owed = UNCONFIRMED_STOPS.lock().unwrap().contains(&info.serial_number);
        let usb = matches!(info.active_transport, DeviceTransport::Usb { .. });
        // (A test's made-up stop leaves this PC's own lock to the tests that check it.)
        #[cfg(test)]
        let lock_path = if owed { crate::scanner_lock::test_lock_path(&info.serial_number) } else { crate::scanner_lock::lock_path() };
        #[cfg(not(test))]
        let lock_path = crate::scanner_lock::lock_path();
        let mut device = Self {
            info,
            capabilities,
            ctl,
            media,
            calibration,
            imu_tx,
            imu_task,
            stream_task: None,
            color_task: None,
            paused: Arc::new(AtomicBool::new(false)),
            last_config: ScanConfig::default(),
            lock: None,
            calibration_files,
            algo_version,
            recording: None,
            recording_files: Vec::new(),
            last_stream: serde_json::Value::Null,
            held_camera: HeldCamera::default(),
            stream_light: LightSource::FullFieldHd,
            stream_tracking: None,
            laser_exposure: None,
            held_laser_exposure: None,
            frame_drops: Arc::new(scancraft_driver::FrameDropCounters::default()),
            progress,
            key_tx: broadcast::channel(16).0,
            applied_format: None,
            open_light: None,
            lock_path,
            stop_owed: Arc::new(AtomicBool::new(owed)),
            abandoned: None,
            abandoned_wait: ABANDONED_WAIT,
            start_cancel: None,
        };
        if owed {
            log::info!("the last stop of this scanner was not confirmed; sending it again");
            // A USB connect holds the scanner lock already.
            let sent = if usb { device.stop_sequence().await.light_off() } else { device.shut_down_stream().await };
            if let Err(e) = sent {
                log::warn!("{e}");
            }
        }
        Ok(device)
    }

    /// Rectified depth intrinsics of the Full-field HD stream.
    pub fn depth_intrinsics(&self) -> PinholeIntrinsics {
        self.calibration.red_rig(streams::full_field::WIDTH, streams::full_field::HEIGHT).intrinsics
    }

    pub fn calibration(&self) -> &Arc<DeviceCalibration> {
        &self.calibration
    }

    /// Sets the device up for `mode`, then streams it. `on_frame` runs on a dedicated decode
    /// thread and returns `false` to stop. With a `recorder` every received packet is also
    /// recorded in the media wire framing through its writer thread, so a session can be replayed
    /// offline (`offline.rs`, `examples/replay_track.rs`).
    async fn start_stream<F>(&mut self, mode: Box<dyn ModeStream>, light: LightSource, illuminate_rgb: bool, recorder: Option<scancraft_driver::RawRecorder>, mut on_frame: F) -> Result<(), DriverError>
    where
        F: FnMut(SensorFrame) -> bool + Send + 'static,
    {
        // A start takes the cancel flag ([`ScannerDevice::set_start_cancel`]): an early refusal must
        // not leave it set, or the next start would be called off at once.
        let cancel = self.start_cancel.take();
        // A start while a stream runs ends that stream the safe way first: emitters off and
        // `close_stream_all` while the media stream is still held, then the connections
        // (dropping a live stream first is what hangs the media server). The lock stays held.
        self.settle_abandoned().await;
        if !self.stream_open() && !self.stop_owed.load(Ordering::SeqCst) {
            // Stop pressed before the start got here and nothing is open: nothing is sent.
            if cancel.as_ref().is_some_and(|c| c.load(Ordering::SeqCst)) {
                return Err(start_cancelled());
            }
            self.stop_stream().await;
        } else {
            if self.lock.is_none() {
                self.lock = Some(self.take_lock()?);
            }
            self.progress.report(StartStage::StoppingPreviousStream);
            let stopped = self.stop_sequence().await.light_off();
            self.stop_stream().await;
            if let Err(e) = stopped {
                self.let_go();
                return Err(e);
            }
            // Called off at the very beginning: the open stream is ended above, so the light is
            // off as `set_start_cancel` promises; nothing of this start was sent.
            if cancel.as_ref().is_some_and(|c| c.load(Ordering::SeqCst)) {
                self.let_go();
                return Err(start_cancelled());
            }
        }
        let cancelled = || cancel.as_ref().is_some_and(|c| c.load(Ordering::SeqCst));
        if let Err(why) = self.media.supports(&mode.spec()) {
            self.let_go();
            return Err(DriverError::InvalidParameter(why));
        }
        if self.lock.is_none() {
            self.lock = Some(self.take_lock()?);
        }
        // Revo's SDK order, the only one that works for every mode (docs/protocol/session.md):
        // close streams, display geometry, output format (the DSP powers off and reloads here,
        // forgetting every register), open the media stream, trigger mode, wait for the first
        // frame, and only then the mode's register setup.
        // Everything sent from here until the mode is configured goes into the capture record.
        self.ctl.start_transcript();
        let spec = mode.spec();
        let format = (spec.output_fmt, spec.display_type, spec.width, spec.layout.display_rows(spec.height));
        self.progress.report(StartStage::SwitchingMode { mode: light.label().to_string(), reload: self.applied_format != Some(format) });
        // Unknown until the switch has worked (a failed one may have left any format).
        self.applied_format = None;
        let ctl = &self.ctl;
        let setup = async {
            ctl.cgi("close_stream_all").await?;
            ctl.set_stream_format(spec.output_fmt, spec.display_type, spec.width, spec.layout.display_rows(spec.height)).await
        };
        if let Err(e) = setup.await {
            // Nothing streams yet: the scanner is let go for other clients.
            self.let_go();
            return Err(e);
        }
        self.applied_format = Some(format);
        if cancelled() {
            self.let_go();
            return Err(start_cancelled());
        }
        // Verify the switch took effect (another client reconfiguring the device shows up here).
        let fmt = self.ctl.cgi_once("cam_type=mipi&get_depth_output_fmt").await.ok().flatten().unwrap_or_default();
        let reso = self.ctl.cgi_once("cam_type=mipi&get_display_reso").await.ok().flatten().unwrap_or_default();
        log::info!(
            "POP 4 stream setup: want fmt {} type {} {}x{}; device reports fmt {} reso {}",
            spec.output_fmt,
            spec.display_type,
            spec.width,
            spec.height,
            fmt.trim(),
            reso.trim()
        );
        if cancelled() {
            self.let_go();
            return Err(start_cancelled());
        }

        // The decode thread and the configuration after the first frame share the mode.
        let mode = Arc::new(tokio::sync::Mutex::new(mode));
        let decode_mode = mode.clone();
        let stream_name = format!("fmt {}/type {} {:?} {}x{}", spec.output_fmt, spec.display_type, spec.layout, spec.width, spec.height);
        // The transport reads the button field of every frame as it arrives (before any
        // newest-frame hand-off and while paused: a short press lasts only a few frames).
        let keys = Arc::new(crate::keys::KeyTap::new(stream_name, self.key_tx.clone()));
        // Signalled when the first frame arrives (Revo's SDK configures only after that).
        let first_packet = Arc::new(tokio::sync::Notify::new());
        self.paused.store(false, Ordering::SeqCst);

        // The media transport reads and decodes frames on its own (the Wi-Fi link parses packets
        // and decompresses them off the runtime); this thread turns whole decoded frames into
        // sensor frames. The hand-off holds one frame and a newer one replaces it, so a slow
        // consumer always gets the latest frame (an older one would also have lost its colour
        // partner by then).
        self.frame_drops.reset();
        let (frame_slot, frame_rx) = latest_slot_counted::<DecodedFrame>(Some(Arc::clone(&self.frame_drops)));
        let nobody_takes_frames = Arc::new(tokio::sync::Notify::new());
        let frame_tx = FrameSender::new(frame_slot, Some(keys), Some(Arc::clone(&self.frame_drops))).with_abandoned(nobody_takes_frames.clone());
        let signal = Arc::clone(&self.frame_drops);
        std::thread::spawn(move || {
            let mut index = 0u64;
            while let Some(decoded) = frame_rx.take() {
                // For complete Hybrid packets the only veto is fringe modulation.
                let stripes = light == LightSource::HybridHd && decoded.extra_planes.len() == 8;
                let frame = decode_mode.blocking_lock().to_sensor_frame(decoded, index + 1);
                if stripes {
                    signal.observe_signal(frame.is_some());
                }
                let Some(frame) = frame else { continue };
                index += 1;
                if !on_frame(frame) {
                    break;
                }
            }
        });

        self.progress.report(StartStage::OpeningStream);
        self.media.set_progress(self.progress.clone());
        self.stop_owed.store(true, Ordering::SeqCst);
        self.open_light = Some(light);
        self.stream_task = Some(self.media.open_depth(spec.clone(), self.paused.clone(), first_packet.clone(), recorder, frame_tx));
        self.watch_for_abandoned(nobody_takes_frames);
        // Give the stream request time to reach the device first (Revo: ~0.6 s).
        tokio::time::sleep(Duration::from_millis(600)).await;
        // From here on every failure ends the stream cleanly (emitters off, streams closed, lock
        // released): a stream task left running would go on recording into a pass that does not
        // exist, with nobody watching the disk.
        // The stream task signals every packet and a signal nobody waits for is kept, so a packet
        // that came before the trigger mode would make the wait below return at once: look first,
        // so the log line says when the first frame really came (P2 of the 2026-12-11 plan).
        let before_trigger = tokio::time::timeout(Duration::ZERO, first_packet.notified()).await.is_ok();
        let trigger_at = std::time::Instant::now();
        if let Err(e) = self.ctl.cgi_ok("cam_type=mipi&set_trigger_mode=0").await {
            return Err(self.give_up_start(e).await);
        }
        let trigger_took = trigger_at.elapsed();
        let during_trigger = !before_trigger && tokio::time::timeout(Duration::ZERO, first_packet.notified()).await.is_ok();
        // Revo's SDK waits up to 20 s for the first frame (the stream task reconnects meanwhile:
        // the first stream after a boot often delivers nothing).
        self.progress.report(StartStage::WaitingForFirstFrame);
        let usb_first_wait = matches!(self.info.active_transport, DeviceTransport::Usb { .. }).then(crate::usb::first_frame_wait).flatten();
        let wait = first_frame_timeout(usb_first_wait);
        let waiting = std::time::Instant::now();
        let early = before_trigger || during_trigger;
        if !early && tokio::time::timeout(wait, first_packet.notified()).await.is_err() {
            let hint = self.media.no_frame_hint();
            let s = wait.as_secs();
            let e = DriverError::Protocol(match hint {
                Some(why) => format!("the scanner delivered no frame within {s} s: {why}"),
                None => format!("the scanner delivered no frame within {s} s; if this repeats, restart the scanner (its media server hangs after a failed stream)"),
            });
            return Err(self.give_up_start(e).await);
        }
        if before_trigger {
            log::info!("first frame before the trigger mode was sent (within the 600 ms after the stream request); the trigger mode took {} ms", trigger_took.as_millis());
        } else if during_trigger {
            log::info!("first frame while the trigger mode was being set (the call took {} ms)", trigger_took.as_millis());
        } else {
            log::info!("first frame {} ms after the trigger mode was set (the call took {} ms)", waiting.elapsed().as_millis(), trigger_took.as_millis());
        }
        // Stop pressed meanwhile: ended here, where a stop sequence is known to be safe (the
        // DSP takes messages only once frames flow), instead of lighting the scanner up first.
        if cancelled() {
            return Err(self.give_up_start(start_cancelled()).await);
        }
        let what = mode.lock().await.setup_label();
        self.progress.report(StartStage::SettingUp { what: what.to_string() });
        // A Stop during the setup ends it before the next message, not after the last one.
        self.ctl.stop_messages_when(cancel.clone());
        let configured = async {
            mode.lock().await.configure(&self.ctl).await?;
            if illuminate_rgb {
                crate::color_stream::illuminate(&self.ctl).await?;
            }
            Ok(())
        }.await;
        self.ctl.stop_messages_when(None);
        let commands = self.ctl.take_transcript();
        self.last_stream = serde_json::json!({
            "output_fmt": spec.output_fmt,
            "display_type": spec.display_type,
            "width": spec.width,
            "height": spec.height,
            "layout": format!("{:?}", spec.layout),
            "media_query": spec.media_query,
            "commands": commands,
        });
        if let Err(e) = configured {
            return Err(self.give_up_start(e).await);
        }
        if cancelled() {
            return Err(self.give_up_start(start_cancelled()).await);
        }
        Ok(())
    }

    /// Ends the stream of a start that failed or is not wanted any more. The error says so too
    /// when the scanner did not confirm the stop.
    async fn give_up_start(&mut self, e: DriverError) -> DriverError {
        match self.shut_down_stream().await {
            Ok(()) => e,
            Err(stop) => DriverError::Other(format!("{e}; {stop}")),
        }
    }

    fn stream_open(&self) -> bool {
        self.stream_task.is_some() || self.color_task.is_some()
    }

    fn take_lock(&self) -> Result<Arc<crate::scanner_lock::ScannerLock>, DriverError> {
        let owner = format!("ScanCraft streaming {} {}", self.info.model, self.info.serial_number);
        crate::scanner_lock::ScannerLock::try_acquire_at(&self.lock_path, &owner).map(Arc::new).map_err(DriverError::Other)
    }

    /// Lets go of the scanner lock now, whoever else still has a handle on it.
    fn let_go(&mut self) {
        if let Some(lock) = self.lock.take() {
            lock.release();
        }
    }

    /// Watches the stream just opened: when `nobody_takes_frames` comes and no stop follows within
    /// `abandoned_wait`, the stream is ended with its stop sequence and the scanner let go.
    fn watch_for_abandoned(&mut self, nobody_takes_frames: Arc<tokio::sync::Notify>) {
        let (ending, ended) = (Arc::new(tokio::sync::Mutex::new(())), Arc::new(AtomicBool::new(false)));
        let streams: Arc<std::sync::Mutex<Vec<_>>> = Arc::new(std::sync::Mutex::new(self.stream_task.iter().map(|t| t.abort_handle()).collect()));
        let wait = self.abandoned_wait;
        let (ctl, media, owed, lock) = (self.ctl.clone(), self.media.clone(), self.stop_owed.clone(), self.lock.clone());
        let serial = self.info.serial_number.clone();
        let extras = self.stop_extras_now();
        let (gate, done, tasks) = (ending.clone(), ended.clone(), streams.clone());
        let task = tokio::spawn(async move {
            nobody_takes_frames.notified().await;
            log::warn!("nobody takes the frames of the stream any more; reading on for up to {} s until the stop", wait.as_secs());
            tokio::time::sleep(wait).await;
            let _ending = gate.lock().await;
            log::warn!("no stop came: ending the stream");
            confirm_stop(&serial, &owed, &ctl.turn_off_emitters_and(&extras).await);
            let tasks = std::mem::take(&mut *tasks.lock().unwrap());
            tasks.iter().for_each(|t| t.abort());
            while !tasks.iter().all(|t| t.is_finished()) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            wait_for_readers(media).await;
            if let Some(lock) = lock {
                lock.release();
            }
            done.store(true, Ordering::SeqCst);
        });
        self.abandoned = Some(Abandoned { task, ending, ended, streams });
    }

    /// Takes note of a stream the watcher has ended.
    async fn settle_ended(&mut self) {
        if self.abandoned.as_ref().is_some_and(|w| w.ended.load(Ordering::SeqCst)) {
            self.settle_abandoned().await;
        }
    }

    /// Ends the watch over the open stream, before a stop or start of the device's own; waits when
    /// the watcher is ending the stream just now, and takes note when it has done so.
    async fn settle_abandoned(&mut self) {
        let Some(watch) = self.abandoned.take() else { return };
        let _ending = watch.ending.lock().await;
        watch.task.abort();
        let _ = watch.task.await;
        if watch.ended.load(Ordering::SeqCst) {
            self.stream_task = None;
            self.color_task = None;
            self.lock = None;
        }
    }

    /// Starts the RGB stream next to the running depth stream; frames go to `sync`. Must follow
    /// `start_stream` (which closes all streams first).
    async fn start_color_stream(
        &mut self,
        sync: Arc<crate::color_stream::ColorSync>,
        recorder: Option<scancraft_driver::RawRecorder>,
        fill_enabled: bool,
        usb_hybrid_color: bool,
        needs_color: bool,
    ) -> Result<(), DriverError> {
        self.progress.report(StartStage::StartingColor);
        // A Stop during the colour stage ends it before the next message and before the colour
        // stream opens (second review, finding 6): three more messages used to go out, and the
        // stream could open after close_stream_all and be cut without a close. The flag is taken:
        // a start takes it, so a failed colour stage leaves nothing set for the next start.
        let cancel = self.start_cancel.take();
        let cancelled = || cancel.as_ref().is_some_and(|c| c.load(Ordering::SeqCst));
        self.ctl.start_transcript();
        self.ctl.stop_messages_when(cancel.clone());
        let configured = async {
            if cancelled() {
                return Err(start_cancelled());
            }
            match crate::color_stream::configure(&self.ctl).await {
                Ok(()) => {
                    if cancelled() {
                        return Err(start_cancelled());
                    }
                    let task = self.media.open_color(self.calibration.color.clone(), sync.clone(), self.paused.clone(), recorder);
                    if let Some(watch) = &self.abandoned {
                        watch.streams.lock().unwrap().push(task.abort_handle());
                    }
                    self.color_task = Some(task);
                    if usb_hybrid_color {
                        match sync.wait_first_frame().await {
                            Err(e) if !needs_color && !cancelled() => {
                                // Feature tracks without the pictures: the scan goes on. The lamp
                                // stays on until Stop (no more writes during a USB stream).
                                log::warn!("{e}");
                                return Ok(());
                            }
                            waited => waited?,
                        }
                        if cancelled() {
                            return Err(start_cancelled());
                        }
                        crate::color_stream::illuminate(&self.ctl).await?;
                        if cancelled() {
                            return Err(start_cancelled());
                        }
                        self.ctl.preisp("0x481 1").await?;
                        if cancelled() {
                            return Err(start_cancelled());
                        }
                        self.ctl.preisp("0xb04 1").await?;
                    }
                }
                Err(e) if usb_hybrid_color && needs_color => return Err(e),
                Err(e) => {
                    log::warn!("RGB stream not started: {e}");
                    if fill_enabled && !cancelled() {
                        self.ctl.preisp("0xb03 0").await?;
                    }
                }
            }
            Ok(())
        }.await;
        self.ctl.stop_messages_when(None);
        let commands = self.ctl.take_transcript();
        if let Some(map) = self.last_stream.as_object_mut() {
            map.insert("rgb".into(), serde_json::json!({ "media_query": crate::color_stream::MEDIA_QUERY, "width": crate::color_stream::WIDTH, "height": crate::color_stream::HEIGHT, "commands": commands }));
        }
        configured
    }

    async fn stop_stream(&mut self) {
        if let Some(task) = self.color_task.take() {
            task.abort();
            let _ = task.await;
        }
        if let Some(task) = self.stream_task.take() {
            task.abort();
            let _ = task.await;
        }
        wait_for_readers(self.media.clone()).await;
    }

    /// Over USB an idle connection holds no scanner lock, yet shell commands on the extension unit
    /// must not run during another client's stream (HANDOFF §3). The guard is held for one call;
    /// `None` when a stream of this device holds the lock already or the link is Wi-Fi. When the
    /// lock is taken, the error names the holder.
    fn idle_usb_lock(&self, what: &str) -> Result<Option<crate::scanner_lock::ScannerLock>, DriverError> {
        if self.lock.is_some() || !matches!(self.info.active_transport, DeviceTransport::Usb { .. }) {
            return Ok(None);
        }
        let owner = format!("ScanCraft changing settings of {} {}", self.info.model, self.info.serial_number);
        crate::scanner_lock::ScannerLock::try_acquire_at(&self.lock_path, &owner)
            .map(Some)
            .map_err(|holder| DriverError::Other(format!("cannot {what} over USB: {holder}")))
    }

    /// Ends streaming: capture stopped and emitters off while the media connection is still
    /// held (dropping a live or stalled stream first is what hangs the device's media server),
    /// then the connections, then the scanner lock. An error: the scanner did not confirm that its
    /// light is off. Whatever it did not confirm stays owed, and the next call sends it again.
    async fn shut_down_stream(&mut self) -> Result<(), DriverError> {
        let stopped = self.end_stream().await;
        self.let_go();
        stopped
    }

    /// [`Self::shut_down_stream`] that keeps the scanner lock. Without a stream and without a stop
    /// that is still owed nothing is sent: the scanner may be streaming for another program.
    async fn end_stream(&mut self) -> Result<(), DriverError> {
        self.settle_abandoned().await;
        if !self.stream_open() {
            if !self.stop_owed.load(Ordering::SeqCst) {
                return Ok(());
            }
            if self.lock.is_none() {
                match self.take_lock() {
                    Ok(lock) => self.lock = Some(lock),
                    Err(holder) => {
                        // The stop stays owed and the caller hears of it: the app keeps its
                        // warning instead of clearing it on an Ok (second review, finding 8).
                        log::warn!("the unconfirmed stop is not sent again: {holder}");
                        return Err(DriverError::Other(format!("the scanner's stop is still unconfirmed and another program holds the scanner: {holder}")));
                    }
                }
            }
        }
        let outcome = self.stop_sequence().await;
        self.stop_stream().await;
        outcome.light_off()
    }

    /// The stop sequence (emitters off, streams closed) for the stream that is open, with the
    /// laser frame time restored first when `SCANCRAFT_LASER_RESTORE_RATE` asks for it.
    async fn stop_sequence(&mut self) -> crate::control::StopOutcome {
        let restore = self.stop_extras_now();
        if !restore.is_empty() {
            log::info!("SCANCRAFT_LASER_RESTORE_RATE: sending {} in the stop sequence before close_stream_all", restore.join(", "));
        }
        let outcome = self.ctl.turn_off_emitters_and(&restore).await;
        confirm_stop(&self.info.serial_number, &self.stop_owed, &outcome);
        if outcome.complete() {
            self.open_light = None;
        }
        outcome
    }

    fn stop_extras_now(&self) -> Vec<String> {
        stop_extras(self.open_light, laser_restore_rate(), self.ctl.safe_during_stream())
    }

    /// `shut_down_stream` with the stop stages reported (Stop, Disconnect).
    async fn stop_reported(&mut self) -> Result<(), DriverError> {
        let streaming = self.stream_open() || self.stop_owed.load(Ordering::SeqCst);
        if streaming {
            self.progress.report(StartStage::Stopping);
        }
        let stopped = self.shut_down_stream().await;
        if streaming && stopped.is_ok() {
            self.progress.report(StartStage::Stopped);
        }
        stopped
    }
}

/// Notes what came of a stop sequence: done, or still owed (also for the next connection, keyed
/// by the scanner's serial number).
fn confirm_stop(serial: &str, owed: &AtomicBool, outcome: &crate::control::StopOutcome) {
    owed.store(!outcome.complete(), Ordering::SeqCst);
    let mut unconfirmed = UNCONFIRMED_STOPS.lock().unwrap();
    if outcome.complete() {
        unconfirmed.remove(serial);
    } else {
        unconfirmed.insert(serial.to_string());
    }
}

/// A USB reader ends on its own thread up to a few seconds after the abort; the scanner lock
/// must not be let go while it still holds the camera.
async fn wait_for_readers(media: Arc<dyn MediaTransport>) {
    let idle = tokio::task::spawn_blocking(move || media.wait_idle(STREAM_END_WAIT)).await.unwrap_or(false);
    if !idle {
        log::warn!("a stream reader was still running {} s after the stop", STREAM_END_WAIT.as_secs());
    }
}

/// The end of a start the app called off ([`ScannerDevice::set_start_cancel`]).
fn start_cancelled() -> DriverError {
    DriverError::Other("the start was stopped".into())
}

/// The DSP messages a Full-field exposure change sends into a running plain Full-field USB
/// stream, in Revo's form (sdk.log 2026-12-08 18:36:46: `0x488 1`, `0x911 4600`, `0xb07 0`);
/// `None` for every other parameter. The exposure is clamped to the range Revo sent live over USB
/// ([`crate::control::USB_LIVE_EXPOSURE_US`], 3000-5100 µs, inside the 7000 µs frame time);
/// the value the user set is still kept for the next start. Gain (`0x903`) is not in Revo's USB
/// log during a stream, so it stays at the next start over USB.
fn usb_live_camera_messages(param: &DeviceParam) -> Option<Vec<String>> {
    let range = crate::control::USB_LIVE_EXPOSURE_US;
    match param {
        DeviceParam::DepthExposure(us) => Some(vec!["0x488 1".into(), format!("0x911 {}", (*us).clamp(*range.start(), *range.end())), "0xb07 0".into()]),
        _ => None,
    }
}

/// Whether a stream of `light` with `tracking` (`None`: the preview) is the plain Full-field
/// stream whose own setup has the fill LED off (`0xb07 0`), the only stream Revo's live USB
/// exposure writes were seen in (HID notes §9.1). Full-field + Marker / Global Marker runs
/// `MarkerStream`, which lights the markers with `0xb07 34`: Revo's `0xb07 0` would turn that
/// light off mid-pass, and what Revo sends live in Marker mode is not recorded.
fn plain_full_field_stream(light: LightSource, tracking: Option<TrackingMode>) -> bool {
    light == LightSource::FullFieldHd && !matches!(tracking, Some(TrackingMode::Marker | TrackingMode::GlobalMarker))
}

/// DSP messages the stop sequence sends after the trigger stop and the emitters, before
/// `close_stream_all`: with `restore_rate` (the test switch `SCANCRAFT_LASER_RESTORE_RATE`) and a
/// laser stream, `0x910` with the link's default laser frame time.
fn stop_extras(open_light: Option<LightSource>, restore_rate: bool, safe_during_stream: bool) -> Vec<String> {
    let laser = matches!(open_light, Some(LightSource::CrossLines | LightSource::SingleLine));
    if !(restore_rate && laser) {
        return Vec::new();
    }
    let us = if safe_during_stream { crate::streams::laser::FRAME_US_WIFI } else { crate::streams::laser::FRAME_US_USB };
    vec![format!("0x910 {us}")]
}

/// How long a stop waits for the link's stream readers to end (USB: up to 0.4 s grace, 3 s after
/// the source's Stop, 2 s after its Shutdown).
const STREAM_END_WAIT: Duration = Duration::from_secs(6);

/// A recorder for `path`, `None` (logged) when the file cannot be opened: scanning goes on.
fn open_recorder(path: &std::path::Path, append: bool, stats: &Arc<scancraft_driver::RecordStats>, queue: usize) -> Option<scancraft_driver::RawRecorder> {
    match scancraft_driver::RawRecorder::open(path, append, stats.clone(), queue) {
        Ok(r) => {
            log::info!("recording raw stream to {}", path.display());
            Some(r)
        }
        Err(e) => {
            log::warn!("cannot record to {}: {e}", path.display());
            None
        }
    }
}

/// `<SCANCRAFT_RECORD_DIR>/pop4_<unix time><suffix>.bin`; the RGB stream uses suffix `_rgb`.
/// Used when the app asked for no recording of its own (`set_recording`).
fn open_recording_named(suffix: &str) -> Option<scancraft_driver::RawRecorder> {
    let dir = std::env::var_os("SCANCRAFT_RECORD_DIR")?;
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
    let path = std::path::Path::new(&dir).join(format!("pop4_{secs}{suffix}.bin"));
    open_recorder(&path, false, &scancraft_driver::RecordStats::new(), scancraft_driver::recording::DEFAULT_QUEUE_BYTES)
}

async fn imu_listener(ip: String, tx: broadcast::Sender<ImuSample>) {
    let Ok(mut stream) = TcpStream::connect((ip.as_str(), 9999)).await else {
        log::warn!("IMU port 9999 unreachable on {ip}");
        return;
    };
    let mut buf = [0u8; 1024];
    let mut pending = Vec::new();
    while let Ok(n) = stream.read(&mut buf).await {
        if n == 0 {
            break;
        }
        pending.extend_from_slice(&buf[..n]);
        while pending.len() >= IMU_PACKET_SIZE {
            if let Some(sample) = parse_imu_packet(&pending[..IMU_PACKET_SIZE]) {
                let _ = tx.send(sample);
            }
            pending.drain(..IMU_PACKET_SIZE);
        }
    }
}

/// Median of valid depth in the central 64x64 window, for the aiming distance readout.
fn centre_distance_mm(frame: &SensorFrame) -> Option<f32> {
    let depth = frame.depth.as_ref()?;
    let (w, h) = (depth.width as usize, depth.height as usize);
    let mut values: Vec<u16> = (h / 2 - 32..h / 2 + 32)
        .flat_map(|v| (w / 2 - 32..w / 2 + 32).map(move |u| v * w + u))
        .map(|i| depth.data[i])
        .filter(|&d| d != 0)
        .collect();
    if values.len() < 64 {
        return None;
    }
    let mid = values.len() / 2;
    Some(*values.select_nth_unstable(mid).1 as f32 * depth.scale_mm)
}

#[async_trait]
impl ScannerDevice for RevopointDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn capabilities(&self) -> &ScannerCapabilities {
        &self.capabilities
    }

    /// Aiming preview: Full-field HD with the last scan's object preset (depth gives the
    /// distance readout, the left IR image the camera view).
    async fn start_preview(&mut self) -> Result<mpsc::Receiver<PreviewFrame>, DriverError> {
        // A start takes the cancel flag (ScannerDevice::set_start_cancel): an early refusal must
        // not leave it set, or the next start would be called off at once.
        let cancel = self.start_cancel.take();
        let (tx, rx) = mpsc::channel(4);
        let mut imu_rx = self.imu_tx.subscribe();
        let object = if crate::modes::full_field_preset(self.last_config.object).is_some() { self.last_config.object } else { ObjectType::General };
        let mode = Box::new(streams::FullField::new(object, self.calibration.clone())?);
        self.stream_light = LightSource::FullFieldHd;
        self.stream_tracking = None;
        self.laser_exposure = None;
        // The colour camera runs in the preview too whenever the connection has one, so the
        // colour view and the live AI mask get frames before a scan (they waited forever when
        // only scans opened the RGB stream).
        let color_sync = (self.capabilities.has_rgb_camera && self.calibration.color.is_some()).then(|| Arc::new(crate::color_stream::ColorSync::default()));
        let frame_sync = color_sync.clone();
        // `start_stream` takes the flag itself; the colour stage below gets it back.
        self.start_cancel = cancel.clone();
        self.start_stream(mode, LightSource::FullFieldHd, false, None, move |mut frame| {
            let color = match &frame_sync {
                Some(sync) => sync.take_match(frame.timestamp_ms, Duration::from_millis(120)),
                None => frame.color.take(),
            };
            let preview = PreviewFrame {
                frame_index: frame.frame_index,
                timestamp_ms: frame.timestamp_ms,
                average_distance_mm: centre_distance_mm(&frame),
                distance_samples_mm: frame.depth.as_ref().map_or_else(Vec::new, scancraft_core::DepthMap::distance_samples_mm),
                imu: frame.imu.or_else(|| latest(&mut imu_rx)),
                ir_image: frame.ir.map(|ir| ir.left),
                rgb_image: color.map(|c| c.image),
            };
            !matches!(tx.try_send(preview), Err(mpsc::error::TrySendError::Closed(_)))
        })
        .await?;
        if let Some(sync) = color_sync {
            // The depth preview keeps running if the RGB setup fails; it then shows no colour.
            // A Stop during the colour stage is not a failed setup: it ends the start, and what
            // did open is closed in order.
            self.start_cancel = cancel.clone();
            if let Err(e) = self.start_color_stream(sync, None, false, false, false).await {
                if cancel.as_ref().is_some_and(|c| c.load(Ordering::SeqCst)) {
                    return Err(self.give_up_start(e).await);
                }
                log::warn!("RGB stream not started for the preview: {e}");
            }
        }
        self.progress.report(StartStage::Ready);
        Ok(rx)
    }

    async fn stop_preview(&mut self) -> Result<(), DriverError> {
        self.stop_reported().await
    }

    async fn start_scan(&mut self, config: &ScanConfig) -> Result<scancraft_driver::ScanFrames, DriverError> {
        // A start takes the cancel flag (ScannerDevice::set_start_cancel): an early refusal must
        // not leave it set, or the next start would be called off at once.
        let cancel = self.start_cancel.take();
        // The capability table decides (over USB `pop4_modes_usb`, which the USB transport's
        // stream check follows too); `SCANCRAFT_EXPERIMENTAL_MODES` starts modes marked
        // NotImplemented.
        if !crate::modes::experimental_modes() && !self.capabilities.modes.can_scan(config.light, config.tracking, config.object) {
            let modes = &self.capabilities.modes;
            let reason = [modes.light(config.light), modes.tracking(config.tracking), modes.object(config.object)]
                .into_iter()
                .find_map(|a| match a {
                    Availability::NotImplemented(why) => Some(why),
                    _ => None,
                })
                .unwrap_or_else(|| "this combination is not available on the POP 4".to_string());
            return Err(DriverError::InvalidParameter(format!(
                "{} + {} tracking + {}: {reason}",
                config.light.label(),
                config.tracking.label(),
                config.object.label()
            )));
        }
        // Exposure / gain changed during the last USB stream apply now.
        let mut config = std::mem::take(&mut self.held_camera).apply(config);
        // A laser exposure set while no laser stream ran (or during a USB stream) applies now,
        // unless the start brings its own.
        if is_laser(config.light) && config.laser_exposure_us.is_none() {
            config.laser_exposure_us = self.held_laser_exposure.take();
        }
        let config = &config;
        let mode = streams::for_config(config, &self.calibration)?;
        self.last_config = config.clone();

        // Colour scans and Color tracking add the RGB stream; each depth frame gets the colour
        // frame taken at the same instant (docs/protocol/color.md).
        // `color_off` (built from `laser_texture_off_over_usb`) is what the app was told before the
        // start: the stream must follow it.
        let wants_color =
            (config.color_texture && self.capabilities.color_off_reason(config.light, config.tracking).is_none()) || config.tracking == TrackingMode::Color;
        if config.color_texture && !wants_color {
            // Marker modes: the 2026-12-06 wedge.
            log::info!("colour texture off: this laser mode sends no RGB stream over USB");
        }
        if wants_color && self.calibration.color.is_none() {
            return Err(DriverError::InvalidParameter("colour needs the RGB calibration, which could not be read from the scanner".into()));
        }
        if wants_color && !self.capabilities.has_rgb_camera {
            // Over USB the colour camera is off only with `SCANCRAFT_USB_NO_COLOR` or when the
            // device lists none (`new_usb`); it streams next to the depth stream otherwise.
            return Err(DriverError::InvalidParameter("this connection has no colour camera (over USB, SCANCRAFT_USB_NO_COLOR turns it off): scan without colour".into()));
        }
        let wifi = self.ctl.safe_during_stream();
        let color = config.tracking == TrackingMode::Color;
        // Hybrid HD lights the scene whenever colour pictures are taken, Feature tracking with
        // Record colour included: its pictures were nearly black on a turntable in a dim room
        // (recordings of 2026-12-20). It starts exactly as Color does.
        let hybrid_color = wants_color && config.light == LightSource::HybridHd;
        let usb_hybrid_color = hybrid_color && !wifi;
        // The Cross Lines LED-on sequence is documented for Wi-Fi (color.md, "White fill"): it
        // lights the scene for the colour camera. Cross Lines + Feature keeps it off: the dot
        // projector is armed by the depth stream's own setup (`0x3001 14`, `0xb1b`, lines_dots.rs), and Cross Lines + Color over USB runs the same
        // stream without the fill, healthy in every run (capture note 2026-12-04 §7). The depth
        // start is therefore byte for byte Color's; only the Wi-Fi fill is skipped, and without
        // Record colour the RGB stream and its pictures. Hybrid Wi-Fi puts the fill in its
        // projector setup before the gate opens.
        let setup_fill = usb_hybrid_color || (wifi && color && config.light == LightSource::CrossLines);
        let fill_enabled = hybrid_color || setup_fill;
        let color_sync = wants_color.then(|| Arc::new(crate::color_stream::ColorSync::default()));
        let frame_sync = color_sync.clone();

        // The app's recording target (raw files in the pass folder), else SCANCRAFT_RECORD_DIR.
        let target = self.recording.take();
        let (main_rec, rgb_rec) = match &target {
            Some(t) => (
                open_recorder(&t.main, t.append, &t.main_stats, t.queue_bytes),
                wants_color.then(|| open_recorder(&t.rgb, t.append, &t.rgb_stats, t.queue_bytes)).flatten(),
            ),
            None => (open_recording_named(""), wants_color.then(|| open_recording_named("_rgb")).flatten()),
        };
        self.recording_files = main_rec.iter().chain(rgb_rec.iter()).map(|r| r.path().to_path_buf()).collect();
        let (send, rx) = scancraft_driver::latest_frames(Arc::clone(&self.frame_drops));
        let mut imu_rx = self.imu_tx.subscribe();
        self.stream_light = config.light;
        self.stream_tracking = Some(config.tracking);
        self.laser_exposure = mode.laser_exposure();
        // `start_stream` takes the flag itself; the colour stage below gets it back.
        self.start_cancel = cancel.clone();
        self.start_stream(mode, config.light, setup_fill, main_rec, move |mut frame| {
            frame.imu = frame.imu.or_else(|| latest(&mut imu_rx));
            if let Some(sync) = &frame_sync {
                frame.color = sync.take_match(frame.timestamp_ms, Duration::from_millis(120));
            }
            send(frame)
        })
        .await?;
        if let Some(sync) = color_sync {
            // A Stop during the colour stage checks the same flag: it ends the start before the
            // next colour message, and what did open is closed in order.
            self.start_cancel = cancel;
            if let Err(e) = self.start_color_stream(sync, rgb_rec, fill_enabled, usb_hybrid_color, color).await {
                // A failed LED or trigger write can leave a partly configured scan, and a Stop
                // during the colour stage ends the start: run the normal stop while the media
                // readers are still held, so a stream that did open is closed in order.
                return Err(self.give_up_start(e).await);
            }
        }
        self.progress.report(StartStage::Ready);
        Ok(rx)
    }

    async fn pause_scan(&mut self) -> Result<(), DriverError> {
        self.paused.store(true, Ordering::SeqCst);
        Ok(())
    }

    async fn resume_scan(&mut self) -> Result<(), DriverError> {
        self.paused.store(false, Ordering::SeqCst);
        Ok(())
    }

    async fn stop_scan(&mut self) -> Result<(), DriverError> {
        self.stop_reported().await
    }

    fn imu_stream(&mut self) -> Option<broadcast::Receiver<ImuSample>> {
        Some(self.imu_tx.subscribe())
    }

    fn laser_exposure_now(&self) -> Option<u32> {
        // Only while the laser stream runs and its auto-exposure may move the value.
        self.laser_exposure.as_ref().filter(|e| self.stream_task.is_some() && !e.is_manual()).map(|e| e.us())
    }

    async fn set_parameter(&mut self, param: DeviceParam) -> Result<(), DriverError> {
        self.settle_ended().await;
        // Over USB with the live-exposure switch and the HID route, a plain Full-field stream
        // takes Revo's exposure writes at once (`0x488 1`, `0x911`, `0xb07 0`, as Revo's sdk.log
        // of 2026-12-08 shows them during its USB Full-field stream, in Revo's 3000-5100 µs);
        // the value the user set is also kept, so the next start begins where the user left it.
        // Not into Full-field + Marker / Global Marker (`0xb07 0` would switch the marker light
        // off) and not the gain (no `0x903` in Revo's log): those wait for the next start below.
        if self.stream_task.is_some() && !self.ctl.safe_during_stream() && plain_full_field_stream(self.stream_light, self.stream_tracking) {
            if let Some(messages) = usb_live_camera_messages(&param) {
                if messages.iter().all(|m| self.ctl.preisp_during_stream(m)) {
                    for m in &messages {
                        self.ctl.preisp(m).await?;
                    }
                    if let DeviceParam::DepthExposure(us) = param {
                        self.held_camera.exposure_us = Some(us);
                    }
                    log::info!("{param:?} sent into the running Full-field stream over HID ({})", messages.join(", "));
                    return Ok(());
                }
            }
        }
        // Otherwise over USB no control query goes out while a stream runs (the USB rule,
        // HANDOFF §3): the value is kept and used when the next scan starts.
        if self.stream_task.is_some() && !self.ctl.safe_during_stream() {
            // Only Full-field HD takes exposure / gain at the next start over USB; the other modes
            // report `CameraControl::Preset` ("changes do nothing"), so a value set during their
            // stream is not kept for a later Full-field start either.
            if self.stream_light != LightSource::FullFieldHd && matches!(param, DeviceParam::DepthExposure(_) | DeviceParam::DepthGain(_)) {
                log::info!("{param:?} ignored: {} keeps its preset over USB", self.stream_light.label());
                return Ok(());
            }
            match &param {
                DeviceParam::DepthExposure(us) => self.held_camera.exposure_us = Some(*us),
                DeviceParam::DepthGain(gain) => self.held_camera.gain = Some(*gain),
                DeviceParam::LaserExposure(us) => self.held_laser_exposure = Some(streams::laser::clamp_laser_exposure(*us)),
                other => return Err(DriverError::InvalidParameter(format!("{other:?} is not supported by the POP 4 driver"))),
            }
            log::info!("{param:?} not sent during a USB stream; it applies when the next scan starts");
            return Ok(());
        }
        // A laser stream's exposure is `0xb08`; the camera's `0x488 1` / `0x911` would only switch
        // its return-scan exposure to manual (the app shows these as preset there).
        if self.stream_task.is_some() && is_laser(self.stream_light) && matches!(param, DeviceParam::DepthExposure(_) | DeviceParam::DepthGain(_)) {
            log::info!("{param:?} ignored: {} uses the laser exposure", self.stream_light.label());
            return Ok(());
        }
        match param {
            // The laser exposure: sent at once into a running laser stream (Wi-Fi here; the USB
            // case returned above), which also stops the automatic laser exposure; else kept for
            // the next laser start.
            DeviceParam::LaserExposure(us) => match self.laser_exposure.as_ref().filter(|_| self.stream_task.is_some()) {
                Some(exposure) => {
                    let us = exposure.set_manual(us);
                    self.ctl.preisp(&format!("0xb08 {us}")).await
                }
                None => {
                    self.held_laser_exposure = Some(streams::laser::clamp_laser_exposure(us));
                    log::info!("laser exposure {us} us kept for the next laser start");
                    Ok(())
                }
            },
            // Revo's exposure slider: `0x488 1`, then the value (sdk.log 2026-11-01 19:19).
            DeviceParam::DepthExposure(us) => {
                self.ctl.preisp("0x488 1").await?;
                self.ctl.preisp(&format!("0x911 {}", us.clamp(100, 42_000))).await
            }
            DeviceParam::DepthGain(gain) => {
                self.ctl.preisp("0x488 1").await?;
                self.ctl.preisp(&format!("0x903 {:#x}", gain.clamp(1, 10) as u32 * 0x10)).await
            }
            other => Err(DriverError::InvalidParameter(format!("{other:?} is not supported by the POP 4 driver"))),
        }
    }

    async fn disconnect(&mut self) -> Result<(), DriverError> {
        let stopped = self.stop_reported().await;
        if let Some(task) = self.imu_task.take() {
            task.abort();
        }
        stopped
    }

    async fn network_settings(&mut self) -> Result<Option<scancraft_driver::NetworkSettings>, DriverError> {
        self.settle_ended().await;
        if self.stream_task.is_some() {
            return Err(DriverError::DeviceBusy);
        }
        let _lock = self.idle_usb_lock("read the Wi-Fi settings")?;
        crate::wifi::read_settings(&self.ctl).await.map(Some)
    }

    async fn change_network_settings(
        &mut self,
        change: &scancraft_driver::NetworkChange,
    ) -> Result<scancraft_driver::NetworkSettings, DriverError> {
        self.settle_ended().await;
        if self.stream_task.is_some() {
            return Err(DriverError::DeviceBusy);
        }
        let _lock = self.idle_usb_lock("change the Wi-Fi settings")?;
        crate::wifi::apply(&self.ctl, change).await
    }

    async fn restart(&mut self) -> Result<(), DriverError> {
        // A stop that did not get through matters only if the restart does not either: it
        // switches the light off as well.
        let stopped = self.end_stream().await;
        // The lock is taken after the stop and kept until the reboot command is out: ending an
        // abandoned stream let go of it (`settle_abandoned`), and the reboot must not go out
        // without the lock (second review, finding 9).
        if self.lock.is_none() {
            self.lock = self.idle_usb_lock("restart the scanner")?.map(Arc::new);
        }
        log::info!("restarting the scanner");
        let sent = self.ctl.reboot_now().await;
        self.let_go();
        match (sent, stopped) {
            (Ok(()), _) => {
                confirm_stop(&self.info.serial_number, &self.stop_owed, &crate::control::StopOutcome::default());
                if let Some(task) = self.imu_task.take() {
                    task.abort();
                }
                Ok(())
            }
            (Err(e), Ok(())) => Err(e),
            (Err(e), Err(stop)) => Err(DriverError::Other(format!("{e}; {stop}"))),
        }
    }

    fn set_start_cancel(&mut self, cancel: Option<Arc<AtomicBool>>) {
        self.start_cancel = cancel;
    }

    fn stop_owed(&self) -> bool {
        self.stop_owed.load(Ordering::SeqCst)
    }

    fn set_recording(&mut self, target: Option<scancraft_driver::RecordingTarget>) -> bool {
        self.recording = target;
        true
    }

    fn recording_info(&self, config: &ScanConfig) -> Option<scancraft_driver::RecordingInfo> {
        let mut stream = self.last_stream.clone();
        if let Some(map) = stream.as_object_mut() {
            map.insert("format".into(), crate::offline::STREAM_FORMAT.into());
            map.insert("record_framing".into(), "u32 LE 0x11223344, u32 LE length, packet as received (rgb: JPEG + u32 LE timestamp)".into());
            map.insert("algorithm_version".into(), self.algo_version.clone().into());
            map.insert("light".into(), config.light.label().into());
        }
        Some(scancraft_driver::RecordingInfo { stream, calibration: self.calibration_files.clone(), files: self.recording_files.clone() })
    }

    fn frame_drops(&self) -> Option<Arc<scancraft_driver::FrameDropCounters>> {
        Some(Arc::clone(&self.frame_drops))
    }

    fn set_progress(&mut self, progress: Option<ProgressSink>) {
        self.progress = Progress::new(progress);
    }

    fn key_events(&self) -> Option<broadcast::Receiver<ScannerKey>> {
        Some(self.key_tx.subscribe())
    }
}

impl Drop for RevopointDevice {
    fn drop(&mut self) {
        if let Some(watch) = self.abandoned.take() {
            watch.task.abort();
        }
        if let Some(task) = self.imu_task.take() {
            task.abort();
        }
        if let Some(task) = self.stream_task.take() {
            task.abort();
        }
        if let Some(task) = self.color_task.take() {
            task.abort();
        }
    }
}

/// Newest sample in the IMU channel, discarding older ones.
fn latest(rx: &mut broadcast::Receiver<ImuSample>) -> Option<ImuSample> {
    let mut last = None;
    loop {
        match rx.try_recv() {
            Ok(s) => last = Some(s),
            Err(broadcast::error::TryRecvError::Lagged(_)) => continue,
            Err(_) => return last,
        }
    }
}

/// Over USB, Cross Lines and Single Line with Marker / Global Marker tracking (the IR pair
/// stream, YUY2 1280x1024) run without the RGB stream. The first app run that opened the RGB
/// stream next to it (2026-12-06, Cross Lines + Marker) stalled right after the laser setup and the
/// extension unit went dead until a power cycle; every earlier USB run of these modes had no RGB
/// stream. The lines + dots stream keeps it: healthy next to it in every USB run of Cross Lines +
/// Color (capture note §7), and Cross Lines + Feature sends the scanner the same requests
/// (`request_sequence_tests.rs`). It needs the pictures too: Continue Pass finds its place on them.
fn laser_texture_off_over_usb(config: &ScanConfig, safe_during_stream: bool) -> bool {
    !safe_during_stream && is_laser(config.light) && !lines_with_dots(config.light, config.tracking)
}

/// The light source + tracking pairs that scan without colour on this link
/// (`ScannerCapabilities::color_off`): every pair [`laser_texture_off_over_usb`] turns colour off
/// for, so the answer the app gets before a scan and the stream it then gets cannot disagree.
fn color_off(safe_during_stream: bool) -> Vec<(LightSource, TrackingMode, String)> {
    LightSource::ALL
        .into_iter()
        .flat_map(|light| TrackingMode::ALL.into_iter().map(move |tracking| (light, tracking)))
        .filter(|&(light, tracking)| laser_texture_off_over_usb(&ScanConfig { light, tracking, color_texture: true, ..Default::default() }, safe_during_stream))
        .map(|(light, tracking)| (light, tracking, format!("{} + {} over USB sends no colour", light.label(), tracking.label())))
        .collect()
}

#[cfg(test)]
#[path = "stop_tests.rs"]
mod stop_tests;

#[cfg(test)]
#[path = "request_sequence_tests.rs"]
mod request_sequence_tests;

#[cfg(test)]
#[path = "sweep_tests.rs"]
mod sweep_tests;

#[cfg(test)]
mod fake_scanner_tests {
    //! The driver against a fake POP 4 on localhost (control and media CGI over HTTP), for the
    //! error paths of a stream start, which a real scanner rarely shows.

    use super::*;
    use std::sync::atomic::AtomicUsize;
    use tokio::io::AsyncWriteExt;
    use tokio::net::TcpListener;

    // Excerpt of a POP 4 camparam.yaml (no device ID).
    const YAML: &str = r#"%YAML:1.0
---
width: "1280"
height: "1024"
pL: !!opencv-matrix
   rows: 3
   cols: 4
   dt: d
   data: [ 1.4845567582803628e+03, 0., 3.4120636749267578e+02, 0., 0.,
       1.4845567582803628e+03, 4.8513208770751953e+02, 0., 0., 0., 1.,
       0. ]
pR: !!opencv-matrix
   rows: 3
   cols: 4
   dt: d
   data: [ 1.4845567582803628e+03, 0., 9.5103775787353516e+02,
       -1.7603769057400405e+05, 0., 1.4845567582803628e+03,
       4.8513208770751953e+02, 0., 0., 0., 1., 0. ]
"#;

    /// A fake scanner: answers every control query with success except `fail` (when given), and
    /// streams packets on the media CGI until the client goes away. Returns its address and the
    /// number of media connections open now.
    async fn fake_scanner(fail: Option<&'static str>) -> (String, Arc<AtomicUsize>) {
        let (addr, open, _log) = fake_scanner_logged(fail).await;
        (addr, open)
    }

    /// Control queries the fake scanner received, each with the number of media streams open
    /// when it arrived.
    type QueryLog = Arc<std::sync::Mutex<Vec<(String, usize)>>>;

    /// [`fake_scanner`] that also logs every control query ([`QueryLog`]).
    async fn fake_scanner_logged(fail: Option<&'static str>) -> (String, Arc<AtomicUsize>, QueryLog) {
        fake_scanner_streaming(fail, jpeg_like_packet).await
    }

    /// A JPEG-like packet: plausible to the packet parser, recorded as received, not decodable.
    fn jpeg_like_packet(_index: u64) -> Vec<u8> {
        let mut packet = vec![0xff, 0xd8, 0xff];
        packet.resize(64, 0);
        packet
    }

    /// [`fake_scanner_logged`] whose media stream sends `packet(0)`, `packet(1)`, ... (payloads,
    /// framed here).
    async fn fake_scanner_streaming(fail: Option<&'static str>, packet: fn(u64) -> Vec<u8>) -> (String, Arc<AtomicUsize>, QueryLog) {
        let log: QueryLog = Arc::default();
        let queries = log.clone();
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let open = Arc::new(AtomicUsize::new(0));
        let media = open.clone();
        tokio::spawn(async move {
            while let Ok((mut sock, _)) = listener.accept().await {
                let media = media.clone();
                let queries = queries.clone();
                tokio::spawn(async move {
                    let mut head = Vec::new();
                    let mut buf = [0u8; 4096];
                    while !head.windows(4).any(|w| w == b"\r\n\r\n") {
                        match sock.read(&mut buf).await {
                            Ok(0) | Err(_) => return,
                            Ok(n) => head.extend_from_slice(&buf[..n]),
                        }
                    }
                    let path = String::from_utf8_lossy(&head).split_whitespace().nth(1).unwrap_or("").to_string();
                    if path.contains("zx_media.cgi") {
                        media.fetch_add(1, Ordering::SeqCst);
                        let _ = sock.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\nConnection: close\r\n\r\n").await;
                        let mut index = 0u64;
                        loop {
                            let wire = crate::media::wire_record(&packet(index));
                            index += 1;
                            if sock.write_all(&wire).await.is_err() || sock.flush().await.is_err() {
                                break;
                            }
                            tokio::time::sleep(Duration::from_millis(10)).await;
                        }
                        media.fetch_sub(1, Ordering::SeqCst);
                        return;
                    }
                    queries.lock().unwrap().push((path.clone(), media.load(Ordering::SeqCst)));
                    let (status, body) = if path.contains("download=/data/camparam/camparam.yaml") {
                        ("200 OK", YAML.to_string())
                    } else if path.contains("download=") {
                        ("404 Not Found", String::new())
                    } else if fail.is_some_and(|f| path.contains(f)) {
                        ("200 OK", r#"{"result":-1}"#.to_string())
                    } else {
                        ("200 OK", r#"{"result":0,"return":0}"#.to_string())
                    };
                    let reply = format!("HTTP/1.1 {status}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}", body.len());
                    let _ = sock.write_all(reply.as_bytes()).await;
                });
            }
        });
        (addr, open, log)
    }

    /// Tests that start a stream take the machine-wide scanner lock: one at a time.
    static STREAM_TESTS: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

    /// A control link that logs every query and answers success; `safe` is its
    /// `safe_during_stream` (USB: false).
    struct LoggedControl {
        queries: Arc<std::sync::Mutex<Vec<String>>>,
        safe: bool,
        /// The USB link with `SCANCRAFT_USB_LIVE_EXPOSURE` over HID.
        live_camera: bool,
    }

    #[async_trait]
    impl crate::control::ControlTransport for LoggedControl {
        async fn cgi_once(&self, query: &str) -> Result<Option<String>, DriverError> {
            self.queries.lock().unwrap().push(query.to_string());
            Ok(Some(r#"{"result":0,"return":0}"#.to_string()))
        }
        async fn download(&self, path: &str) -> Result<Vec<u8>, DriverError> {
            Err(DriverError::Protocol(format!("{path}: not in the test")))
        }
        fn safe_during_stream(&self) -> bool {
            self.safe
        }
        fn preisp_during_stream(&self, args: &str) -> bool {
            self.safe || (self.live_camera && crate::control::full_field_camera_write(args))
        }
    }

    /// Swaps the device's control link for a logging one and pretends a stream runs.
    fn streaming_on(dev: &mut RevopointDevice, safe: bool) -> Arc<std::sync::Mutex<Vec<String>>> {
        let queries = Arc::new(std::sync::Mutex::new(Vec::new()));
        dev.ctl = Control::with_transport(LoggedControl { queries: queries.clone(), safe, live_camera: false }, "test");
        dev.stream_task = Some(tokio::spawn(std::future::pending::<()>()));
        queries
    }

    fn sent(queries: &[String], register: &str, value: &str) -> bool {
        queries.iter().any(|q| q.contains(register) && q.contains(value))
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn exposure_and_gain_wait_for_the_next_start_during_a_usb_stream() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let (addr, _media) = fake_scanner(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        let queries = streaming_on(&mut dev, false);
        dev.set_parameter(DeviceParam::DepthExposure(8000)).await.expect("kept for the next start");
        dev.set_parameter(DeviceParam::DepthGain(4)).await.expect("kept for the next start");
        assert!(queries.lock().unwrap().is_empty(), "control queries during a USB stream: {:?}", queries.lock().unwrap());
        assert_eq!(dev.held_camera, HeldCamera { exposure_us: Some(8000), gain: Some(4) });
        // Laser power has no POP 4 message either way.
        assert!(dev.set_parameter(DeviceParam::LaserPower(3)).await.is_err());
        dev.stream_task.take().unwrap().abort();

        // The next start (on the fake scanner) sends the kept values in the mode's setup.
        dev.ctl = Control::new(&addr).unwrap();
        let _frames = dev.start_scan(&ScanConfig::default()).await.expect("the fake scanner streams");
        let commands: Vec<String> = dev.last_stream["commands"].as_array().unwrap().iter().map(|c| c.as_str().unwrap().to_string()).collect();
        assert!(sent(&commands, "0x911", "8000"), "exposure not in the setup: {commands:?}");
        // The projector type a VCSEL run would have left on speckle is selected first.
        let first_dsp = commands.iter().find(|c| c.contains("rk_preisp")).expect("DSP messages in the setup");
        assert!(first_dsp.contains("0x3001%206"), "Full-field starts by selecting its projector: {commands:?}");
        assert!(sent(&commands, "0x903", "0x40"), "gain not in the setup: {commands:?}");
        assert!(dev.held_camera.is_empty(), "kept values are used once");
        let _ = dev.stop_scan().await;
        let _ = dev.disconnect().await;
    }

    /// With the live-exposure switch over HID, a plain Full-field stream takes Revo's exposure
    /// writes at once, clamped to Revo's live 3000-5100 µs (the user's value is kept for the next
    /// start). The gain, a Full-field + Marker / Global Marker stream (whose fill LED lights the
    /// markers) and a laser stream take nothing: the values wait for the next start.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn usb_live_exposure_goes_only_into_a_plain_full_field_stream() {
        let (addr, _media) = fake_scanner(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        let queries = Arc::new(std::sync::Mutex::new(Vec::new()));
        dev.ctl = Control::with_transport(LoggedControl { queries: queries.clone(), safe: false, live_camera: true }, "test");
        dev.stream_task = Some(tokio::spawn(std::future::pending::<()>()));
        let sent = |q: &Arc<std::sync::Mutex<Vec<String>>>| -> Vec<String> {
            q.lock().unwrap().iter().filter(|x| x.contains("rk_preisp") || x.contains("0x")).cloned().collect()
        };
        let has = |q: &[String], needle: &str| q.iter().any(|x| x.contains(needle));
        for tracking in [None, Some(TrackingMode::Feature), Some(TrackingMode::Color)] {
            queries.lock().unwrap().clear();
            dev.held_camera = HeldCamera::default();
            dev.stream_light = LightSource::FullFieldHd;
            dev.stream_tracking = tracking;
            dev.set_parameter(DeviceParam::DepthExposure(5000)).await.unwrap();
            let q = queries.lock().unwrap().clone();
            let order = ["0x488%201", "0x911%205000", "0xb07%200"];
            let got: Vec<&str> = q.iter().filter_map(|x| order.iter().find(|o| x.contains(*o)).copied()).collect();
            assert_eq!(got, order, "{tracking:?}: {q:?}");
            // Beyond Revo's live range: the scanner gets the nearest live value, the start the user's.
            queries.lock().unwrap().clear();
            dev.set_parameter(DeviceParam::DepthExposure(20_000)).await.unwrap();
            let q = sent(&queries);
            assert!(has(&q, "0x911%205100") && !has(&q, "20000"), "{tracking:?}: {q:?}");
            queries.lock().unwrap().clear();
            dev.set_parameter(DeviceParam::DepthExposure(1000)).await.unwrap();
            assert!(has(&sent(&queries), "0x911%203000"), "{tracking:?}: {:?}", sent(&queries));
            // Gain: no `0x903` into a USB stream, kept for the next start.
            queries.lock().unwrap().clear();
            dev.set_parameter(DeviceParam::DepthGain(2)).await.unwrap();
            assert!(queries.lock().unwrap().is_empty(), "{tracking:?}: {:?}", queries.lock().unwrap());
            assert_eq!(dev.held_camera, HeldCamera { exposure_us: Some(1000), gain: Some(2) }, "{tracking:?}: kept for the next start");
        }
        // Full-field + Marker / Global Marker: Revo's `0xb07 0` would switch the marker light off.
        for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker] {
            queries.lock().unwrap().clear();
            dev.held_camera = HeldCamera::default();
            dev.stream_light = LightSource::FullFieldHd;
            dev.stream_tracking = Some(tracking);
            dev.set_parameter(DeviceParam::DepthExposure(4000)).await.unwrap();
            dev.set_parameter(DeviceParam::DepthGain(3)).await.unwrap();
            assert!(queries.lock().unwrap().is_empty(), "{tracking:?}: {:?}", queries.lock().unwrap());
            assert_eq!(dev.held_camera, HeldCamera { exposure_us: Some(4000), gain: Some(3) }, "{tracking:?}: kept for the next start");
        }
        // A laser stream: nothing goes out, the value waits.
        queries.lock().unwrap().clear();
        dev.stream_light = LightSource::CrossLines;
        dev.stream_tracking = Some(TrackingMode::Marker);
        dev.set_parameter(DeviceParam::LaserExposure(1200)).await.unwrap();
        dev.set_parameter(DeviceParam::DepthExposure(4000)).await.unwrap();
        assert!(queries.lock().unwrap().is_empty(), "{:?}", queries.lock().unwrap());
        dev.stream_task.take().unwrap().abort();
        let caps = ScannerCapabilities { camera_control: camera_control_for(false, true), ..Default::default() };
        assert_eq!(caps.camera_control(LightSource::FullFieldHd), scancraft_driver::CameraControl::Live);
        assert!(matches!(caps.camera_control(LightSource::HybridHd), scancraft_driver::CameraControl::Preset { .. }));
    }

    #[test]
    fn only_the_plain_full_field_stream_counts_for_live_exposure() {
        assert!(plain_full_field_stream(LightSource::FullFieldHd, None), "preview");
        assert!(plain_full_field_stream(LightSource::FullFieldHd, Some(TrackingMode::Feature)));
        assert!(plain_full_field_stream(LightSource::FullFieldHd, Some(TrackingMode::Color)));
        assert!(!plain_full_field_stream(LightSource::FullFieldHd, Some(TrackingMode::Marker)));
        assert!(!plain_full_field_stream(LightSource::FullFieldHd, Some(TrackingMode::GlobalMarker)));
        assert!(!plain_full_field_stream(LightSource::HybridHd, Some(TrackingMode::Feature)));
        assert!(!plain_full_field_stream(LightSource::CrossLines, None));
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn exposure_and_gain_are_sent_at_once_on_wifi() {
        let (addr, _media) = fake_scanner(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        let queries = streaming_on(&mut dev, true);
        dev.set_parameter(DeviceParam::DepthExposure(8000)).await.unwrap();
        dev.set_parameter(DeviceParam::DepthGain(4)).await.unwrap();
        let q = queries.lock().unwrap().clone();
        assert!(sent(&q, "0x488", "1") && sent(&q, "0x911", "8000") && sent(&q, "0x903", "0x40"), "{q:?}");
        assert!(dev.held_camera.is_empty());
        dev.stream_task.take().unwrap().abort();
    }

    #[test]
    fn kept_camera_values_fill_in_the_preset_and_yield_to_the_callers_own() {
        let held = HeldCamera { exposure_us: Some(8000), gain: None };
        let c = held.apply(&ScanConfig::default());
        assert!(c.camera_override);
        assert_eq!((c.depth_exposure_us, c.depth_gain), (8000, crate::modes::full_field_preset(ObjectType::General).unwrap().gain));
        let own = ScanConfig { camera_override: true, depth_exposure_us: 2000, depth_gain: 3, ..ScanConfig::default() };
        let c = held.apply(&own);
        assert_eq!((c.depth_exposure_us, c.depth_gain), (2000, 3), "the start's own values win");
        let laser = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        assert!(!held.apply(&laser).camera_override, "laser modes keep their preset");
    }

    #[test]
    fn usb_reports_which_modes_take_exposure_when() {
        use scancraft_driver::CameraControl;
        let caps = ScannerCapabilities { camera_control: camera_control(false), ..Default::default() };
        assert_eq!(caps.camera_control(LightSource::FullFieldHd), CameraControl::NextStart);
        for light in [LightSource::CrossLines, LightSource::SingleLine, LightSource::HybridHd, LightSource::VcselRapid] {
            assert!(matches!(caps.camera_control(light), CameraControl::Preset { .. }), "{light:?}");
        }
        let wifi = ScannerCapabilities { camera_control: camera_control(true), ..Default::default() };
        for light in [LightSource::FullFieldHd, LightSource::HybridHd, LightSource::VcselRapid] {
            assert_eq!(wifi.camera_control(light), CameraControl::Live, "{light:?}");
        }
        // The laser modes' exposure is 0xb08 (auto-exposure), not the slider's 0x911.
        for light in [LightSource::CrossLines, LightSource::SingleLine] {
            assert!(matches!(wifi.camera_control(light), CameraControl::Preset { .. }), "{light:?}");
        }
    }

    async fn wait_for(limit: Duration, f: impl Fn() -> bool) -> bool {
        let t0 = tokio::time::Instant::now();
        while !f() {
            if t0.elapsed() > limit {
                return false;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        true
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_failed_trigger_mode_command_ends_the_stream_and_its_recording() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let (addr, media) = fake_scanner(Some("set_trigger_mode")).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        let dir = std::env::temp_dir().join(format!("scancraft-revo-trigger-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let target = scancraft_driver::RecordingTarget::new(dir.join("raw.bin"), dir.join("raw_rgb.bin"), false);
        let stats = target.main_stats.clone();
        assert!(dev.set_recording(Some(target)));
        let started = dev.start_scan(&ScanConfig::default()).await;
        assert!(started.is_err(), "the trigger mode was refused, so the scan must fail");
        // The stream is ended (not left recording into a pass the app does not have), the
        // scanner is let go, and the recording is closed.
        assert!(wait_for(Duration::from_secs(60), || media.load(Ordering::SeqCst) == 0).await, "the media stream is still open");
        assert!(wait_for(Duration::from_secs(60), || stats.finished.load(Ordering::SeqCst)).await, "the raw recording is still being written");
        assert!(dev.lock.is_none(), "the scanner lock is still held");
        let size = std::fs::metadata(dir.join("raw.bin")).map(|m| m.len()).unwrap_or(0);
        tokio::time::sleep(Duration::from_millis(300)).await;
        assert_eq!(std::fs::metadata(dir.join("raw.bin")).map(|m| m.len()).unwrap_or(0), size, "the recording still grows");
        let _ = dev.disconnect().await;
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_start_during_a_stream_turns_the_emitters_off_while_the_old_stream_is_held() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let (addr, media, log) = fake_scanner_logged(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        let _first = dev.start_preview().await.expect("the fake scanner streams");
        assert!(wait_for(Duration::from_secs(60), || media.load(Ordering::SeqCst) == 1).await, "the preview stream did not open");
        log.lock().unwrap().clear();
        let _second = dev.start_scan(&ScanConfig::default()).await.expect("the fake scanner streams");
        let queries = log.lock().unwrap().clone();
        // The first query of the new start is the stop sequence, sent while the old stream is
        // still open; `close_stream_all` of the stop sequence comes before any setup.
        let (first, open) = queries.first().expect("no control query").clone();
        assert!(first.contains("0x483") && open == 1, "the old stream was dropped before the emitters went off: {queries:?}");
        let close = queries.iter().position(|(q, _)| q.contains("close_stream_all")).expect("no close_stream_all");
        assert!(queries[..close].iter().all(|(_, open)| *open == 1), "{queries:?}");
        assert!(dev.lock.is_some(), "the new stream holds the scanner lock");
        let _ = dev.stop_scan().await;
        let _ = dev.disconnect().await;
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn rgb_scan_illumination_and_trigger_follow_the_mode() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let (addr, media, log) = fake_scanner_logged(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        let mut calibration = Arc::into_inner(streams::test_link::calibration()).unwrap();
        calibration.color = Some(Arc::new(scancraft_core::ColorCamera {
            width: 640,
            height: 480,
            intrinsics: scancraft_core::PinholeIntrinsics { fx: 600.0, fy: 600.0, cx: 320.0, cy: 240.0 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: glam::Vec3::ZERO,
        }));
        dev.calibration = Arc::new(calibration);
        dev.capabilities.has_rgb_camera = true;

        for (light, tracking, color_texture, light_rgb) in [
            (LightSource::HybridHd, TrackingMode::Color, false, true),
            (LightSource::HybridHd, TrackingMode::Feature, false, false),
            (LightSource::HybridHd, TrackingMode::Feature, true, true),
            (LightSource::FullFieldHd, TrackingMode::Color, false, false),
            (LightSource::FullFieldHd, TrackingMode::Marker, true, false),
            (LightSource::FullFieldHd, TrackingMode::GlobalMarker, true, false),
            (LightSource::VcselRapid, TrackingMode::Color, false, false),
            (LightSource::CrossLines, TrackingMode::Color, false, true),
            // Cross Lines + Feature: the same lines + dots stream, but no colour camera, so no
            // white fill and no RGB stream (one stream, like the marker modes).
            (LightSource::CrossLines, TrackingMode::Feature, false, false),
            (LightSource::CrossLines, TrackingMode::Marker, true, false),
            (LightSource::CrossLines, TrackingMode::GlobalMarker, true, false),
            (LightSource::SingleLine, TrackingMode::Marker, true, false),
            (LightSource::SingleLine, TrackingMode::GlobalMarker, true, false),
        ] {
            log.lock().unwrap().clear();
            let config = ScanConfig { light, tracking, color_texture, ..Default::default() };
            let _frames = dev.start_scan(&config).await.expect("the fake scanner streams");
            let expected_streams = if tracking == TrackingMode::Color || color_texture { 2 } else { 1 };
            assert!(wait_for(Duration::from_secs(60), || media.load(Ordering::SeqCst) == expected_streams).await);
            let start = log.lock().unwrap().clone();
            dev.stop_scan().await.unwrap();

            let locations = |reg: &str| start.iter().enumerate().filter(|(_, (q, _))| q.contains(reg)).map(|(i, _)| i).collect::<Vec<_>>();
            let enable = locations("0xb03%201");
            let manual = locations("0xb02%200");
            let luma = locations("0xb12%20255");
            let trigger = locations("0x481%201");
            assert_eq!(enable.len(), usize::from(light_rgb), "{light:?}/{tracking:?}: {start:?}");
            if light_rgb {
                let rgb_setup = locations("set_whitebalance_mode")[0];
                assert!(enable[0] < manual[0] && manual[0] < luma[0] && luma[0] < rgb_setup);
                assert!(locations("0xb11%206000").iter().any(|&i| i < enable[0]));
            }
            assert_eq!(trigger.len(), 0, "{start:?}");
            if light == LightSource::HybridHd {
                assert_eq!(locations("0x707%20200%20600").len(), 1);
                if light_rgb {
                    assert_eq!(locations("0xb11%206000").len(), 1);
                    assert_eq!(locations("0x911%203000").len(), 1);
                    assert_eq!(locations("0xb1b%2065").len(), 1);
                    let gates = locations("0xb04%201");
                    assert_eq!(gates.len(), 1);
                    assert!(luma[0] < gates[0], "{start:?}");
                } else {
                    assert_eq!(locations("0xb11%206000").len(), 1);
                    assert_eq!(locations("0xb03%200").len(), 1);
                }
            }
            let all = log.lock().unwrap().clone();
            let stop = &all[start.len()..];
            for ((q, readers), reg) in stop.iter().zip(["0x483", "0xb04%200", "0xb01%200", "0xb03%200", "close_stream_all"]) {
                assert!(q.contains(reg) && *readers == expected_streams, "{stop:?}");
            }
            assert!(stop.len() >= 5, "{stop:?}");
            assert!(wait_for(Duration::from_secs(60), || media.load(Ordering::SeqCst) == 0).await);
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn usb_hybrid_post_rgb_commands_wait_for_a_frame() {
        let (addr, media, _) = fake_scanner_logged(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.unwrap();
        let log = Arc::new(std::sync::Mutex::new(Vec::new()));
        dev.ctl = Control::with_transport(LoggedControl { queries: log.clone(), safe: false, live_camera: false }, "test");
        let sync = Arc::new(crate::color_stream::ColorSync::default());
        let release_rgb = async {
            assert!(wait_for(Duration::from_secs(60), || media.load(Ordering::SeqCst) == 1).await);
            tokio::time::sleep(Duration::from_millis(40)).await;
            assert!(!log.lock().unwrap().iter().any(|q| q.contains("0xb03") || q.contains("0x481")));
            sync.push(scancraft_core::ColorFrame {
                image: scancraft_core::RgbImage { width: 1, height: 1, channels: 3, data: vec![0; 3] },
                jpeg: None, timestamp_ms: 0, camera: None,
            });
        };
        let (result, ()) = tokio::join!(dev.start_color_stream(sync.clone(), None, true, true, true), release_rgb);
        result.unwrap();
        let queries = log.lock().unwrap().clone();
        assert_eq!(queries.len(), 9);
        for (q, expected) in queries[4..].iter().zip(["0xb03%201", "0xb02%200", "0xb12%20255", "0x481%201", "0xb04%201"]) {
            assert!(q.contains(expected), "{queries:?}");
        }
        dev.shut_down_stream().await.unwrap();
    }

    /// Feature with Record colour over USB: a colour camera that never delivers costs the
    /// pictures, not the scan; Color tracking cannot run without them.
    #[tokio::test]
    async fn usb_hybrid_without_a_colour_frame_ends_only_color_tracking() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        for needs_color in [false, true] {
            let (addr, _media, _) = fake_scanner_logged(None).await;
            let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.unwrap();
            let log = Arc::new(std::sync::Mutex::new(Vec::new()));
            dev.ctl = Control::with_transport(LoggedControl { queries: log.clone(), safe: false, live_camera: false }, "test");
            tokio::time::pause();
            let started = dev.start_color_stream(Arc::default(), None, true, true, needs_color).await;
            tokio::time::resume();
            assert_eq!(started.is_err(), needs_color, "{started:?}");
            assert!(!log.lock().unwrap().iter().any(|q| q.contains("0x481")));
            dev.shut_down_stream().await.unwrap();
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn usb_other_color_modes_open_rgb_without_white_fill_writes() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let (addr, media, _) = fake_scanner_logged(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.unwrap();
        let log = Arc::new(std::sync::Mutex::new(Vec::new()));
        dev.ctl = Control::with_transport(LoggedControl { queries: log.clone(), safe: false, live_camera: false }, "test");
        let mut calibration = Arc::into_inner(streams::test_link::calibration()).unwrap();
        calibration.color = Some(Arc::new(scancraft_core::ColorCamera {
            width: 640, height: 480,
            intrinsics: scancraft_core::PinholeIntrinsics { fx: 600.0, fy: 600.0, cx: 320.0, cy: 240.0 },
            distortion: [0.0; 5], rotation: glam::Mat3::IDENTITY, translation: glam::Vec3::ZERO,
        }));
        dev.calibration = Arc::new(calibration);
        dev.capabilities.has_rgb_camera = true;
        for light in [LightSource::FullFieldHd, LightSource::CrossLines] {
            log.lock().unwrap().clear();
            let config = ScanConfig { light, tracking: TrackingMode::Color, ..Default::default() };
            let _frames = dev.start_scan(&config).await.unwrap();
            assert!(wait_for(Duration::from_secs(60), || media.load(Ordering::SeqCst) == 2).await);
            let queries = log.lock().unwrap().clone();
            dev.stop_scan().await.unwrap();
            assert!(!queries.iter().any(|q| q.contains("0xb03%201") || q.contains("0xb02%200") || q.contains("0xb12%20255") || q.contains("0x481")), "{light:?}: {queries:?}");
            assert!(wait_for(Duration::from_secs(60), || media.load(Ordering::SeqCst) == 0).await);
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn laser_exposure_goes_into_a_wifi_laser_stream_and_waits_over_usb() {
        let (addr, _media) = fake_scanner(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        // Wi-Fi, Cross Lines streaming: sent at once (in range) and the automatic one stops.
        let queries = streaming_on(&mut dev, true);
        dev.stream_light = LightSource::CrossLines;
        let exposure = crate::streams::laser::LaserExposure::for_lines(950, None);
        dev.laser_exposure = Some(exposure.clone());
        assert_eq!(dev.laser_exposure_now(), Some(950), "the automatic value the stream holds");
        dev.set_parameter(DeviceParam::LaserExposure(1200)).await.unwrap();
        assert_eq!(dev.laser_exposure_now(), None, "set by the user: no automatic value any more");
        dev.set_parameter(DeviceParam::LaserExposure(9000)).await.unwrap();
        // The camera's exposure is not sent into a laser stream.
        dev.set_parameter(DeviceParam::DepthExposure(8000)).await.unwrap();
        let q = queries.lock().unwrap().clone();
        assert!(sent(&q, "0xb08", "1200") && sent(&q, "0xb08", "4000"), "{q:?}");
        assert!(!q.iter().any(|c| c.contains("0x911") || c.contains("0x488")), "{q:?}");
        assert!(exposure.is_manual() && exposure.us() == 4000);
        assert!(dev.held_laser_exposure.is_none());
        dev.stream_task.take().unwrap().abort();

        // Wi-Fi, Cross Lines + Color (the lines + dots stream shares no laser exposure with the
        // device, `LinesWithDots::laser_exposure`): nothing goes out mid-stream, kept for the next start.
        let queries = streaming_on(&mut dev, true);
        dev.stream_light = LightSource::CrossLines;
        dev.laser_exposure = None;
        dev.set_parameter(DeviceParam::LaserExposure(1500)).await.unwrap();
        assert!(queries.lock().unwrap().is_empty(), "0xb08 sent into the lines + dots stream: {:?}", queries.lock().unwrap());
        assert_eq!(dev.held_laser_exposure.take(), Some(1500));
        assert_eq!(dev.laser_exposure_now(), None);
        dev.stream_task.take().unwrap().abort();

        // USB, a laser stream: nothing goes out; kept for the next laser start.
        let queries = streaming_on(&mut dev, false);
        let exposure = crate::streams::laser::LaserExposure::for_lines(950, None);
        dev.laser_exposure = Some(exposure.clone());
        dev.set_parameter(DeviceParam::LaserExposure(1500)).await.expect("kept for the next start");
        assert!(queries.lock().unwrap().is_empty(), "control queries during a USB stream: {:?}", queries.lock().unwrap());
        assert_eq!(dev.held_laser_exposure, Some(1500));
        assert!(!exposure.is_manual() && exposure.us() == 950, "the running stream is not touched");
        dev.stream_task.take().unwrap().abort();
        // Wi-Fi without a laser stream (preview): kept, nothing sent.
        let queries = Arc::new(std::sync::Mutex::new(Vec::new()));
        dev.ctl = Control::with_transport(LoggedControl { queries: queries.clone(), safe: true, live_camera: false }, "test");
        dev.laser_exposure = None;
        dev.set_parameter(DeviceParam::LaserExposure(700)).await.unwrap();
        assert!(queries.lock().unwrap().is_empty());
        assert_eq!(dev.held_laser_exposure, Some(700));
    }

    #[test]
    fn laser_modes_offer_the_laser_exposure_live_on_wifi_and_at_the_next_start_over_usb() {
        use scancraft_driver::{CameraControl, LaserSetting};
        let range = LaserSetting::Exposure { min_us: 200, max_us: 4000 };
        let wifi = ScannerCapabilities { laser_settings: laser_settings(true), laser_exposure_auto: laser_exposure_auto(true), ..Default::default() };
        let usb = ScannerCapabilities { laser_settings: laser_settings(false), laser_exposure_auto: laser_exposure_auto(false), ..Default::default() };
        // The plain laser stream (Single Line, Cross Lines with Marker): live on Wi-Fi.
        for (light, tracking) in [
            (LightSource::SingleLine, TrackingMode::Feature),
            (LightSource::SingleLine, TrackingMode::Marker),
            (LightSource::CrossLines, TrackingMode::Marker),
        ] {
            assert_eq!(wifi.laser_settings(light, tracking), vec![(range, CameraControl::Live)], "{light:?} {tracking:?}");
            assert_eq!(usb.laser_settings(light, tracking), vec![(range, CameraControl::NextStart)], "{light:?} {tracking:?}");
            assert_eq!(wifi.laser_exposure_automatic(light, tracking), std::env::var("SCANCRAFT_LASER_AUTO_EXPOSURE").map_or(true, |v| v.trim() != "0"), "{light:?} {tracking:?}");
            assert!(!usb.laser_exposure_automatic(light, tracking) || std::env::var("SCANCRAFT_LASER_AE_PROBE").is_ok());
        }
        // The lines + dots stream (Cross Lines + Color / Feature): no live 0xb08 and no
        // auto-exposure there, on every link.
        for tracking in [TrackingMode::Color, TrackingMode::Feature] {
            assert_eq!(wifi.laser_settings(LightSource::CrossLines, tracking), vec![(range, CameraControl::NextStart)], "{tracking:?}");
            assert_eq!(usb.laser_settings(LightSource::CrossLines, tracking), vec![(range, CameraControl::NextStart)], "{tracking:?}");
            assert!(!wifi.laser_exposure_automatic(LightSource::CrossLines, tracking), "{tracking:?}");
        }
        for light in [LightSource::FullFieldHd, LightSource::VcselRapid, LightSource::HybridHd] {
            assert!(wifi.laser_settings(light, TrackingMode::Feature).is_empty() && usb.laser_settings(light, TrackingMode::Feature).is_empty(), "{light:?}");
            assert!(!wifi.laser_exposure_automatic(light, TrackingMode::Feature));
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn exposure_set_during_a_preset_mode_usb_stream_does_not_reach_a_later_full_field_start() {
        let (addr, _media) = fake_scanner(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        for light in [LightSource::CrossLines, LightSource::SingleLine, LightSource::HybridHd, LightSource::VcselRapid] {
            let queries = streaming_on(&mut dev, false);
            dev.stream_light = light;
            dev.set_parameter(DeviceParam::DepthExposure(8000)).await.expect("no error: the mode keeps its preset");
            dev.set_parameter(DeviceParam::DepthGain(4)).await.expect("no error: the mode keeps its preset");
            assert!(queries.lock().unwrap().is_empty(), "{light:?}: {:?}", queries.lock().unwrap());
            assert!(dev.held_camera.is_empty(), "{light:?}: kept for a later Full-field start");
            dev.stream_task.take().unwrap().abort();
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_usb_connect_is_refused_while_another_client_holds_the_scanner() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let held = crate::scanner_lock::ScannerLock::try_acquire("another scanner client").expect("lock free in the test");
        let err = connect_lock().expect_err("connect must not run during another client's stream");
        assert!(err.to_string().contains("another scanner client"), "{err}");
        drop(held);
        drop(connect_lock().expect("free again"));
    }

    /// `new_usb` takes the lock before its first shell command (the USB open itself is not run in
    /// a test: it would open a plugged-in scanner).
    /// A control link that records whether the scanner lock file existed at every query.
    struct LockWatchingControl {
        saw_lock: Arc<std::sync::Mutex<Vec<(String, bool)>>>,
    }

    #[async_trait]
    impl crate::control::ControlTransport for LockWatchingControl {
        async fn cgi_once(&self, query: &str) -> Result<Option<String>, DriverError> {
            self.saw_lock.lock().unwrap().push((query.to_string(), crate::scanner_lock::lock_path().exists()));
            Ok(Some(r#"{"result":0,"return":0}"#.to_string()))
        }
        async fn download(&self, path: &str) -> Result<Vec<u8>, DriverError> {
            self.saw_lock.lock().unwrap().push((format!("download {path}"), crate::scanner_lock::lock_path().exists()));
            Err(DriverError::Protocol(format!("{path}: not in the test")))
        }
    }

    fn usb_transport() -> DeviceTransport {
        DeviceTransport::Usb { vid: 0, pid: 0, serial: None, control_interface: 0, stream_endpoint: 0 }
    }

    /// Over USB the Wi-Fi settings and the restart run shell commands on the extension unit, so
    /// they wait for nobody: another client's lock refuses them, naming the holder, before any
    /// command is sent.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn idle_usb_network_calls_are_refused_while_another_client_holds_the_scanner() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let (addr, _media, log) = fake_scanner_logged(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        dev.info.active_transport = usb_transport();
        let sent_before = log.lock().unwrap().len();
        let held = crate::scanner_lock::ScannerLock::try_acquire("another scanner client").expect("lock free in the test");
        let change = scancraft_driver::NetworkChange::default();
        let errors = [
            dev.network_settings().await.err(),
            dev.change_network_settings(&change).await.err(),
            dev.restart().await.err(),
        ];
        for (i, e) in errors.into_iter().enumerate() {
            let e = e.unwrap_or_else(|| panic!("call {i} must be refused")).to_string();
            assert!(e.contains("another scanner client"), "call {i}: {e}");
        }
        assert_eq!(log.lock().unwrap().len(), sent_before, "nothing was sent to the scanner");
        drop(held);
    }

    /// A free lock is taken for the call and let go again; the restart keeps it until the
    /// reboot command has been sent.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn idle_usb_network_calls_hold_the_lock_only_while_they_run() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let (addr, _media) = fake_scanner(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        dev.info.active_transport = usb_transport();
        let saw_lock = Arc::new(std::sync::Mutex::new(Vec::new()));
        dev.ctl = Control::with_transport(LockWatchingControl { saw_lock: saw_lock.clone() }, "test");
        let free = || drop(crate::scanner_lock::ScannerLock::try_acquire("test probe").expect("the lock was let go"));

        let _ = dev.network_settings().await;
        free();
        let _ = dev.change_network_settings(&scancraft_driver::NetworkChange::default()).await;
        free();
        {
            let seen = saw_lock.lock().unwrap();
            assert!(!seen.is_empty() && seen.iter().all(|(_, locked)| *locked), "queries ran without the lock: {seen:?}");
        }
        saw_lock.lock().unwrap().clear();

        dev.restart().await.expect("restart");
        free();
        let seen = saw_lock.lock().unwrap();
        assert!(seen.iter().any(|(q, _)| q.contains("reboot")), "{seen:?}");
        assert!(seen.iter().all(|(q, locked)| *locked || q.is_empty()), "a command ran without the lock: {seen:?}");
    }

    /// Over Wi-Fi nothing changes: another client's lock does not stop a settings call.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn wifi_network_calls_take_no_scanner_lock() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let (addr, _media) = fake_scanner(None).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        let _held = crate::scanner_lock::ScannerLock::try_acquire("another scanner client").expect("lock free in the test");
        let result = dev.network_settings().await;
        if let Err(e) = result {
            assert!(!e.to_string().contains("another scanner client"), "{e}");
        }
    }

    /// Collects reported stages.
    fn stage_log() -> (ProgressSink, Arc<std::sync::Mutex<Vec<StartStage>>>) {
        let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
        let s = seen.clone();
        (Arc::new(move |stage: &StartStage| s.lock().unwrap().push(stage.clone())), seen)
    }

    /// The user-facing start text: a connect, a first start (a format switch: the scanner
    /// reloads), a start of the same mode while it streams (no reload, the old stream stopped
    /// first) and a stop report their stages in the order the driver runs them.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn connect_start_and_stop_report_their_stages_in_order() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let (addr, _media) = fake_scanner(None).await;
        let (sink, seen) = stage_log();
        let mut dev = RevopointDevice::new_wifi_with(&addr, test_serial(&addr), Some(sink)).await.expect("the fake scanner connects");
        let take = || std::mem::take(&mut *seen.lock().unwrap());
        assert_eq!(
            take(),
            vec![StartStage::Connecting { link: "Wi-Fi".into() }, StartStage::ReadingCalibration, StartStage::CheckingImu, StartStage::Connected]
        );

        let config = ScanConfig::default();
        let mode = config.light.label().to_string();
        let _frames = dev.start_scan(&config).await.expect("the fake scanner streams");
        let started = |reload| {
            vec![
                StartStage::SwitchingMode { mode: mode.clone(), reload },
                StartStage::OpeningStream,
                StartStage::WaitingForFirstFrame,
                StartStage::SettingUp { what: "the projector".into() },
                StartStage::Ready,
            ]
        };
        assert_eq!(take(), started(true), "the first start switches the format");

        let _again = dev.start_scan(&config).await.expect("the fake scanner streams");
        let mut expected = vec![StartStage::StoppingPreviousStream];
        expected.extend(started(false));
        assert_eq!(take(), expected, "the same format again: no reload");

        dev.stop_scan().await.unwrap();
        assert_eq!(take(), vec![StartStage::Stopping, StartStage::Stopped]);
        dev.stop_scan().await.unwrap();
        assert!(take().is_empty(), "a stop with nothing streaming reports nothing");
        let _ = dev.disconnect().await;
    }

    /// One Full-field frame as the media stream sends it (a stored QuickLZ block), with the
    /// button field M (released) up to frame 5 (the latched press from before the stream) and Play
    /// held down after.
    fn full_field_packet(index: u64) -> Vec<u8> {
        let (w, h) = (crate::streams::full_field::WIDTH as usize, crate::streams::full_field::HEIGHT as usize);
        let mut frame = vec![0u8; w * h * 4];
        frame[..4].copy_from_slice(b"abcd");
        let key: [u8; 8] = if index < 5 { [0x9e, 0, 0, 0, 0x61, 0x70, 0xd5, 0xbd] } else { [0x72, 1, 0, 0, 1, 2, 3, 4] };
        frame[8..16].copy_from_slice(&key);
        frame[20..24].copy_from_slice(&(1000 + 33 * index as u32).to_le_bytes());
        let mut packet = vec![0x02];
        packet.extend_from_slice(&((9 + frame.len()) as u32).to_le_bytes());
        packet.extend_from_slice(&(frame.len() as u32).to_le_bytes());
        packet.extend_from_slice(&frame);
        packet
    }

    /// A change of the button field during a stream reaches `key_events` once, with its code and
    /// device time; the value the stream started with does not.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_button_press_in_the_frame_header_reaches_the_key_channel() {
        let _one_at_a_time = STREAM_TESTS.lock().await;
        let (addr, _media, _log) = fake_scanner_streaming(None, full_field_packet).await;
        let mut dev = RevopointDevice::new_wifi(&addr, test_serial(&addr)).await.expect("the fake scanner connects");
        let mut keys = dev.key_events().expect("the POP 4 reports keys");
        let _frames = dev.start_scan(&ScanConfig::default()).await.expect("the fake scanner streams");
        let key = tokio::time::timeout(Duration::from_secs(10), keys.recv()).await.expect("no key within 10 s").expect("key channel open");
        assert_eq!(key.code, 0x72);
        assert_eq!(key.button(), Some(scancraft_driver::ScannerButton::Play));
        assert_eq!(key.raw, [0x72, 1, 0, 0, 1, 2, 3, 4]);
        assert!(key.is_down());
        assert!(key.device_ms >= 1000 + 33 * 5, "{}", key.device_ms);
        tokio::time::sleep(Duration::from_millis(300)).await;
        assert!(keys.try_recv().is_err(), "an unchanged field is reported once");
        let _ = dev.stop_scan().await;
        let _ = dev.disconnect().await;
    }

    #[test]
    fn the_test_switches_are_off_unless_set() {
        assert!(!env_flag(None) && !env_flag(Some("")) && !env_flag(Some("0")) && !env_flag(Some("no")));
        assert!(env_flag(Some("1")) && env_flag(Some(" TRUE ")) && env_flag(Some("on")));
        // P5: only with the switch and only after a laser stream; the link's default rate.
        assert!(stop_extras(Some(LightSource::CrossLines), false, false).is_empty());
        assert!(stop_extras(Some(LightSource::FullFieldHd), true, false).is_empty());
        assert!(stop_extras(None, true, false).is_empty());
        assert_eq!(stop_extras(Some(LightSource::CrossLines), true, false), vec!["0x910 33000".to_string()]);
        assert_eq!(stop_extras(Some(LightSource::SingleLine), true, true), vec!["0x910 11000".to_string()]);
        // P4: the start waits for the first frame at least 20 s, and 10 s past a longer USB wait.
        assert_eq!(first_frame_timeout(None), Duration::from_secs(20));
        assert_eq!(first_frame_timeout(Some(Duration::from_secs(5))), Duration::from_secs(20));
        assert_eq!(first_frame_timeout(Some(Duration::from_secs(20))), Duration::from_secs(30));
    }

    /// P5 on the wire: the restore goes after the trigger stop and the emitters, before
    /// `close_stream_all`.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn the_restored_laser_rate_goes_between_the_emitters_and_the_close() {
        let queries = Arc::new(std::sync::Mutex::new(Vec::new()));
        let ctl = Control::with_transport(LoggedControl { queries: queries.clone(), safe: false, live_camera: false }, "test");
        assert!(ctl.turn_off_emitters_and(&stop_extras(Some(LightSource::CrossLines), true, false)).await.complete());
        let q = queries.lock().unwrap().clone();
        let at = |needle: &str| q.iter().position(|x| x.contains(needle)).unwrap_or_else(|| panic!("{needle} not sent: {q:?}"));
        assert!(at("0x483") < at("0x910%2033000") && at("0xb03%200") < at("0x910%2033000"), "{q:?}");
        assert!(at("0x910%2033000") < at("close_stream_all"), "{q:?}");
    }

    #[test]
    fn laser_marker_modes_over_usb_scan_without_the_rgb_stream() {
        for light in [LightSource::CrossLines, LightSource::SingleLine] {
            for tracking in [TrackingMode::Marker, TrackingMode::GlobalMarker] {
                let c = ScanConfig { light, tracking, color_texture: true, ..Default::default() };
                assert!(laser_texture_off_over_usb(&c, false), "{light:?} {tracking:?} over USB");
                assert!(!laser_texture_off_over_usb(&c, true), "{light:?} {tracking:?} over Wi-Fi");
            }
        }
        // The lines + dots stream: Continue Pass finds its place on the pictures, with both trackings.
        for tracking in [TrackingMode::Color, TrackingMode::Feature] {
            let dots = ScanConfig { light: LightSource::CrossLines, tracking, color_texture: true, ..Default::default() };
            assert!(!laser_texture_off_over_usb(&dots, false), "{tracking:?}");
        }
        let ff = ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Marker, color_texture: true, ..Default::default() };
        assert!(!laser_texture_off_over_usb(&ff, false));
    }

    #[test]
    fn the_colour_answer_before_a_scan_follows_the_usb_laser_rule() {
        // Every pair the stream turns colour off for is listed, and nothing else.
        for safe in [false, true] {
            let caps = ScannerCapabilities { has_rgb_camera: true, color_off: color_off(safe), ..Default::default() };
            for light in LightSource::ALL {
                for tracking in TrackingMode::ALL {
                    let c = ScanConfig { light, tracking, color_texture: true, ..Default::default() };
                    assert_eq!(caps.scan_color_refusal(&c).is_some(), laser_texture_off_over_usb(&c, safe), "{light:?} {tracking:?} safe {safe}");
                }
            }
        }
        let usb = ScannerCapabilities { has_rgb_camera: true, color_off: color_off(false), ..Default::default() };
        let c = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker, color_texture: true, ..Default::default() };
        assert_eq!(usb.scan_color_refusal(&c).as_deref(), Some("Cross Lines + Marker over USB sends no colour"));
        assert!(color_off(true).is_empty(), "Wi-Fi scans every mode with colour");
    }

    #[test]
    fn new_usb_takes_the_scanner_lock_before_opening_the_scanner() {
        // Line endings depend on the checkout (CRLF on Windows with autocrlf).
        let src = include_str!("device.rs").replace("\r\n", "\n");
        let body = &src[src.find("pub async fn new_usb_with(").unwrap()..];
        let body = &body[..body.find("\n    }\n").unwrap()];
        let lock = body.find("connect_lock()?").expect("new_usb takes no scanner lock");
        for first_use in ["usbwin::open(", ".cgi(", "Self::new("] {
            let at = body.find(first_use).unwrap_or_else(|| panic!("{first_use} not in new_usb"));
            assert!(lock < at, "new_usb calls {first_use} before taking the scanner lock");
        }
    }
}
