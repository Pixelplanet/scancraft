//! [`MetroxDevice`]: one connected MetroX behind any [`MetroxLink`].
//!
//! The link is blocking and must only see a control request *between* frames, so it lives on one
//! thread (`link_thread`) that owns it and takes commands over a channel: start a stream for the
//! preview and/or the scan, stop it, set exposure / gain. The async trait methods send a command
//! and wait for its answer. Preview and scan share one stream: a stream already running in the
//! wanted mode is kept (the MetroX needs 7-9 s from start to its first frame), and it stops when
//! neither the preview nor the scan wants it any more.
//!
//! Frames come in pairs from the scanner (two frames ~40 ms apart with nearly identical depth,
//! then ~330 ms until the next pair: ~2.7 real exposures per second at the nominal 5 fps). The
//! second frame of a pair is recorded but not sent to the app ([`PAIR_WINDOW_MS`]), so the tracker
//! does not get near-duplicates.

use crate::camparam::{redact_serial, CamParam};
use crate::frame::{decode_frame, depth_to_gray, median_depth_mm, StreamMode};
use crate::link::{Control, ControlRange, MetroxLink, RawFrame, CAMPARAM_PATH};
use async_trait::async_trait;
use scancraft_core::{PinholeIntrinsics, PreviewFrame, SensorFrame};
use scancraft_driver::{
    Availability, DeviceInfo, DeviceParam, DeviceTransport, DriverError, LightSource, ModeInfo, ModeSupport, ModeText,
    ObjectType, RawRecorder, RecommendedSetup, RecordingInfo, RecordingTarget, ScanConfig, ScannerCapabilities, ScannerDevice,
    TrackingMode,
};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc as stdmpsc, Arc};
use std::time::Duration;
use tokio::sync::{mpsc, oneshot};

/// A frame arriving less than this after the last frame sent is the second of a pair: recorded,
/// not sent.
pub const PAIR_WINDOW_MS: u64 = 150;
/// The stream mode used for preview and scan: mode 1, dense 800x600 depth.
pub const DEFAULT_MODE: u8 = 1;
/// Exposure / gain per object preset, measured on the MetroX (Sirgio Datum, `docs/protocol/metrox.md`
/// "Exposure and gain"): the power-on values suit white / light parts; 15000 us / gain 8 takes a
/// black matte surface from <1 % to ~19 % valid pixels (light parts then saturate).
pub const PRESET_GENERAL: (u32, u32) = (5007, 1);
pub const PRESET_DARK: (u32, u32) = (15000, 8);
/// Working range for the app's presets. Sirgio Datum's recordings put the object at 200-330 mm.
pub const DISTANCE_RANGE_MM: (f32, f32) = (180.0, 400.0);
/// `RecordingInfo::stream["format"]` of a MetroX recording.
pub const STREAM_FORMAT: &str = "metrox-y16-v1";
/// Record framing: magic, `u32` payload length, payload = version `u8` (1), mode index `u8`, host
/// time ms `u64`, then the frame exactly as the scanner sent it (`mode.frame_bytes()` bytes).
pub const RECORD_MAGIC: &[u8; 4] = b"MTRX";

/// Options for opening a device.
#[derive(Debug, Clone)]
pub struct MetroxOptions {
    /// Stream mode (1..=6) for preview and scan. Only 1 (dense depth) and 4 (full-resolution
    /// stripes) make sense for scanning; the stacked modes add an IR pair.
    pub mode: u8,
}

impl Default for MetroxOptions {
    fn default() -> Self {
        Self { mode: DEFAULT_MODE }
    }
}

enum Command {
    /// Attach a consumer (starting or keeping the stream in `mode`), after applying `settings`
    /// (exposure us, gain) if given.
    Attach { mode: StreamMode, sink: Sink, settings: Option<(u32, u32)>, reply: oneshot::Sender<Result<(), String>> },
    /// Detach the preview and/or the scan consumer; the stream stops when none is left.
    Detach { preview: bool, scan: bool, reply: oneshot::Sender<()> },
    SetControl { control: Control, value: u32, reply: oneshot::Sender<Result<u32, String>> },
    /// Stop everything, restore the exposure / gain found at connect, end the thread.
    Shutdown { reply: oneshot::Sender<()> },
}

enum Sink {
    Preview(mpsc::Sender<PreviewFrame>),
    Scan(mpsc::Sender<SensorFrame>, Option<RawRecorder>),
}

/// Calibration and decoding facts shared with the link thread.
#[derive(Clone)]
struct Decoding {
    mode: StreamMode,
    scale_mm: f32,
    intrinsics: PinholeIntrinsics,
}

pub struct MetroxDevice {
    info: DeviceInfo,
    capabilities: ScannerCapabilities,
    decoding: Decoding,
    camparam: Vec<u8>,
    exposure: ControlRange,
    gain: ControlRange,
    commands: stdmpsc::Sender<Command>,
    thread: Option<std::thread::JoinHandle<()>>,
    paused: Arc<AtomicBool>,
    recording: Option<RecordingTarget>,
    recording_files: Vec<PathBuf>,
    settings_sent: Option<(u32, u32)>,
}

fn other(e: impl std::fmt::Display) -> DriverError {
    DriverError::Other(e.to_string())
}

impl MetroxDevice {
    /// Reads identity and calibration through `link` (blocking: call it from a blocking context),
    /// then starts the link thread. Nothing is streamed and nothing is written to the device.
    pub fn open(
        mut link: Box<dyn MetroxLink>,
        transport: DeviceTransport,
        options: MetroxOptions,
    ) -> Result<MetroxDevice, DriverError> {
        let mode = StreamMode::from_index(options.mode)
            .ok_or_else(|| DriverError::InvalidParameter(format!("MetroX stream mode {} does not exist (1..=6)", options.mode)))?;
        let camparam_raw = link
            .read_file(CAMPARAM_PATH)
            .map_err(|e| DriverError::Protocol(format!("cannot read the scanner's calibration ({CAMPARAM_PATH}): {e}")))?;
        let text = String::from_utf8_lossy(&camparam_raw);
        let cal = CamParam::parse(&text).map_err(|e| DriverError::Protocol(e.to_string()))?;
        let units = link.depth_units_per_mm().map_err(|e| DriverError::Protocol(format!("depth unit: {e}")))?;
        if units == 0 {
            return Err(DriverError::Protocol("the scanner reports a depth unit of 0".into()));
        }
        let exposure = link.control_range(Control::ExposureUs).map_err(|e| DriverError::Protocol(format!("exposure range: {e}")))?;
        let gain = link.control_range(Control::Gain).map_err(|e| DriverError::Protocol(format!("gain range: {e}")))?;
        let li = link.info();
        // The copy kept for capture records must not carry the device serial (projects are
        // shared as test data): camparam.yaml names it as `deviceID`. Parsing above used the
        // original bytes; only the stored copy is redacted.
        let camparam = redact_serial(&camparam_raw, li.serial.as_deref());
        let decoding = Decoding {
            mode,
            scale_mm: 1.0 / units as f32,
            intrinsics: cal.depth_intrinsics(mode.depth_width, mode.depth_height),
        };
        let family = match &transport {
            DeviceTransport::Usb { .. } => "USB",
            DeviceTransport::WiFi { .. } => "WiFi",
            DeviceTransport::Virtual { .. } => "Virtual",
        };
        let info = DeviceInfo {
            vendor: "Revopoint".to_string(),
            model: "MetroX".to_string(),
            serial_number: li.serial.clone().filter(|s| !s.trim().is_empty()).unwrap_or_else(|| "unknown".to_string()),
            firmware_version: li.firmware.clone().filter(|s| !s.trim().is_empty()).unwrap_or_else(|| "unknown".to_string()),
            active_transport: transport,
            depth_resolution: (mode.depth_width, mode.depth_height),
            // The colour camera exists (UVC MJPEG on interfaces 2/3) but this driver does not read it.
            rgb_resolution: None,
            recommended_distance_range_mm: DISTANCE_RANGE_MM,
            imu_to_sensor: None,
        };
        let capabilities = capabilities(family);
        let (tx, rx) = stdmpsc::channel();
        let paused = Arc::new(AtomicBool::new(false));
        let thread_decoding = decoding.clone();
        let thread_paused = paused.clone();
        let restore = (exposure.current, gain.current);
        let thread = std::thread::Builder::new()
            .name("metrox-link".into())
            .spawn(move || link_thread(link, rx, thread_decoding, thread_paused, restore))
            .map_err(other)?;
        log::info!("MetroX connected over {} ({}), depth {}x{}", li.description, family, mode.depth_width, mode.depth_height);
        Ok(MetroxDevice {
            info,
            capabilities,
            decoding,
            camparam,
            exposure,
            gain,
            commands: tx,
            thread: Some(thread),
            paused,
            recording: None,
            recording_files: Vec::new(),
            settings_sent: None,
        })
    }

    /// The depth camera model in use (rectified left camera `pL`, at the depth resolution).
    pub fn intrinsics(&self) -> PinholeIntrinsics {
        self.decoding.intrinsics
    }

    fn send(&self, command: Command) -> Result<(), DriverError> {
        self.commands.send(command).map_err(|_| DriverError::Other("the MetroX link thread has ended".into()))
    }

    async fn attach(&mut self, sink: Sink, settings: Option<(u32, u32)>) -> Result<(), DriverError> {
        let (reply, answer) = oneshot::channel();
        self.send(Command::Attach { mode: self.decoding.mode, sink, settings, reply })?;
        match answer.await {
            Ok(Ok(())) => Ok(()),
            Ok(Err(e)) => Err(DriverError::Protocol(e)),
            Err(_) => Err(DriverError::Other("the MetroX link thread has ended".into())),
        }
    }

    async fn detach(&mut self, preview: bool, scan: bool) -> Result<(), DriverError> {
        let (reply, answer) = oneshot::channel();
        if self.send(Command::Detach { preview, scan, reply }).is_err() {
            return Ok(()); // already shut down: nothing streams
        }
        let _ = answer.await;
        Ok(())
    }

    fn check_range(range: &ControlRange, value: u32, what: &str) -> Result<(), DriverError> {
        if range.contains(value) {
            Ok(())
        } else {
            Err(DriverError::InvalidParameter(format!("{what} {value} is outside the scanner's range {}..={}", range.min, range.max)))
        }
    }

    async fn set_control(&mut self, control: Control, value: u32) -> Result<(), DriverError> {
        let (reply, answer) = oneshot::channel();
        self.send(Command::SetControl { control, value, reply })?;
        match answer.await {
            Ok(Ok(_)) => Ok(()),
            Ok(Err(e)) => Err(DriverError::Protocol(e)),
            Err(_) => Err(DriverError::Other("the MetroX link thread has ended".into())),
        }
    }
}

/// What a MetroX can do with this driver. Absent = the hardware does not have it.
fn capabilities(family: &str) -> ScannerCapabilities {
    let lasers = "the MetroX's laser-line modes are switched with vendor register commands over its HID \
                  channel, which this driver does not send yet";
    // Every text below states only what `docs/protocol/metrox.md` measured (the conformance kit
    // requires a source for a text that claims a distance or a status).
    let doc = "docs/protocol/metrox.md";
    ScannerCapabilities {
        has_rgb_camera: false,
        has_imu: false,
        has_hardware_turntable_control: false,
        supported_laser_modes: Vec::new(),
        supports_single_shot: false,
        supports_continuous_scan: true,
        supports_marker_tracking: false,
        supports_feature_tracking: true,
        supported_transports: vec![family.to_string()],
        modes: ModeSupport {
            light_sources: vec![
                (LightSource::FullFieldHd, Availability::Available),
                (LightSource::CrossLines, Availability::NotImplemented(lasers.into())),
                (LightSource::ParallelLines, Availability::NotImplemented(lasers.into())),
            ],
            tracking_modes: vec![
                (TrackingMode::Feature, Availability::Available),
                (
                    TrackingMode::Marker,
                    Availability::NotImplemented(
                        "the MetroX's IR images (stream modes 2/3/5/6) have not been tried with ScanCraft's marker detector".into(),
                    ),
                ),
                (
                    TrackingMode::Color,
                    Availability::NotImplemented("the MetroX's colour camera is not read by this driver yet".into()),
                ),
            ],
            object_types: vec![(ObjectType::General, Availability::Available), (ObjectType::Dark, Availability::Available)],
            combinations: Vec::new(),
            info: ModeInfo {
                lights: vec![(
                    LightSource::FullFieldHd,
                    ModeText {
                        use_for: "Everyday objects: dense on-device depth (stream mode 1, 800x600)".into(),
                        distance_mm: Some((DISTANCE_RANGE_MM.0 as u32, DISTANCE_RANGE_MM.1 as u32)),
                        distance_note: "Sirgio Datum's scans put the object at 200-330 mm".into(),
                        source: doc.into(),
                        ..Default::default()
                    },
                )],
                tracking: vec![(
                    TrackingMode::Feature,
                    ModeText {
                        use_for: "ScanCraft's feature tracker on the depth frames; no markers needed".into(),
                        source: doc.into(),
                        ..Default::default()
                    },
                )],
                objects: vec![
                    (
                        ObjectType::General,
                        ModeText {
                            use_for: format!("Light parts: {} us exposure, gain {} (the power-on values)", PRESET_GENERAL.0, PRESET_GENERAL.1),
                            source: doc.into(),
                            ..Default::default()
                        },
                    ),
                    (
                        ObjectType::Dark,
                        ModeText {
                            use_for: format!("Dark matte parts: {} us exposure, gain {} (light parts then saturate)", PRESET_DARK.0, PRESET_DARK.1),
                            source: doc.into(),
                            ..Default::default()
                        },
                    ),
                ],
                recommended: Some(RecommendedSetup {
                    light: LightSource::FullFieldHd,
                    tracking: TrackingMode::Feature,
                    object: ObjectType::General,
                    why: "The only implemented combination; the power-on exposure suits light parts".into(),
                }),
            },
        },
        manual_exposure: true,
        camera_control: Vec::new(),
        // No colour and no laser settings on this link: the colour camera is not read
        // (`has_rgb_camera: false` already says so) and the laser-line modes are NotImplemented,
        // so there is no pair to explain and no laser setting to offer.
        color_off: Vec::new(),
        laser_settings: Vec::new(),
        laser_exposure_auto: Vec::new(),
    }
}

/// The link thread: owns the link, interleaves commands and frames.
fn link_thread(
    mut link: Box<dyn MetroxLink>,
    commands: stdmpsc::Receiver<Command>,
    decoding: Decoding,
    paused: Arc<AtomicBool>,
    restore: (u32, u32),
) {
    let mut preview: Option<mpsc::Sender<PreviewFrame>> = None;
    let mut scan: Option<(mpsc::Sender<SensorFrame>, Option<RawRecorder>)> = None;
    let mut streaming: Option<StreamMode> = None;
    let mut last_sent_ms: Option<u64> = None;
    let mut last_time_ms: Option<u64> = None;
    let frame_index = AtomicU64::new(0);
    let mut changed = false;

    let stop_stream = |link: &mut Box<dyn MetroxLink>, streaming: &mut Option<StreamMode>| {
        if streaming.take().is_some() {
            if let Err(e) = link.stop_stream() {
                log::warn!("MetroX stop: {e}");
            }
        }
    };

    loop {
        // Commands first; block briefly only when idle.
        let command = if streaming.is_some() {
            match commands.try_recv() {
                Ok(c) => Some(c),
                Err(stdmpsc::TryRecvError::Empty) => None,
                Err(stdmpsc::TryRecvError::Disconnected) => Some(Command::Shutdown { reply: oneshot::channel().0 }),
            }
        } else {
            match commands.recv_timeout(Duration::from_millis(200)) {
                Ok(c) => Some(c),
                Err(stdmpsc::RecvTimeoutError::Timeout) => None,
                Err(stdmpsc::RecvTimeoutError::Disconnected) => Some(Command::Shutdown { reply: oneshot::channel().0 }),
            }
        };
        if let Some(command) = command {
            match command {
                Command::Attach { mode, sink, settings, reply } => {
                    let result = (|| -> Result<(), String> {
                        if let Some((exposure, gain)) = settings {
                            // Every write attempt counts, before it is made: a write can reach the
                            // scanner and still report an error (e.g. on the read-back), and its
                            // value must then be restored at disconnect all the same.
                            changed = true;
                            link.set_control(Control::Gain, gain).map_err(|e| format!("gain {gain}: {e}"))?;
                            link.set_control(Control::ExposureUs, exposure).map_err(|e| format!("exposure {exposure} us: {e}"))?;
                        }
                        if streaming != Some(mode) {
                            stop_stream(&mut link, &mut streaming);
                            link.start_stream(mode).map_err(|e| format!("start stream mode {}: {e}", mode.index))?;
                            streaming = Some(mode);
                            last_sent_ms = None;
                            // A new stream starts a new clock (a replay restarts its host times
                            // at 0): frames are judged against this stream's own times, not the
                            // previous stream's, or every frame after a restart would be dropped
                            // until the clock caught up.
                            last_time_ms = None;
                        }
                        Ok(())
                    })();
                    if result.is_ok() {
                        match sink {
                            Sink::Preview(tx) => preview = Some(tx),
                            Sink::Scan(tx, recorder) => scan = Some((tx, recorder)),
                        }
                    } else if preview.is_none() && scan.is_none() {
                        stop_stream(&mut link, &mut streaming);
                    }
                    let _ = reply.send(result);
                }
                Command::Detach { preview: p, scan: s, reply } => {
                    if p {
                        preview = None;
                    }
                    if s {
                        scan = None; // drops the recorder: its writer flushes in the background
                    }
                    if preview.is_none() && scan.is_none() {
                        stop_stream(&mut link, &mut streaming);
                    }
                    let _ = reply.send(());
                }
                Command::SetControl { control, value, reply } => {
                    // Counted before the write: a failed write may still have reached the scanner.
                    changed = true;
                    let r = link.set_control(control, value).map_err(|e| format!("{} {value}: {e}", control.label()));
                    let _ = reply.send(r);
                }
                Command::Shutdown { reply } => {
                    drop(preview.take());
                    drop(scan.take());
                    stop_stream(&mut link, &mut streaming);
                    if changed {
                        // Exposure and gain stay in the scanner until it is power-cycled: put back
                        // what it had when we connected.
                        let _ = link.set_control(Control::Gain, restore.1);
                        let _ = link.set_control(Control::ExposureUs, restore.0);
                    }
                    let _ = reply.send(());
                    return;
                }
            }
            continue;
        }
        if streaming.is_none() {
            continue;
        }
        let raw: RawFrame = match link.next_frame(Duration::from_millis(50)) {
            Ok(Some(raw)) => raw,
            Ok(None) => continue,
            Err(e) => {
                log::warn!("MetroX stream ended: {e}");
                preview = None;
                scan = None;
                stop_stream(&mut link, &mut streaming);
                continue;
            }
        };
        if last_time_ms.is_some_and(|t| raw.host_time_ms <= t) {
            log::warn!("MetroX: frame time did not advance ({} ms), frame skipped", raw.host_time_ms);
            continue;
        }
        last_time_ms = Some(raw.host_time_ms);
        let mode = streaming.unwrap();
        if let Some((_, Some(recorder))) = &scan {
            recorder.push(encode_record(mode, &raw));
        }
        if last_sent_ms.is_some_and(|t| raw.host_time_ms.saturating_sub(t) < PAIR_WINDOW_MS) {
            continue; // the second frame of a pair
        }
        let scan_wants = scan.is_some() && !paused.load(Ordering::SeqCst);
        if !scan_wants && preview.is_none() {
            continue;
        }
        let decoded = match decode_frame(mode, &raw.bytes, decoding.scale_mm, Some(decoding.intrinsics)) {
            Ok(d) => d,
            Err(e) => {
                log::warn!("MetroX: {e}");
                continue;
            }
        };
        last_sent_ms = Some(raw.host_time_ms);
        let index = frame_index.fetch_add(1, Ordering::SeqCst) + 1;
        if let Some(tx) = &preview {
            let (near, far) = DISTANCE_RANGE_MM;
            let image = match &decoded.ir {
                Some(ir) => ir.left.clone(),
                None => depth_to_gray(&decoded.depth, near, far),
            };
            let frame = PreviewFrame {
                frame_index: index,
                timestamp_ms: raw.host_time_ms,
                ir_image: Some(image),
                rgb_image: None,
                average_distance_mm: median_depth_mm(&decoded.depth),
                // Live distance telemetry from the depth frame, like the POP 4 driver does.
                distance_samples_mm: decoded.depth.distance_samples_mm(),
                imu: None,
            };
            if let Err(mpsc::error::TrySendError::Closed(_)) = tx.try_send(frame) {
                preview = None;
            }
        }
        if scan_wants {
            let mut frame = SensorFrame::new(index, raw.host_time_ms);
            frame.depth = Some(decoded.depth);
            frame.ir = decoded.ir;
            // A full queue drops this frame: the app works on the newest one anyway, and a slow
            // consumer must never stall the USB stream.
            if let Some((tx, _)) = &scan {
                if let Err(mpsc::error::TrySendError::Closed(_)) = tx.try_send(frame) {
                    scan = None;
                }
            }
        }
        if preview.is_none() && scan.is_none() {
            stop_stream(&mut link, &mut streaming);
        }
    }
}

/// One record of a MetroX recording (see [`RECORD_MAGIC`]).
pub fn encode_record(mode: StreamMode, raw: &RawFrame) -> Vec<u8> {
    let payload_len = 1 + 1 + 8 + raw.bytes.len();
    let mut out = Vec::with_capacity(8 + payload_len);
    out.extend_from_slice(RECORD_MAGIC);
    out.extend_from_slice(&(payload_len as u32).to_le_bytes());
    out.push(1);
    out.push(mode.index);
    out.extend_from_slice(&raw.host_time_ms.to_le_bytes());
    out.extend_from_slice(&raw.bytes);
    out
}

/// Parses one record written by [`encode_record`] at the start of `bytes`: `(mode index, host
/// time ms, frame bytes, record length)`; `None` if it is not a complete version-1 record.
pub fn decode_record(bytes: &[u8]) -> Option<(u8, u64, &[u8], usize)> {
    if bytes.len() < 18 || &bytes[..4] != RECORD_MAGIC {
        return None;
    }
    let len = u32::from_le_bytes(bytes[4..8].try_into().ok()?) as usize;
    let end = 8usize.checked_add(len)?;
    if len < 10 || bytes.len() < end || bytes[8] != 1 {
        return None;
    }
    let time = u64::from_le_bytes(bytes[10..18].try_into().ok()?);
    Some((bytes[9], time, &bytes[18..end], end))
}

#[async_trait]
impl ScannerDevice for MetroxDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn capabilities(&self) -> &ScannerCapabilities {
        &self.capabilities
    }

    /// Aiming: the scan stream's frames as a grayscale depth picture (mode 1 has no IR image)
    /// plus the median distance. Shares the stream with the scan.
    async fn start_preview(&mut self) -> Result<mpsc::Receiver<PreviewFrame>, DriverError> {
        let (tx, rx) = mpsc::channel(4);
        self.attach(Sink::Preview(tx), None).await?;
        Ok(rx)
    }

    async fn stop_preview(&mut self) -> Result<(), DriverError> {
        self.detach(true, false).await
    }

    async fn start_scan(&mut self, config: &ScanConfig) -> Result<mpsc::Receiver<SensorFrame>, DriverError> {
        let modes = &self.capabilities.modes;
        if !modes.can_scan(config.light, config.tracking, config.object) {
            let why = [
                (modes.light(config.light), config.light.label()),
                (modes.tracking(config.tracking), config.tracking.label()),
                (modes.object(config.object), config.object.label()),
            ]
            .into_iter()
            .find_map(|(a, label)| match a {
                Availability::NotImplemented(reason) => Some(format!("{label}: {reason}")),
                Availability::Unsupported => Some(format!("{label}: the MetroX does not have it")),
                Availability::Available => None,
            })
            .unwrap_or_else(|| "this combination is not available".into());
            return Err(DriverError::InvalidParameter(why));
        }
        // Turntable modes need nothing from the driver: a manual turntable is handled by the
        // app's turntable capture (`config.turntable_mode`), and the MetroX has no turntable port.
        let settings = if config.camera_override {
            Self::check_range(&self.exposure, config.depth_exposure_us, "depth exposure (us)")?;
            Self::check_range(&self.gain, config.depth_gain as u32, "depth gain")?;
            (config.depth_exposure_us, config.depth_gain as u32)
        } else if config.object == ObjectType::Dark {
            PRESET_DARK
        } else {
            PRESET_GENERAL
        };
        // Only send settings that change something (a control request on a running stream is
        // cheap, but there is no reason to send one).
        let settings = (self.settings_sent != Some(settings)).then_some(settings);
        let recorder = match self.recording.take() {
            Some(target) => {
                let recorder = RawRecorder::open(&target.main, target.append, target.main_stats, target.queue_bytes)
                    .map_err(|e| DriverError::Other(format!("cannot record to {}: {e}", target.main.display())))?;
                self.recording_files = vec![recorder.path().to_path_buf()];
                Some(recorder)
            }
            None => {
                self.recording_files.clear();
                None
            }
        };
        self.paused.store(false, Ordering::SeqCst);
        let (tx, rx) = mpsc::channel(4);
        if let Err(e) = self.attach(Sink::Scan(tx, recorder), settings).await {
            // A failed attach may already have written part of the settings (the gain before
            // the exposure): what the scanner holds is unknown, so the next start sends the
            // settings again instead of trusting `settings_sent`.
            if settings.is_some() {
                self.settings_sent = None;
            }
            return Err(e);
        }
        if let Some(s) = settings {
            self.settings_sent = Some(s);
        }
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
        self.paused.store(false, Ordering::SeqCst);
        self.detach(false, true).await
    }

    fn imu_stream(&mut self) -> Option<tokio::sync::broadcast::Receiver<scancraft_core::ImuSample>> {
        None
    }

    async fn set_parameter(&mut self, param: DeviceParam) -> Result<(), DriverError> {
        match param {
            DeviceParam::DepthExposure(us) => {
                Self::check_range(&self.exposure, us, "depth exposure (us)")?;
                // A failed write may have partly happened (the device took the value and the
                // read-back failed, or the auto-exposure mode write went through first): what
                // the scanner holds is unknown, so the next start sends the settings again
                // instead of trusting `settings_sent`.
                if let Err(e) = self.set_control(Control::ExposureUs, us).await {
                    self.settings_sent = None;
                    return Err(e);
                }
                // The scanner now holds a manual value: track it so a later start_scan neither
                // skips a needed write nor resends an unchanged one.
                self.settings_sent = self.settings_sent.map(|(_, gain)| (us, gain));
                Ok(())
            }
            DeviceParam::DepthGain(gain) => {
                Self::check_range(&self.gain, gain as u32, "depth gain")?;
                if let Err(e) = self.set_control(Control::Gain, gain as u32).await {
                    self.settings_sent = None;
                    return Err(e);
                }
                self.settings_sent = self.settings_sent.map(|(exposure, _)| (exposure, gain as u32));
                Ok(())
            }
            DeviceParam::RgbExposure(_) | DeviceParam::RgbGain(_) => {
                Err(DriverError::InvalidParameter("the MetroX's colour camera is not read by this driver".into()))
            }
            DeviceParam::LaserPower(_) | DeviceParam::LaserMode(_) | DeviceParam::LaserExposure(_) => Err(DriverError::InvalidParameter(
                "projector and laser settings are not sent by this driver (vendor register commands)".into(),
            )),
            DeviceParam::TurntableSpeed(_) | DeviceParam::TurntableRotationAngle(_) => {
                Err(DriverError::InvalidParameter("the MetroX driver has no turntable control".into()))
            }
        }
    }

    /// Stops any stream, restores the exposure / gain the scanner had at connect, releases the
    /// link. Idempotent.
    async fn disconnect(&mut self) -> Result<(), DriverError> {
        self.paused.store(false, Ordering::SeqCst);
        let Some(thread) = self.thread.take() else { return Ok(()) };
        let (reply, answer) = oneshot::channel();
        if self.commands.send(Command::Shutdown { reply }).is_ok() {
            let _ = answer.await;
        }
        let _ = tokio::task::spawn_blocking(move || thread.join()).await;
        Ok(())
    }

    fn set_recording(&mut self, target: Option<RecordingTarget>) -> bool {
        self.recording = target;
        true
    }

    fn recording_info(&self, _config: &ScanConfig) -> Option<RecordingInfo> {
        let m = self.decoding.mode;
        let k = self.decoding.intrinsics;
        Some(RecordingInfo {
            stream: serde_json::json!({
                "format": STREAM_FORMAT,
                "main": "records: 'MTRX', u32 payload length (LE), payload = version u8 (1), stream mode u8, host time ms u64 (LE), \
                         then the Y16 frame exactly as the scanner sent it (16-byte 'abcd' header first). Every frame is \
                         recorded, also the second frame of each pair that the driver does not send to the app.",
                "mode": m.index,
                "width": m.width,
                "height": m.height,
                "depth_width": m.depth_width,
                "depth_height": m.depth_height,
                "ir_pairs": m.ir_pairs,
                "scale_mm": self.decoding.scale_mm,
                "intrinsics": { "fx": k.fx, "fy": k.fy, "cx": k.cx, "cy": k.cy, "model": "camparam.yaml pL (rectified left), scaled" },
                "pair_window_ms": PAIR_WINDOW_MS,
                "commands": [],
            }),
            calibration: vec![("camparam.yaml".to_string(), self.camparam.clone())],
            files: self.recording_files.clone(),
        })
    }
}

impl Drop for MetroxDevice {
    /// Best effort: ask the link thread to stop the stream and restore settings. `disconnect` is
    /// the proper way; this only covers a device dropped without it.
    fn drop(&mut self) {
        if let Some(thread) = self.thread.take() {
            let (reply, _answer) = oneshot::channel();
            let _ = self.commands.send(Command::Shutdown { reply });
            let _ = thread.join();
        }
    }
}
