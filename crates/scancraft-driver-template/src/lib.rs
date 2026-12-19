//! A template scanner driver: a small **fake** device that passes the conformance kit, with
//! every function commented with what a real driver must do there.
//!
//! Start here when adding support for a scanner (read `README.md` in this crate and
//! `docs/guides/adding-a-scanner.md`). Copy this crate to `crates/scancraft-driver-<vendor>`, rename
//! it, and replace the marked functions phase by phase:
//!
//! | Phase | Replace |
//! | --- | --- |
//! | 1. Observe | nothing here: capture the vendor software first |
//! | 2. Talk | `TemplateDriver::discover`, `TemplateDevice::new` (device info) |
//! | 3. Driver | `render_frame` (decode a real frame), `start_scan`, `start_preview`, `stop_*`, `pause_*` |
//! | 3b. Recording | `encode_record` / `set_recording` / `recording_info` (already wired) |
//! | 4. Conformance | `cargo test -p scancraft-driver-template` — must stay green |
//! | 5. App | register the driver in `apps/scancraft/src/app.rs` (see the guide) |
//!
//! The fake device sends a depth map of a flat 300 mm plane with a raised 265 mm square (a "box"),
//! a matching IR image, a strictly increasing timestamp every 50 ms, and records the raw frames it
//! sends. It has no colour camera, no IMU, no lasers and no turntable, and says so in
//! [`ScannerCapabilities`]: an honest "no" is part of the contract.
//!
//! What the app does with the frames: `crates/scancraft-pipeline` turns the depth map into a point
//! cloud (using [`PinholeIntrinsics`]), `scancraft-slam` tracks the cloud and fuses it. The scanner
//! frame is +X right, +Y away from the scanner, +Z up, all in millimetres (see `DepthMap`).

use async_trait::async_trait;
use scancraft_core::{DepthMap, PinholeIntrinsics, PreviewFrame, RgbImage, SensorFrame};
use scancraft_driver::{
    Availability, DeviceInfo, DeviceParam, DeviceTransport, DiscoveredDevice, DriverError,
    LightSource, ModeSupport, ObjectType, RawRecorder, RecordingInfo, RecordingTarget, ScanConfig,
    ScannerCapabilities, ScannerDevice, ScannerDriver, TrackingMode,
};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use tokio::sync::mpsc;
use tokio::time::{interval, Duration};

/// Resolution of the fake depth and IR images. A real driver takes this from the device.
const WIDTH: u32 = 160;
const HEIGHT: u32 = 120;
/// Pinhole focal length in pixels; a real driver downloads calibration from the device.
const FOCAL: f32 = 160.0;
/// Depth unit: one raw count is 0.1 mm (`DepthMap::scale_mm`).
const SCALE_MM: f32 = 0.1;
/// The fake scene: a plane at 300 mm with a square raised to 265 mm.
const PLANE_MM: f32 = 300.0;
const BOX_MM: f32 = 265.0;
/// Frame period, ms (20 fps).
const PERIOD_MS: u64 = 50;
/// Raw recording framing: `"TMPL"`, `u32` payload length (little endian), payload.
const MAGIC: &[u8; 4] = b"TMPL";
/// Identifies the template's recorded stream in `capture.json` (`stream.format`).
pub const TEMPLATE_STREAM_FORMAT: &str = "scancraft-template-v1";

/// The driver: a factory for devices of one scanner family.
///
/// A real driver discovers hardware in [`discover`](Self) and opens the transport in
/// [`connect`]; the rest lives on the device.
pub struct TemplateDriver;

#[async_trait]
impl ScannerDriver for TemplateDriver {
    /// Stable ID used in capture records and the registry. Use the vendor, not the model.
    fn id(&self) -> &'static str {
        "template"
    }

    fn name(&self) -> &'static str {
        "ScanCraft Template Scanner"
    }

    async fn discover(&self) -> Result<Vec<DiscoveredDevice>, DriverError> {
        // A real driver enumerates hardware here: UDP broadcast, mDNS, USB device enumeration or
        // the vendor SDK. Return one `DiscoveredDevice` per scanner with every transport it
        // offers and the one to use by default:
        //
        // ```
        // let transport = DeviceTransport::WiFi { ip, control_port, data_port, imu_port };
        // Ok(vec![DiscoveredDevice {
        //     driver_id: self.id().to_string(),
        //     model_name: "Acme Scan One".to_string(),
        //     serial_number: serial,          // never commit a real serial (see the guide)
        //     available_transports: vec![transport.clone()],
        //     selected_transport: transport,
        // }])
        // ```
        //
        // The template is a fake with no hardware, so it discovers nothing. `connect` still works
        // for the conformance kit (which is given a transport by the caller).
        Ok(Vec::new())
    }

    async fn connect(&self, transport: &DeviceTransport) -> Result<Box<dyn ScannerDevice>, DriverError> {
        // Open the control channel here (HTTP session, USB handle, vendor SDK) and read the
        // device identity and calibration. `new` in this template only fills in fake values.
        Ok(Box::new(TemplateDevice::new(transport.clone())))
    }
}

/// One connected scanner. All calls are `&mut self`, so a device may keep mutable stream state.
pub struct TemplateDevice {
    info: DeviceInfo,
    capabilities: ScannerCapabilities,
    /// Ends the running stream. `start_*` replaces it, which is how a new start stops an old
    /// stream; `stop_*` / `disconnect` clear it. The streaming task sees it on its next tick.
    streaming: Arc<AtomicBool>,
    /// While set, the streaming task sends nothing. The frame counter does not advance either:
    /// a resumed stream continues from the count it had when it was paused.
    paused: Arc<AtomicBool>,
    /// A device counter shared by preview and scan, like the POP 4's millisecond counter.
    frame_counter: Arc<AtomicU64>,
    /// Where the next scan records its raw stream, taken by `start_scan`.
    recording: Option<RecordingTarget>,
    /// The files the running (or last) scan recorded, for `recording_info`.
    recording_files: Vec<PathBuf>,
}

impl TemplateDevice {
    /// Phase 2: replace the fake identity and capabilities with what the device reports.
    pub fn new(transport: DeviceTransport) -> Self {
        let supported_transports = match &transport {
            DeviceTransport::WiFi { .. } => vec!["WiFi".to_string()],
            DeviceTransport::Usb { .. } => vec!["USB".to_string()],
            DeviceTransport::Virtual { .. } => vec!["Virtual".to_string()],
        };
        // Honest capabilities: say "no" to everything this fake cannot do. The app hides or
        // disables what is `Unsupported`, and a mode marked `NotImplemented` is visible but
        // refuses to start (with the reason shown).
        let capabilities = ScannerCapabilities {
            has_rgb_camera: false,
            has_imu: false,
            has_hardware_turntable_control: false,
            supported_laser_modes: Vec::new(),
            supports_single_shot: false,
            supports_continuous_scan: true,
            supports_marker_tracking: false,
            supports_feature_tracking: true,
            supported_transports,
            manual_exposure: false,
            camera_control: Vec::new(),
            // Modes that scan without colour frames although the device has a colour camera.
            color_off: Vec::new(),
            // Laser settings per laser light source (power, exposure) and when they apply.
            laser_settings: Vec::new(),
            laser_exposure_auto: Vec::new(),
            modes: ModeSupport {
                // Real drivers map their vendor modes onto this vocabulary (see
                // `scancraft_driver::modes`). `Availability::Available` means "this build can
                // scan it", `NotImplemented(reason)` means "hardware has it, we do not yet",
                // absent means "the hardware does not have it".
                light_sources: vec![(LightSource::FullFieldHd, Availability::Available)],
                tracking_modes: vec![
                    (TrackingMode::Feature, Availability::Available),
                    (
                        TrackingMode::Marker,
                        Availability::NotImplemented("the template has no marker detector".to_string()),
                    ),
                ],
                object_types: vec![(ObjectType::General, Availability::Available)],
                combinations: Vec::new(),
                // Optional texts for the Scan Setup dialog: what each option is for. Leave a
                // mode out and the dialog shows its name only. Every number or claim needs a
                // source (`ModeText::source`); see docs/guides/adding-a-scanner.md.
                info: scancraft_driver::ModeInfo {
                    lights: vec![(
                        LightSource::FullFieldHd,
                        scancraft_driver::ModeText { use_for: "Replace with what this mode is for.".to_string(), ..Default::default() },
                    )],
                    ..Default::default()
                },
            },
        };
        Self {
            info: DeviceInfo {
                vendor: "ScanCraft".to_string(),
                model: "Template Depth Scanner".to_string(),
                // A real driver reads this from the device. Never commit a real serial number.
                serial_number: "TEMPLATE-0001".to_string(),
                firmware_version: "0.1.0".to_string(),
                active_transport: transport,
                depth_resolution: (WIDTH, HEIGHT),
                rgb_resolution: None,
                recommended_distance_range_mm: (200.0, 400.0),
                imu_to_sensor: None,
            },
            capabilities,
            streaming: Arc::new(AtomicBool::new(false)),
            paused: Arc::new(AtomicBool::new(false)),
            frame_counter: Arc::new(AtomicU64::new(0)),
            recording: None,
            recording_files: Vec::new(),
        }
    }

}

/// Phase 3: replace this with real frame decoding.
///
/// A real driver parses one frame from the transport (USB bulk packet, HTTP chunk, SDK callback)
/// and fills a [`DepthMap`] and an IR image. Rules that the app relies on:
/// - `depth.data` is row-major, one `u16` per pixel, `0` = no measurement; `scale_mm` converts a
///   raw count to millimetres;
/// - `depth.intrinsics` is the camera model **at the depth map's resolution** (from the device
///   calibration, see the guide's troubleshooting section for rectified vs raw);
/// - the axes of the back-projected cloud are +X right, +Y away from the scanner, +Z up, mm;
/// - `timestamp_ms` is the device's monotonic millisecond counter (the app pairs colour frames to
///   depth frames by it).
fn render_frame(timestamp_seed: u64) -> (DepthMap, RgbImage) {
    let (cx, cy) = (WIDTH as f32 * 0.5, HEIGHT as f32 * 0.5);
    let mut depth_data = vec![0u16; (WIDTH * HEIGHT) as usize];
    let mut ir_data = vec![0u8; (WIDTH * HEIGHT) as usize];
    for y in 0..HEIGHT {
        for x in 0..WIDTH {
            let in_box = (WIDTH * 3 / 8..WIDTH * 5 / 8).contains(&x)
                && (HEIGHT * 3 / 8..HEIGHT * 5 / 8).contains(&y);
            let z_mm = if in_box { BOX_MM } else { PLANE_MM };
            // Deterministic ±0.04 mm wiggle so consecutive frames are not bit-identical, like a
            // real sensor's noise.
            let wobble = (((x * 7 + y * 13 + timestamp_seed as u32) % 5) as f32) * 0.02 - 0.04;
            let z = z_mm + wobble;
            let index = (y * WIDTH + x) as usize;
            depth_data[index] = (z / SCALE_MM).round() as u16;
            ir_data[index] = if in_box { 210 } else { 120 + (((x / 8 + y / 8) % 2) as u8) * 40 };
        }
    }
    let intrinsics = PinholeIntrinsics { fx: FOCAL, fy: FOCAL, cx, cy };
    (
        DepthMap::new(WIDTH, HEIGHT, SCALE_MM, depth_data).with_intrinsics(intrinsics),
        RgbImage { width: WIDTH, height: HEIGHT, channels: 1, data: ir_data },
    )
}

#[async_trait]
impl ScannerDevice for TemplateDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn capabilities(&self) -> &ScannerCapabilities {
        &self.capabilities
    }

    /// Phase 3: start the device's low-latency preview stream (usually a lower resolution and no
    /// projector). The app shows it while aiming. Return the receiver; send [`PreviewFrame`]s
    /// from a task until `stop_preview` or `disconnect`.
    async fn start_preview(&mut self) -> Result<mpsc::Receiver<PreviewFrame>, DriverError> {
        let streaming = Arc::new(AtomicBool::new(true));
        self.streaming.store(false, Ordering::SeqCst);
        self.streaming = streaming.clone();
        let (sender, receiver) = mpsc::channel(8);
        let counter = self.frame_counter.clone();
        tokio::spawn(async move {
            let mut ticker = interval(Duration::from_millis(PERIOD_MS));
            while streaming.load(Ordering::Relaxed) {
                ticker.tick().await;
                let (index, timestamp_ms) = {
                    let index = counter.fetch_add(1, Ordering::Relaxed) + 1;
                    (index, index * PERIOD_MS)
                };
                let (depth, ir) = render_frame(index);
                let frame = PreviewFrame {
                    frame_index: index,
                    timestamp_ms,
                    ir_image: Some(ir),
                    rgb_image: None,
                    average_distance_mm: Some(PLANE_MM),
                    distance_samples_mm: depth.distance_samples_mm(),
                    imu: None,
                };
                if sender.send(frame).await.is_err() {
                    break;
                }
            }
        });
        Ok(receiver)
    }

    /// Phase 3: stop the preview stream. The receiver must close — dropping the sender does that
    /// when the task ends. Do not wait for a frame here.
    async fn stop_preview(&mut self) -> Result<(), DriverError> {
        self.streaming.store(false, Ordering::SeqCst);
        Ok(())
    }

    /// Phase 3: set up the scan on the device (send the vendor's start sequence for this mode),
    /// start streaming and return the receiver. Refuse modes the capabilities do not declare
    /// available: the app checks `can_scan` before calling, but the driver must not trust that.
    async fn start_scan(&mut self, config: &ScanConfig) -> Result<scancraft_driver::ScanFrames, DriverError> {
        if !self.capabilities.modes.can_scan(config.light, config.tracking, config.object) {
            return Err(DriverError::InvalidParameter(format!(
                "{} + {} + {} is not available on this device",
                config.light.label(),
                config.tracking.label(),
                config.object.label()
            )));
        }
        if config.turntable_mode.is_turntable() && !self.capabilities.has_hardware_turntable_control {
            return Err(DriverError::InvalidParameter("this device has no turntable".to_string()));
        }
        // Take the recording target. A real driver writes the bytes it receives; here the frames
        // are re-encoded below. `RawRecorder` never blocks the stream (see `scancraft_driver::
        // recording`): when the disk cannot keep up it drops records instead of stalling the
        // device.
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
        let streaming = Arc::new(AtomicBool::new(true));
        self.streaming.store(false, Ordering::SeqCst);
        self.streaming = streaming.clone();
        self.paused.store(false, Ordering::SeqCst);
        let paused = self.paused.clone();
        let counter = self.frame_counter.clone();
        let (sender, receiver) = mpsc::channel(8);
        tokio::spawn(async move {
            let recorder = recorder;
            let mut ticker = interval(Duration::from_millis(PERIOD_MS));
            while streaming.load(Ordering::Relaxed) {
                ticker.tick().await;
                if paused.load(Ordering::Relaxed) {
                    continue;
                }
                let (index, timestamp_ms) = {
                    let index = counter.fetch_add(1, Ordering::Relaxed) + 1;
                    (index, index * PERIOD_MS)
                };
                let (depth, ir) = render_frame(index);
                let mut frame = SensorFrame::new(index, timestamp_ms);
                frame.depth = Some(depth);
                frame.ir = Some(scancraft_core::IrImages {
                    left: ir,
                    right: None,
                    rectified: true,
                    rig: None,
                });
                if let Some(recorder) = &recorder {
                    recorder.push(encode_record(&frame));
                }
                if sender.send(frame).await.is_err() {
                    break;
                }
            }
            // Dropping `recorder` lets its writer thread flush the queue in the background.
        });
        Ok(receiver.into())
    }

    /// Phase 3: the device stops sending. The streaming task notices the flag within one frame
    /// period and skips its ticks; the receiver stays open (a paused stream must not close it),
    /// and `resume_scan` starts the frames again.
    async fn pause_scan(&mut self) -> Result<(), DriverError> {
        self.paused.store(true, Ordering::SeqCst);
        Ok(())
    }

    async fn resume_scan(&mut self) -> Result<(), DriverError> {
        self.paused.store(false, Ordering::SeqCst);
        Ok(())
    }

    /// Phase 3: always end the stream cleanly: stop the device's capture, switch emitters off,
    /// close the transport's stream (not the connection) and only then return. This is the call
    /// that must never be skipped — killing a streaming process can hang real scanners.
    async fn stop_scan(&mut self) -> Result<(), DriverError> {
        self.streaming.store(false, Ordering::SeqCst);
        self.paused.store(false, Ordering::SeqCst);
        Ok(())
    }

    /// Return `None` unless the device really has an IMU (see `ScannerCapabilities::has_imu`).
    fn imu_stream(&mut self) -> Option<tokio::sync::broadcast::Receiver<scancraft_core::ImuSample>> {
        None
    }

    /// Phase 3: hardware parameters. Parameters the device cannot honour must return
    /// `DriverError::InvalidParameter`, never `Ok(())` (the conformance kit checks this). On a
    /// real device, exposure/gain are sent to the sensor and take effect.
    async fn set_parameter(&mut self, param: DeviceParam) -> Result<(), DriverError> {
        match param {
            DeviceParam::DepthExposure(_us) => Ok(()),
            DeviceParam::DepthGain(gain) if gain <= 4 => Ok(()),
            DeviceParam::DepthGain(gain) => {
                Err(DriverError::InvalidParameter(format!("depth gain {gain} is outside 0..=4")))
            }
            DeviceParam::RgbExposure(_) | DeviceParam::RgbGain(_) => Err(DriverError::InvalidParameter(
                "this device has no RGB camera".to_string(),
            )),
            DeviceParam::LaserPower(_) | DeviceParam::LaserExposure(_) | DeviceParam::LaserMode(_) => Err(DriverError::InvalidParameter(
                "this device has no lasers".to_string(),
            )),
            DeviceParam::TurntableSpeed(_) | DeviceParam::TurntableRotationAngle(_) => {
                Err(DriverError::InvalidParameter("this device has no turntable".to_string()))
            }
        }
    }

    /// Phase 3: release everything. Stopping a running stream first is part of the contract.
    async fn disconnect(&mut self) -> Result<(), DriverError> {
        self.streaming.store(false, Ordering::SeqCst);
        self.paused.store(false, Ordering::SeqCst);
        Ok(())
    }

    /// Phase 3b: where the next scan records its raw stream. Return `false` only if this device
    /// has no stream to record; anything else is written exactly as the device sent it.
    fn set_recording(&mut self, target: Option<RecordingTarget>) -> bool {
        self.recording = target;
        true
    }

    /// Phase 3b: everything the capture record needs to decode the recording offline: the stream
    /// layout and setup commands (`stream`), the calibration files as received (`calibration`)
    /// and the files written (`files`). A replay tool (`apps/scancraft/src/replay.rs`) needs a
    /// decoder for `stream.format` added to the app.
    fn recording_info(&self, _config: &ScanConfig) -> Option<RecordingInfo> {
        let intrinsics = serde_json::json!({
            "width": WIDTH,
            "height": HEIGHT,
            "fx": FOCAL,
            "fy": FOCAL,
            "cx": WIDTH as f32 * 0.5,
            "cy": HEIGHT as f32 * 0.5,
            "scale_mm": SCALE_MM,
        });
        Some(RecordingInfo {
            stream: serde_json::json!({
                "format": TEMPLATE_STREAM_FORMAT,
                "main": "'TMPL' + u32 length, payload: version u8, frame index u64, timestamp ms u64, width u32, height u32, scale mm f32, depth u16[w*h], intrinsics f32 x4 (fx, fy, cx, cy), IR width u32, height u32, channels u8, pixels",
                "width": WIDTH,
                "height": HEIGHT,
                "commands": [],
            }),
            calibration: vec![("template_intrinsics.json".to_string(), intrinsics.to_string().into_bytes())],
            files: self.recording_files.clone(),
        })
    }
}

/// Phase 3b: the recorded frame. Keep the framing self-describing (magic, length, version) so a
/// replay tool can skip records it does not understand. This is the template's own wire format,
/// not the fake scanner's transport.
fn encode_record(frame: &SensorFrame) -> Vec<u8> {
    let mut payload = Vec::new();
    payload.push(1u8); // version
    payload.extend_from_slice(&frame.frame_index.to_le_bytes());
    payload.extend_from_slice(&frame.timestamp_ms.to_le_bytes());
    if let Some(depth) = &frame.depth {
        payload.extend_from_slice(&depth.width.to_le_bytes());
        payload.extend_from_slice(&depth.height.to_le_bytes());
        payload.extend_from_slice(&depth.scale_mm.to_le_bytes());
        for value in &depth.data {
            payload.extend_from_slice(&value.to_le_bytes());
        }
        let k = depth.intrinsics.unwrap_or(PinholeIntrinsics { fx: 0.0, fy: 0.0, cx: 0.0, cy: 0.0 });
        for value in [k.fx, k.fy, k.cx, k.cy] {
            payload.extend_from_slice(&value.to_le_bytes());
        }
    }
    if let Some(ir) = &frame.ir {
        payload.extend_from_slice(&ir.left.width.to_le_bytes());
        payload.extend_from_slice(&ir.left.height.to_le_bytes());
        payload.push(ir.left.channels);
        payload.extend_from_slice(&ir.left.data);
    }
    let mut out = Vec::with_capacity(8 + payload.len());
    out.extend_from_slice(MAGIC);
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    out.extend_from_slice(&payload);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_driver::conformance::{connect_and_run, ConformanceOptions};

    /// The template's reason to exist: the conformance kit passes on it unchanged. Replace the
    /// fake pieces and keep this test green.
    #[tokio::test]
    async fn the_template_passes_the_conformance_kit() {
        let transport = DeviceTransport::Virtual { name: "template".to_string() };
        let report = connect_and_run(&TemplateDriver, &transport, &ConformanceOptions::default()).await;
        assert!(report.is_ok(), "{report}");
        for check in &report.checks {
            assert_ne!(
                check.outcome,
                scancraft_driver::conformance::CheckOutcome::Skipped,
                "{} was skipped: {}",
                check.name,
                check.detail
            );
        }
    }

    /// Phase 3: capabilities are a promise. A mode the template marks `NotImplemented` (Marker)
    /// or does not list (laser lines) must be refused, not started; the declared mode must work.
    #[tokio::test]
    async fn an_unavailable_mode_is_refused_and_the_declared_one_starts() {
        let mut device = TemplateDevice::new(DeviceTransport::Virtual { name: "test".to_string() });
        let marker = ScanConfig { tracking: TrackingMode::Marker, ..ScanConfig::default() };
        assert!(matches!(
            device.start_scan(&marker).await,
            Err(DriverError::InvalidParameter(_))
        ));
        let cross = ScanConfig { light: LightSource::CrossLines, ..ScanConfig::default() };
        assert!(device.start_scan(&cross).await.is_err());
        // The declared Full-field + Feature mode streams and stops.
        let mut frames = device.start_scan(&ScanConfig::default()).await.expect("declared mode starts");
        let frame = tokio::time::timeout(Duration::from_secs(2), frames.recv())
            .await
            .expect("a frame within 2 s")
            .expect("a frame");
        assert!(frame.depth.is_some());
        device.stop_scan().await.expect("stop");
    }

    /// Parameters the fake cannot honour are errors, not silent successes.
    #[tokio::test]
    async fn parameters_it_cannot_honour_are_errors() {
        let mut device = TemplateDevice::new(DeviceTransport::Virtual { name: "test".to_string() });
        assert!(device.set_parameter(DeviceParam::LaserPower(5)).await.is_err());
        assert!(device.set_parameter(DeviceParam::RgbExposure(1000)).await.is_err());
        assert!(device.set_parameter(DeviceParam::TurntableSpeed(1)).await.is_err());
        assert!(device.set_parameter(DeviceParam::DepthExposure(1000)).await.is_ok());
    }

    /// A unit test of the fake frame itself: the depth map is well formed and the box is closer
    /// than the plane, so the pipeline has geometry to track.
    #[test]
    fn the_fake_frame_is_well_formed() {
        let (depth, ir) = render_frame(1);
        assert_eq!((depth.width, depth.height), (WIDTH, HEIGHT));
        assert_eq!(depth.data.len(), (WIDTH * HEIGHT) as usize);
        assert_eq!(ir.data.len(), (WIDTH * HEIGHT) as usize);
        let knob = |x: u32, y: u32| depth.data[(y * WIDTH + x) as usize] as f32 * depth.scale_mm;
        assert!((knob(WIDTH / 2, HEIGHT / 2) - BOX_MM).abs() < 0.5, "box top");
        assert!((knob(2, 2) - PLANE_MM).abs() < 0.5, "plane");
        assert!(depth.intrinsics.is_some());
    }

    /// The recording is a self-describing record the capture pipeline can keep.
    #[test]
    fn a_recorded_frame_starts_with_the_magic_and_length() {
        let (depth, ir) = render_frame(7);
        let mut frame = SensorFrame::new(7, 350);
        frame.depth = Some(depth);
        frame.ir = Some(scancraft_core::IrImages { left: ir, right: None, rectified: true, rig: None });
        let record = encode_record(&frame);
        assert_eq!(&record[..4], MAGIC);
        let length = u32::from_le_bytes(record[4..8].try_into().unwrap()) as usize;
        assert_eq!(record.len(), 8 + length);
    }
}
