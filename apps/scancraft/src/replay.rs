//! A recorded POP 4 marker stream played back as a scanner (development and screenshots):
//! `scancraft --replay <recording.bin> <camparam.yaml>`.
//!
//! The recording is the raw wire stream written by `SCANCRAFT_RECORD_DIR` (or the driver's
//! `marker_record` example) in display type 6 (`DepthIrPairOriIr`). Frames are decoded with the
//! driver's own decoder and marker stream and sent at their recorded pace, so the app sees what
//! a live marker scan would deliver, repeated IR images included.

use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use async_trait::async_trait;
use scancraft_core::{ImuSample, PreviewFrame, SensorFrame};
use scancraft_driver::{DeviceInfo, DeviceParam, DeviceTransport, DriverError, ObjectType, ScanConfig, ScannerCapabilities, ScannerDevice};
use scancraft_driver_revopoint::media::{FrameDecoder, FrameLayout, PacketParser};
use scancraft_driver_revopoint::streams::{MarkerStream, ModeStream};
use scancraft_driver_revopoint::{DeviceCalibration, StereoCalibration};
use tokio::sync::{broadcast, mpsc};

pub struct ReplayDevice {
    info: DeviceInfo,
    capabilities: ScannerCapabilities,
    recording: PathBuf,
    calibration: Arc<DeviceCalibration>,
    streaming: Arc<AtomicBool>,
    paused: Arc<AtomicBool>,
}

impl ReplayDevice {
    pub fn open(recording: PathBuf, camparam: PathBuf) -> Result<Self, String> {
        let yaml = std::fs::read_to_string(&camparam).map_err(|e| format!("{}: {e}", camparam.display()))?;
        let calibration = Arc::new(DeviceCalibration::new(StereoCalibration::parse(&yaml).ok_or_else(|| "camparam.yaml could not be parsed".to_string())?));
        if !recording.exists() {
            return Err(format!("{} not found", recording.display()));
        }
        let name = recording.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        Ok(ReplayDevice {
            info: DeviceInfo {
                vendor: "Revopoint (recording)".into(),
                model: "POP 4 recording".into(),
                serial_number: name.clone(),
                firmware_version: "—".into(),
                active_transport: DeviceTransport::Virtual { name: format!("replay {name}") },
                depth_resolution: (640, 512),
                rgb_resolution: None,
                recommended_distance_range_mm: (250.0, 500.0),
                imu_to_sensor: None,
            },
            capabilities: ScannerCapabilities {
                has_imu: false,
                supports_continuous_scan: true,
                supports_marker_tracking: true,
                supports_feature_tracking: true,
                supported_transports: vec!["Recording".into()],
                modes: scancraft_driver_revopoint::modes::pop4_modes(),
                ..Default::default()
            },
            recording,
            calibration,
            streaming: Arc::new(AtomicBool::new(false)),
            paused: Arc::new(AtomicBool::new(false)),
        })
    }
}

#[async_trait]
impl ScannerDevice for ReplayDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn capabilities(&self) -> &ScannerCapabilities {
        &self.capabilities
    }

    async fn start_preview(&mut self) -> Result<mpsc::Receiver<PreviewFrame>, DriverError> {
        Err(DriverError::Other("a recording has no preview; start a capture to play it".into()))
    }

    async fn stop_preview(&mut self) -> Result<(), DriverError> {
        Ok(())
    }

    async fn start_scan(&mut self, _config: &ScanConfig) -> Result<scancraft_driver::ScanFrames, DriverError> {
        let data = std::fs::read(&self.recording)?;
        let mut stream = MarkerStream::new(ObjectType::General, self.calibration.clone())?;
        let (tx, rx) = mpsc::channel(8);
        let streaming = self.streaming.clone();
        let paused = self.paused.clone();
        streaming.store(true, Ordering::SeqCst);
        std::thread::spawn(move || {
            let mut parser = PacketParser::default();
            parser.push(&data);
            let mut decoder = FrameDecoder::new(FrameLayout::DepthIrPairOriIr, 640, 512);
            let mut index = 0u64;
            let mut last_ts: Option<u64> = None;
            while let Some(packet) = parser.next_packet() {
                if !streaming.load(Ordering::Relaxed) {
                    break;
                }
                let Ok(decoded) = decoder.decode(&packet) else { continue };
                let Some(frame) = stream.to_sensor_frame(decoded, index + 1) else { continue };
                index += 1;
                // The recorded pace (packet timestamps), within sane bounds.
                let wait = last_ts.map_or(66, |prev| frame.timestamp_ms.saturating_sub(prev).clamp(10, 500));
                last_ts = Some(frame.timestamp_ms);
                std::thread::sleep(std::time::Duration::from_millis(wait));
                while paused.load(Ordering::Relaxed) && streaming.load(Ordering::Relaxed) {
                    std::thread::sleep(std::time::Duration::from_millis(50));
                }
                if tx.blocking_send(frame).is_err() {
                    break;
                }
            }
            log::info!("replay finished after {index} frames");
        });
        Ok(rx.into())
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
        self.streaming.store(false, Ordering::SeqCst);
        Ok(())
    }

    fn imu_stream(&mut self) -> Option<broadcast::Receiver<ImuSample>> {
        None
    }

    async fn set_parameter(&mut self, _param: DeviceParam) -> Result<(), DriverError> {
        Ok(())
    }

    async fn disconnect(&mut self) -> Result<(), DriverError> {
        self.streaming.store(false, Ordering::SeqCst);
        Ok(())
    }
}

// ------------------------------------------------------------------ replay of a project's pass

use scancraft_io::capture::{ColorPairing, TrackRow};
use scancraft_slam::Tracker;

/// The decoder's pairing for a logged one (`None`: not logged, pair by the driver's rule).
fn pick_of(logged: ColorPairing) -> Option<scancraft_driver::ColorPick> {
    match logged {
        ColorPairing::Unlogged => None,
        ColorPairing::None => Some(scancraft_driver::ColorPick::NoColor),
        ColorPairing::Frame(ts) => Some(scancraft_driver::ColorPick::Frame(ts)),
    }
}

/// Which frames of a recorded pass a replay processes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReplayFrames {
    /// Exactly the frames the live tracker processed (its `tracking.csv`, matched by device time
    /// stamp): the live run again, to compare poses.
    Logged,
    /// Every recorded frame (what a faster computer, or offline re-processing, would see).
    All,
}

/// Poses of a replay against the live run's tracking log.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PoseComparison {
    /// Frames with a pose in both.
    pub frames: usize,
    pub max_translation_mm: f32,
    pub median_translation_mm: f32,
    pub max_rotation_deg: f32,
    /// Frames whose state (tracking / slow / lost / no geometry) differs.
    pub state_differs: usize,
    /// Frames the replay paired with another colour frame than the live run did (only frames
    /// whose live pairing was logged are compared).
    pub color_differs: usize,
}

/// What a replay of a pass gives.
pub struct PassReplay {
    /// One row per processed frame, as the live tracking log.
    pub rows: Vec<TrackRow>,
    pub tracker: Tracker,
    /// Frames decoded from the recording, and logged frames not found in it.
    pub decoded: usize,
    pub missing: usize,
    /// Against the live tracking log (`None` without one).
    pub comparison: Option<PoseComparison>,
    /// Sessions that ran with the live AI mask on without a recorded `live_mask.bin`: their
    /// replay sees the unmasked depth (background included) and differs from the live poses.
    pub ai_masked_sessions: Vec<usize>,
    /// Colour pairing: frames of sessions with a colour recording that got the live run's colour
    /// frame (logged) and frames paired by the driver's rule because the pass did not log it.
    pub color_logged: usize,
    pub color_by_rule: usize,
    /// Stored frames (`Tracker::keyframes`) the tracker held at the end of each session: the
    /// frames of session `n` are `session_frames[n - 1]..session_frames[n]`.
    pub session_frames: Vec<usize>,
    /// The markers of the run's own marker map, in its own frame (empty without marker tracking).
    pub markers: Vec<crate::project::PassMarker>,
    /// The colour pictures, numbered across the sessions ([`ReplayTuning::keep_pictures`]).
    pub pictures: Vec<scancraft_color::RgbKeyframe>,
    /// Decoded frames that got no row, by reason: `decoded` = rows + these.
    pub skipped: std::collections::BTreeMap<&'static str, usize>,
    /// Sessions whose recording could not be read to its end ([`ReplayTuning::keep_readable`]).
    pub damaged: Vec<(usize, String)>,
    /// The still-background notice in this run: frames held as out of range, the keyframes it
    /// took out of the pass, and the distance the last held frame named. Zero in a run without
    /// the notice (Track Again says so; the live pass told the user in a toast).
    pub still_background_frames: usize,
    pub still_background_discarded: usize,
    pub still_background_distance_mm: Option<f32>,
    /// Sessions with a recorded live mask whose frame numbers cannot be brought together with
    /// the recording (no tracking rows and no mask event): their masks would cut the wrong
    /// frames, so the run offers only Keep Both.
    pub unmappable_mask_sessions: Vec<usize>,
    /// Session and device time (included) up to which this run threw its frames away, because Auto
    /// motion found the turntable there.
    pub auto_switched: Vec<(u32, u64)>,
    /// The motion the last session ended with: Auto resolved as this run decided it.
    pub motion: Option<scancraft_driver::TurntableMode>,
    /// Turntable capture: the capture volume in the pass's own frame, once anchored.
    pub turntable_region: Option<scancraft_pipeline::TurntableRegion>,
    /// Frames decoded, by session (0 without a recording).
    pub session_decoded: Vec<usize>,
    /// The settings each session was decoded with.
    #[cfg(test)]
    pub decoded_with: Vec<ScanConfig>,
    /// The settings, the laser line rule and the Hybrid HD rules (dot fill, movement) each session was tracked with.
    #[cfg(test)]
    pub tracked_with: Vec<(ScanConfig, bool, scancraft_pipeline::hybrid::DotFill, bool)>,
    /// Capture session for each retained picture, in replay order.
    picture_sessions: Vec<u32>,
    /// Tracker configuration the replay ran with, for rebuilding the cloud with
    /// `Tracker::from_keyframes`.
    pub tracker_config: scancraft_slam::TrackerConfig,
    /// Per-row registration gates and successful second-frame relocations for the audit.
    #[cfg(test)]
    registration_audit: Vec<(usize, bool)>,
    #[cfg(test)]
    merged_frames: std::collections::HashSet<(u32, u64)>,
}

/// When the capture was resumed after a pause, by device time and each once: the live run told the
/// tracker so before the next frame (`Tracker::note_pause`). The events have the time of the capture,
/// as the logged frames (`logged`, by device time) have in `arrived`. The first of those after a
/// resume tells its device time, which lies after the last one before it.
fn resumes(events: &[scancraft_io::capture::CaptureEvent], logged: &[u64], arrived: &[u64]) -> std::collections::VecDeque<u64> {
    let mut times: Vec<u64> = events
        .iter()
        .filter(|e| e.what == "resumed")
        .filter_map(|e| {
            let next = arrived.partition_point(|&t| t < e.t_ms);
            // Before the first frame there was nothing to pause.
            let before = next.checked_sub(1)?;
            Some(match logged.get(next) {
                Some(&after) => after.saturating_sub(arrived[next] - e.t_ms).max(logged[before] + 1).min(after),
                None => logged[before] + (e.t_ms - arrived[before]).max(1),
            })
        })
        .collect();
    times.sort_unstable();
    times.into()
}

/// A recording's file, relative to the pass folder or absolute.
fn raw_file(pass_dir: &std::path::Path, name: &str) -> PathBuf {
    let p = std::path::Path::new(name);
    if p.is_absolute() {
        p.to_path_buf()
    } else {
        pass_dir.join(p)
    }
}

/// `len` bytes of the recording `path` from `offset` (file bytes, as the capture record gives
/// them), as the plain stream of records: a compressed recording is decoded, an old plain one
/// read as it is (`scancraft_driver::recording::open_span`).
fn segment_reader(path: &std::path::Path, offset: u64, len: u64) -> Result<Box<dyn std::io::Read>, String> {
    let r = scancraft_driver::recording::open_span(path, offset, len).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(r)
}

/// The device times of a session's recorded frames, read without decoding the pictures: the
/// stamp in every record's header (the simulator) or the in-band header of every packet (the
/// POP 4, which reads only the JPEG trailer or the first bytes of a QuickLZ block). `None` when
/// the session was not recorded, its format is unknown, or the times cannot be read — the replay
/// then treats every stretch between two anchors as uncertain rather than guessing.
fn recorded_frame_times_of(record: &scancraft_io::capture::CaptureRecord, spans: &[(Span, Span)], seg: usize) -> Option<Vec<u64>> {
    let (path, start, end) = spans.get(seg)?.0.as_ref()?;
    let s = record.captures.get(seg);
    let format = s.and_then(|s| s.stream.get("format")).and_then(|f| f.as_str()).unwrap_or(scancraft_driver_revopoint::offline::STREAM_FORMAT);
    let reader = segment_reader(path, *start, end - start).ok()?;
    match format {
        scancraft_driver::mock::MOCK_STREAM_FORMAT => {
            let (bytes, _) = read_all(reader, false).ok()?;
            scancraft_driver::mock::recorded_frame_times(&bytes).ok()
        }
        scancraft_driver_revopoint::offline::STREAM_FORMAT => scancraft_driver_revopoint::offline::recorded_frame_times(reader).ok(),
        _ => None,
    }
}

/// The whole stream; with `keep`, the readable part of a damaged one and what is wrong with it.
fn read_all(mut r: Box<dyn std::io::Read>, keep: bool) -> Result<(Vec<u8>, Option<String>), String> {
    let mut v = Vec::new();
    match r.read_to_end(&mut v) {
        Ok(_) => Ok((v, None)),
        Err(e) if keep => Ok((v, Some(e.to_string()))),
        Err(e) => Err(e.to_string()),
    }
}

/// Keeps why reading failed: the scanner's decoder takes a damaged colour recording for its end.
struct Noted {
    inner: Box<dyn std::io::Read>,
    why: std::rc::Rc<std::cell::RefCell<Option<String>>>,
}

impl std::io::Read for Noted {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        self.inner.read(buf).inspect_err(|e| *self.why.borrow_mut() = Some(e.to_string()))
    }
}

/// Counts the bytes read, for a progress display.
struct Counted {
    inner: Box<dyn std::io::Read>,
    bytes: std::rc::Rc<std::cell::Cell<u64>>,
}

impl std::io::Read for Counted {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        let n = self.inner.read(buf)?;
        self.bytes.set(self.bytes.get() + n as u64);
        Ok(n)
    }
}

/// Why a frame was left out: the live AI mask had no object then.
const HELD_BY_MASK: &str = "held by the object mask";

/// Why a frame was left out: the AI did not find the object to track in its picture.
pub const OBJECT_NOT_FOUND: &str = "the object was not found in the picture";

/// A run ended by [`FrameAction::Stop`]: never a result.
pub const CANCELLED: &str = "cancelled";

/// A recorded frame the replay is about to look at ([`ReplayTuning::frame`]).
#[derive(Debug, Clone, Copy)]
pub struct ReplayFrame {
    pub segment: usize,
    pub device_ms: u64,
    /// How much of all recordings has been read, 0..1; never goes back.
    pub done: f32,
}

/// What to do with a recorded frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameAction {
    Process,
    /// Follow the scanner, fuse nothing (as the live near hold).
    Hold,
    /// Leave the frame out, for this reason.
    Skip(&'static str),
    /// End the run with [`CANCELLED`].
    Stop,
}

/// One capture session's part of a raw recording: file, first byte, end.
pub(crate) type Span = Option<(PathBuf, u64, u64)>;

/// Where each capture session's data lies in the raw recordings of a pass: (main, colour) per
/// session, `None` for a stream the session did not record. A session's data starts at its
/// offset and ends after the bytes it wrote (or, when that is not known, at the next session
/// recorded into the same file, else at the end of the file). Sessions that recorded nothing
/// take no part, whatever their offset says.
pub(crate) fn session_spans(record: &scancraft_io::capture::CaptureRecord, pass_dir: &std::path::Path) -> Vec<(Span, Span)> {
    use scancraft_io::capture::CaptureSegment;
    let n = record.captures.len().max(1);
    let fallback = CaptureSegment::default();
    let seg = |i: usize| record.captures.get(i).unwrap_or(&fallback);
    let spans = |rgb: bool| -> Vec<Span> {
        let base = if rgb { &record.raw_rgb } else { &record.raw_main };
        // Records of the first version say whether a session recorded only through its counters;
        // older recordings (SCANCRAFT_RECORD_DIR) not even that: then the whole file is session 0.
        let explicit = record.captures.iter().any(|c| c.recorded.is_some());
        let recorded: Vec<bool> = (0..n)
            .map(|i| {
                let c = seg(i);
                match (rgb, explicit) {
                    (false, true) => c.recorded.unwrap_or(false),
                    (true, true) => c.rgb_recorded.unwrap_or(false),
                    (false, false) => !c.recording.is_null(),
                    (true, false) => !c.rgb_recording.is_null(),
                }
            })
            .collect();
        let legacy_whole = !recorded.iter().any(|r| *r) && base.is_some();
        let file = |i: usize| -> Option<PathBuf> {
            let c = seg(i);
            let own = if rgb { &c.raw_rgb_file } else { &c.raw_file };
            own.as_ref().or(base.as_ref()).map(|name| raw_file(pass_dir, name))
        };
        (0..n)
            .map(|i| {
                if !(recorded[i] || (legacy_whole && i == 0)) {
                    return None;
                }
                let path = file(i).filter(|p| p.is_file())?;
                let len = std::fs::metadata(&path).map(|m| m.len()).unwrap_or(0);
                let c = seg(i);
                let start = if rgb { c.raw_rgb_offset } else { c.raw_offset };
                let stats = if rgb { &c.rgb_recording } else { &c.recording };
                let written = stats.get("bytes_written").and_then(|b| b.as_u64()).filter(|_| stats.get("finished").and_then(|f| f.as_bool()) == Some(true));
                let next = (i + 1..n).filter(|&j| recorded[j] && file(j).as_ref() == Some(&path)).map(|j| if rgb { seg(j).raw_rgb_offset } else { seg(j).raw_offset }).find(|&o| o > start);
                let end = match (written, next) {
                    (Some(w), _) => start + w,
                    (None, Some(o)) => o,
                    (None, None) => len,
                }
                .min(len);
                (end > start).then_some((path, start, end))
            })
            .collect()
    };
    let (main, rgb) = (spans(false), spans(true));
    main.into_iter().zip(rgb).collect()
}

/// Whether a session tracked its Cross Lines dots over their whole range
/// ([`scancraft_pipeline::PipelineOptions::wide_dots`]); a session from before the rule has no entry
/// and did not.
pub(crate) fn session_wide_dots(segment: Option<&scancraft_io::capture::CaptureSegment>) -> bool {
    segment.and_then(|s| s.settings.get("wide_dots")).and_then(serde_json::Value::as_bool).unwrap_or(false)
}

/// Whether a session left out what stood still around the part
/// ([`scancraft_pipeline::PipelineOptions::leave_out_still`]); a session from before the rule has no entry
/// and did not.
pub(crate) fn session_leave_out_still(segment: Option<&scancraft_io::capture::CaptureSegment>) -> bool {
    segment.and_then(|s| s.settings.get("leave_out_still")).and_then(serde_json::Value::as_bool).unwrap_or(false)
}

/// Takes out the current session's pictures whose poses the still-background notice took back: all
/// of them when nothing of the pass was left and its world frame started over. `pictures_before` is
/// the first picture of the session; earlier sessions can reuse the same device frame keys.
fn drop_pictures(
    pipeline: &mut scancraft_pipeline::PassPipeline,
    pictures: &mut Vec<scancraft_color::RgbKeyframe>,
    sessions: &mut Vec<u32>,
    pictures_before: usize,
) {
    let voided = pipeline.take_still_background_rgb_voided();
    let dropped = pipeline.take_still_background_pictures();
    retain_current_session_pictures(pictures, sessions, pictures_before, voided, &dropped);
}

fn retain_current_session_pictures(
    pictures: &mut Vec<scancraft_color::RgbKeyframe>,
    sessions: &mut Vec<u32>,
    pictures_before: usize,
    voided: bool,
    dropped: &[(u64, u64)],
) {
    if !voided && dropped.is_empty() {
        return;
    }
    let keep: Vec<bool> = pictures
        .iter()
        .enumerate()
        .map(|(i, p)| i < pictures_before || (!voided && !dropped.contains(&(p.timestamp_ms, p.depth_frame_index))))
        .collect();
    let mut kept = keep.iter();
    pictures.retain(|_| *kept.next().unwrap());
    let mut kept = keep.iter();
    sessions.retain(|_| *kept.next().unwrap());
    for (i, p) in pictures.iter_mut().enumerate() {
        p.id = i as _;
    }
}

/// Whether a session ran the still-background notice
/// ([`scancraft_pipeline::PipelineOptions::still_background`]); a session from before the rule has
/// no entry and did not.
pub(crate) fn session_still_background(segment: Option<&scancraft_io::capture::CaptureSegment>) -> bool {
    segment.and_then(|s| s.settings.get("still_background")).and_then(serde_json::Value::as_bool).unwrap_or(false)
}

/// Whether a session kept what its place is found on and, if it continued the pass, found it there
/// ([`scancraft_pipeline::PipelineOptions::dot_place`]); a session from before the rule has no entry and
/// did not.
pub(crate) fn session_dot_place(segment: Option<&scancraft_io::capture::CaptureSegment>) -> bool {
    segment.and_then(|s| s.settings.get("dot_place")).and_then(serde_json::Value::as_bool).unwrap_or(false)
}

/// Whether a turntable session checked the support it found against the pass
/// ([`scancraft_pipeline::turntable::TurntableConfig::trust_any_support`]); one from before the check
/// has no entry and took any.
pub(crate) fn session_support_check(segment: Option<&scancraft_io::capture::CaptureSegment>) -> bool {
    segment.and_then(|s| s.settings.get("support_check")).and_then(serde_json::Value::as_bool).unwrap_or(false)
}

/// Whether a recorded session ran the marker detector's line-piece rules: its session settings say
/// (`marker_line_pieces.enabled`, `scancraft_pipeline::marker_line_pieces_record`); a session
/// recorded before the rules has no key and replays without them, so its recorded poses are
/// reproduced. The pipeline then applies `SCANCRAFT_MARKER_LINE_PIECES` over this.
pub(crate) fn session_line_pieces(segment: Option<&scancraft_io::capture::CaptureSegment>) -> bool {
    segment.is_some_and(|s| scancraft_pipeline::marker_line_pieces_recorded(&s.settings))
}

/// Whether a recorded Hybrid HD session followed the scanner's movement
/// (`scancraft_pipeline::PipelineOptions::hybrid_movement`); one from before that did not.
pub(crate) fn session_hybrid_movement(segment: Option<&scancraft_io::capture::CaptureSegment>) -> bool {
    segment.and_then(|s| s.settings.get("hybrid_movement")).and_then(serde_json::Value::as_bool).unwrap_or(false)
}

/// The colour-geometry options a replayed session runs with: its record's
/// `colour_geometry_version` mapped back (`scancraft_pipeline::ColourGeometryOptions::for_capture_version`).
/// A session without the field was captured before the versions existed: version 0, off, so it
/// replays bit-identically. An unknown version fails the replay rather than silently running
/// different rules.
pub(crate) fn session_colour_geometry(
    segment: Option<&scancraft_io::capture::CaptureSegment>,
) -> Result<scancraft_pipeline::ColourGeometryOptions, String> {
    let version = segment.and_then(|s| s.settings.get("colour_geometry_version")).and_then(serde_json::Value::as_u64);
    match version {
        None => Ok(scancraft_pipeline::ColourGeometryOptions::off()),
        Some(v) => scancraft_pipeline::ColourGeometryOptions::for_capture_version(v as u8),
    }
}

/// Whether the recorded pass fused its frames into one layer
/// ([`crate::project::PassMeta::one_layer_fusion`]): its first session says; a pass keeps the rule
/// it was started with. A record without the entry was captured before the rule.
pub(crate) fn recorded_one_layer(record: &scancraft_io::capture::CaptureRecord) -> bool {
    let first = record.captures.first().map_or(&record.settings, |s| &s.settings);
    first.get("one_layer_fusion").and_then(serde_json::Value::as_bool).unwrap_or(false)
}

/// Where a replayed session's laser planes come from: the ones the live session started with
/// (kept with the pass's calibration files), else calibrated online like the live run did. Never
/// the plane cache of the computer replaying, which may hold other planes or none. A dot-tracked
/// session (Feature / Color on Cross Lines) under today's rules never calibrates on its own: when
/// its record names no planes it had none and fused no lines, so the replay gives none either
/// ([`LaserPlanesChoice::NoPlanes`], review F1 2026-12-27).
pub(crate) fn laser_choice(segment: Option<&scancraft_io::capture::CaptureSegment>, calibration: &[(String, Vec<u8>)], config: &ScanConfig) -> scancraft_pipeline::LaserPlanesChoice {
    let file = segment.and_then(|s| s.laser_planes.get("file")).and_then(|f| f.as_str());
    match file.and_then(|f| calibration.iter().find(|(n, _)| n == f)).and_then(|(_, b)| serde_json::from_slice(b).ok()) {
        Some(planes) => scancraft_pipeline::LaserPlanesChoice::Given(planes),
        None => {
            let origin = segment.and_then(|s| s.laser_planes.get("origin")).and_then(|o| o.as_str());
            let dot_tracked = config.light == scancraft_driver::LightSource::CrossLines
                && matches!(config.tracking, scancraft_driver::TrackingMode::Feature | scancraft_driver::TrackingMode::Color);
            match origin {
                // An older record that says the session calibrated online replays that way.
                Some("online") => scancraft_pipeline::LaserPlanesChoice::Online,
                _ if dot_tracked => scancraft_pipeline::LaserPlanesChoice::NoPlanes,
                _ => scancraft_pipeline::LaserPlanesChoice::Online,
            }
        }
    }
}

/// Replays pass `id` of the project folder `dir` from its raw recording: the recorded frames are
/// decoded with the pass's calibration files and scan settings (`capture.json`) and run through
/// the pass's tracker as live: one tracker for the pass, a fresh pipeline per capture session
/// with that session's settings (a continued pass starts a new one live too). See
/// `docs/HANDOFF.md` ("Replaying a pass").
pub fn replay_pass(dir: &std::path::Path, id: u32, which: ReplayFrames) -> Result<PassReplay, String> {
    replay_pass_tuned(dir, id, which, &ReplayTuning::default())
}

/// Changes a measurement makes to what a replay would otherwise use (see [`replay_pass_tuned`]).
#[derive(Default)]
pub struct ReplayTuning<'a> {
    #[cfg(test)]
    pub force_no_support: bool,
    /// Applied to the tracker's settings before the first frame.
    pub tracker: Option<&'a dyn Fn(&mut scancraft_slam::TrackerConfig)>,
    /// Applied to each session's pipeline options before the pipeline is made.
    pub pipeline: Option<&'a dyn Fn(&mut scancraft_pipeline::PipelineOptions)>,
    /// Called with each session's pipeline once it is made (e.g. to keep its marker map handles,
    /// as the app does for a marker map capture).
    pub pipeline_made: Option<&'a dyn Fn(&scancraft_pipeline::PassPipeline)>,
    /// Writes a `colour_diag.csv` (one row per processed frame: the colour proposal, its accept
    /// event, the accepted fit's start and the final pose) to this path.
    pub colour_diag: Option<&'a std::path::Path>,
    /// Overrides the colour-geometry options every session replays with (`--colour-geometry`);
    /// `None` replays each session with the options its recorded `colour_geometry_version` maps
    /// to (a record without the field: off).
    pub colour_geometry: Option<scancraft_pipeline::ColourGeometryOptions>,
    /// Whether the frames are fused into one layer; `None`: as the recorded pass was (the first
    /// session's `one_layer_fusion`; a record without it: no).
    pub one_layer: Option<bool>,
    /// Changes the scan settings the tracker and the pipelines run with. The recording is still
    /// decoded with the recorded ones: they pick the byte layout.
    pub config: Option<&'a dyn Fn(&mut ScanConfig)>,
    /// The depth window of every session, instead of the recorded ones.
    pub window: Option<(f32, f32)>,
    /// With `window`: which of near and far replaces each session's recorded limit (both `false`:
    /// both do, the plain meaning of `window`). The other limit keeps the session's recorded value.
    pub window_moved: (bool, bool),
    /// A continued session locates against the markers this run's previous session ended with, not
    /// the recorded seed, which is in the live run's frame.
    pub own_seeds: bool,
    /// An Auto capture that became a turntable one runs as that from its first frame.
    pub settled_motion: bool,
    /// Asked for every decoded frame before anything is done with it.
    pub frame: Option<&'a dyn Fn(ReplayFrame) -> FrameAction>,
    /// Fill [`PassReplay::pictures`].
    pub keep_pictures: bool,
    /// Keep what was tracked before a damaged part of a recording ([`PassReplay::damaged`]).
    pub keep_readable: bool,
    /// Pair every frame with its colour picture by the driver's rule, not as the live run did.
    pub pair_by_rule: bool,
    /// Live AI mask: a frame between two that were not fused is not fused either.
    pub fill_gates: bool,
    /// Track only this object, cut out of every frame ([`scancraft_pipeline::PassPipeline::process_object`]);
    /// a recorded live mask then plays no part.
    pub object: Option<&'a crate::object_masks::ObjectMasks>,
}

/// One `colour_diag.csv` row (see [`ReplayTuning::colour_diag`]).
#[allow(clippy::too_many_arguments)]
fn colour_diag_row(
    frame: u64,
    device_ms: u64,
    turntable: Option<scancraft_pipeline::TurntableState>,
    rec: Option<scancraft_pipeline::color::ColourFrameRecord>,
    fit: scancraft_slam::FitDiag,
    pose: scancraft_core::Transform,
    state: &str,
) -> String {
    let nan4 = [f32::NAN; 4];
    let nan3 = [f32::NAN; 3];
    let (cq, ct) = rec.and_then(|r| r.pose).map_or((nan4, nan3), |p| (p.rotation.to_array(), p.translation.to_array()));
    let (kind, withheld, inliers, depth_inliers, rms_px, accept, dev_deg, dev_mm) = rec.map_or(
        (String::new(), false, 0, 0, f32::NAN, String::new(), f32::NAN, f32::NAN),
        |r| (r.kind.map_or(String::new(), |k| format!("{k:?}")), r.withheld, r.inliers, r.depth_inliers, r.rms_px, format!("{:?}", r.accept.kind), r.accept.dev_deg, r.accept.dev_mm),
    );
    let (f_in, f_lim, f_ratio, f_rmse, f_conf, f_passed) = fit.fixed_fit.map_or((0, 0, f32::NAN, f32::NAN, f32::NAN, false), |f| (f.inliers, f.limit, f.ratio, f.rmse_mm, f.conflict, f.passed));
    // Stage S4 joint-fit diagnostics, appended after `state` so every existing column keeps its
    // index: the best joint fit's colour support and RMS, the Hessian weakness ratios, whether it
    // contradicts a strong colour pose, and what the frame's evidence said (`Decided`: may be
    // fused, `Followed`: tracked but not fused, `Dropped`; empty without the joint fit). Last, how
    // well the surface alone holds that fit (`Tracker::shape_holds`).
    let (j_support, j_rms, j_weak, j_spin) = fit.joint.map_or((0, f32::NAN, f32::NAN, f32::NAN), |j| (j.colour_support, j.colour_rms_px, j.weak_ratio, j.spin_dir_info_share));
    let q = pose.rotation.to_array();
    let t = pose.translation.to_array();
    format!(
        "{frame},{device_ms},{turntable},{:.6},{:.6},{:.6},{:.6},{:.4},{:.4},{:.4},{kind},{withheld},{inliers},{depth_inliers},{rms_px:.4},{accept},{dev_deg:.4},{dev_mm:.4},{},{f_in},{f_lim},{f_ratio:.4},{f_rmse:.4},{f_conf:.4},{f_passed},{:.4},{:.4},{:.6},{:.6},{:.6},{:.6},{:.4},{:.4},{:.4},{state},{j_support},{j_rms:.4},{j_weak:.6},{j_spin:.4},{},{verdict},{:.5}",
        cq[0], cq[1], cq[2], cq[3], ct[0], ct[1], ct[2],
        fit.start.unwrap_or(""),
        fit.colour_diff_deg.unwrap_or(f32::NAN),
        fit.colour_diff_mm.unwrap_or(f32::NAN),
        q[0], q[1], q[2], q[3], t[0], t[1], t[2],
        fit.colour_disagreed,
        fit.surface_hold.unwrap_or(f32::NAN),
        verdict = fit.verdict.map_or(String::new(), |v| format!("{v:?}")),
        turntable = turntable.map_or(String::new(), |t| format!("{t:?}")),
    )
}

/// The `colour_diag.csv` header (see [`colour_diag_row`]).
const COLOUR_DIAG_HEADER: &str = "frame,device_ms,turntable_state,colour_qx,colour_qy,colour_qz,colour_qw,colour_tx,colour_ty,colour_tz,kind,withheld,inliers,depth_inliers,rms_px,accept_kind,dev_deg,dev_mm,fit_start,fixed_inliers,fixed_limit,fixed_ratio,fixed_rmse_mm,fixed_conflict,fixed_passed,colour_diff_deg,colour_diff_mm,final_qx,final_qy,final_qz,final_qw,final_tx,final_ty,final_tz,state,joint_colour_support,joint_colour_rms_px,joint_weak_ratio,joint_spin_dir_info_share,colour_disagreed,joint_verdict,surface_hold";

/// The window a session recorded at `recorded` runs with: the `moved` limits (near, far) of `window`,
/// the others its own. With neither moved, all of `window`.
pub fn window_for(window: Option<(f32, f32)>, (moved_near, moved_far): (bool, bool), recorded: (f32, f32)) -> (f32, f32) {
    let Some((near, far)) = window else { return recorded };
    let both = !moved_near && !moved_far;
    (if moved_near || both { near } else { recorded.0 }, if moved_far || both { far } else { recorded.1 })
}

/// Zero-based logged row ranges as start+count, separated by commas.
#[cfg(test)]
fn replay_gaps(spec: &str) -> Result<Vec<std::ops::Range<usize>>, String> {
    let parse = |s: &str| s.parse::<usize>().map_err(|_| format!("invalid replay gap: {s}"));
    spec.split(',').filter(|s| !s.is_empty()).map(|range| {
        let (start, count) = range.split_once('+').ok_or("expected start+count")?;
        let start = parse(start)?;
        Ok(start..start.checked_add(parse(count)?).ok_or("replay gap overflow")?)
    }).collect()
}

#[test]
fn replay_gap_ranges_preserve_the_first_returned_frame() {
    let gaps = replay_gaps("2+1,5+5").unwrap();
    let kept: Vec<_> = (0..12).filter(|k| !gaps.iter().any(|g| g.contains(k))).collect();
    assert_eq!(kept, [0, 1, 3, 4, 10, 11]);
    assert!(replay_gaps("5").is_err());
    assert!(replay_gaps("").unwrap().is_empty());
}

/// [`replay_pass`] with changed settings: for measurements of other settings on a recording
/// (e.g. the Full-field HD + Marker timing and fusion rules), never for the app's own replays.
pub fn replay_pass_tuned(dir: &std::path::Path, id: u32, which: ReplayFrames, tuning: &ReplayTuning) -> Result<PassReplay, String> {
    let log = crate::capture::read(dir, id).ok_or_else(|| format!("pass {id} has no capture record (pass-{id}/capture.json)"))?;
    let pass_dir = dir.join(scancraft_io::project::pass_dir(id));
    let marker_map = scancraft_markers::StoredMarkerMap::load(&dir.join(crate::project::marker_map_path(id))).ok().map(|m| m.map);
    replay_log(&log, &pass_dir, id, marker_map.as_ref(), which, tuning)
}

//
// A gate names only a live frame number, and a frame without a tracking row or a mask event
// (held, track-only) has no device time of its own in the log. The map between live numbers
// and device times is built from the pairs both sides name (tracking rows and mask events)
// and, between two such pairs, by COUNTING the recorded frames: when their number fills the
// gap exactly, the n-th recorded frame after a pair is the n-th live number after it. Where
// the counts do not agree (records dropped by a slow disk, frames replaced before they got a
// number) nothing is certain: the stretch is remembered as uncertain and no gate is guessed
// onto its frames. Adding a frame count to milliseconds, or interpolating between uneven
// distances, would place gates on the wrong frames (this scanner sends pairs 56 ms and
// 255 ms apart).
/// Live frame number ↔ device time of one session.
struct LiveFrameMap {
    /// Live frame number → device time (anchors: tracking rows and mask events).
    by_live: std::collections::HashMap<u64, u64>,
    /// Device time → live frame number (the same anchors, the other way).
    by_device: std::collections::HashMap<u64, u64>,
    /// Live numbers placed by counting, with their device times (both ways).
    counted_live: std::collections::HashMap<u64, u64>,
    counted_device: std::collections::HashMap<u64, u64>,
    /// Stretches whose recorded frames could not be counted onto live numbers:
    /// (first device ms, last device ms, first live number, last live number), all included.
    uncertain: Vec<(u64, u64, u64, u64)>,
    /// Two anchors disagree (one live number with two device times, or the device times do
    /// not rise with the live numbers): no counting is safe.
    contradictory: bool,
    /// The recorded frames' device times as `count` read them (None: unread or not rising):
    /// for estimating a frame distance — a mask's age — where live numbers are unknown.
    times: Option<Vec<u64>>,
}
impl LiveFrameMap {
    fn of(log: &crate::capture::CaptureLog, segment: usize) -> Self {
        let mut m = LiveFrameMap {
            by_live: Default::default(),
            by_device: Default::default(),
            counted_live: Default::default(),
            counted_device: Default::default(),
            uncertain: Vec::new(),
            contradictory: false,
            times: None,
        };
        let anchor = |m: &mut Self, live: u64, ms: u64| {
            if m.by_live.get(&live).is_some_and(|&old| old != ms) || m.by_device.get(&ms).is_some_and(|&old| old != live) {
                m.contradictory = true;
            }
            m.by_live.insert(live, ms);
            m.by_device.insert(ms, live);
        };
        for r in log.rows.iter().filter(|r| r.segment as usize == segment) {
            anchor(&mut m, r.frame, r.device_ms);
        }
        for ev in &log.live_masks {
            if let scancraft_io::live_mask::LiveMaskEvent::Mask { segment: seg, device_index, timestamp_ms, .. } = ev {
                if *seg as usize == segment {
                    anchor(&mut m, *device_index, *timestamp_ms);
                }
            }
        }
        m
    }

    /// The device time of a live frame number: an anchor's or a counted one. `None` inside an
    /// uncertain stretch — a gate there is never placed by guessing a time.
    fn device_of(&self, live: u64) -> Option<u64> {
        self.by_live.get(&live).copied().or_else(|| self.counted_live.get(&live).copied())
    }

    /// The live frame number of a recorded frame (for the pose and depth history, which the
    /// live worker keys by its own frame number).
    fn live_of(&self, device_ms: u64) -> Option<u64> {
        self.by_device.get(&device_ms).copied().or_else(|| self.counted_device.get(&device_ms).copied())
    }

    /// The live-number range of the uncertain stretch a device time falls in, if any.
    fn uncertain_lives_at(&self, ms: u64) -> Option<(u64, u64)> {
        self.uncertain.iter().find(|&&(lo, hi, _, _)| ms >= lo && ms <= hi).map(|&(_, _, l0, l1)| (l0, l1))
    }

    /// Recorded frames after `after_ms` up to and including `up_to_ms`: the best estimate of
    /// their frame distance where live numbers are unknown (exact while no record was dropped).
    fn recorded_between(&self, after_ms: u64, up_to_ms: u64) -> Option<u64> {
        let t = self.times.as_deref()?;
        let a = t.partition_point(|&x| x <= after_ms);
        let b = t.partition_point(|&x| x <= up_to_ms);
        Some(b.saturating_sub(a) as u64)
    }

    /// Whether the map has anchors to count from at all.
    fn complete(&self) -> bool {
        !self.by_live.is_empty()
    }

    /// Counts the recorded frame times onto the live numbers between the anchors. `times` are
    /// the device times of every recorded frame of the session in recording order (`None`:
    /// they could not be read); `gate_live` the live numbers the session's gates name, which
    /// bound the two ends of the recording. Where the counts agree, every live number of the
    /// stretch is placed exactly; where they do not, the stretch is remembered as uncertain.
    /// Every numbered frame was recorded and keeps its order, so equal counts mean the
    /// recorded frames of a stretch are exactly its live numbers, in order.
    fn count(&mut self, times: Option<&[u64]>, gate_live: &[u64]) {
        // Kept for `recorded_between` (a mask's age where live numbers are unknown): the raw
        // times, while they rise (partition_point needs them sorted).
        self.times = times.filter(|t| t.windows(2).all(|w| w[1] >= w[0])).map(<[u64]>::to_vec);
        let mut anchors: Vec<(u64, u64)> = self.by_live.iter().map(|(&live, &ms)| (ms, live)).collect();
        anchors.sort_unstable();
        if anchors.is_empty() {
            return;
        }
        // Counting is safe only when the anchors agree with a rising clock. Otherwise every
        // stretch stays uncertain (an empty `times` makes every count disagree; a stretch
        // with no live numbers between its anchors has nothing to place either way).
        let safe = !self.contradictory
            && anchors.windows(2).all(|w| w[1].0 > w[0].0 && w[1].1 > w[0].1)
            && times.is_none_or(|t| t.windows(2).all(|w| w[1] >= w[0]));
        let times: &[u64] = if safe { times.unwrap_or(&[]) } else { &[] };
        let (first_ms, first_live) = anchors[0];
        let (last_ms, last_live) = anchors[anchors.len() - 1];
        let lo = gate_live.iter().min().copied().unwrap_or(first_live).min(first_live);
        let hi = gate_live.iter().max().copied().unwrap_or(last_live).max(last_live);
        let place = |m: &mut Self, live: u64, ms: u64| {
            m.counted_live.insert(live, ms);
            m.counted_device.insert(ms, live);
        };
        // Before the first anchor: the recorded frames before it must be exactly the live
        // numbers from the first known one on.
        if lo < first_live {
            let c = times.partition_point(|&t| t < first_ms);
            if c as u64 == first_live - lo {
                for i in 0..c {
                    place(self, lo + i as u64, times[i]);
                }
            } else {
                self.uncertain.push((0, first_ms.saturating_sub(1), lo, first_live - 1));
            }
        }
        // Between each pair of anchors.
        for w in anchors.windows(2) {
            let ((ms0, l0), (ms1, l1)) = (w[0], w[1]);
            if l1 <= l0 + 1 {
                // No live numbers between them: nothing to place, and any recorded frames
                // there were never processed live (filled in as before).
                continue;
            }
            let a = times.partition_point(|&t| t <= ms0);
            let b = times.partition_point(|&t| t < ms1);
            if (b - a) as u64 == l1 - l0 - 1 {
                for i in a..b {
                    place(self, l0 + 1 + (i - a) as u64, times[i]);
                }
            } else {
                self.uncertain.push((ms0.saturating_add(1), ms1.saturating_sub(1), l0 + 1, l1 - 1));
            }
        }
        // After the last anchor.
        if hi > last_live {
            let a = times.partition_point(|&t| t <= last_ms);
            if (times.len() - a) as u64 == hi - last_live {
                for i in a..times.len() {
                    place(self, last_live + 1 + (i - a) as u64, times[i]);
                }
            } else {
                self.uncertain.push((last_ms.saturating_add(1), u64::MAX, last_live + 1, hi));
            }
        }
    }
}

/// [`replay_pass_tuned`] with the capture log in hand (a pass of an open project, saved or not),
/// the folder its recordings are in and the stored marker map it was tracked against.
pub(crate) fn replay_log(
    log: &crate::capture::CaptureLog,
    pass_dir: &std::path::Path,
    id: u32,
    marker_map: Option<&scancraft_markers::MarkerMap>,
    which: ReplayFrames,
    tuning: &ReplayTuning,
) -> Result<PassReplay, String> {
    #[cfg(test)]
    let gaps = replay_gaps(&std::env::var("SCANCRAFT_REPLAY_GAPS").unwrap_or_default())?;
    let record = &log.record;
    let spans = session_spans(record, pass_dir);
    if spans.iter().all(|(m, _)| m.is_none()) {
        return Err(match &record.raw_source {
            Some(source) => format!("pass {id} has no raw recording here: it was added from {source}, replay it there"),
            None => format!("pass {id} has no raw recording"),
        });
    }
    let device: Option<DeviceInfo> = serde_json::from_value(record.device.clone()).ok();
    let window = |settings: &serde_json::Value| {
        let get = |k: &str, d: f64| settings.get(k).and_then(|v| v.as_f64()).unwrap_or(d) as f32;
        (get("min_mm", 150.0), get("max_mm", 450.0))
    };
    let first_config: ScanConfig = serde_json::from_value(record.scan_config.clone()).map_err(|e| format!("the scan settings of pass {id}: {e}"))?;
    let mut run_config = first_config.clone();
    if let Some(change) = tuning.config {
        change(&mut run_config);
    }
    // One tracker for the pass, so the rule its first session started it with.
    let one_layer = tuning.one_layer.unwrap_or_else(|| recorded_one_layer(record));
    let mut tracker_settings = crate::project::tracker_config(&run_config, device.as_ref(), true, one_layer);
    if let Some(tune) = tuning.tracker {
        tune(&mut tracker_settings);
    }
    let tracker_config = tracker_settings.clone();
    let mut tracker = Tracker::with_config(tracker_settings);
    tracker.report_fusion_frames(true);
    #[cfg(test)]
    tracker.test_colour_recovery(std::env::var("SCANCRAFT_TEST_COLOR_RECOVERY").as_deref() == Ok("1"));
    #[cfg(test)]
    let mut registration_audit = Vec::new();
    #[cfg(test)]
    let mut merged_frames = std::collections::HashSet::new();
    let mut rows: Vec<TrackRow> = Vec::new();
    let (mut decoded, mut missing) = (0usize, 0usize);
    let (mut color_logged, mut color_by_rule) = (0usize, 0usize);
    let mut skipped: std::collections::BTreeMap<&'static str, usize> = std::collections::BTreeMap::new();
    let mut damaged: Vec<(usize, String)> = Vec::new();
    let mut auto_switched: Vec<(u32, u64)> = Vec::new();
    let (mut still_background_frames, mut still_background_discarded) = (0usize, 0usize);
    let mut still_background_distance_mm = None;
    let mut motion = None;
    let mut session_decoded = vec![0usize; spans.len()];
    #[cfg(test)]
    let (mut decoded_with, mut tracked_with) = (Vec::new(), Vec::new());
    let mut pictures: Vec<scancraft_color::RgbKeyframe> = Vec::new();
    let mut markers: Vec<crate::project::PassMarker> = Vec::new();
    // For the progress: the bytes of every session's recording, read so far.
    let total_bytes: u64 = spans.iter().filter_map(|(m, _)| m.as_ref()).map(|(_, a, b)| b - a).sum();
    let mut bytes_before = 0u64;
    let mut done = 0.0f32;

    // Optional per-session recorded live masks from `pass-<id>/live_mask.bin`. The events are
    // read in the order they were recorded: a mask is found by its number (two masks may answer
    // the same device frame), a gate names the mask it used and what the tracker saw.
    struct ReplaySessionMasks {
        masks: std::collections::HashMap<u64, std::sync::Arc<scancraft_segment::Mask2D>>,
        /// `(device time, mask number)` of the masks in recording order.
        in_order: Vec<(u64, u64)>,
        /// The live frame number each mask answers (its mask event's `device_index`).
        mask_live: std::collections::HashMap<u64, u64>,
        /// The device time each mask answers (its mask event's `timestamp_ms`): the key of the
        /// device-time fallback history for a frame without a live number.
        mask_ms: std::collections::HashMap<u64, u64>,
        /// Gates by device time.
        gates: std::collections::HashMap<u64, GateRecord>,
        /// Every gate with the live frame number it names, in live order: what a frame in an
        /// uncertain stretch could belong to.
        gate_list: Vec<(u64, GateRecord)>,
        /// The basis of every placed gate in device-time order (`(device time, basis)`), for a
        /// frame without one.
        bases: Vec<(u64, scancraft_io::live_mask::TrackBasis)>,
    }
    impl ReplaySessionMasks {
        /// The basis of the latest gate at or before `ms` (the first gate's before any).
        fn basis_at(&self, ms: u64) -> scancraft_io::live_mask::TrackBasis {
            let at = self.bases.iter().rev().find(|&&(f, _)| f <= ms).or_else(|| self.bases.first());
            at.map_or(scancraft_io::live_mask::TrackBasis::Object, |&(_, b)| b)
        }

        /// The gate of a frame at `ms` without one of its own, between two that fused nothing:
        /// the first one's when both only moved the tracker, else held. `None`: one of them fused.
        /// `from` bounds the stretch (the latest switch to on): a gate from before it belongs to a
        /// stretch the live worker has left — it dropped its mask then — and may not fill this
        /// frame in.
        fn between_unfused(&self, ms: u64, from: Option<u64>) -> Option<GateRecord> {
            use scancraft_io::live_mask::GateDecision;
            let i = self.bases.partition_point(|&(f, _)| f <= ms);
            let gate = |i: usize| self.bases.get(i).and_then(|(f, _)| self.gates.get(f)).copied();
            let (before, after) = (gate(i.checked_sub(1)?)?, gate(i)?);
            if from.is_some_and(|f| self.bases[i - 1].0 < f) {
                return None;
            }
            if before.decision == GateDecision::Masked || after.decision == GateDecision::Masked {
                None
            } else if before.decision == GateDecision::TrackOnly && after.decision == GateDecision::TrackOnly {
                Some(before)
            } else {
                Some(GateRecord { decision: GateDecision::Hold, ..before })
            }
        }
    }
    #[derive(Clone, Copy)]
    struct GateRecord {
        decision: scancraft_io::live_mask::GateDecision,
        mask_seq: u64,
        erode_px: u8,
        basis: scancraft_io::live_mask::TrackBasis,
    }
    let mut masks_by_session: std::collections::HashMap<usize, ReplaySessionMasks> = std::collections::HashMap::new();
    let mut frame_maps: std::collections::HashMap<usize, LiveFrameMap> = std::collections::HashMap::new();
    // Sessions with masks whose live frame numbers cannot be brought together with the recording:
    // no tracking rows and no mask event of that session. Their masks would cut the wrong frames.
    let mut unmappable_mask_sessions: Vec<usize> = Vec::new();
    // Per session, whether a gate event decided anything but Hold: such a gate names a mask or a
    // track-only step whose frame the map must place.
    let mut non_hold_gate: std::collections::HashMap<usize, bool> = std::collections::HashMap::new();
    // The gates of each session by the live frame number they name; their device times are
    // placed below, once the map has counted the recorded frames.
    let mut gates_by_session: std::collections::HashMap<usize, Vec<(u64, GateRecord)>> = std::collections::HashMap::new();
    for ev in &log.live_masks {
        use scancraft_io::live_mask::{decode_mask_rle, LiveMaskEvent};
        let entry = |seg: u32, map: &mut std::collections::HashMap<usize, ReplaySessionMasks>| {
            let _ = map.entry(seg as usize).or_insert_with(|| ReplaySessionMasks {
                masks: Default::default(),
                in_order: Vec::new(),
                mask_live: Default::default(),
                mask_ms: Default::default(),
                gates: Default::default(),
                gate_list: Vec::new(),
                bases: Vec::new(),
            });
        };
        match ev {
            LiveMaskEvent::Mask { segment, seq, device_index, timestamp_ms, width, height, mask_rle, .. } => {
                entry(*segment, &mut masks_by_session);
                frame_maps.entry(*segment as usize).or_insert_with(|| LiveFrameMap::of(log, *segment as usize));
                if let (Ok(data), Some(sm)) = (decode_mask_rle(mask_rle, (*width as usize) * (*height as usize)), masks_by_session.get_mut(&(*segment as usize))) {
                    sm.masks.insert(*seq, std::sync::Arc::new(scancraft_segment::Mask2D { width: *width, height: *height, data }));
                    // A mask carries its own device time and the live frame number it answers.
                    sm.in_order.push((*timestamp_ms, *seq));
                    sm.mask_live.insert(*seq, *device_index);
                    sm.mask_ms.insert(*seq, *timestamp_ms);
                }
            }
            LiveMaskEvent::Gate { segment, frame_index, decision, mask_seq, erode_px, basis, .. } => {
                entry(*segment, &mut masks_by_session);
                *non_hold_gate.entry(*segment as usize).or_insert(false) |= *decision != scancraft_io::live_mask::GateDecision::Hold;
                gates_by_session.entry(*segment as usize).or_default().push((
                    *frame_index,
                    GateRecord { decision: *decision, mask_seq: *mask_seq, erode_px: *erode_px, basis: *basis },
                ));
            }
            LiveMaskEvent::Prompt { .. } => {}
        }
    }
    // Place the gates. A gate whose live number is no anchor is placed by counting the recorded
    // frames between the anchors; the recording's frame times are read once per session that
    // needs them, without decoding the pictures. Where the counts do not agree the stretch stays
    // uncertain and its gates are never guessed onto a frame.
    for (seg, gates) in gates_by_session.iter_mut() {
        gates.sort_by_key(|&(live, _)| live);
        let gate_live: Vec<u64> = gates.iter().map(|&(live, _)| live).collect();
        let map = frame_maps.entry(*seg).or_insert_with(|| LiveFrameMap::of(log, *seg));
        // An all-frames replay (Track Again) also feeds the frames the live worker skipped — no
        // row, no gate — and the fill-in below moves a neighbour's mask onto them by their live
        // number. Without counting they have none (every gate can be an anchor), so count for
        // every masked session of an all-frames replay, not only when a gate is unplaced
        // (review 2026-12-28, HIGH finding).
        let fill_in = which == ReplayFrames::All && tuning.object.is_none() && masks_by_session.contains_key(seg) && map.complete();
        if fill_in || gate_live.iter().any(|live| map.device_of(*live).is_none()) {
            map.count(recorded_frame_times_of(record, &spans, *seg).as_deref(), &gate_live);
        }
        if let Some(sm) = masks_by_session.get_mut(seg) {
            for &(live, g) in gates.iter() {
                sm.gate_list.push((live, g));
                if let Some(ms) = map.device_of(live) {
                    sm.gates.insert(ms, g);
                    sm.bases.push((ms, g.basis));
                }
            }
            sm.bases.sort_by_key(|&(ms, _)| ms);
        }
    }
    // A session with gates but no way to place them (no tracking rows, no mask event) runs
    // unmasked and says so, offering only Keep Both — unless every one of its gates is Hold: the
    // live run held every frame of it, so there is no mask to misplace. Its empty mask record
    // then defaults every frame to Hold and the frames are skipped as held, not tracked and
    // fused unmasked (2026-12-27 combined review, finding 2).
    for seg in masks_by_session.keys() {
        let map = frame_maps.entry(*seg).or_insert_with(|| LiveFrameMap::of(log, *seg));
        if !map.complete() && non_hold_gate.get(seg).copied().unwrap_or(false) && !unmappable_mask_sessions.contains(seg) {
            unmappable_mask_sessions.push(*seg);
        }
    }

    // The scanner's factory laser model, if the recording kept it (`camparam_blue/metroExtra.bin`);
    // `SCANCRAFT_LASER_PAIRING=metro|metro+planes` then pairs the lines from it.
    let metro = log
        .calibration
        .iter()
        .find(|(n, _)| n == "camparam_blue/metroExtra.bin")
        .and_then(|(_, bytes)| scancraft_laser::metro::MetroModel::parse(bytes).ok());
    // The marker map the previous session ended with: what a continued session of a record from
    // before the seed was recorded (`CaptureSegment::seed_markers`) locates against, as the live
    // pass's marker list holds it.
    let mut previous_map: Option<scancraft_markers::MarkerMap> = None;
    let mut previous_turntable_region: Option<scancraft_pipeline::TurntableRegion> = None;
    // A pass that began with Same Position was seeded live with the placed passes and lives in
    // the project frame; the replay has no placed passes to seed with, so its tracker starts in
    // a frame of its own and the recorded seed markers (project frame) are not used.
    let seeded_pass = record.captures.first().is_some_and(|c| c.seeded);
    let mut session_frames: Vec<usize> = Vec::new();
    let mut picture_sessions = Vec::new();
    let mut diag_rows: Vec<String> = Vec::new();
    for (seg, (main_span, rgb_span)) in spans.iter().enumerate() {
        let s = record.captures.get(seg);
        // A session whose masks cannot be placed runs unmasked: its masks would cut the wrong
        // frames, and the run says so (`unmappable_mask_sessions`).
        let all_masks = masks_by_session.get(&seg).filter(|_| tuning.object.is_none() && !unmappable_mask_sessions.contains(&seg));
        let has_live_mask = all_masks.is_some();
        let mask_waits = s.is_some_and(|s| s.settings[crate::mask_wait::MASK_WAITS] == true);
        let frame_map = frame_maps.entry(seg).or_insert_with(|| LiveFrameMap::of(log, seg));
        // From this device time on the live run processed every frame unmasked (its safety net
        // found no colour or depth image from the session's start, `worker.rs`): no gate records.
        // `live_mask_off_from` is a live frame number: its device time comes from the map.
        let mask_off_from = s.and_then(|s| s.live_mask_off_from).and_then(|live| frame_map.device_of(live));
        // `live_mask_switches`: AI Object switched during the session — the device time of the
        // first frame processed in each new state and whether masking is on from there. Empty (or
        // the field missing, in older records): every frame is judged as before.
        let mask_switches: &[(u64, bool)] = s.map_or(&[], |s| s.live_mask_switches.as_slice());
        // The live frames of this session, in order, by device time stamp.
        let logged: Vec<u64> = log.rows.iter().filter(|r| r.segment as usize == seg).map(|r| r.device_ms).collect();
        // Their arrival times, to know which of them came right after a pause.
        let arrived: Vec<u64> = log.rows.iter().filter(|r| r.segment as usize == seg).map(|r| r.host_ms).collect();
        let Some((main, start, end)) = main_span else {
            // Not recorded: its frames cannot be replayed (it stored nothing here).
            if which == ReplayFrames::Logged {
                missing += logged.len();
            }
            session_frames.push(tracker.keyframes().len());
            continue;
        };
        let mut config: ScanConfig = s.and_then(|s| serde_json::from_value(s.scan_config.clone()).ok()).unwrap_or_else(|| first_config.clone());
        let recorded_window = window(s.map(|s| &s.settings).filter(|v| !v.is_null()).unwrap_or(&record.settings));
        let (min_mm, max_mm) = window_for(tuning.window, tuning.window_moved, recorded_window);
        // A pass tracked against a stored marker map (Global Marker step 2) replays against it.
        let global_markers = match marker_map {
            Some(map) if config.tracking == scancraft_driver::TrackingMode::GlobalMarker => scancraft_pipeline::GlobalMarkerStep::Track(map.clone()),
            _ => scancraft_pipeline::GlobalMarkerStep::Build,
        };
        let marker_seed = if tuning.own_seeds {
            previous_map.as_ref().filter(|m| s.is_some_and(|s| s.continued) && m.len() >= crate::app::marker_map_ops::LOCATE_MIN_MARKERS).cloned()
        } else {
            session_marker_seed(s, previous_map.as_ref(), seeded_pass)
        };
        let mut options = scancraft_pipeline::PipelineOptions {
            laser: laser_choice(s, &log.calibration, &config),
            laser_metro: metro.clone(),
            global_markers,
            marker_seed,
            transport: device.as_ref().map(|d| d.active_transport.clone()),
            // The session's own setting (the rules it ran with); a record from before the rules
            // has none and replays without them. SCANCRAFT_MARKER_LINE_PIECES overrides it.
            marker_line_pieces: session_line_pieces(s),
            // The colour-geometry rules the session ran with (its recorded version; a record
            // without the field is version 0 = off). The tuning override (--colour-geometry)
            // wins over the record.
            colour_geometry: match tuning.colour_geometry {
                Some(cg) => cg,
                None => session_colour_geometry(s)?,
            },
            hybrid_dots: scancraft_pipeline::hybrid_dots_recorded(s.map_or(&serde_json::Value::Null, |s| &s.settings))?,
            hybrid_movement: session_hybrid_movement(s),
            wide_dots: session_wide_dots(s),
            dot_place: session_dot_place(s),
            leave_out_still: session_leave_out_still(s),
            still_background: session_still_background(s),
            turntable_pass_region: previous_turntable_region.filter(|_| s.is_some_and(|s| s.continued)),
            turntable: scancraft_pipeline::turntable::TurntableConfig { trust_any_support: !session_support_check(s), ..Default::default() },
            ..Default::default()
        };
        if let Some(tune) = tuning.pipeline {
            tune(&mut options);
        }
        if !tuning.settled_motion && tuning.object.is_none() && s.and_then(|s| s.settings.get("auto_turntable_ms")).is_some_and(|ms| ms.is_u64()) {
            config.turntable_mode = scancraft_driver::TurntableMode::Auto;
        }
        // The byte layout: never the changed settings.
        let recorded_config = config.clone();
        #[cfg(test)]
        decoded_with.push(recorded_config.clone());
        if let Some(change) = tuning.config {
            change(&mut config);
        }
        let mut pipeline = scancraft_pipeline::pipeline_with(&config, min_mm, max_mm, &options)?;
        #[cfg(test)]
        if tuning.force_no_support {
            pipeline.force_turntable_no_support(None);
        }
        #[cfg(test)]
        tracked_with.push((config.clone(), options.marker_line_pieces, options.hybrid_dots, options.hybrid_movement));
        // Optional serial-stage benchmark. Preparation still runs on this
        // thread, outside the live worker's processing interval. Report its
        // time separately so this cannot be mistaken for throughput.
        let preparer = (cfg!(test) && std::env::var_os("SCANCRAFT_PROFILE_PREPARED").is_some())
            .then(|| pipeline.preparer(false)).flatten();
        let held: std::collections::HashSet<_> = s.into_iter().flat_map(|s| s.near_held_ms.iter().copied()).collect();
        if let Some(ms) = s.filter(|_| tuning.object.is_none()).and_then(|s| s.settings.get("auto_turntable_ms")).and_then(serde_json::Value::as_u64) {
            pipeline.replay_turntable_at(ms);
        }
        if let Some(made) = tuning.pipeline_made {
            made(&pipeline);
        }
        // A continued session first finds its place in the pass's model, as live (records from
        // before the fix of 2026-12-10 did not: replayed now, they show what the fix does).
        if s.is_some_and(|s| s.continued) {
            tracker.begin_locating();
        }
        pipeline.start_locating(&tracker);
        pipeline.restore_colour_views(&tracker, &pictures);
        // The colour frame each depth frame had live (device time stamp -> pick): the processed
        // frames' rows and the track-only frames of the live AI mask. What was not logged is
        // paired by the driver's rule.
        let mut pairs: std::collections::HashMap<u64, scancraft_driver::ColorPick> = std::collections::HashMap::new();
        for r in log.rows.iter().filter(|r| r.segment as usize == seg) {
            if let Some(pick) = pick_of(r.color) {
                pairs.insert(r.device_ms, pick);
            }
        }
        for &(dev, col) in s.map_or(&[][..], |s| &s.track_only_color[..]) {
            pairs.insert(dev, col.map_or(scancraft_driver::ColorPick::NoColor, scancraft_driver::ColorPick::Frame));
        }
        // Every frame by the driver's rule: with extra frames a logged pair can be another's picture.
        if tuning.pair_by_rule {
            pairs.clear();
        }
        let pairing = |ts: u64| pairs.get(&ts).copied().unwrap_or_default();
        let has_rgb = rgb_span.is_some();
        let format = s.and_then(|s| s.stream.get("format")).and_then(|f| f.as_str()).unwrap_or(scancraft_driver_revopoint::offline::STREAM_FORMAT).to_string();
        let mut next = 0usize;
        let mut resumes = s.map(|s| resumes(&s.events, &logged, &arrived)).unwrap_or_default();
        let t0 = std::time::Instant::now();
        let mut history = crate::worker::PoseHistory::new();
        // The same poses keyed by device time: the fallback for the frames an all-frames replay
        // fills in without a live number (the live worker skipped them), whose mask warp the
        // live-keyed history cannot predict (review 2026-12-28, HIGH finding).
        let mut history_ms = crate::worker::PoseHistory::new();
        let mut depth_history: std::collections::VecDeque<(u64, scancraft_core::DepthMap)> = std::collections::VecDeque::with_capacity(24);
        let mut eroded_cache: Option<(u64, u8, std::sync::Arc<scancraft_segment::Mask2D>)> = None;
        let mut last_cut_replaces: Option<bool> = None;
        let pictures_before = pictures.len();
        let read = std::rc::Rc::new(std::cell::Cell::new(0u64));
        let main_bytes = end - start;
        let decoded_bytes = s.and_then(|s| s.recording.get("bytes_in")).and_then(serde_json::Value::as_u64).filter(|b| *b > 0).unwrap_or(main_bytes);
        let packets = s.and_then(|s| s.recording.get("records_written")).and_then(serde_json::Value::as_u64).unwrap_or(0);
        let mut seen = 0u64;
        let simulator = format == scancraft_driver::mock::MOCK_STREAM_FORMAT;
        let mut stopped = false;
        // Takes a frame's result into the pose history, keyed as the live worker keys it: by the
        // live frame number when the session has masks (the replay must predict the same warps as
        // the live run did), by the device time otherwise (the history is never read then). A
        // frame without a live number adds nothing to the live-keyed history rather than a wrong
        // key, but always to the device-time one, which the fill-in below falls back to.
        let observe = |history: &mut crate::worker::PoseHistory, history_ms: &mut crate::worker::PoseHistory, ms: u64, status: Option<&scancraft_slam::TrackingStatus>| {
            if has_live_mask {
                history_ms.observe(ms, status);
                if let Some(live) = frame_map.live_of(ms) {
                    history.observe(live, status);
                }
            } else {
                history.observe(ms, status);
            }
        };

        let mut window_said = None;
        let mut each = |mut frame: SensorFrame| -> bool {
            use scancraft_io::live_mask::GateDecision;
            let mut action = FrameAction::Process;
            if let Some(ask) = tuning.frame {
                seen += 1;
                // The simulator's recording is read at once: its records are counted instead.
                let part = if simulator { seen as f32 / packets.max(seen) as f32 } else { read.get() as f32 / decoded_bytes.max(1) as f32 };
                done = done.max((bytes_before as f32 + part.min(1.0) * main_bytes as f32) / total_bytes.max(1) as f32);
                action = ask(ReplayFrame { segment: seg, device_ms: frame.timestamp_ms, done });
                if action == FrameAction::Stop {
                    stopped = true;
                    return false;
                }
            }
            decoded += 1;
            session_decoded[seg] += 1;
            if let FrameAction::Skip(why) = action {
                *skipped.entry(why).or_default() += 1;
                return true;
            }
            // The state the switch list puts this frame in: the latest switch at or before its
            // device time decides; before the first switch the state is the opposite of that
            // switch. `None` with an empty list: everything as before.
            let switch_on: Option<bool> = if mask_switches.is_empty() {
                None
            } else {
                Some(mask_switches.iter().rfind(|&&(t, _)| t <= frame.timestamp_ms).map_or(!mask_switches[0].1, |&(_, on)| on))
            };
            // The start of the current "on" stretch when it began with a switch: masks and gates
            // from before it belong to a stretch the live worker has left (it dropped its mask
            // when it switched off and holds until a new one arrives) and may not fill this frame
            // in. Before the first switch (the session began masked) there is no bound.
            let on_from: Option<u64> = match switch_on {
                Some(true) => mask_switches.iter().rfind(|&&(t, _)| t <= frame.timestamp_ms).map(|&(t, _)| t),
                _ => None,
            };
            // A frame in an "off" stretch without a recorded gate runs unmasked, exactly as after
            // `live_mask_off_from`: the normal path with `registers_cut = Some(false)`, so
            // `basis_changed` resets the support history at the same frame as live. A recorded
            // gate always wins over the switch list.
            let recorded_gate_any = all_masks.and_then(|sm| sm.gates.get(&frame.timestamp_ms).copied());
            let session_masks = all_masks
                .filter(|_| mask_off_from.is_none_or(|from| frame.timestamp_ms < from))
                .filter(|_| switch_on != Some(false) || recorded_gate_any.is_some());
            if has_rgb {
                if pairs.contains_key(&frame.timestamp_ms) {
                    color_logged += 1;
                } else if which == ReplayFrames::All
                    || logged.is_empty()
                    || logged.binary_search(&frame.timestamp_ms).is_ok()
                    || matches!(session_masks.and_then(|sm| sm.gates.get(&frame.timestamp_ms)), Some(GateRecord { decision: GateDecision::TrackOnly, .. }))
                {
                    // A frame the replay feeds the tracker without a logged pairing. Frames the
                    // live run never processed (held, skipped as newer) are not counted: they are
                    // not replayed in the logged mode, so the rule never decides their colour.
                    color_by_rule += 1;
                }
            }
            if has_live_mask {
                // As live: the depth history is keyed by the live frame number, so a mask finds
                // the depth of the frame it was made on. A frame without a live number (in an
                // uncertain stretch) adds nothing rather than a wrong key.
                if let (Some(d), Some(live)) = (frame.depth.as_ref(), frame_map.live_of(frame.timestamp_ms)) {
                    if depth_history.len() == 24 {
                        depth_history.pop_front();
                    }
                    depth_history.push_back((live, d.clone()));
                }
            }
            let recorded_gate = session_masks.and_then(|sm| sm.gates.get(&frame.timestamp_ms).copied());
            let mut is_track_only = false;
            if which == ReplayFrames::Logged {
                // Track-only frames (doubtful/lagging masks) moved the tracker live without adding
                // rows to tracking.csv: replay those exact track-only steps too so the pose chain matches.
                if matches!(recorded_gate, Some(GateRecord { decision: GateDecision::TrackOnly, .. })) {
                    is_track_only = true;
                } else {
                    // Logged frames missing from the recording (dropped by a slow disk) are skipped.
                    while next < logged.len() && logged[next] < frame.timestamp_ms {
                        next += 1;
                        missing += 1;
                    }
                    if next >= logged.len() {
                        return false;
                    }
                    if logged[next] != frame.timestamp_ms {
                        *skipped.entry("not used live").or_default() += 1;
                        return true;
                    }
                    next += 1;
                    // Per segment, after matching the log. Leave device time and RGB pairing intact.
                    #[cfg(test)]
                    if gaps.iter().any(|g| g.contains(&(next - 1))) {
                        return true;
                    }
                }
            }
            // The depth cut to the object, when the tracker registers the whole frame and only
            // the cut is fused (`TrackBasis::Scene`).
            let mut fuse_depth: Option<scancraft_core::DepthMap> = None;
            let mut registers_cut = Some(false);
            // The object's area on the colour picture, when only the object is tracked.
            let mut object = None;
            let camera = frame.color.as_ref().and_then(|c| c.camera.clone());
            if let Some(sm) = session_masks.filter(|_| mask_waits) {
                // Each frame has its own mask, or none at all.
                let mask = recorded_gate.filter(|g| g.decision == GateDecision::Masked).and_then(|g| sm.masks.get(&g.mask_seq));
                object = mask.cloned().zip(camera.clone());
                registers_cut = Some(true);
                if object.is_none() {
                    *skipped.entry(HELD_BY_MASK).or_default() += 1;
                    return true;
                }
            } else if let Some(sm) = session_masks {
                let gate = match recorded_gate {
                    Some(g) => g,
                    None => {
                        // A frame in a stretch whose recorded frames could not be counted onto live
                        // numbers may belong to any gate of that stretch: it is fused only when every
                        // one of them allows it, and held otherwise. With no gate in the stretch the
                        // live run never looked at these frames: they are filled in as before.
                        if let Some((live_lo, live_hi)) = frame_map.uncertain_lives_at(frame.timestamp_ms) {
                            let lo = sm.gate_list.partition_point(|&(l, _)| l < live_lo);
                            let hi = sm.gate_list.partition_point(|&(l, _)| l <= live_hi);
                            if sm.gate_list[lo..hi].iter().any(|(_, g)| g.decision != GateDecision::Masked) {
                                *skipped.entry(HELD_BY_MASK).or_default() += 1;
                                return true;
                            }
                        }
                        if let Some(g) = tuning.fill_gates.then(|| sm.between_unfused(frame.timestamp_ms, on_from)).flatten() { g } else {
                            // ReplayFrames::All on a frame skipped as newer live: the latest prior mask,
                            // on the basis the live pass was on at that point (the latest gate at or
                            // before the frame; before the first gate, the first one's) and eroded by
                            // the mask's age as the live pass did. A mask from before the latest
                            // switch to on (`on_from`) is not used: the live worker dropped it then.
                            match sm.in_order.iter().rfind(|&&(dev, _)| dev <= frame.timestamp_ms && on_from.is_none_or(|f| dev >= f)) {
                                Some(&(dev, seq)) => {
                                    let basis = sm.basis_at(frame.timestamp_ms);
                                    // The mask's age in frames: the live numbers of the two frames.
                                    // A frame without a live number (an all-frames replay fills in
                                    // frames the live worker skipped) takes the count of the
                                    // recorded frames between the two instead — exact while no
                                    // record was dropped.
                                    let age = frame_map
                                        .live_of(frame.timestamp_ms)
                                        .zip(frame_map.live_of(dev))
                                        .map_or_else(|| frame_map.recorded_between(dev, frame.timestamp_ms).unwrap_or(0), |(a, b)| a.saturating_sub(b));
                                    // Whether the live pass could warp this mask is only known from the
                                    // pose history, below: the unwarped radius is the larger, safe one.
                                    // The history is keyed by live frame number, as the live worker keys it;
                                    // a frame without one falls back to the device-time history.
                                    let warped = match (frame_map.live_of(frame.timestamp_ms), sm.mask_live.get(&seq).copied()) {
                                        (Some(f), Some(m)) => history.predict_rel(m, f).is_some(),
                                        _ => history_ms.predict_rel(dev, frame.timestamp_ms).is_some(),
                                    };
                                    let erode_px = crate::live_ai::age_erode_radius(age, warped, sm.masks.get(&seq).map_or(640, |m| m.width)).min(u8::MAX as usize) as u8;
                                    GateRecord { decision: GateDecision::Masked, mask_seq: seq, erode_px, basis }
                                }
                                None => GateRecord { decision: GateDecision::Hold, mask_seq: scancraft_io::live_mask::NO_MASK_SEQ, erode_px: 0, basis: sm.basis_at(frame.timestamp_ms) },
                            }
                        }
                    }
                };
                if gate.decision == GateDecision::Hold {
                    *skipped.entry(HELD_BY_MASK).or_default() += 1;
                    return true;
                }
                is_track_only = gate.decision == GateDecision::TrackOnly;
                let Some(raw_mask) = sm.masks.get(&gate.mask_seq) else {
                    *skipped.entry(HELD_BY_MASK).or_default() += 1;
                    return true;
                };
                // The mask's own live frame number: the pose and depth histories are keyed by live
                // numbers, as the live worker keys them, so the warp is the one the live run made.
                let mask_live = sm.mask_live.get(&gate.mask_seq).copied();
                let frame_live = frame_map.live_of(frame.timestamp_ms);
                let erode_px = gate.erode_px;
                let eff_mask = if erode_px > 0 {
                    if eroded_cache.as_ref().is_some_and(|&(seq, e, _)| seq == gate.mask_seq && e == erode_px) {
                        eroded_cache.as_ref().unwrap().2.clone()
                    } else {
                        let eroded = std::sync::Arc::new(raw_mask.eroded(erode_px as usize));
                        eroded_cache = Some((gate.mask_seq, erode_px, eroded.clone()));
                        eroded
                    }
                } else {
                    raw_mask.clone()
                };
                // A frame without a live number (an all-frames replay fills in frames the live
                // worker skipped) gets the mask moved by device time from the fallback history,
                // as before the live-number keying: laid unmoved, the old mask would cut
                // whatever it happened to cover on the new picture (review 2026-12-28, HIGH
                // finding). A frame with a live number keeps the live-keyed prediction exactly,
                // so an exact replay still moves as the live run did.
                let rel = match (mask_live, frame_live) {
                    (Some(m), Some(f)) if m != f => history.predict_rel(m, f),
                    (Some(_), Some(_)) => None,
                    _ => sm
                        .mask_ms
                        .get(&gate.mask_seq)
                        .copied()
                        .filter(|&mm| mm != frame.timestamp_ms)
                        .and_then(|mm| history_ms.predict_rel(mm, frame.timestamp_ms)),
                };
                let md = mask_live.and_then(|m| depth_history.iter().rfind(|&&(idx, _)| idx == m).map(|(_, d)| d));
                let (Some(d), Some(cam)) = (frame.depth.as_ref(), frame.color.as_ref().and_then(|c| c.camera.as_deref())) else {
                    *skipped.entry("no colour picture for the object mask").or_default() += 1;
                    return true;
                };
                let Some(cut) = crate::live_ai::mask_depth_map_warped(d, cam, &eff_mask, rel, md) else {
                    *skipped.entry(HELD_BY_MASK).or_default() += 1;
                    return true;
                };
                // As the worker did: the cut replaces the depth (object basis), or only narrows what is
                // fused (scene basis, turntable). A track-only frame that keeps the whole frame
                // never looks at the mask.
                let replaces = crate::worker::cut_replaces_depth(gate.basis, pipeline.selects_volume());
                registers_cut = Some(replaces);
                match (replaces, is_track_only) {
                    (true, _) => frame.depth = Some(cut),
                    (false, false) => fuse_depth = Some(cut),
                    (false, true) => {}
                }
            }
            if crate::worker::basis_changed(&mut last_cut_replaces, registers_cut) {
                tracker.reset_support_history();
            }
            if let Some(masks) = tuning.object {
                use crate::object_masks::ObjectAt;
                let why = match (masks.at(frame.color.as_ref().map(|c| c.timestamp_ms)), camera) {
                    (ObjectAt::Mask(mask), Some(camera)) => {
                        object = Some((Arc::new(mask), camera));
                        ""
                    }
                    (ObjectAt::NotFound, _) => OBJECT_NOT_FOUND,
                    (ObjectAt::BeforeStart, _) => "before the object was in view without a gap",
                    _ => "no colour picture to find the object on",
                };
                if object.is_none() {
                    *skipped.entry(why).or_default() += 1;
                    return true;
                }
            }
            // From here on the tracker gets the frame, whatever the live run did with it.
            while resumes.front().is_some_and(|&t| t <= frame.timestamp_ms) {
                resumes.pop_front();
                // As live at a pause: flush waiting depth (and drop an unproven Hybrid trial) before
                // note_pause. A trial can be dropped even when no marker-timed frame waited (the
                // flush returns false), so drain row and picture effects unconditionally. A resume
                // does not flush the tracker itself, unlike session end.
                pipeline.flush_deferred(&mut tracker);
                crate::capture::put_late_keyframes(&mut rows, seg as u32, &pipeline.take_deferred_keyframes());
                drop_pictures(&mut pipeline, &mut pictures, &mut picture_sessions, pictures_before);
                tracker.note_pause();
            }
            if is_track_only {
                *skipped.entry("followed without fusing (object mask)").or_default() += 1;
                let status = pipeline.track_only(&frame, &mut tracker);
                observe(&mut history, &mut history_ms, frame.timestamp_ms, status.as_ref());
                if let Some(o) = status.as_ref().and_then(|s| s.out_of_range.as_ref()) {
                    still_background_frames += 1;
                    if o.distance_mm.is_some() {
                        still_background_distance_mm = o.distance_mm;
                    }
                }
                still_background_discarded += pipeline.take_still_background_discarded().len();
                drop_pictures(&mut pipeline, &mut pictures, &mut picture_sessions, pictures_before);
                if tuning.colour_diag.is_some() {
                    let pose = status.as_ref().map_or(tracker.current_pose, |s| s.current_pose);
                    diag_rows.push(colour_diag_row(
                        frame.frame_index,
                        frame.timestamp_ms,
                        pipeline.turntable_state(),
                        pipeline.pose.as_ref().and_then(|p| p.colour_record()),
                        tracker.last_fit(),
                        pose,
                        status.as_ref().map_or("no_geometry", crate::capture::status_name),
                    ));
                }
                return true;
            }
            // Test-only lighting step on the decoded copy, before feature preparation.
            #[cfg(test)]
            if std::env::var("SCANCRAFT_REPLAY_DIM_UNTIL_MS").ok().and_then(|t| t.parse::<u64>().ok()).is_some_and(|t| frame.timestamp_ms < t) {
                if let Some(rgb) = frame.color.as_mut() {
                    rgb.jpeg = None;
                    for v in &mut rgb.image.data {
                        *v /= 8;
                    }
                }
            }
            let prepared = preparer.as_ref().and_then(|p| {
                let _span = scancraft_core::prof::span("replay.prepare");
                p.prepare(&frame)
            });
            let started = std::time::Instant::now();
            let was_volume = pipeline.selects_volume();
            let too_near = held.contains(&frame.timestamp_ms) || action == FrameAction::Hold;
            let status = match fuse_depth.as_ref() {
                _ if object.is_some() => object
                    .as_ref()
                    .and_then(|(mask, camera)| crate::object_masks::process_object(&mut pipeline, &mut tracker, &frame, prepared, (mask, camera), !too_near)),
                _ if too_near => Some(pipeline.track_only(&frame, &mut tracker).unwrap_or_else(|| tracker.skip_frame_as_lost())),
                Some(cut) => pipeline.process_split(&frame, cut, &mut tracker),
                None => match prepared {
                    Some(work) => pipeline.process_prepared(&frame, work, &mut tracker),
                    None => pipeline.process(&frame, &mut tracker),
                },
            };
            observe(&mut history, &mut history_ms, frame.timestamp_ms, status.as_ref());
            // The still-background notice: count the frames it held and drain the keyframes it
            // took out (the live worker drains these into a toast; the replay counts them for
            // Track Again's answer).
            if let Some(o) = status.as_ref().and_then(|s| s.out_of_range.as_ref()) {
                still_background_frames += 1;
                if o.distance_mm.is_some() {
                    still_background_distance_mm = o.distance_mm;
                }
            }
            still_background_discarded += pipeline.take_still_background_discarded().len();
            if config.turntable_mode == scancraft_driver::TurntableMode::Auto && !was_volume && pipeline.selects_volume() {
                eprintln!("Auto selected Turntable at device time {} ms", frame.timestamp_ms);
                history = crate::worker::PoseHistory::new();
                history_ms = crate::worker::PoseHistory::new();
                depth_history.clear();
                pictures.truncate(pictures_before);
                picture_sessions.truncate(pictures_before);
                auto_switched.push((seg as u32, frame.timestamp_ms));
                for row in rows.iter_mut().filter(|r| r.segment == seg as u32) {
                    row.keyframe = None;
                    row.new_points = 0;
                }
                #[cfg(test)]
                merged_frames.retain(|&(s, _)| s != seg as u32);
            }
            let _ = tracker.take_new_points();
            drop_pictures(&mut pipeline, &mut pictures, &mut picture_sessions, pictures_before);
            // The next session may need these internally even if the
            // caller only asked for poses.
            if tuning.keep_pictures || seg + 1 < spans.len() {
                for mut picture in pipeline.take_new_rgb_keyframes() {
                    picture.id = pictures.len() as _;
                    pictures.push(picture);
                    picture_sessions.push(seg as u32);
                }
            }
            if let Some(line) = tracker.recovery_log() {
                eprintln!("{line}");
            }
            #[cfg(test)]
            registration_audit.push(status.as_ref().map_or((0, false), |_| (tracker.registration_limit(), tracker.confirmed_relocation())));
            let pose = status.as_ref().map_or(tracker.current_pose, |s| s.current_pose);
            // Optional offline measurement of the rotation axis. Pair the two
            // poses by device time, including on held-scanner recordings.
            #[cfg(test)]
            if std::env::var_os("SCANCRAFT_REPLAY_TABLE").is_some() && pipeline.selects_volume() {
                if let Some(markers) = pipeline.pose.as_ref().and_then(|p| p.marker_tracker()) {
                    if let Some(motion) = markers.scene_motion() {
                        eprintln!("table {} {:?} {:?}", frame.timestamp_ms, motion.rotation.to_array(), motion.translation.to_array());
                        if rows.len() % 50 == 10 {
                            eprintln!("stickers {} {:?}", frame.timestamp_ms, markers.scene_markers());
                        }
                    }
                }
            }
            rows.push(TrackRow {
                segment: seg as u32,
                frame: frame.frame_index,
                device_ms: frame.timestamp_ms,
                host_ms: t0.elapsed().as_millis() as u64,
                state: if too_near { "near_held" } else { status.as_ref().map_or("no_geometry", crate::capture::status_name) }.to_string(),
                relocalized: status.as_ref().is_some_and(|s| s.relocalized),
                inliers: status.as_ref().map_or(0, |s| s.inliers as u64),
                rmse_mm: status.as_ref().map_or(0.0, |s| s.rmse_mm),
                conflict: status.as_ref().map_or(0.0, |s| s.visibility_conflict),
                keyframe: status.as_ref().and_then(|s| s.keyframe),
                new_points: 0,
                total_points: status.as_ref().map_or(0, |s| s.total_points_fused as u64),
                rotation: pose.rotation.to_array(),
                translation: pose.translation.to_array(),
                imu: frame.imu.map(|i| i.orientation.to_array()),
                color_estimate_ms: pipeline.color_estimate_ms,
                range_stereo_ms: None,
                loss_reason: tracker.last_fit().loss_reason.filter(|_| !too_near && status.as_ref().is_some_and(|s| s.state == scancraft_slam::TrackingState::Lost)).unwrap_or_default().into(),
                proc_ms: started.elapsed().as_secs_f32() * 1000.0,
                color: ColorPairing::of(frame.color.as_ref().map(|c| c.timestamp_ms)),
            });
            let window = tracker.part_window().map(|w| (w, w.verdict(min_mm, max_mm)));
            if window.map(|(_, v)| v) != window_said {
                window_said = window.map(|(_, v)| v);
                if let Some((w, v)) = window {
                    eprintln!("Depth window at device time {} ms: the part from {:.0} to {:.0} mm, {v:?}", frame.timestamp_ms, w.near_mm, w.far_mm);
                }
            }
            // As live: a keyframe made one frame late goes on its own frame's row.
            crate::capture::put_late_keyframes(&mut rows, seg as u32, &pipeline.take_deferred_keyframes());
            let completed = tracker.take_frame_fusion();
            #[cfg(test)]
            merged_frames.extend(completed.iter().map(|&(frame, _)| (seg as u32, frame)));
            crate::capture::put_frame_fusion(&mut rows, seg as u32, &completed);
            if tuning.colour_diag.is_some() {
                diag_rows.push(colour_diag_row(
                    frame.frame_index,
                    frame.timestamp_ms,
                    pipeline.turntable_state(),
                    pipeline.pose.as_ref().and_then(|p| p.colour_record()),
                    tracker.last_fit(),
                    pose,
                    if too_near { "near_held" } else { status.as_ref().map_or("no_geometry", crate::capture::status_name) },
                ));
            }
            true
        };
        let mut main_reader = segment_reader(main, *start, end - start)?;
        if tuning.frame.is_some() && !simulator {
            main_reader = Box::new(Counted { inner: main_reader, bytes: read.clone() });
        }
        let rgb_reader = match rgb_span {
            Some((p, a, b)) => Some(segment_reader(p, *a, b - a)?),
            None => None,
        };
        match format.as_str() {
            scancraft_driver::mock::MOCK_STREAM_FORMAT => {
                let cal = log.calibration.iter().find(|(n, _)| n == scancraft_driver::mock::MOCK_CALIBRATION_FILE).map(|(_, b)| b.clone()).ok_or("the simulator's calibration file is missing")?;
                let (main_bytes, broken) = read_all(main_reader, tuning.keep_readable)?;
                let rgb_bytes = rgb_reader.map(|r| read_all(r, tuning.keep_readable)).transpose()?;
                scancraft_driver::mock::decode_recording_paired(&cal, &main_bytes, rgb_bytes.as_ref().map(|(b, _)| b.as_slice()), &pairing, &mut each)?;
                damaged.extend(broken.or(rgb_bytes.and_then(|(_, e)| e)).map(|e| (seg, e)));
            }
            scancraft_driver_revopoint::offline::STREAM_FORMAT => {
                let calibration = Arc::new(scancraft_driver_revopoint::offline::calibration_from_files(&log.calibration)?);
                let colour_error = std::rc::Rc::new(std::cell::RefCell::new(None));
                let rgb_reader = rgb_reader.map(|inner| Noted { inner, why: colour_error.clone() });
                match scancraft_driver_revopoint::offline::decode_recording_paired(&recorded_config, calibration, main_reader, rgb_reader, &pairing, &mut each) {
                    Err(e) if tuning.keep_readable => damaged.push((seg, e)),
                    other => {
                        other?;
                    }
                }
                if tuning.keep_readable {
                    damaged.extend(colour_error.take().map(|e| (seg, format!("the colour recording: {e}"))));
                }
            }
            other => return Err(format!("pass {id}: recorded stream format {other} is not known to this version")),
        }
        if stopped {
            return Err(CANCELLED.into());
        }
        bytes_before += main_bytes;
        motion = Some(match config.turntable_mode {
            scancraft_driver::TurntableMode::Auto if pipeline.selects_volume() => scancraft_driver::TurntableMode::TurntableContinuous,
            scancraft_driver::TurntableMode::Auto => scancraft_driver::TurntableMode::HandheldFreeform,
            resolved => resolved,
        });
        // Same ending as the live pass (`worker::flush_late_fusion`); a replay's `Given` / `Online`
        // planes never write.
        if pipeline.flush_deferred(&mut tracker) {
            crate::capture::put_late_keyframes(&mut rows, seg as u32, &pipeline.take_deferred_keyframes());
        }
        drop_pictures(&mut pipeline, &mut pictures, &mut picture_sessions, pictures_before);
        tracker.flush();
        let completed = tracker.take_frame_fusion();
        #[cfg(test)]
        merged_frames.extend(completed.iter().map(|&(frame, _)| (seg as u32, frame)));
        crate::capture::put_frame_fusion(&mut rows, seg as u32, &completed);
        let _ = tracker.take_new_points();
        if pipeline.depth.registration_subsets() > 0 { eprintln!("Registration subsets: {}", pipeline.depth.registration_subsets()); }
        pipeline.keep_place(&mut tracker);
        pipeline.finish();
        if let Some(overlay) = pipeline.overlay().filter(|o| !o.map.is_empty()) {
            markers = crate::project::PassMarker::merged(&markers, &overlay.map);
            markers.iter_mut().for_each(|m| m.matched = false);
        }
        if let Some((map, _)) = pipeline.marker_handles() {
            previous_map = Some(map.lock().unwrap_or_else(|e| e.into_inner()).clone());
        }
        if let Some(region) = pipeline.turntable_object_region() {
            previous_turntable_region = Some(region);
        }
        session_frames.push(tracker.keyframes().len());
        if which == ReplayFrames::Logged {
            missing += logged.len().saturating_sub(next);
        }
    }
    if let Some(path) = tuning.colour_diag {
        let mut out = String::from(COLOUR_DIAG_HEADER);
        out.push('\n');
        for row in &diag_rows {
            out.push_str(row);
            out.push('\n');
        }
        std::fs::write(path, out).map_err(|e| format!("write {}: {e}", path.display()))?;
    }
    let comparison = (!log.rows.is_empty()).then(|| compare(&log.rows, &rows));
    let ai_masked_sessions = record
        .captures
        .iter()
        .enumerate()
        .filter(|(seg, c)| c.live_ai && !masks_by_session.contains_key(seg) && spans.get(*seg).is_some_and(|(m, _)| m.is_some()))
        .map(|(seg, _)| seg)
        .collect();
    if !tuning.keep_pictures {
        pictures.clear();
        picture_sessions.clear();
    }
    session_frames.resize(spans.len(), tracker.keyframes().len());
    Ok(PassReplay {
        rows, tracker, decoded, missing, comparison, ai_masked_sessions, color_logged, color_by_rule, session_frames, markers, pictures, skipped, damaged, auto_switched, motion, turntable_region: previous_turntable_region, session_decoded,
        unmappable_mask_sessions,
        still_background_frames,
        still_background_discarded,
        still_background_distance_mm,
        #[cfg(test)]
        decoded_with,
        #[cfg(test)]
        tracked_with,
        picture_sessions, tracker_config,
        #[cfg(test)]
        registration_audit,
        #[cfg(test)]
        merged_frames,
    })
}

/// The marker map a replayed session's marker tracker starts with: the seed the live session
/// recorded (`CaptureSegment::seed_markers`; a session that recorded `locating` without one had
/// none), or for a continued session of an older record, the map the previous session ended with.
///
/// `seeded_pass`: the pass began with Same Position. Its recorded seeds are in the project frame,
/// which the replay (no placed passes to seed its tracker with) does not have: the first session
/// starts unseeded in a frame of its own, a continued one locates against the map the replay's
/// previous session ended with. A project-frame seed there would place the marker poses in one
/// frame and the replayed model in another (2026-12-10 review).
pub(crate) fn session_marker_seed(s: Option<&scancraft_io::capture::CaptureSegment>, previous: Option<&scancraft_markers::MarkerMap>, seeded_pass: bool) -> Option<scancraft_markers::MarkerMap> {
    let s = s?;
    let from_previous = || previous.filter(|m| m.len() >= crate::app::marker_map_ops::LOCATE_MIN_MARKERS).cloned();
    if seeded_pass {
        // A live session that located without a marker seed had too few markers: so does this.
        return (s.continued && !(s.locating && s.seed_markers.is_empty())).then(from_previous).flatten();
    }
    if !s.seed_markers.is_empty() {
        let mut map = scancraft_markers::MarkerMap::new();
        for m in &s.seed_markers {
            map.add(glam::Vec3::new(m[0], m[1], m[2]), m[3]);
        }
        return Some(map);
    }
    if s.locating || !s.continued {
        return None;
    }
    from_previous()
}

/// The replayed poses against the live ones, frame by frame (by session and device time stamp).
pub fn compare(live: &[TrackRow], replayed: &[TrackRow]) -> PoseComparison {
    let by_key: std::collections::HashMap<(u32, u64), &TrackRow> = live.iter().map(|r| ((r.segment, r.device_ms), r)).collect();
    let mut c = PoseComparison::default();
    let mut dists = Vec::new();
    for r in replayed {
        let Some(l) = by_key.get(&(r.segment, r.device_ms)) else { continue };
        if l.state != r.state {
            c.state_differs += 1;
        }
        if l.color != ColorPairing::Unlogged && l.color != r.color {
            c.color_differs += 1;
        }
        if !l.has_pose() || !r.has_pose() {
            continue;
        }
        let d = (glam::Vec3::from(l.translation) - glam::Vec3::from(r.translation)).length();
        // Not `Quat::angle_between`: its f32 acos cannot resolve below ~0.03 deg (poses ~1e-5 deg apart read 0.0396).
        let a = scancraft_align::rotation_angle(glam::Quat::from_array(l.rotation).normalize(), glam::Quat::from_array(r.rotation).normalize()).to_degrees();
        c.frames += 1;
        c.max_translation_mm = c.max_translation_mm.max(d);
        c.max_rotation_deg = c.max_rotation_deg.max(a);
        dists.push(d);
    }
    if !dists.is_empty() {
        dists.sort_by(f32::total_cmp);
        c.median_translation_mm = dists[dists.len() / 2];
    }
    c
}

/// The `--cg-tracker` overrides (stage S6): tracker weights of the colour-geometry joint fit,
/// applied to every session's [`scancraft_slam::TrackerConfig`] before the first frame.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct CgTrackerOverrides {
    kappa: Option<f64>,
    keep_share: Option<f64>,
    fit_weight: Option<f64>,
}

impl CgTrackerOverrides {
    fn apply(&self, cfg: &mut scancraft_slam::TrackerConfig) {
        if let Some(k) = self.kappa {
            cfg.joint_colour.kappa = k;
        }
        if let Some(s) = self.keep_share {
            cfg.joint_colour.keep_share = s;
        }
        if let Some(w) = self.fit_weight {
            cfg.joint_colour.fit_weight = w;
        }
    }
}

/// Parses a `--cg-tracker` spec (`key=value,...`): `kappa`, `keep_share` and `fit_weight` of
/// [`scancraft_slam::JointColourConfig`].
fn parse_cg_tracker(spec: &str) -> Result<CgTrackerOverrides, String> {
    let mut o = CgTrackerOverrides::default();
    for pair in spec.split(',') {
        let (k, v) = pair.split_once('=').ok_or_else(|| format!("--cg-tracker: expected key=value, got {pair:?}"))?;
        let v: f64 = v.parse().map_err(|_| format!("--cg-tracker: {k} is not a number: {v:?}"))?;
        if !v.is_finite() || v <= 0.0 || (k == "keep_share" && v > 1.0) {
            return Err(format!("--cg-tracker: invalid {k} value {v}"));
        }
        match k {
            "kappa" => o.kappa = Some(v),
            "keep_share" => o.keep_share = Some(v),
            "fit_weight" => o.fit_weight = Some(v),
            other => return Err(format!("--cg-tracker: unknown key {other:?} (built: kappa, keep_share, fit_weight)")),
        }
    }
    Ok(o)
}

mod check;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CheckSource {
    Replay,
    Stored,
}

/// Add `--check-pass` to check a replay or `--check-stored` to bypass raw data
/// and check the saved pass. Both write per-frame decisions to `--out`.
/// `scancraft --replay-pass <project> <pass id> [--all-frames] [--out <folder>] [--after-pass]`:
/// replays the pass headless and prints how its poses compare with the live run; with `--out`,
/// writes the replay's tracking log and fused points there; with `after_pass` (`--after-pass`),
/// also runs after-stop loop closure (`scancraft_refine::close_pass`). Returns the process exit
/// code.
#[allow(clippy::too_many_arguments)]
pub fn replay_pass_cli(
    project: &std::path::Path,
    id: u32,
    all: bool,
    out: Option<&std::path::Path>,
    colour_geometry: Option<&str>,
    colour_diag: Option<&std::path::Path>,
    cg_tracker: Option<&str>,
    after_pass: bool,
    check: Option<CheckSource>,
) -> i32 {
    if check.is_some() && (after_pass || out.is_none()) {
        eprintln!("Check Pass needs --out and cannot be combined with --after-pass");
        return 2;
    }
    // --colour-geometry overrides the recorded version for every session of the pass.
    let cg = match colour_geometry {
        Some(spec) => match scancraft_pipeline::ColourGeometryOptions::parse(spec) {
            Ok(cg) => Some(cg),
            Err(e) => {
                eprintln!("--colour-geometry: {e}");
                return 2;
            }
        },
        None => None,
    };
    // --cg-tracker overrides tracker weights of the joint fit for every session of the pass.
    let cg_tracker = match cg_tracker {
        Some(spec) => match parse_cg_tracker(spec) {
            Ok(o) => Some(o),
            Err(e) => {
                eprintln!("{e}");
                return 2;
            }
        },
        None => None,
    };
    let apply_cg_tracker = |cfg: &mut scancraft_slam::TrackerConfig| {
        if let Some(o) = &cg_tracker {
            o.apply(cfg);
        }
    };
    let tuning = ReplayTuning {
        colour_diag,
        colour_geometry: cg,
        keep_pictures: after_pass || check.is_some(),
        tracker: if cg_tracker.is_some() { Some(&apply_cg_tracker as &dyn Fn(&mut scancraft_slam::TrackerConfig)) } else { None },
        ..Default::default()
    };
    // A bundle is read through an unpacked copy (removed afterwards).
    let mut _copy = None;
    let dir = if scancraft_io::project::is_bundle(project) {
        let root = std::env::temp_dir().join("scancraft-replay");
        match scancraft_io::workdir::UnpackedCopy::unpack(project, &root) {
            Ok(c) => {
                let d = c.dir().to_path_buf();
                _copy = Some(c);
                d
            }
            Err(e) => {
                eprintln!("{}: {e}", project.display());
                return 2;
            }
        }
    } else if project.join(scancraft_io::capture::capture_path(id)).is_file() {
        // Any folder with the pass's capture record: also a staging folder a crash left, which
        // has no project file.
        project.to_path_buf()
    } else {
        match scancraft_io::project::locate(project) {
            Ok(l) => l.root,
            Err(e) => {
                eprintln!("{}: {e}", project.display());
                return 2;
            }
        }
    };
    if check == Some(CheckSource::Stored) {
        return check::finish(check::stored(&dir, id), out.unwrap());
    }
    let which = if all { ReplayFrames::All } else { ReplayFrames::Logged };
    let t0 = std::time::Instant::now();
    // No override: the plain replay path, exactly as before the switches existed.
    let r = match if check.is_none() && !after_pass && cg.is_none() && colour_diag.is_none() && cg_tracker.is_none() {
        replay_pass(&dir, id, which)
    } else {
        replay_pass_tuned(&dir, id, which, &tuning)
    } {
        Ok(r) => r,
        Err(e) => {
            eprintln!("replay of pass {id}: {e}");
            return 1;
        }
    };
    let count = |s: &str| r.rows.iter().filter(|row| row.state == s).count();
    println!(
        "pass {id}: {} frames decoded, {} processed ({} tracking, {} slow, {} lost, {} locating, {} without geometry, {} near held), {} keyframes, {} points, {:.1} s",
        r.decoded,
        r.rows.len(),
        count("tracking"),
        count("slow"),
        count("lost"),
        count("locating"),
        count("no_geometry"),
        count("near_held"),
        r.tracker.keyframes().len(),
        r.tracker.fused_points().len(),
        t0.elapsed().as_secs_f32()
    );
    if !r.ai_masked_sessions.is_empty() {
        println!(
            "  warning: session(s) {:?} ran with the live AI mask on; the mask is not recorded, so this replay uses the unmasked depth (background included) and will not reproduce the live poses or points",
            r.ai_masked_sessions
        );
    }
    if r.color_by_rule > 0 {
        println!(
            "  colour pairing: {} frames with the colour frame the live run used, {} paired by the driver's rule (not logged: an older recording, or frames the live run did not log); the rule can pair a colour frame the live run had not received yet, so colour-tracked poses may differ",
            r.color_logged, r.color_by_rule
        );
    } else if r.color_logged > 0 {
        println!("  colour pairing: all {} frames with the colour frame the live run used (logged)", r.color_logged);
    }
    if r.missing > 0 {
        println!("  {} frames of the live run are not in the recording (dropped while recording)", r.missing);
    }
    if let Some(c) = r.comparison {
        println!(
            "  against the live run: {} frames compared, translation max {:.3} mm (median {:.3}), rotation max {:.3} deg, {} frames in another state, {} with another colour frame",
            c.frames, c.max_translation_mm, c.median_translation_mm, c.max_rotation_deg, c.state_differs, c.color_differs
        );
    }
    if check == Some(CheckSource::Replay) {
        return check::finish(Ok(check::replayed(r, id)), out.unwrap());
    }
    if let Some(out) = out {
        let csv = out.join(format!("replay-pass-{id}.csv"));
        let ply = out.join(format!("replay-pass-{id}.ply"));
        let written = std::fs::create_dir_all(out)
            .map_err(|e| e.to_string())
            .and_then(|_| scancraft_io::capture::write_tracking_log(&csv, &r.rows).map_err(|e| e.to_string()))
            .and_then(|_| scancraft_io::save_ply_binary(&scancraft_core::PointCloud::from_points(r.tracker.fused_points()), &ply).map_err(|e| e.to_string()));
        match written {
            Ok(()) => println!("  wrote {} and {}", csv.display(), ply.display()),
            Err(e) => {
                eprintln!("writing the replay: {e}");
                return 1;
            }
        }
    }
    if after_pass {
        if let Err(e) = run_after_pass_cli(&r, id, out) {
            eprintln!("after-pass on pass {id}: {e}");
            return 1;
        }
    }
    0
}

/// Runs [`scancraft_refine::close_pass`] on a completed replay and writes the closed poses CSV,
/// rebuilt cloud PLY (`Tracker::from_keyframes`), and `after-pass.json` when `out` is given.
fn run_after_pass_cli(r: &PassReplay, id: u32, out: Option<&std::path::Path>) -> Result<(), String> {
    let kf_data: Vec<scancraft_slam::KeyframeData> = r.tracker.keyframes().iter().map(scancraft_slam::Keyframe::to_data).collect();
    let row_by_kf: std::collections::HashMap<u64, (u32, u64, u64)> = r
        .rows
        .iter()
        .filter_map(|row| row.keyframe.map(|k| (k, (row.segment, row.frame, row.device_ms))))
        .collect();
    let session_of = |idx: usize| -> u32 {
        r.session_frames.iter().position(|&end| idx < end).unwrap_or(0) as u32
    };
    let stored: Vec<scancraft_refine::StoredFrame> = kf_data
        .iter()
        .enumerate()
        .map(|(i, data)| {
            let (session, number, time_ms) = row_by_kf.get(&data.id).copied().unwrap_or((session_of(i), data.id, 0));
            scancraft_refine::StoredFrame { data, session, number, time_ms }
        })
        .collect();
    let pictures: Vec<scancraft_refine::Picture> = r
        .picture_sessions
        .iter()
        .zip(&r.pictures)
        .map(|(session, rgb)| scancraft_refine::Picture { rgb, session: *session })
        .collect();
    let t0 = std::time::Instant::now();
    let closure = scancraft_refine::close_pass(
        &stored,
        &pictures,
        &scancraft_refine::ClosureSettings::default(),
        &AtomicBool::new(false),
        &|_| {},
    )
    .map_err(|_| "cancelled".to_string())?;
    println!(
        "  after-pass: {:?}, {} views, {} loops, gap {:.3} -> {:.3} mm, max move {:.2} mm ({:.1} s)",
        closure.outcome,
        closure.proof.views,
        closure.loops,
        closure.gap_before_mm,
        closure.gap_after_mm,
        closure.moved_max_mm,
        t0.elapsed().as_secs_f32()
    );
    if let Some(out) = out {
        std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
        let csv_after = out.join(format!("replay-pass-{id}-after.csv"));
        let ply_after = out.join(format!("replay-pass-{id}-after.ply"));
        let json_path = out.join("after-pass.json");
        let after_rows = if closure.outcome == scancraft_refine::Outcome::Corrected {
            let kf_pos_by_id: std::collections::HashMap<u64, scancraft_core::Transform> = kf_data
                .iter()
                .zip(&closure.frames)
                .map(|(k, &p)| (k.id, p))
                .collect();
            r.rows
                .iter()
                .map(|row| {
                    let mut out_row = row.clone();
                    if let Some(pose) = row.keyframe.and_then(|k| kf_pos_by_id.get(&k).copied()) {
                        out_row.rotation = pose.rotation.to_array();
                        out_row.translation = pose.translation.to_array();
                    } else if row.has_pose() {
                        let live = scancraft_core::Transform {
                            rotation: glam::Quat::from_array(row.rotation),
                            translation: glam::Vec3::from(row.translation),
                            scale: glam::Vec3::ONE,
                        };
                        let updated = closure.apply_to_row_pose(&stored, row.segment, row.device_ms, live);
                        out_row.rotation = updated.rotation.to_array();
                        out_row.translation = updated.translation.to_array();
                    }
                    out_row
                })
                .collect()
        } else {
            r.rows.clone()
        };
        scancraft_io::capture::write_tracking_log(&csv_after, &after_rows).map_err(|e| e.to_string())?;
        let rebuilt = Tracker::from_keyframes(
            r.tracker_config.clone(),
            closure.apply_to_keyframes(&kf_data).into_iter().map(scancraft_slam::Keyframe::from_data).collect(),
        );
        scancraft_io::save_ply_binary(&scancraft_core::PointCloud::from_points(rebuilt.fused_points()), &ply_after)
            .map_err(|e| e.to_string())?;
        let json = serde_json::to_string_pretty(&closure.report()).map_err(|e| e.to_string())?;
        std::fs::write(&json_path, json).map_err(|e| e.to_string())?;
        println!(
            "  wrote {}, {} ({} points), and {}",
            csv_after.display(),
            ply_after.display(),
            rebuilt.fused_points().len(),
            json_path.display()
        );
    }
    Ok(())
}

/// Distance from each of `points` to the nearest of `to` within `reach` mm (grid search);
/// points with nothing that close are left out. Returns (distances sorted, points left out).
#[cfg(test)]
pub(crate) fn nearest_distances(points: &[glam::Vec3], to: &[glam::Vec3], reach: f32) -> (Vec<f32>, usize) {
    let cell = reach.max(0.1);
    let key = |p: glam::Vec3| ((p.x / cell).floor() as i64, (p.y / cell).floor() as i64, (p.z / cell).floor() as i64);
    let mut grid: std::collections::HashMap<(i64, i64, i64), Vec<glam::Vec3>> = std::collections::HashMap::new();
    for q in to {
        grid.entry(key(*q)).or_default().push(*q);
    }
    let (mut out, mut far) = (Vec::new(), 0usize);
    for p in points {
        let (x, y, z) = key(*p);
        let mut best = f32::INFINITY;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    for q in grid.get(&(x + dx, y + dy, z + dz)).into_iter().flatten() {
                        best = best.min(p.distance(*q));
                    }
                }
            }
        }
        if best <= reach {
            out.push(best);
        } else {
            far += 1;
        }
    }
    out.sort_by(f32::total_cmp);
    (out, far)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A resume has one device time, after the last logged frame before it and not after the next one.
    #[test]
    fn a_replay_knows_when_the_capture_was_resumed() {
        let event = |t_ms, what: &str| scancraft_io::capture::CaptureEvent { t_ms, what: what.into() };
        let of = |events: &[scancraft_io::capture::CaptureEvent], logged: &[u64], arrived: &[u64]| Vec::from(resumes(events, logged, arrived));
        let events = [event(2000, "paused"), event(9000, "resumed"), event(9500, "exposure 3")];
        assert_eq!(of(&events, &[5000, 5060, 12_120], &[1900, 1980, 9040]), [12_080]);
        // One that comes with a frame belongs before that frame only.
        assert_eq!(of(&events, &[5000, 12_080, 12_130], &[1980, 9000, 9050]), [12_080]);
        // Frames that came late: still after the last one before the pause.
        assert_eq!(of(&events, &[5000, 5060, 5100], &[1900, 1980, 9500]), [5061]);
        assert_eq!(of(&events, &[5000, 5060], &[1900, 1980]), [12_080], "no frame was logged after it");
        assert!(of(&events, &[12_120], &[9040]).is_empty(), "nothing came before the pause");
        assert!(of(&events, &[], &[]).is_empty());
    }

    #[test]
    fn still_background_picture_drops_stop_at_the_session_boundary() {
        let picture = |timestamp_ms, depth_frame_index| {
            let camera = Arc::new(scancraft_core::ColorCamera {
                width: 1,
                height: 1,
                intrinsics: scancraft_core::PinholeIntrinsics { fx: 1.0, fy: 1.0, cx: 0.0, cy: 0.0 },
                distortion: [0.0; 5],
                rotation: glam::Mat3::IDENTITY,
                translation: glam::Vec3::ZERO,
            });
            let frame = scancraft_core::ColorFrame {
                image: scancraft_core::RgbImage { width: 1, height: 1, channels: 3, data: vec![0; 3] },
                jpeg: Some(Arc::new(Vec::new())),
                timestamp_ms,
                camera: Some(camera.clone()),
            };
            scancraft_color::RgbKeyframe::new(0, &frame, camera, scancraft_core::Transform::default(), 0.0, depth_frame_index).unwrap()
        };
        // Sessions restart their device frame numbers, so the first two pictures have the same key.
        let mut pictures = vec![picture(40, 7), picture(40, 7), picture(50, 8), picture(60, 9)];
        let mut sessions = vec![0, 1, 1, 1];
        retain_current_session_pictures(&mut pictures, &mut sessions, 1, false, &[(40, 7)]);
        let keys = |pictures: &[scancraft_color::RgbKeyframe]| pictures.iter().map(|p| (p.timestamp_ms, p.depth_frame_index)).collect::<Vec<_>>();
        assert_eq!(keys(&pictures), vec![(40, 7), (50, 8), (60, 9)], "the earlier session's identical key survives");
        assert_eq!(sessions, vec![0, 1, 1]);
        assert_eq!(pictures.iter().map(|p| p.id).collect::<Vec<_>>(), vec![0, 1, 2]);

        // A world-frame restart voids the current session's suffix, not the whole pass's pictures.
        retain_current_session_pictures(&mut pictures, &mut sessions, 1, true, &[]);
        assert_eq!(keys(&pictures), vec![(40, 7)]);
        assert_eq!(sessions, vec![0]);
    }

    /// notice-app #8: a pause during an unproven Hybrid HD new start drops the trial in live
    /// capture (`worker.rs` -> `flush_deferred` -> `drop_trial`), so replay must flush deferred
    /// at the resume time too rather than keeping the pre-pause trial frames in the final model.
    #[test]
    fn replay_drops_unproven_hybrid_trial_at_a_pause_matching_live() {
        use scancraft_driver::mock::{
            encode_main_record, encode_rgb_record, MockDevice, MockMotion, MockPart, MockShape,
            MOCK_CALIBRATION_FILE, MOCK_STILL_THINGS, MOCK_STREAM_FORMAT,
        };
        use scancraft_driver::{LightSource, TrackingMode, TurntableMode};
        use scancraft_io::capture::{CaptureEvent, CaptureSegment, TrackRow};
        let config = ScanConfig {
            light: LightSource::HybridHd,
            tracking: TrackingMode::Color,
            turntable_mode: TurntableMode::TurntableContinuous,
            color_texture: true,
            ..ScanConfig::default()
        };
        let alone = MockMotion {
            turntable_step_rad: 0.4f32.to_radians(),
            period_ms: 95,
            dark_platter: true,
            smooth_textured_vase: true,
            camera_distance_mm: Some(300.0),
            depth_noise_mm: 0.15,
            vase_offset_mm: [0.0, 0.0],
            texture_cell_mm: 6.0,
            texture_contrast: 0.4,
            part: MockPart { shape: MockShape::Vase, scale: 0.7, ..Default::default() },
            ..MockMotion::default()
        };
        let among = MockMotion { still_things: MOCK_STILL_THINGS, ..alone };
        let dir = std::env::temp_dir().join(format!("scancraft-replay-trial-pause-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let pause_after = 65u64;
        let (mut raw_main, mut raw_rgb, mut rows) = (Vec::new(), Vec::new(), Vec::new());
        for i in 1..=165u64 {
            let m = if i <= 50 { &among } else { &alone };
            let mut f = MockDevice::scan_frame(&config, m, i);
            let ms = 95 * i + if i > pause_after { 5_000 } else { 0 };
            f.timestamp_ms = ms;
            if let Some(c) = f.color.as_mut() {
                c.timestamp_ms = ms;
                raw_rgb.extend(encode_rgb_record(c));
            }
            raw_main.extend(encode_main_record(&f));
            rows.push(TrackRow { segment: 0, frame: f.frame_index, device_ms: ms, host_ms: ms, state: "tracking".into(), ..Default::default() });
        }
        std::fs::write(dir.join("raw.bin"), &raw_main).unwrap();
        std::fs::write(dir.join("raw_rgb.bin"), &raw_rgb).unwrap();
        let mut log = crate::capture::CaptureLog::default();
        log.calibration = vec![(MOCK_CALIBRATION_FILE.into(), serde_json::to_vec(&MockDevice::calibration()).unwrap())];
        log.record.raw_main = Some("raw.bin".into());
        log.record.raw_rgb = Some("raw_rgb.bin".into());
        log.record.scan_config = serde_json::to_value(&config).unwrap();
        let settings = serde_json::json!({
            "min_mm": 200.0,
            "max_mm": 600.0,
            "colour_geometry": 4,
            "hybrid_dots": scancraft_pipeline::hybrid_dots_record(scancraft_pipeline::hybrid_dots_default(true)),
            "hybrid_movement": true,
            "leave_out_still": true,
            "still_background": true,
        });
        log.record.settings = settings.clone();
        let paused_at = 95 * pause_after + 50;
        let resumed_at = 95 * (pause_after + 1) + 4_990;
        log.record.captures.push(CaptureSegment {
            recorded: Some(true),
            scan_config: log.record.scan_config.clone(),
            settings,
            stream: serde_json::json!({ "format": MOCK_STREAM_FORMAT }),
            events: vec![
                CaptureEvent { t_ms: paused_at, what: "paused".into() },
                CaptureEvent { t_ms: resumed_at, what: "resumed".into() },
            ],
            ..Default::default()
        });
        log.rows = rows;
        let run = replay_log(&log, &dir, 1, None, ReplayFrames::Logged, &ReplayTuning::default()).unwrap();
        let _ = std::fs::remove_dir_all(&dir);
        assert!(run.still_background_frames > 0, "the notice must fire during the still-things stretch");
        let kept_ids: std::collections::HashSet<u64> = run.tracker.keyframes().iter().filter(|k| !k.discarded).map(|k| k.id).collect();
        let kept_frames: Vec<u64> = run
            .rows
            .iter()
            .filter_map(|r| r.keyframe.filter(|id| kept_ids.contains(id)).map(|_| r.frame))
            .collect();
        eprintln!("replay pause during trial: still_bg_frames {} kept_frames {:?}", run.still_background_frames, kept_frames);
        assert!(!kept_frames.is_empty(), "the pass must recover after the pause");
        assert!(
            kept_frames.iter().all(|&f| f > pause_after),
            "unproven trial frames from <= {pause_after} must be dropped at the pause, got {kept_frames:?}"
        );
    }

    /// The simulator's platter was stopped with the capture for twelve seconds. Track Again (every
    /// recorded frame), the frames that the live run used and those that it only followed under an
    /// object mask have to be told, as the live run was.
    #[test]
    fn every_replay_goes_on_after_a_pause() {
        use scancraft_driver::mock::{encode_main_record, MockDevice, MockMotion, MOCK_CALIBRATION_FILE, MOCK_STREAM_FORMAT};
        use scancraft_driver::{LightSource, TrackingMode, TurntableMode};
        use scancraft_io::capture::{CaptureEvent, CaptureSegment, TrackRow};
        let config = ScanConfig {
            light: LightSource::FullFieldHd,
            tracking: TrackingMode::Feature,
            turntable_mode: TurntableMode::TurntableContinuous,
            color_texture: false,
            ..ScanConfig::default()
        };
        let motion = MockMotion { turntable_step_rad: 1f32.to_radians(), ..MockMotion::default() };
        let dir = std::env::temp_dir().join(format!("scancraft-replay-pause-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        // The capture's clock starts 700 ms after the scanner's.
        const LATE: u64 = 700;
        let (mut raw, mut rows) = (Vec::new(), Vec::new());
        for i in 1..=68u64 {
            let ms = 66 * i + if i > 60 { 12_000 } else { 0 } + LATE;
            let mut f = MockDevice::scan_frame(&config, &motion, i);
            (f.frame_index, f.timestamp_ms) = (ms / 66, ms);
            raw.extend(encode_main_record(&f));
            rows.push(TrackRow { segment: 0, frame: f.frame_index, device_ms: ms, host_ms: ms - LATE, state: "tracking".into(), ..Default::default() });
        }
        std::fs::write(dir.join("raw.bin"), &raw).unwrap();
        let mut log = crate::capture::CaptureLog::default();
        log.calibration = vec![(MOCK_CALIBRATION_FILE.into(), serde_json::to_vec(&MockDevice::calibration()).unwrap())];
        log.record.raw_main = Some("raw.bin".into());
        log.record.scan_config = serde_json::to_value(&config).unwrap();
        log.record.settings = serde_json::json!({ "min_mm": 150.0, "max_mm": 450.0 });
        let resumed = 66 * 61 + 11_990;
        log.record.captures.push(CaptureSegment {
            recorded: Some(true),
            scan_config: log.record.scan_config.clone(),
            stream: serde_json::json!({ "format": MOCK_STREAM_FORMAT }),
            events: vec![CaptureEvent { t_ms: 66 * 60 + 100, what: "paused".into() }, CaptureEvent { t_ms: resumed, what: "resumed".into() }],
            ..Default::default()
        });
        log.rows = rows;
        for which in [ReplayFrames::Logged, ReplayFrames::All] {
            let run = replay_log(&log, &dir, 1, None, which, &ReplayTuning::default()).unwrap();
            let states: Vec<&str> = run.rows[60..].iter().map(|r| r.state.as_str()).collect();
            assert!(states.iter().take(4).any(|s| *s != "lost"), "{which:?}: {states:?}");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Continued turntable pass recorded at place 111 (where fresh platter detection takes a plane
    /// 8 mm too low): replay hands session 0's platter region to session 1, so the replayed
    /// session places frames just as the live one does.
    #[test]
    fn continued_turntable_pass_replays_at_place_where_fresh_detection_picks_the_table() {
        use scancraft_driver::mock::{encode_main_record, MockDevice, MockMotion, MOCK_CALIBRATION_FILE, MOCK_STREAM_FORMAT};
        use scancraft_driver::{LightSource, TrackingMode, TurntableMode};
        use scancraft_io::capture::{CaptureSegment, TrackRow};
        let config = ScanConfig {
            light: LightSource::FullFieldHd,
            tracking: TrackingMode::Feature,
            turntable_mode: TurntableMode::TurntableContinuous,
            color_texture: false,
            ..ScanConfig::default()
        };
        let motion = MockMotion::default();
        let dir = std::env::temp_dir().join(format!("scancraft-replay-tt-continue-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let (mut raw, mut rows) = (Vec::new(), Vec::new());
        for i in 1..=150u64 {
            let f = MockDevice::scan_frame(&config, &motion, i);
            raw.extend(encode_main_record(&f));
            rows.push(TrackRow { segment: 0, frame: f.frame_index, device_ms: f.timestamp_ms, host_ms: f.timestamp_ms, state: "tracking".into(), ..Default::default() });
        }
        let seg1_offset = raw.len() as u64;
        for step in 0..20u64 {
            let mut f = MockDevice::scan_frame(&config, &motion, 111 + step);
            f.frame_index = step + 1;
            f.timestamp_ms = (step + 1) * motion.period_ms;
            raw.extend(encode_main_record(&f));
            rows.push(TrackRow { segment: 1, frame: f.frame_index, device_ms: f.timestamp_ms, host_ms: f.timestamp_ms, state: "tracking".into(), ..Default::default() });
        }
        std::fs::write(dir.join("raw.bin"), &raw).unwrap();
        let mut log = crate::capture::CaptureLog::default();
        log.calibration = vec![(MOCK_CALIBRATION_FILE.into(), serde_json::to_vec(&MockDevice::calibration()).unwrap())];
        log.record.raw_main = Some("raw.bin".into());
        log.record.scan_config = serde_json::to_value(&config).unwrap();
        log.record.settings = serde_json::json!({ "min_mm": 250.0, "max_mm": 500.0 });
        let seg = |continued: bool, raw_offset: u64| CaptureSegment {
            continued,
            locating: continued,
            recorded: Some(true),
            raw_offset,
            scan_config: log.record.scan_config.clone(),
            settings: log.record.settings.clone(),
            stream: serde_json::json!({ "format": MOCK_STREAM_FORMAT }),
            ..Default::default()
        };
        log.record.captures.push(seg(false, 0));
        log.record.captures.push(seg(true, seg1_offset));
        log.rows = rows;
        let run = replay_log(&log, &dir, 1, None, ReplayFrames::All, &ReplayTuning::default()).unwrap();
        let seg1: Vec<&TrackRow> = run.rows.iter().filter(|r| r.segment == 1).collect();
        let tracked = seg1.iter().filter(|r| r.state == "tracking" || r.state == "slow").count();
        assert!(tracked >= 10, "replayed continued session at place 111 must lock and track: {tracked} of {}", seg1.len());
        assert!(run.turntable_region.is_some());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn cg_tracker_spec_parses_and_refuses_unknown_keys() {
        let o = parse_cg_tracker("kappa=2.5,keep_share=0.5,fit_weight=8").unwrap();
        assert_eq!(o.kappa, Some(2.5));
        assert_eq!(o.keep_share, Some(0.5));
        let mut cfg = scancraft_slam::TrackerConfig::default();
        o.apply(&mut cfg);
        assert_eq!(cfg.joint_colour.kappa, 2.5);
        assert_eq!(cfg.joint_colour.keep_share, 0.5);
        assert_eq!(cfg.joint_colour.fit_weight, 8.0);
        // Untouched keys keep their defaults.
        let o = parse_cg_tracker("kappa=1.0").unwrap();
        let mut cfg = scancraft_slam::TrackerConfig::default();
        let default_keep = cfg.joint_colour.keep_share;
        o.apply(&mut cfg);
        assert_eq!(cfg.joint_colour.kappa, 1.0);
        assert_eq!(cfg.joint_colour.keep_share, default_keep);
        assert!(parse_cg_tracker("nonsense").is_err());
        assert!(parse_cg_tracker("kappa=abc").is_err());
        assert!(parse_cg_tracker("sigma_geo_mm=1").is_err());
        assert!(parse_cg_tracker("").is_err());
        for invalid in ["fit_weight=NaN", "fit_weight=inf", "fit_weight=0", "kappa=-1", "keep_share=1.1"] {
            assert!(parse_cg_tracker(invalid).is_err(), "{invalid}");
        }
    }

    /// The two real continued passes of 2026-12-10 (Cross Lines + Marker over USB; private
    /// recordings, never in the repository): `SCANCRAFT_CONTINUE_DIR` is the folder holding
    /// `pass-1` and `pass-2`. Live, the continued session fused from its first frame at the pose
    /// the first session had ended at. Replayed with the fix it must locate first: `locating`
    /// rows with nothing fused until a marker pose, and its surface on the first session's.
    #[test]
    #[ignore = "needs the private recordings (SCANCRAFT_CONTINUE_DIR)"]
    fn real_continued_passes_locate_before_they_fuse() {
        let Some(dir) = std::env::var_os("SCANCRAFT_CONTINUE_DIR").map(PathBuf::from) else { return };
        for id in [1u32, 2] {
            let live = crate::capture::read(&dir, id).expect("capture record");
            let stale = live.rows.iter().rev().find(|r| r.segment == 0 && r.has_pose()).map(|r| glam::Vec3::from(r.translation)).unwrap();
            let r = replay_pass(&dir, id, ReplayFrames::Logged).expect("replay");
            let seg1: Vec<&TrackRow> = r.rows.iter().filter(|row| row.segment == 1).collect();
            let lock = seg1.iter().position(|row| row.state == "tracking" || row.state == "slow").expect("session 1 locates");
            let states: std::collections::BTreeMap<&str, usize> = seg1[..lock].iter().fold(Default::default(), |mut m, row| {
                *m.entry(row.state.as_str()).or_default() += 1;
                m
            });
            let fused_before: u64 = seg1[..lock].iter().map(|row| row.new_points).sum();
            let at = glam::Vec3::from(seg1[lock].translation);
            let kf = r.tracker.keyframes();
            let n0 = r.session_frames[0];
            let world = |k: &[scancraft_slam::Keyframe]| -> Vec<glam::Vec3> { k.iter().filter(|k| !k.discarded).flat_map(|k| k.world_points()).map(|p| glam::Vec3::from(p.position)).collect() };
            let (a, b) = (world(&kf[..n0]), world(&kf[n0..]));
            let (d, far) = nearest_distances(&b, &a, 3.0);
            let q = |f: f32| d.get(((d.len() as f32 * f) as usize).min(d.len().saturating_sub(1))).copied().unwrap_or(f32::NAN);
            eprintln!(
                "pass {id}: session 1 {} rows, locked at row {lock} (device frame {}) {:.1} mm from where session 0 ended; before the lock {states:?}, {fused_before} points fused",
                seg1.len(),
                seg1[lock].frame,
                at.distance(stale)
            );
            eprintln!(
                "  session 1 surface ({} points) to session 0 ({} points): median {:.3} mm, 90 % {:.3} mm, {} of them farther than 3 mm (no overlap); stored frames {} + {}; live/replay {:?}",
                b.len(),
                a.len(),
                q(0.5),
                q(0.9),
                far,
                n0,
                kf.len() - n0,
                r.comparison
            );
            assert!(seg1[..lock].iter().all(|row| row.state == "locating" || row.state == "no_geometry"), "pass {id}: {states:?}");
            assert_eq!(fused_before, 0, "pass {id}: nothing fused before the lock");
            assert!(!b.is_empty() && q(0.5) < 0.5, "pass {id}: session 1 lies on session 0: median {:.3} mm", q(0.5));
        }
    }

    #[test]
    fn a_same_position_pass_replays_without_its_project_frame_seed() {
        // 2026-12-10 review: the replay handed a Same Position session's project-frame seed
        // markers to the marker tracker while the tracker (no placed passes to seed it with)
        // started in a frame of its own: two frames in one replayed model.
        use scancraft_io::capture::CaptureSegment;
        let seed = vec![[0.0, 0.0, 0.0, 6.0], [40.0, 0.0, 0.0, 6.0], [0.0, 40.0, 0.0, 6.0], [40.0, 40.0, 5.0, 6.0]];
        let mut previous = scancraft_markers::MarkerMap::new();
        for (i, m) in seed.iter().enumerate() {
            previous.add(glam::Vec3::new(m[0] + 100.0, m[1], m[2] + i as f32), m[3]);
        }
        let first = CaptureSegment { seeded: true, locating: true, seed_markers: seed.clone(), ..Default::default() };
        let continued = CaptureSegment { continued: true, locating: true, seed_markers: seed.clone(), ..Default::default() };
        // A Same Position pass: no project-frame seed; a continued session takes the replay's own map.
        assert!(session_marker_seed(Some(&first), None, true).is_none());
        let own = session_marker_seed(Some(&continued), Some(&previous), true).expect("the replay's own map");
        assert_eq!(own.positions(), previous.positions());
        let unseeded = CaptureSegment { continued: true, locating: true, ..Default::default() };
        assert!(session_marker_seed(Some(&unseeded), Some(&previous), true).is_none(), "live located without markers");
        // Any other pass: the recorded seed, in the pass's own frame.
        let kept = session_marker_seed(Some(&continued), Some(&previous), false).expect("the recorded seed");
        assert_eq!(kept.positions()[0], glam::Vec3::ZERO);
    }

    #[test]
    fn sessions_that_recorded_nothing_take_no_bytes_of_the_recording() {
        use scancraft_io::capture::{CaptureRecord, CaptureSegment};
        let dir = std::env::temp_dir().join(format!("scancraft-spans-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("raw.bin"), vec![0u8; 1000]).unwrap();
        std::fs::write(dir.join("raw_rgb.bin"), vec![0u8; 300]).unwrap();
        std::fs::write(dir.join("raw-2.bin"), vec![0u8; 500]).unwrap();
        let rec = |main: bool, rgb: bool, offset: u64, rgb_offset: u64| CaptureSegment { recorded: Some(main), rgb_recorded: Some(rgb), raw_offset: offset, raw_rgb_offset: rgb_offset, ..Default::default() };
        // Session 0 recorded both streams; session 1 nothing (offsets 0); session 2 the main
        // stream only, into a file of its own.
        let mut record = CaptureRecord { raw_main: Some("raw.bin".into()), raw_rgb: Some("raw_rgb.bin".into()), ..Default::default() };
        record.captures = vec![rec(true, true, 0, 0), rec(false, false, 0, 0), CaptureSegment { raw_file: Some("raw-2.bin".into()), ..rec(true, false, 0, 0) }];
        let spans = session_spans(&record, &dir);
        assert_eq!(spans[0], (Some((dir.join("raw.bin"), 0, 1000)), Some((dir.join("raw_rgb.bin"), 0, 300))));
        assert_eq!(spans[1], (None, None));
        assert_eq!(spans[2], (Some((dir.join("raw-2.bin"), 0, 500)), None));
        // Colour on, then off, main stream appended: each session gets only its own bytes.
        record.captures = vec![rec(true, true, 0, 0), rec(true, false, 600, 0)];
        let spans = session_spans(&record, &dir);
        assert_eq!(spans[0], (Some((dir.join("raw.bin"), 0, 600)), Some((dir.join("raw_rgb.bin"), 0, 300))));
        assert_eq!(spans[1], (Some((dir.join("raw.bin"), 600, 1000)), None));
        // A finished session ends after the bytes it wrote.
        record.captures[0].recording = serde_json::json!({ "bytes_written": 550, "finished": true });
        assert_eq!(session_spans(&record, &dir)[0].0, Some((dir.join("raw.bin"), 0, 550)));
        // A record of the first version (no `recorded`): its counters say it.
        let mut old = CaptureRecord { raw_main: Some("raw.bin".into()), ..Default::default() };
        old.captures = vec![CaptureSegment { recording: serde_json::json!({ "bytes_written": 1000 }), ..Default::default() }, CaptureSegment::default()];
        assert_eq!(session_spans(&old, &dir)[0].0, Some((dir.join("raw.bin"), 0, 1000)));
        assert_eq!(session_spans(&old, &dir)[1].0, None);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_pass_replays_with_the_fusion_it_was_captured_with() {
        use scancraft_io::capture::{CaptureRecord, CaptureSegment};
        let session = |settings: serde_json::Value| CaptureSegment { settings, ..Default::default() };
        let mut record = CaptureRecord { settings: serde_json::json!({ "min_mm": 150.0 }), ..Default::default() };
        assert!(!recorded_one_layer(&record), "no session list: a record of the first version");
        record.captures = vec![session(serde_json::json!({ "one_layer_fusion": false })), session(serde_json::json!({ "one_layer_fusion": true }))];
        assert!(!recorded_one_layer(&record), "the pass keeps the rule it was started with when it is continued");
        record.captures[0] = session(serde_json::json!({ "one_layer_fusion": true, "hybrid_dots": "weak_fringes" }));
        assert!(recorded_one_layer(&record));
        record.captures[0] = session(serde_json::json!({ "min_mm": 150.0 }));
        assert!(!recorded_one_layer(&record), "captured before the rule");
    }

    #[test]
    fn a_session_replays_with_the_colour_geometry_version_it_ran_with_and_an_old_one_off() {
        use scancraft_io::capture::CaptureSegment;
        let record = |v: Option<u8>| CaptureSegment {
            settings: match v {
                Some(v) => serde_json::json!({ "colour_geometry_version": v }),
                None => serde_json::json!({ "min_mm": 150.0 }),
            },
            ..Default::default()
        };
        let off = scancraft_pipeline::ColourGeometryOptions::off();
        assert_eq!(session_colour_geometry(None).unwrap(), off, "no session: off");
        assert_eq!(session_colour_geometry(Some(&record(None))).unwrap(), off, "no field: captured before the versions");
        assert_eq!(session_colour_geometry(Some(&record(Some(0)))).unwrap(), off);
        assert_eq!(
            session_colour_geometry(Some(&record(Some(1)))).unwrap(),
            scancraft_pipeline::ColourGeometryOptions::recommended()
        );
        assert!(session_colour_geometry(Some(&record(Some(7)))).is_err(), "an unknown version fails the replay, not silently off");
    }

    #[test]
    fn a_session_replays_with_the_dot_range_it_ran_with_and_an_old_one_with_the_scans() {
        let session = |settings: serde_json::Value| scancraft_io::capture::CaptureSegment { settings, ..Default::default() };
        assert!(session_wide_dots(Some(&session(serde_json::json!({ "wide_dots": true })))));
        assert!(!session_wide_dots(Some(&session(serde_json::json!({ "wide_dots": false })))));
        assert!(!session_wide_dots(Some(&session(serde_json::json!({ "min_mm": 200.0 })))));
        assert!(!session_wide_dots(None));
        assert!(session_dot_place(Some(&session(serde_json::json!({ "wide_dots": true, "dot_place": true })))));
        assert!(!session_dot_place(Some(&session(serde_json::json!({ "wide_dots": true })))));
        assert!(session_support_check(Some(&session(serde_json::json!({ "support_check": true })))));
        assert!(!session_support_check(Some(&session(serde_json::json!({ "min_mm": 200.0 })))));
        assert!(!session_support_check(None));
        assert!(session_leave_out_still(Some(&session(serde_json::json!({ "leave_out_still": true })))));
        assert!(!session_leave_out_still(Some(&session(serde_json::json!({ "min_mm": 200.0 })))));
    }

    #[test]
    fn a_session_replays_with_the_still_background_notice_it_ran_with_and_an_old_one_off() {
        let session = |settings: serde_json::Value| scancraft_io::capture::CaptureSegment { settings, ..Default::default() };
        assert!(session_still_background(Some(&session(serde_json::json!({ "still_background": true })))));
        assert!(!session_still_background(Some(&session(serde_json::json!({ "still_background": false })))));
        assert!(!session_still_background(Some(&session(serde_json::json!({ "min_mm": 200.0 })))), "captured before the rule");
        assert!(!session_still_background(None), "no session: off");
    }

    #[test]
    fn a_session_replays_with_the_line_piece_rules_it_ran_with_and_an_old_one_without() {
        use scancraft_driver::{LightSource, ObjectType, ScanConfig, TrackingMode};
        use scancraft_io::capture::CaptureSegment;
        let dark = ScanConfig { light: LightSource::CrossLines, object: ObjectType::Dark, tracking: TrackingMode::Marker, ..ScanConfig::default() };
        // Written by a session that ran with the rules, with them off, and by an older build.
        let record = |requested: bool| CaptureSegment { settings: serde_json::json!({ "min_mm": 150.0, "marker_line_pieces": scancraft_pipeline::marker_line_pieces_record(&dark, requested) }), ..Default::default() };
        let old = CaptureSegment { settings: serde_json::json!({ "min_mm": 150.0, "max_mm": 450.0 }), ..Default::default() };
        if scancraft_markers::line_pieces_env() == scancraft_markers::LinePiecesEnv::Unset {
            assert!(session_line_pieces(Some(&record(true))));
            assert!(!session_line_pieces(Some(&record(false))));
        }
        assert!(!session_line_pieces(Some(&old)), "no key: captured before the rules");
        assert!(!session_line_pieces(None));
        // What the replay then runs: the old pass gets the detector of before the rules.
        let tracker = |segment: &CaptureSegment| scancraft_pipeline::marker_config(dark.light, dark.object, session_line_pieces(Some(segment)));
        assert_eq!(tracker(&old), scancraft_markers::MarkerTrackerConfig::cross_lines_dark().without_line_pieces());
        assert!(!tracker(&old).line_pieces_on());
    }

    #[test]
    fn a_laser_session_replays_with_the_planes_it_started_with_never_the_local_cache() {
        use scancraft_pipeline::LaserPlanesChoice;
        let planes = scancraft_laser::planes::LaserPlaneSet::default();
        let mut log = crate::capture::CaptureLog::default();
        log.record.captures.push(Default::default());
        log.record.captures.push(Default::default());
        log.set_laser_planes(0, &scancraft_laser::PlanesOrigin::Cache("C:/x/laser_planes_cross_1.json".into()), Some(&planes));
        log.set_laser_planes(1, &scancraft_laser::PlanesOrigin::Online, None);
        assert!(log.record.calibration.contains(&"laser_planes-0.json".to_string()), "the planes go with the calibration files");
        assert_eq!(log.record.captures[0].laser_planes["origin"], "cache");
        assert!(!log.record.captures[0].laser_planes.to_string().contains("C:/x"), "no local path in the record");
        let marker = ScanConfig { light: scancraft_driver::LightSource::CrossLines, tracking: scancraft_driver::TrackingMode::Marker, ..ScanConfig::default() };
        let dots = ScanConfig { light: scancraft_driver::LightSource::CrossLines, tracking: scancraft_driver::TrackingMode::Feature, ..ScanConfig::default() };
        assert!(matches!(laser_choice(log.record.captures.first(), &log.calibration, &dots), LaserPlanesChoice::Given(p) if p == planes));
        // A record that says the session calibrated online replays that way, whatever the tracking.
        assert!(matches!(laser_choice(log.record.captures.get(1), &log.calibration, &dots), LaserPlanesChoice::Online));
        assert!(matches!(laser_choice(log.record.captures.get(1), &log.calibration, &marker), LaserPlanesChoice::Online));
        // A record without the information (older captures): calibrated online, not the cache —
        // except a dot-tracked session under today's rules: it names no planes because it had
        // none and fused no lines, so the replay gives none either.
        assert!(matches!(laser_choice(None, &[], &marker), LaserPlanesChoice::Online));
        assert!(matches!(laser_choice(None, &[], &dots), LaserPlanesChoice::NoPlanes));
    }

    /// A real POP 4 recording (made with `SCANCRAFT_RECORD_DIR` before capture records existed)
    /// replayed through the pass replay: wrapped as a pass with a capture record that names the
    /// recording and the calibration, decoded with the driver's offline decoder, tracked twice
    /// with the same result. `SCANCRAFT_POP4_RECORDING=<pop4_*.bin>`,
    /// `SCANCRAFT_POP4_CAMPARAM=<camparam.yaml of that scanner>` (Full-field HD, Feature).
    #[test]
    #[ignore = "needs a POP 4 recording: SCANCRAFT_POP4_RECORDING, SCANCRAFT_POP4_CAMPARAM"]
    fn a_pop4_recording_replays_as_a_pass_and_twice_the_same() {
        let rec = PathBuf::from(std::env::var("SCANCRAFT_POP4_RECORDING").expect("SCANCRAFT_POP4_RECORDING"));
        let cam = std::fs::read(std::env::var("SCANCRAFT_POP4_CAMPARAM").expect("SCANCRAFT_POP4_CAMPARAM")).unwrap();
        let dir = std::env::temp_dir().join(format!("scancraft-pop4-replay-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut log = crate::capture::CaptureLog::default();
        let config = ScanConfig::default();
        log.record.scan_config = serde_json::to_value(&config).unwrap();
        log.record.settings = serde_json::json!({ "min_mm": 250.0, "max_mm": 500.0 });
        log.record.raw_main = Some(std::path::absolute(&rec).unwrap().display().to_string());
        log.record.calibration = vec!["camparam.yaml".into()];
        log.calibration = vec![("camparam.yaml".into(), scancraft_driver_revopoint::calibration::redact_serial(&cam, ""))];
        log.record.captures.push(scancraft_io::capture::CaptureSegment {
            stream: serde_json::json!({ "format": scancraft_driver_revopoint::offline::STREAM_FORMAT }),
            scan_config: log.record.scan_config.clone(),
            ..Default::default()
        });
        crate::capture::write(&dir, 1, &mut log).unwrap();
        let a = replay_pass(&dir, 1, ReplayFrames::All).unwrap();
        let count = |s: &str| a.rows.iter().filter(|r| r.state == s).count();
        let span_s = (a.rows.last().unwrap().device_ms - a.rows[0].device_ms) as f64 / 1000.0;
        let bytes = std::fs::metadata(&rec).unwrap().len() as f64;
        println!(
            "POP 4 recording: {} frames decoded over {span_s:.1} s ({:.1} MB/s), {} tracking, {} slow, {} lost, {} points",
            a.decoded,
            bytes / 1e6 / span_s.max(1e-3),
            count("tracking"),
            count("slow"),
            count("lost"),
            a.tracker.fused_points().len()
        );
        assert!(a.decoded > 20 && count("tracking") * 2 > a.decoded, "{} of {} tracked", count("tracking"), a.decoded);
        // The first replay as the "live" log: a second one gives the same poses.
        log.rows = a.rows.clone();
        crate::capture::write(&dir, 1, &mut log).unwrap();
        let b = replay_pass(&dir, 1, ReplayFrames::Logged).unwrap();
        let c = b.comparison.unwrap();
        println!("second replay against the first: {c:?}");
        assert!(b.missing == 0 && c.frames + 2 >= a.rows.len() && c.max_translation_mm < 0.05 && c.state_differs == 0, "{c:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The `usb-pop4-v1` test set (`testdata/README.md`): three passes the app recorded over USB on
    /// a turning turntable replay to the poses of the live run. Covers the USB frame decoding of the
    /// laser (YUY2 raw pair) and VCSEL (slot pair) streams, line geometry, the marker tracker on a
    /// moving scene and host stereo. On Windows the marker passes replay within 0.0001 mm and VCSEL
    /// within 0.01 mm / 0.003 deg (host stereo); the limits
    /// leave room for another platform's floating point.
    /// A scratch project with pass 1 = the pass folder `src` (its recordings referenced, not
    /// copied), its tracking set to `tracking` in every place the replay reads it.
    fn scratch_project(src: &std::path::Path, root: &std::path::Path, name: &str, tracking: &str) -> PathBuf {
        let project = root.join(name);
        let pass = project.join(scancraft_io::project::pass_dir(1));
        std::fs::create_dir_all(pass.join("calibration")).unwrap();
        for entry in std::fs::read_dir(src.join("calibration")).unwrap() {
            let entry = entry.unwrap();
            if entry.path().is_file() {
                std::fs::copy(entry.path(), pass.join("calibration").join(entry.file_name())).unwrap();
            }
        }
        std::fs::copy(src.join("tracking.csv"), pass.join("tracking.csv")).unwrap();
        let mut record: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(src.join("capture.json")).unwrap()).unwrap();
        record["raw_main"] = serde_json::Value::String(src.join("raw.bin").to_string_lossy().into_owned());
        record["raw_rgb"] = serde_json::Value::String(src.join("raw_rgb.bin").to_string_lossy().into_owned());
        record["scan_config"]["tracking"] = serde_json::Value::String(tracking.into());
        for c in record["captures"].as_array_mut().unwrap() {
            c["scan_config"]["tracking"] = serde_json::Value::String(tracking.into());
        }
        std::fs::write(pass.join("capture.json"), serde_json::to_string_pretty(&record).unwrap()).unwrap();
        project
    }

    fn tracked(rows: &[TrackRow]) -> usize {
        rows.iter().filter(|r| matches!(r.state.as_str(), "tracking" | "slow")).count()
    }

    /// Global Marker over USB, offline (report `docs/reports/2026-12-11-usb-missing-modes.md`
    /// item 2): the driver side is the Full-field + Marker stream, so a recorded Full-field +
    /// Marker USB pass replays through both host steps. Step 1 = a marker map capture
    /// (`GlobalMarkerStep::CaptureMap`, markers only, refined and stored as the app does); step 2
    /// = the same recording tracked against that stored map (`Track`, picked by the replay from
    /// `pass-1/marker_map.json`). Also the plain Global Marker pass without a map (`Build`).
    /// `SCANCRAFT_FF_MARKER_PASS` = a pass folder (raw.bin, capture.json, tracking.csv,
    /// calibration/), e.g. the 2026-12-11 USB pass; nothing of it is changed.
    #[test]
    #[ignore = "needs a Full-field + Marker USB pass: SCANCRAFT_FF_MARKER_PASS"]
    fn global_marker_steps_replay_on_a_usb_full_field_marker_pass() {
        let Some(src) = std::env::var_os("SCANCRAFT_FF_MARKER_PASS").map(PathBuf::from) else {
            eprintln!("SCANCRAFT_FF_MARKER_PASS is not set: skipped");
            return;
        };
        let root = std::env::temp_dir().join(format!("scancraft-global-marker-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        // As recorded: Marker tracking.
        let marker = replay_pass(&scratch_project(&src, &root, "marker", "Marker"), 1, ReplayFrames::Logged).unwrap();
        // Global Marker without a stored map: the growing map (`Build`), surface fused.
        let build = replay_pass(&scratch_project(&src, &root, "build", "GlobalMarker"), 1, ReplayFrames::Logged).unwrap();
        // Step 1: the marker map capture.
        let handles = std::sync::Mutex::new(None);
        let to_capture = |o: &mut scancraft_pipeline::PipelineOptions| o.global_markers = scancraft_pipeline::GlobalMarkerStep::CaptureMap;
        let keep = |p: &scancraft_pipeline::PassPipeline| *handles.lock().unwrap() = p.marker_handles();
        let capture_tuning = ReplayTuning { pipeline: Some(&to_capture), pipeline_made: Some(&keep), ..Default::default() };
        let capture = replay_pass_tuned(&scratch_project(&src, &root, "capture", "GlobalMarker"), 1, ReplayFrames::Logged, &capture_tuning).unwrap();
        let (map, observations) = handles.lock().unwrap().take().expect("the capture's marker tracker");
        let (stored, report) = scancraft_markers::StoredMarkerMap::captured("usb ff map", &map, &observations);
        println!("step 1: {} markers, refine {:.3} -> {:.3} mm, {} outliers, {} pruned, usable {}", stored.len(), report.rms_before_mm, report.rms_after_mm, report.outliers, report.pruned, stored.usable());
        assert!(stored.usable(), "the captured map has too few markers: {}", stored.len());
        // Step 2: the same recording tracked against the stored map.
        let track_project = scratch_project(&src, &root, "track", "GlobalMarker");
        std::fs::write(track_project.join(crate::project::marker_map_path(1)), serde_json::to_string_pretty(&stored).unwrap()).unwrap();
        let track = replay_pass(&track_project, 1, ReplayFrames::Logged).unwrap();
        let n = marker.rows.len().max(1) as f32;
        for (name, r) in [("marker", &marker), ("build", &build), ("capture", &capture), ("track", &track)] {
            r.tracker.flush();
            println!("{name}: rows {} tracked {} ({:.1} %), fused points {}", r.rows.len(), tracked(&r.rows), 100.0 * tracked(&r.rows) as f32 / n, r.tracker.fused_points().len());
        }
        let vs_marker = compare(&marker.rows, &track.rows);
        println!("step 2 against the Marker replay: {vs_marker:?}");
        assert!(tracked(&track.rows) as f32 >= 0.9 * tracked(&marker.rows) as f32, "step 2 tracks clearly fewer frames than Marker");
        assert!(tracked(&build.rows) as f32 >= 0.9 * tracked(&marker.rows) as f32, "Build tracks clearly fewer frames than Marker");
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    #[ignore = "needs the usb-pop4-v1 test set: SCANCRAFT_USB_DATA"]
    fn usb_recordings_replay_to_the_live_poses() {
        let Some(set) = std::env::var_os("SCANCRAFT_USB_DATA").map(PathBuf::from) else {
            eprintln!("SCANCRAFT_USB_DATA is not set (tools/testdata/fetch.sh usb-pop4-v1): skipped");
            return;
        };
        // (folder, pass, frames the live run processed)
        for (name, pass, frames) in [("cross-marker", 2, 120), ("single-marker", 2, 117), ("vcsel-feature", 2, 20)] {
            let r = replay_pass(&set.join(name), pass, ReplayFrames::Logged).unwrap_or_else(|e| panic!("{name}: {e}"));
            let c = r.comparison.unwrap_or_else(|| panic!("{name}: no live log to compare with"));
            println!("{name}: {c:?}, {} missing", r.missing);
            assert_eq!(r.missing, 0, "{name}: logged frames missing from the recording");
            assert_eq!(c.frames, frames, "{name}: frames compared");
            assert_eq!(c.state_differs, 0, "{name}: {c:?}");
            assert!(c.max_translation_mm < 0.1 && c.max_rotation_deg < 0.05, "{name}: {c:?}");
        }
    }
}

#[test]
#[ignore = "requires a private recording and a separate output directory"]
fn replay_local_recording() {
    let dir = std::path::PathBuf::from(std::env::var("SCANCRAFT_REPLAY_PROJECT").unwrap());
    let out = std::path::PathBuf::from(std::env::var("SCANCRAFT_REPLAY_OUT").unwrap());
    let id = std::env::var("SCANCRAFT_REPLAY_ID").unwrap().parse().unwrap();
    // Optional (S6): SCANCRAFT_REPLAY_COLOUR_GEOMETRY overrides the recorded colour-geometry
    // version with a spec (e.g. "anchor,edge"); SCANCRAFT_REPLAY_COLOUR_DIAG writes the per-frame
    // colour_diag.csv, SCANCRAFT_REPLAY_CG_TRACKER takes a `--cg-tracker` spec ("fit_weight=32").
    // Without them the replay behaves exactly as before.
    let cg = std::env::var("SCANCRAFT_REPLAY_COLOUR_GEOMETRY").ok();
    let diag = std::env::var("SCANCRAFT_REPLAY_COLOUR_DIAG").ok().map(std::path::PathBuf::from);
    let cg_tracker = std::env::var("SCANCRAFT_REPLAY_CG_TRACKER").ok();
    scancraft_core::prof::set_enabled(std::env::var_os("SCANCRAFT_PROFILE").is_some());
    assert_eq!(replay_pass_cli(&dir, id, false, Some(&out), cg.as_deref(), diag.as_deref(), cg_tracker.as_deref(), false, None), 0);
    for (n, c, ms) in scancraft_core::prof::take_report() {
        eprintln!("PROF {n} calls {c} total {ms:.0} ms mean {:.2}", ms / c as f64);
    }
}


/// What the owner of a recording knows about single frames, checked by the recorded-tracking audit
/// independently of the tracker's own limits.
#[cfg(test)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FrameExpectation {
    /// The frame must not have been fused (stored as a keyframe or merged).
    NotFused,
    /// Tentative and accepted poses must stay near the trusted live pose.
    NearLive,
    /// Only constrain the pose if geometry was stored or merged.
    FusedNearLive,
    /// The tracker must have placed the frame (state tracking or slow, not a tentative re-lock).
    Accepted,
}

/// One frame the owner judged: its device time, and the capture segment (session) when the
/// device time alone is not unique (a continued or re-started pass restarts the device clock).
#[cfg(test)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct FrameKey {
    segment: Option<u32>,
    device_ms: u64,
}

/// Parses the expectations text: one `<device_ms> not_fused` or `<device_ms> accepted` per line
/// (`<segment>:<device_ms>` to name the capture segment), blank lines and `#` comments allowed.
#[cfg(test)]
fn parse_tracking_expectations(text: &str) -> Result<Vec<(FrameKey, FrameExpectation)>, String> {
    let mut out = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let mut parts = line.split_whitespace();
        let (Some(ms), Some(what), None) = (parts.next(), parts.next(), parts.next()) else {
            return Err(format!("line {}: expected `<device_ms> not_fused|accepted|near_live|fused_near_live`, got `{line}`", n + 1));
        };
        let (segment, ms_text) = match ms.split_once(':') {
            Some((seg, rest)) => (Some(seg.parse::<u32>().map_err(|_| format!("line {}: `{seg}` is not a segment number", n + 1))?), rest),
            None => (None, ms),
        };
        let ms = FrameKey { segment, device_ms: ms_text.parse::<u64>().map_err(|_| format!("line {}: `{ms_text}` is not a device time in ms", n + 1))? };
        let what = match what {
            "not_fused" => FrameExpectation::NotFused,
            "near_live" => FrameExpectation::NearLive,
            "fused_near_live" => FrameExpectation::FusedNearLive,
            "accepted" => FrameExpectation::Accepted,
            other => return Err(format!("line {}: unknown expectation `{other}` (not_fused, accepted, near_live or fused_near_live)", n + 1)),
        };
        out.push((ms, what));
    }
    Ok(out)
}

/// The problems the expectations find in `rows` (empty when they all hold). `merged` is the set of
/// (segment, frame) the tracker finished merging; a keyframe on the row counts as fused too.
#[cfg(test)]
fn check_tracking_expectations(
    rows: &[scancraft_io::capture::TrackRow],
    merged: &std::collections::HashSet<(u32, u64)>,
    live: &[scancraft_io::capture::TrackRow],
    expectations: &[(FrameKey, FrameExpectation)],
) -> Vec<String> {
    let mut problems = Vec::new();
    for &(key, what) in expectations {
        let ms = key.device_ms;
        let hits: Vec<_> = rows.iter().filter(|r| r.device_ms == ms && key.segment.is_none_or(|s| s == r.segment)).collect();
        if hits.is_empty() {
            problems.push(format!("{ms}: no replayed frame has this device time{}", key.segment.map_or(String::new(), |s| format!(" in segment {s}"))));
        }
        // A device time that more than one frame (of different segments) has is no single frame:
        // the expectation must name its segment, or it would be checked against the wrong one.
        if key.segment.is_none() && hits.iter().any(|r| r.segment != hits[0].segment) {
            problems.push(format!("{ms}: more than one segment has a frame at this device time, name it as `<segment>:{ms}`"));
            continue;
        }
        for row in hits {
            let fused = row.keyframe.is_some() || merged.contains(&(row.segment, row.frame));
            let placed = matches!(row.state.as_str(), "tracking" | "slow") && !row.relocalized;
            match what {
                FrameExpectation::NearLive | FrameExpectation::FusedNearLive
                    if fused || (what == FrameExpectation::NearLive && (placed || row.relocalized)) =>
                {
                    let references: Vec<_> = live.iter().filter(|r| r.segment == row.segment && r.device_ms == ms).collect();
                    let [reference] = references.as_slice() else {
                        problems.push(format!("{ms}: need exactly one live reference pose"));
                        continue;
                    };
                    let mm = glam::Vec3::from(reference.translation).distance(row.translation.into());
                    let deg = glam::Quat::from_array(reference.rotation).angle_between(glam::Quat::from_array(row.rotation)).to_degrees();
                    // Audit tolerance independent of the runtime gates.
                    if !matches!(reference.state.as_str(), "tracking" | "slow") || !(mm <= 25.0 && deg <= 8.6) {
                        problems.push(format!("{ms}: outside trusted live pose ({mm:.1} mm, {deg:.1} deg, fused={fused})"));
                    }
                }
                FrameExpectation::NotFused if fused => problems.push(format!("{ms}: expected not fused, but it was fused (state {})", row.state)),
                FrameExpectation::Accepted if !placed => problems.push(format!("{ms}: expected accepted, but the state is {} (relocalized {})", row.state, row.relocalized)),
                _ => {}
            }
        }
    }
    problems
}

/// Longest device time credited to the step ceiling: a gap beyond it is a loss (and a
/// re-location), not a stretch of motion.
#[cfg(test)]
const CEILING_CREDIT_MS: u64 = 1000;

/// The ceiling for the step between two fused frames, fixed here and not read from the tracker:
/// 20 mm and 10 degrees plus 400 mm/s and 200 degrees/s of the device time between them, the time
/// credited up to one second (real handheld motion stays well inside; 20 mm of margin for the
/// frame spacing and pose noise). So a 474 mm wrong re-location 600 ms after the last fused frame
/// (ceiling 260 mm) is caught, where 80 mm per started 100 ms let it through.
#[cfg(test)]
fn fused_step_ceiling(dt_ms: u64) -> (f32, f32) {
    let seconds = dt_ms.min(CEILING_CREDIT_MS) as f32 / 1000.0;
    (20.0 + 400.0 * seconds, 10.0 + 200.0 * seconds)
}

/// What is wrong with fusing `pose` at `ms` after a fused frame at `previous` (`None` when fine).
/// Within [`CEILING_CREDIT_MS`] the ceiling holds whatever happened in between. After a longer gap
/// the scanner may have been carried anywhere: the step then needs a confirmed re-location since
/// the earlier fused frame (`relocated`), and none at all is a problem beyond the ceiling.
#[cfg(test)]
fn fused_step_problem(previous: (u64, &scancraft_core::Transform), ms: u64, pose: &scancraft_core::Transform, relocated: bool) -> Option<String> {
    let dt = ms.saturating_sub(previous.0);
    let (max_mm, max_deg) = fused_step_ceiling(dt);
    let mm = previous.1.translation.distance(pose.translation);
    let deg = previous.1.rotation.angle_between(pose.rotation).to_degrees();
    if mm <= max_mm && deg <= max_deg {
        return None;
    }
    if dt > CEILING_CREDIT_MS && relocated {
        return None;
    }
    let why = if dt > CEILING_CREDIT_MS { "after a long gap without a confirmed re-location" } else { "within one second" };
    Some(format!(
        "{ms}: fused {mm:.0} mm / {deg:.0} deg from the fused frame at {}, {why} (ceiling {max_mm:.0} mm / {max_deg:.0} deg)",
        previous.0
    ))
}

/// The counts and problems of the recorded-tracking audit.
#[cfg(test)]
#[derive(Default, Debug)]
struct TrackingAudit {
    accepted: usize,
    refused: usize,
    fused: usize,
    problems: Vec<String>,
}

/// Checks a replay's rows against what the registration gates promise, independently of the
/// tracker's constants where it can: fusion only at a placed, confirmed pose with the support
/// limit met, no unconfirmed jump, and [`fused_step_problem`] between fused frames.
/// `registration_audit` is (support limit, confirmed re-location) per row.
#[cfg(test)]
fn audit_tracking(
    rows: &[scancraft_io::capture::TrackRow],
    registration_audit: &[(usize, bool)],
    merged_frames: &std::collections::HashSet<(u32, u64)>,
) -> TrackingAudit {
    let mut audit = TrackingAudit::default();
    let mut previous_accepted: Option<(u64, scancraft_core::Transform)> = None;
    let mut previous_fused: Option<(u64, scancraft_core::Transform)> = None;
    let mut relocated_since_fusion = false;
    let mut previous_segment = None;
    for (row, &(limit, confirmed)) in rows.iter().zip(registration_audit) {
        if previous_segment != Some(row.segment) {
            previous_segment = Some(row.segment);
            previous_accepted = None;
            previous_fused = None;
            relocated_since_fusion = false;
        }
        let placed = matches!(row.state.as_str(), "tracking" | "slow");
        let merged = row.keyframe.is_some() || merged_frames.contains(&(row.segment, row.frame));
        if merged && !(placed && !row.relocalized) {
            audit.problems.push(format!("{}: fusion at an unconfirmed pose", row.device_ms));
        }
        if !placed {
            audit.refused += 1;
            continue;
        }
        audit.accepted += 1;
        relocated_since_fusion |= confirmed;
        let pose = scancraft_core::Transform::from_rotation_translation(glam::Quat::from_array(row.rotation), glam::Vec3::from_array(row.translation));
        let check_step = |problems: &mut Vec<String>, previous: Option<(u64, scancraft_core::Transform)>, allowed: bool| {
            if let Some((ms, previous_pose)) = previous {
                if row.device_ms.checked_sub(ms).is_some_and(|dt| dt <= scancraft_slam::MAX_QUICK_STEP_MS)
                    && !allowed
                    && scancraft_slam::large_pose_step(&previous_pose, &pose)
                {
                    problems.push(format!("{}: unconfirmed pose jump from {ms}", row.device_ms));
                }
            }
        };
        check_step(&mut audit.problems, previous_accepted, confirmed);
        previous_accepted = Some((row.device_ms, pose));
        if merged {
            audit.fused += 1;
            if row.inliers < limit as u64 {
                audit.problems.push(format!("{}: fused with {} inliers, required {limit}", row.device_ms, row.inliers));
            }
            check_step(&mut audit.problems, previous_fused, relocated_since_fusion);
            if let Some((ms, previous_pose)) = previous_fused {
                audit.problems.extend(fused_step_problem((ms, &previous_pose), row.device_ms, &pose, relocated_since_fusion));
            }
            previous_fused = Some((row.device_ms, pose));
            relocated_since_fusion = false;
        }
    }
    audit
}

#[cfg(test)]
fn load_tracking_expectations(
    pass: &std::path::Path,
    requested: Option<&std::path::Path>,
) -> Result<Vec<(FrameKey, FrameExpectation)>, String> {
    let read = |p: &std::path::Path| std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()));
    let mut found = None;
    for name in ["tracking-expect.txt", "tracking_expect.txt"] {
        let path = pass.join(name);
        if path.try_exists().map_err(|e| format!("{}: {e}", path.display()))? {
            let text = read(&path)?;
            if found.as_ref().is_some_and(|previous| previous != &text) {
                return Err("tracking-expect.txt and tracking_expect.txt disagree".into());
            }
            found = Some(text);
        }
    }
    if let Some(path) = requested {
        found = Some(read(path)?);
    }
    let Some(text) = found else { return Ok(Vec::new()) };
    let entries = parse_tracking_expectations(&text)?;
    if entries.is_empty() {
        return Err("empty tracking expectations file".into());
    }
    Ok(entries)
}

#[test]
fn tracking_expectation_files_are_unambiguous() {
    let dir = std::env::temp_dir().join(format!("scancraft-expected-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let a = dir.join("tracking-expect.txt");
    let b = dir.join("tracking_expect.txt");
    let load = || load_tracking_expectations(&dir, None);
    assert!(load().unwrap().is_empty());
    assert!(load_tracking_expectations(&dir, Some(&a)).is_err());
    std::fs::write(&a, "1 accepted").unwrap();
    assert_eq!(load().unwrap().len(), 1);
    assert!(load_tracking_expectations(&dir, Some(&b)).is_err());
    std::fs::write(&b, "1 accepted").unwrap();
    assert_eq!(load().unwrap().len(), 1);
    std::fs::write(&a, "1 not_fused").unwrap();
    assert!(load_tracking_expectations(&dir, Some(&a)).is_err());
    std::fs::remove_file(a).unwrap();
    assert_eq!(load().unwrap().len(), 1);
    std::fs::remove_file(b).unwrap();
    std::fs::remove_dir(dir).unwrap();
}

#[test]
#[ignore = "set SCANCRAFT_TRACKING_PASS to the recorded pass-N folder"]
fn recorded_tracking_respects_registration_gates() {
    let Some(pass) = std::env::var_os("SCANCRAFT_TRACKING_PASS") else {
        eprintln!("SCANCRAFT_TRACKING_PASS is unset. Skipping recorded tracking verification.");
        return;
    };
    let pass = std::path::PathBuf::from(pass).canonicalize().expect("recorded pass folder");
    let id = pass.file_name().and_then(|n| n.to_str()).and_then(|n| n.strip_prefix("pass-"))
        .and_then(|n| n.parse().ok()).expect("expected the recording's pass-N folder");
    let requested = std::env::var_os("SCANCRAFT_TRACKING_EXPECT").map(std::path::PathBuf::from);
    let expectations = load_tracking_expectations(&pass, requested.as_deref()).unwrap();
    let replay = replay_pass(pass.parent().expect("project folder"), id, ReplayFrames::Logged).expect("replay recorded pass");
    assert_eq!(replay.missing, 0, "frames from the live log missing in replay");
    assert!(!replay.rows.is_empty(), "replay produced no tracking rows");
    assert_eq!(replay.rows.len(), replay.registration_audit.len());
    let audit = audit_tracking(&replay.rows, &replay.registration_audit, &replay.merged_frames);
    assert!(audit.problems.is_empty(), "the registration audit found:\n{}", audit.problems.join("\n"));
    let TrackingAudit { accepted, refused, fused, .. } = audit;
    let live = scancraft_io::capture::read_tracking_log(&pass.join("tracking.csv")).unwrap();
    let problems = check_tracking_expectations(&replay.rows, &replay.merged_frames, &live, &expectations);
    println!("{} expectations checked", expectations.len());
    assert!(problems.is_empty(), "expectations not met:\n{}", problems.join("\n"));
    let points = replay.tracker.fused_points().len();
    println!("{accepted} accepted, {refused} refused, {fused} fused frames, {points} total points, {} expectations met", expectations.len());
    assert!(fused > 0 && points > 0, "replay did not produce a model");
}

#[cfg(test)]
mod expectation_tests {
    use super::*;
    use scancraft_io::capture::{ColorPairing, TrackRow};

    fn row(frame: u64, device_ms: u64, state: &str, relocalized: bool, keyframe: Option<u64>) -> TrackRow {
        TrackRow {
            loss_reason: String::new(),
            segment: 0, frame, device_ms, host_ms: 0, state: state.into(), relocalized, inliers: 0, rmse_mm: 0.0, conflict: 0.0, keyframe,
            new_points: 0, total_points: 0, rotation: [0.0, 0.0, 0.0, 1.0], translation: [0.0; 3], imu: None, proc_ms: 0.0, color_estimate_ms: None, range_stereo_ms: None, color: ColorPairing::default(),
        }
    }

    fn key(segment: Option<u32>, device_ms: u64) -> FrameKey {
        FrameKey { segment, device_ms }
    }

    #[test]
    fn live_pose_expectations_distinguish_tentative_and_fused() {
        let reference = row(0, 100, "tracking", false, None);
        let mut candidate = row(0, 100, "lost", true, None);
        candidate.translation[0] = 100.0;
        let check = |r: TrackRow, rule| {
            check_tracking_expectations(&[r], &Default::default(), std::slice::from_ref(&reference), &[(key(None, 100), rule)]).is_empty()
        };
        assert!(!check(candidate.clone(), FrameExpectation::NearLive));
        assert!(check(candidate.clone(), FrameExpectation::FusedNearLive));
        candidate.keyframe = Some(3);
        assert!(!check(candidate, FrameExpectation::FusedNearLive));
        assert!(check(reference.clone(), FrameExpectation::NearLive));
    }

    #[test]
    fn the_expectations_file_is_parsed_with_comments_and_refuses_nonsense() {
        let text = "# the live collapse\n1070214 not_fused\n\n1076248 accepted  # re-lock\n1:5000 not_fused\n";
        assert_eq!(
            parse_tracking_expectations(text).unwrap(),
            vec![
                (key(None, 1070214), FrameExpectation::NotFused),
                (key(None, 1076248), FrameExpectation::Accepted),
                (key(Some(1), 5000), FrameExpectation::NotFused)
            ]
        );
        assert!(parse_tracking_expectations("1070214 fused").is_err());
        assert!(parse_tracking_expectations("abc accepted").is_err());
        assert!(parse_tracking_expectations("x:100 accepted").is_err());
        assert!(parse_tracking_expectations("1070214").is_err());
        assert!(parse_tracking_expectations("1070214 accepted extra").is_err());
    }

    #[test]
    fn the_expectations_catch_a_fused_frame_a_missing_frame_and_a_refused_one() {
        let rows = vec![
            row(1, 1000, "tracking", false, Some(3)),
            row(2, 1100, "lost", true, None),
            row(3, 1200, "tracking", false, None),
        ];
        let merged = std::collections::HashSet::from([(0u32, 3u64)]);
        let ok = [(key(None, 1100), FrameExpectation::NotFused), (key(None, 1000), FrameExpectation::Accepted), (key(None, 1200), FrameExpectation::Accepted)];
        assert_eq!(check_tracking_expectations(&rows, &merged, &[], &ok), Vec::<String>::new());
        // A keyframe on the row and a merge noted for the frame both count as fused.
        assert_eq!(check_tracking_expectations(&rows, &merged, &[], &[(key(None, 1000), FrameExpectation::NotFused)]).len(), 1);
        assert_eq!(check_tracking_expectations(&rows, &merged, &[], &[(key(None, 1200), FrameExpectation::NotFused)]).len(), 1);
        // A tentative re-lock (lost + relocalized) is not accepted; an unknown time is an error.
        assert_eq!(check_tracking_expectations(&rows, &merged, &[], &[(key(None, 1100), FrameExpectation::Accepted)]).len(), 1);
        assert_eq!(check_tracking_expectations(&rows, &merged, &[], &[(key(None, 1111), FrameExpectation::NotFused)]).len(), 1);
    }

    #[test]
    fn an_expectation_is_matched_in_its_own_segment_and_a_shared_device_time_must_name_one() {
        // A continued pass restarts the device clock: 1000 ms exists in both segments; only the
        // second one's frame was fused.
        let mut second = row(7, 1000, "tracking", false, Some(9));
        second.segment = 1;
        let rows = vec![row(1, 1000, "lost", false, None), second];
        let merged = std::collections::HashSet::new();
        // Named: the first segment's frame was not fused, the second's was.
        assert!(check_tracking_expectations(&rows, &merged, &[], &[(key(Some(0), 1000), FrameExpectation::NotFused)]).is_empty());
        assert_eq!(check_tracking_expectations(&rows, &merged, &[], &[(key(Some(1), 1000), FrameExpectation::NotFused)]).len(), 1);
        assert_eq!(check_tracking_expectations(&rows, &merged, &[], &[(key(Some(2), 1000), FrameExpectation::NotFused)]).len(), 1, "no such segment");
        // Not named: ambiguous, whatever the answer would have been (it used to pass or fail by
        // whichever segment a frame belonged to).
        let problems = check_tracking_expectations(&rows, &merged, &[], &[(key(None, 1000), FrameExpectation::NotFused)]);
        assert_eq!(problems.len(), 1);
        assert!(problems[0].contains("name it as `<segment>:1000`"), "{problems:?}");
    }

    fn fused_row(frame: u64, device_ms: u64, x: f32) -> TrackRow {
        let mut r = row(frame, device_ms, "tracking", false, Some(frame));
        r.translation = [x, 0.0, 0.0];
        r.inliers = 1000;
        r
    }

    #[test]
    fn the_fused_step_ceiling_is_a_speed_with_a_capped_credit() {
        assert_eq!(fused_step_ceiling(0), (20.0, 10.0));
        let (mm, deg) = fused_step_ceiling(50);
        assert!((mm - 40.0).abs() < 1e-3 && (deg - 20.0).abs() < 1e-3);
        let (mm, deg) = fused_step_ceiling(600);
        assert!((mm - 260.0).abs() < 1e-3 && (deg - 130.0).abs() < 1e-3);
        assert_eq!(fused_step_ceiling(1000), fused_step_ceiling(60_000), "a long gap earns no more room");
    }

    /// The 2026-12-15 live failure's step: a wrong re-location 474 mm away, fused 600 ms after the
    /// last fused frame. The old ceiling (80 mm per started 100 ms = 480 mm) let it pass.
    #[test]
    fn a_474_mm_step_600_ms_after_the_last_fused_frame_is_caught() {
        let rows = vec![fused_row(1, 1000, 0.0), fused_row(2, 1600, 474.0)];
        let audit = [(300, false), (300, false)];
        let merged = std::collections::HashSet::new();
        let result = audit_tracking(&rows, &audit, &merged);
        assert_eq!(result.fused, 2);
        assert!(result.problems.iter().any(|p| p.contains("within one second") && p.contains("474 mm")), "{:?}", result.problems);
        // The same step with the frames 50 ms apart is caught as well, a normal sweep is not.
        let quick = vec![fused_row(1, 1000, 0.0), fused_row(2, 1050, 60.0)];
        assert!(!audit_tracking(&quick, &audit, &merged).problems.is_empty());
        let sweep: Vec<TrackRow> = (0..40).map(|i| fused_row(i + 1, 1000 + 80 * i, 24.0 * i as f32)).collect();
        let sweep_audit = vec![(300, false); sweep.len()];
        assert_eq!(audit_tracking(&sweep, &sweep_audit, &merged).problems, Vec::<String>::new(), "300 mm/s every frame");
    }

    #[test]
    fn after_a_long_gap_only_a_confirmed_relocation_may_move_the_fused_pose() {
        let rows = vec![fused_row(1, 1000, 0.0), fused_row(2, 9000, 474.0)];
        let merged = std::collections::HashSet::new();
        let without = audit_tracking(&rows, &[(300, false), (300, false)], &merged);
        assert!(without.problems.iter().any(|p| p.contains("long gap")), "{:?}", without.problems);
        let with = audit_tracking(&rows, &[(300, false), (300, true)], &merged);
        assert_eq!(with.problems, Vec::<String>::new());
        // A short gap earns nothing from a re-location: within a second the ceiling holds.
        let short = vec![fused_row(1, 1000, 0.0), fused_row(2, 1600, 474.0)];
        assert!(!audit_tracking(&short, &[(300, false), (300, true)], &merged).problems.is_empty());
    }

    /// The synthetic sequences: simulator handheld sweeps through the real pipeline and tracker,
    /// every frame fused. The ceiling must not flag any of them, and the margin is printed
    /// (`--nocapture`): the largest step over its ceiling.
    #[test]
    fn simulator_sweeps_stay_inside_the_fused_step_ceiling() {
        use scancraft_driver::mock::{MockDevice, MockMotion};
        use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
        let config = ScanConfig {
            light: LightSource::FullFieldHd,
            tracking: TrackingMode::Feature,
            turntable_mode: TurntableMode::HandheldFreeform,
            ..ScanConfig::default()
        };
        for (orbit_step_rad, period_ms) in [(0.015f32, 50u64), (0.04, 50), (0.025, 80)] {
            let motion = MockMotion { orbit_step_rad, period_ms, ..MockMotion::default() };
            let mut pipeline = scancraft_pipeline::pipeline_for(&config, 150.0, 450.0).expect("pipeline");
            let mut tracker = scancraft_slam::Tracker::with_config(scancraft_slam::TrackerConfig { fusion_voxel_mm: 0.8, ..Default::default() });
            let mut rows = Vec::new();
            for i in 1..=24u64 {
                let frame = MockDevice::scan_frame(&config, &motion, i);
                let status = pipeline.process(&frame, &mut tracker).expect("geometry");
                let mut r = row(i, frame.timestamp_ms, if status.state == scancraft_slam::TrackingState::Lost { "lost" } else { "tracking" }, status.relocalized, status.keyframe);
                r.rotation = status.current_pose.rotation.to_array();
                r.translation = status.current_pose.translation.to_array();
                r.inliers = status.inliers as u64;
                rows.push(r);
            }
            let fused_all: std::collections::HashSet<(u32, u64)> = rows.iter().map(|r| (0, r.frame)).collect();
            let audit = vec![(0usize, false); rows.len()];
            let result = audit_tracking(&rows, &audit, &fused_all);
            let mut worst = 0.0f32;
            for pair in rows.windows(2) {
                let mm = glam::Vec3::from(pair[0].translation).distance(glam::Vec3::from(pair[1].translation));
                worst = worst.max(mm / fused_step_ceiling(pair[1].device_ms - pair[0].device_ms).0);
            }
            println!("orbit {orbit_step_rad} rad / {period_ms} ms: {} frames fused, largest step {:.0} % of its ceiling", result.fused, worst * 100.0);
            assert!(result.fused > 20, "{orbit_step_rad}: {} fused", result.fused);
            assert_eq!(result.problems, Vec::<String>::new(), "{orbit_step_rad}");
        }
    }

    #[test]
    fn replay_pass_after_pass_writes_second_csv_ply_and_json() {
        use scancraft_driver::mock::{encode_main_record, encode_rgb_record, MockDevice, MockMotion, MOCK_CALIBRATION_FILE, MOCK_STREAM_FORMAT};
        use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
        let config = ScanConfig {
            light: LightSource::FullFieldHd,
            tracking: TrackingMode::Color,
            turntable_mode: TurntableMode::TurntableContinuous,
            color_texture: true,
            ..ScanConfig::default()
        };
        let motion = MockMotion { orbit_step_rad: 5.0f32.to_radians(), period_ms: 200, ..MockMotion::default() };
        let root = std::env::temp_dir().join(format!("scancraft-after-pass-cli-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let proj = root.join("proj");
        let pass_dir = proj.join(scancraft_io::project::pass_dir(1));
        std::fs::create_dir_all(&pass_dir).unwrap();
        let mut raw_main = Vec::new();
        let mut raw_rgb = Vec::new();
        for i in 1..=20u64 {
            let f = MockDevice::scan_frame(&config, &motion, i);
            raw_main.extend(encode_main_record(&f));
            if let Some(c) = &f.color {
                raw_rgb.extend(encode_rgb_record(c));
            }
        }
        std::fs::write(pass_dir.join("raw.bin"), &raw_main).unwrap();
        std::fs::write(pass_dir.join("raw_rgb.bin"), &raw_rgb).unwrap();
        let cal = MockDevice::calibration();
        let mut log = crate::capture::CaptureLog::default();
        log.record.raw_main = Some("raw.bin".into());
        log.record.raw_rgb = Some("raw_rgb.bin".into());
        log.record.calibration = vec![MOCK_CALIBRATION_FILE.into()];
        log.calibration = vec![(MOCK_CALIBRATION_FILE.into(), serde_json::to_vec(&cal).unwrap())];
        log.record.scan_config = serde_json::to_value(&config).unwrap();
        log.record.settings = serde_json::json!({"min_mm": 150.0, "max_mm": 450.0});
        log.record.captures.push(scancraft_io::capture::CaptureSegment {
            recorded: Some(true),
            rgb_recorded: Some(true),
            stream: serde_json::json!({"format": MOCK_STREAM_FORMAT}),
            scan_config: log.record.scan_config.clone(),
            ..Default::default()
        });
        crate::capture::write(&proj, 1, &mut log).unwrap();

        let out_no = root.join("out_no");
        let code_no = replay_pass_cli(&proj, 1, true, Some(&out_no), None, None, None, false, None);
        assert_eq!(code_no, 0, "replay_pass_cli without --after-pass failed");
        assert!(!out_no.join("after-pass.json").exists(), "after-pass.json must not be written when after_pass=false");

        let out = root.join("out");
        let code = replay_pass_cli(&proj, 1, true, Some(&out), None, None, None, true, None);
        assert_eq!(code, 0, "replay_pass_cli --after-pass failed");

        let csv1 = std::fs::read_to_string(out.join("replay-pass-1.csv")).unwrap();
        let csv2 = std::fs::read_to_string(out.join("replay-pass-1-after.csv")).unwrap();
        assert_eq!(csv1.lines().next(), csv2.lines().next(), "second CSV must have identical columns");
        assert_eq!(csv1.lines().count(), csv2.lines().count(), "second CSV must have identical row count");

        let (cloud, _) = scancraft_io::load_ply(&out.join("replay-pass-1-after.ply")).unwrap();
        assert!(!cloud.is_empty(), "rebuilt PLY must contain points");

        let report: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(out.join("after-pass.json")).unwrap()).unwrap();
        assert_eq!(report["outcome"], "Unchanged");
        assert!(report["pictures"].as_u64().unwrap() > 0, "replay must collect rgb_keyframes");
        assert!(report["proof"].is_object());
        assert!(report["loop_reports"].is_array());

        let check = root.join("check");
        assert_eq!(replay_pass_cli(&proj, 1, true, Some(&check), None, None, None, false, Some(CheckSource::Replay)), 0);
        let measured: serde_json::Value = serde_json::from_slice(
            &std::fs::read(check.join("check-pass-1.json")).unwrap(),
        ).unwrap();
        assert_eq!(measured["frames"].as_array().unwrap().len() as u64, report["frames"]);
        assert!(measured["colour"].is_string());
        assert!(!check.join("replay-pass-1.ply").exists());
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn replay_pass_after_pass_corrects_full_turn_and_updates_outputs() {
        use scancraft_driver::mock::{
            encode_main_record, encode_rgb_record, MockDevice, MockMotion, MockPart, MockShape,
            MOCK_CALIBRATION_FILE, MOCK_STREAM_FORMAT,
        };
        use scancraft_driver::{LightSource, ScanConfig, TrackingMode, TurntableMode};
        let config = ScanConfig {
            light: LightSource::FullFieldHd,
            tracking: TrackingMode::Color,
            turntable_mode: TurntableMode::TurntableContinuous,
            color_texture: true,
            ..ScanConfig::default()
        };
        let dist = 200.0f32;
        let motion = MockMotion {
            turntable_step_rad: 3.0f32.to_radians(),
            turn_every: 1,
            period_ms: 250,
            smooth_textured_vase: true,
            vase_offset_mm: [40.0, 0.0],
            spin_cue_only_on_object: true,
            texture_cell_mm: 9.0,
            texture_contrast: 0.45,
            static_clutter: true,
            depth_noise_mm: 0.25,
            camera_distance_mm: Some(dist),
            part: MockPart {
                shape: MockShape::Box,
                scale: 1.0,
                printed_deg: 360.0,
                repeats_around_only: false,
                desk_print: 0.0,
            },
            ..MockMotion::default()
        };
        let root = std::env::temp_dir().join(format!("scancraft-after-pass-corrected-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let proj = root.join("proj");
        let pass_dir = proj.join(scancraft_io::project::pass_dir(1));
        std::fs::create_dir_all(&pass_dir).unwrap();
        let mut raw_main = Vec::new();
        let mut raw_rgb = Vec::new();
        for i in 1..=145u64 {
            let f = MockDevice::scan_frame(&config, &motion, i);
            raw_main.extend(encode_main_record(&f));
            if let Some(c) = &f.color {
                raw_rgb.extend(encode_rgb_record(c));
            }
        }
        std::fs::write(pass_dir.join("raw.bin"), &raw_main).unwrap();
        std::fs::write(pass_dir.join("raw_rgb.bin"), &raw_rgb).unwrap();
        let cal = MockDevice::calibration();
        let mut log = crate::capture::CaptureLog::default();
        log.record.raw_main = Some("raw.bin".into());
        log.record.raw_rgb = Some("raw_rgb.bin".into());
        log.record.calibration = vec![MOCK_CALIBRATION_FILE.into()];
        log.calibration = vec![(MOCK_CALIBRATION_FILE.into(), serde_json::to_vec(&cal).unwrap())];
        log.record.scan_config = serde_json::to_value(&config).unwrap();
        log.record.settings = serde_json::json!({"min_mm": 100.0, "max_mm": 320.0});
        log.record.captures.push(scancraft_io::capture::CaptureSegment {
            recorded: Some(true),
            rgb_recorded: Some(true),
            stream: serde_json::json!({"format": MOCK_STREAM_FORMAT}),
            scan_config: log.record.scan_config.clone(),
            ..Default::default()
        });
        crate::capture::write(&proj, 1, &mut log).unwrap();

        let out = root.join("out");
        let code = replay_pass_cli(
            &proj,
            1,
            true,
            Some(&out),
            Some("anchor,edge,joint"),
            None,
            Some("fit_weight=3.0"),
            true,
            None,
        );
        assert_eq!(code, 0, "replay_pass_cli --after-pass failed");

        let csv1 = std::fs::read_to_string(out.join("replay-pass-1.csv")).unwrap();
        let csv2 = std::fs::read_to_string(out.join("replay-pass-1-after.csv")).unwrap();
        assert_eq!(csv1.lines().next(), csv2.lines().next(), "second CSV must have identical columns");
        assert_eq!(csv1.lines().count(), csv2.lines().count(), "second CSV must have identical row count");
        let report: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(out.join("after-pass.json")).unwrap()).unwrap();
        assert_eq!(report["outcome"], "Corrected", "full-turn box replay must reach Corrected, got {report}");
        assert_ne!(csv1, csv2, "Corrected pass must update poses in -after.csv");
        assert!(report["loops"].as_u64().unwrap() >= 3);
        let (cloud, _) = scancraft_io::load_ply(&out.join("replay-pass-1-after.ply")).unwrap();
        assert!(!cloud.is_empty());

        let _ = std::fs::remove_dir_all(&root);
    }
}

#[cfg(test)]
mod live_frame_map_tests {
    //! The reviewer's proof of 2026-12-28 (finding 1), turned round: these assertions FAIL on
    //! the old code, which placed a gate by adding its live frame number to milliseconds or by
    //! interpolating between uneven distances, and pass now that gates are placed by counting
    //! the recorded frames between the anchors.

    use super::*;
    use scancraft_driver::mock::{encode_main_record, encode_rgb_record, MockDevice, MockMotion, MOCK_CALIBRATION_FILE, MOCK_STREAM_FORMAT};
    use scancraft_driver::{LightSource, TrackingMode, TurntableMode};
    use scancraft_io::capture::{CaptureSegment, TrackRow};
    use scancraft_io::live_mask::{encode_mask_rle, GateDecision, LiveMaskEvent, TrackBasis, NO_MASK_SEQ};

    /// One recorded session on disk with its capture log: `stamps` are the recorded frames'
    /// device times in order, `rows` the live numbers with a tracking row, `gates` every live
    /// frame's decision (with the mask it used), `masks` the mask events as (seq, live, ms).
    fn session(name: &str, stamps: &[u64], rows: &[(u64, u64)], gates: &[(u64, GateDecision, u64, u64)], masks: &[(u64, u64, u64)]) -> (std::path::PathBuf, crate::capture::CaptureLog) {
        let config = ScanConfig {
            light: LightSource::FullFieldHd,
            tracking: TrackingMode::Feature,
            turntable_mode: TurntableMode::HandheldFreeform,
            color_texture: true,
            ..ScanConfig::default()
        };
        let motion = MockMotion::default();
        let dir = std::env::temp_dir().join(format!("scancraft-lfm-{}-{}", name, std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let (mut raw, mut rgb) = (Vec::new(), Vec::new());
        let mut mask_px = (0, 0);
        for (i, &ts) in stamps.iter().enumerate() {
            let mut f = MockDevice::scan_frame(&config, &motion, i as u64 + 1);
            f.frame_index = i as u64 + 1;
            f.timestamp_ms = ts;
            if let Some(c) = f.color.as_mut() {
                c.timestamp_ms = ts;
                mask_px = (c.image.width, c.image.height);
                rgb.extend(encode_rgb_record(c));
            }
            raw.extend(encode_main_record(&f));
        }
        assert!(mask_px.0 > 0, "the simulator sends colour frames");
        std::fs::write(dir.join("raw.bin"), &raw).unwrap();
        std::fs::write(dir.join("rgb.bin"), &rgb).unwrap();
        let mut log = crate::capture::CaptureLog::default();
        log.calibration = vec![(MOCK_CALIBRATION_FILE.into(), serde_json::to_vec(&MockDevice::calibration()).unwrap())];
        log.record.raw_main = Some("raw.bin".into());
        log.record.raw_rgb = Some("rgb.bin".into());
        log.record.scan_config = serde_json::to_value(&config).unwrap();
        log.record.settings = serde_json::json!({ "min_mm": 150.0, "max_mm": 450.0 });
        log.record.captures.push(CaptureSegment {
            recorded: Some(true),
            rgb_recorded: Some(true),
            scan_config: log.record.scan_config.clone(),
            stream: serde_json::json!({ "format": MOCK_STREAM_FORMAT }),
            ..Default::default()
        });
        log.rows = rows
            .iter()
            .map(|&(live, ms)| TrackRow {
                segment: 0,
                frame: live,
                device_ms: ms,
                host_ms: ms,
                state: "tracking".into(),
                ..Default::default()
            })
            .collect();
        let (mw, mh) = mask_px;
        let full = encode_mask_rle(&vec![255u8; (mw * mh) as usize]);
        for &(seq, live, ms) in masks {
            log.live_masks.push(LiveMaskEvent::Mask {
                segment: 0,
                seq,
                device_index: live,
                timestamp_ms: ms,
                tracking: true,
                iou: 0.95,
                width: mw,
                height: mh,
                mask_rle: full.clone(),
            });
        }
        for &(live, decision, mask_seq, mask_dev) in gates {
            log.live_masks.push(LiveMaskEvent::Gate {
                segment: 0,
                frame_index: live,
                decision,
                mask_device_index: mask_dev,
                mask_seq,
                erode_px: 0,
                basis: TrackBasis::Object,
            });
        }
        (dir, log)
    }

    fn skipped(r: &PassReplay, why: &str) -> usize {
        r.skipped.get(why).copied().unwrap_or(0)
    }

    /// Injects `live_mask_switches` into the session's record as plain JSON, so these tests also
    /// run against a build without the field: the key lands in `other` there and the replay
    /// ignores it — the old behaviour they pin down.
    fn with_switches(log: &mut crate::capture::CaptureLog, switches: &[(u64, bool)]) {
        let mut v = serde_json::to_value(&log.record).unwrap();
        v["captures"][0]["live_mask_switches"] =
            serde_json::Value::Array(switches.iter().map(|&(t, on)| serde_json::json!([t, on])).collect());
        log.record = serde_json::from_value(v).unwrap();
    }

    /// F4 (2026-12-28): AI Object switched during a session. A frame in an "on" stretch without a
    /// gate of its own may not be cut with a mask from before the latest switch to on — the live
    /// worker dropped its mask when it switched off and holds until a new one arrives. A frame in
    /// an "off" stretch without a gate runs unmasked, as live.
    #[test]
    fn a_frame_without_a_gate_after_a_switch_to_on_is_held_until_the_first_new_mask() {
        // 20 frames, even 66 ms from 1000. Masked 1-5 (mask 0), switch off at frame 6, unmasked
        // 6-10 (rows, no gates), switch on at frame 11, frame 11 never looked at live (no row, no
        // gate), held 12-15 (Hold gates), mask 1 answers frame 16, masked 16-20.
        let stamps: Vec<u64> = (1..=20u64).map(|i| 1000 + i * 66).collect();
        let at = |live: u64| stamps[(live - 1) as usize];
        let rows: Vec<(u64, u64)> = (1..=20u64).filter(|&l| !(11..=15).contains(&l)).map(|l| (l, at(l))).collect();
        let gates: Vec<(u64, GateDecision, u64, u64)> = (1..=20u64)
            .filter(|&l| !(6..=11).contains(&l))
            .map(|l| {
                if l <= 5 {
                    (l, GateDecision::Masked, 0, 1)
                } else if l <= 15 {
                    (l, GateDecision::Hold, NO_MASK_SEQ, 0)
                } else {
                    (l, GateDecision::Masked, 1, 16)
                }
            })
            .collect();
        let (dir, mut log) = session("switch-on", &stamps, &rows, &gates, &[(0, 1, at(1)), (1, 16, at(16))]);
        with_switches(&mut log, &[(at(6), false), (at(11), true)]);
        let tuning = ReplayTuning { fill_gates: true, ..Default::default() };
        let run = replay_log(&log, &dir, 1, None, ReplayFrames::All, &tuning).unwrap();
        // 15 rows: the masked and unmasked stretches. The five frames after the second switch to
        // on are held until mask 1 arrives — frame 11 among them, though it has no gate of its
        // own: the mask from before the switch may not be used.
        assert_eq!(run.rows.len(), 15, "{:?}", run.skipped);
        assert_eq!(skipped(&run, HELD_BY_MASK), 5, "{:?}", run.skipped);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// F4: the same bound for `between_unfused` — a gateless frame after a switch to on is not
    /// judged by the gates from before it.
    #[test]
    fn a_frame_without_a_gate_after_a_switch_to_on_is_not_judged_by_gates_from_before_it() {
        // 12 frames, even 66 ms from 1000. Masked 1-3 (mask 0), track-only 4-5 (mask 0, lagging),
        // switch off at frame 6, unmasked 6-8 (rows, no gates), switch on at frame 9, frame 9
        // never looked at live (no row, no gate), mask 1 answers frame 10 already lagging:
        // track-only 10-12.
        let stamps: Vec<u64> = (1..=12u64).map(|i| 1000 + i * 66).collect();
        let at = |live: u64| stamps[(live - 1) as usize];
        let rows: Vec<(u64, u64)> =
            (1..=12u64).filter(|&l| (1..=3).contains(&l) || (6..=8).contains(&l)).map(|l| (l, at(l))).collect();
        let gates: Vec<(u64, GateDecision, u64, u64)> = (1..=12u64)
            .filter(|&l| !(6..=9).contains(&l))
            .map(|l| {
                if l <= 3 {
                    (l, GateDecision::Masked, 0, 1)
                } else if l <= 5 {
                    (l, GateDecision::TrackOnly, 0, 1)
                } else {
                    (l, GateDecision::TrackOnly, 1, 10)
                }
            })
            .collect();
        let (dir, mut log) = session("switch-track-only", &stamps, &rows, &gates, &[(0, 1, at(1)), (1, 10, at(10))]);
        with_switches(&mut log, &[(at(6), false), (at(9), true)]);
        let tuning = ReplayTuning { fill_gates: true, ..Default::default() };
        let run = replay_log(&log, &dir, 1, None, ReplayFrames::All, &tuning).unwrap();
        // Frame 9 has no gate of its own: between the track-only gates of the two stretches the
        // old code followed it (with the gate from before the switch); now it is held until
        // mask 1. Followed are the five track-only frames of the two stretches (4-5 and 10-12).
        assert_eq!(run.rows.len(), 6, "{:?}", run.skipped);
        assert_eq!(skipped(&run, "followed without fusing (object mask)"), 5, "{:?}", run.skipped);
        assert_eq!(skipped(&run, HELD_BY_MASK), 1, "{:?}", run.skipped);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn held_and_track_only_gates_are_placed_by_counting_not_by_interpolating() {
        // Part A: frames 1..=15 tracked (rows), 16..=25 held before Stop (no rows), even 66 ms.
        // Track Again must fuse the 15 tracked frames and hold the 10 held ones.
        let stamps_a: Vec<u64> = (1..=25u64).map(|i| i * 66).collect();
        let rows_a: Vec<(u64, u64)> = (1..=15u64).map(|l| (l, l * 66)).collect();
        let gates_a: Vec<(u64, GateDecision, u64, u64)> = (1..=25u64)
            .map(|i| {
                if i <= 15 {
                    (i, GateDecision::Masked, 0, 15)
                } else {
                    (i, GateDecision::Hold, NO_MASK_SEQ, 0)
                }
            })
            .collect();
        let (dir_a, log_a) = session("a", &stamps_a, &rows_a, &gates_a, &[(0, 15, 15 * 66)]);
        let tuning = ReplayTuning { fill_gates: true, ..Default::default() };
        let run_a = replay_log(&log_a, &dir_a, 1, None, ReplayFrames::All, &tuning).unwrap();
        assert_eq!(run_a.rows.len(), 15, "only the tracked frames are fused: {:?}", run_a.skipped);
        assert_eq!(skipped(&run_a, HELD_BY_MASK), 10, "the ten held frames are held: {:?}", run_a.skipped);
        let _ = std::fs::remove_dir_all(&dir_a);

        // Part B: mid-pass TrackOnly (frame 6) and Hold (frame 11) on the POP 4's +56/+255 ms
        // pairs. Exact replay follows the track-only step and skips the held frame; Track Again
        // fuses the 18 masked frames, follows one and holds one.
        let mut ts = 1000u64;
        let mut stamps_b = Vec::new();
        for i in 1..=20u64 {
            if i > 1 {
                ts += if i % 2 == 0 { 56 } else { 255 };
            }
            stamps_b.push(ts);
        }
        let rows_b: Vec<(u64, u64)> = (1..=20u64).filter(|&i| i != 6 && i != 11).map(|l| (l, stamps_b[(l - 1) as usize])).collect();
        let gates_b: Vec<(u64, GateDecision, u64, u64)> = (1..=20u64)
            .map(|i| match i {
                6 => (i, GateDecision::TrackOnly, 0, 1),
                11 => (i, GateDecision::Hold, NO_MASK_SEQ, 0),
                _ => (i, GateDecision::Masked, 0, 1),
            })
            .collect();
        let (dir_b, log_b) = session("b", &stamps_b, &rows_b, &gates_b, &[(0, 1, stamps_b[0])]);
        let logged = replay_log(&log_b, &dir_b, 1, None, ReplayFrames::Logged, &ReplayTuning::default()).unwrap();
        assert_eq!(skipped(&logged, "followed without fusing (object mask)"), 1, "the track-only step is replayed: {:?}", logged.skipped);
        assert_eq!(skipped(&logged, "not used live"), 1, "the held frame is not used live: {:?}", logged.skipped);
        assert_eq!(logged.rows.len(), 18, "{:?}", logged.skipped);
        let all = replay_log(&log_b, &dir_b, 1, None, ReplayFrames::All, &tuning).unwrap();
        assert_eq!(all.rows.len(), 18, "the held and track-only frames are not fused: {:?}", all.skipped);
        assert_eq!(skipped(&all, HELD_BY_MASK), 1, "{:?}", all.skipped);
        assert_eq!(skipped(&all, "followed without fusing (object mask)"), 1, "{:?}", all.skipped);
        let _ = std::fs::remove_dir_all(&dir_b);
    }

    /// Hybrid HD (point 1d of the brief): each frame waits for its own answer, so a frame is
    /// fused only with its own recorded mask — there is no fill-in from a neighbour's mask.
    /// Checked against the same cases as above: a mid-pass loss and a trailing loss on uneven
    /// stamps, exact replay and Track Again.
    #[test]
    fn hybrid_hd_fuses_only_frames_with_their_own_mask() {
        // 20 frames on the POP 4's +56/+255 ms pairs; frames 1-5 and 7-15 masked (14, each with
        // its own mask and a tracking row), frame 6 and frames 16-20 held (6, the object lost).
        let mut ts = 1000u64;
        let mut stamps = Vec::new();
        for i in 1..=20u64 {
            if i > 1 {
                ts += if i % 2 == 0 { 56 } else { 255 };
            }
            stamps.push(ts);
        }
        let masked: Vec<u64> = (1..=20u64).filter(|&i| i != 6 && i < 16).collect();
        let gates: Vec<(u64, GateDecision, u64, u64)> = (1..=20u64)
            .map(|i| {
                if masked.contains(&i) {
                    (i, GateDecision::Masked, i, i)
                } else {
                    (i, GateDecision::Hold, NO_MASK_SEQ, 0)
                }
            })
            .collect();
        let masks: Vec<(u64, u64, u64)> = masked.iter().map(|&i| (i, i, stamps[(i - 1) as usize])).collect();
        let rows: Vec<(u64, u64)> = masked.iter().map(|&l| (l, stamps[(l - 1) as usize])).collect();
        let (dir, mut log) = session("hybrid", &stamps, &rows, &gates, &masks);
        log.record.captures[0].settings = serde_json::json!({ crate::mask_wait::MASK_WAITS: true });
        let tuning = ReplayTuning { fill_gates: true, ..Default::default() };
        let logged = replay_log(&log, &dir, 1, None, ReplayFrames::Logged, &ReplayTuning::default()).unwrap();
        // 14 masked frames (1-5 and 7-15) come back; the mid-pass held frame is not used live,
        // and the trailing held frames lie after the last logged row, where the exact replay stops.
        assert_eq!(logged.rows.len(), 14, "{:?}", logged.skipped);
        assert_eq!(skipped(&logged, "not used live"), 1, "{:?}", logged.skipped);
        let all = replay_log(&log, &dir, 1, None, ReplayFrames::All, &tuning).unwrap();
        assert_eq!(all.rows.len(), 14, "only frames with their own mask are fused: {:?}", all.skipped);
        assert_eq!(skipped(&all, HELD_BY_MASK), 6, "frame 6 and frames 16-20 are held: {:?}", all.skipped);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Point 1c of the brief: a frame the live scan never looked at (a newer one was already in
    /// the worker's slot) lying between two masked frames has a live number but no gate of its
    /// own. Track Again still fills it in from a neighbour's mask, as it always did.
    #[test]
    fn a_frame_the_live_scan_never_looked_at_is_filled_in_as_before() {
        // 12 frames on uneven stamps; live number 7 was never processed: no row, no gate.
        let mut ts = 1000u64;
        let mut stamps = Vec::new();
        for i in 1..=12u64 {
            if i > 1 {
                ts += if i % 2 == 0 { 56 } else { 255 };
            }
            stamps.push(ts);
        }
        let rows: Vec<(u64, u64)> = (1..=12u64).filter(|&l| l != 7).map(|l| (l, stamps[(l - 1) as usize])).collect();
        let gates: Vec<(u64, GateDecision, u64, u64)> = (1..=12u64).filter(|&l| l != 7).map(|l| (l, GateDecision::Masked, 0, 1)).collect();
        let (dir, log) = session("unlooked", &stamps, &rows, &gates, &[(0, 1, stamps[0])]);
        let tuning = ReplayTuning { fill_gates: true, ..Default::default() };
        let run = replay_log(&log, &dir, 1, None, ReplayFrames::All, &tuning).unwrap();
        assert_eq!(run.rows.len(), 12, "the unlooked frame is filled in like the others: {:?}", run.skipped);
        assert_eq!(skipped(&run, HELD_BY_MASK), 0, "{:?}", run.skipped);
        assert!(run.rows.iter().any(|r| r.device_ms == stamps[6]), "the frame at live number 7 is fused");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Point 1b of the brief, the uncertain case: a slow disk dropped one frame's record, so
    /// between two tracked frames the recorded frames no longer count onto the live numbers.
    /// Nothing is guessed: a frame of that stretch may belong to any of its gates, and with a
    /// held gate among them it is held, not fused with a stale mask.
    #[test]
    fn a_dropped_record_holds_the_whole_uncertain_stretch() {
        // Lives 1..=6 and 9..=12 tracked (rows); lives 7 and 8 held (gates, no rows). The record
        // of live 8 never reached the disk: the recording holds 11 frames. The old interpolation
        // put the held gates at 1366 and 1733 ms, away from the recorded frame at 1056 ms, which
        // then fell through to the fill-in and was fused with a stale mask.
        let stamps_all: Vec<u64> = vec![700, 800, 900, 950, 980, 1000, 1056, 2000, 2100, 2156, 2411, 2467];
        let stamps: Vec<u64> = stamps_all.iter().enumerate().filter(|(i, _)| *i != 7).map(|(_, &t)| t).collect();
        let rows: Vec<(u64, u64)> = (1..=12u64).filter(|&l| !(7..=8).contains(&l)).map(|l| (l, stamps_all[(l - 1) as usize])).collect();
        let gates: Vec<(u64, GateDecision, u64, u64)> = (1..=12u64)
            .map(|l| {
                if (7..=8).contains(&l) {
                    (l, GateDecision::Hold, NO_MASK_SEQ, 0)
                } else {
                    (l, GateDecision::Masked, 0, 1)
                }
            })
            .collect();
        let (dir, log) = session("dropped", &stamps, &rows, &gates, &[(0, 1, stamps_all[0])]);
        let tuning = ReplayTuning { fill_gates: true, ..Default::default() };
        let run = replay_log(&log, &dir, 1, None, ReplayFrames::All, &tuning).unwrap();
        assert!(!run.rows.iter().any(|r| r.device_ms == 1056), "the uncertain frame is not fused: {:?}", run.skipped);
        assert_eq!(run.rows.len(), 10, "only the ten tracked frames with their own record are fused: {:?}", run.skipped);
        assert_eq!(skipped(&run, HELD_BY_MASK), 1, "{:?}", run.skipped);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn counting_places_every_live_number_exactly_and_marks_disagreement_uncertain() {
        // Anchors at lives 1, 2, 3 on uneven stamps; gates ask for lives 1..=5.
        let mut log = crate::capture::CaptureLog::default();
        log.rows = vec![
            TrackRow { segment: 0, frame: 1, device_ms: 1000, ..Default::default() },
            TrackRow { segment: 0, frame: 2, device_ms: 1056, ..Default::default() },
            TrackRow { segment: 0, frame: 3, device_ms: 1311, ..Default::default() },
        ];
        let mut map = LiveFrameMap::of(&log, 0);
        let gates = [1u64, 2, 3, 4, 5];
        // The recording holds five frames: the counts agree, so lives 4 and 5 are exact.
        map.count(Some(&[1000, 1056, 1311, 1367, 1622]), &gates);
        assert_eq!(map.device_of(4), Some(1367));
        assert_eq!(map.device_of(5), Some(1622));
        assert_eq!(map.live_of(1367), Some(4));
        assert!(map.uncertain.is_empty(), "{:?}", map.uncertain);
        // One recorded frame dropped by a slow disk: the counts disagree, nothing is guessed.
        let mut map = LiveFrameMap::of(&log, 0);
        map.count(Some(&[1000, 1056, 1311, 1622]), &gates);
        assert_eq!(map.device_of(4), None, "a gate in a uncertain stretch is never placed");
        assert_eq!(map.device_of(5), None);
        assert_eq!(map.uncertain_lives_at(1400), Some((4, 5)), "{:?}", map.uncertain);
        assert_eq!(map.uncertain_lives_at(1056), None, "an anchor's own frame is not uncertain");
        // Times that cannot be read at all: every stretch between anchors is uncertain.
        let mut map = LiveFrameMap::of(&log, 0);
        map.count(None, &gates);
        assert_eq!(map.device_of(4), None);
        assert_eq!(map.uncertain_lives_at(1400), Some((4, 5)));
    }
    /// What reading a recording's frame times costs (point 1b of the brief: once per session
    /// that has gates no anchor places, headers only, no pictures decoded). Printed for the
    /// report; the limit is generous — the point is that it is not a decode.
    #[test]
    fn reading_a_recordings_frame_times_is_cheap() {
        let n = 200u64;
        let stamps: Vec<u64> = (1..=n).map(|i| i * 66).collect();
        let rows: Vec<(u64, u64)> = (1..=n).map(|l| (l, stamps[(l - 1) as usize])).collect();
        let gates: Vec<(u64, GateDecision, u64, u64)> = (1..=n).map(|l| (l, GateDecision::Masked, 0, 1)).collect();
        let (dir, log) = session("times", &stamps, &rows, &gates, &[(0, 1, stamps[0])]);
        let mb = std::fs::metadata(dir.join("raw.bin")).unwrap().len() as f64 / 1e6;
        let spans = session_spans(&log.record, &dir);
        let t0 = std::time::Instant::now();
        let times = recorded_frame_times_of(&log.record, &spans, 0).expect("the frame times");
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        println!("frame times of {n} frames ({mb:.1} MB of records): {ms:.1} ms for {} times", times.len());
        assert_eq!(times, stamps);
        assert!(ms < 5000.0, "headers only, not the pictures: {ms:.1} ms");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
