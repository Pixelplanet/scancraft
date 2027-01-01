//! What a captured pass records about how it was made, so the scan can be decoded, tracked,
//! fused and compared again offline (`docs/architecture/scan-sessions.md` section 8): the raw
//! streams (`pass-<id>/raw.bin`, `raw_rgb.bin`, written by the driver while scanning), the
//! capture record (`capture.json`), the per-frame tracking log (`tracking.csv`) and the
//! calibration files (`calibration/`). File formats: `scancraft_io::capture`.
//!
//! A pass's [`CaptureLog`] is shared between the app and the scan worker (which adds a row per
//! frame) and is written with every save.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use scancraft_driver::{DeviceInfo, DeviceTransport, RecordStats, ScanConfig, ScannerCapabilities};
use scancraft_io::capture::{self as files, AppBuild, CaptureEvent, CaptureRecord, CaptureSegment, TrackRow};

pub type SharedCapture = Arc<Mutex<CaptureLog>>;

/// Below this much free space on the drive raw streams are not recorded (scanning goes on).
pub const MIN_FREE_TO_START: u64 = 2 << 30;
/// A running recording stops when the drive has less than this left.
pub const MIN_FREE_WHILE_RECORDING: u64 = 1 << 30;

/// The build of this app.
pub fn app_build() -> AppBuild {
    AppBuild {
        name: "ScanCraft".into(),
        version: env!("CARGO_PKG_VERSION").into(),
        git_commit: env!("SCANCRAFT_GIT_COMMIT").into(),
        git_dirty: env!("SCANCRAFT_GIT_DIRTY") == "1",
        profile: env!("SCANCRAFT_BUILD_PROFILE").into(),
        target: env!("SCANCRAFT_BUILD_TARGET").into(),
    }
}

/// `0.2.0 (abc1234)`, for the interface.
pub fn version_label() -> String {
    let b = app_build();
    let short: String = b.git_commit.chars().take(7).collect();
    format!("{} ({short}{})", b.version, if b.git_dirty { ", modified" } else { "" })
}

/// The device as stored in project files: the serial number replaced by an anonymous hash and
/// the network address left out (projects are shared as test data).
pub fn sanitized_device(info: &DeviceInfo) -> DeviceInfo {
    let mut d = info.clone();
    if !files::is_serial_hash(&d.serial_number) {
        d.serial_number = files::serial_hash(&d.serial_number, &files::install_key());
    }
    match &mut d.active_transport {
        DeviceTransport::WiFi { ip, .. } => *ip = String::new(),
        // A USB link carries the plain serial (it picks the scanner): the same hash instead.
        DeviceTransport::Usb { serial: Some(s), .. } => {
            if !files::is_serial_hash(s) {
                *s = d.serial_number.clone();
            }
        }
        _ => {}
    }
    d
}

/// A live recording of one capture session (not saved; its counters are copied into the record).
#[derive(Debug, Clone)]
pub struct LiveRecording {
    pub segment: usize,
    pub main: Arc<RecordStats>,
    pub rgb: Arc<RecordStats>,
    /// Whether each stream is being recorded at all.
    pub main_on: bool,
    pub rgb_on: bool,
}

/// What a session's scan worker leaves when it ends. It all reaches the pass with the worker's
/// updates, and Stop drops the updates still on their way.
#[derive(Debug, Default, Clone)]
pub struct LeftByWorker {
    /// Every remaining colour picture of the session (`None` when the worker had no colour recorder).
    pub pictures: Option<Vec<scancraft_color::RgbKeyframe>>,
    /// What the pass's model was made on (`PassMeta::track_basis`).
    pub track_basis: Option<scancraft_io::live_mask::TrackBasis>,
    /// `PassMeta::turntable_region`.
    pub turntable_region: Option<scancraft_pipeline::TurntableRegion>,
    /// Every frame the still-background notice took out of the pass in this session.
    pub notice_discarded: Vec<u64>,
    /// The world frame started over in this session.
    pub notice_voided: bool,
}

impl LeftByWorker {
    /// Replaces the session's pictures (`pictures[before..]`) with the worker's complete remaining
    /// list when the worker had a colour recorder. Earlier sessions (`pictures[..before]`) stay.
    pub fn give(self, before: usize, pictures: &mut Vec<scancraft_color::RgbKeyframe>, meta: &mut crate::project::PassMeta) {
        meta.track_basis = self.track_basis.or(meta.track_basis);
        meta.turntable_region = self.turntable_region.or(meta.turntable_region);
        let Some(session_pictures) = self.pictures else { return };
        pictures.truncate(before);
        for mut view in session_pictures {
            view.id = pictures.len() as _;
            pictures.push(view);
        }
    }
}

/// A pass's capture record, tracking log and calibration files (see the module docs).
#[derive(Debug, Default, Clone)]
pub struct CaptureLog {
    pub record: CaptureRecord,
    pub rows: Vec<TrackRow>,
    pub calibration: Vec<(String, Vec<u8>)>,
    pub live: Vec<LiveRecording>,
    /// Recorded live AI mask prompts, masks, and gate decisions (`pass-<id>/live_mask.bin`).
    pub live_masks: Vec<scancraft_io::live_mask::LiveMaskEvent>,
    /// The folder (project, working or staging folder) the running or last session recorded its
    /// raw streams into: its capture files are written there too, at the start, while
    /// recording and at the end, so a recording describes itself even after a crash.
    pub record_root: Option<PathBuf>,
    /// The driver's dropped-frame counters of the running session (set when the session begins).
    pub drops: Option<Arc<scancraft_driver::FrameDropCounters>>,
    /// Colour pictures the pass had when the running or last session began.
    pub pictures_before: usize,
    /// What the session's scan worker left when it ended.
    pub left: Option<LeftByWorker>,
    /// When the running session started (host clock), for row and event times.
    session_start: Option<Instant>,
    /// App tests can hold a processed frame immediately before its tracking row is appended.
    #[cfg(test)]
    pub(crate) test_frame_log_barrier: Option<Arc<TestFrameLogBarrier>>,
}

/// Deterministically pauses the scan worker after tracking and before it publishes a frame row.
#[cfg(test)]
#[derive(Debug, Default)]
pub(crate) struct TestFrameLogBarrier {
    state: std::sync::Mutex<(bool, bool)>,
    changed: std::sync::Condvar,
}

#[cfg(test)]
impl TestFrameLogBarrier {
    pub(crate) fn release_on_drop(self: &Arc<Self>) -> TestFrameLogBarrierGuard {
        TestFrameLogBarrierGuard(self.clone())
    }

    pub(crate) fn pause_once(&self) {
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if state.0 {
            return;
        }
        state.0 = true;
        self.changed.notify_all();
        while !state.1 {
            state = self.changed.wait(state).unwrap_or_else(|e| e.into_inner());
        }
    }

    pub(crate) fn wait_until_paused(&self, limit: std::time::Duration) -> bool {
        let deadline = Instant::now() + limit;
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        while !state.0 {
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return false;
            }
            let (next, timed_out) = self.changed.wait_timeout(state, left).unwrap_or_else(|e| e.into_inner());
            state = next;
            if timed_out.timed_out() && !state.0 {
                return false;
            }
        }
        true
    }

    pub(crate) fn release(&self) {
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        state.1 = true;
        self.changed.notify_all();
    }
}

#[cfg(test)]
pub(crate) struct TestFrameLogBarrierGuard(Arc<TestFrameLogBarrier>);

#[cfg(test)]
impl Drop for TestFrameLogBarrierGuard {
    fn drop(&mut self) {
        self.0.release();
    }
}

#[cfg(test)]
mod test_frame_log_barrier_tests {
    use super::TestFrameLogBarrier;
    use std::{sync::Arc, time::Duration};

    #[test]
    fn release_guard_unblocks_a_paused_worker_when_scope_unwinds() {
        let barrier = Arc::new(TestFrameLogBarrier::default());
        let worker_barrier = barrier.clone();
        let worker = std::thread::spawn(move || worker_barrier.pause_once());
        assert!(barrier.wait_until_paused(Duration::from_secs(60)), "the worker did not reach the barrier");
        let panic = std::panic::catch_unwind(std::panic::AssertUnwindSafe({
            let barrier = barrier.clone();
            move || {
                let _guard = barrier.release_on_drop();
                panic!("simulate a test assertion failure while paused");
            }
        }));
        assert!(panic.is_err());
        worker.join().expect("the barrier guard releases the paused worker");
    }
}

/// What a new capture session starts with.
pub struct SessionStart<'a> {
    pub scan_config: &'a ScanConfig,
    pub device: Option<&'a DeviceInfo>,
    pub capabilities: Option<&'a ScannerCapabilities>,
    pub settings: serde_json::Value,
    pub tracker: serde_json::Value,
    pub info: Option<&'a scancraft_driver::RecordingInfo>,
    /// The recording target given to the driver, when the project records raw streams.
    pub target: Option<&'a scancraft_driver::RecordingTarget>,
    /// The pass folder the raw files are in (for relative names in the record).
    pub pass_dir: Option<&'a Path>,
    pub continued: bool,
    pub seeded: bool,
    pub live_ai: bool,
    /// Why the raw streams are not recorded, when they are not.
    pub not_recorded: Option<String>,
}

fn utc_now() -> (String, u64) {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
    (scancraft_io::fsutil::format_utc(now.as_secs()), now.as_millis() as u64)
}

impl CaptureLog {
    pub fn shared() -> SharedCapture {
        Arc::new(Mutex::new(CaptureLog::default()))
    }

    /// Starts a capture session; returns its index.
    pub fn begin(&mut self, s: SessionStart) -> usize {
        let r = &mut self.record;
        let first = r.captures.is_empty();
        r.format = files::CAPTURE_FORMAT;
        r.app = app_build();
        // Only the file name: the folder (local app data) names the user.
        if let Some(name) = crate::logfile::path().and_then(|p| p.file_name().map(|n| n.to_string_lossy().to_string())) {
            r.app_log = Some(name);
        }
        let mut config_json = serde_json::to_value(s.scan_config).unwrap_or_default();
        // Pin a no-switch decision even for replay with extra frames. Store the
        // resolved mode in the old schema and keep the request in session settings.
        let mut settings = s.settings;
        if s.scan_config.turntable_mode == scancraft_driver::TurntableMode::Auto {
            config_json["turntable_mode"] = "HandheldFreeform".into();
            settings["auto_motion"] = true.into();
        }
        if first {
            r.scan_config = config_json.clone();
            r.device = s.device.map(|d| serde_json::to_value(sanitized_device(d)).unwrap_or_default()).unwrap_or_default();
            r.capabilities = s.capabilities.map(|c| serde_json::to_value(c).unwrap_or_default()).unwrap_or_default();
            r.settings = settings.clone();
            r.tracker = s.tracker;
            r.tracking_log = Some("tracking.csv".into());
            r.turntable = if s.scan_config.turntable_mode == scancraft_driver::TurntableMode::Auto { serde_json::Value::Null } else { turntable_json(s.scan_config, None) };
        }
        if let Some(info) = s.info {
            // The device's files are merged in, not swapped in: earlier sessions' own files
            // (`laser_planes-<n>.json`, the planes a session started with) stay, else a
            // continued pass replays its first session without them (2026-12-07).
            for (name, bytes) in &info.calibration {
                self.calibration.retain(|(n, _)| n != name);
                self.calibration.push((name.clone(), bytes.clone()));
                if !r.calibration.contains(name) {
                    r.calibration.push(name.clone());
                }
            }
        }
        // Raw file names: relative to the pass folder when inside it, else as written.
        let name = |p: &Path| match s.pass_dir.and_then(|d| p.strip_prefix(d).ok()) {
            Some(rel) => rel.to_string_lossy().replace('\\', "/"),
            None => p.display().to_string(),
        };
        let files_written: Vec<PathBuf> = s.info.map(|i| i.files.clone()).unwrap_or_default();
        let (main_on, rgb_on) = match s.target {
            Some(t) => (files_written.contains(&t.main), files_written.contains(&t.rgb)),
            None => (false, false),
        };
        // The files this session wrote: the target's, or (SCANCRAFT_RECORD_DIR) the absolute
        // ones the driver chose, one pair per session.
        let (main_file, rgb_file) = match s.target {
            Some(t) => (main_on.then(|| name(&t.main)), rgb_on.then(|| name(&t.rgb))),
            None => (files_written.first().map(|f| f.display().to_string()), files_written.get(1).map(|f| f.display().to_string())),
        };
        let (started_utc, started_unix_ms) = utc_now();
        let mut segment = CaptureSegment {
            started_utc,
            started_unix_ms,
            continued: s.continued,
            seeded: s.seeded,
            live_ai: s.live_ai,
            scan_config: config_json,
            stream: s.info.map(|i| i.stream.clone()).unwrap_or_default(),
            recorded: Some(main_file.is_some()),
            rgb_recorded: Some(rgb_file.is_some()),
            settings,
            ..Default::default()
        };
        // The first recorded file is the pass's; a session in another file names its own.
        if let Some(f) = main_file {
            match &r.raw_main {
                None => r.raw_main = Some(f),
                Some(m) if *m != f => segment.raw_file = Some(f),
                Some(_) => {}
            }
        }
        if let Some(f) = rgb_file {
            match &r.raw_rgb {
                None => r.raw_rgb = Some(f),
                Some(m) if *m != f => segment.raw_rgb_file = Some(f),
                Some(_) => {}
            }
        }
        if let Some(t) = s.target {
            segment.raw_offset = if main_on { t.main_stats.start_offset.load(std::sync::atomic::Ordering::Relaxed) } else { 0 };
            segment.raw_rgb_offset = if rgb_on { t.rgb_stats.start_offset.load(std::sync::atomic::Ordering::Relaxed) } else { 0 };
        }
        if let Some(why) = &s.not_recorded {
            segment.events.push(CaptureEvent { t_ms: 0, what: format!("raw streams not recorded: {why}") });
        }
        if main_on || rgb_on {
            self.record_root = s.pass_dir.and_then(|d| d.parent()).map(Path::to_path_buf);
        }
        r.captures.push(segment);
        let index = r.captures.len() - 1;
        if let Some(t) = s.target {
            self.live.push(LiveRecording { segment: index, main: t.main_stats.clone(), rgb: t.rgb_stats.clone(), main_on, rgb_on });
        }
        self.session_start = Some(Instant::now());
        self.refresh();
        index
    }

    /// Milliseconds since the running session started.
    pub fn now_ms(&self) -> u64 {
        self.session_start.map_or(0, |t| t.elapsed().as_millis() as u64)
    }

    pub fn event(&mut self, what: impl Into<String>) {
        let t_ms = self.now_ms();
        if let Some(seg) = self.record.captures.last_mut() {
            seg.events.push(CaptureEvent { t_ms, what: what.into() });
        }
    }

    /// Ends the running session (end time, recording counters).
    pub fn end(&mut self) {
        let (ended, _) = utc_now();
        let duration = self.session_start.take().map_or(0.0, |t| t.elapsed().as_secs_f64());
        if let Some(seg) = self.record.captures.last_mut() {
            seg.ended_utc = Some(ended);
            seg.duration_s = (duration * 10.0).round() / 10.0;
        }
        self.refresh();
    }

    /// Copies the driver's dropped-frame counters into the session's frame counts and the log.
    /// Called once when the scan worker ends: a new stream start resets the counters, and the
    /// worker's own newest-frame skips are already counted as `skipped_for_newer`.
    pub fn record_driver_drops(&mut self, segment: usize) {
        let Some(d) = self.drops.as_ref().map(|c| c.snapshot()) else { return };
        if let Some(s) = self.record.captures.get_mut(segment) {
            s.frames.weak_signal = d.weak_signal;
            s.frames.device_unsent = d.device_unsent;
            s.frames.latest_replaced = d.latest_replaced;
            s.frames.packet_replaced = d.packet_replaced;
        }
        if d.device_unsent + d.latest_replaced + d.packet_replaced > 0 {
            log::warn!(
                "frames dropped in the driver: {} replaced by a newer frame before the scan worker took them, {} replaced in the newest-frame slot before they were processed, {} packets replaced before they were decoded",
                d.device_unsent,
                d.latest_replaced,
                d.packet_replaced
            );
        }
    }

    /// Laser lines: where session `segment`'s planes came from; the planes it started with are
    /// kept as a calibration file (`laser_planes-<segment>.json`), so a replay uses the same
    /// ones whatever the plane cache of the computer holds.
    pub fn set_laser_planes(&mut self, segment: usize, origin: &scancraft_laser::PlanesOrigin, start: Option<&scancraft_laser::planes::LaserPlaneSet>) {
        use scancraft_laser::PlanesOrigin as O;
        let label = match origin {
            O::Unknown => "unknown",
            O::Given => "given",
            O::Env(_) => "env",
            O::Cache(_) => "cache",
            O::Online => "online",
            O::Model => "model",
        };
        let file = start.and_then(|p| serde_json::to_vec_pretty(p).ok()).map(|bytes| {
            let name = format!("laser_planes-{segment}.json");
            self.calibration.retain(|(n, _)| *n != name);
            self.calibration.push((name.clone(), bytes));
            if !self.record.calibration.contains(&name) {
                self.record.calibration.push(name.clone());
            }
            name
        });
        if let Some(seg) = self.record.captures.get_mut(segment) {
            seg.laser_planes = serde_json::json!({ "origin": label, "file": file, "planes": start.map(|p| p.planes.len()) });
        }
    }

    /// The turntable capture volume, once the pipeline found it.
    pub fn set_turntable_region(&mut self, config: &ScanConfig, region: Option<scancraft_pipeline::TurntableRegion>) {
        let mut resolved = config.clone();
        if resolved.turntable_mode == scancraft_driver::TurntableMode::Auto {
            resolved.turntable_mode = scancraft_driver::TurntableMode::TurntableContinuous;
        }
        self.record.turntable = turntable_json(&resolved, region);
    }

    /// Copies the live recording counters into the record.
    pub fn refresh(&mut self) {
        for live in &self.live {
            if let Some(seg) = self.record.captures.get_mut(live.segment) {
                seg.recording = if live.main_on { serde_json::to_value(live.main.snapshot()).unwrap_or_default() } else { serde_json::Value::Null };
                seg.rgb_recording = if live.rgb_on { serde_json::to_value(live.rgb.snapshot()).unwrap_or_default() } else { serde_json::Value::Null };
            }
        }
    }

    /// Bytes of raw stream recorded for the pass (all sessions, both streams).
    pub fn raw_bytes(&self) -> u64 {
        let bytes = |v: &serde_json::Value| v.get("bytes_written").and_then(|b| b.as_u64()).unwrap_or(0);
        let mut total = 0;
        for (i, seg) in self.record.captures.iter().enumerate() {
            match self.live.iter().find(|l| l.segment == i) {
                Some(l) => {
                    total += if l.main_on { l.main.bytes_written.load(std::sync::atomic::Ordering::Relaxed) } else { 0 };
                    total += if l.rgb_on { l.rgb.bytes_written.load(std::sync::atomic::Ordering::Relaxed) } else { 0 };
                }
                None => total += bytes(&seg.recording) + bytes(&seg.rgb_recording),
            }
        }
        total
    }

    /// Records dropped because the disk could not keep up (all sessions).
    pub fn dropped_records(&self) -> u64 {
        self.live.iter().map(|l| l.main.records_dropped.load(std::sync::atomic::Ordering::Relaxed) + l.rgb.records_dropped.load(std::sync::atomic::Ordering::Relaxed)).sum::<u64>()
            + self
                .record
                .captures
                .iter()
                .enumerate()
                .filter(|(i, _)| !self.live.iter().any(|l| l.segment == *i))
                .map(|(_, s)| [&s.recording, &s.rgb_recording].iter().filter_map(|v| v.get("records_dropped").and_then(|b| b.as_u64())).sum::<u64>())
                .sum::<u64>()
    }

    /// The live recordings' counters (to wait for them to finish writing).
    pub fn recording_stats(&self) -> Vec<Arc<RecordStats>> {
        self.live.iter().flat_map(|l| [l.main_on.then(|| l.main.clone()), l.rgb_on.then(|| l.rgb.clone())]).flatten().collect()
    }

    /// Whether any session recorded a raw stream (anywhere).
    pub fn has_raw(&self) -> bool {
        self.record.raw_main.is_some() || self.record.raw_rgb.is_some()
    }

    /// The capture record of a pass added from another project: everything but the raw
    /// recordings, which stay in that project (`raw_source` says where).
    pub fn without_raw(&self, project: &str, pass: u32) -> CaptureLog {
        let mut log = self.clone();
        let had = log.has_raw();
        let r = &mut log.record;
        if had && r.raw_source.is_none() {
            r.raw_source = Some(format!("{project}, pass {pass}"));
        }
        (r.raw_main, r.raw_rgb) = (None, None);
        for c in &mut r.captures {
            (c.raw_file, c.raw_rgb_file) = (None, None);
        }
        log.live.clear();
        // (Given to the copy already; kept, it could put pictures back that were taken out of it later.)
        log.left = None;
        log.record_root = None;
        log
    }
}

fn turntable_json(config: &ScanConfig, region: Option<scancraft_pipeline::TurntableRegion>) -> serde_json::Value {
    if config.turntable_mode == scancraft_driver::TurntableMode::HandheldFreeform {
        return serde_json::Value::Null;
    }
    let c = scancraft_pipeline::TurntableConfig::default();
    serde_json::json!({
        "mode": config.turntable_mode,
        "config": {
            "init_frames": c.init_frames,
            "plane_margin_mm": c.plane_margin_mm,
            "radius_mm": c.radius_mm,
            "height_mm": c.height_mm,
            "radius_factor": c.radius_factor,
            "auto_margin_mm": c.auto_margin_mm,
            "max_radius_mm": c.max_radius_mm,
            "min_up": c.min_up,
        },
        // In the (fixed) sensor frame: +X right, +Y forward, +Z up, mm.
        "region": region.map(|r| serde_json::json!({
            "normal": r.normal.to_array(),
            "offset_mm": r.offset,
            "center": r.center.to_array(),
            "radius_mm": r.radius_mm,
            "height_mm": r.height_mm,
            "plane_margin_mm": r.plane_margin_mm,
            // What is kept below the plane (the disc, or the foot of the part).
            "base": r.base.map(|b| serde_json::json!({ "depth_mm": b.depth_mm, "radius_mm": b.radius_mm })),
        })),
    })
}

/// Writes a pass's capture files into the project folder `dir`.
pub fn write(dir: &Path, id: u32, log: &mut CaptureLog) -> Result<(), String> {
    log.refresh();
    files::write_tracking_log(&dir.join(files::tracking_log_path(id)), &log.rows).map_err(|e| e.to_string())?;
    if !log.live_masks.is_empty() {
        scancraft_io::live_mask::write_live_masks(&dir.join(scancraft_io::project::live_mask_path(id)), &log.live_masks)
            .map_err(|e| e.to_string())?;
    }
    if !log.calibration.is_empty() {
        files::write_calibration(&dir.join(files::calibration_dir(id)), &log.calibration).map_err(|e| e.to_string())?;
    }
    // Readers use the capture record's end time to detect the stop snapshot.
    // Publish it after the corresponding tracking log and other capture files.
    files::write_capture(&dir.join(files::capture_path(id)), &log.record).map_err(|e| e.to_string())?;
    Ok(())
}

/// A pass's capture files from the project folder `dir`, if it has a capture record.
pub fn read(dir: &Path, id: u32) -> Option<CaptureLog> {
    read_noting(dir, id).map(|(log, _)| log)
}

/// [`read`], with the files beside the record (relative to `dir`) that are there and could not be
/// read: the record is used without them.
pub fn read_noting(dir: &Path, id: u32) -> Option<(CaptureLog, Vec<String>)> {
    let path = dir.join(files::capture_path(id));
    if !path.is_file() {
        return None;
    }
    let record = match files::read_capture(&path) {
        Ok(r) => r,
        Err(e) => {
            log::warn!("the capture record of pass {id} is not used: {e}");
            return None;
        }
    };
    let log_path = dir.join(files::tracking_log_path(id));
    let rows = match files::read_tracking_log(&log_path) {
        Ok(rows) => rows,
        // (Used without its rows, the next save would write an empty log over the file.)
        Err(e) if log_path.exists() => {
            log::warn!("the capture record of pass {id} is not used: {}: {e}", log_path.display());
            return None;
        }
        Err(_) => Vec::new(),
    };
    let calibration_dir = dir.join(files::calibration_dir(id));
    let there = |n: &String| scancraft_io::fsutil::is_safe_relative(n) && calibration_dir.join(n).exists();
    let calibration = files::read_calibration(&calibration_dir, &record.calibration);
    let lost = record.calibration.iter().filter(|n| there(n) && !calibration.iter().any(|(c, _)| c == *n));
    let mut unread: Vec<String> = lost.map(|n| format!("{}/{n}", files::calibration_dir(id))).collect();
    let live_masks_path = dir.join(scancraft_io::project::live_mask_path(id));
    let live_masks = if live_masks_path.is_file() {
        scancraft_io::live_mask::read_live_masks(&live_masks_path).unwrap_or_else(|e| {
            log::warn!("live mask log of pass {id} is not used: {e}");
            unread.push(scancraft_io::project::live_mask_path(id));
            Vec::new()
        })
    } else {
        Vec::new()
    };
    let log = CaptureLog {
        record,
        rows,
        calibration,
        live: Vec::new(),
        live_masks,
        record_root: None,
        drops: None,
        pictures_before: 0,
        left: None,
        session_start: None,
        #[cfg(test)]
        test_frame_log_barrier: None,
    };
    Some((log, unread))
}

/// Credits each completed background merge to the row for its input frame. Repeated IR pairs
/// can place intervening depth frames that have no tracking row, but still count in the session.
pub fn put_frame_fusion(rows: &mut [scancraft_io::capture::TrackRow], segment: u32, counts: &[(u64, usize)]) -> u64 {
    for &(frame, count) in counts {
        if let Some(row) = rows.iter_mut().rev().take_while(|r| r.segment == segment).find(|r| r.frame == frame) {
            row.new_points += count as u64;
        }
    }
    counts.iter().map(|&(_, count)| count as u64).sum()
}

/// Puts keyframes made after their frame's row was written (`PassPipeline::take_deferred_keyframes`:
/// marker-placed depth fused when the next marker pose came) on that frame's row of `segment`;
/// returns how many rows got one. Rows are searched from the end (the frame is recent).
pub fn put_late_keyframes(rows: &mut [TrackRow], segment: u32, keyframes: &[(u64, u64)]) -> u64 {
    let mut put = 0;
    for &(frame, id) in keyframes {
        if let Some(row) = rows.iter_mut().rev().take_while(|r| r.segment == segment).find(|r| r.frame == frame) {
            row.keyframe = Some(id);
            put += 1;
        }
    }
    put
}

/// The state name of a tracking status in the tracking log.
/// The tracking-log state of a frame: [`state_name`], or `locating` for a frame that is lost
/// because the session is still finding its place in the model (Continue Pass; old Same Position records).
pub fn status_name(status: &scancraft_slam::TrackingStatus) -> &'static str {
    if status.locating && matches!(status.state, scancraft_slam::TrackingState::Lost | scancraft_slam::TrackingState::Idle) {
        "locating"
    } else {
        state_name(status.state)
    }
}

pub fn state_name(state: scancraft_slam::TrackingState) -> &'static str {
    match state {
        scancraft_slam::TrackingState::Idle => "idle",
        scancraft_slam::TrackingState::Tracking => "tracking",
        scancraft_slam::TrackingState::Slow => "slow",
        scancraft_slam::TrackingState::Lost => "lost",
    }
}

#[cfg(test)]
mod left_by_worker_tests {
    use super::*;

    fn picture(id: u64, timestamp_ms: u64) -> scancraft_color::RgbKeyframe {
        scancraft_color::RgbKeyframe {
            id,
            timestamp_ms,
            jpeg: Arc::new(vec![timestamp_ms as u8]),
            width: 1,
            height: 1,
            camera: Arc::new(scancraft_core::ColorCamera {
                width: 1,
                height: 1,
                intrinsics: scancraft_core::PinholeIntrinsics { fx: 1.0, fy: 1.0, cx: 0.0, cy: 0.0 },
                distortion: [0.0; 5],
                rotation: glam::Mat3::IDENTITY,
                translation: glam::Vec3::ZERO,
            }),
            sensor_pose: Default::default(),
            camera_pose: Default::default(),
            sharpness: 0.0,
            depth_frame_index: timestamp_ms,
            object: None,
        }
    }

    fn pictures(timestamps: &[u64]) -> Vec<scancraft_color::RgbKeyframe> {
        timestamps.iter().enumerate().map(|(id, &t)| picture(id as u64, t)).collect()
    }

    fn left(pictures: Option<Vec<scancraft_color::RgbKeyframe>>) -> LeftByWorker {
        LeftByWorker { pictures, ..Default::default() }
    }

    fn meta() -> crate::project::PassMeta {
        crate::project::PassMeta::imported(String::new())
    }

    fn state(pictures: &[scancraft_color::RgbKeyframe]) -> Vec<(u64, u64)> {
        pictures.iter().map(|p| (p.id, p.timestamp_ms)).collect()
    }

    fn assert_state(pictures: &[scancraft_color::RgbKeyframe], expected: &[(u64, u64)]) {
        assert_eq!(state(pictures).as_slice(), expected);
    }

    #[test]
    fn case_a_worker_remaining_pictures_replace_a_stale_wrong_pose_suffix() {
        // The app still has the wrong-pose suffix because Stop dropped the update that removed it.
        let before = 2;
        let mut app = pictures(&[10, 11, 20, 21, 22, 23]);
        let mut remaining = pictures(&[20, 21, 24]);
        for (i, picture) in remaining.iter_mut().enumerate() {
            picture.id = 100 + i as u64;
        }

        left(Some(remaining)).give(before, &mut app, &mut meta());

        // Earlier sessions stay; every remaining worker picture appears once with a fresh id.
        assert_state(&app, &[(0, 10), (1, 11), (2, 20), (3, 21), (4, 24)]);
    }

    #[test]
    fn case_b_ended_world_pictures_are_replaced_even_when_void_update_was_dropped() {
        // First session (before = 0): app received [1, 2] before start_over(); Stop dropped the
        // void update while the new world captured [10, 11, 12].
        let mut app = pictures(&[1, 2]);
        let remaining = pictures(&[10, 11, 12]);

        left(Some(remaining)).give(0, &mut app, &mut meta());

        assert_state(&app, &[(0, 10), (1, 11), (2, 12)]);
    }

    #[test]
    fn case_c_continue_pass_preserves_earlier_sessions_and_does_not_duplicate() {
        // Continued session (before = 2): earlier session's [10, 11] stay, current session's
        // live [30, 31] are replaced cleanly by the worker's [30, 31, 32] without duplication.
        let before = 2;
        let mut app = pictures(&[10, 11, 30, 31]);
        let remaining = pictures(&[30, 31, 32]);

        left(Some(remaining)).give(before, &mut app, &mut meta());

        assert_state(&app, &[(0, 10), (1, 11), (2, 30), (3, 31), (4, 32)]);
    }

    #[test]
    fn worker_without_colour_recorder_leaves_existing_pictures_alone() {
        let mut app = pictures(&[10, 11]);
        left(None).give(2, &mut app, &mut meta());
        assert_state(&app, &[(0, 10), (1, 11)]);
    }

    #[test]
    fn direct_seam_cloned_handoffs_are_authoritative_and_idempotent() {
        let before = 2;
        let mut original = pictures(&[10, 11, 20, 21, 22]);
        let mut copied = original.clone();
        let left = left(Some(pictures(&[20, 21, 24])));
        let mut original_meta = meta();
        let mut copied_meta = meta();

        // Add Passes clones the handoff for a parked tab; showing that tab takes the original.
        left.clone().give(before, &mut copied, &mut copied_meta);
        left.clone().give(before, &mut original, &mut original_meta);
        // A direct repeat over an already-updated list must not append a second copy.
        left.give(before, &mut copied, &mut copied_meta);

        let expected = [(0, 10), (1, 11), (2, 20), (3, 21), (4, 24)];
        assert_state(&original, &expected);
        assert_state(&copied, &expected);
    }
}

#[cfg(test)]
mod sanitize_tests {
    use super::*;

    /// The record says what was kept below the turntable's plane, and that nothing was.
    #[test]
    fn the_record_names_the_body_kept_under_the_turntable_plane() {
        let config = ScanConfig { turntable_mode: scancraft_driver::TurntableMode::TurntableContinuous, ..ScanConfig::default() };
        let region = scancraft_pipeline::TurntableRegion {
            normal: glam::Vec3::Z,
            offset: 5.0,
            center: glam::Vec3::new(0.0, 0.0, 5.0),
            radius_mm: 80.0,
            height_mm: 120.0,
            plane_margin_mm: 3.0,
            base: Some(scancraft_pipeline::RegionBase { depth_mm: 12.5, radius_mm: 105.0 }),
        };
        let json = turntable_json(&config, Some(region));
        assert_eq!(json["region"]["base"], serde_json::json!({ "depth_mm": 12.5, "radius_mm": 105.0 }));
        let json = turntable_json(&config, Some(scancraft_pipeline::TurntableRegion { base: None, ..region }));
        assert!(json["region"]["base"].is_null() && json["region"]["radius_mm"] == 80.0);
    }

    #[test]
    fn a_usb_link_keeps_no_plain_serial() {
        let serial = "D00000000B0S00E1B";
        let info = DeviceInfo {
            vendor: "Revopoint".into(),
            model: "POP 4".into(),
            serial_number: serial.into(),
            firmware_version: "v5.3.99".into(),
            active_transport: DeviceTransport::Usb { vid: 0x2207, pid: 0x110C, serial: Some(serial.into()), control_interface: 0, stream_endpoint: 0 },
            depth_resolution: (640, 512),
            rgb_resolution: None,
            recommended_distance_range_mm: (250.0, 500.0),
            imu_to_sensor: None,
        };
        let d = sanitized_device(&info);
        let json = serde_json::to_string(&d).unwrap();
        assert!(!json.contains(serial), "{json}");
        let DeviceTransport::Usb { serial: Some(s), .. } = &d.active_transport else { panic!("transport changed") };
        assert_eq!(s, &d.serial_number);
    }

    #[test]
    fn frames_the_driver_dropped_reach_the_capture_record() {
        let counters = Arc::new(scancraft_driver::FrameDropCounters::default());
        counters.observe_signal(false);
        counters.observe_signal(false);
        assert_eq!(counters.snapshot().weak_streak, 2);
        counters.observe_signal(true);
        assert_eq!(counters.snapshot().weak_streak, 0);
        counters.count_unsent();
        counters.count_latest_replaced();
        counters.count_latest_replaced();
        counters.count_packet_replaced();
        let mut log = CaptureLog::default();
        log.record.captures.push(Default::default());
        log.drops = Some(counters);
        log.record_driver_drops(0);
        let f = &log.record.captures[0].frames;
        assert_eq!(f.weak_signal, 2);
        assert_eq!((f.device_unsent, f.latest_replaced, f.packet_replaced), (1, 2, 1));
        // A session without a driver counter (simulator, replay) writes nothing.
        let mut plain = CaptureLog::default();
        plain.record.captures.push(Default::default());
        plain.record_driver_drops(0);
        let f = &plain.record.captures[0].frames;
        assert_eq!((f.device_unsent, f.latest_replaced), (0, 0));
    }

    #[test]
    fn a_continued_session_keeps_the_planes_the_first_one_started_with() {
        let config = ScanConfig::default();
        let info = scancraft_driver::RecordingInfo { calibration: vec![("camparam.yaml".into(), b"a".to_vec())], ..Default::default() };
        let start = |continued| SessionStart {
            scan_config: &config,
            device: None,
            capabilities: None,
            settings: serde_json::Value::Null,
            tracker: serde_json::Value::Null,
            info: Some(&info),
            target: None,
            pass_dir: None,
            continued,
            seeded: false,
            live_ai: false,
            not_recorded: None,
        };
        let planes = scancraft_laser::planes::LaserPlaneSet::default();
        let mut log = CaptureLog::default();
        let s0 = log.begin(start(false));
        log.set_laser_planes(s0, &scancraft_laser::PlanesOrigin::Online, Some(&planes));
        log.end();
        let s1 = log.begin(start(true));
        log.set_laser_planes(s1, &scancraft_laser::PlanesOrigin::Online, Some(&planes));
        let names: Vec<&str> = log.calibration.iter().map(|(n, _)| n.as_str()).collect();
        for name in ["camparam.yaml", "laser_planes-0.json", "laser_planes-1.json"] {
            assert_eq!(names.iter().filter(|n| **n == name).count(), 1, "{name} once in {names:?}");
            assert!(log.record.calibration.iter().any(|n| n == name), "{name} listed in the record");
        }
    }
}
