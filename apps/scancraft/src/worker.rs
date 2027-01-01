//! Background workers: turn raw scan frames into camera previews, a distance reading, a tracked
//! pose and world-space points; and turn preview frames into previews and a distance reading.

use eframe::egui::ColorImage;
use scancraft_core::{DepthMap, PreviewFrame, RgbImage, SensorFrame, Transform};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::sync::atomic::{AtomicBool, Ordering};

use scancraft_slam::{Tracker, TrackerConfig};
use tokio::sync::mpsc;

pub use crate::live_ai::LiveAiState;
use crate::live_ai::{Gate, LiveAiRunner, SceneChoice, TrackBasis};
use crate::mask_wait::{MaskWait, Waiting, MASK_WAITS, PER_ARRIVAL, WINDOW};
use crate::scene_basis::SceneDetector;
use crate::model::{DeviceEvent, FrameRates, KeyframeInfo, ScanUpdate, SharedTracker, WorkerEndReason};

/// The scan workers the app started, by pass. A Stop ends the capture from the event loop while
/// the worker can still be processing the frame it had queued (at most one), and that frame's row
/// reaches the pass's tracking log after the stop's capture files are written. A pass's capture
/// files are therefore only final once its worker has ended: `wait` holds a save back until then,
/// and the worker writes the files once more when it ends.
///
/// Keyed by pass id, one registry per tab (swapped with the tab in `swap_project`): a save waits
/// only for the workers of the tab it runs in. Tab switching is NOT held while a worker drains
/// (only while a capture runs or a job works), so a worker of another tab can end while this tab
/// captures — pass ids repeat between tabs, and the capture token (`ScanCraftApp::active_capture`)
/// tells their ended events apart, not the pass id.
#[derive(Default)]
pub struct ScanWorkers {
    running: Mutex<std::collections::HashMap<u32, usize>>,
    done: std::sync::Condvar,
}

impl ScanWorkers {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    /// A worker of pass `pass` has started.
    pub fn begin(&self, pass: u32) {
        let mut map = self.running.lock().unwrap_or_else(|e| e.into_inner());
        *map.entry(pass).or_insert(0) += 1;
    }

    /// A worker of pass `pass` has ended (and written its capture files).
    pub fn end(&self, pass: u32) {
        let mut map = self.running.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(n) = map.get_mut(&pass) {
            *n = n.saturating_sub(1);
            if *n == 0 {
                map.remove(&pass);
            }
        }
        drop(map);
        self.done.notify_all();
    }

    /// How many workers of `pass` are still running.
    pub fn running(&self, pass: u32) -> usize {
        self.running.lock().unwrap_or_else(|e| e.into_inner()).get(&pass).copied().unwrap_or(0)
    }

    /// Whether any pass still has a worker running (tests wait on this).
    #[cfg(test)]
    pub fn any(&self) -> bool {
        !self.running.lock().unwrap_or_else(|e| e.into_inner()).is_empty()
    }

    /// Waits until no worker of `pass` runs, at most `limit`; whether none does.
    pub fn wait(&self, pass: u32, limit: std::time::Duration) -> bool {
        let deadline = std::time::Instant::now().checked_add(limit).unwrap_or_else(std::time::Instant::now);
        let mut map = self.running.lock().unwrap_or_else(|e| e.into_inner());
        loop {
            if map.get(&pass).copied().unwrap_or(0) == 0 {
                return true;
            }
            let left = deadline.saturating_duration_since(std::time::Instant::now());
            if left.is_zero() {
                return false;
            }
            let (guard, timeout) = self.done.wait_timeout(map, left).unwrap_or_else(|e| e.into_inner());
            map = guard;
            if timeout.timed_out() && map.get(&pass).copied().unwrap_or(0) > 0 {
                return false;
            }
        }
    }
}

/// Frees a scan worker's registry entry and tells the app that the worker ended, on every way
/// out — including a panic inside the worker. A panicking spawned task never reaches the code
/// after `worker.await`, and a save would then wait its full limit for a worker that cannot end;
/// dropping this guard runs on panic unwind too.
pub struct WorkerEnded {
    workers: Arc<ScanWorkers>,
    pass: u32,
    /// The capture start this worker belongs to (`ScanCraftApp::active_capture`): pass ids and
    /// session numbers repeat between tabs and sessions, the token does not.
    token: u64,
    tx: mpsc::Sender<DeviceEvent>,
    reason: WorkerEndReason,
}

impl WorkerEnded {
    pub fn new(workers: Arc<ScanWorkers>, pass: u32, token: u64, tx: mpsc::Sender<DeviceEvent>) -> Self {
        // A worker that never returns a reason (a panic) did not end because its stream closed.
        Self { workers, pass, token, tx, reason: WorkerEndReason::Failed }
    }

    /// The worker ended by itself for this reason (its capture files are written first).
    pub fn set_reason(&mut self, reason: WorkerEndReason) {
        self.reason = reason;
    }
}

impl Drop for WorkerEnded {
    fn drop(&mut self) {
        self.workers.end(self.pass);
        let event = DeviceEvent::ScanWorkerEnded { token: self.token, pass: self.pass, reason: self.reason };
        match self.tx.try_send(event) {
            Ok(()) | Err(mpsc::error::TrySendError::Closed(_)) => {}
            Err(mpsc::error::TrySendError::Full(event)) => {
                // The event loop is busy with a full queue: deliver it from a task rather than
                // lose it (the app would stay "capturing" over a worker that has ended). `Drop`
                // can also run during shutdown, where there is no runtime to spawn on.
                if let Ok(handle) = tokio::runtime::Handle::try_current() {
                    let tx = self.tx.clone();
                    handle.spawn(async move {
                        let _ = tx.send(event).await;
                    });
                }
            }
        }
    }
}

/// Events per second over a sliding window.
#[derive(Debug, Default)]
pub struct RateWindow {
    stamps: std::collections::VecDeque<std::time::Instant>,
}

impl RateWindow {
    const WINDOW: std::time::Duration = std::time::Duration::from_secs(2);

    pub fn tick(&mut self, now: std::time::Instant) {
        self.stamps.push_back(now);
        self.trim(now);
    }

    fn trim(&mut self, now: std::time::Instant) {
        while self.stamps.front().is_some_and(|t| now.duration_since(*t) > Self::WINDOW) {
            self.stamps.pop_front();
        }
    }

    /// Events per second; 0 until there are two events in the window.
    pub fn rate(&mut self, now: std::time::Instant) -> f32 {
        self.trim(now);
        match (self.stamps.front(), self.stamps.len()) {
            (Some(first), n) if n >= 2 => {
                // Over the window once it is full, else over the span seen so far.
                let span = now.duration_since(*first).as_secs_f32().max(1e-3);
                (n - 1) as f32 / span
            }
            _ => 0.0,
        }
    }
}

/// Settings the worker needs.
#[derive(Clone, Debug)]
pub struct WorkerConfig {
    pub min_mm: f32,
    pub max_mm: f32,
    /// Spacing of the fused surface.
    pub point_pitch_mm: f32,
    /// IMU mounting reported by the device, for the tracker's motion prior.
    pub imu_to_sensor: Option<[f32; 4]>,
    /// The scanner's factory laser model (`metroExtra.bin`, parsed from the calibration the
    /// driver reported at start), for `SCANCRAFT_LASER_PAIRING=metro|metro+planes`.
    pub laser_metro: Option<scancraft_laser::metro::MetroModel>,
    /// Why the live AI mask cannot work in this scan (`live_ai::mask_off_reason`, decided by the
    /// app before the start): the pass is then captured unmasked.
    pub live_mask_off: Option<String>,
    /// How the scanner is connected (decides the depth timing of Full-field HD + Marker,
    /// `scancraft_pipeline::marker_depth_defaults`); `None` if unknown.
    pub transport: Option<scancraft_driver::DeviceTransport>,
    /// The pass runs the marker detector's short laser-line-piece rules (Cross Lines + Dark; the
    /// pass's `marker_line_pieces`, see `scancraft_pipeline::PipelineOptions::marker_line_pieces`).
    pub marker_line_pieces: bool,
    /// Tests: the colour-geometry capture version this pass runs and records, overriding
    /// [`COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES`] (`None`: the constant). The capture record
    /// names the version the pass actually ran with.
    pub colour_geometry_version: Option<u8>,
    /// A new pass fuses its frames into one layer (the pass's `one_layer_fusion`,
    /// `scancraft_pipeline::one_layer_default`). Read when the tracker is made ([`new_tracker`]).
    pub one_layer: bool,
    /// Hybrid HD: `scancraft_pipeline::PipelineOptions::hybrid_dots`.
    pub hybrid_dots: scancraft_pipeline::hybrid::DotFill,
    /// Hybrid HD: `scancraft_pipeline::PipelineOptions::hybrid_movement`.
    pub hybrid_movement: bool,
    /// Cross Lines + Color / Feature: `scancraft_pipeline::PipelineOptions::wide_dots`.
    pub wide_dots: bool,
    /// Cross Lines + Color / Feature: `scancraft_pipeline::PipelineOptions::dot_place`.
    pub dot_place: bool,
    /// Turntable: `scancraft_pipeline::PipelineOptions::leave_out_still`.
    pub leave_out_still: bool,
    /// Turntable Color / Feature: `scancraft_pipeline::PipelineOptions::still_background`.
    pub still_background: bool,
    /// Tests: override whether the colour feature search runs ahead on the frame pool in a pass
    /// whose frames wait for the live AI mask (`None`: on, as the live app runs it; `Some(false)`
    /// measures every frame in place, to compare both ways).
    pub colour_ahead: Option<bool>,
}

/// A pass with the live AI mask on whose frames cannot be masked from its start (no colour image
/// or calibration, no depth image) goes on unmasked once that has lasted [`MASK_STARVED_TIME`] by
/// the scanner's clock (frame time stamps) over at least [`MASK_STARVED_MIN_FRAMES`] frames, or
/// [`MASK_STARVED_HOST_TIME`] by the host's (time stamps that do not move, a slow host):
/// holding them would capture nothing, for ever.
/// The wait is long enough for a colour stream that opens after the depth stream (the POP 4 opens
/// colour only once depth runs; over USB a second Media Foundation source). Once a frame could be
/// masked, colour and depth are known to work in this pass: a later gap is held, as a short
/// Wi-Fi or reader stall, and masking goes on when the images come back.
const MASK_STARVED_MIN_FRAMES: u32 = 5;
const MASK_STARVED_TIME: std::time::Duration = std::time::Duration::from_secs(6);
const MASK_STARVED_HOST_TIME: std::time::Duration = std::time::Duration::from_secs(20);
/// How often a worker that gets no frames looks whether surface was merged since the scan was paused.
const PAUSE_LOOK: std::time::Duration = std::time::Duration::from_millis(250);

/// The colour-geometry capture version new passes run and record (S6 of the colour-geometry
/// plan, `docs/reports/2026-12-21-colour-geometry-s1.md`): 0 = off, 1 = S1 (colour keyframes
/// anchored at the colour proposal, silhouette depth-edge rejection) on turntable Color passes, 2 =
/// S1 with the joint fit of colour and shape (`docs/reports/2026-12-28-turntable-firm.md`), 3 = 2 with
/// pictures without usable print placed by shape alone, as before the joint fit, 4 = 3 with that
/// shape path ending once colour has led the pass, and two agreeing pictures bringing the joint fit back
/// where no motion is known (`docs/reports/2026-12-28-turntable-firm.md`, "After the review of the
/// switch").
/// New dense Color passes, and since 2026-12-30 Feature ones with lit pictures
/// (`scancraft_pipeline::feature_with_pictures`), apply it through `ColourGeometryOptions::for_capture_version` and
/// record it in `capture.json` (`colour_geometry_version`); a replay maps the recorded version
/// back, so passes recorded before this field existed replay bit-identically. Every other pass
/// records nothing. 3 since 2026-12-28 by the owner's decision, for the next test build: checked on
/// recordings (Hybrid HD), not yet on a live scan. 4 since the review of that switch the same day:
/// checked on the simulator only. Version 5 adds dim print and its hold.
/// Version 6 adds whole-pass picture return for turntable and handheld Color.
pub const COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES: u8 = 6;

/// Grey preview of an 8-bit IR (or RGB) image, at most `max_w` wide.
pub fn ir_preview(img: &RgbImage, max_w: usize) -> Option<ColorImage> {
    let (w, h) = (img.width as usize, img.height as usize);
    if w == 0 || h == 0 || img.data.len() < w * h * img.channels.max(1) as usize {
        return None;
    }
    let step = (w / max_w.max(1)).max(1);
    let (pw, ph) = (w / step, h / step);
    let ch = img.channels.max(1) as usize;
    let mut out = Vec::with_capacity(pw * ph * 4);
    if ch == 1 {
        // The IR images: the `step` source rows of a row of cells are folded into one row of
        // maxima first (a plain element-wise maximum over contiguous bytes, which vectorises),
        // then each run of `step` maxima into one grey value. The general loop below indexes every
        // pixel of every cell (~5 ms for a 1280x1024 image).
        let span = pw * step;
        let mut folded = vec![0u8; span];
        for py in 0..ph {
            folded.fill(0);
            for y in py * step..(py * step + step).min(h) {
                for (m, &v) in folded.iter_mut().zip(&img.data[y * w..y * w + span]) {
                    *m = (*m).max(v);
                }
            }
            for cell in folded.chunks_exact(step) {
                let v = cell.iter().copied().max().unwrap_or(0);
                out.extend_from_slice(&[v, v, v, 255]);
            }
        }
        return Some(ColorImage::from_rgba_unmultiplied([pw, ph], &out));
    }
    for py in 0..ph {
        for px in 0..pw {
            let (x0, y0) = (px * step, py * step);
            // Max-pool the cell so one-pixel laser lines survive downsampling.
            let mut v = [0u8; 3];
            for y in y0..(y0 + step).min(h) {
                for x in x0..(x0 + step).min(w) {
                    let i = (y * w + x) * ch;
                    for c in 0..3 {
                        v[c] = v[c].max(img.data[i + if ch >= 3 { c } else { 0 }]);
                    }
                }
            }
            out.extend_from_slice(&[v[0], v[1], v[2], 255]);
        }
    }
    Some(ColorImage::from_rgba_unmultiplied([pw, ph], &out))
}

/// Colour preview of an 8-bit RGB image, at most `max_w` wide (nearest-cell sample).
pub fn rgb_preview(img: &RgbImage, max_w: usize) -> Option<ColorImage> {
    let (w, h) = (img.width as usize, img.height as usize);
    let ch = img.channels.max(1) as usize;
    if w == 0 || h == 0 || ch < 3 || img.data.len() < w * h * ch {
        return None;
    }
    let step = (w / max_w.max(1)).max(1);
    let (pw, ph) = ((w / step).max(1), (h / step).max(1));
    let mut out = Vec::with_capacity(pw * ph * 4);
    for py in 0..ph {
        for px in 0..pw {
            let x = (px * step + step / 2).min(w - 1);
            let y = (py * step + step / 2).min(h - 1);
            let i = (y * w + x) * ch;
            out.extend_from_slice(&[img.data[i], img.data[i + 1], img.data[i + 2], 255]);
        }
    }
    Some(ColorImage::from_rgba_unmultiplied([pw, ph], &out))
}

/// Depth preview: grey by distance inside the working range, amber when too close, blue when too
/// far, dark where there is no measurement. Returns the image and the mean in-range distance.
pub fn depth_preview(depth: &DepthMap, min_mm: f32, max_mm: f32, max_w: usize) -> (ColorImage, Option<f32>) {
    let (w, h) = (depth.width as usize, depth.height as usize);
    let step = (w / max_w.max(1)).max(1);
    let (pw, ph) = ((w / step).max(1), (h / step).max(1));
    let mut out = Vec::with_capacity(pw * ph * 4);
    let (mut sum, mut count) = (0.0f64, 0usize);
    for py in 0..ph {
        for px in 0..pw {
            let mut d = None;
            'cell: for y in py * step..((py + 1) * step).min(h) {
                for x in px * step..((px + 1) * step).min(w) {
                    if let Some(v) = depth.get_depth_mm(x as u32, y as u32) {
                        d = Some(v);
                        break 'cell;
                    }
                }
            }
            let rgba = match d {
                None => [24, 27, 33, 255],
                Some(d) if d < min_mm => [236, 170, 70, 255],
                Some(d) if d > max_mm => [70, 110, 170, 255],
                Some(d) => {
                    sum += d as f64;
                    count += 1;
                    let t = ((d - min_mm) / (max_mm - min_mm).max(1.0)).clamp(0.0, 1.0);
                    let g = (235.0 - t * 150.0) as u8;
                    [g, g, g.saturating_add(8), 255]
                }
            };
            out.extend_from_slice(&rgba);
        }
    }
    let mean = (count > 0).then(|| (sum / count as f64) as f32);
    (ColorImage::from_rgba_unmultiplied([pw, ph], &out), mean)
}

/// A small, independent stereo image for the range display. Its wider search can see beyond
/// the capture limits without changing the full-resolution stereo or its fusion window.
pub(crate) fn range_stereo_depth(frame: &SensorFrame, stereo: &mut scancraft_stereo::StereoDepth) -> Option<DepthMap> {
    let ir = frame.ir.as_ref().filter(|ir| ir.rectified)?;
    let source = ir.rig.as_ref()?;
    let step = source.width.div_ceil(128).max(1);
    let width = source.width / step;
    let height = source.height / step;
    if width < 16 || height < 16 {
        return None;
    }
    let shrink = |image: &RgbImage| {
        if image.channels != 1 || (image.width, image.height) != (source.width, source.height)
            || image.data.len() != source.width as usize * source.height as usize
        {
            return None;
        }
        let mut data = Vec::with_capacity((width * height) as usize);
        for y in 0..height {
            for x in 0..width {
                let mut sum = 0;
                for row in y * step..(y + 1) * step {
                    let start = (row * image.width + x * step) as usize;
                    sum += image.data[start..start + step as usize].iter().map(|&v| u32::from(v)).sum::<u32>();
                }
                data.push((sum / (step * step)) as u8);
            }
        }
        Some(RgbImage { width, height, channels: 1, data })
    };
    let mut rig = (**source).clone();
    rig.width = width;
    rig.height = height;
    let scale = step as f32;
    rig.intrinsics.fx /= scale;
    rig.intrinsics.fy /= scale;
    rig.intrinsics.cx = (rig.intrinsics.cx + 0.5) / scale - 0.5;
    rig.intrinsics.cy = (rig.intrinsics.cy + 0.5) / scale - 0.5;
    rig.disparity_offset_px /= scale;
    rig.rectification = None;
    stereo.compute(&scancraft_core::IrImages {
        left: shrink(&ir.left)?,
        right: Some(shrink(ir.right.as_ref()?)?),
        rectified: true,
        rig: Some(Arc::new(rig)),
    })
}

/// A tracker for a new pass.
pub fn new_tracker(config: &WorkerConfig) -> SharedTracker {
    let mut tracker = TrackerConfig {
        fusion_voxel_mm: config.point_pitch_mm,
        imu_to_sensor: config.imu_to_sensor.map(glam::Quat::from_array),
        ..TrackerConfig::default()
    };
    if config.one_layer {
        tracker.noise.surface = tracker.noise.surface.one_layer();
    }
    Arc::new(std::sync::Mutex::new(Tracker::with_config(tracker)))
}

/// Where a scan worker leaves its marker tracker's map and observations (Marker / Global Marker
/// tracking), for the app to refine and store when a marker map capture ends.
pub type MarkerSlot = Arc<Mutex<Option<(scancraft_markers::SharedMarkerMap, scancraft_markers::SharedObservations)>>>;

/// The marker side of a scan worker: which step of the Global Marker workflow it runs, where it
/// leaves its marker tracker's handles, the markers it locates against, and whether the pass's
/// tracker must first find its place in the model it holds.
#[derive(Default)]
pub struct MarkerPlan {
    pub step: scancraft_pipeline::GlobalMarkerStep,
    pub slot: Option<MarkerSlot>,
    /// Marker tracking / Global Marker without a stored map: the set-up's markers so far, in the
    /// tracker's frame (`scancraft_pipeline::PipelineOptions::marker_seed`).
    pub seed: Option<scancraft_markers::MarkerMap>,
    /// Continue Pass: the tracker locates the scanner in its model before it fuses anything
    /// (`scancraft_slam::Tracker::begin_locating`). (Old Same Position sessions, replayed, arrive
    /// seeded and locate anyway.)
    pub locate: bool,
    /// Retained calibrated pictures for locating a continued Color session.
    pub pictures: Vec<scancraft_color::RgbKeyframe>,
    /// Continue Pass on a turntable: the pass's own platter region in the pass's frame
    /// (`PassMeta::turntable_region`).
    pub turntable_region: Option<scancraft_pipeline::TurntableRegion>,
}

/// Process scan frames until the channel closes or the UI drops its receiver, and say why it
/// ended. The tracker belongs to the pass and outlives this worker; while `paused` is set frames
/// are previewed but not registered, so the model only changes while the user is capturing.
/// One frame handed to the scan worker, in arrival order.
struct FeedFrame {
    frame: SensorFrame,
    /// Stateless work done ahead on the frame pool, if any ([`scancraft_pipeline::PreparedFrame`]).
    prepared: Option<scancraft_pipeline::PreparedFrame>,
    /// Capture-log time when the frame arrived (`tracking.csv`'s `host_ms`).
    host_ms: Option<u64>,
    /// Device frames received for this one (1 + those dropped for the newest-frame policy).
    received: u64,
}

/// The worker's frame source: the device channel directly, or through a frame pool that prepares
/// frames on worker threads while the sequential stage works on earlier ones.
struct FrameFeed {
    pool: Option<scancraft_pipeline::ParallelFrames>,
    /// Woken by the pool's workers when a frame is ready (the pool was made with a wake-up
    /// calling it). Without one, `next` blocks in the pool while frames are in flight.
    ready: Option<Arc<tokio::sync::Notify>>,
    /// `host_ms` of submitted frames, in submission order (results come back in that order).
    hosts: VecDeque<Option<u64>>,
    /// Frames dropped for the newest-frame policy since the last returned frame.
    pending_skipped: u64,
    /// A device frame that arrived while `next` waited, not yet submitted (not yet counted).
    stash: Option<SensorFrame>,
    /// The newest frame that found the window full: kept (already counted as received) for the
    /// first free worker, and replaced by a newer one that finds the window still full.
    held: Option<SensorFrame>,
    /// The device channel has ended.
    device_closed: bool,
    /// Most frames in work, when that is less than the pool allows.
    limit: Option<usize>,
    /// While set, nobody processes the frames: the pool passes them on unprepared.
    paused: Arc<AtomicBool>,
}

/// Whether `v` belongs into the capture's record after `said`: the first thing to say, another
/// thing to do, or a move that grew (more of the part came into view).
fn newer_window_hint(v: scancraft_slam::WindowVerdict, said: Option<scancraft_slam::WindowVerdict>) -> bool {
    use scancraft_slam::WindowVerdict;
    match (v, said) {
        (v, None) => v != WindowVerdict::Fits,
        (WindowVerdict::MoveBack { cm }, Some(WindowVerdict::MoveBack { cm: was })) => cm > was,
        (WindowVerdict::MoveNearer { cm }, Some(WindowVerdict::MoveNearer { cm: was })) => cm > was,
        (v, said) => v != WindowVerdict::Fits && Some(v) != said,
    }
}

/// Adds `received` frames to the capture record, `skipped` of them dropped for a newer one, and
/// returns the log time.
fn record_arrival(capture: Option<&(crate::capture::SharedCapture, usize)>, received: u64, skipped: u64) -> Option<u64> {
    let (c, seg) = capture?;
    let mut log = c.lock().ok()?;
    let ms = log.now_ms();
    let f = &mut log.record.captures.get_mut(*seg)?.frames;
    f.received += received;
    f.skipped_for_newer += skipped;
    Some(ms)
}

impl FrameFeed {
    fn new(pool: Option<scancraft_pipeline::ParallelFrames>, ready: Option<Arc<tokio::sync::Notify>>) -> Self {
        Self { pool, ready, hosts: VecDeque::new(), pending_skipped: 0, stash: None, held: None, device_closed: false, limit: None, paused: Arc::default() }
    }

    fn paused_by(mut self, paused: Arc<AtomicBool>) -> Self {
        self.paused = paused;
        self
    }

    /// Hands the device's waiting frames to the pool, without blocking. Also called between the steps
    /// of a long round: the device keeps only its newest frame, so one that is not fetched is lost.
    fn take_in(&mut self, frames: &mut scancraft_driver::ScanFrames, capture: Option<&(crate::capture::SharedCapture, usize)>) {
        let Some(pool) = self.pool.as_mut() else { return };
        // Take what the device has waiting without blocking. When more arrived than the
        // window has room for, keep the newest (the live worker has always worked on the
        // newest frame; the older ones are dropped and counted).
        let mut waiting: Vec<SensorFrame> = self.stash.take().into_iter().collect();
        if !self.device_closed {
            loop {
                match frames.try_recv() {
                    Ok(frame) => waiting.push(frame),
                    Err(mpsc::error::TryRecvError::Empty) => break,
                    Err(mpsc::error::TryRecvError::Disconnected) => {
                        self.device_closed = true;
                        break;
                    }
                }
            }
        }
        let arrived = waiting.len() as u64;
        // A frame held back from an earlier round is the oldest one waiting.
        if let Some(held) = self.held.take() {
            waiting.insert(0, held);
        }
        if !waiting.is_empty() {
            let total = waiting.len();
            let room = self.limit.unwrap_or(usize::MAX).min(pool.window()).saturating_sub(pool.inflight());
            // Window full: the newest frame waits for the first free worker (older ones are
            // dropped for it), so the stream processed never falls behind the device by more
            // than the window. Otherwise the newest `room` frames go to the workers.
            let kept = if room == 0 {
                self.held = waiting.pop();
                Vec::new()
            } else if total > room {
                waiting.split_off(total - room)
            } else {
                waiting
            };
            let dropped = (total - kept.len() - self.held.iter().len()) as u64;
            self.pending_skipped += dropped;
            let now = record_arrival(capture, arrived, dropped);
            // A frame already in the pool when the pause ends is prepared by the sequential
            // stage itself.
            let paused = self.paused.load(Ordering::Relaxed);
            for frame in kept {
                self.hosts.push_back(now);
                if (if paused { pool.try_submit_unprepared(frame) } else { pool.try_submit(frame) }).is_none() {
                    self.hosts.pop_back();
                }
            }
        }
    }

    /// The next frame to process, in arrival order. `None` when the device channel has ended and
    /// every frame in flight was returned.
    ///
    /// With a pool, device frames are handed to its workers *as they arrive*, also while the
    /// frame the sequential stage will take next is still being prepared (a loop that waited in
    /// the pool for that frame left the other workers idle until it was back, and the frames that
    /// arrived meanwhile were submitted late, in a batch, or dropped). A frame is dropped for a
    /// newer one only when the pool's window is full, i.e. the workers cannot keep up.
    async fn next(&mut self, frames: &mut scancraft_driver::ScanFrames, capture: Option<&(crate::capture::SharedCapture, usize)>) -> Option<FeedFrame> {
        if self.pool.is_none() {
            // Sequential: always work on the newest frame.
            let mut frame = match self.stash.take() {
                Some(f) => f,
                None => frames.recv().await?,
            };
            let mut skipped = 0u64;
            while let Ok(newer) = frames.try_recv() {
                frame = newer;
                skipped += 1;
            }
            let host_ms = record_arrival(capture, skipped + 1, skipped);
            return Some(FeedFrame { frame, prepared: None, host_ms, received: skipped + 1 });
        }
        loop {
            self.take_in(frames, capture);
            let pool = self.pool.as_mut()?;
            if let Some(input) = pool.try_next() {
                return Some(self.returned(input));
            }
            if pool.inflight() == 0 {
                if self.device_closed {
                    return None;
                }
                // Nothing in flight: wait for the next device frame.
                match frames.recv().await {
                    Some(frame) => self.stash = Some(frame),
                    None => self.device_closed = true,
                }
                continue;
            }
            match (&self.ready, self.device_closed) {
                // Frames in flight, none ready: wait for the next one to finish or for a device
                // frame to arrive, whichever is first.
                (Some(ready), false) => {
                    let ready = Arc::clone(ready);
                    tokio::select! {
                        frame = frames.recv() => match frame {
                            Some(frame) => self.stash = Some(frame),
                            None => self.device_closed = true,
                        },
                        _ = ready.notified() => {}
                    }
                }
                (Some(ready), true) => ready.notified().await,
                // No wake-up from the pool: wait in it for the next frame in order.
                (None, _) => {
                    let input = pool.next()?;
                    return Some(self.returned(input));
                }
            }
        }
    }

    fn returned(&mut self, input: scancraft_pipeline::PreparedInput) -> FeedFrame {
        let host_ms = self.hosts.pop_front().flatten();
        let skipped = std::mem::take(&mut self.pending_skipped);
        FeedFrame { frame: input.frame, prepared: input.prepared, host_ms, received: 1 + skipped }
    }
}

/// Threads and window (frames in flight) of the frame pool, `workers` given or chosen from the
/// number of `cores`. `heavy`: the laser modes.
fn pool_size(cores: usize, stereo: bool, heavy: bool, workers: Option<usize>) -> (usize, usize) {
    // Stereo already uses Rayon within each frame. Keep at most two
    // such frames outstanding to limit memory, latency and core contention.
    let cap = if stereo { 2 } else if heavy { 12 } else { 4 };
    let workers = workers.unwrap_or_else(|| cores.saturating_sub(2).clamp(1, cap));
    // Frames are only handed over while the sequential stage asks for its next one, so a window
    // of one would leave the pool idle while that stage works.
    (workers, if stereo { workers.max(2) } else { workers + 2 })
}

/// The frame pool for a pipeline, sized from this machine's cores (test switches
/// `SCANCRAFT_FRAME_WORKERS`, `SCANCRAFT_FRAME_WINDOW`). `None` for a pipeline with nothing to
/// prepare (marker-led turntable, dots).
fn frame_pool(pipeline: &scancraft_pipeline::PassPipeline, ready: &Arc<tokio::sync::Notify>, stereo: bool, at_least: usize) -> Option<scancraft_pipeline::ParallelFrames> {
    let cores = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4);
    // The laser modes spend most of a frame in line extraction and marker detection and get the
    // whole machine; dense depth only has the back-projection, which a few threads already hide.
    let heavy = pipeline.depth.name() == "laser lines";
    let env = |name| std::env::var(name).ok().and_then(|v| v.parse::<usize>().ok());
    let (workers, window) = pool_size(cores, stereo, heavy, env("SCANCRAFT_FRAME_WORKERS"));
    let window = env("SCANCRAFT_FRAME_WINDOW").unwrap_or(window).max(at_least).max(1);
    // A second thread per frame only while it does not oversubscribe the machine (the sequential
    // stage keeps a core of its own).
    let split_sides = workers * 2 <= cores.saturating_sub(1);
    let preparer = pipeline.preparer(split_sides)?;
    log::info!("scan worker: frame pool: {workers} threads, window {window}, split images {split_sides}");
    let wake = Arc::clone(ready);
    Some(scancraft_pipeline::ParallelFrames::with_wakeup(preparer, workers, window, "scancraft-frame", Some(Arc::new(move || wake.notify_one()))))
}

#[cfg_attr(not(test), allow(dead_code))] // the app starts passes with scan_worker_in; tests and benches use this
pub async fn scan_worker(
    frames: impl Into<scancraft_driver::ScanFrames>,
    ui: mpsc::Sender<ScanUpdate>,
    config: WorkerConfig,
    scan_config: scancraft_driver::ScanConfig,
    tracker: SharedTracker,
    paused: Arc<AtomicBool>,
    live_ai: Arc<LiveAiState>,
    capture: Option<(crate::capture::SharedCapture, usize)>,
    markers: MarkerPlan,
) -> WorkerEndReason {
    scan_worker_in(frames, ui, config, scan_config, tracker, paused, live_ai, capture, None, markers).await
}

/// [`scan_worker`] for a pass whose model was begun earlier (Continue Pass, a reopened project):
/// `model_basis` is what the tracker's model was made on (`PassMeta::track_basis`). A worker
/// reports the basis it settled on in [`ScanUpdate::track_basis`], to be kept with the pass.
#[allow(clippy::too_many_arguments)]
pub async fn scan_worker_in(
    frames: impl Into<scancraft_driver::ScanFrames>,
    ui: mpsc::Sender<ScanUpdate>,
    config: WorkerConfig,
    scan_config: scancraft_driver::ScanConfig,
    tracker: SharedTracker,
    paused: Arc<AtomicBool>,
    live_ai: Arc<LiveAiState>,
    capture: Option<(crate::capture::SharedCapture, usize)>,
    model_basis: Option<TrackBasis>,
    markers: MarkerPlan,
) -> WorkerEndReason {
    let mut frames = frames.into();
    // The scan mode decides how frames become geometry and poses (docs/architecture/scan-sessions.md).
    // A marker map capture (Global Marker step 1) only follows the markers: no surface.
    let map_capture = markers.step == scancraft_pipeline::GlobalMarkerStep::CaptureMap && scan_config.tracking == scancraft_driver::TrackingMode::GlobalMarker;
    // A marker map capture fuses no surface: the live AI mask has nothing to cut and must not hold
    // frames or send them to surface tracking.
    // Nor can the mask work in every scan: without colour frames there is nothing to segment, and
    // without the scanner's own depth image nothing to cut (laser lines, host stereo). Such a pass
    // is captured unmasked instead of holding every frame; the setting stays on, and the lock
    // (kept in `LiveAiState`) waits for the next pass that can use it.
    let cuts_depth = scancraft_pipeline::live_mask_can_cut(&scan_config);
    let mut mask_off: Option<String> = config.live_mask_off.clone().or_else(|| crate::live_ai::no_cut_reason(&scan_config));
    // Hybrid HD: each frame waits for the AI and only the object is tracked (`mask_wait.rs`), from the
    // first frame of the capture to the last. Whole frames do not fit a model of the object alone.
    let can_wait = !map_capture && live_ai.frames_wait(&scan_config);
    let mask_waits = can_wait && live_ai.is_enabled();
    if can_wait && !mask_waits {
        mask_off.get_or_insert_with(|| "it began without AI Object".into());
    }
    // Whether the HUD says so (again after the mask was turned off and on), and whether the record does.
    let (mut mask_off_said, mut mask_off_recorded) = (false, false);
    // The run of frames from the start that could not be masked: since when (host clock, device
    // time stamp), how many, and why; and whether any frame of this pass could be masked.
    let mut starved: Option<(std::time::Instant, u64, u32, &'static str)> = None;
    let mut maskable_seen = false;
    // The live-mask state of the previous frame: a change is recorded in the capture record
    // (`live_mask_switches`), so a replay knows which frames were masked and which were not.
    let mut prev_ai_on: Option<bool> = None;
    let seed_markers: Vec<[f32; 4]> =
        markers.seed.as_ref().map(|m| m.markers.iter().map(|mm| [mm.position[0], mm.position[1], mm.position[2], mm.diameter_mm]).collect()).unwrap_or_default();
    // The colour-geometry rules this pass runs with: the version it records (the per-pass override
    // or the constant new passes use), mapped back to options (0 = off, so today's behaviour is
    // unchanged). Inert for every pass that `is_colour_geometry_pass` does not name
    // (`colour_geometry_for` gates it).
    let colour_geometry_version = config.colour_geometry_version.unwrap_or(COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES);
    let colour_geometry = match scancraft_pipeline::ColourGeometryOptions::for_capture_version(colour_geometry_version) {
        Ok(cg) => cg,
        Err(e) => {
            log::error!("scan worker: {e}");
            return WorkerEndReason::Failed;
        }
    };
    let options = scancraft_pipeline::PipelineOptions {
        global_markers: markers.step,
        laser_metro: config.laser_metro.clone(),
        marker_seed: markers.seed,
        transport: config.transport.clone(),
        marker_line_pieces: config.marker_line_pieces,
        colour_geometry,
        hybrid_dots: config.hybrid_dots,
        hybrid_movement: config.hybrid_movement,
        wide_dots: config.wide_dots,
        dot_place: config.dot_place,
        leave_out_still: config.leave_out_still,
        still_background: config.still_background,
        turntable_pass_region: markers.turntable_region,
        // The colour feature search runs ahead on the frame pool while the frames wait for the
        // live AI mask (`mask_wait.rs`); a test can turn it off to compare both ways.
        colour_ahead: mask_waits && config.colour_ahead != Some(false),
        ..Default::default()
    };
    let mut pipeline = match scancraft_pipeline::pipeline_with(&scan_config, config.min_mm, config.max_mm, &options) {
        Ok(p) => p,
        Err(e) => {
            log::error!("scan worker: {e}");
            return WorkerEndReason::Failed;
        }
    };
    // Exercise the uncropped joint solver in the simulator capture-version test.
    #[cfg(test)]
    if matches!(config.colour_geometry_version, Some(2..)) && colour_geometry.joint {
        pipeline.force_turntable_no_support(None);
    }
    let updates = ui.clone();
    pipeline.cancel_auto_when(move || updates.is_closed());
    if let Some(slot) = &markers.slot {
        *slot.lock().unwrap_or_else(|e| e.into_inner()) = pipeline.marker_handles();
    }
    // Continue Pass (and a replayed Same Position session): the object has not moved, the scanner has. The tracker finds
    // its place in the model before anything is fused (`TrackingStatus::locating`).
    {
        let Ok(mut t) = tracker.lock() else { return WorkerEndReason::Failed };
        t.report_fusion_frames(capture.is_some());
        if markers.locate && !map_capture {
            t.begin_locating();
        }
        pipeline.start_locating(&t);
        pipeline.restore_colour_views(&t, &markers.pictures);
        if let Some((c, seg)) = capture.as_ref() {
            if let Some(s) = c.lock().ok().as_mut().and_then(|l| l.record.captures.get_mut(*seg)) {
                s.locating = t.is_locating();
                s.seed_markers = seed_markers;
                // How the replay uses the recorded masks.
                if mask_waits && !s.settings.is_null() {
                    s.settings[MASK_WAITS] = true.into();
                }
            }
        }
    }
    let mut ai = LiveAiRunner::new(Arc::clone(&live_ai));
    let mut history = PoseHistory::new();
    let mut depth_history: VecDeque<(u64, DepthMap)> = VecDeque::with_capacity(24);
    let mut last_overlay_key: Option<(u64, u64)> = None;
    // What the tracker registers while the mask is on (`scene_basis.rs`). A source that cannot make
    // points from a cut of the depth image (the turntable filter, host stereo) always registers
    // the cut.
    let can_split = pipeline.can_split();
    // A full UI queue must never lose a restart while keeping later deltas.
    let mut carried_switch = false;
    // What the tracker's model was made on: the basis of the first frame fused, or of the pass's
    // earlier captures. A model made from the cut alone holds no background, so a whole-frame
    // registration (an inlier ratio of about the object's share of the frame) would fail against
    // it and the pass would be lost for good: such a pass stays on the object. The other way round
    // works (the cut is part of a model made from whole frames).
    // A pass that began on the scene and then fused a frame on the object is on the object from
    // there: its pose was moved onto the object (an object turned by hand), so the background of
    // the early frames is off by the turn and a whole-frame registration would fail or lock onto
    // it (`track_basis_after`).
    let mut model_basis: Option<TrackBasis> = model_basis;
    // The basis to report to the app (once, and again when it changes).
    let mut reported_basis: Option<TrackBasis> = model_basis;
    let mut carried_basis: Option<TrackBasis> = None;
    let mut reported_turntable_region: Option<scancraft_pipeline::TurntableRegion> = markers.turntable_region;
    let mut carried_turntable_region: Option<scancraft_pipeline::TurntableRegion> = None;
    // Set when the capture record gained its laser planes: the app writes the capture files at
    // once (carried over an update the interface could not take yet, like the fields above).
    let mut carried_capture_dirty = false;
    // Still-background notices and the colour state they invalidate, carried like the fields above.
    let mut carried_still_background = CarriedStillBackground::default();
    let mut last_cut_replaces: Option<bool> = None;
    let mut detector = SceneDetector::new(
        if !scan_config.turntable_mode.is_turntable() { TrackBasis::Scene } else { TrackBasis::Object },
        config.min_mm,
        config.max_mm,
    );

    // Points and keyframes are handed over once; an update the interface could not take yet
    // carries them into the next one.
    let mut carried_points: Vec<scancraft_core::Point3D> = Vec::new();
    let mut carried_limit: Option<scancraft_slam::StillLimit> = None;
    let mut still_said = false;
    let mut window_said: Option<scancraft_slam::WindowVerdict> = None;
    let mut carried_keyframes: Vec<KeyframeInfo> = Vec::new();
    let mut carried_rgb_keyframes: Vec<scancraft_color::RgbKeyframe> = Vec::new();
    let (mut incoming, mut processed, mut marker) = (RateWindow::default(), RateWindow::default(), RateWindow::default());
    let mut logged_region = None;
    let mut previous_turntable_state = None;
    let mut planes_logged = false;
    // Stateless per-frame work (line extraction, marker detection, depth back-projection) runs
    // on a thread pool ahead of this sequential stage. Not with the live AI mask on at the start:
    // the mask rewrites a frame's depth before this stage sees it (the loop below ignores prepared
    // work while the mask is on).
    let ready = Arc::new(tokio::sync::Notify::new());
    // (Nor does it with Hybrid HD, whose object is cut out after its depth was prepared.)
    let mut waiting = MaskWait::default();
    let mut feed = FrameFeed::new((!map_capture && (!live_ai.is_enabled() || mask_off.is_some() || mask_waits)).then(|| frame_pool(&pipeline, &ready,
        matches!(scan_config.light, scancraft_driver::LightSource::HybridHd | scancraft_driver::LightSource::VcselRapid), if mask_waits { WINDOW } else { 1 })).flatten(), Some(ready)).paused_by(Arc::clone(&paused));
    let guard = crate::distance_histogram::NearHold::eligible(&scan_config);
    let mut near_hold = crate::distance_histogram::NearHold::default();
    let mut range_stereo = matches!(scan_config.light, scancraft_driver::LightSource::HybridHd | scancraft_driver::LightSource::VcselRapid)
        .then(|| scancraft_stereo::StereoDepth::new(scancraft_stereo::StereoDepthConfig::new(130.0, 1000.0)));
    if matches!(scan_config.light, scancraft_driver::LightSource::CrossLines | scancraft_driver::LightSource::SingleLine) {
        pipeline.enable_distance_samples();
    }
    let reason = loop {
        // Let the other tasks of this runtime thread run once per frame. When processing is
        // slower than the scanner, a frame is always waiting (the latest-frame slot, a prepared
        // frame from the pool), so `feed.next` never has to wait, and the window's forwarder,
        // woken by the last update into this thread's LIFO slot that no other thread takes,
        // never ran until the capture ended (dev build 2026-12-20a: nothing shown in a 38 s pass).
        tokio::task::yield_now().await;
        let waited = scancraft_core::prof::span("worker.wait_for_frame");
        let next = loop {
            tokio::select! {
                biased;
                next = feed.next(&mut frames, capture.as_ref()) => break next,
                _ = tokio::time::sleep(PAUSE_LOOK) => {}
            }
            // A paused scanner sends no frames: what is still being merged is shown from here.
            if !paused.load(Ordering::Relaxed) || ui.capacity() == 0 {
                continue;
            }
            let Ok(mut tracker) = tracker.lock() else { continue };
            let (new_points, keyframes) = flush_late_fusion(&mut pipeline, &mut tracker, capture.as_ref());
            carried_points.extend(new_points);
            carried_keyframes.extend(keyframes);
            carried_still_background.drain(&mut pipeline, &mut carried_points, &mut carried_rgb_keyframes);
            // Dropping an unproven trial can void the colour keyframes without producing points.
            if !carried_points.is_empty() || !carried_keyframes.is_empty() || carried_still_background.needs_update(&carried_rgb_keyframes) {
                let update = ScanUpdate {
                    turntable_state: pipeline.turntable_state(),
                    new_points: std::mem::take(&mut carried_points),
                    keyframes: std::mem::take(&mut carried_keyframes),
                    rgb_keyframes: std::mem::take(&mut carried_rgb_keyframes),
                    still_background_discarded: std::mem::take(&mut carried_still_background.discarded),
                    rgb_keyframes_voided: std::mem::take(&mut carried_still_background.rgb_voided),
                    rgb_keyframes_dropped: std::mem::take(&mut carried_still_background.rgb_dropped),
                    ..Default::default()
                };
                if let Err(mpsc::error::TrySendError::Full(update)) = ui.try_send(update) {
                    carried_points = update.new_points;
                    carried_keyframes = update.keyframes;
                    carried_rgb_keyframes = update.rgb_keyframes;
                    carried_still_background.discarded = update.still_background_discarded;
                    carried_still_background.rgb_voided |= update.rgb_keyframes_voided;
                    carried_still_background.rgb_dropped = update.rgb_keyframes_dropped;
                }
            }
        };
        let Some(FeedFrame { mut frame, prepared, host_ms, received }) = next else {
            break WorkerEndReason::StreamEnded;
        };
        drop(waited);
        let _iteration = scancraft_core::prof::span("worker.iteration");
        for _ in 0..received {
            incoming.tick(std::time::Instant::now());
        }
        processed.tick(std::time::Instant::now());
        let ui_has_room = ui.capacity() > 0;
        // Sample before a live mask can replace the device's depth image.
        let mut range_stereo_ms = None;
        let mut range_image = None;
        // Hybrid can return a perfectly stable background when the foreground
        // is entirely inside the near limit. This decision cannot depend on UI load.
        let check_near = guard && pipeline.turntable_state() != Some(scancraft_pipeline::TurntableState::Cropped);
        let mut distance_samples_mm = if ui_has_room || check_near {
            match &frame.depth {
                Some(depth) => depth.distance_samples_mm(),
                None => {
                    range_image = range_stereo.as_mut().and_then(|stereo| {
                        let start = std::time::Instant::now();
                        let depth = range_stereo_depth(&frame, stereo);
                        range_stereo_ms = Some(start.elapsed().as_secs_f32() * 1000.0);
                        depth
                    });
                    range_image.as_ref().map_or_else(Vec::new, |depth| depth.distance_samples_mm())
                }
            }
        } else {
            Vec::new()
        };

        // Safety net: a scan whose frames cannot be masked (no colour image or calibration, no
        // depth image) would hold every frame for ever. When that lasts from the start of the pass,
        // the pass goes on unmasked and says why (`MASK_STARVED_TIME`).
        if live_ai.is_enabled() && !map_capture && mask_off.is_none() && !maskable_seen {
            let missing = match (frame.color.as_ref(), frame.depth.as_ref()) {
                (None, _) => Some("no colour images arrive"),
                (Some(c), _) if c.camera.is_none() => Some("the colour images have no calibration"),
                (_, None) if !mask_waits => Some("no depth images arrive"),
                _ => None,
            };
            match missing {
                None => {
                    maskable_seen = true;
                    starved = None;
                }
                Some(why) => {
                    let (since, since_ms, n, _) = starved.unwrap_or((std::time::Instant::now(), frame.timestamp_ms, 0, why));
                    let n = n + 1;
                    starved = Some((since, since_ms, n, why));
                    let device = std::time::Duration::from_millis(frame.timestamp_ms.saturating_sub(since_ms));
                    if n >= MASK_STARVED_MIN_FRAMES && (device >= MASK_STARVED_TIME || since.elapsed() >= MASK_STARVED_HOST_TIME) {
                        log::warn!("scan worker: live AI mask off for this pass after {n} frames: {why}");
                        mask_off = Some(why.to_string());
                        starved = None;
                        // The replay processes this frame and every later one of the session unmasked.
                        if let Some((c, seg)) = capture.as_ref() {
                            if let Ok(mut log) = c.lock() {
                                if let Some(s) = log.record.captures.get_mut(*seg) {
                                    s.live_mask_off_from = Some(frame.frame_index);
                                }
                            }
                        }
                    }
                }
            }
        }
        let ai_on = (live_ai.is_enabled() || mask_waits) && !map_capture && mask_off.is_none();
        // AI Object switched during the pass: record the device time of the first frame processed
        // in the new state and the new state, so a replay knows which frames were masked. Nothing
        // for the first frame, so a pass without a switch keeps its record as it is; a marker map
        // capture is never masked and records nothing either. The safety net above fires before
        // this, so its frame gets the "off" entry as well — both say the same.
        if prev_ai_on.is_some_and(|was| was != ai_on) {
            if let Some((c, seg)) = capture.as_ref() {
                if let Ok(mut log) = c.lock() {
                    if let Some(s) = log.record.captures.get_mut(*seg) {
                        s.live_mask_switches.push((frame.timestamp_ms, ai_on));
                    }
                }
            }
        }
        prev_ai_on = Some(ai_on);
        match mask_off.as_deref() {
            Some(why) if live_ai.is_enabled() && !map_capture => {
                if !mask_off_said {
                    mask_off_said = true;
                    live_ai.publish_pass_off(why);
                }
                if !mask_off_recorded {
                    mask_off_recorded = true;
                    if let Some((c, _)) = capture.as_ref() {
                        if let Ok(mut log) = c.lock() {
                            log.event(format!("live AI mask off for this pass: {why}"));
                        }
                    }
                }
            }
            // Turned off: the HUD says "off" now; turned on again it says why the pass is unmasked.
            _ => mask_off_said = false,
        }

        // Live AI mask: while it is on, a frame is fused only when its depth could be cut to the
        // locked object. Before the first click, while the object is lost, or when the AI cannot
        // run, the frame is held: previewed, not processed, nothing fused (`live_ai.rs`).
        let mut hold_for_ai = false;
        let mut track_only = false;
        let mut rel_pose: Option<glam::Mat4> = None;
        // Auto can change the volume during capture. Re-evaluate the mask basis on each frame.
        let volume = pipeline.selects_volume();
        let can_scene = can_split && !volume;
        // Scene basis: the depth cut to the object, fused while the tracker registers the whole frame.
        let mut fuse_depth: Option<DepthMap> = None;
        // What this frame is registered on: `Some(true)` the cut depth (the object only),
        // `Some(false)` the whole depth, `None` nothing (held for the AI).
        let mut registers_cut: Option<bool> = Some(false);
        // Hybrid HD: the frame waits for the AI (`mask_wait.rs`), and one that waited is processed.
        let waits = ai_on && mask_waits;
        feed.limit = feed.pool.as_ref().filter(|_| mask_waits && !waits).map(|p| p.workers().max(2));
        let raw_depth = if ai_on && !waits { frame.depth.clone() } else { None };
        if let Some(d) = raw_depth.as_ref() {
            if depth_history.len() == 24 {
                depth_history.pop_front();
            }
            depth_history.push_back((frame.frame_index, d.clone()));
        }
        if waits {
            ai.step(frame.frame_index, frame.timestamp_ms, frame.color.as_ref().map(|c| &c.image));
            ai.publish_preview(frame.frame_index, frame.timestamp_ms);
            registers_cut = Some(true);
        } else if ai_on {
            ai.step(frame.frame_index, frame.timestamp_ms, frame.color.as_ref().map(|c| &c.image));
            let automatic = live_ai.scene_choice() == SceneChoice::Automatic;
            let wanted = match live_ai.scene_choice() {
                SceneChoice::ScannerMoves if can_scene => TrackBasis::Scene,
                SceneChoice::Automatic if can_scene => detector.basis(),
                _ => TrackBasis::Object,
            };
            let pinned = model_basis == Some(TrackBasis::Object);
            let basis = if pinned { TrackBasis::Object } else { wanted };
            // Only Automatic with a basis still open needs the detector's answer.
            let detector_matters = automatic && can_scene && !pinned;
            ai.set_basis(basis);
            ai.set_basis_auto(detector_matters);
            ai.set_tracking_started(history.started());
            let mask_dev_needed = ai.needs_warp_pose(frame.frame_index, frame.timestamp_ms);
            rel_pose = mask_dev_needed.and_then(|mask_dev| history.predict_rel(mask_dev, frame.frame_index));
            let mask_depth = mask_dev_needed.and_then(|mask_dev| depth_history.iter().rfind(|&&(idx, _)| idx == mask_dev).map(|(_, d)| d));
            match ai.gate(frame.depth.as_ref(), frame.color.as_ref(), frame.frame_index, frame.timestamp_ms, cuts_depth, rel_pose, mask_depth) {
                Gate::Masked(cut) => {
                    // The detector only works while its answer can matter: Automatic, with the
                    // pass not yet on the object. Otherwise it keeps no reference (that costs two
                    // whole point clouds per comparison) and starts from the basis in force when
                    // Automatic comes back.
                    if can_scene {
                        match frame.depth.as_ref() {
                            Some(whole) if detector_matters => {
                                detector.observe(frame.frame_index, whole, Some(&cut));
                            }
                            _ => {
                                detector.forget();
                                detector.adopt(basis);
                            }
                        }
                    }
                    model_basis = track_basis_after(model_basis, basis);
                    let replaces = crate::worker::cut_replaces_depth(basis, volume);
                    registers_cut = Some(replaces);
                    if replaces {
                        frame.depth = Some(cut);
                    } else {
                        fuse_depth = Some(cut);
                    }
                }
                Gate::TrackOnly(cut) => {
                    hold_for_ai = true;
                    track_only = true;
                    // The mask of a track-only frame is old or doubtful: it steers an object-only
                    // track, and says nothing about who moves.
                    let replaces = crate::worker::cut_replaces_depth(basis, volume);
                    registers_cut = Some(replaces);
                    if replaces {
                        frame.depth = Some(cut);
                    }
                }
                Gate::Hold => {
                    hold_for_ai = true;
                    // Registers nothing: the basis in force is unchanged.
                    registers_cut = None;
                    if can_scene {
                        detector.forget();
                        if !detector_matters {
                            detector.adopt(basis);
                        }
                    }
                }
            }
            if model_basis != reported_basis {
                reported_basis = model_basis;
                carried_basis = model_basis;
            }
            if let Some((c, seg)) = capture.as_ref() {
                let evs = ai.take_recorded_events(*seg as u32);
                if !evs.is_empty() {
                    if let Ok(mut log) = c.lock() {
                        log.live_masks.extend(evs);
                    }
                }
            }
        } else {
            ai.step(frame.frame_index, frame.timestamp_ms, None);
        }
        // The registration support of an earlier basis says nothing about this one (the object
        // only against the whole scene): the tracker starts its rolling limit afresh on a change,
        // also when the mask comes on mid-pass or goes off again.
        if basis_changed(&mut last_cut_replaces, registers_cut) {
            if let Ok(mut t) = tracker.lock() {
                t.reset_support_history();
            }
        }

        let previews = scancraft_core::prof::span("worker.previews");
        // Previews are for the interface, which takes one update in a few at 100 fps: while its
        // queue is full this frame's update is dropped (its points are carried on), and so would be
        // the images. Not making them then saves several milliseconds a frame.
        // Host stereo has no device depth. Reuse its diagnostic map for
        // display only. Fusion still uses the full-resolution pipeline.
        let (depth_image, distance) = match frame.depth.as_ref().or(range_image.as_ref()) {
            Some(d) if ui_has_room => {
                let (img, dist) = depth_preview(d, config.min_mm, config.max_mm, 320);
                (Some(img), dist)
            }
            _ => (None, None),
        };
        let ir_image = frame.ir.as_ref().filter(|_| ui_has_room).and_then(|ir| ir_preview(&ir.left, 320));
        let color_image = frame.color.as_ref().filter(|_| ui_has_room).and_then(|c| rgb_preview(&c.image, 320));
        // The frame the colour image (and the mask drawn on it) belongs to, so a click maps back to it.
        let color_frame_index = frame.color.as_ref().filter(|_| ui_has_room).map(|_| frame.frame_index);
        drop(previews);
        let mut overlay_ms_to_record: Option<f32> = None;
        let (ai_mask_overlay, ai_status) = match (ai.latest(), frame.color.as_ref()) {
            (Some(m), Some(col)) if ai_on => {
                let key = (frame.frame_index, m.device_index);
                let overlay = if last_overlay_key != Some(key) {
                    last_overlay_key = Some(key);
                    let t0 = std::time::Instant::now();
                    let ov = crate::live_ai::build_live_inset_overlay(
                        &col.image,
                        raw_depth.as_ref(),
                        col.camera.as_deref(),
                        &m.mask,
                        rel_pose,
                        480,
                    );
                    overlay_ms_to_record = Some(t0.elapsed().as_secs_f32() * 1000.0);
                    Some(ov)
                } else {
                    None
                };
                (overlay, Some((m.iou, m.provider.clone())))
            }
            (Some(m), None) if ai_on => (None, Some((m.iou, m.provider.clone()))),
            _ => {
                last_overlay_key = None;
                (None, None)
            }
        };
        if let Some(ms) = overlay_ms_to_record {
            ai.record_overlay_ms(ms);
        }

        // The tracker fuses only frames it could align and hands back just the newly seen
        // surface, so holding still or losing track never stacks duplicate points.
        let mut new_points = Vec::new();
        let mut tracking = None;
        let mut keyframe = None;
        let mut overlay = None;
        let is_paused = paused.load(Ordering::Relaxed);
        // A picture waiting for the AI is of another place after a pause: drop it.
        if is_paused {
            ai.drop_waiting();
        }
        // Turned off, or paused: what still waits is not used (after a pause it could be of another
        // place, and the frames the user sees are the ones they can discard).
        if !waits || is_paused {
            let dropped = waiting.clear();
            count_frames(capture.as_ref().filter(|_| dropped > 0), |f| if is_paused { f.paused += dropped } else { f.ai_held += dropped });
        }
        if waits && !is_paused {
            waiting.push(Waiting { frame, prepared, host_ms });
            let Ok(mut tracker) = tracker.lock() else { break WorkerEndReason::Failed };
            for (Waiting { frame, prepared, host_ms }, object) in std::iter::from_fn(|| waiting.next(&mut ai)).take(PER_ARRIVAL) {
                feed.take_in(&mut frames, capture.as_ref());
                let Ok((mask, camera)) = object else {
                    hold_for_ai = true;
                    count_frames(capture.as_ref(), |f| f.ai_held += 1);
                    continue;
                };
                let t0 = std::time::Instant::now();
                let status = crate::object_masks::process_object(&mut pipeline, &mut tracker, &frame, prepared, (&mask, &camera), true);
                if let Some((c, seg)) = capture.as_ref() {
                    log_frame(c, *seg, &frame, status.as_ref(), &tracker.take_frame_fusion(), &tracker.current_pose, host_ms.unwrap_or(0), t0.elapsed().as_secs_f32() * 1000.0,
                        pipeline.color_estimate_ms, None, false, tracker.last_fit().loss_reason);
                }
                if let Some(status) = status {
                    let mut points = tracker.take_new_points();
                    pipeline.colorize(&mut points);
                    new_points.extend(points);
                    carried_keyframes.extend(status.keyframe.and_then(|id| tracker.keyframes().iter().find(|k| k.id == id)).map(KeyframeInfo::of));
                    if status.keyframe.is_some() && model_basis != Some(TrackBasis::Object) {
                        model_basis = Some(TrackBasis::Object);
                        reported_basis = model_basis;
                        carried_basis = model_basis;
                    }
                    tracking = Some(status);
                }
                carried_rgb_keyframes.extend(pipeline.take_new_rgb_keyframes());
            }
            drop(tracker);
            if let Some((c, seg)) = capture.as_ref() {
                let events = ai.take_recorded_events(*seg as u32);
                if let Some(mut log) = c.lock().ok().filter(|_| !events.is_empty()) {
                    log.live_masks.extend(events);
                }
            }
        } else if !is_paused && track_only {
            // The mask is not trusted for this frame: follow the scanner's motion, fuse nothing.
            let Ok(mut tracker) = tracker.lock() else { break WorkerEndReason::Failed };
            // A frame the tracker could not use at all (no model, an empty mask) is no update.
            tracking = pipeline.track_only(&frame, &mut tracker).filter(|s| s.state == scancraft_slam::TrackingState::Lost || s.inliers > 0);
            carried_still_background.drain(&mut pipeline, &mut carried_points, &mut carried_rgb_keyframes);
            history.observe(frame.frame_index, tracking.as_ref());
            drop(tracker);
            if let Some((c, seg)) = capture.as_ref() {
                if let Some(s) = c.lock().ok().as_mut().and_then(|l| l.record.captures.get_mut(*seg)) {
                    s.frames.ai_held += 1;
                    // No tracking-log row for this frame: its colour pairing goes into the record.
                    s.track_only_color.push((frame.timestamp_ms, frame.color.as_ref().map(|c| c.timestamp_ms)));
                }
            }
        } else if !is_paused && !hold_for_ai {
            let Ok(mut tracker) = tracker.lock() else { break WorkerEndReason::Failed };
            let t0 = std::time::Instant::now();
            let too_near = check_near && near_hold.update(&distance_samples_mm, config.min_mm, config.max_mm);
            let mut status = if too_near {
                pipeline.process_near(&frame, &mut tracker, if ai_on { None } else { prepared }, fuse_depth.as_ref())
            } else if map_capture {
                pipeline.markers_only(&frame, &mut tracker)
            } else {
                match fuse_depth.as_ref() {
                    Some(cut) => pipeline.process_split(&frame, cut, &mut tracker),
                    // The live AI mask rewrites the frame's depth before this stage: work prepared
                    // from the whole frame (dense depth) would be wrong, so it is not used then.
                    None if !ai_on => match prepared {
                        Some(prepared) => pipeline.process_prepared(&frame, prepared, &mut tracker),
                        None => pipeline.process(&frame, &mut tracker),
                    },
                    None => pipeline.process(&frame, &mut tracker),
                }
            };
            carried_still_background.drain(&mut pipeline, &mut carried_points, &mut carried_rgb_keyframes);
            near_hold.0 = too_near && pipeline.turntable_state() == Some(scancraft_pipeline::TurntableState::NoSupport);
            if near_hold.0 && status.is_none() {
                // No tracking surface even for a pose-only step. Invalidate
                // stale velocity and require recovery when geometry returns.
                status = Some(tracker.skip_frame_as_lost());
            }
            if scan_config.turntable_mode == scancraft_driver::TurntableMode::Auto && !volume && pipeline.selects_volume() {
                carried_switch = true;
                carried_points.clear();
                carried_keyframes.clear();
                carried_rgb_keyframes.clear();
                history = PoseHistory::new();
                depth_history.clear();
                model_basis = Some(TrackBasis::Object);
                reported_basis = model_basis;
                carried_basis = model_basis;
                if let Some((capture, segment)) = &capture {
                    if let Ok(mut log) = capture.lock() {
                        if *segment == 0 {
                            log.record.scan_config["turntable_mode"] = "TurntableContinuous".into();
                            log.set_turntable_region(&scan_config, None);
                        }
                        log.event("Auto motion detected a turntable. Discarded provisional handheld fusion.");
                        for row in log.rows.iter_mut().filter(|r| r.segment == *segment as u32) {
                            row.keyframe = None;
                            row.new_points = 0;
                        }
                        if let Some(s) = log.record.captures.get_mut(*segment) {
                            s.scan_config["turntable_mode"] = "TurntableContinuous".into();
                            s.settings["auto_turntable_ms"] = serde_json::json!(frame.timestamp_ms);
                            s.frames.fused_points = 0;
                            s.frames.keyframes = 0;
                            s.located_frame = None;
                        }
                    }
                }
            }
            let proc_ms = t0.elapsed().as_secs_f32() * 1000.0;
            let _after = scancraft_core::prof::span("worker.after_process");
            history.observe(frame.frame_index, status.as_ref());
            if let Some(status) = status {
                let (mut pts, new_limit) = tracker.take_new_points_and_limit();
                pipeline.colorize(&mut pts);
                if let Some(lim) = new_limit {
                    // Points still waiting from a dropped send were produced before `lim`: drop
                    // what `lim` hides, combine `lim` with any carried limit, then append `pts`.
                    carried_points.retain(|p| lim.keeps(p.position.into()));
                    carried_limit = Some(match carried_limit.take() {
                        Some(prev) => prev.and(lim),
                        None => lim,
                    });
                }
                new_points = pts;
                if !still_said && config.leave_out_still && tracker.still_out() != scancraft_slam::StillOut::Stays && tracker.still_points_left_out() > 0 {
                    still_said = true;
                    if let Some(mut log) = capture.as_ref().and_then(|(c, _)| c.lock().ok()) {
                        log.event(crate::model::TURNTABLE_STILL_LEFT_OUT);
                    }
                }
                keyframe = status.keyframe.and_then(|id| tracker.keyframes().iter().find(|k| k.id == id)).map(KeyframeInfo::of);
                tracking = Some(status);
            }
            if let Some((c, seg)) = capture.as_ref() {
                log_frame(c, *seg, &frame, tracking.as_ref(), &tracker.take_frame_fusion(), &tracker.current_pose, host_ms.unwrap_or(0), proc_ms,
                    if map_capture { None } else { pipeline.color_estimate_ms }, range_stereo_ms, near_hold.0, tracker.last_fit().loss_reason);
            }
            // Marker-placed depth fused one frame late: its keyframe goes on its own frame's row.
            carried_keyframes.extend(log_late_keyframes(&mut pipeline, &tracker, capture.as_ref()));
            if let Some((c, seg)) = capture.as_ref() {
                // Laser lines: where the planes came from (known after the first frame).
                if !planes_logged {
                    if let Some((origin, start)) = pipeline.depth.laser_planes().filter(|(o, _)| **o != scancraft_laser::PlanesOrigin::Unknown) {
                        planes_logged = true;
                        if let Ok(mut log) = c.lock() {
                            log.set_laser_planes(*seg, origin, start);
                            // The capture files were written at the start, before the planes were
                            // known: have the app write them again now, so a crash before the next
                            // periodic write does not leave the record naming no planes (a replay
                            // of a dot-tracked session would then give no line points).
                            carried_capture_dirty = true;
                        }
                    }
                }
                // Markers can correct the region during the pass.
                if let Some(region) = pipeline.turntable_region().filter(|r| logged_region != Some(*r)) {
                    logged_region = Some(region);
                    if let Ok(mut log) = c.lock() {
                        log.set_turntable_region(&scan_config, Some(region));
                    }
                }
            }
            overlay = pipeline.overlay();
            carried_rgb_keyframes.extend(pipeline.take_new_rgb_keyframes());
        } else {
            if is_paused {
                // Paused: a frame still waiting for its marker pose is fused now (placed by the
                // motion before the pause), so it is a frame the user can see and discard while
                // paused instead of one fused after the frames were discarded.
                let Ok(mut tracker) = tracker.lock() else { break WorkerEndReason::Failed };
                let (points, keyframes) = flush_late_fusion(&mut pipeline, &mut tracker, capture.as_ref());
                carried_points.extend(points);
                carried_keyframes.extend(keyframes);
                carried_still_background.drain(&mut pipeline, &mut carried_points, &mut carried_rgb_keyframes);
            }
            if let Some((c, seg)) = capture.as_ref() {
                if let Some(s) = c.lock().ok().as_mut().and_then(|l| l.record.captures.get_mut(*seg)) {
                    if is_paused {
                        s.frames.paused += 1;
                    } else {
                        s.frames.ai_held += 1;
                    }
                }
            }
        }
        let turntable_state = pipeline.turntable_state();
        if let Some(obj_region) = pipeline.turntable_object_region().filter(|r| reported_turntable_region != Some(*r)) {
            reported_turntable_region = Some(obj_region);
            carried_turntable_region = Some(obj_region);
        }
        if turntable_state != previous_turntable_state {
            let message = match turntable_state {
                Some(scancraft_pipeline::TurntableState::NoSupport) => Some(crate::model::TURNTABLE_NO_SUPPORT),
                Some(scancraft_pipeline::TurntableState::Cropped) => Some("Turntable: found support, cropping subsequent frames"),
                _ => None,
            };
            if let (Some(message), Some((capture, _))) = (message, &capture) {
                if let Ok(mut log) = capture.lock() {
                    log.event(message);
                }
            }
            previous_turntable_state = turntable_state;
        }
        let laser_samples = pipeline.take_distance_samples();
        if ui_has_room && distance_samples_mm.is_empty() {
            distance_samples_mm = laser_samples;
        }
        let _update = scancraft_core::prof::span("worker.update");
        let now = std::time::Instant::now();
        // Count a marker update only for frames the pipeline actually processed (repeated IR
        // pairs are skipped and leave the previous overlay in place).
        if tracking.is_some() && overlay.as_ref().is_some_and(|o| !o.stale) {
            marker.tick(now);
        }
        let rates = Some(FrameRates {
            incoming: incoming.rate(now),
            processed: processed.rate(now),
            marker: pipeline.overlay_capable().then(|| marker.rate(now)),
        });
        carried_points.extend(new_points);
        carried_keyframes.extend(keyframe);
        // What the turntable's axis and the part's reach say about the depth window
        // (open-issues 4.29), as it is now: once the user has moved the scanner it must go. The
        // pass's own window decides, not the one the card shows.
        let (window, still_out) = tracker.lock().map(|t| (t.part_window(), t.still_out())).unwrap_or_default();
        let still_out = if config.leave_out_still { still_out } else { Default::default() };
        let window = window.map(|w| w.verdict(config.min_mm, config.max_mm));
        let depth_window_hint = window.filter(|v| *v != scancraft_slam::WindowVerdict::Fits);
        let update = ScanUpdate {
            ai_held: hold_for_ai,
            auto_turntable: std::mem::take(&mut carried_switch),
            ir_image,
            depth_image,
            color_image,
            distance_mm: distance,
            distance_samples_mm,
            near_hold: near_hold.0,
            distance_window_mm: Some((config.min_mm, config.max_mm)),
            turntable_state,
            tracking,
            new_points: std::mem::take(&mut carried_points),
            still_limit: carried_limit.take(),
            depth_window_hint,
            still_out,
            keyframes: std::mem::take(&mut carried_keyframes),
            rgb_keyframes: std::mem::take(&mut carried_rgb_keyframes),
            ai_mask_overlay,
            ai_status,
            color_frame_index,
            overlay,
            rates,
            track_basis: carried_basis.take(),
            turntable_region: carried_turntable_region.take(),
            capture_files_dirty: std::mem::take(&mut carried_capture_dirty),
            still_background_discarded: std::mem::take(&mut carried_still_background.discarded),
            rgb_keyframes_voided: std::mem::take(&mut carried_still_background.rgb_voided),
            rgb_keyframes_dropped: std::mem::take(&mut carried_still_background.rgb_dropped),
        };
        match ui.try_send(update) {
            Ok(()) => {
                // The record gets it once, and again when it is another one or the scanner should move further.
                if depth_window_hint.is_none() {
                    window_said = None;
                }
                if let Some(hint) = depth_window_hint.filter(|v| newer_window_hint(*v, window_said)) {
                    window_said = Some(hint);
                    if let Some((c, _)) = capture.as_ref() {
                        if let Ok(mut log) = c.lock() {
                            log.event(&crate::model::depth_window_line(&hint, config.min_mm, config.max_mm));
                        }
                    }
                }
            }
            Err(mpsc::error::TrySendError::Full(update)) => {
                carried_switch = update.auto_turntable;
                carried_basis = update.track_basis;
                carried_turntable_region = update.turntable_region;
                carried_capture_dirty = carried_capture_dirty || update.capture_files_dirty;
                carried_still_background.discarded = update.still_background_discarded;
                carried_still_background.rgb_voided = carried_still_background.rgb_voided || update.rgb_keyframes_voided;
                carried_still_background.rgb_dropped = update.rgb_keyframes_dropped;
                carried_points = update.new_points;
                carried_limit = update.still_limit;
                carried_keyframes = update.keyframes;
                carried_rgb_keyframes = update.rgb_keyframes;
            }
            Err(mpsc::error::TrySendError::Closed(_)) => break WorkerEndReason::Failed,
        }
    };
    let unused = waiting.clear();
    count_frames(capture.as_ref().filter(|_| unused > 0), |f| f.ai_held += unused);
    // The pass is over: marker-placed depth still waiting for the next marker pose is fused
    // (`scancraft_pipeline::depth_timing`), and laser lines write the marker-verified pairings
    // they collected since the last save (and apply a refinement still running), so nothing
    // collected is lost.
    if let Ok(mut t) = tracker.lock() {
        // (The app takes the pass's points and keyframes from the tracker at the end; the capture
        // record counts them here.)
        flush_late_fusion(&mut pipeline, &mut t, capture.as_ref());
        carried_still_background.drain(&mut pipeline, &mut carried_points, &mut carried_rgb_keyframes);
        t.flush();
        // Clear any pending still-things limit from the finished session so Continue Pass does not
        // apply it to frames of the next session.
        let _ = t.take_still_limit();
        if let Some((c, seg)) = capture.as_ref() {
            if let Ok(mut log) = c.lock() {
                record_frame_fusion(&mut log, *seg, &t.take_frame_fusion());
            }
        }
        t.report_fusion_frames(false);
        pipeline.keep_place(&mut t);
    }
    pipeline.finish();
    if let Some((c, seg)) = capture.as_ref() {
        if let Ok(mut log) = c.lock() {
            log.left = Some(crate::capture::LeftByWorker {
                pictures: pipeline.color.as_mut().map(|c| c.take_keyframes()),
                track_basis: reported_basis,
                turntable_region: reported_turntable_region,
                notice_discarded: std::mem::take(&mut carried_still_background.session_discarded),
                notice_voided: carried_still_background.session_voided,
            });
            log.record_driver_drops(*seg);
        }
    }
    // A picture still waiting for the AI never reaches it: count it before the summary is taken.
    ai.drop_waiting();
    if let (Some((c, seg)), Some(summary)) = (capture.as_ref(), ai.summary()) {
        if let Ok(mut log) = c.lock() {
            if let Some(s) = log.record.captures.get_mut(*seg) {
                s.live_ai_summary = Some(summary);
            }
        }
    }
    reason
}

/// Still-background state carried by the worker across updates.
#[derive(Default)]
struct CarriedStillBackground {
    /// Keyframe ids the notice took out of the pass.
    discarded: Vec<u64>,
    /// The world frame started over: every colour keyframe of this session is void. Latched until taken.
    rgb_voided: bool,
    /// Pictures taken at poses the notice took back: (time, depth frame index).
    rgb_dropped: Vec<(u64, u64)>,
    /// Everything taken out over the session, also what the app has had: an update on its way at
    /// Stop is dropped, and this goes to the app with what the worker leaves.
    session_discarded: Vec<u64>,
    session_voided: bool,
}

impl CarriedStillBackground {
    /// Takes every still-background result of one pipeline call and applies it to carried state.
    fn drain(
        &mut self,
        pipeline: &mut scancraft_pipeline::PassPipeline,
        carried_points: &mut Vec<scancraft_core::Point3D>,
        carried_rgb_keyframes: &mut Vec<scancraft_color::RgbKeyframe>,
    ) {
        self.apply(
            pipeline.take_still_background_discarded(),
            pipeline.take_still_background_rgb_voided(),
            pipeline.take_still_background_pictures(),
            carried_points,
            carried_rgb_keyframes,
        );
    }

    fn apply(
        &mut self,
        discarded: Vec<u64>,
        rgb_voided: bool,
        dropped: Vec<(u64, u64)>,
        carried_points: &mut Vec<scancraft_core::Point3D>,
        carried_rgb_keyframes: &mut Vec<scancraft_color::RgbKeyframe>,
    ) {
        self.session_discarded.extend(discarded.iter().copied());
        self.session_voided |= rgb_voided;
        self.discarded.extend(discarded);
        if rgb_voided {
            // The hold released with nothing kept: the world frame started over, so every colour
            // keyframe taken so far is void. Drop the carried ones and tell the app to clear the
            // pass's list before the new ones arrive.
            carried_rgb_keyframes.clear();
            self.rgb_dropped.clear();
            carried_points.clear();
            self.rgb_voided = true;
        }
        carried_rgb_keyframes.retain(|k| !dropped.contains(&(k.timestamp_ms, k.depth_frame_index)));
        self.rgb_dropped.extend(dropped);
    }

    /// Whether a pause has still-background state to send even without points.
    fn needs_update(&self, carried_rgb_keyframes: &[scancraft_color::RgbKeyframe]) -> bool {
        !self.discarded.is_empty() || self.rgb_voided || !self.rgb_dropped.is_empty() || !carried_rgb_keyframes.is_empty()
    }
}

/// The keyframes that frames waiting for a marker pose became when they were fused
/// (`PassPipeline::take_deferred_keyframes`): onto their own frames' rows of the tracking log and
/// into the session's keyframe count. Returns them for the interface.
fn log_late_keyframes(
    pipeline: &mut scancraft_pipeline::PassPipeline,
    tracker: &scancraft_slam::Tracker,
    capture: Option<&(crate::capture::SharedCapture, usize)>,
) -> Vec<KeyframeInfo> {
    let late = pipeline.take_deferred_keyframes();
    if late.is_empty() {
        return Vec::new();
    }
    if let Some((c, seg)) = capture {
        if let Ok(mut log) = c.lock() {
            let put = crate::capture::put_late_keyframes(&mut log.rows, *seg as u32, &late);
            if let Some(s) = log.record.captures.get_mut(*seg) {
                s.frames.keyframes += put;
            }
        }
    }
    late.iter().filter_map(|&(_, id)| tracker.keyframes().iter().find(|k| k.id == id)).map(KeyframeInfo::of).collect()
}

/// Fuses marker-placed depth still waiting for the next marker pose (`PassPipeline::flush_deferred`,
/// at a pause and at the end). Returns the available coloured points and keyframes for the
/// interface. The background merges are credited to their input frames when they complete.
fn flush_late_fusion(
    pipeline: &mut scancraft_pipeline::PassPipeline,
    tracker: &mut scancraft_slam::Tracker,
    capture: Option<&(crate::capture::SharedCapture, usize)>,
) -> (Vec<scancraft_core::Point3D>, Vec<KeyframeInfo>) {
    pipeline.flush_deferred(tracker);
    // Also without such a frame: the merging may still have been behind when the scan was paused.
    let mut points = tracker.take_new_points();
    pipeline.colorize(&mut points);
    if let Some((c, seg)) = capture {
        if let Ok(mut log) = c.lock() {
            record_frame_fusion(&mut log, *seg, &tracker.take_frame_fusion());
        }
    }
    let keyframes = log_late_keyframes(pipeline, tracker, capture);
    (points, keyframes)
}

fn record_frame_fusion(log: &mut crate::capture::CaptureLog, segment: usize, counts: &[(u64, usize)]) {
    let count = crate::capture::put_frame_fusion(&mut log.rows, segment as u32, counts);
    if let Some(session) = log.record.captures.get_mut(segment) {
        session.frames.fused_points += count;
    }
}

/// Changes the frame counts of the capture that is being recorded.
fn count_frames(capture: Option<&(crate::capture::SharedCapture, usize)>, change: impl FnOnce(&mut scancraft_io::capture::FrameCounts)) {
    let Some((capture, segment)) = capture else { return };
    if let Some(session) = capture.lock().ok().as_mut().and_then(|log| log.record.captures.get_mut(*segment)) {
        change(&mut session.frames);
    }
}

/// One processed frame into the pass's tracking log and frame counts.
#[allow(clippy::too_many_arguments)]
fn log_frame(
    capture: &crate::capture::SharedCapture,
    segment: usize,
    frame: &SensorFrame,
    status: Option<&scancraft_slam::TrackingStatus>,
    completed_fusion: &[(u64, usize)],
    current_pose: &scancraft_core::Transform,
    host_ms: u64,
    proc_ms: f32,
    color_estimate_ms: Option<f32>,
    range_stereo_ms: Option<f32>,
    held: bool,
    loss_reason: Option<&str>,
) {
    #[cfg(test)]
    if let Some(barrier) = capture.lock().ok().and_then(|log| log.test_frame_log_barrier.clone()) {
        barrier.pause_once();
    }
    let Ok(mut log) = capture.lock() else { return };
    let pose = status.map_or(*current_pose, |s| s.current_pose);
    let row = scancraft_io::capture::TrackRow {
        segment: segment as u32,
        frame: frame.frame_index,
        device_ms: frame.timestamp_ms,
        host_ms,
        state: if held { "near_held" } else { status.map_or("no_geometry", crate::capture::status_name) }.to_string(),
        relocalized: status.is_some_and(|s| s.relocalized),
        inliers: status.map_or(0, |s| s.inliers as u64),
        rmse_mm: status.map_or(0.0, |s| s.rmse_mm),
        conflict: status.map_or(0.0, |s| s.visibility_conflict),
        keyframe: status.and_then(|s| s.keyframe),
        new_points: 0,
        total_points: status.map_or(0, |s| s.total_points_fused as u64),
        rotation: pose.rotation.to_array(),
        translation: pose.translation.to_array(),
        imu: frame.imu.map(|i| i.orientation.to_array()),
        proc_ms,
        color_estimate_ms,
        range_stereo_ms,
        loss_reason: loss_reason.filter(|_| !held && status.is_some_and(|s| s.state == scancraft_slam::TrackingState::Lost)).unwrap_or_default().into(),
        color: scancraft_io::capture::ColorPairing::of(frame.color.as_ref().map(|c| c.timestamp_ms)),
    };
    log.rows.push(row);
    record_frame_fusion(&mut log, segment, completed_fusion);
    let Some(session) = log.record.captures.get_mut(segment) else { return };
    if held { session.near_held_ms.push(frame.timestamp_ms); }
    // The frame the session found its place at.
    if session.locating && session.located_frame.is_none() && status.is_some_and(|s| !s.locating && matches!(s.state, scancraft_slam::TrackingState::Tracking | scancraft_slam::TrackingState::Slow)) {
        session.located_frame = Some(frame.frame_index);
    }
    let f = &mut session.frames;
    f.processed += 1;
    match status {
        None => f.no_geometry += 1,
        Some(s) => {
            match s.state {
                scancraft_slam::TrackingState::Tracking => f.tracking += 1,
                scancraft_slam::TrackingState::Slow => f.slow += 1,
                scancraft_slam::TrackingState::Lost => f.lost += 1,
                scancraft_slam::TrackingState::Idle => {}
            }
            f.relocalized += s.relocalized as u64;
            f.keyframes += s.keyframe.is_some() as u64;
        }
    }
}

const POSE_HISTORY_CAP: usize = 64;

/// What a pass's model was made on after a frame fused on `frame`. The first frame sets it, and a
/// frame on the object sets it for good (see `scan_worker_in`). Shared with the app, which keeps
/// the answer with the pass.
pub(crate) fn track_basis_after(model: Option<TrackBasis>, frame: TrackBasis) -> Option<TrackBasis> {
    match (model, frame) {
        (_, TrackBasis::Object) => Some(TrackBasis::Object),
        (None, b) => Some(b),
        (m, _) => m,
    }
}

/// Whether the cut of the depth image replaces the frame's depth (the tracker registers the
/// object only) or is only what is fused (the frame stays whole: the scene basis, and a turntable
/// filter, which needs the whole image to find the table). Shared by the worker and the replay.
pub(crate) fn cut_replaces_depth(basis: TrackBasis, selects_volume: bool) -> bool {
    match basis {
        TrackBasis::Object => !selects_volume,
        TrackBasis::Scene => false,
        // A pass recorded before the choice existed: the cut was always what the tracker saw.
        TrackBasis::Legacy => true,
    }
}

/// Whether the depth a frame is registered on changed from what the frames before were registered
/// on (`registers_cut`: `Some(true)` the cut depth, `Some(false)` the whole depth, `None` a frame
/// that registers nothing, which changes nothing). The tracker's rolling support limit then
/// starts afresh: the object alone gives far fewer surfels than the scene, and the other way round.
/// `last` is updated. The first frame of a pass is not a change. Shared by the worker and the replay.
pub(crate) fn basis_changed(last: &mut Option<bool>, registers_cut: Option<bool>) -> bool {
    let Some(now) = registers_cut else { return false };
    let changed = last.is_some_and(|before| before != now);
    *last = Some(now);
    changed
}

/// The poses the tracker found for recent frames, for placing an older live mask on a newer
/// frame. The worker and the replay both build it through [`PoseHistory::observe`], so a replay
/// predicts the same warps as the live run did.
#[derive(Default)]
pub(crate) struct PoseHistory {
    poses: VecDeque<(u64, Transform)>,
    /// A pose was ever recorded (the history itself is dropped after a loss).
    started: bool,
}

impl PoseHistory {
    pub fn new() -> Self {
        Self { poses: VecDeque::with_capacity(POSE_HISTORY_CAP), started: false }
    }

    /// Takes the result of registering frame `frame_index` (`None`: the pipeline gave no status).
    /// A frame that found no pose (no model yet, nothing to align) adds nothing; a lost frame
    /// drops what is known: the poses before the loss say nothing about where the scanner is,
    /// and extrapolating from them would place the next mask where the scanner was.
    pub fn observe(&mut self, frame_index: u64, status: Option<&scancraft_slam::TrackingStatus>) {
        let Some(status) = status else { return };
        if status.state == scancraft_slam::TrackingState::Lost {
            self.poses.clear();
        } else if status.inliers > 0 {
            self.push(frame_index, status.current_pose);
        }
    }

    pub fn push(&mut self, frame_index: u64, pose: Transform) {
        self.started = true;
        push_pose_history(&mut self.poses, frame_index, pose);
    }

    /// Whether the tracker has followed the pass at all (also after the poses were dropped).
    pub fn started(&self) -> bool {
        self.started
    }

    #[cfg(test)]
    pub fn is_empty(&self) -> bool {
        self.poses.is_empty()
    }

    /// See [`predict_rel_sensor_m_from_t`].
    pub fn predict_rel(&self, mask_dev: u64, frame_index: u64) -> Option<glam::Mat4> {
        predict_rel_sensor_m_from_t(&self.poses, mask_dev, frame_index)
    }
}

pub(crate) fn push_pose_history(history: &mut VecDeque<(u64, Transform)>, frame_index: u64, pose: Transform) {
    if history.back().is_some_and(|&(idx, _)| idx == frame_index) {
        if let Some(back) = history.back_mut() {
            back.1 = pose;
        }
        return;
    }
    if history.len() == POSE_HISTORY_CAP {
        history.pop_front();
    }
    history.push_back((frame_index, pose));
}

fn interpolate_transform(a: &Transform, b: &Transform, t: f32) -> Transform {
    Transform {
        translation: a.translation.lerp(b.translation, t),
        rotation: a.rotation.slerp(b.rotation, t),
        scale: a.scale.lerp(b.scale, t),
    }
}

fn lookup_pose(history: &VecDeque<(u64, Transform)>, target_idx: u64) -> Option<Transform> {
    if let Some((_, p)) = history.iter().rfind(|&&(idx, _)| idx == target_idx) {
        return Some(*p);
    }
    // Bracket interpolation when `mask_dev` falls between two tracked frames.
    for w in 0..history.len().saturating_sub(1) {
        let (ia, pa) = history[w];
        let (ib, pb) = history[w + 1];
        if ia < target_idx && target_idx < ib && ib > ia {
            let alpha = (target_idx - ia) as f32 / (ib - ia) as f32;
            return Some(interpolate_transform(&pa, &pb, alpha));
        }
    }
    None
}

/// Predicts the relative rigid transform mapping frame `frame_index`'s sensor coordinates into
/// `mask_dev`'s sensor coordinates (`p_sensor_m = M * p_sensor_t`).
pub(crate) fn predict_rel_sensor_m_from_t(
    history: &VecDeque<(u64, Transform)>,
    mask_dev: u64,
    frame_index: u64,
) -> Option<glam::Mat4> {
    let p_mask = lookup_pose(history, mask_dev)?;
    let &(_, p1) = history.back()?;
    let idx1 = history.back()?.0;
    let p_t_mat = if frame_index <= idx1 {
        lookup_pose(history, frame_index)?.to_mat4()
    } else if history.len() >= 2 {
        let (idx0, p0) = history[history.len() - 2];
        let dt_hist = idx1.saturating_sub(idx0);
        let dt_fwd = frame_index.saturating_sub(idx1);
        if dt_hist == 0 {
            p1.to_mat4()
        } else {
            let step_mat = p1.to_mat4() * p0.to_mat4().inverse();
            let ratio = (dt_fwd as f32 / dt_hist as f32).min(6.0);
            let full_steps = ratio.floor() as u32;
            let frac = ratio - full_steps as f32;
            let mut mat = p1.to_mat4();
            for _ in 0..full_steps {
                mat = step_mat * mat;
            }
            if frac > 1e-4 {
                let next_mat = step_mat * mat;
                let (s0, r0, t0) = mat.to_scale_rotation_translation();
                let (s1, r1, t1) = next_mat.to_scale_rotation_translation();
                mat = glam::Mat4::from_scale_rotation_translation(
                    s0.lerp(s1, frac),
                    r0.slerp(r1, frac),
                    t0.lerp(t1, frac),
                );
            }
            mat
        }
    } else {
        p1.to_mat4()
    };
    Some(p_mask.inverse().to_mat4() * p_t_mat)
}

/// Process preview frames (aiming before a scan).
///
/// With the live AI mask on, the colour view takes the clicks here too: the object is locked
/// before the capture starts, and the capture continues from that lock.
pub async fn preview_worker(mut frames: mpsc::Receiver<PreviewFrame>, ui: mpsc::Sender<ScanUpdate>, live_ai: Arc<LiveAiState>) {
    let mut ai = LiveAiRunner::new(Arc::clone(&live_ai));
    let mut last_overlay_key: Option<(u64, u64)> = None;
    while let Some(mut frame) = frames.recv().await {
        while let Ok(newer) = frames.try_recv() {
            frame = newer;
        }
        ai.step(frame.frame_index, frame.timestamp_ms, frame.rgb_image.as_ref().filter(|_| live_ai.is_enabled()));
        if live_ai.is_enabled() {
            ai.publish_preview(frame.frame_index, frame.timestamp_ms);
        }
        let color_frame_index = frame.rgb_image.as_ref().map(|_| frame.frame_index);
        let mut overlay_ms_to_record: Option<f32> = None;
        let (ai_mask_overlay, ai_status) = match (ai.latest(), frame.rgb_image.as_ref()) {
            (Some(m), Some(rgb)) if live_ai.is_enabled() => {
                let key = (frame.frame_index, m.device_index);
                let overlay = if last_overlay_key != Some(key) {
                    last_overlay_key = Some(key);
                    let t0 = std::time::Instant::now();
                    let ov = crate::live_ai::build_live_inset_overlay(rgb, None, None, &m.mask, None, live_ai.preview_width(480));
                    overlay_ms_to_record = Some(t0.elapsed().as_secs_f32() * 1000.0);
                    Some(ov)
                } else {
                    None
                };
                (overlay, Some((m.iou, m.provider.clone())))
            }
            (Some(m), None) if live_ai.is_enabled() => (None, Some((m.iou, m.provider.clone()))),
            _ => {
                last_overlay_key = None;
                (None, None)
            }
        };
        if let Some(ms) = overlay_ms_to_record {
            ai.record_overlay_ms(ms);
        }
        let ir_image = frame.ir_image.as_ref().or(frame.rgb_image.as_ref()).and_then(|img| ir_preview(img, 320));
        let color_image = frame.rgb_image.as_ref().and_then(|img| rgb_preview(img, live_ai.preview_width(320)));
        let update = ScanUpdate {
            ai_held: false,
            auto_turntable: false,
            ir_image,
            depth_image: None,
            color_image,
            distance_mm: frame.average_distance_mm,
            distance_samples_mm: frame.distance_samples_mm,
            near_hold: false,
            distance_window_mm: None,
            turntable_state: None,
            tracking: None,
            new_points: Vec::new(),
            still_limit: None,
            depth_window_hint: None,
            still_out: Default::default(),
            keyframes: Vec::new(),
            rgb_keyframes: Vec::new(),
            ai_mask_overlay,
            ai_status,
            color_frame_index,
            overlay: None,
            rates: None,
            track_basis: None,
            turntable_region: None,
            capture_files_dirty: false,
            still_background_discarded: Vec::new(),
            rgb_keyframes_voided: false,
            rgb_keyframes_dropped: Vec::new(),
        };
        match ui.try_send(update) {
            Ok(()) | Err(mpsc::error::TrySendError::Full(_)) => {}
            Err(mpsc::error::TrySendError::Closed(_)) => break,
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn the_support_baseline_restarts_on_every_change_of_what_is_registered() {
        use super::basis_changed;
        let mut last = None;
        // The first frame of a pass is no change.
        assert!(!basis_changed(&mut last, Some(false)));
        assert!(!basis_changed(&mut last, Some(false)));
        // The mask comes on mid-pass (the cut replaces the depth), from frames that were whole.
        assert!(basis_changed(&mut last, Some(true)));
        assert!(!basis_changed(&mut last, Some(true)));
        // Held frames register nothing and change nothing.
        assert!(!basis_changed(&mut last, None));
        assert!(!basis_changed(&mut last, Some(true)));
        // And back: whole depth again after masked frames (the mask turned off, or a scene basis).
        assert!(basis_changed(&mut last, Some(false)));
        assert!(basis_changed(&mut last, Some(true)));
    }

    use super::*;

    fn rgb_keyframe(timestamp_ms: u64, depth_frame_index: u64) -> scancraft_color::RgbKeyframe {
        let camera = Arc::new(scancraft_core::ColorCamera {
            width: 1,
            height: 1,
            intrinsics: scancraft_core::PinholeIntrinsics { fx: 1.0, fy: 1.0, cx: 0.0, cy: 0.0 },
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: glam::Vec3::ZERO,
        });
        let frame = scancraft_core::ColorFrame {
            image: RgbImage { width: 1, height: 1, channels: 3, data: vec![0; 3] },
            jpeg: Some(Arc::new(Vec::new())),
            timestamp_ms,
            camera: Some(camera.clone()),
        };
        scancraft_color::RgbKeyframe::new(0, &frame, camera, Transform::default(), 0.0, depth_frame_index).unwrap()
    }

    #[test]
    fn still_background_void_clears_carried_state_and_stays_latched() {
        let mut carried = CarriedStillBackground { discarded: vec![1], rgb_dropped: vec![(1, 1)], ..Default::default() };
        let mut points = vec![scancraft_core::Point3D::default()];
        let mut pictures = vec![rgb_keyframe(2, 2)];
        carried.apply(vec![3], true, Vec::new(), &mut points, &mut pictures);
        assert!(points.is_empty() && pictures.is_empty() && carried.rgb_dropped.is_empty());
        assert_eq!(carried.discarded, vec![1, 3]);
        assert!(carried.rgb_voided);

        points.push(scancraft_core::Point3D::default());
        pictures.push(rgb_keyframe(4, 4));
        carried.apply(Vec::new(), false, Vec::new(), &mut points, &mut pictures);
        assert!(carried.rgb_voided, "the void stays latched until an update takes it");
        assert_eq!((points.len(), pictures.len()), (1, 1), "a later empty drain clears nothing else");
        assert!(std::mem::take(&mut carried.rgb_voided));
    }

    #[test]
    fn still_background_picture_drops_filter_only_matching_carried_rgb() {
        let mut carried = CarriedStillBackground { rgb_dropped: vec![(1, 1)], ..Default::default() };
        let mut points = vec![scancraft_core::Point3D::default()];
        let mut pictures = vec![rgb_keyframe(10, 1), rgb_keyframe(11, 2), rgb_keyframe(10, 3)];
        carried.apply(vec![8], false, vec![(10, 1)], &mut points, &mut pictures);
        let left: Vec<(u64, u64)> = pictures.iter().map(|k| (k.timestamp_ms, k.depth_frame_index)).collect();
        assert_eq!(left, vec![(11, 2), (10, 3)]);
        assert_eq!(carried.rgb_dropped, vec![(1, 1), (10, 1)]);
        assert_eq!(carried.discarded, vec![8]);
        assert_eq!(points.len(), 1, "a picture drop without a void keeps carried points");
    }

    #[test]
    fn still_background_void_alone_needs_a_pause_update() {
        let voided = CarriedStillBackground { rgb_voided: true, ..Default::default() };
        assert!(voided.needs_update(&[]));
        assert!(!CarriedStillBackground::default().needs_update(&[]));
    }

    /// A preparer that does nothing, for the feed's ordering.
    struct Nothing;
    impl scancraft_pipeline::FramePreparer for Nothing {
        fn prepare(&self, _frame: &SensorFrame) -> Option<scancraft_pipeline::PreparedFrame> {
            None
        }
    }

    fn feed_frames(n: u64) -> scancraft_driver::ScanFrames {
        let (tx, rx) = mpsc::channel(32);
        let rt = tokio::runtime::Runtime::new().unwrap();
        rt.block_on(async {
            for i in 0..n {
                tx.send(SensorFrame::new(i, i * 10)).await.unwrap();
            }
        });
        drop(tx);
        rx.into()
    }

    #[test]
    #[ignore = "set SCANCRAFT_HISTOGRAM_PASS to an offline Hybrid pass"]
    fn recorded_frame_age_after_search() {
        use scancraft_driver_revopoint::offline;
        use std::time::{Duration, Instant};
        let pass = std::path::PathBuf::from(std::env::var_os("SCANCRAFT_HISTOGRAM_PASS").unwrap());
        let files = scancraft_io::capture::read_calibration(&pass.join("calibration"), &["camparam.yaml".into()]);
        let calibration = Arc::new(offline::calibration_from_files(&files).unwrap());
        let path = pass.join("raw.bin");
        let raw = scancraft_driver::recording::open_span(&path, 0, std::fs::metadata(&path).unwrap().len()).unwrap();
        let config = scancraft_driver::ScanConfig {
            light: scancraft_driver::LightSource::HybridHd,
            tracking: scancraft_driver::TrackingMode::Feature,
            ..Default::default()
        };
        let mut clip = Vec::<SensorFrame>::new();
        offline::decode_recording(&config, calibration, raw, None::<std::io::Empty>, |frame| {
            let time = frame.timestamp_ms;
            clip.push(frame);
            time < clip[0].timestamp_ms + 2000
        }).unwrap();
        let base = clip[0].timestamp_ms;
        assert!(clip.last().unwrap().timestamp_ms >= base + 2000);
        let rt = tokio::runtime::Builder::new_current_thread().build().unwrap();
        for delay in [750, 1450, 1900] {
            let drops = Arc::new(scancraft_driver::FrameDropCounters::default());
            let (send, mut latest) = scancraft_driver::latest_frames(drops.clone());
            let (old, fifo) = mpsc::channel(4);
            let mut buffered = scancraft_driver::ScanFrames::from(fifo);
            let mut feed = FrameFeed::new(None, None);
            let mut baseline = FrameFeed::new(None, None);
            let start = Instant::now();
            std::thread::scope(|scope| {
                scope.spawn(|| {
                    for f in &clip {
                        let due = Duration::from_millis(f.timestamp_ms - base);
                        std::thread::sleep(due.saturating_sub(start.elapsed()));
                        let _ = old.try_send(f.clone());
                        assert!(send(f.clone()));
                    }
                });
                std::thread::sleep(Duration::from_millis(delay));
                let now = start.elapsed().as_millis() as u64;
                let fresh = rt.block_on(feed.next(&mut latest, None)).unwrap().frame.timestamp_ms - base;
                let stale = rt.block_on(baseline.next(&mut buffered, None)).unwrap().frame.timestamp_ms - base;
                println!("delay {delay} age {} -> {} ms, {} evictions", now.saturating_sub(stale), now.saturating_sub(fresh), drops.snapshot().device_unsent);
                assert!(fresh > stale && drops.snapshot().device_unsent > 0);
                assert!(now.saturating_sub(fresh) < 150);
            });
        }
    }

    #[test]
    fn the_feed_per_frame_keeps_only_the_newest_frame_like_the_old_loop() {
        let rt = tokio::runtime::Runtime::new().unwrap();
        let mut frames = feed_frames(6);
        let mut feed = FrameFeed::new(None, None);
        let first = rt.block_on(feed.next(&mut frames, None)).expect("a frame");
        assert_eq!(first.frame.frame_index, 5, "the newest waiting frame");
        assert_eq!(first.received, 6, "all six arrived for this one");
        assert!(rt.block_on(feed.next(&mut frames, None)).is_none(), "the stream ended");
    }

    #[test]
    fn the_feed_keeps_a_window_of_frames_in_order_and_drops_the_oldest_backlog() {
        let rt = tokio::runtime::Runtime::new().unwrap();
        let mut frames = feed_frames(8);
        let pool = scancraft_pipeline::ParallelFrames::new(Box::new(Nothing), 2, 3, "test-feed");
        let mut feed = FrameFeed::new(Some(pool), None);
        // Eight arrived, the window holds three: the newest three are kept, in order.
        let mut seen = Vec::new();
        let mut received = 0;
        while let Some(f) = rt.block_on(feed.next(&mut frames, None)) {
            received += f.received;
            seen.push(f.frame.frame_index);
        }
        assert_eq!(seen, vec![5, 6, 7], "the newest three, oldest first");
        assert_eq!(received, 8, "every arrival is counted once");
    }

    #[test]
    fn a_full_window_keeps_the_newest_frame_for_the_first_free_worker() {
        let rt = tokio::runtime::Runtime::new().unwrap();
        // One worker, window one: frame 0 is in flight, frames 1-4 find the window full.
        let (mut feed, starts, capture) = slow_feed(80, 1, 1);
        let (tx, frames) = mpsc::channel(16);
        let mut frames = scancraft_driver::ScanFrames::from(frames);
        tx.try_send(SensorFrame::new(0, 0)).unwrap();
        let first = rt.block_on(async {
            // Frame 0 goes to the worker; frames 1-4 arrive while it is busy.
            let sender = tokio::spawn(async move {
                tokio::time::sleep(std::time::Duration::from_millis(10)).await;
                for i in 1..5u64 {
                    tx.send(SensorFrame::new(i, i)).await.unwrap();
                }
            });
            let first = feed.next(&mut frames, Some(&capture)).await;
            let _ = sender.await;
            first
        });
        let first = first.expect("frame 0");
        assert_eq!(first.frame.frame_index, 0);
        let (mut seen, mut received) = (vec![0u64], first.received);
        while let Some(f) = rt.block_on(feed.next(&mut frames, Some(&capture))) {
            received += f.received;
            seen.push(f.frame.frame_index);
        }
        // The newest frame (4) is the one processed after 0; 1-3 were dropped for it.
        assert_eq!(seen, vec![0, 4], "{:?}", starts.lock().unwrap());
        assert_eq!(received, 5, "every arrival is counted once");
        let counts = capture.0.lock().unwrap().record.captures[0].frames.clone();
        assert_eq!((counts.received, counts.skipped_for_newer), (5, 3));
    }

    #[test]
    fn the_pool_works_ahead_of_the_sequential_stage_on_any_machine() {
        for cores in 1..=32 {
            let (workers, window) = pool_size(cores, true, false, None);
            assert!((1..=2).contains(&workers) && window == 2, "{cores} cores: {workers} stereo threads, window {window}");
            for heavy in [false, true] {
                let (workers, window) = pool_size(cores, false, heavy, None);
                assert!(workers >= 1 && window > workers, "{cores} cores");
            }
        }
        assert_eq!((pool_size(12, false, true, None), pool_size(24, false, true, None)), ((10, 12), (12, 14)), "the laser modes as before");
    }

    #[test]
    fn what_is_merged_only_after_a_pause_is_shown_without_another_frame() {
        let rt = tokio::runtime::Runtime::new().unwrap();
        let config = scancraft_driver::ScanConfig::default();
        let (tracker, paused) = (new_tracker(&worker_config()), Arc::new(AtomicBool::new(false)));
        let (send, frames) = mpsc::channel(8);
        let (ui, mut updates) = mpsc::channel(8);
        rt.spawn(scan_worker(frames, ui, worker_config(), config.clone(), tracker, paused.clone(),
            Arc::new(LiveAiState::with_backend(Arc::new(BrokenBackend))), None, MarkerPlan::default()));
        rt.block_on(async {
            send.send(MockDevice::scan_frame(&config, &MockMotion::default(), 1)).await.unwrap();
            // The frame's own update is sent before its surface is merged.
            let mut shown = updates.recv().await.unwrap().new_points.len();
            paused.store(true, Ordering::Relaxed);
            while shown == 0 {
                let update = tokio::time::timeout(std::time::Duration::from_secs(30), updates.recv()).await;
                shown = update.expect("shown during the pause").unwrap().new_points.len();
            }
        });
    }

    #[test]
    fn a_paused_feed_passes_frames_on_without_preparing_them() {
        let rt = tokio::runtime::Runtime::new().unwrap();
        let (feed, starts, _capture) = slow_feed(1, 2, 4);
        let paused = Arc::new(AtomicBool::new(true));
        let mut feed = feed.paused_by(Arc::clone(&paused));
        let (tx, frames) = mpsc::channel(16);
        let mut frames = scancraft_driver::ScanFrames::from(frames);
        let mut take = |i: u64| {
            tx.try_send(SensorFrame::new(i, i)).unwrap();
            rt.block_on(feed.next(&mut frames, None)).expect("a frame").frame.frame_index
        };
        assert_eq!((take(0), take(1)), (0, 1), "the preview goes on");
        assert!(starts.lock().unwrap().is_empty(), "a paused frame was prepared");
        paused.store(false, Ordering::Relaxed);
        assert_eq!(take(2), 2);
        assert_eq!(starts.lock().unwrap().len(), 1);
    }

    /// A preparer that takes `ms` per frame and writes down when each frame started.
    struct Slow {
        ms: u64,
        starts: Arc<Mutex<Vec<(u64, std::time::Instant)>>>,
    }
    impl scancraft_pipeline::FramePreparer for Slow {
        fn prepare(&self, frame: &SensorFrame) -> Option<scancraft_pipeline::PreparedFrame> {
            self.starts.lock().unwrap().push((frame.frame_index, std::time::Instant::now()));
            std::thread::sleep(std::time::Duration::from_millis(self.ms));
            None
        }
    }

    /// A preparer whose frame 0 waits (up to 60 s) until `all` frames have started; the other
    /// frames return at once. `saw_all` says whether frame 0 saw them all before it returned.
    struct Gated {
        all: usize,
        started: Arc<(Mutex<usize>, std::sync::Condvar)>,
        saw_all: Arc<AtomicBool>,
    }
    impl scancraft_pipeline::FramePreparer for Gated {
        fn prepare(&self, frame: &SensorFrame) -> Option<scancraft_pipeline::PreparedFrame> {
            let (count, changed) = &*self.started;
            let mut n = count.lock().unwrap();
            *n += 1;
            changed.notify_all();
            if frame.frame_index == 0 {
                let (n, _) = changed.wait_timeout_while(n, std::time::Duration::from_secs(60), |n| *n < self.all).unwrap();
                self.saw_all.store(*n >= self.all, Ordering::SeqCst);
            }
            None
        }
    }

    /// A feed over a pool of `workers` slow preparers, woken the way the app's is, and a capture
    /// record to count arrivals in.
    fn slow_feed(ms: u64, workers: usize, window: usize) -> (FrameFeed, Arc<Mutex<Vec<(u64, std::time::Instant)>>>, (crate::capture::SharedCapture, usize)) {
        let starts = Arc::new(Mutex::new(Vec::new()));
        let (feed, capture) = feed_over(Box::new(Slow { ms, starts: Arc::clone(&starts) }), workers, window);
        (feed, starts, capture)
    }

    /// A feed over a pool of `workers` running `preparer`, woken the way the app's is, and a
    /// capture record to count arrivals in.
    fn feed_over(preparer: Box<dyn scancraft_pipeline::FramePreparer>, workers: usize, window: usize) -> (FrameFeed, (crate::capture::SharedCapture, usize)) {
        let ready = Arc::new(tokio::sync::Notify::new());
        let wake = Arc::clone(&ready);
        let pool = scancraft_pipeline::ParallelFrames::with_wakeup(preparer, workers, window, "test-feed", Some(Arc::new(move || wake.notify_one())));
        let capture = crate::capture::CaptureLog::shared();
        capture.lock().unwrap().begin(crate::capture::SessionStart {
            scan_config: &scancraft_driver::ScanConfig::default(),
            device: None,
            capabilities: None,
            settings: serde_json::json!({}),
            tracker: serde_json::json!({}),
            info: None,
            target: None,
            pass_dir: None,
            continued: false,
            seeded: false,
            live_ai: false,
            not_recorded: Some("test".into()),
        });
        (FrameFeed::new(Some(pool), Some(ready)), (capture, 0))
    }

    /// Sends `n` frames, one every `every_ms`, then ends the stream.
    fn send_paced(rt: &tokio::runtime::Runtime, n: u64, every_ms: u64) -> scancraft_driver::ScanFrames {
        let (tx, rx) = mpsc::channel(64);
        rt.spawn(async move {
            for i in 0..n {
                if tx.send(SensorFrame::new(i, i * every_ms)).await.is_err() {
                    return;
                }
                tokio::time::sleep(std::time::Duration::from_millis(every_ms)).await;
            }
        });
        rx.into()
    }

    /// Takes frames from the feed until the stream ends: the frame indices in order, the sum of
    /// `received`, and the capture record's counts.
    fn drain_feed(rt: &tokio::runtime::Runtime, feed: &mut FrameFeed, frames: &mut scancraft_driver::ScanFrames, capture: &(crate::capture::SharedCapture, usize)) -> (Vec<u64>, u64, (u64, u64)) {
        let (mut seen, mut received) = (Vec::new(), 0);
        while let Some(f) = rt.block_on(feed.next(frames, Some(capture))) {
            received += f.received;
            seen.push(f.frame.frame_index);
        }
        let counts = capture.0.lock().unwrap().record.captures[0].frames.clone();
        (seen, received, (counts.received, counts.skipped_for_newer))
    }

    #[test]
    fn a_device_frame_goes_to_an_idle_worker_while_an_earlier_frame_is_still_prepared() {
        let rt = tokio::runtime::Runtime::new().unwrap();
        // Frame 0's preparation only ends once frames 1-3 have started too (or after 60 s).
        let started = Arc::new((Mutex::new(0usize), std::sync::Condvar::new()));
        let saw_all = Arc::new(AtomicBool::new(false));
        let gated = Gated { all: 4, started: Arc::clone(&started), saw_all: Arc::clone(&saw_all) };
        let (mut feed, capture) = feed_over(Box::new(gated), 4, 6);
        let mut frames = send_paced(&rt, 4, 15);
        let begun = std::time::Instant::now();
        let first = rt.block_on(feed.next(&mut frames, Some(&capture))).expect("frame 0");
        assert_eq!(first.frame.frame_index, 0);
        let done_after = begun.elapsed();
        // Frames 1-3 arrived while frame 0 was still prepared; each must have been handed to a
        // worker then, not when frame 0 came back (the feed used to wait for frame 0 in the pool,
        // and then frame 0 waits the full 60 s and sees one start).
        let n = *started.0.lock().unwrap();
        assert!(saw_all.load(Ordering::SeqCst), "{n} started before frame 0 was back after {done_after:?}: all four must start within the first frame's time");
        assert_eq!(n, 4, "all four started within the first frame's time");
    }

    #[test]
    fn no_frame_is_skipped_while_the_workers_keep_up_and_all_arrive_in_order() {
        let rt = tokio::runtime::Runtime::new().unwrap();
        // 6 workers x 5 ms = 1200 fps of capacity against 100 fps. The window (24 frames, 240 ms of
        // arrivals) is far wider than a scheduler stall on a loaded test machine, so nothing is
        // dropped for a newer frame.
        let (mut feed, _, capture) = slow_feed(5, 6, 24);
        let mut frames = send_paced(&rt, 40, 10);
        let (seen, received, (arrived, skipped)) = drain_feed(&rt, &mut feed, &mut frames, &capture);
        assert_eq!(seen, (0..40).collect::<Vec<_>>());
        assert_eq!((arrived, skipped, received), (40, 0, 40));
    }

    #[test]
    fn frames_dropped_for_newer_ones_are_counted_once_when_the_workers_cannot_keep_up() {
        let rt = tokio::runtime::Runtime::new().unwrap();
        // One worker, 150 ms a frame, a window of two, a frame every 5 ms: most are dropped. The
        // worker is that slow because a tokio sleep on Windows lasts a whole timer tick (15.6 ms,
        // more on a loaded machine), so the frames may come about 30 ms apart; 150 ms still leaves
        // the worker far behind.
        let (mut feed, _, capture) = slow_feed(150, 1, 2);
        let mut frames = send_paced(&rt, 60, 5);
        let (seen, received, (arrived, skipped)) = drain_feed(&rt, &mut feed, &mut frames, &capture);
        assert_eq!(arrived, 60, "every arrival is counted");
        assert!(skipped > 20, "the window must have dropped frames, dropped {skipped}");
        assert_eq!(seen.len() as u64 + skipped, 60, "processed + dropped = arrived");
        assert!(seen.windows(2).all(|w| w[0] < w[1]), "in order: {seen:?}");
        assert_eq!(received, 60, "the returned frames' `received` add up to the arrivals");
        assert!(*seen.last().unwrap() >= 50, "the processed frames follow the stream to its end: {seen:?}");
    }

    #[test]
    fn frames_in_flight_when_the_device_ends_are_all_returned() {
        let rt = tokio::runtime::Runtime::new().unwrap();
        let (mut feed, _, capture) = slow_feed(60, 3, 6);
        let (tx, frames) = mpsc::channel(8);
        let mut frames = scancraft_driver::ScanFrames::from(frames);
        for i in 0..5 {
            tx.try_send(SensorFrame::new(i, i)).unwrap();
        }
        drop(tx);
        let (seen, received, (arrived, skipped)) = drain_feed(&rt, &mut feed, &mut frames, &capture);
        assert_eq!(seen, vec![0, 1, 2, 3, 4]);
        assert_eq!((arrived, skipped, received), (5, 0, 5));
    }

    #[test]
    fn the_cut_replaces_the_depth_by_basis_and_a_version_1_pass_always_tracked_on_the_cut() {
        // (basis, turntable filter) -> does the tracker see the cut instead of the whole frame?
        assert!(cut_replaces_depth(TrackBasis::Object, false));
        assert!(!cut_replaces_depth(TrackBasis::Object, true), "the turntable filter needs the whole frame");
        assert!(!cut_replaces_depth(TrackBasis::Scene, false));
        assert!(!cut_replaces_depth(TrackBasis::Scene, true));
        // What a file of version 1 recorded: the cut, also with a turntable filter, so that its
        // replay shows the tracker what the live pass showed it.
        assert!(cut_replaces_depth(TrackBasis::Legacy, false));
        assert!(cut_replaces_depth(TrackBasis::Legacy, true));
    }

    fn status(state: scancraft_slam::TrackingState, inliers: usize, x: f32) -> scancraft_slam::TrackingStatus {
        scancraft_slam::TrackingStatus {
            state,
            current_pose: Transform { translation: glam::Vec3::new(x, 0.0, 0.0), ..Default::default() },
            inliers,
            rmse_mm: 0.1,
            total_points_fused: 0,
            visibility_conflict: 0.0,
            keyframe: None,
            relocalized: false,
            pose_without_points: false,
            laser_calibrating: false,
            laser_faint: false,
            laser_progress: None,
            room_light: false,
            too_fast_to_fuse: false,
            only_flat: false,
            locating: false,
            sides_alike: false,
            pictures_unusable: false,
            out_of_range: None,
        }
    }

    #[test]
    fn a_lost_frame_drops_the_pose_history_but_not_the_fact_that_tracking_started() {
        use scancraft_slam::TrackingState::{Idle, Lost, Tracking};
        let mut h = PoseHistory::new();
        assert!(!h.started() && h.is_empty());
        // No status, or a frame that found no pose, adds nothing.
        h.observe(1, None);
        h.observe(2, Some(&status(Idle, 0, 0.0)));
        assert!(!h.started() && h.is_empty());
        h.observe(3, Some(&status(Tracking, 500, 0.0)));
        h.observe(4, Some(&status(Tracking, 500, 2.0)));
        assert!(h.started() && !h.is_empty());
        let rel = h.predict_rel(3, 4).expect("two poses give a motion");
        assert!((rel.w_axis.truncate().length() - 2.0).abs() < 1e-4, "{rel:?}");
        // A loss forgets the poses: nothing is predicted over it, and the pass still counts as started.
        h.observe(5, Some(&status(Lost, 0, 9.0)));
        assert!(h.is_empty() && h.started());
        assert!(h.predict_rel(3, 5).is_none() && h.predict_rel(4, 5).is_none());
        // Tracking again builds a new history; the old poses do not come back.
        h.observe(6, Some(&status(Tracking, 400, 10.0)));
        assert!(h.predict_rel(4, 6).is_none());
        h.observe(7, Some(&status(Tracking, 400, 11.0)));
        assert!(h.predict_rel(6, 7).is_some());
    }

    #[test]
    fn a_panicking_worker_still_ends_its_registry_entry_and_tells_the_app() {
        // A panic in a spawned task skips everything after `worker.await`: the registry entry
        // must be freed and the app told anyway, or a save waits its whole limit and the
        // interface stays "capturing" over a worker that cannot end.
        let workers = ScanWorkers::new();
        workers.begin(7);
        let (tx, mut rx) = mpsc::channel(4);
        let guard = WorkerEnded::new(Arc::clone(&workers), 7, 42, tx);
        let panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || {
            let _guard = guard;
            panic!("a worker panic");
        }));
        assert!(panicked.is_err());
        assert!(!workers.any(), "the pass still counts a running worker");
        match rx.try_recv().expect("the app is told the worker ended") {
            DeviceEvent::ScanWorkerEnded { token, pass, reason } => {
                assert_eq!((token, pass), (42, 7));
                assert_eq!(reason, WorkerEndReason::Failed);
            }
            _ => panic!("the wrong event"),
        }
    }

    // ---------------------------------------------------------------- live AI mask gating
    //
    // The scripted segmenter (`live_ai::fake`) stands in for SAM 2.1; the frames are the
    // simulator's multi-object desk scene with its calibrated colour camera. Lockstep mode
    // segments each frame before it is processed, so every frame's fate is deterministic.

    use crate::live_ai::fake::{BrokenBackend, FakeBackend, Verdict};
    use crate::live_ai::{LiveAction, LiveBackend, LivePhase};
    use scancraft_segment::Mask2D;
    use scancraft_driver::mock::{MockDevice, MockMotion};

    /// The object the fake locks onto, as fractions of the colour image.
    const OBJECT: [f32; 4] = [0.3, 0.3, 0.7, 0.7];

    struct Harness {
        rt: tokio::runtime::Runtime,
        frames: mpsc::Sender<SensorFrame>,
        updates: mpsc::Receiver<ScanUpdate>,
        live: Arc<LiveAiState>,
        tracker: SharedTracker,
        config: scancraft_driver::ScanConfig,
        motion: MockMotion,
        next: u64,
    }

    /// Feed a private recording at camera cadence through the real latest-frame
    /// channel, including previews and asynchronous fusion. No device I/O. With the rules of a new
    /// pass; `SCANCRAFT_SPEED_RULES=old` runs without the one-layer fusion and the dot fill.
    /// `SCANCRAFT_SPEED_DOTS=weak`: dark paint by the dots alone, as before the faint fringes.
    /// `SCANCRAFT_SPEED_FRAMES`: how many frames (default 240).
    #[test]
    #[ignore = "set SCANCRAFT_SPEED_PASS to a recorded Hybrid HD pass"]
    fn recorded_worker_speed() {
        use scancraft_driver_revopoint::offline;
        use std::time::{Duration, Instant};
        let pass = std::path::PathBuf::from(std::env::var_os("SCANCRAFT_SPEED_PASS").unwrap());
        let meta: serde_json::Value = serde_json::from_slice(&std::fs::read(pass.join("capture.json")).unwrap()).unwrap();
        let config: scancraft_driver::ScanConfig = serde_json::from_value(meta["scan_config"].clone()).unwrap();
        // With the colour camera's files: without them the colour frames have no camera, and a
        // Color pass runs with its colour tracking off.
        let names = ["camparam.yaml", "Prgb.bin", "Distort.bin", "LC_RT.bin"].map(String::from);
        let files = scancraft_io::capture::read_calibration(&pass.join("calibration"), &names);
        let cal = Arc::new(offline::calibration_from_files(&files).unwrap());
        let open = |name| std::io::BufReader::new(std::fs::File::open(pass.join(name)).unwrap());
        let colour_pass = config.tracking == scancraft_driver::TrackingMode::Color;
        let longest: usize = std::env::var("SCANCRAFT_SPEED_FRAMES").ok().and_then(|v| v.parse().ok()).unwrap_or(240);
        let mut clip = Vec::new();
        offline::decode_recording(&config, cal, open("raw.bin"), Some(open("raw_rgb.bin")), |frame| {
            clip.push(frame);
            clip.len() < longest
        }).unwrap();
        assert!(clip.iter().any(|f| f.color.is_some()));
        let start_ms = clip[0].timestamp_ms;
        let frames = clip.len();
        let new_rules = std::env::var("SCANCRAFT_SPEED_RULES").as_deref() != Ok("old");
        let worker = WorkerConfig {
            point_pitch_mm: config.accuracy.point_pitch_mm(),
            min_mm: meta["settings"]["min_mm"].as_f64().unwrap_or(150.) as f32,
            max_mm: meta["settings"]["max_mm"].as_f64().unwrap_or(450.) as f32,
            one_layer: new_rules && scancraft_pipeline::one_layer_default(&config),
            hybrid_dots: match std::env::var("SCANCRAFT_SPEED_DOTS").as_deref() {
                Ok("weak") => scancraft_pipeline::hybrid::DotFill::WeakFringes,
                _ => scancraft_pipeline::hybrid_dots_default(new_rules && scancraft_pipeline::one_layer_default(&config)),
            },
            wide_dots: new_rules && scancraft_pipeline::wide_dots_default(&config),
            dot_place: new_rules && scancraft_pipeline::dot_place_default(&config),
            ..worker_config()
        };
        let tracker = new_tracker(&worker);
        let rt = tokio::runtime::Runtime::new().unwrap();
        let (send, input) = scancraft_driver::latest_frames(Arc::new(Default::default()));
        let (ui, mut updates) = mpsc::channel(2);
        let live = Arc::new(LiveAiState::with_backend(Arc::new(BrokenBackend)));
        let capture = crate::capture::CaptureLog::shared();
        capture.lock().unwrap().record.captures.push(Default::default());
        scancraft_core::prof::set_enabled(true);
        let task = rt.spawn(scan_worker(input, ui, worker, config, tracker.clone(),
            Arc::new(AtomicBool::new(false)), live, Some((capture.clone(), 0)), MarkerPlan::default()));
        rt.spawn(async move { while updates.recv().await.is_some() {} });
        let start = Instant::now();
        for f in clip {
            let due = Duration::from_millis(f.timestamp_ms.saturating_sub(start_ms));
            std::thread::sleep(due.saturating_sub(start.elapsed()));
            assert!(send(f));
        }
        let stop = Instant::now();
        drop(send);
        rt.block_on(task).unwrap();
        tracker.lock().unwrap().flush();
        scancraft_core::prof::set_enabled(false);
        let mut times: Vec<_> = capture.lock().unwrap().rows.iter().map(|r| r.proc_ms).collect();
        times.sort_by(f32::total_cmp);
        assert!(!times.is_empty());
        println!("used {}, median {:.2} ms, p95 {:.2} ms", times.len(), times[times.len()/2], times[(times.len()-1)*95/100]);
        println!("input {frames}, feed {:.3}s, drain {:.3}s", stop.duration_since(start).as_secs_f64(), stop.elapsed().as_secs_f64());
        let report = scancraft_core::prof::take_report();
        for (name, calls, ms) in &report {
            println!("PROF {name} calls {calls} total {ms:.0} ms mean {:.2}", ms / *calls as f64);
        }
        let detected = report.iter().find(|r| r.0 == "color.detect").map_or(0, |r| r.1);
        assert!(!colour_pass || detected as usize * 2 >= times.len(), "a Color pass measured without its colour tracking: {detected} colour images for {} frames", times.len());
    }

    fn worker_config() -> WorkerConfig {
        WorkerConfig { min_mm: 150.0, max_mm: 420.0, point_pitch_mm: 1.0, imu_to_sensor: None, laser_metro: None, live_mask_off: None, transport: None, marker_line_pieces: false, colour_geometry_version: None, one_layer: false, hybrid_dots: Default::default(), hybrid_movement: false, wide_dots: false, dot_place: false, leave_out_still: false, still_background: false, colour_ahead: None }
    }

    #[test]
    fn unsupported_turntable_is_reported_to_the_ui_and_capture_log() {
        let config = scancraft_driver::ScanConfig {
            turntable_mode: scancraft_driver::TurntableMode::TurntableContinuous,
            ..Default::default()
        };
        let capture = crate::capture::CaptureLog::shared();
        capture.lock().unwrap().record.captures.push(Default::default());
        let rt = tokio::runtime::Runtime::new().unwrap();
        let live = Arc::new(LiveAiState::with_backend(Arc::new(BrokenBackend)));
        let (send, frames) = mpsc::channel(2);
        let (ui, mut updates) = mpsc::channel(2);
        let worker = WorkerConfig { max_mm: 450.0, ..worker_config() };
        let tracker = new_tracker(&worker);
        rt.spawn(scan_worker(
            frames, ui, worker, config.clone(), tracker, Arc::new(AtomicBool::new(false)),
            live, Some((capture.clone(), 0)), MarkerPlan::default(),
        ));
        let mut frame = SensorFrame::new(1, 66);
        frame.depth = Some(DepthMap::new(16, 16, 0.1, vec![3000; 256]).with_intrinsics(
            scancraft_core::PinholeIntrinsics { fx: 30.0, fy: 30.0, cx: 8.0, cy: 8.0 },
        ));
        let update = rt.block_on(async {
            send.send(frame).await.unwrap();
            tokio::time::timeout(std::time::Duration::from_secs(5), updates.recv()).await.unwrap().unwrap()
        });
        assert_eq!(update.turntable_state, Some(scancraft_pipeline::TurntableState::NoSupport));
        let mut last = update;
        for i in 2..=6 {
            let frame = MockDevice::scan_frame(&config, &MockMotion::default(), i);
            last = rt.block_on(async {
                send.send(frame).await.unwrap();
                tokio::time::timeout(std::time::Duration::from_secs(5), updates.recv()).await.unwrap().unwrap()
            });
            assert!(!last.auto_turntable, "late support must not discard the tracked pass");
        }
        assert_eq!(last.turntable_state, Some(scancraft_pipeline::TurntableState::Cropped));
        let capture = capture.lock().unwrap();
        let events = &capture.record.captures[0].events;
        assert_eq!(events.iter().filter(|e| e.what == crate::model::TURNTABLE_NO_SUPPORT).count(), 1);
        assert!(events.iter().any(|e| e.what == "Turntable: found support, cropping subsequent frames"));
    }

    impl Harness {
        fn new(backend: Arc<dyn LiveBackend>, enabled: bool) -> Self {
            Self::with_config(backend, enabled, scancraft_driver::ScanConfig { color_texture: true, ..Default::default() })
        }

        fn with_config(backend: Arc<dyn LiveBackend>, enabled: bool, config: scancraft_driver::ScanConfig) -> Self {
            Self::with_worker(backend, enabled, config, worker_config())
        }

        fn with_worker(backend: Arc<dyn LiveBackend>, enabled: bool, config: scancraft_driver::ScanConfig, worker: WorkerConfig) -> Self {
            let rt = tokio::runtime::Runtime::new().unwrap();
            let live = Arc::new(LiveAiState::with_backend(backend));
            live.set_lockstep(true);
            live.set_enabled(enabled);
            let tracker = new_tracker(&worker);
            let (frames, rx) = mpsc::channel(4);
            let (tx, updates) = mpsc::channel(64);
            rt.spawn(scan_worker(rx, tx, worker, config.clone(), tracker.clone(), Arc::new(AtomicBool::new(false)), live.clone(), None, MarkerPlan::default()));
            Self { rt, frames, updates, live, tracker, config, motion: MockMotion::default(), next: 1 }
        }

        /// Sends the next simulator frame and waits for its update.
        fn feed(&mut self) -> ScanUpdate {
            self.feed_with(|_| {})
        }

        /// Sends the next simulator frame, changed by `change`, and waits for its update.
        fn feed_with(&mut self, change: impl FnOnce(&mut SensorFrame)) -> ScanUpdate {
            let mut frame = MockDevice::scan_frame(&self.config, &self.motion, self.next);
            change(&mut frame);
            self.next += 1;
            self.rt.block_on(async {
                self.frames.send(frame).await.unwrap();
                tokio::time::timeout(std::time::Duration::from_secs(60), self.updates.recv()).await.expect("the worker answers").expect("the worker lives")
            })
        }

        fn fused(&self) -> usize {
            self.tracker.lock().unwrap().fused_points().len()
        }
    }

    #[test]
    fn review_auto_cannot_restart_after_stop() {
        use scancraft_driver::{TrackingMode, TurntableMode};
        let make = || {
            let config = scancraft_driver::ScanConfig { tracking: TrackingMode::Marker, turntable_mode: TurntableMode::Auto, ..Default::default() };
            let mut h = Harness::with_config(FakeBackend::new(OBJECT), false, config);
            h.config.turntable_mode = TurntableMode::TurntableContinuous;
            h.motion.table_markers = scancraft_driver::mock::MOCK_TABLE_MARKERS.len();
            h.motion.turntable_step_rad = 1.0f32.to_radians();
            h
        };
        let mut control = make();
        let boundary = (1..=45).find(|_| control.feed().auto_turntable).unwrap();
        let mut h = make();
        for _ in 1..boundary { h.feed(); }
        let before = h.fused();
        assert!(before > 0);
        h.updates.close();
        h.frames.blocking_send(MockDevice::scan_frame(&h.config, &h.motion, h.next)).unwrap();
        drop(h.frames);
        h.rt.block_on(async {
            tokio::time::timeout(std::time::Duration::from_secs(30), async {
                while Arc::strong_count(&h.tracker) > 1 { tokio::time::sleep(std::time::Duration::from_millis(10)).await; }
            }).await.unwrap();
        });
        assert!(h.tracker.lock().unwrap().fused_points().len() >= before);
    }

    #[test]
    fn auto_motion_signals_one_clean_restart_even_without_recording() {
        use scancraft_driver::{TrackingMode, TurntableMode};
        let config = scancraft_driver::ScanConfig {
            tracking: TrackingMode::Marker,
            turntable_mode: TurntableMode::Auto,
            color_texture: true,
            ..Default::default()
        };
        let mut h = Harness::with_config(FakeBackend::new(OBJECT), false, config);
        // Render a turning scene independently of the processing mode.
        h.config.turntable_mode = TurntableMode::TurntableContinuous;
        h.motion.table_markers = scancraft_driver::mock::MOCK_TABLE_MARKERS.len();
        h.motion.turntable_step_rad = 1.0f32.to_radians();
        let mut switches = 0;
        for _ in 0..45 {
            let update = h.feed();
            if update.auto_turntable {
                switches += 1;
                assert!(update.new_points.is_empty() && update.keyframes.is_empty() && update.rgb_keyframes.is_empty());
                assert_eq!(h.fused(), 0);
            }
        }
        assert_eq!(switches, 1);
        assert!(h.fused() > 0);
    }

    /// Whether a world point of this frame lies inside `OBJECT` of its colour image (with a few
    /// pixels of slack for the voxel grid).
    fn inside_object(p: &scancraft_core::Point3D, pose: &scancraft_core::Transform, cam: &scancraft_core::ColorCamera) -> bool {
        let sensor = pose.to_mat4().inverse().transform_point3(glam::Vec3::from(p.position));
        let Some(px) = cam.project_color(cam.sensor_to_color(sensor)) else { return false };
        let (w, h) = (cam.width as f32, cam.height as f32);
        let slack = 4.0;
        px.x >= OBJECT[0] * w - slack && px.x <= OBJECT[2] * w + slack && px.y >= OBJECT[1] * h - slack && px.y <= OBJECT[3] * h + slack
    }

    fn click(h: &Harness) {
        h.live.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
    }

    #[test]
    fn nothing_is_fused_before_the_first_click_and_only_the_object_afterwards() {
        let backend = FakeBackend::new(OBJECT);
        let mut h = Harness::new(backend, true);
        // Before the click: frames are previewed, nothing reaches the tracker.
        for _ in 0..3 {
            let u = h.feed();
            assert!(u.tracking.is_none(), "an unmasked frame was processed");
            assert!(u.new_points.is_empty(), "points were fused before the object was locked");
            assert!(u.color_image.is_some() && u.depth_image.is_some(), "the preview keeps going");
        }
        assert_eq!(h.fused(), 0);
        assert_eq!(h.live.hud().phase, LivePhase::NeedsClick);
        assert_eq!(h.live.hud().held_frames, 3);
        // The click: this very frame is cut to the object and fused. It is the first one the
        // tracker sees, so the world is its sensor frame, and the points of the model can be
        // checked against its colour image. (The tracker hands a frame's new points over with
        // the next update, so the model itself is read.)
        click(&h);
        let u = h.feed();
        let status = u.tracking.expect("the locked frame is processed");
        assert!(status.current_pose.translation.length() < 1e-3, "the first processed frame is the world frame");
        let frame = MockDevice::scan_frame(&h.config, &h.motion, h.next - 1);
        let cam = frame.color.unwrap().camera.unwrap();
        let model = h.tracker.lock().unwrap().fused_points();
        assert!(!model.is_empty(), "the object is fused once locked");
        let outside = model.iter().filter(|p| !inside_object(p, &status.current_pose, &cam)).count();
        assert_eq!(outside, 0, "{outside} of {} fused points lie outside the object", model.len());
        assert_eq!(h.live.hud().phase, LivePhase::Tracking);
        // Later frames keep fusing the object only.
        for _ in 0..3 {
            let u = h.feed();
            assert!(u.tracking.is_some());
        }
        assert!(h.fused() > 0);
    }

    #[test]
    fn a_pass_that_fused_a_frame_on_the_object_stays_on_it_whatever_the_choice_is_after() {
        use crate::live_ai::SceneChoice;
        // A handheld pass begins on the scene; the object is then turned by hand (the user picks
        // Object moves) and the tracker's pose follows the object, so the table and wall of the
        // first frames are off by the turn: the pass cannot go back to registering whole frames,
        // however the choice is set afterwards.
        let config = scancraft_driver::ScanConfig { color_texture: true, turntable_mode: scancraft_driver::types::TurntableMode::HandheldFreeform, ..Default::default() };
        let mut h = Harness::with_config(FakeBackend::new(OBJECT), true, config);
        h.live.set_scene_choice(SceneChoice::ScannerMoves);
        click(&h);
        let mut bases = Vec::new();
        let mut step = |h: &mut Harness, choice: SceneChoice, frames: usize| {
            h.live.set_scene_choice(choice);
            for _ in 0..frames {
                h.feed();
                bases.push((choice, h.live.hud().basis, h.live.hud().basis_auto));
            }
        };
        step(&mut h, SceneChoice::ScannerMoves, 3);
        step(&mut h, SceneChoice::ObjectMoves, 2);
        step(&mut h, SceneChoice::ScannerMoves, 2);
        step(&mut h, SceneChoice::Automatic, 2);
        use scancraft_io::live_mask::TrackBasis::{Object, Scene};
        let seen: Vec<_> = bases.iter().map(|b| b.1).collect();
        assert_eq!(seen, [Some(Scene); 3].into_iter().chain([Some(Object); 6]).collect::<Vec<_>>(), "{bases:?}");
        // The read-out says "object only" without "(automatic)": the detector no longer decides.
        assert!(bases.iter().skip(3).all(|b| !b.2), "{bases:?}");
        // The pass reports what it is on, for Continue Pass.
        assert_eq!(super::track_basis_after(Some(Scene), Object), Some(Object));
        assert_eq!(super::track_basis_after(Some(Object), Scene), Some(Object));
        assert_eq!(super::track_basis_after(None, Scene), Some(Scene));
    }

    #[test]
    fn without_the_ai_mask_the_same_frame_fuses_background_too() {
        // The control of the test above: it can only fail if the mask is what keeps the
        // background out.
        let mut h = Harness::new(FakeBackend::new(OBJECT), false);
        let u = h.feed();
        let status = u.tracking.expect("processed");
        let frame = MockDevice::scan_frame(&h.config, &h.motion, 1);
        let cam = frame.color.unwrap().camera.unwrap();
        let model = h.tracker.lock().unwrap().fused_points();
        let outside = model.iter().filter(|p| !inside_object(p, &status.current_pose, &cam)).count();
        assert!(outside > model.len() / 4, "only {outside} of {} points are background", model.len());
    }

    #[test]
    fn a_lost_object_holds_fusion_until_it_is_clicked_again() {
        let backend = FakeBackend::new(OBJECT);
        // After the lock: frames 1-2 follow, 3-4 lose the object, 5 follows with a bad IoU.
        {
            let mut s = backend.script.lock().unwrap();
            s.verdicts = vec![(3, Verdict::Lost), (4, Verdict::Lost), (5, Verdict::Track(0.2))];
        }
        let mut h = Harness::new(backend.clone(), true);
        click(&h);
        assert!(h.feed().tracking.is_some(), "the lock frame is fused");
        for n in 1..=2 {
            let u = h.feed();
            assert!(u.tracking.is_some(), "tracked frame {n} is fused");
        }
        let fused_before = h.fused();
        let keyframes_before = h.tracker.lock().unwrap().keyframes().len();
        assert!(fused_before > 0);
        for n in 3..=5 {
            let u = h.feed();
            assert!(u.new_points.is_empty(), "frame {n}: points were fused while the mask was lost");
            assert!(u.depth_image.is_some(), "the preview keeps going while held");
        }
        assert_eq!(h.fused(), fused_before, "the model changed while the mask was lost");
        assert_eq!(h.tracker.lock().unwrap().keyframes().len(), keyframes_before, "a held frame became a keyframe");
        assert_eq!(h.live.hud().phase, LivePhase::Lost);
        assert_eq!(LivePhase::Lost.message().as_deref(), Some("Object lost · show it to the camera or choose it again"));
        assert_eq!(h.live.hud().held_frames, 3);
        // Even though the AI would follow again at frame 6, the next frames stay what the AI
        // says: tracked again with a good IoU resumes fusion by itself ...
        let u = h.feed();
        assert!(u.tracking.is_some(), "the AI found the object again: fusion resumes");
        // ... and a click re-locks after a loss.
        backend.script.lock().unwrap().verdicts = vec![(1, Verdict::Lost), (2, Verdict::Lost)];
        click(&h);
        assert!(h.feed().tracking.is_some(), "re-prompting resumes at once");
        let fused_then = h.fused();
        let (a, b) = (h.feed(), h.feed());
        assert!(a.new_points.is_empty() && b.new_points.is_empty(), "lost again: nothing is fused");
        assert_eq!(h.fused(), fused_then);
        click(&h);
        let u = h.feed();
        assert!(u.tracking.is_some(), "the new click locks the object again");
        assert_eq!(h.live.hud().phase, LivePhase::Tracking);
    }

    #[test]
    fn held_frames_still_move_the_tracker_so_the_pose_chain_survives_a_doubtful_mask() {
        // The mask is doubtful (IoU 0.2) for frames 3-5 while the scanner keeps moving: nothing
        // is fused, but the tracker follows, so the next good frame continues from where the
        // scanner is instead of having to be found again.
        let backend = FakeBackend::new(OBJECT);
        backend.script.lock().unwrap().verdicts = vec![(3, Verdict::Track(0.2)), (4, Verdict::Track(0.2)), (5, Verdict::Track(0.2))];
        let mut h = Harness::new(backend, true);
        // The simulator's scanner moves quickly: an unfollowed gap of three frames is a jump.
        h.motion.orbit_step_rad *= 4.0;
        click(&h);
        let mut poses = Vec::new();
        let mut states = Vec::new();
        let mut fused = Vec::new();
        for _ in 0..9 {
            let u = h.feed();
            let status = u.tracking.expect("every frame reaches the tracker, fused or only followed");
            poses.push(status.current_pose.translation);
            states.push(status.state);
            fused.push(h.fused());
        }
        let step = |a: usize, b: usize| (poses[b] - poses[a]).length();
        // The hold: pose moves on every held frame, the model does not grow.
        for n in 4..=6 {
            assert!(step(n - 1, n) > 0.1, "the tracker did not follow held frame {n}: {poses:?}");
        }
        assert_eq!(fused[3], fused[5], "points were fused while the mask was doubtful");
        // After it: no re-location, no jump larger than the hold-time steps.
        let biggest_before = (1..=3).map(|n| step(n - 1, n)).fold(0.0f32, f32::max);
        for n in 7..9 {
            assert!(states[n] != scancraft_slam::TrackingState::Lost, "tracking lost after the hold: {states:?}");
            assert!(step(n - 1, n) < biggest_before * 3.0 + 1.0, "the pose jumped after the hold: {poses:?}");
        }
        assert!(fused[8] >= fused[5], "fusion resumes");
    }

    #[test]
    fn reset_mask_stops_fusion_until_the_next_click() {
        let mut h = Harness::new(FakeBackend::new(OBJECT), true);
        click(&h);
        assert!(h.feed().tracking.is_some());
        assert!(h.feed().tracking.is_some());
        h.live.reset();
        for _ in 0..2 {
            let u = h.feed();
            assert!(u.tracking.is_none() && u.new_points.is_empty(), "fused after Reset mask");
        }
        assert_eq!(h.live.hud().phase, LivePhase::NeedsClick);
        click(&h);
        assert!(h.feed().tracking.is_some(), "a click locks the object again");
    }

    #[test]
    fn a_background_click_is_not_a_lock_and_exclusions_refine_the_locked_object() {
        let backend = FakeBackend::new(OBJECT);
        let mut h = Harness::new(backend.clone(), true);
        // A click outside the object: SAM finds nothing there, nothing is recorded.
        h.live.act(LiveAction::Include { nx: 0.05, ny: 0.05 });
        let u = h.feed();
        assert!(u.tracking.is_none() && u.new_points.is_empty());
        assert_eq!(h.live.hud().phase, LivePhase::Lost);
        // An exclusion with nothing locked is ignored (and says so by staying held).
        h.live.act(LiveAction::Exclude { nx: 0.6, ny: 0.5 });
        assert!(h.feed().tracking.is_none());
        click(&h);
        assert!(h.feed().tracking.is_some());
        // Exclude the right half: a correction prompt with the negative point and the object's
        // middle as the positive anchor, no reset; the mask shrinks.
        let resets = backend.script.lock().unwrap().resets;
        h.live.act(LiveAction::Exclude { nx: 0.65, ny: 0.5 });
        assert!(h.feed().tracking.is_some());
        let s = backend.script.lock().unwrap();
        assert_eq!(s.resets, resets, "an exclusion must not forget the object");
        let p = s.prompts.last().unwrap();
        assert!(p.points.iter().any(|q| !q.positive), "{p:?}");
        assert!(p.points.iter().any(|q| q.positive), "the anchor keeps the object: {p:?}");
        assert!(s.object[2] < OBJECT[2] - 0.05, "the excluded half is cut away: {:?}", s.object);
    }

    #[test]
    fn a_box_locks_the_object_inside_it() {
        let mut h = Harness::new(FakeBackend::new(OBJECT), true);
        h.live.act(LiveAction::Box { nx0: 0.25, ny0: 0.25, nx1: 0.75, ny1: 0.75 });
        assert!(h.feed().tracking.is_some());
        assert_eq!(h.live.hud().phase, LivePhase::Tracking);
    }

    #[test]
    fn an_ai_that_cannot_run_holds_every_frame_and_says_why() {
        let mut h = Harness::new(Arc::new(BrokenBackend), true);
        click(&h);
        for _ in 0..3 {
            let u = h.feed();
            assert!(u.tracking.is_none() && u.new_points.is_empty(), "fused while the AI is unavailable");
        }
        match h.live.hud().phase {
            LivePhase::Unavailable(e) => assert!(e.contains("No verified SAM 2.1"), "{e}"),
            other => panic!("{other:?}"),
        }
        assert_eq!(h.fused(), 0);
        assert_eq!(h.live.lock_prompts_len(), 0, "the next pass would start with a click that chose nothing");
    }

    /// A panic inside the model: the helper thread catches it and answers like an error today —
    /// every frame is held, the card says why in plain words, and a new click tries again (the
    /// engine slot recovers from the poisoned lock and loads the model anew). Old code: the panic
    /// ended the helper thread silently, the phase stayed "Looking for the object…" and every
    /// later click was refused.
    #[test]
    fn a_panic_in_the_model_holds_every_frame_says_why_and_a_new_click_tries_again() {
        let backend = FakeBackend::new(OBJECT);
        let mut h = Harness::new(backend.clone(), true);
        click(&h);
        // The click's own model call panics.
        backend.script.lock().unwrap().panic_calls.push(0);
        for _ in 0..3 {
            let u = h.feed();
            assert!(u.tracking.is_none() && u.new_points.is_empty(), "fused while the AI had stopped");
        }
        match h.live.hud().phase {
            LivePhase::Unavailable(e) => assert!(e.contains("AI Object stopped"), "{e}"),
            other => panic!("{other:?}"),
        }
        assert_eq!(h.fused(), 0);
        // A new click tries again: the model works and frames are cut to the mask again.
        backend.script.lock().unwrap().panic_calls.clear();
        click(&h);
        let u = h.feed();
        assert!(u.tracking.is_some(), "the new click did not try again");
        assert_eq!(h.live.hud().phase, LivePhase::Tracking);
        assert!(h.fused() > 0, "nothing was fused after the AI worked again");
    }

    #[test]
    fn a_stale_mask_and_a_depth_without_calibration_are_held_not_passed_on() {
        use crate::live_ai::{mask_depth_map, MAX_MASK_LAG_FRAMES};
        let frame = MockDevice::scan_frame(&scancraft_driver::ScanConfig { color_texture: true, ..Default::default() }, &MockMotion::default(), 1);
        let cam = frame.color.as_ref().unwrap().camera.clone().unwrap();
        let mask = Mask2D { width: 640, height: 512, data: vec![255; 640 * 512] };
        let depth = frame.depth.clone().unwrap();
        assert!(mask_depth_map(&depth, &cam, &mask).is_some());
        let mut bare = depth.clone();
        bare.intrinsics = None;
        assert!(mask_depth_map(&bare, &cam, &mask).is_none(), "an uncalibrated depth cannot be cut, so it must not pass");
        // Pixels outside the colour image have no mask to judge them.
        let small = Mask2D { width: 64, height: 51, data: vec![255; 64 * 51] };
        let cut = mask_depth_map(&depth, &cam, &small).unwrap();
        let count = |d: &DepthMap| d.data.iter().filter(|v| **v != 0).count();
        assert!(count(&cut) < count(&depth));
        assert!(MAX_MASK_LAG_FRAMES > 1);
    }

    #[test]
    fn the_preview_sends_the_cameras_full_picture_only_for_the_large_view() {
        for (large, chosen) in [(false, false), (true, false), (false, true), (true, true)] {
            let live = Arc::new(LiveAiState::with_backend(FakeBackend::new(OBJECT)));
            live.set_lockstep(true);
            live.set_enabled(true);
            live.set_large_picture(large);
            if chosen {
                live.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
            }
            let rt = tokio::runtime::Runtime::new().unwrap();
            let (ptx, prx) = mpsc::channel(4);
            let (utx, mut urx) = mpsc::channel(16);
            rt.spawn(preview_worker(prx, utx, live));
            let cfg = scancraft_driver::ScanConfig { color_texture: true, ..Default::default() };
            let f = MockDevice::scan_frame(&cfg, &MockMotion::default(), 1);
            let camera = f.color.as_ref().unwrap().image.width as usize;
            assert!(camera >= 640, "{camera}");
            let shown = rt.block_on(async {
                let frame = PreviewFrame { frame_index: 1, timestamp_ms: f.timestamp_ms, ir_image: None, rgb_image: f.color.map(|c| c.image), average_distance_mm: None, distance_samples_mm: Vec::new(), imu: None };
                ptx.send(frame).await.unwrap();
                urx.recv().await.unwrap()
            });
            let colour = shown.color_image.expect("the colour picture").size[0];
            assert_eq!(colour, if large { camera } else { 320 }, "large {large}");
            assert_eq!(shown.ai_mask_overlay.is_some(), chosen);
            if let (true, Some(overlay)) = (large, shown.ai_mask_overlay) {
                assert_eq!(overlay.size[0], camera, "the green picture is as sharp");
            }
        }
    }

    #[test]
    fn the_lock_made_in_live_preview_carries_into_the_capture() {
        let backend = FakeBackend::new(OBJECT);
        let live = Arc::new(LiveAiState::with_backend(backend));
        live.set_lockstep(true);
        live.set_enabled(true);
        let rt = tokio::runtime::Runtime::new().unwrap();
        // Live Preview: the click locks, the preview shows the mask.
        let (ptx, prx) = mpsc::channel(4);
        let (utx, mut urx) = mpsc::channel(16);
        rt.spawn(preview_worker(prx, utx, live.clone()));
        let cfg = scancraft_driver::ScanConfig { color_texture: true, ..Default::default() };
        let motion = MockMotion::default();
        let preview = |i: u64| {
            let f = MockDevice::scan_frame(&cfg, &motion, i);
            PreviewFrame { frame_index: i, timestamp_ms: f.timestamp_ms, ir_image: f.ir.map(|ir| ir.left), rgb_image: f.color.map(|c| c.image), average_distance_mm: None, distance_samples_mm: Vec::new(), imu: None }
        };
        rt.block_on(async {
            ptx.send(preview(1)).await.unwrap();
            let u = urx.recv().await.unwrap();
            assert!(u.ai_mask_overlay.is_none(), "no object yet, no mask drawn");
        });
        assert_eq!(live.hud().phase, LivePhase::NeedsClick);
        live.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        rt.block_on(async {
            ptx.send(preview(2)).await.unwrap();
            let u = urx.recv().await.unwrap();
            assert!(u.ai_mask_overlay.is_some(), "the locked mask is drawn in the preview");
            assert!(u.new_points.is_empty() && u.tracking.is_none(), "a preview never fuses");
        });
        assert_eq!(live.hud().phase, LivePhase::Tracking);
        drop(ptx);
        // Capture: no new click, the first frame already follows the lock.
        let tracker = new_tracker(&worker_config());
        let (ftx, frx) = mpsc::channel(4);
        let (utx, mut urx) = mpsc::channel(16);
        rt.spawn(scan_worker(frx, utx, worker_config(), cfg.clone(), tracker.clone(), Arc::new(AtomicBool::new(false)), live.clone(), None, MarkerPlan::default()));
        let u = rt.block_on(async {
            ftx.send(MockDevice::scan_frame(&cfg, &motion, 1)).await.unwrap();
            urx.recv().await.unwrap()
        });
        assert!(u.tracking.is_some(), "the capture continues the preview's lock");
        assert!(!tracker.lock().unwrap().fused_points().is_empty());
    }

    #[test]
    fn a_pass_without_colour_frames_goes_on_unmasked_after_a_short_wait() {
        // The mask is on, but the scan sends no colour (a link that turns it off in this mode,
        // without the app having been told): the worker must not hold every frame for ever.
        // One frame a second: the wait is measured on the scanner's clock.
        let mut h = Harness::with_config(FakeBackend::new(OBJECT), true, scancraft_driver::ScanConfig { color_texture: false, ..Default::default() });
        h.motion.period_ms = 1000;
        let first = h.feed();
        assert!(first.tracking.is_none(), "the first frames wait for colour");
        assert_eq!(h.live.hud().phase, LivePhase::NoColour, "no colour view to click in: not \"click the object\"");
        let wait_frames = (MASK_STARVED_TIME.as_millis() as u64 / h.motion.period_ms) as u32 + 1;
        let mut held = 1;
        let mut tracked = 0;
        for _ in 0..wait_frames + 4 {
            if h.feed().tracking.is_some() {
                tracked += 1;
            } else if tracked == 0 {
                held += 1;
            }
        }
        assert!(held <= wait_frames, "{held} frames held");
        assert!(tracked >= 4, "only {tracked} frames tracked after the wait");
        assert!(h.fused() > 0, "the unmasked pass fuses");
        let phase = h.live.hud().phase;
        assert_eq!(phase, LivePhase::PassOff("no colour images arrive".into()));
        assert_eq!(phase.message().as_deref(), Some("AI Object is off for this pass · no colour images arrive"));
        assert!(h.live.is_enabled(), "the setting stays on for the next pass");
    }

    #[test]
    fn a_colour_stream_that_opens_after_the_depth_stream_keeps_the_mask() {
        // The POP 4 opens colour only once depth runs (over USB a second Media Foundation source):
        // the first frames of a masked pass have no colour. More of them than the old 24-frame
        // limit (about 2 s at the USB rate) must not turn the mask off for the whole pass.
        let mut h = Harness::new(FakeBackend::new(OBJECT), true);
        click(&h);
        for i in 0..30 {
            let u = h.feed_with(|f| f.color = None);
            assert!(u.tracking.is_none(), "frame {i} without colour was fused although the mask is on");
        }
        assert_eq!(h.live.hud().phase, LivePhase::NoColour);
        let mut tracked = 0;
        for _ in 0..4 {
            if h.feed().tracking.is_some() {
                tracked += 1;
            }
        }
        assert!(tracked >= 3, "only {tracked} masked frames once colour came");
        assert!(!matches!(h.live.hud().phase, LivePhase::PassOff(_)), "the mask was turned off: {:?}", h.live.hud().phase);
        assert!(h.fused() > 0);
    }

    #[test]
    fn a_colour_gap_in_the_middle_of_a_masked_pass_is_held_and_masking_goes_on() {
        // Colour worked in this pass: a later gap (a Wi-Fi or reader stall), even one far longer
        // than the start wait, holds the frames, and masking goes on when colour returns.
        let mut h = Harness::new(FakeBackend::new(OBJECT), true);
        h.motion.period_ms = 1000;
        click(&h);
        assert!(h.feed().tracking.is_some(), "the click locks");
        assert!(h.feed().tracking.is_some());
        let fused = h.fused();
        let gap = (MASK_STARVED_TIME.as_millis() as u64 / h.motion.period_ms) as u32 * 2 + MASK_STARVED_MIN_FRAMES;
        for i in 0..gap {
            let u = h.feed_with(|f| f.color = None);
            assert!(u.tracking.is_none(), "gap frame {i} was fused unmasked");
        }
        assert_eq!(h.fused(), fused, "nothing fused during the gap");
        assert_eq!(h.live.hud().phase, LivePhase::NoColour);
        let mut tracked = 0;
        for _ in 0..4 {
            if h.feed().tracking.is_some() {
                tracked += 1;
            }
        }
        assert!(tracked >= 3, "only {tracked} masked frames after the gap");
        assert!(!matches!(h.live.hud().phase, LivePhase::PassOff(_)), "{:?}", h.live.hud().phase);
    }

    #[test]
    fn a_pass_known_unmaskable_is_captured_whole_and_the_preview_lock_waits_for_the_next() {
        let backend = FakeBackend::new(OBJECT);
        let live = Arc::new(LiveAiState::with_backend(backend));
        live.set_lockstep(true);
        live.set_enabled(true);
        let rt = tokio::runtime::Runtime::new().unwrap();
        let colour = scancraft_driver::ScanConfig { color_texture: true, ..Default::default() };
        let motion = MockMotion::default();
        let run = |cfg: &scancraft_driver::ScanConfig, worker: WorkerConfig, frames: u64| {
            let tracker = new_tracker(&worker);
            let (ftx, frx) = mpsc::channel(4);
            let (utx, mut urx) = mpsc::channel(16);
            rt.spawn(scan_worker(frx, utx, worker, cfg.clone(), tracker.clone(), Arc::new(AtomicBool::new(false)), live.clone(), None, MarkerPlan::default()));
            let tracked: Vec<bool> = rt.block_on(async {
                let mut out = Vec::new();
                for i in 1..=frames {
                    ftx.send(MockDevice::scan_frame(cfg, &motion, i)).await.unwrap();
                    out.push(urx.recv().await.unwrap().tracking.is_some());
                }
                out
            });
            (tracked, tracker)
        };
        // A pass with colour locks on the object.
        live.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        let (tracked, _) = run(&colour, worker_config(), 2);
        assert!(tracked[0], "the click locks");
        // The app was told before the start that this pass has no colour (Cross Lines + Marker
        // over USB): every frame is tracked and fused from the first, and the HUD says why.
        let why = "Cross Lines + Marker over USB sends no colour";
        let off = WorkerConfig { live_mask_off: Some(why.into()), ..worker_config() };
        let (tracked, tracker) = run(&scancraft_driver::ScanConfig { color_texture: false, ..Default::default() }, off, 3);
        assert_eq!(tracked, vec![true; 3], "an unmaskable pass is captured whole");
        assert!(!tracker.lock().unwrap().fused_points().is_empty());
        assert_eq!(live.hud().phase, LivePhase::PassOff(why.into()));
        // The next pass that can use the mask follows the lock made before, without a new click.
        let (tracked, _) = run(&colour, worker_config(), 1);
        assert!(tracked[0], "the lock was kept through the unmasked pass");
        assert_eq!(live.hud().phase, LivePhase::Tracking);
    }

    #[test]
    fn a_marker_map_capture_ignores_the_live_ai_mask() {
        // Global Marker step 1 fuses no surface. With the live mask on and no object clicked the
        // gate would hold every frame; a map capture must follow the markers regardless.
        let backend = FakeBackend::new(OBJECT);
        let live = Arc::new(LiveAiState::with_backend(backend));
        live.set_lockstep(true);
        live.set_enabled(true);
        let rt = tokio::runtime::Runtime::new().unwrap();
        let cfg = scancraft_driver::ScanConfig { tracking: scancraft_driver::TrackingMode::GlobalMarker, color_texture: true, ..Default::default() };
        let motion = MockMotion::default();
        let tracker = new_tracker(&worker_config());
        let (ftx, frx) = mpsc::channel(4);
        let (utx, mut urx) = mpsc::channel(16);
        let plan = MarkerPlan { step: scancraft_pipeline::GlobalMarkerStep::CaptureMap, slot: None, ..Default::default() };
        rt.spawn(scan_worker(frx, utx, worker_config(), cfg.clone(), tracker.clone(), Arc::new(AtomicBool::new(false)), live.clone(), None, plan));
        let tracked = rt.block_on(async {
            let mut tracked = 0;
            for i in 1..=6 {
                ftx.send(MockDevice::scan_frame(&cfg, &motion, i)).await.unwrap();
                if urx.recv().await.unwrap().tracking.is_some() {
                    tracked += 1;
                }
            }
            tracked
        });
        assert!(tracked > 0, "the map capture followed the markers although the live mask had no object");
        assert!(tracker.lock().unwrap().fused_points().is_empty(), "a map capture fuses no surface");
    }

    /// Preview with a click (or none), then a capture that records into `live_mask.bin`; the
    /// events the capture recorded, as read back from the saved file.
    fn preview_then_capture_events(click_in_preview: bool, reset_before_capture: bool) -> Vec<scancraft_io::live_mask::LiveMaskEvent> {
        preview_then_capture_events_with(click_in_preview, reset_before_capture, false, 3)
    }

    /// As [`preview_then_capture_events`], with the model crashing on a follow-up call in the
    /// preview (`panic_in_preview`) and `capture_frames` frames in the capture — enough for a
    /// stale inherited lock to show in the record (it is written after 30 frames without a mask).
    fn preview_then_capture_events_with(click_in_preview: bool, reset_before_capture: bool, panic_in_preview: bool, capture_frames: u64) -> Vec<scancraft_io::live_mask::LiveMaskEvent> {
        use crate::capture::{CaptureLog, SessionStart};
        let backend = FakeBackend::new(OBJECT);
        let live = Arc::new(LiveAiState::with_backend(backend.clone()));
        live.set_lockstep(true);
        live.set_enabled(true);
        let rt = tokio::runtime::Runtime::new().unwrap();
        let (ptx, prx) = mpsc::channel(4);
        let (utx, mut urx) = mpsc::channel(16);
        rt.spawn(preview_worker(prx, utx, live.clone()));
        let cfg = scancraft_driver::ScanConfig { color_texture: true, ..Default::default() };
        let motion = MockMotion::default();
        let preview = |i: u64| {
            let f = MockDevice::scan_frame(&cfg, &motion, i);
            PreviewFrame { frame_index: i, timestamp_ms: f.timestamp_ms, ir_image: f.ir.map(|ir| ir.left), rgb_image: f.color.map(|c| c.image), average_distance_mm: None, distance_samples_mm: Vec::new(), imu: None }
        };
        rt.block_on(async {
            ptx.send(preview(1)).await.unwrap();
            urx.recv().await.unwrap();
        });
        if click_in_preview {
            live.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        }
        rt.block_on(async {
            ptx.send(preview(2)).await.unwrap();
            urx.recv().await.unwrap();
        });
        if reset_before_capture {
            live.reset();
        }
        if panic_in_preview {
            // The model crashes on the follow-up call of the lock the click made: the panic
            // forgets the lock (and, fixed, its prompts).
            backend.script.lock().unwrap().panic_next_calls(8);
            rt.block_on(async {
                ptx.send(preview(3)).await.unwrap();
                urx.recv().await.unwrap();
            });
        }
        drop(ptx);
        let capture = CaptureLog::shared();
        capture.lock().unwrap().begin(SessionStart {
            scan_config: &cfg,
            device: None,
            capabilities: None,
            settings: serde_json::json!({}),
            tracker: serde_json::json!({}),
            info: None,
            target: None,
            pass_dir: None,
            continued: false,
            seeded: false,
            live_ai: true,
            not_recorded: Some("test".into()),
        });
        let tracker = new_tracker(&worker_config());
        let (ftx, frx) = mpsc::channel(4);
        let (utx, mut urx) = mpsc::channel(16);
        rt.spawn(scan_worker(frx, utx, worker_config(), cfg.clone(), tracker, Arc::new(AtomicBool::new(false)), live, Some((capture.clone(), 0)), MarkerPlan::default()));
        rt.block_on(async {
            for i in 1..=capture_frames {
                ftx.send(MockDevice::scan_frame(&cfg, &motion, i)).await.unwrap();
                urx.recv().await.unwrap();
            }
        });
        let dir = std::env::temp_dir().join(format!("scancraft-preview-lock-{}-{click_in_preview}-{reset_before_capture}-{panic_in_preview}-{capture_frames}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        crate::capture::write(&dir, 1, &mut capture.lock().unwrap()).unwrap();
        let events = scancraft_io::live_mask::read_live_masks(&dir.join(scancraft_io::project::live_mask_path(1))).unwrap();
        let _ = std::fs::remove_dir_all(&dir);
        events
    }

    #[test]
    fn the_lock_clicked_in_live_preview_is_the_first_event_of_the_capture_record() {
        use scancraft_io::live_mask::{LiveMaskEvent, PromptKind};
        let events = preview_then_capture_events(true, false);
        // The click was made in the preview, before any capture existed: the capture's record
        // still starts with it (on the capture's first frame), so the post-scan tool can seed from it.
        match events.first() {
            Some(LiveMaskEvent::Prompt { kind: PromptKind::Include, coords, frame_index, .. }) => {
                // Placed by the capture's own first mask: a point deep inside the object (the middle
                // of the box the fake AI answers with), not the click's coordinates of the preview.
                assert!((coords[0] - 0.5).abs() < 0.1 && (coords[1] - 0.5).abs() < 0.1, "{coords:?}");
                assert_eq!(*frame_index, 1, "stamped with the capture's first frame");
            }
            other => panic!("the record starts with {other:?}"),
        }
        assert!(events.iter().any(|e| matches!(e, LiveMaskEvent::Mask { .. })), "the masks the capture used follow");
    }

    #[test]
    fn a_capture_without_a_lock_or_after_a_reset_inherits_no_prompt() {
        use scancraft_io::live_mask::LiveMaskEvent;
        for (click, reset) in [(false, false), (true, true)] {
            let events = preview_then_capture_events(click, reset);
            assert!(!events.iter().any(|e| matches!(e, LiveMaskEvent::Prompt { kind, .. } if *kind != scancraft_io::live_mask::PromptKind::Reset)), "click {click} reset {reset}: {events:?}");
        }
    }

    /// A crash in the model forgets the lock and its prompts (the second review's minor point):
    /// the next capture must not inherit the forgotten click and record it as its own — the
    /// post-scan tool seeds from these prompts. Old code (the panic arm reset the memo only): the
    /// capture inherited the stale prompts and, after 30 frames without a mask, wrote them into
    /// its record as they were made.
    #[test]
    fn a_capture_after_a_crash_inherits_no_prompt_of_the_forgotten_lock() {
        use scancraft_io::live_mask::LiveMaskEvent;
        let events = preview_then_capture_events_with(true, false, true, 40);
        assert!(
            !events.iter().any(|e| matches!(e, LiveMaskEvent::Prompt { kind, .. } if *kind != scancraft_io::live_mask::PromptKind::Reset)),
            "the forgotten click was recorded: {events:?}"
        );
        // The crash did happen: no mask came from the forgotten lock either.
        assert!(!events.iter().any(|e| matches!(e, LiveMaskEvent::Mask { .. })), "a mask came from the forgotten lock: {events:?}");
    }

    #[test]
    fn turning_the_mask_off_records_everything_again() {
        let mut h = Harness::new(FakeBackend::new(OBJECT), true);
        assert!(h.feed().tracking.is_none());
        h.live.set_enabled(false);
        assert!(h.feed().tracking.is_some(), "with the mask off the frame is fused as before");
        assert_eq!(h.live.hud().phase, LivePhase::Off);
    }

    #[test]
    fn the_async_helper_never_blocks_the_worker_and_locks_within_a_few_frames() {
        // Production mode: the AI runs beside the worker, answers arrive a frame or two late.
        let backend = FakeBackend::new(OBJECT);
        let live = Arc::new(LiveAiState::with_backend(backend));
        live.set_enabled(true);
        let rt = tokio::runtime::Runtime::new().unwrap();
        let cfg = scancraft_driver::ScanConfig { color_texture: true, ..Default::default() };
        let tracker = new_tracker(&worker_config());
        let (ftx, frx) = mpsc::channel(4);
        let (utx, mut urx) = mpsc::channel(64);
        rt.spawn(scan_worker(frx, utx, worker_config(), cfg.clone(), tracker.clone(), Arc::new(AtomicBool::new(false)), live.clone(), None, MarkerPlan::default()));
        let motion = MockMotion::default();
        live.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        let mut first_fused = None;
        for i in 1..=30u64 {
            let u = rt.block_on(async {
                ftx.send(MockDevice::scan_frame(&cfg, &motion, i)).await.unwrap();
                urx.recv().await.unwrap()
            });
            if u.tracking.is_some() && first_fused.is_none() {
                first_fused = Some(i);
            }
            if first_fused.is_none() {
                assert!(u.new_points.is_empty());
            }
            if first_fused.is_some() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(30));
        }
        assert!(first_fused.is_some(), "the lock never arrived");
    }

    #[test]
    #[ignore = "set SCANCRAFT_HISTOGRAM_PASS to a recorded Hybrid pass folder"]
    fn recorded_hybrid_distance_histogram() {
        use scancraft_driver_revopoint::offline;
        use scancraft_pipeline::DepthSource;
        let Some(pass) = std::env::var_os("SCANCRAFT_HISTOGRAM_PASS").map(std::path::PathBuf::from) else {
            eprintln!("SCANCRAFT_HISTOGRAM_PASS is unset. Running the synthetic check.");
            stereo_distance_preview_measures_outside_the_capture_window();
            return;
        };
        let record = pass.join("capture.json");
        let record = record.is_file().then(|| scancraft_io::capture::read_capture(&record).expect("capture.json"));
        let (min, max) = record.as_ref().map_or((200.0, 600.0), |record| {
            let settings = record.captures.first().map_or(&record.settings, |s| &s.settings);
            (settings["min_mm"].as_f64().unwrap_or(200.0) as f32, settings["max_mm"].as_f64().unwrap_or(600.0) as f32)
        });
        let config = scancraft_driver::ScanConfig {
            light: scancraft_driver::LightSource::HybridHd,
            tracking: scancraft_driver::TrackingMode::Color,
            ..Default::default()
        };
        let files = scancraft_io::capture::read_calibration(&pass.join("calibration"), &["camparam.yaml".into()]);
        let calibration = Arc::new(offline::calibration_from_files(&files).expect("Hybrid calibration"));
        let path = pass.join("raw.bin");
        let len = std::fs::metadata(&path).expect("raw.bin").len();
        let raw = scancraft_driver::recording::open_span(&path, 0, len).expect("recorded depth stream");
        let limit = std::env::var("SCANCRAFT_HISTOGRAM_FRAMES").ok().and_then(|n| n.parse::<usize>().ok()).unwrap_or(20).max(1);
        let mut diagnostic = scancraft_stereo::StereoDepth::new(scancraft_stereo::StereoDepthConfig::new(130.0, 1000.0));
        let mut full = scancraft_pipeline::hybrid::HybridStereoDepth::new(min, max);
        let median = |values: &mut [f32]| {
            let middle = values.len() / 2;
            (!values.is_empty()).then(|| *values.select_nth_unstable_by(middle, f32::total_cmp).1)
        };
        let mut count = 0;
        offline::decode_recording(&config, calibration, raw, None::<std::io::Empty>, |frame| {
            let started = std::time::Instant::now();
            let mut samples = range_stereo_depth(&frame, &mut diagnostic).map_or_else(Vec::new, |d| d.distance_samples_mm());
            let ms = started.elapsed().as_secs_f64() * 1000.0;
            let share = |n: usize| (!samples.is_empty()).then(|| n as f32 / samples.len() as f32);
            let near = share(samples.iter().filter(|&&z| z < min).count());
            let far = share(samples.iter().filter(|&&z| z > max).count());
            let mut full_depth = full.process(&frame).and_then(|g| g.depth).map_or_else(Vec::new, |depth| {
                depth.data.into_iter().filter(|&p| p > 0).map(|p| f32::from(p) * depth.scale_mm).collect()
            });
            println!("device {} full_valid {}", frame.timestamp_ms, full_depth.len());
            println!("frame {} valid {} median {:?} mm near {:?} far {:?} full median {:?} mm diagnostic {:.2} ms",
                frame.frame_index, samples.len(), median(&mut samples), near, far, median(&mut full_depth), ms);
            count += 1;
            count < limit
        }).expect("decode Hybrid recording");
        assert!(count > 0, "the pass had no decoded Hybrid frames");
    }

    fn stereo_sample_frame(disparity: usize) -> SensorFrame {
        use scancraft_core::{IrImages, PinholeIntrinsics, StereoRig};
        let (width, height) = (640, 160);
        let rig = Arc::new(StereoRig {
            width,
            height,
            intrinsics: PinholeIntrinsics { fx: 600.0, fy: 600.0, cx: 320.0, cy: 80.0 },
            baseline_mm: 100.0,
            disparity_offset_px: 100.0,
            calibration_set: "distance preview test".into(),
            rectification: None,
        });
        let mut rng = 38u32;
        let left = RgbImage { width, height, channels: 1, data: (0..width * height).map(|_| {
            rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
            (rng >> 24) as u8
        }).collect() };
        let mut right = left.clone();
        for (out, input) in right.data.chunks_mut(width as usize).zip(left.data.chunks(width as usize)) {
            let overlap = input.len() - disparity;
            out[..overlap].copy_from_slice(&input[disparity..]);
            out[overlap..].fill(0);
        }
        let mut frame = SensorFrame::new(0, 0);
        frame.ir = Some(IrImages { left: left.clone(), right: Some(right), rectified: true, rig: Some(rig.clone()) });
        frame
    }

    #[test]
    fn host_stereo_preparation_matches_sequential_pixels_and_cloud_order() {
        use scancraft_pipeline::DepthSource;
        let mut sources: Vec<Box<dyn DepthSource>> = vec![
            Box::new(scancraft_pipeline::hybrid::HybridStereoDepth::new(200., 450.)),
            Box::new(scancraft_pipeline::StereoMatchDepth::new(200., 450.)),
        ];
        for source in &mut sources {
            let prep = source.preparer(false).unwrap();
            // A frame that gives no depth: the pool says so, and it stays a frame without points.
            let empty = SensorFrame::new(1, 0);
            let ready = prep.prepare(&empty).expect("the outcome is handed on, not worked out again");
            assert!(source.process_prepared(&empty, ready).is_none());
            for disparity in [80, 110, 80] {
                let frame = stereo_sample_frame(disparity);
                let direct = source.process(&frame).unwrap();
                let ready = prep.prepare(&frame).unwrap();
                let pooled = source.process_prepared(&frame, ready).unwrap();
                assert_eq!(direct.depth.unwrap().data, pooled.depth.unwrap().data);
                assert_eq!(direct.cloud.len(), pooled.cloud.len());
                for (a, b) in direct.cloud.points.iter().zip(&pooled.cloud.points) {
                    assert_eq!(a.position.map(f32::to_bits), b.position.map(f32::to_bits));
                    assert_eq!(a.normal.map(f32::to_bits), b.normal.map(f32::to_bits));
                }
            }
        }
    }

    #[test]
    fn l1_like_handheld_disagreement_keeps_tracking() {
        let config = scancraft_driver::ScanConfig {
            light: scancraft_driver::LightSource::HybridHd,
            tracking: scancraft_driver::TrackingMode::Color,
            turntable_mode: scancraft_driver::TurntableMode::HandheldFreeform,
            ..Default::default()
        };
        let worker = WorkerConfig { min_mm: 200., max_mm: 600., ..worker_config() };
        let mut harness = Harness::with_worker(FakeBackend::new(OBJECT), false, config, worker);
        // Full stereo disparity gives 60000 / (14 + 100) = 526 mm.
        // Simulate an independent, misleading range map on the same frame.
        let update = harness.feed_with(|frame| {
            *frame = stereo_sample_frame(14);
            frame.depth = Some(DepthMap::new(640, 160, 1., vec![170; 640 * 160]));
        });
        assert!(!update.near_hold);
        assert!(update.tracking.is_some());
    }

    #[test]
    fn near_held_worker_frames_follow_pose_and_replay_without_fusion() {
        use scancraft_driver::mock::{encode_main_record, MOCK_CALIBRATION_FILE, MOCK_STREAM_FORMAT};
        let config = scancraft_driver::ScanConfig {
            light: scancraft_driver::LightSource::HybridHd,
            tracking: scancraft_driver::TrackingMode::Feature,
            turntable_mode: scancraft_driver::TurntableMode::TurntableContinuous,
            ..Default::default()
        };
        let capture = crate::capture::CaptureLog::shared();
        let mut cal = MockDevice::calibration();
        cal.stereo = (**stereo_sample_frame(150).ir.unwrap().rig.as_ref().unwrap()).clone();
        cal.depth_intrinsics = cal.stereo.intrinsics;
        {
            let mut log = capture.lock().unwrap();
            log.record.raw_main = Some("raw.bin".into());
            log.record.calibration = vec![MOCK_CALIBRATION_FILE.into()];
            log.calibration = vec![(MOCK_CALIBRATION_FILE.into(), serde_json::to_vec(&cal).unwrap())];
            log.record.scan_config = serde_json::to_value(&config).unwrap();
            log.record.settings = serde_json::json!({"min_mm":200., "max_mm":600.});
            log.record.captures.push(scancraft_io::capture::CaptureSegment {
                stream: serde_json::json!({"format":MOCK_STREAM_FORMAT}),
                ..Default::default()
            });
        }
        let rt = tokio::runtime::Runtime::new().unwrap();
        let (send, frames) = mpsc::channel(2);
        let (ui, mut updates) = mpsc::channel(8);
        let worker = WorkerConfig { min_mm: 200., max_mm: 600., ..worker_config() };
        let tracker = Arc::new(std::sync::Mutex::new(Tracker::with_config(crate::project::tracker_config(&config, None, true, false))));
        let task = rt.spawn(scan_worker(frames, ui, worker, config, tracker.clone(), Arc::new(AtomicBool::new(false)),
            Arc::new(LiveAiState::with_backend(Arc::new(BrokenBackend))), Some((capture.clone(), 0)), MarkerPlan::default()));
        let mut raw = Vec::new();
        // The range map sees a near obstruction, Hybrid sees a 240 mm plane.
        for (i, near) in [true, true, false, true, false].into_iter().enumerate() {
            let mut frame = stereo_sample_frame(150);
            frame.frame_index = i as u64 + 1;
            frame.timestamp_ms = frame.frame_index * 66;
            frame.depth = Some(DepthMap::new(640, 160, 1., vec![if near { 160 } else { 240 }; 640 * 160]));
            raw.extend(encode_main_record(&frame));
            send.blocking_send(frame).unwrap();
            let update = updates.blocking_recv().unwrap();
            assert_eq!(update.near_hold, near, "frame {i}, {:?}", update.turntable_state);
            // Fusion merges in the background, so a frame's points can arrive with the next
            // update (on a loaded or slower machine the unheld frame 2's points came with held
            // frame 3). Wait for this frame's merge and count its points for it.
            let late = {
                let mut t = tracker.lock().unwrap();
                t.flush();
                t.take_new_points()
            };
            if near {
                assert!(update.new_points.is_empty() && late.is_empty(), "frame {i} is held but fused {} + {} points", update.new_points.len(), late.len());
            }
        }
        drop(send);
        rt.block_on(task).unwrap();
        let folder = std::env::temp_dir().join(format!("scancraft-near-{}-{}", std::process::id(), std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos()));
        std::fs::create_dir_all(folder.join("pass-1")).unwrap();
        std::fs::write(folder.join("pass-1/raw.bin"), raw).unwrap();
        {
            let mut log = capture.lock().unwrap();
            assert_eq!(log.rows.iter().filter(|r| r.state == "near_held").count(), 3);
            assert!(log.rows[2].keyframe.is_some());
            assert!(log.rows[3].inliers > 0);
            crate::capture::write(&folder, 1, &mut log).unwrap();
        }
        let replay = crate::replay::replay_pass(&folder, 1, crate::replay::ReplayFrames::Logged).unwrap();
        assert_eq!(replay.rows.len(), 5);
        assert!(replay.rows.iter().filter(|r| r.state == "near_held").all(|r| r.new_points == 0 && r.keyframe.is_none()));
        let comparison = replay.comparison.unwrap();
        assert_eq!(comparison.state_differs, 0);
        assert!(comparison.max_translation_mm < 0.01);
        assert_eq!(replay.tracker.fused_points().len(), tracker.lock().unwrap().fused_points().len());
        std::fs::remove_dir_all(folder).unwrap();
    }

    /// Cross Lines on the dot pattern: when the capture ends, what a later one finds its place on is with
    /// the pass; with the rule off (as before it) nothing is. (The simulator draws no laser lines: a
    /// frame stored before stands for what the pass would fuse.)
    #[test]
    fn a_dot_pass_keeps_its_place_frames_when_the_capture_ends() {
        let config = scancraft_driver::ScanConfig {
            light: scancraft_driver::LightSource::CrossLines,
            tracking: scancraft_driver::TrackingMode::Feature,
            color_texture: true,
            ..Default::default()
        };
        let motion = MockMotion { paper: 1, ..Default::default() };
        let rt = tokio::runtime::Runtime::new().unwrap();
        for dot_place in [true, false] {
            let mut tracker = Tracker::new();
            tracker.register_frame(&MockDevice::scan_frame(&config, &motion, 1).depth.unwrap().to_point_cloud(150.0, 420.0));
            assert_eq!(tracker.keyframes().len(), 1);
            let tracker = Arc::new(std::sync::Mutex::new(tracker));
            let worker = WorkerConfig { wide_dots: true, dot_place, ..worker_config() };
            let (send, frames) = mpsc::channel(8);
            let (ui, mut updates) = mpsc::channel(8);
            let task = rt.spawn(scan_worker(frames, ui, worker, config.clone(), tracker.clone(), Arc::new(AtomicBool::new(false)),
                Arc::new(LiveAiState::with_backend(Arc::new(BrokenBackend))), None, MarkerPlan::default()));
            rt.spawn(async move { while updates.recv().await.is_some() {} });
            for i in 1..=6 {
                send.blocking_send(MockDevice::scan_frame(&config, &motion, i)).unwrap();
            }
            drop(send);
            rt.block_on(task).unwrap();
            assert_eq!(tracker.lock().unwrap().has_place_frames(), dot_place);
        }
    }

    #[test]
    fn hybrid_depth_view_uses_stereo_even_without_device_depth() {
        let config = scancraft_driver::ScanConfig { light: scancraft_driver::LightSource::HybridHd, ..Default::default() };
        let mut h = Harness::with_config(FakeBackend::new(OBJECT), false, config);
        let frame = stereo_sample_frame(150);
        let update = h.feed_with(|f| *f = frame);
        assert!(update.depth_image.is_some());
    }

    #[test]
    fn stereo_distance_preview_measures_outside_the_capture_window() {
        let mut stereo = scancraft_stereo::StereoDepth::new(scancraft_stereo::StereoDepthConfig::new(130.0, 1000.0));
        for (z, disparity) in [(240.0, 150usize), (600.0, 0)] {
            let frame = stereo_sample_frame(disparity);
            let samples = range_stereo_depth(&frame, &mut stereo).unwrap().distance_samples_mm();
            assert!(samples.len() > 200, "{z}: {} valid samples", samples.len());
            assert!(samples.iter().filter(|&&sample| (sample - z).abs() < 15.0).count() * 10 > samples.len() * 9,
                "{z}: the estimator should recover the out-of-window plane");
        }
    }

    #[test]
    fn depth_preview_marks_range() {
        let mut data = vec![0u16; 4];
        data[0] = 500; // 50 mm: too close
        data[1] = 2500; // in range
        data[2] = 9000; // too far
        let depth = DepthMap::new(2, 2, 0.1, data);
        let (img, mean) = depth_preview(&depth, 100.0, 400.0, 2);
        assert_eq!(img.size, [2, 2]);
        assert_eq!(mean, Some(250.0));
        assert_eq!(img.pixels[0], eframe::egui::Color32::from_rgb(236, 170, 70));
    }

    #[test]
    fn rate_window_counts_events_per_second() {
        let t0 = std::time::Instant::now();
        let mut w = RateWindow::default();
        assert_eq!(w.rate(t0), 0.0);
        // 15 frames a second for one second.
        for i in 0..=15 {
            w.tick(t0 + std::time::Duration::from_millis(i * 1000 / 15));
        }
        let r = w.rate(t0 + std::time::Duration::from_millis(1000));
        assert!((r - 15.0).abs() < 0.5, "{r}");
        // Old events fall out of the window.
        let later = t0 + std::time::Duration::from_secs(5);
        assert_eq!(w.rate(later), 0.0);
    }

    /// The preview as it was made before the grey fast path: every pixel of every cell, indexed.
    fn ir_preview_reference(img: &RgbImage, max_w: usize) -> ColorImage {
        let (w, h) = (img.width as usize, img.height as usize);
        let step = (w / max_w.max(1)).max(1);
        let (pw, ph) = (w / step, h / step);
        let mut out = Vec::new();
        for py in 0..ph {
            for px in 0..pw {
                let mut v = 0u8;
                for y in py * step..(py * step + step).min(h) {
                    for x in px * step..(px * step + step).min(w) {
                        v = v.max(img.data[y * w + x]);
                    }
                }
                out.extend_from_slice(&[v, v, v, 255]);
            }
        }
        ColorImage::from_rgba_unmultiplied([pw, ph], &out)
    }

    #[test]
    fn the_grey_ir_preview_is_the_cell_maximum_for_any_size() {
        // Sizes that are no multiple of the step (the right and bottom edge are not shown), a step
        // of 1 (image narrower than the preview), and the POP 4's 1280x1024.
        for (w, h, max_w) in [(1280u32, 1024u32, 320usize), (1283, 1027, 320), (641, 513, 320), (200, 100, 320), (1000, 7, 320), (4, 4, 1), (3, 5, 2)] {
            let mut state = 0x2545f4914f6cdd1du64;
            let data: Vec<u8> = (0..w * h)
                .map(|_| {
                    state ^= state << 13;
                    state ^= state >> 7;
                    state ^= state << 17;
                    (state >> 32) as u8
                })
                .collect();
            let img = RgbImage { width: w, height: h, channels: 1, data };
            let got = ir_preview(&img, max_w).expect("a preview");
            let want = ir_preview_reference(&img, max_w);
            assert_eq!((got.size, got.pixels), (want.size, want.pixels), "{w}x{h} at {max_w}");
        }
    }

    #[test]
    fn ir_preview_keeps_thin_lines() {
        let mut data = vec![0u8; 8 * 8];
        data[3 * 8 + 5] = 255;
        let img = RgbImage { width: 8, height: 8, channels: 1, data };
        let p = ir_preview(&img, 4).unwrap();
        assert_eq!(p.size, [4, 4]);
        assert!(p.pixels.iter().any(|c| c.r() == 255));
    }

    #[test]
    fn turntable_full_field_hd_cuts_depth_and_fuses_with_live_ai_mask() {
        let h = Harness::new(FakeBackend::new(OBJECT), true);
        let backend = FakeBackend::new(OBJECT);
        let live = Arc::new(LiveAiState::with_backend(backend));
        live.set_lockstep(true);
        live.set_enabled(true);
        let mut config = scancraft_driver::ScanConfig::default();
        config.light = scancraft_driver::LightSource::FullFieldHd;
        config.turntable_mode = scancraft_driver::TurntableMode::TurntableContinuous;
        config.color_texture = true;
        let tracker = new_tracker(&worker_config());
        let (frames, rx) = mpsc::channel(4);
        let (tx, mut updates) = mpsc::channel(64);
        h.rt.spawn(scan_worker(
            rx,
            tx,
            worker_config(),
            config.clone(),
            tracker.clone(),
            Arc::new(AtomicBool::new(false)),
            live.clone(),
            None,
            MarkerPlan::default(),
        ));
        live.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        let mut tracked_any = false;
        h.rt.block_on(async {
            for i in 1..=20u64 {
                frames.send(MockDevice::scan_frame(&config, &h.motion, i)).await.unwrap();
                let u = tokio::time::timeout(std::time::Duration::from_secs(60), updates.recv()).await.unwrap().unwrap();
                if u.tracking.is_some() {
                    tracked_any = true;
                }
            }
        });
        let hud = live.hud();
        assert_eq!(hud.phase, LivePhase::Tracking, "turntable FullFieldHd held: {hud:?}");
        assert_eq!(hud.held_frames, 0, "turntable FullFieldHd held frames: {hud:?}");
        assert!(hud.masked_frames == 20 && tracked_any, "turntable FullFieldHd did not fuse after calibration: {hud:?}");
        assert!(!tracker.lock().unwrap().fused_points().is_empty());
    }

    #[test]
    fn predict_rel_sensor_m_from_t_tracks_circular_orbit_and_interpolates_mask_pose() {
        let pivot = glam::Vec3::new(0.0, 350.0, 0.0);
        let around_pivot = |deg: f32| -> Transform {
            let rot = glam::Quat::from_rotation_z(deg.to_radians());
            let translation = pivot - rot * pivot;
            Transform::from_rotation_translation(rot, translation)
        };
        let mut history = VecDeque::new();
        push_pose_history(&mut history, 10, around_pivot(0.0));
        push_pose_history(&mut history, 11, around_pivot(5.0));
        // Even with frame 13 missing from history, predict at frame 13 relative to frame 11:
        // expected pose at frame 13 is +10° relative to frame 11 (2 steps of +5°).
        let mat = predict_rel_sensor_m_from_t(&history, 10, 12).expect("warp pose");
        // Check a point at the pivot stays fixed under p_sensor_m = M * p_sensor_t?
        // At frame 10 -> 12 (10 deg orbit), p_sensor_10(pivot) == p_sensor_12(pivot) == pivot!
        let p_in_10 = mat.transform_point3(pivot);
        assert!((p_in_10 - pivot).length() < 1e-3, "pivot moved under circular warp: {p_in_10:?}");
        // Bracket interpolation when `mask_dev = 11` lies between 10 and 12:
        let mut sparse = VecDeque::new();
        push_pose_history(&mut sparse, 10, around_pivot(0.0));
        push_pose_history(&mut sparse, 12, around_pivot(10.0));
        let mat_interp = predict_rel_sensor_m_from_t(&sparse, 11, 12).expect("interpolated warp");
        let origin_in_11 = mat_interp.transform_point3(glam::Vec3::ZERO);
        let expected_in_11 = around_pivot(5.0).inverse().transform_point3(around_pivot(10.0).transform_point3(glam::Vec3::ZERO));
        assert!((origin_in_11 - expected_in_11).length() < 1.5, "{origin_in_11:?} vs {expected_in_11:?}");
    }
}
