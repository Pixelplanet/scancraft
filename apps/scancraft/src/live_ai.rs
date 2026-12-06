//! Live SAM 2.1 object masking during Live Preview and capture (Scan -> AI Mask).
//!
//! The guarantee of this module: **while AI masking is on, no depth frame reaches the tracker
//! (and so the pass) unless it was cut to the locked object.** Before the first click, while the
//! object is lost, while the mask is stale or the AI cannot run, the frame is held: the preview
//! keeps going and nothing is fused. The decision is [`LiveAiRunner::gate`]; the worker only
//! obeys it.
//!
//! The segmenter sits behind [`LiveBackend`] / [`LiveSession`], so the whole path runs in tests
//! with a scripted fake and no GPU or models. The AI itself runs on a helper thread (a frame
//! takes 100 ms or more on an iGPU); the worker never waits for it, except in lockstep mode
//! (tests), where each frame is segmented before it is processed.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use eframe::egui::ColorImage;
use scancraft_core::{ColorFrame, DepthMap, RgbImage};
use scancraft_io::capture::{LiveAiHeldReasons, LiveAiSummary};
use scancraft_segment::{FrameMask, FramePrompt, FrameTimings, Mask2D, PostprocessConfig, Sam2VideoSegmenter};

use crate::ai_pack::{LiveEngineMeta, SharedAiEngine};
use crate::ai_segment::build_overlay_image;

/// A mask computed for a frame this many frames (or more) older than the one it would cut is
/// not trusted: the AI fell behind, so the frame is held until it catches up.
pub const MAX_MASK_LAG_FRAMES: u64 = 12;

/// What the user told the live mask, in image fractions (0..1, left/top first).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LiveAction {
    /// Lock onto the object under this point (left click).
    Include { nx: f32, ny: f32 },
    /// This point is background (Shift / right click). Needs a locked object.
    Exclude { nx: f32, ny: f32 },
    /// Lock onto the object inside this box (drag).
    Box { nx0: f32, ny0: f32, nx1: f32, ny1: f32 },
}

impl LiveAction {
    fn clamped(self) -> Self {
        let c = |v: f32| if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.0 };
        match self {
            Self::Include { nx, ny } => Self::Include { nx: c(nx), ny: c(ny) },
            Self::Exclude { nx, ny } => Self::Exclude { nx: c(nx), ny: c(ny) },
            Self::Box { nx0, ny0, nx1, ny1 } => {
                Self::Box { nx0: c(nx0).min(c(nx1)), ny0: c(ny0).min(c(ny1)), nx1: c(nx0).max(c(nx1)), ny1: c(ny0).max(c(ny1)) }
            }
        }
    }
}

/// One SAM 2.1 video session (what the live path needs from the segmenter).
pub trait LiveSession {
    /// Forgets the object and the memory of earlier frames.
    fn reset(&mut self);
    /// Segments `rgb` from a prompt (a first lock or a correction).
    fn add_prompt(&mut self, frame_index: u64, rgb: &RgbImage, prompt: &FramePrompt) -> Result<FrameMask, String>;
    /// Follows the locked object into `rgb`.
    fn propagate(&mut self, frame_index: u64, rgb: &RgbImage) -> Result<FrameMask, String>;
}

impl LiveSession for Sam2VideoSegmenter {
    fn reset(&mut self) {
        Sam2VideoSegmenter::reset(self);
    }
    fn add_prompt(&mut self, frame_index: u64, rgb: &RgbImage, prompt: &FramePrompt) -> Result<FrameMask, String> {
        Sam2VideoSegmenter::add_prompt(self, frame_index, rgb, prompt).map_err(|e| format!("Live AI prompt: {e}"))
    }
    fn propagate(&mut self, frame_index: u64, rgb: &RgbImage) -> Result<FrameMask, String> {
        Sam2VideoSegmenter::propagate(self, frame_index, rgb).map_err(|e| format!("Live AI propagate: {e}"))
    }
}

/// Metadata passed by a [`LiveBackend`] alongside the active session.
#[derive(Clone, Debug, Default)]
pub struct LiveBackendMeta {
    pub variant: String,
    pub provider: String,
    pub summary: String,
    pub load_ms: Option<f32>,
}

impl From<&LiveEngineMeta> for LiveBackendMeta {
    fn from(m: &LiveEngineMeta) -> Self {
        Self {
            variant: m.variant.clone(),
            provider: m.provider.clone(),
            summary: m.summary.clone(),
            load_ms: m.load_ms,
        }
    }
}

/// Where the live session comes from (the app's loaded SAM 2.1 engine, or a fake in tests).
pub trait LiveBackend: Send + Sync {
    /// Runs `op` with the session and backend metadata; an error when the
    /// session cannot be had (models missing, runtime failed to load).
    fn with_session(&self, op: &mut dyn FnMut(&mut dyn LiveSession, &LiveBackendMeta)) -> Result<(), String>;
}

impl LiveBackend for SharedAiEngine {
    fn with_session(&self, op: &mut dyn FnMut(&mut dyn LiveSession, &LiveBackendMeta)) -> Result<(), String> {
        self.with_live_segmenter_meta(|seg, meta| {
            op(seg, &LiveBackendMeta::from(meta));
            Ok(())
        })
    }
}

/// What the live mask is doing, for the panel, the pill and the camera view.
#[derive(Clone, Debug, PartialEq)]
pub enum LivePhase {
    /// Live AI masking is off.
    Off,
    /// On, no object locked yet: nothing is fused.
    NeedsClick,
    /// A click or box was sent; the first mask is on its way.
    Locking,
    /// The mask follows the object; frames are cut to it.
    Tracking,
    /// The AI lost the object or is unsure (IoU below the limit): nothing is fused.
    Lost,
    /// The newest mask is too old for this frame.
    Lagging,
    /// The frame has no colour image or calibration to place the mask on.
    NoColour,
    /// The mode delivers no on-device depth to cut.
    NoDepth,
    /// The AI cannot run (models or runtime missing, a failed frame).
    Unavailable(String),
}

impl LivePhase {
    /// Whether frames are cut to a mask and fused.
    pub fn is_recording(&self) -> bool {
        matches!(self, Self::Tracking)
    }

    /// The line for the status pill and the camera view (`None` when all is well or off).
    pub fn message(&self) -> Option<String> {
        Some(match self {
            Self::Off | Self::Tracking => return None,
            Self::NeedsClick => "Click the object in the colour view to start".to_string(),
            Self::Locking => "Locking onto the object…".to_string(),
            Self::Lost => "Mask lost · click the object again".to_string(),
            Self::Lagging => "Waiting for the live AI mask · nothing is captured".to_string(),
            Self::NoColour => "No colour image for the live AI mask · nothing is captured".to_string(),
            Self::NoDepth => "Live AI mask needs the scanner's own depth in this mode · nothing is captured".to_string(),
            Self::Unavailable(e) => format!("Live AI mask unavailable · nothing is captured ({e})"),
        })
    }
}

/// What the UI shows about the live mask (written by the worker, read by the interface).
#[derive(Clone, Debug, PartialEq)]
pub struct LiveHud {
    pub phase: LivePhase,
    pub iou: Option<f32>,
    pub provider: Option<String>,
    /// Frames of this session held back from fusion.
    pub held_frames: u64,
    /// Frames of this session cut to the mask and processed.
    pub masked_frames: u64,
}

impl Default for LiveHud {
    fn default() -> Self {
        Self { phase: LivePhase::Off, iou: None, provider: None, held_frames: 0, masked_frames: 0 }
    }
}

#[derive(Default)]
struct Pending {
    actions: Vec<LiveAction>,
    reset: bool,
}

impl Pending {
    /// Whether the queue holds a new lock (a click or a box).
    fn has_lock(&self) -> bool {
        self.actions.iter().any(|a| matches!(a, LiveAction::Include { .. } | LiveAction::Box { .. }))
    }

    /// Puts back what a busy helper could not take. A lock asked for since then replaces what is
    /// put back (a new object, not a second point on the first), so only the newest survives.
    fn requeue(&mut self, actions: Vec<LiveAction>, reset: bool) {
        self.reset |= reset;
        if !self.has_lock() {
            self.actions.splice(0..0, actions);
        }
    }
}

/// What the helper remembers across frames, and across the move from Live Preview to capture.
#[derive(Default)]
struct Memo {
    locked: bool,
    /// A foreground pixel near the middle of the newest mask (image fractions): the positive
    /// point of an exclusion, which SAM needs next to its negative one.
    anchor: Option<(f32, f32)>,
    /// The newest frame index the segmenter has seen (it wants rising ones).
    last_index: Option<u64>,
}

/// Shared control state of the live mask: what the user asked, what the AI reported.
pub struct LiveAiState {
    pub enabled: AtomicBool,
    backend: Arc<dyn LiveBackend>,
    pending: Mutex<Pending>,
    memo: Mutex<Memo>,
    hud: Mutex<LiveHud>,
    /// Segment each frame before it is processed (deterministic, for tests).
    lockstep: AtomicBool,
    /// First frame index the next stream may use (the segmenter wants rising indices).
    index_floor: AtomicU64,
}

impl LiveAiState {
    pub fn new(engine: Arc<SharedAiEngine>) -> Self {
        Self::with_backend(engine)
    }

    pub fn with_backend(backend: Arc<dyn LiveBackend>) -> Self {
        Self {
            enabled: AtomicBool::new(false),
            backend,
            pending: Mutex::new(Pending::default()),
            memo: Mutex::new(Memo::default()),
            hud: Mutex::new(LiveHud::default()),
            lockstep: AtomicBool::new(false),
            index_floor: AtomicU64::new(0),
        }
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled.load(Ordering::Relaxed)
    }

    pub fn set_enabled(&self, on: bool) {
        let prev = self.enabled.swap(on, Ordering::SeqCst);
        if !on || !prev {
            self.reset();
        }
        if !on {
            *lock(&self.hud) = LiveHud::default();
        }
    }

    /// Queues a click or box for the next colour frame.
    pub fn act(&self, action: LiveAction) {
        let action = action.clamped();
        let mut p = lock(&self.pending);
        // A click or box names a new object and replaces whatever was queued before it (two
        // clicks on different objects must not become one prompt that locks both).
        if matches!(action, LiveAction::Include { .. } | LiveAction::Box { .. }) {
            p.actions.clear();
        }
        p.actions.push(action);
    }

    /// Forgets the locked object: nothing is fused until the next click.
    pub fn reset(&self) {
        let mut p = lock(&self.pending);
        p.actions.clear();
        p.reset = true;
    }

    /// The newest report of the worker.
    pub fn hud(&self) -> LiveHud {
        lock(&self.hud).clone()
    }

    /// Tests: publishes a phase as a running worker would.
    #[cfg(test)]
    pub fn publish_for_test(&self, phase: LivePhase) {
        self.set_hud(|h| h.phase = phase);
    }

    #[cfg(test)]
    pub fn set_lockstep(&self, on: bool) {
        self.lockstep.store(on, Ordering::SeqCst);
    }

    fn set_hud(&self, f: impl FnOnce(&mut LiveHud)) {
        f(&mut lock(&self.hud));
    }
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

struct Job {
    /// Rising across streams.
    index: u64,
    /// The device's own index (for the lag check).
    device_index: u64,
    rgb: RgbImage,
    actions: Vec<LiveAction>,
    reset: bool,
    /// Which lock this frame belongs to: an answer of an older one is dropped.
    epoch: u64,
}

/// A segmentation result for one frame.
pub struct LiveMaskOutput {
    pub device_index: u64,
    pub mask: Arc<Mask2D>,
    pub tracking: bool,
    pub iou: f32,
    pub provider: String,
    pub variant: String,
    pub provider_name: String,
    pub engine_load_ms: Option<f32>,
    pub timings: FrameTimings,
    pub anchor_ms: f32,
    pub overlay_ms: f32,
    pub overlay: ColorImage,
}

enum Reply {
    Mask(LiveMaskOutput),
    /// Nothing locked and nothing asked: no mask to report.
    Idle,
    Failed(String),
}

/// Runs one job on the session: reset, a fresh lock from clicks / box, an exclusion on the locked
/// object, or the next frame of the lock.
fn run_job(seg: &mut dyn LiveSession, meta: &LiveBackendMeta, job: &Job, memo: &Mutex<Memo>) -> Reply {
    // The Live Preview's helper can still be busy when the capture's first frame arrives, and
    // both share one session: a plain follow-up of an older frame must not run after a newer
    // one (SAM's memory wants rising indices). Requests with a prompt or a reset restart it.
    if !job.reset && job.actions.is_empty() && lock(memo).last_index.is_some_and(|last| job.index < last) {
        return Reply::Idle;
    }
    if job.reset {
        seg.reset();
        *lock(memo) = Memo::default();
    }
    let (w, h) = (job.rgb.width.saturating_sub(1) as f32, job.rgb.height.saturating_sub(1) as f32);
    let px = |nx: f32, ny: f32| (nx * w, ny * h);
    let fresh = job.actions.iter().any(|a| matches!(a, LiveAction::Include { .. } | LiveAction::Box { .. }));
    let (locked, anchor) = {
        let m = lock(memo);
        (m.locked, m.anchor)
    };
    let mut prompt = FramePrompt::default();
    for a in &job.actions {
        match *a {
            LiveAction::Include { nx, ny } if fresh => {
                let (x, y) = px(nx, ny);
                prompt = prompt.with_point(x, y, true);
            }
            LiveAction::Box { nx0, ny0, nx1, ny1 } => {
                let (x0, y0) = px(nx0, ny0);
                let (x1, y1) = px(nx1, ny1);
                prompt = prompt.with_box(x0, y0, x1, y1);
            }
            LiveAction::Exclude { nx, ny } if fresh || locked => {
                let (x, y) = px(nx, ny);
                prompt = prompt.with_point(x, y, false);
            }
            _ => {}
        }
    }
    let result = if fresh {
        // A new object: forget the old one and the old memory.
        seg.reset();
        *lock(memo) = Memo::default();
        seg.add_prompt(job.index, &job.rgb, &prompt)
    } else if !prompt.is_empty() {
        // Exclusions on the locked object: the middle of the current mask stays positive.
        if let Some((ax, ay)) = anchor {
            let (x, y) = px(ax, ay);
            prompt = prompt.with_point(x, y, true);
        }
        seg.add_prompt(job.index, &job.rgb, &prompt)
    } else if locked {
        seg.propagate(job.index, &job.rgb)
    } else {
        return Reply::Idle;
    };
    match result {
        Ok(fm) => {
            let mask = Arc::new(fm.mask);
            let t_anchor = Instant::now();
            let anchor = mask_anchor(&mask);
            let anchor_ms = t_anchor.elapsed().as_secs_f32() * 1000.0;
            {
                let mut m = lock(memo);
                m.locked = true;
                m.anchor = anchor;
                m.last_index = Some(job.index);
            }
            let t_overlay = Instant::now();
            let overlay = build_overlay_image(&job.rgb, &mask, &[]);
            let overlay_ms = t_overlay.elapsed().as_secs_f32() * 1000.0;
            let ft = &fm.timings;
            log::debug!(
                "live_ai frame={} idx={} sam={:.2}ms (pre={:.2} vis={:.2} mem_attn={:.2} dec={:.2} mem_enc={:.2} post={:.2}) anchor={:.2}ms overlay={:.2}ms iou={:.3} tracked={}",
                job.device_index,
                job.index,
                ft.total_ms,
                ft.preprocess_ms,
                ft.vision_encoder_ms,
                ft.memory_attention_ms,
                ft.mask_decoder_ms,
                ft.memory_encoder_ms,
                ft.postprocess_ms,
                anchor_ms,
                overlay_ms,
                fm.iou_score,
                !fm.status.is_lost()
            );
            Reply::Mask(LiveMaskOutput {
                device_index: job.device_index,
                tracking: !fm.status.is_lost(),
                iou: fm.iou_score,
                provider: meta.summary.clone(),
                variant: meta.variant.clone(),
                provider_name: meta.provider.clone(),
                engine_load_ms: meta.load_ms,
                timings: fm.timings,
                anchor_ms,
                overlay_ms,
                overlay,
                mask,
            })
        }
        Err(e) => Reply::Failed(e),
    }
}

/// A foreground pixel nearest the centroid of the mask, as image fractions.
fn mask_anchor(mask: &Mask2D) -> Option<(f32, f32)> {
    let (w, h) = (mask.width as usize, mask.height as usize);
    let (mut sx, mut sy, mut n) = (0.0f64, 0.0f64, 0u64);
    for y in 0..h {
        for x in 0..w {
            if mask.data[y * w + x] > 127 {
                sx += x as f64;
                sy += y as f64;
                n += 1;
            }
        }
    }
    if n == 0 {
        return None;
    }
    let (cx, cy) = (sx / n as f64, sy / n as f64);
    let mut best: Option<(f64, usize, usize)> = None;
    for y in 0..h {
        for x in 0..w {
            if mask.data[y * w + x] > 127 {
                let d = (x as f64 - cx).powi(2) + (y as f64 - cy).powi(2);
                if best.is_none_or(|b| d < b.0) {
                    best = Some((d, x, y));
                }
            }
        }
    }
    let (_, x, y) = best?;
    Some((x as f32 / (w.saturating_sub(1)).max(1) as f32, y as f32 / (h.saturating_sub(1)).max(1) as f32))
}

/// What the gate decided for one frame.
pub enum Gate {
    /// The depth, cut to the object: process and fuse it.
    Masked(DepthMap),
    /// Nothing may be fused from this frame, but the tracker may follow the scanner's motion with
    /// it: the object was locked before and its (old or doubtful) mask still cuts the depth to
    /// the object's neighbourhood. Used for a lost or lagging mask, so the pose chain does not
    /// break while the user waits for the lock to come back.
    TrackOnly(DepthMap),
    /// Nothing may be fused from this frame and the tracker does not see it.
    Hold,
}

#[derive(Default)]
struct LiveStats {
    engine_load_ms: Option<f32>,
    variant: Option<String>,
    provider: Option<String>,
    frames_segmented: u64,
    frames_skipped_busy: u64,
    sam_sum_ms: f64,
    sam_preprocess_sum_ms: f64,
    sam_vision_sum_ms: f64,
    sam_memory_attn_sum_ms: f64,
    sam_decoder_sum_ms: f64,
    sam_memory_enc_sum_ms: f64,
    sam_postprocess_sum_ms: f64,
    clone_sum_ms: f64,
    clone_count: u64,
    anchor_sum_ms: f64,
    overlay_sum_ms: f64,
    mask_depth_sum_ms: f64,
    mask_depth_count: u64,
    mask_age_sum: u64,
    mask_age_count: u64,
    mask_age_max: u64,
    held_by_reason: LiveAiHeldReasons,
}

impl LiveStats {
    fn to_summary(&self) -> LiveAiSummary {
        let seg_div = self.frames_segmented.max(1) as f64;
        let mean_seg = |sum: f64| if self.frames_segmented > 0 { (sum / seg_div) as f32 } else { 0.0 };
        LiveAiSummary {
            engine_load_ms: self.engine_load_ms,
            variant: self.variant.clone(),
            provider: self.provider.clone(),
            frames_segmented: self.frames_segmented,
            frames_skipped_busy: self.frames_skipped_busy,
            sam_mean_ms: mean_seg(self.sam_sum_ms),
            sam_preprocess_mean_ms: mean_seg(self.sam_preprocess_sum_ms),
            sam_vision_mean_ms: mean_seg(self.sam_vision_sum_ms),
            sam_memory_attn_mean_ms: mean_seg(self.sam_memory_attn_sum_ms),
            sam_decoder_mean_ms: mean_seg(self.sam_decoder_sum_ms),
            sam_memory_enc_mean_ms: mean_seg(self.sam_memory_enc_sum_ms),
            sam_postprocess_mean_ms: mean_seg(self.sam_postprocess_sum_ms),
            clone_mean_ms: if self.clone_count > 0 { (self.clone_sum_ms / self.clone_count as f64) as f32 } else { 0.0 },
            anchor_mean_ms: mean_seg(self.anchor_sum_ms),
            overlay_mean_ms: mean_seg(self.overlay_sum_ms),
            mask_depth_mean_ms: if self.mask_depth_count > 0 { (self.mask_depth_sum_ms / self.mask_depth_count as f64) as f32 } else { 0.0 },
            mask_age_mean_frames: if self.mask_age_count > 0 { self.mask_age_sum as f32 / self.mask_age_count as f32 } else { 0.0 },
            mask_age_max_frames: self.mask_age_max,
            held_by_reason: self.held_by_reason.clone(),
        }
    }
}

/// The live mask of one stream (a Live Preview or a capture): feeds frames to the AI helper,
/// keeps its newest answer, decides what may be fused.
pub struct LiveAiRunner {
    state: Arc<LiveAiState>,
    jobs: SyncSender<Job>,
    replies: Receiver<(u64, Reply)>,
    epoch: u64,
    latest: Option<Result<LiveMaskOutput, String>>,
    pending_prompt: bool,
    first_index: Option<u64>,
    index_offset: u64,
    min_iou: f32,
    held: u64,
    masked: u64,
    stats: LiveStats,
}

impl LiveAiRunner {
    pub fn new(state: Arc<LiveAiState>) -> Self {
        let lockstep = state.lockstep.load(Ordering::SeqCst);
        let (jobs, job_rx) = std::sync::mpsc::sync_channel::<Job>(1);
        let (reply_tx, replies) = std::sync::mpsc::sync_channel::<(u64, Reply)>(1);
        let helper_state = Arc::clone(&state);
        std::thread::spawn(move || {
            while let Ok(job) = job_rx.recv() {
                let mut reply = None;
                let backend = Arc::clone(&helper_state.backend);
                let session = backend.with_session(&mut |seg, meta| {
                    reply = Some(run_job(seg, meta, &job, &helper_state.memo));
                });
                let reply = match (session, reply) {
                    (Ok(()), Some(r)) => r,
                    (Err(e), _) => Reply::Failed(e),
                    (Ok(()), None) => Reply::Failed("Live AI session gave no result".to_string()),
                };
                // A reply the worker has not taken yet is dropped; the next frame brings a newer one.
                let reply = (job.epoch, reply);
                let sent = if lockstep { reply_tx.send(reply).map_err(|_| ()) } else { reply_tx.try_send(reply).map_err(|_| ()) };
                if sent.is_err() && lockstep {
                    break;
                }
            }
        });
        Self {
            state,
            jobs,
            replies,
            epoch: 0,
            latest: None,
            pending_prompt: false,
            first_index: None,
            index_offset: 0,
            min_iou: PostprocessConfig::default().min_iou,
            held: 0,
            masked: 0,
            stats: LiveStats::default(),
        }
    }

    fn map_index(&mut self, device_index: u64) -> u64 {
        let first = *self.first_index.get_or_insert_with(|| {
            self.index_offset = self.state.index_floor.load(Ordering::SeqCst);
            device_index
        });
        let mapped = self.index_offset + device_index.saturating_sub(first);
        self.state.index_floor.fetch_max(mapped + 1, Ordering::SeqCst);
        mapped
    }

    fn take_reply(&mut self, epoch: u64, reply: Reply) {
        if let Reply::Mask(out) = &reply {
            if self.stats.engine_load_ms.is_none() && out.engine_load_ms.is_some() {
                self.stats.engine_load_ms = out.engine_load_ms;
            }
            if !out.variant.is_empty() {
                self.stats.variant = Some(out.variant.clone());
            }
            if !out.provider_name.is_empty() {
                self.stats.provider = Some(out.provider_name.clone());
            }
            self.stats.frames_segmented += 1;
            self.stats.sam_sum_ms += out.timings.total_ms as f64;
            self.stats.sam_preprocess_sum_ms += out.timings.preprocess_ms as f64;
            self.stats.sam_vision_sum_ms += out.timings.vision_encoder_ms as f64;
            self.stats.sam_memory_attn_sum_ms += out.timings.memory_attention_ms as f64;
            self.stats.sam_decoder_sum_ms += out.timings.mask_decoder_ms as f64;
            self.stats.sam_memory_enc_sum_ms += out.timings.memory_encoder_ms as f64;
            self.stats.sam_postprocess_sum_ms += out.timings.postprocess_ms as f64;
            self.stats.anchor_sum_ms += out.anchor_ms as f64;
            self.stats.overlay_sum_ms += out.overlay_ms as f64;
        }
        if epoch != self.epoch {
            return;
        }
        match reply {
            Reply::Mask(out) => {
                self.pending_prompt = false;
                self.latest = Some(Ok(out));
            }
            Reply::Failed(e) => {
                self.pending_prompt = false;
                self.latest = Some(Err(e));
            }
            Reply::Idle => {}
        }
    }

    /// Hands the AI this frame's colour image with whatever the user asked since the last one,
    /// and takes its newest answer. Call once per frame, before [`Self::gate`].
    pub fn step(&mut self, device_index: u64, rgb: Option<&RgbImage>) {
        if !self.state.is_enabled() {
            self.latest = None;
            self.pending_prompt = false;
            return;
        }
        let lockstep = self.state.lockstep.load(Ordering::SeqCst);
        while let Ok((epoch, reply)) = self.replies.try_recv() {
            self.take_reply(epoch, reply);
        }
        let (actions, reset) = {
            let mut p = lock(&self.state.pending);
            (std::mem::take(&mut p.actions), std::mem::take(&mut p.reset))
        };
        if reset {
            self.epoch += 1;
            self.latest = None;
            self.pending_prompt = false;
        }
        let Some(rgb) = rgb else {
            // No colour image this frame: the request waits for the next one.
            if !actions.is_empty() || reset {
                lock(&self.state.pending).requeue(actions, reset);
            }
            return;
        };
        let wants_prompt = actions.iter().any(|a| matches!(a, LiveAction::Include { .. } | LiveAction::Box { .. }));
        if wants_prompt {
            // A new lock: the old object's masks are no longer valid for the frames to come.
            self.epoch += 1;
        }
        let t_clone = Instant::now();
        let rgb_cloned = rgb.clone();
        let clone_ms = t_clone.elapsed().as_secs_f32() * 1000.0;
        self.stats.clone_sum_ms += clone_ms as f64;
        self.stats.clone_count += 1;
        let job = Job { index: self.map_index(device_index), device_index, rgb: rgb_cloned, actions, reset, epoch: self.epoch };
        let sent = if lockstep {
            self.jobs.send(job).map_err(|_| None)
        } else {
            self.jobs.try_send(job).map_err(|e| match e {
                TrySendError::Full(job) => Some(job),
                TrySendError::Disconnected(_) => None,
            })
        };
        match sent {
            Ok(()) => {
                if wants_prompt {
                    self.latest = None;
                    self.pending_prompt = true;
                }
                if lockstep {
                    if let Ok((epoch, reply)) = self.replies.recv_timeout(Duration::from_secs(10)) {
                        self.take_reply(epoch, reply);
                    }
                }
            }
            // The AI is still busy with the last frame: the request is not lost, it goes with
            // the next one.
            Err(Some(job)) => {
                self.stats.frames_skipped_busy += 1;
                if wants_prompt {
                    self.epoch -= 1;
                }
                if !job.actions.is_empty() || job.reset {
                    lock(&self.state.pending).requeue(job.actions, job.reset);
                }
            }
            Err(None) => {}
        }
    }

    /// The newest mask (for the camera view).
    pub fn latest(&self) -> Option<&LiveMaskOutput> {
        self.latest.as_ref().and_then(|r| r.as_ref().ok())
    }

    /// Why a frame may not be fused, or `None` when its mask is good.
    fn hold_reason(&self, frame_index: u64) -> Option<LivePhase> {
        match self.latest.as_ref() {
            None if self.pending_prompt => Some(LivePhase::Locking),
            None => Some(LivePhase::NeedsClick),
            Some(Err(e)) => Some(LivePhase::Unavailable(e.clone())),
            Some(Ok(ai)) if !ai.tracking || ai.iou < self.min_iou => Some(LivePhase::Lost),
            Some(Ok(ai)) if frame_index.saturating_sub(ai.device_index) >= MAX_MASK_LAG_FRAMES => Some(LivePhase::Lagging),
            Some(Ok(_)) => None,
        }
    }

    /// Cuts `depth` to the locked object, or says the frame must not be fused. Also publishes
    /// the state for the interface. Call once per frame after [`Self::step`] while [`Self::active`].
    ///
    /// `cuts_depth` says whether the pipeline builds its geometry from `frame.depth` (the
    /// scanner's own depth). Host-side stereo and laser lines ignore it, so a cut would not reach
    /// the model: such a frame is held, never fused uncut.
    pub fn gate(&mut self, depth: Option<&DepthMap>, color: Option<&ColorFrame>, frame_index: u64, cuts_depth: bool) -> Gate {
        let mut track_only = None;
        let mut mask_age_for_log = None;
        let mut mask_depth_ms_for_log = None;
        let (phase, masked) = match self.hold_reason(frame_index) {
            None if !cuts_depth => (LivePhase::NoDepth, None),
            Some(p) => {
                // A mask that was good once (lost, or too old) still tells where the object is:
                // enough for the tracker, never for fusion. Before the first lock, while locking
                // and when the AI fails there is no such mask.
                if matches!(p, LivePhase::Lost | LivePhase::Lagging) {
                    if let (Some(d), Some(cam), Some(Ok(ai))) = (depth, color.and_then(|c| c.camera.as_deref()), self.latest.as_ref()) {
                        let t0 = Instant::now();
                        track_only = mask_depth_map(d, cam, &ai.mask);
                        let dt = t0.elapsed().as_secs_f32() * 1000.0;
                        self.stats.mask_depth_sum_ms += dt as f64;
                        self.stats.mask_depth_count += 1;
                        mask_depth_ms_for_log = Some(dt);
                    }
                }
                (p, None)
            }
            None => match (depth, color.and_then(|c| c.camera.as_deref()), self.latest()) {
                (None, ..) => (LivePhase::NoDepth, None),
                (Some(_), None, _) => (LivePhase::NoColour, None),
                (Some(d), Some(cam), Some(ai)) => {
                    let age = frame_index.saturating_sub(ai.device_index);
                    let t0 = Instant::now();
                    let cut = mask_depth_map(d, cam, &ai.mask);
                    let dt = t0.elapsed().as_secs_f32() * 1000.0;
                    self.stats.mask_depth_sum_ms += dt as f64;
                    self.stats.mask_depth_count += 1;
                    mask_depth_ms_for_log = Some(dt);
                    match cut {
                        Some(m) => {
                            self.stats.mask_age_sum += age;
                            self.stats.mask_age_count += 1;
                            self.stats.mask_age_max = self.stats.mask_age_max.max(age);
                            mask_age_for_log = Some(age);
                            (LivePhase::Tracking, Some(m))
                        }
                        None => (LivePhase::NoDepth, None),
                    }
                }
                _ => (LivePhase::NeedsClick, None),
            },
        };
        match &masked {
            Some(_) => self.masked += 1,
            None => {
                self.held += 1;
                match &phase {
                    LivePhase::NeedsClick => self.stats.held_by_reason.needs_click += 1,
                    LivePhase::Locking => self.stats.held_by_reason.locking += 1,
                    LivePhase::Lost => self.stats.held_by_reason.lost += 1,
                    LivePhase::Lagging => self.stats.held_by_reason.lagging += 1,
                    LivePhase::NoColour => self.stats.held_by_reason.no_colour += 1,
                    LivePhase::NoDepth => self.stats.held_by_reason.no_depth += 1,
                    LivePhase::Unavailable(_) => self.stats.held_by_reason.unavailable += 1,
                    LivePhase::Off | LivePhase::Tracking => {}
                }
            }
        }
        log::debug!(
            "live_ai gate frame={} phase={:?} age={:?} mask_depth_ms={:?}",
            frame_index,
            phase,
            mask_age_for_log,
            mask_depth_ms_for_log
        );
        let (iou, provider) = match self.latest() {
            Some(ai) => (Some(ai.iou), Some(ai.provider.clone())),
            None => (None, None),
        };
        let (held, masked_frames) = (self.held, self.masked);
        self.state.set_hud(|h| {
            *h = LiveHud { phase, iou, provider, held_frames: held, masked_frames };
        });
        match (masked, track_only) {
            (Some(m), _) => Gate::Masked(m),
            (None, Some(m)) => Gate::TrackOnly(m),
            (None, None) => Gate::Hold,
        }
    }

    /// Timing and hold summary of the live AI mask in this runner, when it saw any frames.
    pub fn summary(&self) -> Option<LiveAiSummary> {
        (self.masked + self.held + self.stats.frames_segmented > 0).then(|| self.stats.to_summary())
    }

    /// Publishes the phase of a stream that has no depth to cut (Live Preview): same states,
    /// without counting frames.
    pub fn publish_preview(&mut self, frame_index: u64) {
        let phase = self.hold_reason(frame_index).unwrap_or(LivePhase::Tracking);
        let (iou, provider) = match self.latest() {
            Some(ai) => (Some(ai.iou), Some(ai.provider.clone())),
            None => (None, None),
        };
        self.state.set_hud(|h| {
            h.phase = phase;
            h.iou = iou;
            h.provider = provider;
        });
    }
}

/// Keeps only the depth pixels whose colour-image position is inside the mask. A pixel that
/// lands outside the colour image has no mask to judge it and goes too; a depth map without
/// intrinsics cannot be placed at all (`None`: the frame is held, never passed uncut).
pub fn mask_depth_map(depth: &DepthMap, cam: &scancraft_core::ColorCamera, mask: &Mask2D) -> Option<DepthMap> {
    let k = depth.intrinsics?;
    let mut masked = depth.data.clone();
    for y in 0..depth.height {
        for x in 0..depth.width {
            let idx = (y * depth.width + x) as usize;
            let raw = masked[idx];
            if raw == 0 {
                continue;
            }
            let z = raw as f32 * depth.scale_mm;
            let optical = glam::Vec3::new((x as f32 - k.cx) * z / k.fx, (y as f32 - k.cy) * z / k.fy, z);
            let c_pt = cam.depth_optical_to_color(optical);
            let keep = cam.project_color(c_pt).is_some_and(|px| {
                let (mx, my) = (px.x.round() as i64, px.y.round() as i64);
                mx >= 0 && my >= 0 && mx < mask.width as i64 && my < mask.height as i64 && mask.is_foreground(mx as u32, my as u32)
            });
            if !keep {
                masked[idx] = 0;
            }
        }
    }
    Some(DepthMap::new(depth.width, depth.height, depth.scale_mm, masked).with_intrinsics(k))
}

/// The click, Shift/right click or drag on the colour view as an action. `rect` is where the
/// image is drawn; `shift` / `secondary` mark an exclusion; a drag of at least 8 points is a box.
pub fn action_from_gesture(rect: eframe::egui::Rect, start: eframe::egui::Pos2, end: eframe::egui::Pos2, shift: bool, secondary: bool) -> Option<LiveAction> {
    if !rect.contains(start) {
        return None;
    }
    let n = |p: eframe::egui::Pos2| ((p.x - rect.min.x) / rect.width().max(1.0), (p.y - rect.min.y) / rect.height().max(1.0));
    if (end - start).length() >= 8.0 && !shift && !secondary {
        let (nx0, ny0) = n(start);
        let (nx1, ny1) = n(end);
        return Some(LiveAction::Box { nx0, ny0, nx1, ny1 }.clamped());
    }
    let (nx, ny) = n(start);
    Some(if shift || secondary { LiveAction::Exclude { nx, ny } } else { LiveAction::Include { nx, ny } }.clamped())
}

#[cfg(test)]
pub mod fake {
    //! A scripted segmenter: what the AI says per call, without models.
    use super::*;

    /// What the fake answers for one frame once the object is locked.
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub enum Verdict {
        /// Follow the object with this IoU.
        Track(f32),
        /// The AI lost the object.
        Lost,
    }

    /// The mask a prompt at (x, y) gives: a filled rectangle `object` (image fractions) when the
    /// point is inside it, else a rectangle round the point (a background click).
    pub struct Script {
        /// The object's rectangle in image fractions `[x0, y0, x1, y1]`.
        pub object: [f32; 4],
        /// Verdict by propagated frame number since the lock (0-based); default Track(0.95).
        pub verdicts: Vec<(u64, Verdict)>,
        pub propagated: u64,
        pub prompts: Vec<FramePrompt>,
        pub resets: u32,
        pub fail_with: Option<String>,
    }

    pub struct FakeBackend {
        pub script: Mutex<Script>,
    }

    impl FakeBackend {
        pub fn new(object: [f32; 4]) -> Arc<Self> {
            Arc::new(Self { script: Mutex::new(Script { object, verdicts: Vec::new(), propagated: 0, prompts: Vec::new(), resets: 0, fail_with: None }) })
        }
    }

    fn rect_mask(w: u32, h: u32, r: [f32; 4]) -> Mask2D {
        let mut data = vec![0u8; (w * h) as usize];
        for y in 0..h {
            for x in 0..w {
                let (fx, fy) = (x as f32 / w as f32, y as f32 / h as f32);
                if fx >= r[0] && fx <= r[2] && fy >= r[1] && fy <= r[3] {
                    data[(y * w + x) as usize] = 255;
                }
            }
        }
        Mask2D { width: w, height: h, data }
    }

    fn frame_mask(w: u32, h: u32, mask: Mask2D, iou: f32, lost: bool, idx: u64) -> FrameMask {
        use scancraft_segment::{FrameTimings, LostReason, TrackingStatus};
        let _ = (w, h);
        FrameMask {
            frame_index: idx,
            mask,
            iou_score: iou,
            stability_score: 0.9,
            object_score_logit: 1.0,
            status: if lost { TrackingStatus::Lost { reason: LostReason::NoObjectScore } } else { TrackingStatus::Tracked },
            timings: FrameTimings::default(),
        }
    }

    impl LiveBackend for FakeBackend {
        fn with_session(&self, op: &mut dyn FnMut(&mut dyn LiveSession, &LiveBackendMeta)) -> Result<(), String> {
            struct S<'a>(&'a Mutex<Script>);
            impl LiveSession for S<'_> {
                fn reset(&mut self) {
                    let mut s = lock(self.0);
                    s.resets += 1;
                    s.propagated = 0;
                }
                fn add_prompt(&mut self, idx: u64, rgb: &RgbImage, prompt: &FramePrompt) -> Result<FrameMask, String> {
                    let mut s = lock(self.0);
                    if let Some(e) = s.fail_with.clone() {
                        return Err(e);
                    }
                    s.prompts.push(prompt.clone());
                    s.propagated = 0;
                    let (w, h) = (rgb.width, rgb.height);
                    let obj = s.object;
                    // Positive point(s) inside the object: its mask. Any negative point inside the
                    // object's right half cuts that half away (a correction).
                    let hit = prompt.points.iter().any(|p| p.positive && inside(p.x / w as f32, p.y / h as f32, obj))
                        || prompt.boxes.iter().any(|b| b.x0 / w as f32 <= obj[0] + 0.05 && b.x1 / w as f32 >= obj[2] - 0.05);
                    if !hit {
                        return Ok(frame_mask(w, h, rect_mask(w, h, [0.0, 0.0, 0.0, 0.0]), 0.3, true, idx));
                    }
                    let mut r = obj;
                    if prompt.points.iter().any(|p| !p.positive && inside(p.x / w as f32, p.y / h as f32, obj) && p.x / w as f32 > (obj[0] + obj[2]) / 2.0) {
                        r[2] = (obj[0] + obj[2]) / 2.0;
                    }
                    s.object = r;
                    Ok(frame_mask(w, h, rect_mask(w, h, r), 0.95, false, idx))
                }
                fn propagate(&mut self, idx: u64, rgb: &RgbImage) -> Result<FrameMask, String> {
                    let mut s = lock(self.0);
                    if let Some(e) = s.fail_with.clone() {
                        return Err(e);
                    }
                    s.propagated += 1;
                    let n = s.propagated;
                    let verdict = s.verdicts.iter().find(|(f, _)| *f == n).map_or(Verdict::Track(0.95), |(_, v)| *v);
                    let (w, h) = (rgb.width, rgb.height);
                    Ok(match verdict {
                        Verdict::Track(iou) => frame_mask(w, h, rect_mask(w, h, s.object), iou, false, idx),
                        Verdict::Lost => frame_mask(w, h, rect_mask(w, h, [0.0, 0.0, 0.0, 0.0]), 0.2, true, idx),
                    })
                }
            }
            fn inside(x: f32, y: f32, r: [f32; 4]) -> bool {
                x >= r[0] && x <= r[2] && y >= r[1] && y <= r[3]
            }
            let meta = LiveBackendMeta {
                variant: "fake".into(),
                provider: "Fake".into(),
                summary: "fake".into(),
                load_ms: None,
            };
            op(&mut S(&self.script), &meta);
            Ok(())
        }
    }

    /// A backend that cannot open a session.
    pub struct BrokenBackend;
    impl LiveBackend for BrokenBackend {
        fn with_session(&self, _op: &mut dyn FnMut(&mut dyn LiveSession, &LiveBackendMeta)) -> Result<(), String> {
            Err("No verified SAM 2.1 model variants installed".to_string())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::egui::{pos2, Rect};

    #[test]
    fn gestures_become_clicks_exclusions_and_boxes_in_image_fractions() {
        let rect = Rect::from_min_max(pos2(100.0, 50.0), pos2(300.0, 250.0));
        let c = |a: Option<LiveAction>| a.expect("an action");
        // Left click: include, as fractions of the image.
        assert_eq!(c(action_from_gesture(rect, pos2(200.0, 150.0), pos2(200.0, 150.0), false, false)), LiveAction::Include { nx: 0.5, ny: 0.5 });
        // Shift click and right click: background.
        assert_eq!(c(action_from_gesture(rect, pos2(150.0, 100.0), pos2(150.0, 100.0), true, false)), LiveAction::Exclude { nx: 0.25, ny: 0.25 });
        assert_eq!(c(action_from_gesture(rect, pos2(150.0, 100.0), pos2(150.0, 100.0), false, true)), LiveAction::Exclude { nx: 0.25, ny: 0.25 });
        // A drag (any direction) is a box, ordered and clamped to the image.
        assert_eq!(
            c(action_from_gesture(rect, pos2(250.0, 200.0), pos2(120.0, 90.0), false, false)),
            LiveAction::Box { nx0: 0.1, ny0: 0.2, nx1: 0.75, ny1: 0.75 }
        );
        match c(action_from_gesture(rect, pos2(250.0, 200.0), pos2(400.0, 400.0), false, false)) {
            LiveAction::Box { nx1, ny1, .. } => assert_eq!((nx1, ny1), (1.0, 1.0)),
            other => panic!("{other:?}"),
        }
        // A wobble under 8 points is still a click; a gesture that starts off the image is nothing.
        assert!(matches!(c(action_from_gesture(rect, pos2(200.0, 150.0), pos2(203.0, 152.0), false, false)), LiveAction::Include { .. }));
        assert!(action_from_gesture(rect, pos2(50.0, 150.0), pos2(200.0, 150.0), false, false).is_none());
    }

    #[test]
    fn every_hold_says_what_the_user_has_to_do() {
        assert_eq!(LivePhase::NeedsClick.message().as_deref(), Some("Click the object in the colour view to start"));
        assert_eq!(LivePhase::Lost.message().as_deref(), Some("Mask lost · click the object again"));
        for p in [LivePhase::Locking, LivePhase::Lagging, LivePhase::NoColour, LivePhase::NoDepth, LivePhase::Unavailable("x".into())] {
            assert!(p.message().is_some(), "{p:?}");
            assert!(!p.is_recording());
        }
        assert!(LivePhase::Tracking.is_recording() && LivePhase::Tracking.message().is_none());
        assert!(LivePhase::Off.message().is_none());
    }

    #[test]
    fn a_mask_that_is_too_old_for_the_frame_holds_it() {
        let backend = fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        let mut runner = LiveAiRunner::new(Arc::new(LiveAiState::with_backend(backend)));
        let out = |device_index| LiveMaskOutput {
            device_index,
            mask: Arc::new(Mask2D { width: 4, height: 4, data: vec![255; 16] }),
            tracking: true,
            iou: 0.9,
            provider: "fake".into(),
            variant: "fake".into(),
            provider_name: "Fake".into(),
            engine_load_ms: None,
            timings: FrameTimings::default(),
            anchor_ms: 0.0,
            overlay_ms: 0.0,
            overlay: ColorImage::example(),
        };
        runner.latest = Some(Ok(out(10)));
        assert_eq!(runner.hold_reason(10), None);
        assert_eq!(runner.hold_reason(10 + MAX_MASK_LAG_FRAMES - 1), None);
        assert_eq!(runner.hold_reason(10 + MAX_MASK_LAG_FRAMES), Some(LivePhase::Lagging));
        // An IoU below the limit is a lost mask however fresh it is.
        runner.latest = Some(Ok(LiveMaskOutput { iou: 0.4, ..out(10) }));
        assert_eq!(runner.hold_reason(10), Some(LivePhase::Lost));
    }

    #[test]
    fn two_clicks_before_the_helper_is_free_lock_the_newer_object_only() {
        let state = LiveAiState::with_backend(fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7]));
        state.act(LiveAction::Include { nx: 0.1, ny: 0.1 });
        state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        {
            let p = lock(&state.pending);
            assert_eq!(p.actions, vec![LiveAction::Include { nx: 0.5, ny: 0.5 }], "the first click was kept as well");
        }
        // An exclusion after the click stays with it; a box replaces both.
        state.act(LiveAction::Exclude { nx: 0.6, ny: 0.5 });
        assert_eq!(lock(&state.pending).actions.len(), 2);
        state.act(LiveAction::Box { nx0: 0.2, ny0: 0.2, nx1: 0.8, ny1: 0.8 });
        assert!(matches!(lock(&state.pending).actions.as_slice(), [LiveAction::Box { .. }]));
        // A busy helper hands its job back: a click made meanwhile wins over the old one.
        let mut p = Pending::default();
        p.actions.push(LiveAction::Include { nx: 0.5, ny: 0.5 });
        p.requeue(vec![LiveAction::Include { nx: 0.1, ny: 0.1 }], false);
        assert_eq!(p.actions, vec![LiveAction::Include { nx: 0.5, ny: 0.5 }]);
        // Without a newer lock it goes back in front, and a reset is kept either way.
        let mut p = Pending::default();
        p.actions.push(LiveAction::Exclude { nx: 0.6, ny: 0.5 });
        p.requeue(vec![LiveAction::Include { nx: 0.1, ny: 0.1 }], true);
        assert!(p.reset && p.actions.len() == 2 && matches!(p.actions[0], LiveAction::Include { .. }));
    }

    #[test]
    fn a_follow_up_of_an_older_frame_never_reaches_the_segmenter_after_a_newer_one() {
        use crate::live_ai::fake::FakeBackend;
        let backend = FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        let memo = Mutex::new(Memo::default());
        let rgb = || RgbImage { width: 8, height: 8, channels: 3, data: vec![0; 8 * 8 * 3] };
        let job = |index: u64, actions: Vec<LiveAction>| Job { index, device_index: index, rgb: rgb(), actions, reset: false, epoch: 0 };
        let run = |j: &Job| {
            let mut out = None;
            backend.with_session(&mut |seg, p| out = Some(run_job(seg, p, j, &memo))).unwrap();
            out.unwrap()
        };
        assert!(matches!(run(&job(10, vec![LiveAction::Include { nx: 0.5, ny: 0.5 }])), Reply::Mask(_)));
        assert!(matches!(run(&job(11, vec![])), Reply::Mask(_)));
        // The Live Preview's frame 9 arrives late: skipped, SAM does not see it.
        let before = backend.script.lock().unwrap().propagated;
        assert!(matches!(run(&job(9, vec![])), Reply::Idle));
        assert_eq!(backend.script.lock().unwrap().propagated, before, "the segmenter was fed a falling index");
        // A click on an older frame still locks (it restarts the session).
        assert!(matches!(run(&job(8, vec![LiveAction::Include { nx: 0.5, ny: 0.5 }])), Reply::Mask(_)));
    }

    #[test]
    fn a_pipeline_that_ignores_the_frames_depth_is_held_not_fused_uncut() {
        // Host-side stereo and laser lines build their own geometry: cutting `frame.depth`
        // would change nothing there, so the gate must say hold even with a good mask.
        use scancraft_driver::mock::{MockDevice, MockMotion};
        let frame = MockDevice::scan_frame(&scancraft_driver::ScanConfig { color_texture: true, ..Default::default() }, &MockMotion::default(), 1);
        let backend = fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        let mut runner = LiveAiRunner::new(Arc::new(LiveAiState::with_backend(backend)));
        runner.latest = Some(Ok(LiveMaskOutput {
            device_index: 1,
            mask: Arc::new(Mask2D { width: 4, height: 4, data: vec![255; 16] }),
            tracking: true,
            iou: 0.9,
            provider: "fake".into(),
            variant: "fake".into(),
            provider_name: "Fake".into(),
            engine_load_ms: None,
            timings: FrameTimings::default(),
            anchor_ms: 0.0,
            overlay_ms: 0.0,
            overlay: ColorImage::example(),
        }));
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 1, false), Gate::Hold));
        assert_eq!(runner.state.hud().phase, LivePhase::NoDepth);
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 1, true), Gate::Masked(_)));
    }

    #[test]
    fn an_old_answer_after_a_reset_or_a_new_click_is_dropped() {
        let backend = fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        let mut runner = LiveAiRunner::new(Arc::new(LiveAiState::with_backend(backend)));
        runner.epoch = 3;
        let reply = || Reply::Mask(LiveMaskOutput {
            device_index: 1,
            mask: Arc::new(Mask2D { width: 1, height: 1, data: vec![255] }),
            tracking: true,
            iou: 0.9,
            provider: "fake".into(),
            variant: "fake".into(),
            provider_name: "Fake".into(),
            engine_load_ms: None,
            timings: FrameTimings::default(),
            anchor_ms: 0.0,
            overlay_ms: 0.0,
            overlay: ColorImage::example(),
        });
        runner.take_reply(2, reply());
        assert!(runner.latest.is_none(), "the answer of an earlier lock was taken");
        runner.take_reply(3, reply());
        assert!(runner.latest.is_some());
    }

    #[test]
    fn runner_summary_records_mask_age_and_held_reasons() {
        use scancraft_driver::mock::{MockDevice, MockMotion};
        let frame = MockDevice::scan_frame(&scancraft_driver::ScanConfig { color_texture: true, ..Default::default() }, &MockMotion::default(), 10);
        let state = Arc::new(LiveAiState::with_backend(fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
        state.set_enabled(true);
        state.set_lockstep(true);
        let mut runner = LiveAiRunner::new(Arc::clone(&state));
        assert!(runner.summary().is_none());

        // Frame 1: no click yet -> NeedsClick held.
        runner.step(1, frame.color.as_ref().map(|c| &c.image));
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 1, true), Gate::Hold));

        // Frame 2: click inside object -> segmented and masked (age 0).
        state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        runner.step(2, frame.color.as_ref().map(|c| &c.image));
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 2, true), Gate::Masked(_)));

        // Frame 5 without a new step reply -> mask age 3.
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 5, true), Gate::Masked(_)));

        // Frame 20 without a new step reply -> Lagging held.
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 20, true), Gate::TrackOnly(_)));

        let s = runner.summary().unwrap();
        assert_eq!(s.variant.as_deref(), Some("fake"));
        assert_eq!(s.provider.as_deref(), Some("Fake"));
        assert_eq!(s.frames_segmented, 1);
        assert_eq!(s.held_by_reason.needs_click, 1);
        assert_eq!(s.held_by_reason.lagging, 1);
        assert_eq!(s.mask_age_max_frames, 3);
        assert!((s.mask_age_mean_frames - 1.5).abs() < 1e-4, "{:?}", s.mask_age_mean_frames);
    }
}
