//! Live SAM 2.1 object masking during Live Preview and capture (Scan -> AI Object).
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

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::mpsc::Receiver;
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use eframe::egui::{Color32, ColorImage};
use scancraft_core::{ColorFrame, DepthMap, RgbImage};
use scancraft_io::capture::{LiveAiHeldReasons, LiveAiSummary};
pub use scancraft_io::live_mask::TrackBasis;
use scancraft_segment::{FrameMask, FramePrompt, FrameTimings, Mask2D, PostprocessConfig, Sam2VideoSegmenter};

use crate::ai_pack::{LiveEngineMeta, SharedAiEngine};

/// A mask computed for a frame this many milliseconds (or more) older than the current frame is
/// held as lagging until the AI catches up.
pub const MAX_MASK_LAG_MS: u64 = 800;

/// Width of the live preview's colour picture while the object is chosen in the large picture.
pub const LARGE_PICTURE_W: usize = 960;

/// Fallback frame-count lag limit when device timestamps are unavailable (`0`).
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

/// What the tracker registers while the live mask is on ("Scene" in AI Object's section).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SceneChoice {
    /// The scanner moves in a static scene (the usual handheld scan): the tracker aligns the
    /// whole depth image, so the desk and wall pin the pose down, and only the object is fused.
    ScannerMoves,
    /// The object moves in front of a static background (a turntable, an object turned by hand):
    /// the tracker aligns the depth cut to the object, so the static background cannot hold the
    /// pose still.
    ObjectMoves,
    /// Starts as the scan settings say (a turntable mode means the object moves) and switches
    /// when the object and the rest of the frame disagree about the motion.
    #[default]
    Automatic,
}

impl SceneChoice {
    pub const ALL: [SceneChoice; 3] = [Self::ScannerMoves, Self::ObjectMoves, Self::Automatic];

    pub fn label(self) -> &'static str {
        match self {
            Self::ScannerMoves => "Scanner moves",
            Self::ObjectMoves => "Object moves (turntable)",
            Self::Automatic => "Automatic",
        }
    }

    fn to_u8(self) -> u8 {
        match self {
            Self::Automatic => 0,
            Self::ScannerMoves => 1,
            Self::ObjectMoves => 2,
        }
    }

    fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::ScannerMoves,
            2 => Self::ObjectMoves,
            _ => Self::Automatic,
        }
    }
}

/// What a frame is tracked on, in words.
pub fn basis_label(basis: TrackBasis) -> &'static str {
    match basis {
        TrackBasis::Scene => "whole scene",
        TrackBasis::Object | TrackBasis::Legacy => "object only",
    }
}

/// One SAM 2.1 video session (what the live path needs from the segmenter).
pub trait LiveSession {
    /// Tells the session which device frame the next prompt or follow-up is for (a truth source
    /// for the simulator needs it; SAM 2.1 does not).
    fn note_device_frame(&mut self, _device_index: u64) {}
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
    /// The text is for the card's Details.
    Unavailable(String),
    /// The running pass cannot be masked (no colour frames, no depth image to cut) and is captured
    /// whole; the setting stays on for the next pass. The text says why (it follows a "·").
    PassOff(String),
}

impl LivePhase {
    /// Counts a frame held for this reason.
    fn count_in(&self, held: &mut LiveAiHeldReasons) {
        match self {
            Self::NeedsClick => held.needs_click += 1,
            Self::Locking => held.locking += 1,
            Self::Lost => held.lost += 1,
            Self::Lagging => held.lagging += 1,
            Self::NoColour => held.no_colour += 1,
            Self::NoDepth => held.no_depth += 1,
            Self::Unavailable(_) => held.unavailable += 1,
            Self::Off | Self::Tracking | Self::PassOff(_) => {}
        }
    }

    /// Whether frames are cut to a mask and fused.
    pub fn is_recording(&self) -> bool {
        matches!(self, Self::Tracking)
    }

    /// The line for the status pill and the camera view (`None` when all is well or off).
    pub fn message(&self) -> Option<String> {
        Some(match self {
            Self::Off | Self::Tracking => return None,
            Self::NeedsClick => "Drag a box round the object in the colour view to start".to_string(),
            Self::Locking => "Looking for the object…".to_string(),
            Self::Lost => "Object lost · show it to the camera or choose it again".to_string(),
            Self::Lagging => "Waiting for the AI · nothing captured".to_string(),
            Self::NoColour => "AI Object gets no colour picture · nothing is captured".to_string(),
            Self::NoDepth => "AI Object needs the scanner's own depth in this mode · nothing is captured".to_string(),
            Self::Unavailable(_) => "AI Object cannot run · nothing is captured".to_string(),
            Self::PassOff(why) => format!("AI Object is off for this pass · {why}"),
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
    pub mask_age_ms: Option<u64>,
    pub mask_age_frames: Option<u64>,
    pub sam_ms: Option<f32>,
    pub erode_px: usize,
    /// What the tracker saw of the newest processed frame (`None` before one was).
    pub basis: Option<TrackBasis>,
    /// The basis was chosen by the automatic setting (not by the user).
    pub basis_auto: bool,
}

impl Default for LiveHud {
    fn default() -> Self {
        Self {
            phase: LivePhase::Off,
            iou: None,
            provider: None,
            held_frames: 0,
            masked_frames: 0,
            mask_age_ms: None,
            mask_age_frames: None,
            sam_ms: None,
            erode_px: 0,
            basis: None,
            basis_auto: false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct PendingAction {
    action: LiveAction,
    target_frame: Option<u64>,
}

#[derive(Default)]
struct Pending {
    actions: Vec<PendingAction>,
    reset: bool,
}

impl Pending {
    /// Whether the queue holds a new lock (a click or a box).
    fn has_lock(&self) -> bool {
        self.actions.iter().any(|a| matches!(a.action, LiveAction::Include { .. } | LiveAction::Box { .. }))
    }

    /// Puts back what a busy helper could not take. A lock asked for since then replaces what is
    /// put back (a new object, not a second point on the first), so only the newest survives.
    fn requeue(&mut self, actions: Vec<PendingAction>, reset: bool) {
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
    pub erode_enabled: AtomicBool,
    backend: Arc<dyn LiveBackend>,
    pending: Mutex<Pending>,
    memo: Mutex<Memo>,
    hud: Mutex<LiveHud>,
    /// Segment each frame before it is processed (deterministic, for tests).
    lockstep: AtomicBool,
    /// First frame index the next stream may use (the segmenter wants rising indices).
    index_floor: AtomicU64,
    /// The user's "Scene" choice ([`SceneChoice`]).
    choice: AtomicU8,
    /// The prompts that made the current lock (a click or box, then corrections), as the preview
    /// or capture that dispatched them recorded them. A capture that continues the lock writes
    /// them as its own first events, so the post-scan tool can seed from them.
    lock_prompts: Mutex<Vec<LockPrompt>>,
    /// The large picture to choose the object in is shown: the live preview sends wider pictures.
    large_picture: AtomicBool,
    /// Tests: the AI answers this many frames late (see [`LiveAiRunner`]).
    #[cfg(test)]
    sim_lag_frames: AtomicU64,
    #[cfg(test)]
    always_wait: AtomicBool,
    /// Tests: never let a picture wait (today's behaviour), to compare against.
    #[cfg(test)]
    force_no_wait: AtomicBool,
    /// Tests: where the helper reports that it waits for a picture (set before [`LiveAiRunner::new`]).
    #[cfg(test)]
    idle_signal: Mutex<Option<std::sync::mpsc::Sender<HelperEvent>>>,
    /// Tests: where the helper reports its exit (set before [`LiveAiRunner::new`]).
    #[cfg(test)]
    exit_signal: Mutex<Option<std::sync::mpsc::Sender<()>>>,
}

/// One prompt of the lock, as it was recorded.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct LockPrompt {
    kind: scancraft_io::live_mask::PromptKind,
    coords: [f32; 4],
    /// The frame the prompt was made on (the preview's or capture's own device index) and its
    /// time stamp: where the coordinates lie on the object.
    frame_index: u64,
    timestamp_ms: u64,
}

impl LiveAiState {
    pub fn new(engine: Arc<SharedAiEngine>) -> Self {
        Self::with_backend(engine)
    }

    pub fn with_backend(backend: Arc<dyn LiveBackend>) -> Self {
        Self {
            enabled: AtomicBool::new(false),
            erode_enabled: AtomicBool::new(true),
            backend,
            pending: Mutex::new(Pending::default()),
            memo: Mutex::new(Memo::default()),
            hud: Mutex::new(LiveHud::default()),
            lockstep: AtomicBool::new(false),
            index_floor: AtomicU64::new(0),
            choice: AtomicU8::new(SceneChoice::Automatic.to_u8()),
            lock_prompts: Mutex::new(Vec::new()),
            large_picture: AtomicBool::new(false),
            #[cfg(test)]
            sim_lag_frames: AtomicU64::new(0),
            #[cfg(test)]
            always_wait: AtomicBool::new(false),
            #[cfg(test)]
            force_no_wait: AtomicBool::new(false),
            #[cfg(test)]
            idle_signal: Mutex::new(None),
            #[cfg(test)]
            exit_signal: Mutex::new(None),
        }
    }

    /// What the user chose to track on.
    pub fn scene_choice(&self) -> SceneChoice {
        SceneChoice::from_u8(self.choice.load(Ordering::Relaxed))
    }

    pub fn set_scene_choice(&self, choice: SceneChoice) {
        self.choice.store(choice.to_u8(), Ordering::SeqCst);
    }

    /// Whether the frames of a scan with `config` wait for the AI (`mask_wait.rs`).
    pub fn frames_wait(&self, config: &scancraft_driver::ScanConfig) -> bool {
        // Tests: the simulator has no Hybrid HD.
        #[cfg(test)]
        if self.always_wait.load(Ordering::SeqCst) {
            return scancraft_pipeline::can_follow_object(config);
        }
        scancraft_pipeline::live_mask_waits(config)
    }

    #[cfg(test)]
    pub fn set_always_wait(&self) {
        self.always_wait.store(true, Ordering::SeqCst);
    }

    /// Tests: never let a picture wait (today's behaviour), to compare a run against.
    #[cfg(test)]
    pub fn set_force_no_wait(&self, on: bool) {
        self.force_no_wait.store(on, Ordering::SeqCst);
    }

    /// Tests: the helper reports each time it waits for a picture (must be set before the runner).
    #[cfg(test)]
    pub fn set_idle_signal(&self, tx: std::sync::mpsc::Sender<HelperEvent>) {
        *lock(&self.idle_signal) = Some(tx);
    }

    /// Tests: the helper reports its exit (must be set before the runner).
    #[cfg(test)]
    pub fn set_exit_signal(&self, tx: std::sync::mpsc::Sender<()>) {
        *lock(&self.exit_signal) = Some(tx);
    }

    /// Tests and benchmarks: the AI answers each frame this many frames late and is busy until
    /// then (lockstep only), as a real model that needs that long would be.
    #[cfg(test)]
    pub fn set_sim_lag_frames(&self, frames: u64) {
        self.sim_lag_frames.store(frames, Ordering::SeqCst);
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled.load(Ordering::Relaxed)
    }

    pub fn set_large_picture(&self, on: bool) {
        self.large_picture.store(on, Ordering::Relaxed);
    }

    /// The widest picture the live preview sends the window: `small` for the Camera View. Only
    /// what is shown: the AI always gets the camera's own picture.
    pub fn preview_width(&self, small: usize) -> usize {
        if self.large_picture.load(Ordering::Relaxed) { LARGE_PICTURE_W } else { small }
    }

    pub fn is_erode_enabled(&self) -> bool {
        self.erode_enabled.load(Ordering::Relaxed)
    }

    pub fn set_erode_enabled(&self, on: bool) {
        self.erode_enabled.store(on, Ordering::SeqCst);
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
    #[cfg(test)]
    pub fn act(&self, action: LiveAction) {
        self.act_on_frame(action, None);
    }

    /// Queues a click or box anchored to `target_frame` (the displayed colour frame index, if known).
    pub fn act_on_frame(&self, action: LiveAction, target_frame: Option<u64>) {
        let action = action.clamped();
        let mut p = lock(&self.pending);
        // A click or box names a new object and replaces whatever was queued before it (two
        // clicks on different objects must not become one prompt that locks both).
        if matches!(action, LiveAction::Include { .. } | LiveAction::Box { .. }) {
            p.actions.clear();
        }
        p.actions.push(PendingAction { action, target_frame });
    }

    /// Forgets the locked object: nothing is fused until the next click.
    pub fn reset(&self) {
        let mut p = lock(&self.pending);
        p.actions.clear();
        p.reset = true;
        lock(&self.lock_prompts).clear();
    }

    /// Whether an object is locked, or a click or box that locks one waits to be run (a reset
    /// still waiting forgets the old lock).
    pub fn holds_lock(&self) -> bool {
        let p = lock(&self.pending);
        p.has_lock() || (!p.reset && lock(&self.memo).locked)
    }

    /// The newest report of the worker.
    pub fn hud(&self) -> LiveHud {
        lock(&self.hud).clone()
    }

    /// The running pass is captured without the mask (`LivePhase::PassOff`): the worker says so
    /// once. The lock stays (`memo`, `lock_prompts`) for the next pass that can use it.
    pub fn publish_pass_off(&self, why: &str) {
        self.set_hud(|h| *h = LiveHud { phase: LivePhase::PassOff(why.to_string()), ..LiveHud::default() });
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

    /// Tests: how many prompts of the current lock are kept for a later stream to inherit.
    #[cfg(test)]
    pub fn lock_prompts_len(&self) -> usize {
        lock(&self.lock_prompts).len()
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
    /// The device's own index (for pose-warp lookup and fallback lag check).
    device_index: u64,
    /// Device timestamp in milliseconds (for time-based lag check).
    timestamp_ms: u64,
    rgb: RgbImage,
    actions: Vec<PendingAction>,
    reset: bool,
    /// Which lock this frame belongs to: an answer of an older one is dropped.
    epoch: u64,
}

/// The one picture that may wait for the AI, shared with the helper thread. This replaces the
/// rendezvous channel (`sync_channel(0)` + `try_send`), which let a picture through only while the
/// helper waited for one, so a picture that arrived while the AI was busy was lost. Now one
/// picture can wait — but only while the AI keeps up ([`Pace`]); a queue was removed on purpose
/// when the AI was slower than the scanner, because it only made every mask older. The helper
/// takes a waiting picture the moment it is free, without a new call from the scan worker.
pub(crate) struct JobSlot {
    state: Mutex<SlotState>,
    cv: Condvar,
    /// Tests: where the helper reports each time it waits for a picture.
    #[cfg(test)]
    idle_tx: Mutex<Option<std::sync::mpsc::Sender<HelperEvent>>>,
    /// Tests: where the helper reports its exit.
    #[cfg(test)]
    exit_tx: Mutex<Option<std::sync::mpsc::Sender<()>>>,
}

struct SlotState {
    /// The picture waiting for the AI, or handed over and not yet taken. Never more than one.
    waiting: Option<Job>,
    /// The helper is blocked waiting for a picture.
    helper_waiting: bool,
    /// The runner is gone or the helper has died: no picture may be sent.
    closed: bool,
}

impl JobSlot {
    fn new() -> Self {
        Self {
            state: Mutex::new(SlotState { waiting: None, helper_waiting: false, closed: false }),
            cv: Condvar::new(),
            #[cfg(test)]
            idle_tx: Mutex::new(None),
            #[cfg(test)]
            exit_tx: Mutex::new(None),
        }
    }

    /// Tests: whether the slot is closed and holds no picture.
    #[cfg(test)]
    pub(crate) fn closed_and_empty(&self) -> bool {
        let st = lock(&self.state);
        st.closed && st.waiting.is_none()
    }
}

/// An answer of the helper, with whether its picture had waited for the AI.
struct HelperReply {
    epoch: u64,
    waited: bool,
    reply: Reply,
}

/// Tests: what the helper reports about its state, on one channel shared with the stand-in model.
#[cfg(test)]
#[derive(Debug)]
pub(crate) enum HelperEvent {
    /// The stand-in model started a call for this device frame (the AI is busy now).
    Busy { device_index: u64, call: usize },
    /// The helper is waiting for a picture (the AI is idle).
    Idle,
}

/// Where a picture went when the worker offered it to the AI.
enum Sent {
    /// Handed to the helper (directly or into the waiting slot).
    Ok,
    /// One picture waited already and the newer one took its place; the older one never reaches
    /// the AI (it has no request of its own to carry on).
    Replaced,
    /// The AI is busy and no picture may wait: the picture comes back (today's full channel).
    Busy(Job),
    /// The helper is gone.
    Gone,
}

/// The measured pace of the AI against the scanner, and whether one picture may wait for it.
/// Samples come from the answers (the helper's time per picture: the model's total_ms plus the
/// anchor work around the call) and from the device timestamps (the distance between pictures).
/// The AI times are smoothed as the mean of the last pictures (one slow answer turns waiting off —
/// the safe direction), the gaps as their middle value (one long gap must not read as a slower
/// scanner — see [`LiveAiRunner::pace_gap_estimate`]). Waiting starts only with clear headroom and
/// stops as soon as the average no longer fits; between the two limits the state stays, so the
/// decision cannot flap from picture to picture.
struct Pace {
    /// Helper times of the last pictures (model total_ms + anchor_ms), ms.
    ai_ms: VecDeque<f32>,
    /// Measured distances between the last pictures, ms.
    gap_ms: VecDeque<f32>,
    /// AI times still left out: the first pictures after loading are slower (the model warms up).
    warmup_left: u32,
    /// Device timestamp of the previous picture (0: none yet).
    last_ts_ms: u64,
    /// Whether one picture may wait right now.
    allowed: bool,
}

impl Default for Pace {
    fn default() -> Self {
        Self { ai_ms: VecDeque::new(), gap_ms: VecDeque::new(), warmup_left: PACE_WARMUP_PICTURES, last_ts_ms: 0, allowed: false }
    }
}

/// Pictures of a runner whose AI time is left out of the pace (the model warms up after loading).
const PACE_WARMUP_PICTURES: u32 = 3;
/// Pictures in each smoothed window.
const PACE_WINDOW: usize = 8;
/// Samples each window needs before waiting may start.
const PACE_MIN_SAMPLES: usize = 4;
/// Waiting starts when the smoothed AI time is at most this share of the smoothed picture
/// distance: 10 % headroom, because a waiting picture's mask comes up to one AI time later and
/// the average must clearly fit (48/33 ms at one picture every 47 ms has 14 %).
const PACE_ENTER_SHARE: f32 = 0.9;
/// Waiting stops when the smoothed AI time reaches the smoothed picture distance: the average no
/// longer fits, and a waiting picture would make every mask older (why the queue was removed).
const PACE_EXIT_SHARE: f32 = 1.0;

/// A segmentation result for one frame.
pub struct LiveMaskOutput {
    /// Counts the masks the runner took, in order (the mask a recorded gate names).
    pub seq: u64,
    pub device_index: u64,
    pub timestamp_ms: u64,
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
    let fresh = job.actions.iter().any(|a| matches!(a.action, LiveAction::Include { .. } | LiveAction::Box { .. }));
    let (locked, anchor) = {
        let m = lock(memo);
        (m.locked, m.anchor)
    };
    let mut prompt = FramePrompt::default();
    for a in &job.actions {
        match a.action {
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
    seg.note_device_frame(job.device_index);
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
            let ft = &fm.timings;
            log::debug!(
                "live_ai frame={} idx={} sam={:.2}ms (pre={:.2} vis={:.2} mem_attn={:.2} dec={:.2} mem_enc={:.2} post={:.2}) anchor={:.2}ms iou={:.3} tracked={}",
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
                fm.iou_score,
                !fm.status.is_lost()
            );
            Reply::Mask(LiveMaskOutput {
                seq: 0,
                device_index: job.device_index,
                timestamp_ms: job.timestamp_ms,
                tracking: !fm.status.is_lost(),
                iou: fm.iou_score,
                provider: meta.summary.clone(),
                variant: meta.variant.clone(),
                provider_name: meta.provider.clone(),
                engine_load_ms: meta.load_ms,
                timings: fm.timings,
                anchor_ms,
                overlay_ms: 0.0,
                mask,
            })
        }
        Err(e) => Reply::Failed(e),
    }
}

/// A foreground pixel nearest the centroid of the mask, as image fractions.
pub(crate) fn mask_anchor(mask: &Mask2D) -> Option<(f32, f32)> {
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
    frames_chained: u64,
    frames_skipped_busy: u64,
    /// Pictures the AI segmented after they had waited for it.
    frames_waited: u64,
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
    overlay_count: u64,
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
            frames_chained: self.frames_chained,
            frames_skipped_busy: self.frames_skipped_busy,
            frames_waited: (self.frames_waited > 0).then_some(self.frames_waited),
            sam_mean_ms: mean_seg(self.sam_sum_ms),
            sam_preprocess_mean_ms: mean_seg(self.sam_preprocess_sum_ms),
            sam_vision_mean_ms: mean_seg(self.sam_vision_sum_ms),
            sam_memory_attn_mean_ms: mean_seg(self.sam_memory_attn_sum_ms),
            sam_decoder_mean_ms: mean_seg(self.sam_decoder_sum_ms),
            sam_memory_enc_mean_ms: mean_seg(self.sam_memory_enc_sum_ms),
            sam_postprocess_mean_ms: mean_seg(self.sam_postprocess_sum_ms),
            clone_mean_ms: if self.clone_count > 0 { (self.clone_sum_ms / self.clone_count as f64) as f32 } else { 0.0 },
            anchor_mean_ms: mean_seg(self.anchor_sum_ms),
            overlay_mean_ms: if self.overlay_count > 0 { (self.overlay_sum_ms / self.overlay_count as f64) as f32 } else { 0.0 },
            mask_depth_mean_ms: if self.mask_depth_count > 0 { (self.mask_depth_sum_ms / self.mask_depth_count as f64) as f32 } else { 0.0 },
            mask_age_mean_frames: if self.mask_age_count > 0 { self.mask_age_sum as f32 / self.mask_age_count as f32 } else { 0.0 },
            mask_age_max_frames: self.mask_age_max,
            held_by_reason: self.held_by_reason.clone(),
        }
    }
}

/// An answer of the AI, kept for the frames around its picture ([`LiveAiRunner::object_on`]).
struct Answer {
    device_index: u64,
    timestamp_ms: u64,
    /// The object was found.
    good: bool,
    iou: f32,
    mask: Arc<Mask2D>,
}

/// Answers kept: more than a waiting line can span (`crate::mask_wait`).
const ANSWERS_KEPT: usize = 24;

/// What tracking the object alone cannot do.
pub const ROUND_OBJECT_HINT: &str = "A round object needs Color tracking and something printed on it.";

/// Where the object is on a frame that waits for the AI.
#[derive(Debug)]
pub enum ObjectOn {
    /// Seen on the frame's own picture, or on both the picture before and after it: the mask, the
    /// AI's confidence, and how many frames later the second picture is (0: its own).
    Mask(Arc<Mask2D>, f32, u64),
    /// Unknown: the frame is not used.
    Hold(LivePhase),
    /// The AI has not answered yet.
    Wait,
}

/// The live mask of one stream (a Live Preview or a capture): feeds frames to the AI helper,
/// keeps its newest answer, decides what may be fused.
pub struct LiveAiRunner {
    state: Arc<LiveAiState>,
    slot: Arc<JobSlot>,
    replies: Receiver<HelperReply>,
    epoch: u64,
    latest: Option<Result<LiveMaskOutput, String>>,
    pending_prompt: bool,
    first_index: Option<u64>,
    index_offset: u64,
    min_iou: f32,
    held: u64,
    masked: u64,
    stats: LiveStats,
    /// The measured pace of the AI against the scanner ([`Pace`]).
    pace: Pace,
    recent_rgb: VecDeque<(u64, u64, RgbImage)>,
    /// The newest answers of the current lock, by frame.
    answers: VecDeque<Answer>,
    eroded_cache: Option<(u64, usize, Arc<Mask2D>)>,
    pending_events: Vec<scancraft_io::live_mask::LiveMaskEvent>,
    /// Numbers the masks taken ([`LiveMaskOutput::seq`]).
    next_mask_seq: u64,
    /// The newest mask a recorded event holds (masks are recorded once, when first used).
    last_recorded_seq: Option<u64>,
    /// Tests: answers held back until their frame is due (`LiveAiState::set_sim_lag_frames`).
    delayed: VecDeque<(u64, u64, bool, Reply)>,
    /// What the tracker sees of the frame being gated (set by the worker before [`Self::gate`]).
    basis: TrackBasis,
    /// The tracker has followed this pass before (its pose history may have been dropped since).
    tracking_started: bool,
    /// The basis of the frame being gated was chosen by the automatic setting.
    basis_auto: bool,
    /// A lock made before this runner started (the preview's) was taken over.
    lock_inherited: bool,
    /// The prompts of that lock, until the runner has a mask of its own to place them with
    /// ([`Self::resolve_inherited_lock`]), and the frames waited so far.
    inherited_lock: Option<(Vec<LockPrompt>, u32)>,
    /// A lock taken over from the preview or the last pass waits for its first answer: frames
    /// before that answer wait for the AI instead of being dropped as "choose an object".
    wait_inherited: bool,
}

impl LiveAiRunner {
    pub fn new(state: Arc<LiveAiState>) -> Self {
        let lockstep = state.lockstep.load(Ordering::SeqCst);
        // One picture may wait for the AI, but only while it keeps up (`Pace`): a queue was removed
        // on purpose when the AI was slower than the scanner, because it only made every mask older.
        // The slot holds at most one picture; the helper takes it the moment it is free, without a
        // new call from the scan worker. A picture that arrives while one waits takes its place, so
        // the AI keeps working on the newest picture, as it always did.
        let slot = Arc::new(JobSlot::new());
        #[cfg(test)]
        {
            *lock(&slot.idle_tx) = lock(&state.idle_signal).take();
            *lock(&slot.exit_tx) = lock(&state.exit_signal).take();
        }
        // Two answers can pile up between two calls of the scan worker (the picture in work and the
        // one that waited); the channel holds both, so no answer is dropped any more.
        let (reply_tx, replies) = std::sync::mpsc::sync_channel::<HelperReply>(2);
        let helper_slot = Arc::clone(&slot);
        let helper_state = Arc::clone(&state);
        std::thread::spawn(move || {
            // Closes the slot when the thread exits (the runner is gone): a waiting picture is
            // dropped and the worker's sends fail instead of piling up. A panic in the model no
            // longer ends the thread — it is caught below and answered like an error.
            struct CloseOnExit(Arc<JobSlot>);
            impl Drop for CloseOnExit {
                fn drop(&mut self) {
                    let mut st = lock(&self.0.state);
                    st.closed = true;
                    st.waiting = None;
                    self.0.cv.notify_all();
                    #[cfg(test)]
                    if let Some(tx) = lock(&self.0.exit_tx).take() {
                        let _ = tx.send(());
                    }
                }
            }
            let _guard = CloseOnExit(Arc::clone(&helper_slot));
            // Whether the helper just ran a job: a picture it then takes from the slot has waited.
            let mut after_job = false;
            loop {
                let (job, waited) = {
                    let mut st = lock(&helper_slot.state);
                    loop {
                        if let Some(job) = st.waiting.take() {
                            st.helper_waiting = false;
                            helper_slot.cv.notify_all();
                            break (Some(job), after_job);
                        }
                        if st.closed {
                            st.helper_waiting = false;
                            break (None, false);
                        }
                        if !st.helper_waiting {
                            st.helper_waiting = true;
                            after_job = false;
                            #[cfg(test)]
                            if let Some(tx) = lock(&helper_slot.idle_tx).as_ref() {
                                let _ = tx.send(HelperEvent::Idle);
                            }
                        }
                        st = helper_slot.cv.wait(st).unwrap_or_else(|e| e.into_inner());
                    }
                };
                let Some(job) = job else { break };
                let mut reply = None;
                let backend = Arc::clone(&helper_state.backend);
                // The model runs on this thread and can panic. Uncaught, the panic ends the
                // thread: the slot closes, a waiting picture is dropped silently, every later
                // click is refused and the scan keeps "Looking for the object…" (or falls
                // behind) with no word why. Caught here, the panic is answered exactly like an
                // error today: the scan is told in plain words, pictures are held as they are
                // when the AI fails, and the loop goes on, so a new click or box tries again
                // (the engine slot recovers from the poisoned lock and loads the model anew).
                let attempt = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    backend.with_session(&mut |seg, meta| {
                        reply = Some(run_job(seg, meta, &job, &helper_state.memo));
                    })
                }));
                let reply = match attempt {
                    Ok(Ok(())) => match reply {
                        Some(r) => r,
                        None => Reply::Failed("Live AI session gave no result".to_string()),
                    },
                    Ok(Err(e)) => Reply::Failed(e),
                    Err(panic) => {
                        let why = crate::ai_pack::panic_words(&panic);
                        log::error!("live_ai helper: the model panicked: {why}");
                        // The panic unwound through the engine slot, which holds its lock while
                        // the model runs: the slot drops the half-changed model and the next
                        // session loads it fresh, with an empty memory (`Slot::lock_recovering`).
                        // The lock is gone with it — forget it here, or every later plain picture
                        // would propagate on the empty model and replace this reason with an
                        // internal error, an exclusion would start a new lock from the old anchor
                        // point, and the card would keep treating the object as chosen.
                        *lock(&helper_state.memo) = Memo::default();
                        // The prompts describe the lock the memo reset just forgot (`reset()`
                        // clears them for the same reason): a later stream would inherit them
                        // (`step`) and write them into its record (`resolve_inherited_lock`), and
                        // the post-scan tool would seed from a click whose object is forgotten.
                        lock(&helper_state.lock_prompts).clear();
                        Reply::Failed(format!("AI Object stopped: {why}"))
                    }
                };
                let msg = HelperReply { epoch: job.epoch, waited, reply };
                // A reply the worker never takes is dropped, as before.
                let sent = if lockstep { reply_tx.send(msg).map_err(|_| ()) } else { reply_tx.try_send(msg).map_err(|_| ()) };
                if sent.is_err() && lockstep {
                    break;
                }
                after_job = true;
            }
        });
    // A lock taken over from the live preview or the last pass: until its first answer arrives
    // the state is "waiting for the AI", not "choose an object".
    let holds_lock = state.holds_lock();
    Self {
            state,
            slot,
            replies,
            epoch: 0,
            latest: None,
            pending_prompt: holds_lock,
            first_index: None,
            index_offset: 0,
            min_iou: PostprocessConfig::default().min_iou,
            held: 0,
            masked: 0,
            stats: LiveStats::default(),
            pace: Pace::default(),
            recent_rgb: VecDeque::with_capacity(8),
            answers: VecDeque::new(),
            eroded_cache: None,
            pending_events: Vec::new(),
            next_mask_seq: 0,
            last_recorded_seq: None,
            delayed: VecDeque::new(),
            basis: TrackBasis::Object,
            tracking_started: false,
            basis_auto: false,
            lock_inherited: false,
            inherited_lock: None,
            wait_inherited: holds_lock,
        }
    }

    /// What the tracker will register of the frames gated from now on.
    pub fn set_basis(&mut self, basis: TrackBasis) {
        self.basis = basis;
    }

    /// Whether the basis set for the next frame was chosen by the automatic setting (the HUD says so).
    pub fn set_basis_auto(&mut self, auto: bool) {
        self.basis_auto = auto;
    }

    /// Whether the tracker already followed this pass (a pose history that was dropped after a
    /// loss still counts): a stale mask that cannot be warped then holds fusion back.
    pub fn set_tracking_started(&mut self, started: bool) {
        self.tracking_started = started;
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

    /// Takes one answer of the helper: counts a picture that waited, samples the AI's time for the
    /// pace, and applies the answer.
    fn take_helper_reply(&mut self, msg: HelperReply) {
        if msg.waited && matches!(&msg.reply, Reply::Mask(_)) {
            self.stats.frames_waited += 1;
        }
        if let Reply::Mask(out) = &msg.reply {
            if out.timings.total_ms > 0.0 {
                // The model's total_ms leaves out the work run_job does around the call (the mask
                // anchor, measured in anchor_ms): the helper is busy for both, so the pace counts
                // both. With total_ms alone, an AI whose real per-picture time exceeds the picture
                // distance still looks like it keeps up — every picture would wait, the masks
                // would get older, and the pace would never switch off. (The whole-job wall time
                // cannot be sampled here: the stand-in tests must control the sampled times, and a
                // wall clock would make them depend on machine load.)
                self.pace_ai_answered(out.timings.total_ms + out.anchor_ms);
            }
        }
        self.take_reply(msg.epoch, msg.reply);
    }

    /// A picture arrived: sample the distance to the previous one and update the wait decision.
    fn pace_picture_arrived(&mut self, timestamp_ms: u64) {
        if timestamp_ms > 0 {
            if self.pace.last_ts_ms > 0 {
                let gap = timestamp_ms.saturating_sub(self.pace.last_ts_ms);
                if gap > 0 {
                    if self.pace.gap_ms.len() == PACE_WINDOW {
                        self.pace.gap_ms.pop_front();
                    }
                    self.pace.gap_ms.push_back(gap as f32);
                }
            }
            self.pace.last_ts_ms = timestamp_ms;
        }
        self.pace_update_allowed();
    }

    /// The AI answered: sample its reported time for this picture.
    fn pace_ai_answered(&mut self, total_ms: f32) {
        if total_ms <= 0.0 {
            return; // not measured (a stand-in reports 0)
        }
        if self.pace.warmup_left > 0 {
            self.pace.warmup_left -= 1;
            return;
        }
        if self.pace.ai_ms.len() == PACE_WINDOW {
            self.pace.ai_ms.pop_front();
        }
        self.pace.ai_ms.push_back(total_ms);
        self.pace_update_allowed();
    }

    fn pace_mean(window: &VecDeque<f32>) -> Option<f32> {
        (!window.is_empty()).then(|| window.iter().sum::<f32>() / window.len() as f32)
    }

    /// The middle of the gap window (the mean of the two middle values). A single long gap — a
    /// pause, a hiccup — must not read as "the scanner slowed down": with the mean it would
    /// inflate the estimate for the next eight pictures, and a slow AI would look like it keeps
    /// up, so pictures would wait and its masks would get older than today's behaviour (no
    /// waiting). The AI side keeps the mean on purpose: one slow answer turns waiting off, which
    /// is the safe direction.
    fn pace_gap_estimate(window: &VecDeque<f32>) -> Option<f32> {
        if window.is_empty() {
            return None;
        }
        let mut sorted: Vec<f32> = window.iter().copied().collect();
        sorted.sort_by(f32::total_cmp);
        let mid = sorted.len() / 2;
        Some(if sorted.len() % 2 == 1 { sorted[mid] } else { (sorted[mid - 1] + sorted[mid]) / 2.0 })
    }

    /// The two limits: waiting starts only with headroom and stops as soon as the average no longer
    /// fits. Between them the state stays, so a value hovering at the edge cannot flap.
    fn pace_update_allowed(&mut self) {
        let (Some(ai), Some(gap)) = (Self::pace_mean(&self.pace.ai_ms), Self::pace_gap_estimate(&self.pace.gap_ms)) else {
            return;
        };
        if self.pace.allowed {
            if ai >= gap * PACE_EXIT_SHARE {
                self.pace.allowed = false;
                // Not keeping up: exactly today's behaviour, and no picture waits.
                self.drop_waiting();
            }
        } else if self.pace.ai_ms.len() >= PACE_MIN_SAMPLES && self.pace.gap_ms.len() >= PACE_MIN_SAMPLES && ai <= gap * PACE_ENTER_SHARE {
            self.pace.allowed = true;
        }
    }

    /// Whether a plain picture may wait for the AI right now.
    fn pace_allows_wait(&self) -> bool {
        #[cfg(test)]
        if self.state.force_no_wait.load(Ordering::SeqCst) {
            return false;
        }
        self.pace.allowed
    }

    /// Drops the picture waiting for the AI, if any, and counts it as skipped: it arrived while the
    /// AI was busy and never reaches it. Called when the picture became worthless (a reset, a pause,
    /// AI Object off, the pace turning). Never more than one picture can be waiting.
    ///
    /// A job that carries a user request (a click, box or reset) is never dropped here: it went
    /// through as `Sent::Ok` and its prompt is already recorded, so destroying it would lose the
    /// request while the runner believes it is on its way. The worker calls this in the same
    /// iteration that handed a click over (a pause drops the waiting picture), and the click would
    /// never reach the AI. Such a job runs when the helper is free; an answer of an older lock is
    /// dropped by the epoch.
    pub fn drop_waiting(&mut self) {
        let mut st = lock(&self.slot.state);
        if st.waiting.as_ref().is_some_and(|j| j.actions.is_empty() && !j.reset) {
            st.waiting = None;
            self.stats.frames_skipped_busy += 1;
        }
    }

    /// Tests: the device frame of the picture waiting for the AI, if any.
    #[cfg(test)]
    pub fn waiting_device_index(&self) -> Option<u64> {
        lock(&self.slot.state).waiting.as_ref().map(|j| j.device_index)
    }

    /// Tests: whether one picture may wait right now.
    #[cfg(test)]
    pub fn pace_allowed(&self) -> bool {
        self.pace.allowed
    }

    /// Tests: keeps the slot (to check after the runner is gone that it was closed and emptied).
    #[cfg(test)]
    pub fn slot_handle(&self) -> Arc<JobSlot> {
        Arc::clone(&self.slot)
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
            self.stats.frames_chained += u64::from(out.timings.chained);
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
            Reply::Mask(mut out) => {
                self.pending_prompt = false;
                out.seq = self.next_mask_seq;
                self.next_mask_seq += 1;
                // (A correction is made on a picture shown earlier: the answers since are of the
                // object before it.)
                while self.answers.back().is_some_and(|a| a.device_index >= out.device_index) {
                    self.answers.pop_back();
                }
                if self.answers.len() == ANSWERS_KEPT {
                    self.answers.pop_front();
                }
                self.answers.push_back(Answer {
                    device_index: out.device_index,
                    timestamp_ms: out.timestamp_ms,
                    good: out.tracking && out.iou >= self.min_iou,
                    iou: out.iou,
                    mask: Arc::clone(&out.mask),
                });
                self.latest = Some(Ok(out));
            }
            Reply::Failed(e) => {
                self.pending_prompt = false;
                self.answers.clear();
                // A click the AI could not use has chosen nothing: the next pass must not start with it.
                if !lock(&self.state.memo).locked {
                    lock(&self.state.lock_prompts).clear();
                }
                self.latest = Some(Err(e));
            }
            Reply::Idle => {}
        }
    }

    /// Hands the AI this frame's colour image with whatever the user asked since the last one,
    /// and takes its newest answer. Call once per frame, before [`Self::gate`].
    pub fn step(&mut self, device_index: u64, timestamp_ms: u64, rgb: Option<&RgbImage>) {
        if !self.state.is_enabled() {
            self.latest = None;
            self.pending_prompt = false;
            self.recent_rgb.clear();
            self.answers.clear();
            self.eroded_cache = None;
            self.delayed.clear();
            // AI Object is off: no picture waits, and the pace starts over when it comes back on.
            self.drop_waiting();
            self.pace.gap_ms.clear();
            self.pace.last_ts_ms = 0;
            self.pace.allowed = false;
            return;
        }
        let lockstep = self.state.lockstep.load(Ordering::SeqCst);
        while let Ok(msg) = self.replies.try_recv() {
            self.take_helper_reply(msg);
        }
        // Tests: an answer that is not due yet stays with the helper.
        while self.delayed.front().is_some_and(|(due, _, _, _)| *due <= device_index) {
            if let Some((_, epoch, waited, reply)) = self.delayed.pop_front() {
                self.take_helper_reply(HelperReply { epoch, waited, reply });
            }
        }
        let (actions, reset) = {
            let mut p = lock(&self.state.pending);
            (std::mem::take(&mut p.actions), std::mem::take(&mut p.reset))
        };
        if reset {
            self.epoch += 1;
            self.latest = None;
            self.answers.clear();
            self.pending_prompt = false;
            self.wait_inherited = false;
            self.eroded_cache = None;
            // A picture waiting for the AI belongs to the old lock: it is worthless now.
            self.drop_waiting();
        }
        if let Some(img) = rgb {
            if self.recent_rgb.back().is_none_or(|(idx, _, _)| *idx != device_index) {
                if self.recent_rgb.len() >= 8 {
                    self.recent_rgb.pop_front();
                }
                self.recent_rgb.push_back((device_index, timestamp_ms, img.clone()));
            }
        }
        let Some(rgb) = rgb else {
            // No colour image this frame: the request waits for the next one.
            if !actions.is_empty() || reset {
                lock(&self.state.pending).requeue(actions, reset);
            }
            return;
        };
        // A picture arrived: measure the distance to the previous one for the wait decision.
        self.pace_picture_arrived(timestamp_ms);
        #[cfg(test)]
        if self.state.sim_lag_frames.load(Ordering::SeqCst) > 0 && !self.delayed.is_empty() {
            // The simulated AI is still busy with an earlier frame: what was asked waits for it,
            // as it does with a real one (`frames_skipped_busy`).
            self.stats.frames_skipped_busy += 1;
            if !actions.is_empty() || reset {
                lock(&self.state.pending).requeue(actions, reset);
            }
            return;
        }
        // A capture that continues a lock the preview made starts its record with that lock, so the
        // post-scan tool can seed from it. The click's coordinates lie on the object in the
        // preview's frame; the scanner may have moved since, so the record gets a point of the
        // object's mask in the capture's own frame as soon as there is one
        // ([`Self::resolve_inherited_lock`]).
        if !self.lock_inherited {
            self.lock_inherited = true;
            let makes_own_lock = actions.iter().any(|a| matches!(a.action, LiveAction::Include { .. } | LiveAction::Box { .. }));
            if !makes_own_lock && !reset {
                let prompts = lock(&self.state.lock_prompts).clone();
                if !prompts.is_empty() {
                    self.inherited_lock = Some((prompts, 0));
                }
            }
        }
        let wants_prompt = actions.iter().any(|a| matches!(a.action, LiveAction::Include { .. } | LiveAction::Box { .. }));
        if wants_prompt || reset {
            // A lock of this stream's own replaces the inherited one.
            self.inherited_lock = None;
            self.wait_inherited = false;
        }
        if wants_prompt {
            // A new lock: the old object's masks are no longer valid for the frames to come.
            self.epoch += 1;
            self.eroded_cache = None;
        }
        // Map a prompt click/box back to the exact displayed frame when still in our short ring buffer.
        let target_id = actions.iter().rev().find_map(|a| a.target_frame);
        let (job_dev_idx, job_ts_ms, job_rgb, clone_ms) = if let Some((tid, tts, trgb)) =
            target_id.and_then(|tf| self.recent_rgb.iter().rev().find(|(id, _, _)| *id == tf))
        {
            let t_clone = Instant::now();
            let c = trgb.clone();
            (*tid, *tts, c, t_clone.elapsed().as_secs_f32() * 1000.0)
        } else {
            let t_clone = Instant::now();
            let c = rgb.clone();
            (device_index, timestamp_ms, c, t_clone.elapsed().as_secs_f32() * 1000.0)
        };
        self.stats.clone_sum_ms += clone_ms as f64;
        self.stats.clone_count += 1;
        let job = Job {
            index: self.map_index(device_index),
            device_index: job_dev_idx,
            timestamp_ms: job_ts_ms,
            rgb: job_rgb,
            actions,
            reset,
            epoch: self.epoch,
        };
        let dispatched_prompt = if job.reset || !job.actions.is_empty() {
            Some((job.device_index, job.timestamp_ms, job.reset, job.actions.clone()))
        } else {
            None
        };
        // Where the picture goes: to the helper directly, into the one waiting slot, or back.
        let action_job = job.reset || !job.actions.is_empty();
        let may_wait = !action_job && self.pace_allows_wait();
        let sent = {
            let mut st = lock(&self.slot.state);
            if st.closed {
                Sent::Gone
            } else if lockstep {
                // Tests: each frame is segmented before it is processed. Hand the picture over and
                // wait until the helper has taken it (a blocking send, as before).
                debug_assert!(st.waiting.is_none(), "lockstep hands over one picture at a time");
                st.waiting = Some(job);
                self.slot.cv.notify_one();
                while st.waiting.is_some() && !st.closed {
                    st = self.slot.cv.wait(st).unwrap_or_else(|e| e.into_inner());
                }
                if st.closed {
                    Sent::Gone
                } else {
                    Sent::Ok
                }
            } else if action_job {
                // A click, box or reset goes exactly as before: through only while the helper waits
                // for a picture, otherwise back to travel with the next one. So a new lock never
                // finds a waiting picture of the old one (the slot is empty when it gets through).
                if st.waiting.is_none() && st.helper_waiting {
                    st.waiting = Some(job);
                    self.slot.cv.notify_one();
                    Sent::Ok
                } else {
                    Sent::Busy(job)
                }
            } else if st.waiting.is_some() {
                if may_wait && !st.helper_waiting {
                    // One picture waits already: the newer one takes its place, so the AI keeps
                    // working on the newest picture; the older one never reaches the AI.
                    st.waiting = Some(job);
                    self.slot.cv.notify_one();
                    Sent::Replaced
                } else {
                    Sent::Busy(job)
                }
            } else if st.helper_waiting {
                st.waiting = Some(job);
                self.slot.cv.notify_one();
                Sent::Ok
            } else if may_wait {
                // The AI is busy but keeps up: this one picture may wait for it.
                st.waiting = Some(job);
                self.slot.cv.notify_one();
                Sent::Ok
            } else {
                Sent::Busy(job)
            }
        };
        match sent {
            Sent::Ok => {
                if let Some((fidx, ts, is_reset, sent_actions)) = dispatched_prompt {
                    use scancraft_io::live_mask::{LiveMaskEvent, PromptKind};
                    if is_reset {
                        lock(&self.state.lock_prompts).clear();
                        self.pending_events.push(LiveMaskEvent::Prompt {
                            segment: 0,
                            frame_index: fidx,
                            timestamp_ms: ts,
                            kind: PromptKind::Reset,
                            coords: [0.0; 4],
                        });
                    }
                    for pa in sent_actions {
                        let (kind, coords) = match pa.action {
                            LiveAction::Include { nx, ny } => (PromptKind::Include, [nx, ny, 0.0, 0.0]),
                            LiveAction::Exclude { nx, ny } => (PromptKind::Exclude, [nx, ny, 0.0, 0.0]),
                            LiveAction::Box { nx0, ny0, nx1, ny1 } => (PromptKind::Box, [nx0, ny0, nx1, ny1]),
                        };
                        {
                            // A new lock replaces the prompts of the old one; corrections add to it.
                            let mut lp = lock(&self.state.lock_prompts);
                            if matches!(kind, PromptKind::Include | PromptKind::Box) {
                                lp.clear();
                            }
                            lp.push(LockPrompt { kind, coords, frame_index: fidx, timestamp_ms: ts });
                        }
                        self.pending_events.push(LiveMaskEvent::Prompt {
                            segment: 0,
                            frame_index: fidx,
                            timestamp_ms: ts,
                            kind,
                            coords,
                        });
                    }
                }
                if wants_prompt {
                    self.latest = None;
                    self.answers.clear();
                    self.pending_prompt = true;
                }
                if lockstep {
                    if let Ok(msg) = self.replies.recv_timeout(Duration::from_secs(10)) {
                        #[cfg(test)]
                        let lag = self.state.sim_lag_frames.load(Ordering::SeqCst);
                        #[cfg(not(test))]
                        let lag = 0u64;
                        if lag > 0 {
                            self.delayed.push_back((device_index + lag, msg.epoch, msg.waited, msg.reply));
                        } else {
                            self.take_helper_reply(msg);
                        }
                    }
                }
            }
            Sent::Replaced => {
                // The older waiting picture never reaches the AI: it arrived while the AI was busy.
                self.stats.frames_skipped_busy += 1;
            }
            // The AI is still busy with the last frame: the request is not lost, it goes with
            // the next one.
            Sent::Busy(job) => {
                self.stats.frames_skipped_busy += 1;
                if wants_prompt {
                    self.epoch -= 1;
                    // The user chose a new object: a picture waiting for the AI belongs to the old
                    // one and is worthless now. Dropping it also lets the helper go idle after its
                    // current call, so the new lock travels with the next picture one AI time
                    // earlier instead of behind the old lock's picture. (drop_waiting never
                    // destroys a job that carries a request of its own.)
                    self.drop_waiting();
                }
                if !job.actions.is_empty() || job.reset {
                    lock(&self.state.pending).requeue(job.actions, job.reset);
                }
            }
            Sent::Gone => {}
        }
    }

    /// The newest mask (for the camera view).
    pub fn latest(&self) -> Option<&LiveMaskOutput> {
        self.latest.as_ref().and_then(|r| r.as_ref().ok())
    }

    /// Returns the mask's `device_index` when the current frame differs from the mask's frame
    /// and a pose warp from `frame_index` to `mask.device_index` would refine the cut or track-only
    /// estimate.
    pub fn needs_warp_pose(&self, frame_index: u64, frame_ts_ms: u64) -> Option<u64> {
        let reason = self.hold_reason(frame_index, frame_ts_ms);
        if matches!(reason, None | Some(LivePhase::Lost | LivePhase::Lagging)) {
            let ai = self.latest()?;
            (ai.device_index != frame_index).then_some(ai.device_index)
        } else {
            None
        }
    }

    /// Why a frame may not be fused, or `None` when its mask is good.
    fn hold_reason(&self, frame_index: u64, frame_ts_ms: u64) -> Option<LivePhase> {
        match self.latest.as_ref() {
            None if self.pending_prompt => Some(LivePhase::Locking),
            None => Some(LivePhase::NeedsClick),
            Some(Err(e)) => Some(LivePhase::Unavailable(e.clone())),
            Some(Ok(ai)) if !ai.tracking || ai.iou < self.min_iou => Some(LivePhase::Lost),
            Some(Ok(ai)) if is_lagging(frame_index, frame_ts_ms, ai.device_index, ai.timestamp_ms) => Some(LivePhase::Lagging),
            Some(Ok(_)) => None,
        }
    }

    fn effective_mask(&mut self, ai_device_index: u64, mask: &Arc<Mask2D>, age_frames: u64, warped: bool) -> (Arc<Mask2D>, usize) {
        if !self.state.is_erode_enabled() {
            return (Arc::clone(mask), 0);
        }
        let radius = age_erode_radius(age_frames, warped, mask.width);
        if radius == 0 {
            return (Arc::clone(mask), 0);
        }
        if let Some((cached_idx, cached_r, cached_mask)) = &self.eroded_cache {
            if *cached_idx == ai_device_index && *cached_r == radius {
                return (Arc::clone(cached_mask), radius);
            }
        }
        let eroded = Arc::new(mask.eroded(radius));
        self.eroded_cache = Some((ai_device_index, radius, Arc::clone(&eroded)));
        (eroded, radius)
    }

    /// Cuts `depth` to the locked object (warped into `frame_index` when `rel_sensor_m_from_t` is
    /// given and eroded gently with age), or says the frame must not be fused. Also publishes the
    /// state for the interface. Call once per frame after [`Self::step`].
    pub fn gate(
        &mut self,
        depth: Option<&DepthMap>,
        color: Option<&ColorFrame>,
        frame_index: u64,
        frame_ts_ms: u64,
        cuts_depth: bool,
        rel_sensor_m_from_t: Option<glam::Mat4>,
        mask_depth: Option<&DepthMap>,
    ) -> Gate {
        self.resolve_inherited_lock();
        let mut track_only = None;
        let mut mask_age_for_log = None;
        let mut mask_depth_ms_for_log = None;
        let mut hud_age_ms = None;
        let mut hud_age_frames = None;
        let mut hud_erode_px = 0usize;
        let warped = rel_sensor_m_from_t.is_some();
        let basis = self.basis;

        let has_colour = color.and_then(|c| c.camera.as_deref()).is_some();
        let (phase, masked) = match self.hold_reason(frame_index, frame_ts_ms) {
            // What the stream lacks comes before the mask's own state: a frame without a depth
            // image to cut or without a colour image cannot be masked whatever the AI says, and
            // "click the object" would ask for a click in a colour view that gets no frames.
            _ if !cuts_depth => (LivePhase::NoDepth, None),
            _ if !has_colour => (LivePhase::NoColour, None),
            Some(p) => {
                // A mask that was good once (lost, or too old) still tells where the object is:
                // enough for the tracker, never for fusion. Before the first lock, while locking
                // and when the AI fails there is no such mask.
                if matches!(p, LivePhase::Lost | LivePhase::Lagging) {
                    if let (Some(d), Some(cam), Some(ai)) = (depth, color.and_then(|c| c.camera.as_deref()), self.latest.as_ref().and_then(|r| r.as_ref().ok())) {
                        let mask = Arc::clone(&ai.mask);
                        let t0 = Instant::now();
                        track_only = mask_depth_map_warped(d, cam, &mask, rel_sensor_m_from_t, mask_depth);
                        let dt = t0.elapsed().as_secs_f32() * 1000.0;
                        self.stats.mask_depth_sum_ms += dt as f64;
                        self.stats.mask_depth_count += 1;
                        mask_depth_ms_for_log = Some(dt);
                    }
                }
                (p, None)
            }
            None => match (depth, color.and_then(|c| c.camera.as_deref()), self.latest.as_ref().and_then(|r| r.as_ref().ok())) {
                (None, ..) => (LivePhase::NoDepth, None),
                (Some(_), None, _) => (LivePhase::NoColour, None),
                (Some(d), Some(cam), Some(ai)) => {
                    let ai_dev = ai.device_index;
                    let ai_ts = ai.timestamp_ms;
                    let age = frame_index.saturating_sub(ai_dev);
                    let age_ms = (frame_ts_ms > 0 && ai_ts > 0).then(|| frame_ts_ms.saturating_sub(ai_ts));
                    let raw_mask = Arc::clone(&ai.mask);
                    let (eff_mask, erode_px) = self.effective_mask(ai_dev, &raw_mask, age, warped);
                    hud_erode_px = erode_px;
                    hud_age_frames = Some(age);
                    hud_age_ms = age_ms;

                    let t0 = Instant::now();
                    let cut = mask_depth_map_warped(d, cam, &eff_mask, rel_sensor_m_from_t, mask_depth);
                    let dt = t0.elapsed().as_secs_f32() * 1000.0;
                    self.stats.mask_depth_sum_ms += dt as f64;
                    self.stats.mask_depth_count += 1;
                    mask_depth_ms_for_log = Some(dt);
                    match cut {
                        // A mask older than the frame needs the scanner's (or the object's)
                        // motion since to be placed on it. Where none can be predicted although
                        // the tracker had a pose before (it was lost and its history dropped),
                        // the mask may sit anywhere near the object: it can steer a track-only
                        // frame, never fuse.
                        Some(m) if age > 0 && !warped && self.tracking_started => {
                            track_only = Some(m);
                            (LivePhase::Lagging, None)
                        }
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
                phase.count_in(&mut self.stats.held_by_reason);
            }
        }
        log::debug!(
            "live_ai gate frame={} phase={:?} age={:?} warped={} erode={} mask_depth_ms={:?}",
            frame_index,
            phase,
            mask_age_for_log,
            warped,
            hud_erode_px,
            mask_depth_ms_for_log
        );
        let mask_snapshot = self.latest().map(|ai| {
            (
                ai.seq,
                ai.device_index,
                ai.timestamp_ms,
                ai.tracking,
                ai.iou,
                ai.provider.clone(),
                ai.timings.total_ms,
                Arc::clone(&ai.mask),
            )
        });
        let used_mask = masked.is_some() || track_only.is_some();
        let (iou, provider, sam_ms, gate_mask) = match mask_snapshot {
            Some((seq, ai_dev, ai_ts, ai_tracking, ai_iou, ai_prov, ai_ms, ai_mask)) => {
                if hud_age_frames.is_none() {
                    hud_age_frames = Some(frame_index.saturating_sub(ai_dev));
                    hud_age_ms = (frame_ts_ms > 0 && ai_ts > 0).then(|| frame_ts_ms.saturating_sub(ai_ts));
                }
                // A mask is recorded the first time a frame uses it. Its number (not its device
                // frame) is what the gate names: a new click on a frame the AI already answered
                // makes a second mask of that frame.
                if used_mask && self.last_recorded_seq != Some(seq) {
                    self.last_recorded_seq = Some(seq);
                    self.pending_events.push(scancraft_io::live_mask::LiveMaskEvent::Mask {
                        segment: 0,
                        seq,
                        device_index: ai_dev,
                        timestamp_ms: ai_ts,
                        tracking: ai_tracking,
                        iou: ai_iou,
                        width: ai_mask.width,
                        height: ai_mask.height,
                        mask_rle: scancraft_io::live_mask::encode_mask_rle(&ai_mask.data),
                    });
                }
                (Some(ai_iou), Some(ai_prov), Some(ai_ms), used_mask.then_some((seq, ai_dev)))
            }
            None => (None, None, None, None),
        };
        let decision = if masked.is_some() {
            scancraft_io::live_mask::GateDecision::Masked
        } else if track_only.is_some() {
            scancraft_io::live_mask::GateDecision::TrackOnly
        } else {
            scancraft_io::live_mask::GateDecision::Hold
        };
        let (mask_seq, mask_dev_id) = gate_mask.unwrap_or((scancraft_io::live_mask::NO_MASK_SEQ, 0));
        self.pending_events.push(scancraft_io::live_mask::LiveMaskEvent::Gate {
            segment: 0,
            frame_index,
            decision,
            mask_device_index: mask_dev_id,
            mask_seq,
            erode_px: hud_erode_px.min(u8::MAX as usize) as u8,
            basis: self.basis,
        });
        let (held, masked_frames) = (self.held, self.masked);
        self.state.set_hud(|h| {
            *h = LiveHud {
                phase,
                iou,
                provider,
                held_frames: held,
                masked_frames,
                mask_age_ms: hud_age_ms,
                mask_age_frames: hud_age_frames,
                sam_ms,
                erode_px: hud_erode_px,
                basis: (used_mask).then_some(basis),
                basis_auto: self.basis_auto,
            };
        });
        match (masked, track_only) {
            (Some(m), _) => Gate::Masked(m),
            (None, Some(m)) => Gate::TrackOnly(m),
            (None, None) => Gate::Hold,
        }
    }

    /// Where the object is on a frame that waits for the AI, which answers only every few pictures:
    /// on a frame between two answers it is where both see it. An object that is turned leaves a
    /// strip on either side of one answer alone, and what lies there is the still background, which
    /// would hold the pose (`docs/reports/2026-12-26-hand-turned-ai-mask.md`).
    pub fn object_on(&self, frame_index: u64) -> ObjectOn {
        match self.latest.as_ref() {
            Some(Err(e)) => return ObjectOn::Hold(LivePhase::Unavailable(e.clone())),
            None if !self.pending_prompt => return ObjectOn::Hold(LivePhase::NeedsClick),
            _ => {}
        }
        let after = self.answers.partition_point(|a| a.device_index < frame_index);
        let Some(next) = self.answers.get(after) else { return ObjectOn::Wait };
        if next.device_index == frame_index {
            return if next.good { ObjectOn::Mask(Arc::clone(&next.mask), next.iou, 0) } else { ObjectOn::Hold(LivePhase::Lost) };
        }
        let Some(before) = after.checked_sub(1).map(|i| &self.answers[i]) else {
            // Before the first answer of this run. With a lock taken over from the preview or
            // the last pass the object was chosen long ago: the frame waits for the AI (and is
            // dropped as lagging when the wait grows too long), not as "choose an object".
            return if self.wait_inherited { ObjectOn::Wait } else { ObjectOn::Hold(LivePhase::NeedsClick) };
        };
        if is_lagging(next.device_index, next.timestamp_ms, before.device_index, before.timestamp_ms) {
            return ObjectOn::Hold(LivePhase::Lagging);
        }
        if !before.good || !next.good || before.mask.data.len() != next.mask.data.len() {
            return ObjectOn::Hold(LivePhase::Lost);
        }
        let data = before.mask.data.iter().zip(&next.mask.data).map(|(a, b)| *a.min(b)).collect();
        ObjectOn::Mask(Arc::new(Mask2D { width: next.mask.width, height: next.mask.height, data }), before.iou.min(next.iou), next.device_index - frame_index)
    }

    /// Records what a frame that waited was used with, and counts it. Its mask is stored as one of
    /// the frame's own, so a replay needs no rule about answers.
    pub fn settle(&mut self, frame_index: u64, frame_ts_ms: u64, object: Result<(&Mask2D, f32, u64), LivePhase>) {
        use scancraft_io::live_mask::{GateDecision, LiveMaskEvent, NO_MASK_SEQ};
        self.resolve_inherited_lock();
        let (decision, mask_seq) = match object {
            Ok((mask, iou, age)) => {
                let seq = self.next_mask_seq;
                self.next_mask_seq += 1;
                self.stats.mask_age_sum += age;
                self.stats.mask_age_max = self.stats.mask_age_max.max(age);
                self.pending_events.push(LiveMaskEvent::Mask {
                    segment: 0,
                    seq,
                    device_index: frame_index,
                    timestamp_ms: frame_ts_ms,
                    tracking: true,
                    iou,
                    width: mask.width,
                    height: mask.height,
                    mask_rle: scancraft_io::live_mask::encode_mask_rle(&mask.data),
                });
                self.masked += 1;
                self.stats.mask_age_count += 1;
                (GateDecision::Masked, seq)
            }
            Err(phase) => {
                self.held += 1;
                phase.count_in(&mut self.stats.held_by_reason);
                (GateDecision::Hold, NO_MASK_SEQ)
            }
        };
        self.pending_events.push(LiveMaskEvent::Gate { segment: 0, frame_index, decision, mask_device_index: frame_index, mask_seq, erode_px: 0, basis: TrackBasis::Object });
        let (held, masked) = (self.held, self.masked);
        self.state.set_hud(|h| {
            h.held_frames = held;
            h.masked_frames = masked;
            h.basis = Some(TrackBasis::Object);
            h.basis_auto = false;
        });
    }

    /// Writes the inherited lock (the preview's) into the record once the runner has a mask of its
    /// own: an Include prompt at the deepest point of that mask, stamped with the frame the mask
    /// answers, so the post-scan tool seeds on the object where it is in the capture. Without such
    /// a mask after [`INHERITED_LOCK_WAIT_FRAMES`] frames the preview's prompts are written as they
    /// were made, stamped with the frame and time they were made on.
    fn resolve_inherited_lock(&mut self) {
        use scancraft_io::live_mask::{LiveMaskEvent, PromptKind};
        let Some((prompts, waited)) = self.inherited_lock.take() else { return };
        let min_iou = self.min_iou;
        let placed = self
            .latest()
            .filter(|ai| ai.tracking && ai.iou >= min_iou)
            .and_then(|ai| deepest_point(&ai.mask).map(|(nx, ny)| (ai.device_index, ai.timestamp_ms, nx, ny)));
        if let Some((frame_index, timestamp_ms, nx, ny)) = placed {
            self.pending_events.push(LiveMaskEvent::Prompt { segment: 0, frame_index, timestamp_ms, kind: PromptKind::Include, coords: [nx, ny, 0.0, 0.0] });
        } else if waited + 1 >= INHERITED_LOCK_WAIT_FRAMES {
            for lp in prompts {
                self.pending_events.push(LiveMaskEvent::Prompt { segment: 0, frame_index: lp.frame_index, timestamp_ms: lp.timestamp_ms, kind: lp.kind, coords: lp.coords });
            }
        } else {
            self.inherited_lock = Some((prompts, waited + 1));
        }
    }

    /// Records the time spent building the inset overlay for capture summary statistics.
    pub fn record_overlay_ms(&mut self, overlay_ms: f32) {
        self.stats.overlay_sum_ms += overlay_ms as f64;
        self.stats.overlay_count += 1;
    }

    /// Drains recorded prompt, mask, and gate events since the last call, stamped with `segment`.
    pub fn take_recorded_events(&mut self, segment: u32) -> Vec<scancraft_io::live_mask::LiveMaskEvent> {
        let mut out = std::mem::take(&mut self.pending_events);
        for ev in &mut out {
            match ev {
                scancraft_io::live_mask::LiveMaskEvent::Prompt { segment: s, .. }
                | scancraft_io::live_mask::LiveMaskEvent::Mask { segment: s, .. }
                | scancraft_io::live_mask::LiveMaskEvent::Gate { segment: s, .. } => *s = segment,
            }
        }
        out
    }

    /// Timing and hold summary of the live AI mask in this runner, when it saw any frames.
    pub fn summary(&self) -> Option<LiveAiSummary> {
        (self.masked + self.held + self.stats.frames_segmented > 0).then(|| self.stats.to_summary())
    }

    /// Publishes the phase of a stream that has no depth to cut (Live Preview): same states,
    /// without counting frames.
    pub fn publish_preview(&mut self, frame_index: u64, frame_ts_ms: u64) {
        let phase = self.hold_reason(frame_index, frame_ts_ms).unwrap_or(LivePhase::Tracking);
        let (iou, provider, age_frames, age_ms, sam_ms) = match self.latest() {
            Some(ai) => (
                Some(ai.iou),
                Some(ai.provider.clone()),
                Some(frame_index.saturating_sub(ai.device_index)),
                (frame_ts_ms > 0 && ai.timestamp_ms > 0).then(|| frame_ts_ms.saturating_sub(ai.timestamp_ms)),
                Some(ai.timings.total_ms),
            ),
            None => (None, None, None, None, None),
        };
        self.state.set_hud(|h| {
            h.phase = phase;
            h.iou = iou;
            h.provider = provider;
            h.mask_age_frames = age_frames;
            h.mask_age_ms = age_ms;
            h.sam_ms = sam_ms;
            h.erode_px = 0;
        });
    }
}

impl Drop for LiveAiRunner {
    fn drop(&mut self) {
        // The stream is over: the helper must not wait for a picture that never comes. A picture
        // already handed over stays in the slot: the helper takes a waiting picture before it
        // looks at `closed`, so it still runs this one and then exits (its answer dies with this
        // runner). Dropping the picture here instead could lose a click: a preview that restarts
        // (the large picture does) drops its runner right after handing the click over, and the
        // next runner would never see it.
        let mut st = lock(&self.slot.state);
        st.closed = true;
        self.slot.cv.notify_all();
    }
}

/// Why the live AI mask cannot work in a scan with `config` on a scanner with `caps` (`None`: it
/// can), decided before the start: the scanner says whether the scan delivers colour frames
/// (`ScannerCapabilities::scan_color_refusal`), the pipeline whether the mode has a depth image to
/// cut (`scancraft_pipeline::live_mask_can_cut`). Such a pass is captured unmasked
/// (`LivePhase::PassOff`) instead of holding every frame; the text follows a "·".
pub fn mask_off_reason(caps: Option<&scancraft_driver::ScannerCapabilities>, config: &scancraft_driver::ScanConfig) -> Option<String> {
    if let Some(why) = caps.and_then(|c| c.scan_color_refusal(config)) {
        return Some(why);
    }
    no_cut_reason(config)
}

/// Why the mask cannot cut what a scan with `config` measures, or `None` when it can.
pub fn no_cut_reason(config: &scancraft_driver::ScanConfig) -> Option<String> {
    (!scancraft_pipeline::live_mask_can_cut(config)).then(|| match config.light {
        scancraft_driver::LightSource::HybridHd if config.turntable_mode.is_turntable() => "Hybrid HD can follow an object only without a turntable".to_string(),
        scancraft_driver::LightSource::HybridHd => "Hybrid HD can follow an object only with Feature or Color tracking".to_string(),
        light => format!("{} gives no depth image to cut", light.label()),
    })
}

fn is_lagging(frame_index: u64, frame_ts_ms: u64, ai_index: u64, ai_ts_ms: u64) -> bool {
    if frame_ts_ms > 0 && ai_ts_ms > 0 {
        frame_ts_ms.saturating_sub(ai_ts_ms) >= MAX_MASK_LAG_MS
    } else {
        frame_index.saturating_sub(ai_index) >= MAX_MASK_LAG_FRAMES
    }
}

/// Border erosion of a mask that answers the frame itself, px (at 640 px width).
const AGE0_ERODE_PX: usize = 2;

/// Frames a capture waits for its own mask before it records the preview's lock as it was made.
const INHERITED_LOCK_WAIT_FRAMES: u32 = 30;

/// A point well inside the mask, as fractions of the image (`LiveAction::Include`): the pixel
/// farthest from the border of the mask (3-4 chamfer distance; the image edge counts as border).
/// `None` for an empty mask.
pub(crate) fn deepest_point(mask: &Mask2D) -> Option<(f32, f32)> {
    let (w, h) = (mask.width as usize, mask.height as usize);
    if w < 2 || h < 2 || mask.data.len() != w * h {
        return None;
    }
    let mut d: Vec<u32> = mask.data.iter().map(|&v| if v > 127 { u32::MAX / 2 } else { 0 }).collect();
    let at = |d: &[u32], x: isize, y: isize| -> u32 {
        if x < 0 || y < 0 || x >= w as isize || y >= h as isize {
            0
        } else {
            d[y as usize * w + x as usize]
        }
    };
    for y in 0..h as isize {
        for x in 0..w as isize {
            let i = y as usize * w + x as usize;
            if d[i] == 0 {
                continue;
            }
            d[i] = d[i].min(at(&d, x - 1, y) + 3).min(at(&d, x, y - 1) + 3).min(at(&d, x - 1, y - 1) + 4).min(at(&d, x + 1, y - 1) + 4);
        }
    }
    for y in (0..h as isize).rev() {
        for x in (0..w as isize).rev() {
            let i = y as usize * w + x as usize;
            if d[i] == 0 {
                continue;
            }
            d[i] = d[i].min(at(&d, x + 1, y) + 3).min(at(&d, x, y + 1) + 3).min(at(&d, x + 1, y + 1) + 4).min(at(&d, x - 1, y + 1) + 4);
        }
    }
    let mut best = (0u32, 0usize);
    for (i, &v) in d.iter().enumerate() {
        if v > best.0 {
            best = (v, i);
        }
    }
    (best.0 > 0).then(|| ((best.1 % w) as f32 / (w - 1) as f32, (best.1 / w) as f32 / (h - 1) as f32))
}

/// Mask border erosion radius in pixels for `age_frames` (`0` when fresh).
pub fn age_erode_radius(age_frames: u64, warped: bool, mask_width: u32) -> usize {
    let scale = (mask_width / 640).max(1) as usize;
    let base = if age_frames == 0 {
        AGE0_ERODE_PX
    } else if warped {
        ((age_frames + 1) / 2).min(3) as usize
    } else {
        (age_frames * 2).min(8) as usize
    };
    base * scale
}

/// Precomputes the rigid transforms taking frame `t`'s depth optical coordinates directly into
/// mask frame `m`'s depth optical coordinates and mask frame `m`'s colour optical coordinates.
fn depth_optical_to_mask_transforms(
    cam: &scancraft_core::ColorCamera,
    rel_sensor_m_from_t: Option<glam::Mat4>,
) -> (glam::Mat3, glam::Vec3, glam::Mat3, glam::Vec3) {
    match rel_sensor_m_from_t {
        None => (glam::Mat3::IDENTITY, glam::Vec3::ZERO, cam.rotation, cam.translation),
        Some(mat) => {
            // optical -> scanner: (x, y, z) -> (x, z, -y)
            let s_from_o = glam::Mat3::from_cols(glam::Vec3::X, -glam::Vec3::Z, glam::Vec3::Y);
            // scanner -> optical: (x, y, z) -> (x, -z, y) = s_from_o^T
            let o_from_s = s_from_o.transpose();
            let r_rel = glam::Mat3::from_mat4(mat);
            let t_rel = mat.w_axis.truncate();
            let opt_rot = o_from_s * r_rel * s_from_o;
            let opt_trans = o_from_s * t_rel;
            let col_rot = cam.rotation * opt_rot;
            let col_trans = cam.rotation * opt_trans + cam.translation;
            (opt_rot, opt_trans, col_rot, col_trans)
        }
    }
}

#[cfg(test)]
fn depth_optical_to_mask_color_transform(
    cam: &scancraft_core::ColorCamera,
    rel_sensor_m_from_t: Option<glam::Mat4>,
) -> (glam::Mat3, glam::Vec3) {
    let (_, _, col_rot, col_trans) = depth_optical_to_mask_transforms(cam, rel_sensor_m_from_t);
    (col_rot, col_trans)
}

/// Keeps only the depth pixels whose colour-image position (warped into the mask's frame when
/// `rel_sensor_m_from_t` is supplied) is inside `mask` and not occluded behind `mask_depth`.
pub fn mask_depth_map_warped(
    depth: &DepthMap,
    cam: &scancraft_core::ColorCamera,
    mask: &Mask2D,
    rel_sensor_m_from_t: Option<glam::Mat4>,
    mask_depth: Option<&DepthMap>,
) -> Option<DepthMap> {
    let k = depth.intrinsics?;
    let (opt_rot, opt_trans, col_rot, col_trans) = depth_optical_to_mask_transforms(cam, rel_sensor_m_from_t);
    let mask_z = rel_sensor_m_from_t.and(mask_depth).and_then(|d| d.intrinsics.map(|km| (d, km)));
    let inv_fx = 1.0 / k.fx;
    let inv_fy = 1.0 / k.fy;
    let no_dist = cam.distortion == [0.0; 5];
    let ck = cam.intrinsics;
    let (mw, mh) = (mask.width as i64, mask.height as i64);
    let (cw, ch) = (cam.width as f32, cam.height as f32);

    let mut masked = depth.data.clone();
    for y in 0..depth.height {
        let dy_norm = (y as f32 - k.cy) * inv_fy;
        let row_off = (y * depth.width) as usize;
        for x in 0..depth.width {
            let idx = row_off + x as usize;
            let raw = masked[idx];
            if raw == 0 {
                continue;
            }
            let z = raw as f32 * depth.scale_mm;
            let optical = glam::Vec3::new((x as f32 - k.cx) * inv_fx * z, dy_norm * z, z);
            let mut keep = true;
            if let Some((md, km)) = mask_z {
                let m_opt = opt_rot * optical + opt_trans;
                if m_opt.z <= 1e-3 {
                    keep = false;
                } else {
                    let ux = ((m_opt.x / m_opt.z) * km.fx + km.cx).round() as i64;
                    let vy = ((m_opt.y / m_opt.z) * km.fy + km.cy).round() as i64;
                    if ux >= 0 && vy >= 0 && ux < md.width as i64 && vy < md.height as i64 {
                        let m_raw = md.data[(vy as u32 * md.width + ux as u32) as usize];
                        if m_raw != 0 && m_opt.z > m_raw as f32 * md.scale_mm + 15.0 {
                            keep = false;
                        }
                    }
                }
            }
            if keep {
                let c_pt = col_rot * optical + col_trans;
                keep = if c_pt.z > 1e-3 {
                    let px_opt = if no_dist {
                        let u = (c_pt.x / c_pt.z) * ck.fx + ck.cx;
                        let v = (c_pt.y / c_pt.z) * ck.fy + ck.cy;
                        (u >= 0.0 && v >= 0.0 && u < cw && v < ch).then_some(glam::Vec2::new(u, v))
                    } else {
                        cam.project_color(c_pt)
                    };
                    px_opt.is_some_and(|px| {
                        let (mx, my) = (px.x.round() as i64, px.y.round() as i64);
                        mx >= 0 && my >= 0 && mx < mw && my < mh && mask.is_foreground(mx as u32, my as u32)
                    })
                } else {
                    false
                };
            }
            if !keep {
                masked[idx] = 0;
            }
        }
    }
    Some(DepthMap::new(depth.width, depth.height, depth.scale_mm, masked).with_intrinsics(k))
}

/// Keeps only the depth pixels whose colour-image position is inside the mask.
#[cfg(test)]
pub fn mask_depth_map(depth: &DepthMap, cam: &scancraft_core::ColorCamera, mask: &Mask2D) -> Option<DepthMap> {
    mask_depth_map_warped(depth, cam, mask, None, None)
}

/// Builds an inset-sized RGBA overlay of `live_rgb` tinted by `mask` (warped onto `live_rgb`
/// using `depth` + `rel_sensor_m_from_t` when available).
pub fn build_live_inset_overlay(
    live_rgb: &RgbImage,
    depth: Option<&DepthMap>,
    cam: Option<&scancraft_core::ColorCamera>,
    mask: &Mask2D,
    rel_sensor_m_from_t: Option<glam::Mat4>,
    max_w: usize,
) -> ColorImage {
    let (w, h) = (live_rgb.width as usize, live_rgb.height as usize);
    if w == 0 || h == 0 {
        return ColorImage::example();
    }
    let pw = w.min(max_w.max(1));
    let ph = ((h * pw) / w).max(1);
    let (mw, mh) = (mask.width as usize, mask.height as usize);

    // Optional depth-assisted warp grid at preview resolution: 0 = bg, 1 = fg, 255 = unprojected.
    let mut warped_grid: Option<Vec<u8>> = None;
    if let (Some(mat), Some(d), Some(c)) = (rel_sensor_m_from_t, depth, cam) {
        if let Some(k) = d.intrinsics {
            let mut grid = vec![255u8; pw * ph];
            let (_, _, col_rot, col_trans) = depth_optical_to_mask_transforms(c, Some(mat));
            let inv_fx = 1.0 / k.fx;
            let inv_fy = 1.0 / k.fy;
            let ck = c.intrinsics;
            let cw = c.width as f32;
            let ch = c.height as f32;
            let no_dist = c.distortion == [0.0; 5];
            let sx = pw as f32 / cw.max(1.0);
            let sy = ph as f32 / ch.max(1.0);
            let stride = if d.width >= 640 { 2usize } else { 1usize };
            for y in (0..d.height as usize).step_by(stride) {
                let dy_norm = (y as f32 - k.cy) * inv_fy;
                let row_off = y * d.width as usize;
                for x in (0..d.width as usize).step_by(stride) {
                    let raw = d.data[row_off + x];
                    if raw == 0 {
                        continue;
                    }
                    let z = raw as f32 * d.scale_mm;
                    let opt = glam::Vec3::new((x as f32 - k.cx) * inv_fx * z, dy_norm * z, z);
                    let live_opt = c.depth_optical_to_color(opt);
                    let live_px = if no_dist && live_opt.z > 1e-3 {
                        let u = (live_opt.x / live_opt.z) * ck.fx + ck.cx;
                        let v = (live_opt.y / live_opt.z) * ck.fy + ck.cy;
                        (u >= 0.0 && v >= 0.0 && u < cw && v < ch).then_some(glam::Vec2::new(u, v))
                    } else {
                        c.project_color(live_opt)
                    };
                    let Some(live_px) = live_px else { continue };
                    let px = (live_px.x * sx).round() as isize;
                    let py = (live_px.y * sy).round() as isize;
                    if px < 0 || py < 0 || px >= pw as isize || py >= ph as isize {
                        continue;
                    }
                    let c_m = col_rot * opt + col_trans;
                    let m_px = if no_dist && c_m.z > 1e-3 {
                        let u = (c_m.x / c_m.z) * ck.fx + ck.cx;
                        let v = (c_m.y / c_m.z) * ck.fy + ck.cy;
                        (u >= 0.0 && v >= 0.0 && u < cw && v < ch).then_some(glam::Vec2::new(u, v))
                    } else {
                        c.project_color(c_m)
                    };
                    let fg = m_px.is_some_and(|m_px| {
                        let (mx, my) = (m_px.x.round() as i64, m_px.y.round() as i64);
                        mx >= 0 && my >= 0 && mx < mw as i64 && my < mh as i64 && mask.is_foreground(mx as u32, my as u32)
                    });
                    let cell = &mut grid[py as usize * pw + px as usize];
                    // If multiple depths hit one preview cell, foreground wins over background.
                    if *cell == 255 || fg {
                        *cell = u8::from(fg);
                    }
                }
            }
            warped_grid = Some(grid);
        }
    }

    let ch = live_rgb.channels.max(1) as usize;
    let mut pixels = vec![Color32::BLACK; pw * ph];
    for py in 0..ph {
        let sy = (py * h) / ph;
        let my = ((py * mh) / ph).min(mh.saturating_sub(1)) as u32;
        for px in 0..pw {
            let sx = (px * w) / pw;
            let off = (sy * w + sx) * ch;
            let r = live_rgb.data[off];
            let g = live_rgb.data[off + usize::from(ch >= 3)];
            let b = live_rgb.data[off + 2 * usize::from(ch >= 3)];
            let inside = match &warped_grid {
                Some(grid) => match grid[py * pw + px] {
                    1 => true,
                    0 => false,
                    _ => {
                        let mx = ((px * mw) / pw).min(mw.saturating_sub(1)) as u32;
                        mask.is_foreground(mx, my)
                    }
                },
                None => {
                    let mx = ((px * mw) / pw).min(mw.saturating_sub(1)) as u32;
                    mask.is_foreground(mx, my)
                }
            };
            pixels[py * pw + px] = if inside {
                Color32::from_rgb(
                    ((r as u16 * 65 + 45 * 35) / 100) as u8,
                    ((g as u16 * 65 + 220 * 35) / 100) as u8,
                    ((b as u16 * 65 + 110 * 35) / 100) as u8,
                )
            } else {
                Color32::from_rgb((r as u16 * 45 / 100) as u8, (g as u16 * 45 / 100) as u8, (b as u16 * 45 / 100) as u8)
            };
        }
    }
    ColorImage {
        size: [pw, ph],
        source_size: eframe::egui::vec2(pw as f32, ph as f32),
        pixels,
    }
}

/// The click, Shift/right click or drag on the colour view as an action. `rect` is where the
/// image is drawn; `shift` / `secondary` mark an exclusion; a drag of at least
/// 16 points that is no thin line is a box (a click that slipped is not).
pub fn action_from_gesture(rect: eframe::egui::Rect, start: eframe::egui::Pos2, end: eframe::egui::Pos2, shift: bool, secondary: bool) -> Option<LiveAction> {
    if !rect.contains(start) {
        return None;
    }
    let n = |p: eframe::egui::Pos2| ((p.x - rect.min.x) / rect.width().max(1.0), (p.y - rect.min.y) / rect.height().max(1.0));
    let d = (end - start).abs();
    if d.length() >= 16.0 && d.min_elem() >= 6.0 && !shift && !secondary {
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
        /// Model calls (`add_prompt` and `propagate` together, counted from 0) that panic instead
        /// of answering — for the tests of a panic inside the model.
        pub panic_calls: Vec<usize>,
        /// How many model calls have run (panic-scripted ones count too).
        calls: usize,
    }

    impl Script {
        /// Counts one model call and says whether it is scripted to panic. The caller drops the
        /// lock before panicking, so the script stays usable for the next try.
        fn count_call(&mut self) -> bool {
            let n = self.calls;
            self.calls += 1;
            self.panic_calls.contains(&n)
        }

        /// Scripts the next `n` model calls to panic — a crash while following. The tests clear
        /// `panic_calls` again to let the next click work.
        pub fn panic_next_calls(&mut self, n: usize) {
            self.panic_calls.extend(self.calls..self.calls + n);
        }
    }

    pub struct FakeBackend {
        pub script: Mutex<Script>,
    }

    impl FakeBackend {
        pub fn new(object: [f32; 4]) -> Arc<Self> {
            Arc::new(Self { script: Mutex::new(Script { object, verdicts: Vec::new(), propagated: 0, prompts: Vec::new(), resets: 0, fail_with: None, panic_calls: Vec::new(), calls: 0 }) })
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
                    if s.count_call() {
                        drop(s);
                        panic!("the model crashed");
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
                    if s.count_call() {
                        drop(s);
                        panic!("the model crashed");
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
        for slip in [pos2(209.0, 157.0), pos2(240.0, 153.0)] {
            assert!(matches!(c(action_from_gesture(rect, pos2(200.0, 150.0), slip, false, false)), LiveAction::Include { .. }), "a click that slipped");
        }
        assert!(action_from_gesture(rect, pos2(50.0, 150.0), pos2(200.0, 150.0), false, false).is_none());
    }

    #[test]
    fn every_hold_says_what_the_user_has_to_do() {
        assert_eq!(LivePhase::NeedsClick.message().as_deref(), Some("Drag a box round the object in the colour view to start"));
        assert_eq!(LivePhase::Lost.message().as_deref(), Some("Object lost · show it to the camera or choose it again"));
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
        let out = |device_index, timestamp_ms| LiveMaskOutput {
            seq: 0,
            device_index,
            timestamp_ms,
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
        };
        // A frame that waits for the AI: where the answers before and after it both see the object.
        let answer = |frame, columns: std::ops::Range<usize>, iou| LiveMaskOutput {
            mask: Arc::new(Mask2D { width: 4, height: 4, data: (0..16).map(|i| columns.contains(&(i % 4)) as u8 * 255).collect() }),
            iou,
            ..out(frame, 1_000 + frame * 50)
        };
        let on = |runner: &LiveAiRunner, frame| match runner.object_on(frame) {
            ObjectOn::Mask(m, iou, age) => Ok((m.data[..4].iter().map(|v| *v > 0).collect::<Vec<_>>(), iou, age)),
            ObjectOn::Hold(why) => Err(Some(why)),
            ObjectOn::Wait => Err(None),
        };
        assert_eq!(on(&runner, 3), Err(Some(LivePhase::NeedsClick)));
        runner.pending_prompt = true;
        assert_eq!(on(&runner, 3), Err(None), "the first answer is on its way");
        for a in [answer(4, 0..2, 0.9), answer(8, 1..3, 0.8), answer(12, 1..4, 0.1), answer(16, 0..4, 0.9), answer(33, 0..4, 0.9)] {
            runner.take_reply(runner.epoch, Reply::Mask(a));
        }
        assert_eq!(on(&runner, 3), Err(Some(LivePhase::NeedsClick)), "before the click");
        assert_eq!(on(&runner, 4), Ok((vec![true, true, false, false], 0.9, 0)));
        assert_eq!(on(&runner, 6), Ok((vec![false, true, false, false], 0.8, 2)));
        assert_eq!(on(&runner, 10), Err(Some(LivePhase::Lost)));
        assert_eq!(on(&runner, 12), Err(Some(LivePhase::Lost)));
        assert_eq!(on(&runner, 14), Err(Some(LivePhase::Lost)));
        assert_eq!(on(&runner, 20), Err(Some(LivePhase::Lagging)), "850 ms between the answers");
        assert_eq!(on(&runner, 34), Err(None));
        // A correction on a picture shown earlier takes back what was answered since.
        runner.take_reply(runner.epoch, Reply::Mask(answer(14, 0..1, 0.9)));
        assert_eq!(on(&runner, 16), Err(None));
        assert_eq!(on(&runner, 14), Ok((vec![true, false, false, false], 0.9, 0)));
        runner.take_reply(runner.epoch, Reply::Failed("no".into()));
        assert_eq!(on(&runner, 14), Err(Some(LivePhase::Unavailable("no".into()))));

        runner.latest = Some(Ok(out(10, 0)));
        assert_eq!(runner.hold_reason(10, 0), None);
        assert_eq!(runner.hold_reason(10 + MAX_MASK_LAG_FRAMES - 1, 0), None);
        assert_eq!(runner.hold_reason(10 + MAX_MASK_LAG_FRAMES, 0), Some(LivePhase::Lagging));
        // Time-based lag limit takes precedence when timestamps are present.
        runner.latest = Some(Ok(out(10, 1_000)));
        assert_eq!(runner.hold_reason(30, 1_000 + MAX_MASK_LAG_MS - 1), None);
        assert_eq!(runner.hold_reason(15, 1_000 + MAX_MASK_LAG_MS), Some(LivePhase::Lagging));
        // An IoU below the limit is a lost mask however fresh it is.
        runner.latest = Some(Ok(LiveMaskOutput {
            seq: 0, iou: 0.4, ..out(10, 1_000) }));
        assert_eq!(runner.hold_reason(10, 1_000), Some(LivePhase::Lost));
    }

    #[test]
    fn two_clicks_before_the_helper_is_free_lock_the_newer_object_only() {
        let state = LiveAiState::with_backend(fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7]));
        state.act(LiveAction::Include { nx: 0.1, ny: 0.1 });
        state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        {
            let p = lock(&state.pending);
            assert_eq!(p.actions.len(), 1, "the first click was kept as well");
            assert_eq!(p.actions[0].action, LiveAction::Include { nx: 0.5, ny: 0.5 });
        }
        // An exclusion after the click stays with it; a box replaces both.
        state.act(LiveAction::Exclude { nx: 0.6, ny: 0.5 });
        assert_eq!(lock(&state.pending).actions.len(), 2);
        state.act(LiveAction::Box { nx0: 0.2, ny0: 0.2, nx1: 0.8, ny1: 0.8 });
        assert!(matches!(lock(&state.pending).actions.as_slice(), [PendingAction { action: LiveAction::Box { .. }, .. }]));
        // A busy helper hands its job back: a click made meanwhile wins over the old one.
        let mut p = Pending::default();
        p.actions.push(PendingAction { action: LiveAction::Include { nx: 0.5, ny: 0.5 }, target_frame: None });
        p.requeue(vec![PendingAction { action: LiveAction::Include { nx: 0.1, ny: 0.1 }, target_frame: None }], false);
        assert_eq!(p.actions.len(), 1);
        assert_eq!(p.actions[0].action, LiveAction::Include { nx: 0.5, ny: 0.5 });
        // Without a newer lock it goes back in front, and a reset is kept either way.
        let mut p = Pending::default();
        p.actions.push(PendingAction { action: LiveAction::Exclude { nx: 0.6, ny: 0.5 }, target_frame: None });
        p.requeue(vec![PendingAction { action: LiveAction::Include { nx: 0.1, ny: 0.1 }, target_frame: None }], true);
        assert!(p.reset && p.actions.len() == 2 && matches!(p.actions[0].action, LiveAction::Include { .. }));
    }

    #[test]
    fn a_follow_up_of_an_older_frame_never_reaches_the_segmenter_after_a_newer_one() {
        use crate::live_ai::fake::FakeBackend;
        let backend = FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        let memo = Mutex::new(Memo::default());
        let rgb = || RgbImage { width: 8, height: 8, channels: 3, data: vec![0; 8 * 8 * 3] };
        let job = |index: u64, actions: Vec<PendingAction>| Job { index, device_index: index, timestamp_ms: index * 66, rgb: rgb(), actions, reset: false, epoch: 0 };
        let run = |j: &Job| {
            let mut out = None;
            backend.with_session(&mut |seg, p| out = Some(run_job(seg, p, j, &memo))).unwrap();
            out.unwrap()
        };
        assert!(matches!(run(&job(10, vec![PendingAction { action: LiveAction::Include { nx: 0.5, ny: 0.5 }, target_frame: None }])), Reply::Mask(_)));
        assert!(matches!(run(&job(11, vec![])), Reply::Mask(_)));
        // The Live Preview's frame 9 arrives late: skipped, SAM does not see it.
        let before = backend.script.lock().unwrap().propagated;
        assert!(matches!(run(&job(9, vec![])), Reply::Idle));
        assert_eq!(backend.script.lock().unwrap().propagated, before, "the segmenter was fed a falling index");
        // A click on an older frame still locks (it restarts the session).
        assert!(matches!(run(&job(8, vec![PendingAction { action: LiveAction::Include { nx: 0.5, ny: 0.5 }, target_frame: None }])), Reply::Mask(_)));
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
            seq: 0,
            device_index: 1,
            timestamp_ms: frame.timestamp_ms,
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
        }));
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 1, frame.timestamp_ms, false, None, None), Gate::Hold));
        assert_eq!(runner.state.hud().phase, LivePhase::NoDepth);
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 1, frame.timestamp_ms, true, None, None), Gate::Masked(_)));
    }

    #[test]
    fn a_frame_without_colour_or_cuttable_depth_never_asks_for_a_click() {
        // Before any mask a frame without colour used to say "click the object", in a colour view
        // that got no frames: what the stream lacks is named instead.
        use scancraft_driver::mock::{MockDevice, MockMotion};
        let plain = MockDevice::scan_frame(&scancraft_driver::ScanConfig::default(), &MockMotion::default(), 1);
        assert!(plain.color.is_none() && plain.depth.is_some());
        let state = Arc::new(LiveAiState::with_backend(fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
        state.set_enabled(true);
        let mut runner = LiveAiRunner::new(state);
        assert!(matches!(runner.gate(plain.depth.as_ref(), None, 1, plain.timestamp_ms, true, None, None), Gate::Hold));
        assert_eq!(runner.state.hud().phase, LivePhase::NoColour);
        assert!(matches!(runner.gate(None, None, 2, plain.timestamp_ms, false, None, None), Gate::Hold));
        assert_eq!(runner.state.hud().phase, LivePhase::NoDepth);
        // With colour and no mask yet, the click is what is missing.
        let coloured = MockDevice::scan_frame(&scancraft_driver::ScanConfig { color_texture: true, ..Default::default() }, &MockMotion::default(), 3);
        assert!(matches!(runner.gate(coloured.depth.as_ref(), coloured.color.as_ref(), 3, coloured.timestamp_ms, true, None, None), Gate::Hold));
        assert_eq!(runner.state.hud().phase, LivePhase::NeedsClick);
    }

    #[test]
    fn a_scan_without_colour_or_a_depth_image_is_known_unmaskable_before_it_starts() {
        use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
        let colour = ScanConfig { color_texture: true, ..ScanConfig::default() };
        let device = scancraft_driver::mock::MockDevice::new(scancraft_driver::DeviceTransport::Virtual { name: "m".into() });
        use scancraft_driver::ScannerDevice;
        assert_eq!(mask_off_reason(Some(device.capabilities()), &colour), None, "Full-field HD with colour can be masked");
        // A link that sends no colour in the chosen mode (the scanner says so).
        let usb = device.with_color_off(LightSource::FullFieldHd, TrackingMode::Feature, "Full-field HD + Feature over USB sends no colour");
        assert_eq!(mask_off_reason(Some(usb.capabilities()), &colour).as_deref(), Some("Full-field HD + Feature over USB sends no colour"));
        // Laser lines make their geometry on this PC: no depth image to cut, colour or not.
        let lines = ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Color, color_texture: true, ..ScanConfig::default() };
        let mock_caps = scancraft_driver::ScannerCapabilities { has_rgb_camera: true, ..Default::default() };
        assert_eq!(mask_off_reason(Some(&mock_caps), &lines).as_deref(), Some("Cross Lines gives no depth image to cut"));
        let lines_feature = ScanConfig { tracking: TrackingMode::Feature, ..lines.clone() };
        assert_eq!(mask_off_reason(Some(&mock_caps), &lines_feature).as_deref(), Some("Cross Lines gives no depth image to cut"));
        let hybrid = |turntable_mode| scancraft_driver::ScanConfig { light: scancraft_driver::LightSource::HybridHd, turntable_mode, ..colour.clone() };
        assert_eq!(no_cut_reason(&hybrid(scancraft_driver::types::TurntableMode::HandheldFreeform)), None);
        assert_eq!(no_cut_reason(&hybrid(scancraft_driver::types::TurntableMode::TurntableContinuous)).as_deref(), Some("Hybrid HD can follow an object only without a turntable"));
        assert_eq!(
            LivePhase::PassOff("Cross Lines gives no depth image to cut".into()).message().as_deref(),
            Some("AI Object is off for this pass · Cross Lines gives no depth image to cut")
        );
        assert!(!LivePhase::PassOff(String::new()).is_recording());
    }

    #[test]
    fn an_old_answer_after_a_reset_or_a_new_click_is_dropped() {
        let backend = fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        let mut runner = LiveAiRunner::new(Arc::new(LiveAiState::with_backend(backend)));
        runner.epoch = 3;
        let reply = || Reply::Mask(LiveMaskOutput {
            seq: 0,
            device_index: 1,
            timestamp_ms: 66,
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
        runner.step(1, 100, frame.color.as_ref().map(|c| &c.image));
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 1, 100, true, None, None), Gate::Hold));

        // Frame 2: click inside object -> segmented and masked (age 0).
        state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        runner.step(2, 200, frame.color.as_ref().map(|c| &c.image));
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 2, 200, true, None, None), Gate::Masked(_)));

        // Frame 5 without a new step reply -> mask age 3.
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 5, 400, true, None, None), Gate::Masked(_)));

        // Frame 20 without a new step reply -> Lagging held.
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 20, 2_000, true, None, None), Gate::TrackOnly(_)));

        let s = runner.summary().unwrap();
        assert_eq!(s.variant.as_deref(), Some("fake"));
        assert_eq!(s.provider.as_deref(), Some("Fake"));
        assert_eq!(s.frames_segmented, 1);
        assert_eq!(s.held_by_reason.needs_click, 1);
        assert_eq!(s.held_by_reason.lagging, 1);
        assert_eq!(s.mask_age_max_frames, 3);
        assert!((s.mask_age_mean_frames - 1.5).abs() < 1e-4, "{:?}", s.mask_age_mean_frames);
    }

    #[test]
    fn warped_transform_and_mask_cut_follow_camera_motion() {
        use scancraft_core::{ColorCamera, Transform};
        use scancraft_driver::mock::{MockDevice, MockMotion};
        let cfg = scancraft_driver::ScanConfig { color_texture: true, ..Default::default() };
        let motion = MockMotion { orbit_step_rad: 5.0f32.to_radians(), period_ms: 66, ..Default::default() };
        let f1 = MockDevice::scan_frame(&cfg, &motion, 1);
        let f3 = MockDevice::scan_frame(&cfg, &motion, 3); // 10 deg rotated relative to f1!
        let cam = f1.color.as_ref().unwrap().camera.as_ref().unwrap();
        let p1 = MockDevice::scan_truth(&cfg, &motion, 1);
        let p3 = MockDevice::scan_truth(&cfg, &motion, 3);
        let rel = p1.to_mat4().inverse() * p3.to_mat4();

        // Check `depth_optical_to_mask_color_transform` matches `ColorCamera::sensor_to_color(rel * optical_to_scanner(p))` exactly.
        let (rot, trans) = depth_optical_to_mask_color_transform(cam, Some(rel));
        let sample = glam::Vec3::new(15.0, -25.0, 290.0);
        let direct = cam.sensor_to_color(rel.transform_point3(scancraft_core::color_camera::optical_to_scanner(sample)));
        let composed = rot * sample + trans;
        assert!((direct - composed).length() < 1e-3, "direct={direct:?} composed={composed:?}");

        // Build a mask covering ONLY the Vase projection in frame 1.
        let d1 = f1.depth.as_ref().unwrap();
        let k = d1.intrinsics.unwrap();
        let mut mask_data = vec![0u8; (cam.width * cam.height) as usize];
        let vase_pt = glam::Vec3::new(0.0, 0.0, 55.0);
        let vase_s1 = p1.inverse().transform_point3(vase_pt);
        let (vase_px1, _) = cam.project_sensor(vase_s1).unwrap();
        for dy in -18i32..=18 {
            for dx in -18i32..=18 {
                let (x, y) = (vase_px1.x.round() as i32 + dx, vase_px1.y.round() as i32 + dy);
                if x >= 0 && y >= 0 && x < cam.width as i32 && y < cam.height as i32 {
                    mask_data[(y as u32 * cam.width + x as u32) as usize] = 255;
                }
            }
        }
        let mask1 = Mask2D { width: cam.width, height: cam.height, data: mask_data };

        // Project vase_pt in frame 3's depth map and confirm warped cut keeps it while Z-buffer blocks occluded bg.
        let d3 = f3.depth.as_ref().unwrap();
        let cut_warped = mask_depth_map_warped(d3, cam, &mask1, Some(rel), Some(d1)).unwrap();
        let vase_s3 = p3.inverse().transform_point3(vase_pt);
        let vx = (vase_s3.x / vase_s3.y * k.fx + k.cx).round() as u32;
        let vz_px = (-vase_s3.z / vase_s3.y * k.fy + k.cy).round() as u32;
        assert_ne!(cut_warped.data[(vz_px * cut_warped.width + vx) as usize], 0, "warped cut missed rotated target");

        // A pixel behind frame 1's surface (`z > mask_depth + 15 mm`) inside mask1's 2D silhouette is rejected.
        let far_z_raw = ((d1.data[(vase_px1.y.round() as u32 * d1.width + vase_px1.x.round() as u32) as usize] as f32 * d1.scale_mm + 40.0) / d1.scale_mm) as u16;
        let mut occluded_data = vec![0u16; (d1.width * d1.height) as usize];
        occluded_data[(vase_px1.y.round() as u32 * d1.width + vase_px1.x.round() as u32) as usize] = far_z_raw;
        let occluded_depth = DepthMap::new(d1.width, d1.height, d1.scale_mm, occluded_data).with_intrinsics(k);
        let kept_with_zbuf = mask_depth_map_warped(&occluded_depth, cam, &mask1, Some(glam::Mat4::IDENTITY), Some(d1)).unwrap();
        assert_eq!(kept_with_zbuf.data[(vase_px1.y.round() as u32 * d1.width + vase_px1.x.round() as u32) as usize], 0);

        // Inset overlay stays bounded at <= 480 px wide.
        let overlay = build_live_inset_overlay(&f3.color.as_ref().unwrap().image, Some(d3), Some(cam), &mask1, Some(rel), 480);
        assert!(overlay.size[0] <= 480 && overlay.size[1] > 0);
        let _ = (ColorCamera::scaled, Transform::default());
    }

    fn cap_frame() -> scancraft_core::SensorFrame {
        use scancraft_driver::mock::{MockDevice, MockMotion};
        MockDevice::scan_frame(&scancraft_driver::ScanConfig { color_texture: true, ..Default::default() }, &MockMotion::default(), 10)
    }

    #[test]
    fn a_second_mask_of_the_same_frame_is_recorded_with_its_own_number() {
        use scancraft_io::live_mask::{GateDecision, LiveMaskEvent};
        let frame = cap_frame();
        let rgb = frame.color.as_ref().map(|c| &c.image);
        let state = Arc::new(LiveAiState::with_backend(fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
        state.set_enabled(true);
        state.set_lockstep(true);
        let mut runner = LiveAiRunner::new(Arc::clone(&state));
        for i in 10..13 {
            runner.step(i, i * 66, rgb);
        }
        state.act_on_frame(LiveAction::Include { nx: 0.5, ny: 0.5 }, Some(10));
        runner.step(13, 13 * 66, rgb);
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 13, 13 * 66, true, Some(glam::Mat4::IDENTITY), None), Gate::Masked(_)));
        // A correction of the same frame: the AI answers frame 10 again.
        state.act_on_frame(LiveAction::Exclude { nx: 0.65, ny: 0.5 }, Some(10));
        runner.step(14, 14 * 66, rgb);
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), 14, 14 * 66, true, Some(glam::Mat4::IDENTITY), None), Gate::Masked(_)));
        let events = runner.take_recorded_events(0);
        let masks: Vec<(u64, u64)> = events
            .iter()
            .filter_map(|e| match e {
                LiveMaskEvent::Mask { seq, device_index, .. } => Some((*seq, *device_index)),
                _ => None,
            })
            .collect();
        assert_eq!(masks, vec![(0, 10), (1, 10)], "two masks of frame 10, numbered in order");
        let gates: Vec<(u64, u64)> = events
            .iter()
            .filter_map(|e| match e {
                LiveMaskEvent::Gate { frame_index, mask_seq, decision: GateDecision::Masked, .. } => Some((*frame_index, *mask_seq)),
                _ => None,
            })
            .collect();
        assert_eq!(gates, vec![(13, 0), (14, 1)], "each gate names the mask it used, not just the device frame");
    }

    #[test]
    fn a_mask_that_cannot_be_warped_after_tracking_started_steers_but_never_fuses() {
        let frame = cap_frame();
        let rgb = frame.color.as_ref().map(|c| &c.image);
        let state = Arc::new(LiveAiState::with_backend(fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7])));
        state.set_enabled(true);
        state.set_lockstep(true);
        let mut runner = LiveAiRunner::new(Arc::clone(&state));
        runner.step(10, 660, rgb);
        state.act(LiveAction::Include { nx: 0.5, ny: 0.5 });
        runner.step(11, 726, rgb);
        let gate = |r: &mut LiveAiRunner, rel: Option<glam::Mat4>| r.gate(frame.depth.as_ref(), frame.color.as_ref(), 12, 792, true, rel, None);
        // Before the tracker ever had a pose a plain old mask is all there is: it fuses (as it always did).
        assert!(matches!(gate(&mut runner, None), Gate::Masked(_)));
        // The tracker had poses, then lost them: the same mask only steers.
        runner.set_tracking_started(true);
        assert!(matches!(gate(&mut runner, None), Gate::TrackOnly(_)));
        assert_eq!(state.hud().phase, LivePhase::Lagging);
        // Where the history gives a motion, it fuses again.
        assert!(matches!(gate(&mut runner, Some(glam::Mat4::IDENTITY)), Gate::Masked(_)));
        // A frame the mask was made on (age 0) needs no warp at all.
        let (dev, ts) = runner.latest().map(|m| (m.device_index, m.timestamp_ms)).unwrap();
        assert!(matches!(runner.gate(frame.depth.as_ref(), frame.color.as_ref(), dev, ts, true, None, None), Gate::Masked(_)));
    }

    #[test]
    fn click_to_frame_maps_prompt_to_displayed_frame_in_ring_buffer() {
        let backend = fake::FakeBackend::new([0.3, 0.3, 0.7, 0.7]);
        let state = Arc::new(LiveAiState::with_backend(backend));
        state.set_enabled(true);
        state.set_lockstep(true);
        let mut runner = LiveAiRunner::new(Arc::clone(&state));
        let rgb = |val: u8| RgbImage { width: 16, height: 16, channels: 3, data: vec![val; 16 * 16 * 3] };

        runner.step(10, 1000, Some(&rgb(10)));
        runner.step(11, 1066, Some(&rgb(20)));
        runner.step(12, 1132, Some(&rgb(30)));
        // User clicked while viewing frame 10, even though frame 13 arrives next!
        state.act_on_frame(LiveAction::Include { nx: 0.5, ny: 0.5 }, Some(10));
        runner.step(13, 1198, Some(&rgb(40)));
        let latest = runner.latest().expect("mask produced");
        assert_eq!(latest.device_index, 10);
        assert_eq!(latest.timestamp_ms, 1000);
    }
}
