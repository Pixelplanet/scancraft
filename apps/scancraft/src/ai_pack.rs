//! Optional AI Pack manager for SAM 2.1 video segmentation on ONNX Runtime + DirectML.
//!
//! Nothing is ever downloaded automatically. The pack lives outside the repository under
//! `%LOCALAPPDATA%/ScanCraft/ai/` (or `SCANCRAFT_SAM2_DIR` / `SCANCRAFT_ORT_DIR`), and every
//! model graph and runtime binary is verified against its pinned SHA-256 before loading.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, Once};

use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use scancraft_segment::manifest::{
    DIRECTML_VERSION_PIN, GITHUB_AI_MODELS_RELEASE_BASE, ORT_VERSION_PIN, SAM21_TINY_HF_COMMIT,
    SAM21_TINY_HF_REPO, configure_hash_cache, sha256_file,
};
use scancraft_segment::{
    ActiveProvider, ExecutionPreference, ModelFiles, ModelVariant, OrtRuntime, PostprocessConfig,
    RuntimeFiles, Sam2VideoSegmenter, SelfTestReport, enumerate_dxgi_adapters,
};

pub const ESTIMATED_MODELS_MB: f32 = 388.0;
pub const ESTIMATED_RUNTIME_MB: f32 = 215.0;
pub const LIVE_512_ESTIMATED_MB: f32 = 242.0;

/// Default live 512 px models installed alongside the 1024 px post-scan model (`mem2` FP16 + FP32).
pub const DEFAULT_LIVE_VARIANTS: [ModelVariant; 2] = [
    ModelVariant::Sam21Tiny512Mem2Fp16,
    ModelVariant::Sam21Tiny512Mem2Fp32,
];

/// Optional 4-frame-memory 512 px models installed on user request (`mem4` FP16 + FP32).
pub const OPTIONAL_MEM4_VARIANTS: [ModelVariant; 2] = [
    ModelVariant::Sam21Tiny512Mem4Fp16,
    ModelVariant::Sam21Tiny512Mem4Fp32,
];

pub fn release_base_url() -> String {
    if let Ok(url) = std::env::var("SCANCRAFT_SAM2_RELEASE_BASE") {
        let trimmed = url.trim().trim_end_matches('/');
        if !trimmed.is_empty() {
            return trimmed.to_string();
        }
    }
    GITHUB_AI_MODELS_RELEASE_BASE.to_string()
}

static HASH_CACHE_INIT: Once = Once::new();

fn ensure_hash_cache() {
    HASH_CACHE_INIT.call_once(|| {
        configure_hash_cache(default_ai_root().join("hash-cache.json"));
    });
}

/// What the models are for, in plain words: the consent dialog, the AI Object button's tooltip
/// and the installer's task all say this.
pub const PURPOSE_SENTENCE: &str =
    "AI Object finds the object you mark in a colour picture: in Clean everything else is deleted, and while scanning only the object is captured.";
/// What installing them means for the user: said wherever they are offered. The download and the
/// segmentation run locally; the bundled Microsoft DirectML component has its own licence and
/// diagnostics notice, which the consent dialog shows in full (do not claim "nothing is sent"
/// while that notice is on the same screen).
pub const DOWNLOAD_SENTENCE: &str =
    "It downloads about 600 MB once (SAM 2.1 models and the ONNX Runtime/DirectML libraries) and runs on this PC: your scans and images are not uploaded. The Microsoft DirectML component has its own licence and diagnostics notice.";

/// The label of the download job (the status line shows it while it runs).
pub const DOWNLOAD_JOB_LABEL: &str = "Downloading AI models";

/// Clean's AI Object ribbon button's tooltip before the models are installed (one static string:
/// ribbon tooltips are `&'static str`).
pub const INSTALL_TOOLTIP: &str =
    "Keep the object you mark in a colour picture. The AI models are not installed: click to install them (about 600 MB once, runs on this PC; your scans and images are not uploaded. The Microsoft DirectML component has its own licence and diagnostics notice).";

/// The marker file the Windows installer writes when "Download the AI models (about 600 MB) on
/// first start" was ticked (see `packaging/windows/scancraft.iss`). The app takes it away when it
/// starts that download; it holds no data, its presence is the request.
pub const STARTUP_DOWNLOAD_MARKER: &str = "ai-download-requested";

/// `%LOCALAPPDATA%\ScanCraft` (or `$XDG_DATA_HOME/ScanCraft`): settings, recordings, AI Pack.
pub fn settings_dir() -> PathBuf {
    default_ai_root().parent().map(Path::to_path_buf).unwrap_or_else(|| PathBuf::from("."))
}

/// The folders the installer may have left the first-start download request in: this user's
/// `%LOCALAPPDATA%\ScanCraft`, then the machine-wide `%PROGRAMDATA%\ScanCraft` of an install for
/// all users (any user's first start takes it, downloads into that user's own AI folder).
pub fn startup_download_dirs() -> Vec<PathBuf> {
    let mut dirs = vec![settings_dir()];
    if let Some(common) = std::env::var_os("PROGRAMDATA").map(PathBuf::from) {
        dirs.push(common.join("ScanCraft"));
    }
    dirs
}

/// The installer's "download the AI models on first start" request, if there is one. The marker is
/// left in place: the caller only removes it with [`clear_startup_download_request_in`] once the
/// request is answered (a download started, or the models turned out to be installed already), so
/// a request that could not be answered yet (the app is busy, a capture runs, the crash-recovery
/// question is open) is tried again on the next start.
pub fn startup_download_request_in(dirs: &[PathBuf]) -> Option<PathBuf> {
    dirs.iter().map(|dir| dir.join(STARTUP_DOWNLOAD_MARKER)).find(|marker| marker.is_file())
}

/// Removes the installer's request from every folder it may be in (the user's and, for an
/// install for all users, the machine-wide one).
pub fn clear_startup_download_request_in(dirs: &[PathBuf]) {
    for dir in dirs {
        let _ = std::fs::remove_file(dir.join(STARTUP_DOWNLOAD_MARKER));
    }
}

pub const MODEL_DOWNLOAD_FILES: [&str; 6] = [
    "vision_encoder.onnx",
    "mask_decoder.onnx",
    "memory_attention.onnx",
    "memory_encoder.onnx",
    "constants.json",
    "README.md",
];

/// On-disk installation state of the optional AI Pack.
#[derive(Clone, Debug, PartialEq)]
pub struct AiPackStatus {
    pub models_dir: PathBuf,
    pub runtime_dir: PathBuf,
    pub models_ready: bool,
    pub runtime_ready: bool,
    pub directml_present: bool,
    pub ready: bool,
    pub models_error: Option<String>,
    pub runtime_error: Option<String>,
    pub models_bytes: u64,
    pub runtime_bytes: u64,
    pub provider_summary: String,
    pub live_models_ready: bool,
    pub live_models_bytes: u64,
    pub live_variant_summary: String,
    pub installed_live_variants: Vec<ModelVariant>,
    pub mem4_models_ready: bool,
    pub active_live_variant: Option<ModelVariant>,
    pub live_variant_override: Option<ModelVariant>,
    pub live_download_available: bool,
    pub live_warming_up: bool,
    /// Why the fast 512 px live models are missing after the last download (`None` when nothing
    /// failed or no download ran in this session).
    pub live_models_error: Option<String>,
    /// Why the optional mem4 models are missing after the last download of them. Not a problem
    /// for live tracking (mem2 runs): shown as a note, never as the live warning.
    pub optional_models_error: Option<String>,
    /// The AI is known to run on the processor in Clean / while scanning: no graphics card it can
    /// use. False while that is not known yet.
    pub clean_on_processor: bool,
    pub live_on_processor: bool,
}

impl AiPackStatus {
    pub fn total_mb(&self) -> f32 {
        (self.models_bytes + self.live_models_bytes + self.runtime_bytes) as f32 / 1_000_000.0
    }
}

/// What a fast 512 px segmenter instance is for. Each kind has its own loaded segmenter (and so its
/// own SAM memory): a click in Clean's AI Object must never reset the memory the live mask follows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FastSlotKind {
    /// The live mask on the scan streams.
    Live,
    /// AI Object on Clean in its fast 512 px mode.
    PostScan,
}

impl FastSlotKind {
    /// How many encoded frames the segmenter keeps. The live mask never sees a frame twice, so a
    /// cache would only cost memory (about 160 MB at 512 px); AI Object re-clicks the same
    /// keyframe and profits from it.
    pub fn vision_cache_capacity(self) -> usize {
        match self {
            Self::Live => 0,
            Self::PostScan => scancraft_segment::DEFAULT_VISION_CACHE_CAP,
        }
    }

    /// Whether low-score frames are left out of SAM's memory. **Off for every slot by default**
    /// (the validated behaviour: SAM 2 itself and the PyTorch parity check write every frame).
    /// `SCANCRAFT_SAM2_MEMORY_GATE=1` turns it on for the live slot only (to measure it: the
    /// live mask's simulator numbers of `docs/reports/2026-12-06-ai-live-mask.md` §3 were taken
    /// with it on, without an isolated A/B); `=0` keeps it off. The post-scan slots never skip.
    pub fn skips_low_quality_memory(self) -> bool {
        self.gate_with(std::env::var("SCANCRAFT_SAM2_MEMORY_GATE").ok().as_deref())
    }

    /// [`skips_low_quality_memory`](Self::skips_low_quality_memory) for a given value of the
    /// variable (the tests pass it instead of changing the process environment).
    fn gate_with(self, env: Option<&str>) -> bool {
        self == Self::Live && env.map(str::trim) == Some("1")
    }
}

/// One lazily loaded value and the reload epoch it was loaded for. The mutex is held while the
/// value loads (seconds) and while `op` runs, so status readers use `try_lock`.
struct Slot<T> {
    cell: Mutex<Option<(u64, T)>>,
    /// Set by a caller that found the slot busy and wanted its cache cleared: the next run does it.
    clear_requested: AtomicBool,
}

impl<T> Default for Slot<T> {
    fn default() -> Self {
        Self { cell: Mutex::new(None), clear_requested: AtomicBool::new(false) }
    }
}

impl<T> Slot<T> {
    /// The slot's lock, recovered from a panic while it was held: the value is dropped (a
    /// panicking run may have left it half-changed, so the next use loads it again) and the lock
    /// works on, instead of every later use failing with a poisoned lock.
    fn lock_recovering(&self) -> std::sync::MutexGuard<'_, Option<(u64, T)>> {
        match self.cell.lock() {
            Ok(guard) => guard,
            Err(poisoned) => {
                let mut guard = poisoned.into_inner();
                *guard = None;
                self.cell.clear_poison();
                guard
            }
        }
    }

    /// Runs `op` on the loaded value, loading it first when there is none, when it was loaded for
    /// an older `epoch` or when `stale` says its files moved.
    fn with<R>(
        &self,
        epoch: &AtomicU64,
        stale: impl FnOnce(&T) -> bool,
        load: impl FnOnce() -> Result<T, String>,
        op: impl FnOnce(&mut T) -> Result<R, String>,
    ) -> Result<R, String> {
        let mut guard = self.lock_recovering();
        // Read after taking the lock and before loading: a change made while this load runs is
        // seen as newer than what is stored and reloads on the next use.
        let now = epoch.load(Ordering::SeqCst);
        let needs_reload = match guard.as_ref() {
            Some((loaded_epoch, value)) => *loaded_epoch != now || stale(value),
            None => true,
        };
        if needs_reload {
            *guard = None;
            let value = load()?;
            *guard = Some((now, value));
        }
        let (_, value) = guard.as_mut().ok_or_else(|| "AI engine unavailable".to_string())?;
        op(value)
    }

    /// Reads without waiting: `None` when the slot is empty or busy loading / running.
    fn peek<R>(&self, f: impl FnOnce(&T) -> R) -> Option<R> {
        let guard = self.cell.try_lock().ok()?;
        guard.as_ref().map(|(_, v)| f(v))
    }

    /// Like [`Slot::peek`], but a value loaded for an older `epoch` counts as not loaded: it
    /// reloads at the next use, so what it reports is no longer what will run.
    fn peek_current<R>(&self, epoch: &AtomicU64, f: impl FnOnce(&T) -> R) -> Option<R> {
        let guard = self.cell.try_lock().ok()?;
        let now = epoch.load(Ordering::SeqCst);
        guard.as_ref().filter(|(loaded, _)| *loaded == now).map(|(_, v)| f(v))
    }

    /// Runs `clear` on the value now when the slot is free, else asks the next run to do it
    /// (see [`Slot::take_clear_request`]).
    fn clear_or_defer(&self, clear: impl FnOnce(&mut T)) {
        match self.cell.try_lock() {
            Ok(mut guard) => {
                self.clear_requested.store(false, Ordering::SeqCst);
                if let Some((_, v)) = guard.as_mut() {
                    clear(v);
                }
            }
            Err(_) => self.clear_requested.store(true, Ordering::SeqCst),
        }
    }

    /// True once after a deferred clear was requested; the caller holds the slot (inside `op`).
    fn take_clear_request(&self) -> bool {
        self.clear_requested.swap(false, Ordering::SeqCst)
    }

    fn is_busy(&self) -> bool {
        matches!(self.cell.try_lock(), Err(std::sync::TryLockError::WouldBlock))
    }

    fn drop_value(&self) {
        *self.lock_recovering() = None;
    }
}

/// True when the slot holds a value of the current epoch, or is in use / loading right now.
fn slot_loaded_or_busy<T>(slot: &Slot<T>, epoch: &AtomicU64) -> bool {
    slot.peek_current(epoch, |_| ()).is_some() || slot.is_busy()
}

/// A caught panic's message in plain words, for the note the Scan card shows.
pub(crate) fn panic_words(panic: &Box<dyn std::any::Any + Send>) -> String {
    if let Some(s) = panic.downcast_ref::<&str>() {
        (*s).to_string()
    } else if let Some(s) = panic.downcast_ref::<String>() {
        s.clone()
    } else {
        "the model crashed".to_string()
    }
}

/// Shared lazy holder for the loaded ONNX Runtime + verified SAM 2.1 segmenters: 1024 px
/// post-scan, and the fast 512 px segmenters for live capture and for AI Object's fast mode on Clean
/// (separate instances, see [`FastSlotKind`]).
#[derive(Default)]
pub struct SharedAiEngine {
    inner: Slot<LoadedAiEngine>,
    live: Slot<LoadedLiveEngine>,
    post_fast: Slot<LoadedLiveEngine>,
    /// Bumped when the chosen live variant changes: every fast slot reloads on its next use. A
    /// counter instead of locking the slots, so the UI thread never waits for a load in progress.
    live_epoch: AtomicU64,
    /// Never bumped: the 1024 px engine does not follow the live variant choice.
    inner_epoch: AtomicU64,
    warming_live: AtomicBool,
    /// Set when a warm-up was asked for while one was running: it goes round once more.
    rewarm_requested: AtomicBool,
    warm_up_requests: AtomicU64,
    /// The last background warm-up that failed by a panic in the model, in plain words for the
    /// Scan card; cleared when a warm-up runs again. A load that returns an error needs no note
    /// of its own: the worker's own attempt says it (`LivePhase::Unavailable`), and the warm-up
    /// clears the flag on that path already.
    warm_up_failure: Mutex<Option<String>>,
}

struct LoadedAiEngine {
    models_dir: PathBuf,
    runtime_dir: PathBuf,
    segmenter: Sam2VideoSegmenter,
    report: Option<SelfTestReport>,
}

struct LoadedLiveEngine {
    variant: ModelVariant,
    models_root: PathBuf,
    runtime_dir: PathBuf,
    segmenter: Sam2VideoSegmenter,
    provider_name: String,
    summary: String,
    load_ms: f32,
    load_reported: bool,
}

/// Metadata reported when running with the loaded live SAM 2.1 engine.
#[derive(Clone, Debug)]
pub struct LiveEngineMeta {
    pub variant: String,
    pub provider: String,
    pub summary: String,
    /// Load duration in ms, reported once on the first call after loading.
    pub load_ms: Option<f32>,
}

impl SharedAiEngine {
    pub fn provider_summary(&self) -> Option<String> {
        self.inner.peek(|loaded| format_provider(loaded.segmenter.provider(), loaded.report.as_ref()))
    }

    /// Whether the loaded models run on the processor; `None` when none are loaded or they are busy.
    pub fn clean_on_processor(&self) -> Option<bool> {
        self.inner.peek(|loaded| matches!(loaded.segmenter.provider(), ActiveProvider::Cpu))
    }

    /// The same for the models that follow the object while scanning.
    pub fn live_on_processor(&self) -> Option<bool> {
        self.live.peek_current(&self.live_epoch, |loaded| matches!(loaded.segmenter.provider(), ActiveProvider::Cpu))
    }

    pub fn live_summary(&self) -> Option<String> {
        self.live.peek_current(&self.live_epoch, |loaded| loaded.summary.clone())
    }

    pub fn active_live_variant(&self) -> Option<ModelVariant> {
        self.live.peek_current(&self.live_epoch, |l| l.variant)
    }

    /// True while the live engine is loaded, or in use / loading right now (the caller must not
    /// start another load).
    pub fn is_live_loaded(&self) -> bool {
        slot_loaded_or_busy(&self.live, &self.live_epoch)
    }

    pub fn is_live_warming_up(&self) -> bool {
        self.warming_live.load(Ordering::Relaxed)
    }

    /// The reason the last background warm-up failed by a panic, in plain words (`None` when no
    /// warm-up has panicked, or a new one runs again). Said on the Scan card while the object is
    /// chosen and no warm-up runs, instead of "Getting the AI ready…" or "Looking for the object…".
    pub fn live_warm_up_failure(&self) -> Option<String> {
        self.lock_warm_up_failure().clone()
    }

    /// The note's lock, recovered from a panic while it was held (the note is only a string).
    fn lock_warm_up_failure(&self) -> std::sync::MutexGuard<'_, Option<String>> {
        match self.warm_up_failure.lock() {
            Ok(guard) => guard,
            Err(poisoned) => {
                let guard = poisoned.into_inner();
                self.warm_up_failure.clear_poison();
                guard
            }
        }
    }

    /// Preloads the live SAM 2.1 engine on a background thread when not yet loaded. When a
    /// warm-up is running already (it may be loading the variant that was just replaced), it is
    /// asked to go round once more instead of being ignored.
    pub fn warm_up_live(self: &Arc<Self>) {
        self.warm_up_live_with(|engine| engine.with_live_segmenter_meta(|_, _| Ok(())));
    }

    fn warm_up_live_with(self: &Arc<Self>, load: impl Fn(&SharedAiEngine) -> Result<(), String> + Send + 'static) {
        self.warm_up_requests.fetch_add(1, Ordering::Relaxed);
        if self.warming_live.load(Ordering::SeqCst) {
            self.rewarm_requested.store(true, Ordering::SeqCst);
            // The running warm-up may have decided to stop just now: it looks at the flag again
            // after clearing `warming_live`, so the request is not lost.
            if self.warming_live.load(Ordering::SeqCst) {
                return;
            }
        }
        if self.is_live_loaded() {
            // The live engine is loaded, or the worker's helper is loading or running it right
            // now: the AI works (or its own attempt says otherwise), so a note a panicking
            // warm-up left is stale — and no warm-up runs from here that could clear it
            // (`warm_loop` clears only on its own attempts).
            *self.lock_warm_up_failure() = None;
            return;
        }
        if self.warming_live.swap(true, Ordering::SeqCst) {
            return;
        }
        let engine = Arc::clone(self);
        std::thread::Builder::new()
            .name("scancraft-ai-warmup".into())
            .spawn(move || engine.warm_loop(load))
            .ok();
    }

    /// Loads the live engine; repeats while the chosen variant changed during the load (or a
    /// warm-up was asked for meanwhile) so the engine that ends up loaded is the current one.
    fn warm_loop(&self, load: impl Fn(&SharedAiEngine) -> Result<(), String>) {
        loop {
            self.rewarm_requested.store(false, Ordering::SeqCst);
            let epoch_before = self.live_epoch.load(Ordering::SeqCst);
            // The load runs the model, which can panic. Uncaught, the panic would skip both exits
            // below and leave `warming_live` set forever: every later warm-up would only leave a
            // request and return, and the Scan card would say "Getting the AI ready…" until a
            // restart. Caught here, the flag is cleared like on every other exit and the failure
            // is said in plain words.
            let attempt = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| load(self)));
            // A new attempt clears the last failure: while it runs the card says "Getting the AI
            // ready…", and a panic below notes the new reason.
            *self.lock_warm_up_failure() = None;
            let result = match attempt {
                Ok(result) => result,
                Err(panic) => {
                    let why = panic_words(&panic);
                    log::error!("live_ai background warm-up panicked: {why}");
                    *self.lock_warm_up_failure() = Some(format!("AI Object could not be started: {why}"));
                    self.warming_live.store(false, Ordering::SeqCst);
                    return;
                }
            };
            if let Err(e) = result {
                log::debug!("live_ai background warm-up skipped/failed: {e}");
                // Nothing loadable: going round again would fail the same way.
                self.warming_live.store(false, Ordering::SeqCst);
                return;
            }
            if self.rewarm_requested.load(Ordering::SeqCst) || self.live_epoch.load(Ordering::SeqCst) != epoch_before {
                continue;
            }
            self.warming_live.store(false, Ordering::SeqCst);
            // A request that came in between the check above and the store.
            if self.rewarm_requested.load(Ordering::SeqCst) && !self.warming_live.swap(true, Ordering::SeqCst) {
                continue;
            }
            return;
        }
    }

    /// Saves a user override for the live SAM 2.1 variant (`None` = Auto fastest). Both fast
    /// segmenters load the chosen variant on their next use. Never waits for a load in progress
    /// (a warm-up can hold the slot for ~20 s): the loaded engines are only marked out of date.
    pub fn set_live_variant_override(&self, variant: Option<ModelVariant>) -> Result<(), String> {
        self.set_live_variant_override_at(&default_selection_cache_path(), variant)
    }

    fn set_live_variant_override_at(&self, cache_path: &Path, variant: Option<ModelVariant>) -> Result<(), String> {
        update_selection_cache(cache_path, |cache| {
            cache.user_override_variant = variant.map(|v| v.dir_name().to_string());
        })?;
        self.invalidate_live();
        Ok(())
    }

    /// Clears cached benchmark results, reloads and benchmarks installed live variants, and returns
    /// the refreshed pack status.
    pub fn rebenchmark_live(&self) -> Result<AiPackStatus, String> {
        self.rebenchmark_live_at(&default_selection_cache_path())?;
        self.with_live_segmenter_meta(|_, _| Ok(()))?;
        Ok(inspect_pack(Some(self)))
    }

    /// The cache half of [`rebenchmark_live`](Self::rebenchmark_live): forgets the benchmark
    /// results (the user's choice stays) and marks the loaded engines out of date.
    fn rebenchmark_live_at(&self, cache_path: &Path) -> Result<(), String> {
        if cache_path.is_file() {
            update_selection_cache(cache_path, |cache| {
                cache.key = None;
                cache.auto_chosen_variant = None;
                cache.auto_provider = None;
                cache.auto_mean_ms = None;
                cache.benchmarks.clear();
            })?;
        }
        self.invalidate_live();
        Ok(())
    }

    #[cfg(test)]
    pub(crate) fn warm_up_requests_for_tests(&self) -> u64 {
        self.warm_up_requests.load(Ordering::Relaxed)
    }

    #[cfg(test)]
    pub(crate) fn live_epoch_for_tests(&self) -> u64 {
        self.live_epoch.load(Ordering::SeqCst)
    }

    /// Sets the warm-up state a test needs (a panicking warm-up leaves the flag clear and a
    /// note; a running one has the flag set and no note).
    #[cfg(test)]
    pub(crate) fn set_warm_up_state_for_tests(&self, warming: bool, failure: Option<String>) {
        self.warming_live.store(warming, Ordering::SeqCst);
        *self.lock_warm_up_failure() = failure;
    }

    /// Marks every loaded fast engine out of date: each reloads on its next use.
    pub fn invalidate_live(&self) {
        self.live_epoch.fetch_add(1, Ordering::SeqCst);
    }

    /// Drops every loaded segmenter (waits for a load or run in progress: call it off the UI
    /// thread).
    pub fn unload(&self) {
        self.inner.drop_value();
        self.live.drop_value();
        self.post_fast.drop_value();
    }

    pub fn clear_vision_caches(&self) {
        // Never waits: a busy slot (a load or a running job) is marked and clears its cache at the
        // start of its next run.
        for slot in [&self.live, &self.post_fast] {
            slot.clear_or_defer(|l| l.segmenter.clear_vision_cache());
        }
        self.inner.clear_or_defer(|l| l.segmenter.clear_vision_cache());
    }

    /// Runs `op` with the loaded, SHA-256 verified [`Sam2VideoSegmenter`] (1024 px post-scan
    /// quality, loading once on first use via DirectML hardware self-test with CPU fallback).
    pub fn with_segmenter<T>(&self, op: impl FnOnce(&mut Sam2VideoSegmenter, &str) -> Result<T, String>) -> Result<T, String> {
        ensure_hash_cache();
        let models_dir = effective_models_dir();
        let runtime_dir = effective_runtime_dir();
        self.inner.with(
            &self.inner_epoch,
            |loaded| loaded.models_dir != models_dir || loaded.runtime_dir != runtime_dir,
            || load_engine(&models_dir, &runtime_dir),
            |loaded| {
                if self.inner.take_clear_request() {
                    loaded.segmenter.clear_vision_cache();
                }
                let summary = format_provider(loaded.segmenter.provider(), loaded.report.as_ref());
                op(&mut loaded.segmenter, &summary)
            },
        )
    }

    /// Runs `op` with the fastest passing 512 px variant for live capture segmentation (falling
    /// back to the 1024 px post-scan model only if no fast 512 px variant is installed).
    #[allow(dead_code)]
    pub fn with_live_segmenter<T>(&self, op: impl FnOnce(&mut Sam2VideoSegmenter, &str) -> Result<T, String>) -> Result<T, String> {
        self.with_live_segmenter_meta(|seg, meta| op(seg, &meta.summary))
    }

    /// Runs `op` with the live mask's segmenter plus variant, provider and first-load timing
    /// metadata. Only the live mask uses this instance.
    pub fn with_live_segmenter_meta<T>(&self, op: impl FnOnce(&mut Sam2VideoSegmenter, &LiveEngineMeta) -> Result<T, String>) -> Result<T, String> {
        self.with_fast_segmenter_meta(FastSlotKind::Live, op)
    }

    /// Runs `op` with Clean's own fast 512 px segmenter: a second instance of the same
    /// variant, so a click there never touches the live mask's SAM memory.
    pub fn with_post_scan_fast_segmenter_meta<T>(&self, op: impl FnOnce(&mut Sam2VideoSegmenter, &LiveEngineMeta) -> Result<T, String>) -> Result<T, String> {
        self.with_fast_segmenter_meta(FastSlotKind::PostScan, op)
    }

    fn fast_slot(&self, kind: FastSlotKind) -> &Slot<LoadedLiveEngine> {
        match kind {
            FastSlotKind::Live => &self.live,
            FastSlotKind::PostScan => &self.post_fast,
        }
    }

    fn with_fast_segmenter_meta<T>(&self, kind: FastSlotKind, op: impl FnOnce(&mut Sam2VideoSegmenter, &LiveEngineMeta) -> Result<T, String>) -> Result<T, String> {
        ensure_hash_cache();
        let models_dir = effective_models_dir();
        let models_root = live_models_root(&models_dir);
        let runtime_dir = effective_runtime_dir();
        let slot = self.fast_slot(kind);
        self.with_fast_slot(
            kind,
            slot,
            |loaded| loaded.models_root != models_root || loaded.runtime_dir != runtime_dir,
            || load_live_engine(&models_dir, &models_root, &runtime_dir, kind),
            |loaded| {
                if slot.take_clear_request() {
                    loaded.segmenter.clear_vision_cache();
                }
                let load_ms = (!loaded.load_reported).then(|| {
                    loaded.load_reported = true;
                    loaded.load_ms
                });
                let meta = LiveEngineMeta {
                    variant: loaded.variant.dir_name().to_string(),
                    provider: loaded.provider_name.clone(),
                    summary: loaded.summary.clone(),
                    load_ms,
                };
                op(&mut loaded.segmenter, &meta)
            },
        )
    }

    /// Runs `op` on a fast slot's value, loading it first when the slot is empty, was loaded for
    /// an older epoch or is stale. The load goes through [`load_fast_slot`](Self::load_fast_slot):
    /// a successful load of the **live** slot clears the warm-up failure note — the worker's
    /// helper loads through this path
    /// ([`with_fast_segmenter_meta`](Self::with_fast_segmenter_meta)), and once the slot holds an
    /// engine no warm-up runs any more that could clear the note. Generic over the slot's value
    /// so a test can drive this wiring with a stand-in slot and loader (the real value needs the
    /// installed models, which the test sandbox does not have).
    fn with_fast_slot<V, T>(
        &self,
        kind: FastSlotKind,
        slot: &Slot<V>,
        stale: impl FnOnce(&V) -> bool,
        load: impl FnOnce() -> Result<V, String>,
        op: impl FnOnce(&mut V) -> Result<T, String>,
    ) -> Result<T, String> {
        slot.with(&self.live_epoch, stale, || self.load_fast_slot(kind, load), op)
    }

    /// Runs the load of a fast slot's value and, for the live slot, clears the warm-up failure
    /// note when the load succeeds: a loaded live engine means the AI works, so a note a
    /// panicking warm-up left is stale. Every fast-slot load goes through here
    /// ([`with_fast_slot`](Self::with_fast_slot)), and once the slot holds an
    /// engine [`warm_up_live_with`](Self::warm_up_live_with) returns early and no warm-up runs
    /// any more that could clear the note. A load that fails keeps the note (the AI still does
    /// not run), and the post-scan slot never touches it (it is its own instance).
    fn load_fast_slot<T>(&self, kind: FastSlotKind, load: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
        let value = load()?;
        if kind == FastSlotKind::Live {
            *self.lock_warm_up_failure() = None;
        }
        Ok(value)
    }

    /// Tests: a successful load of the live slot by the other path (the worker's helper loading
    /// through `with_live_segmenter_meta` -> `with_fast_slot`), without the installed models.
    #[cfg(test)]
    pub(crate) fn load_live_slot_ok_for_tests(&self) {
        let slot = Slot::default();
        self.with_fast_slot(FastSlotKind::Live, &slot, |_| false, || Ok(()), |_| Ok(())).expect("the stand-in load succeeds");
    }
}

fn live_models_root(models_dir: &Path) -> PathBuf {
    if models_dir.file_name().is_some_and(|n| n == "sam21-tiny-video-onnx") {
        if let Some(parent) = models_dir.parent() {
            return parent.to_path_buf();
        }
    }
    default_ai_root().join("models")
}

fn discover_live_candidates(models_dir: &Path, models_root: &Path) -> Vec<(ModelVariant, ModelFiles)> {
    let mut out = Vec::new();
    if let Ok(override_dir) = std::env::var("SCANCRAFT_SAM2_LIVE_DIR") {
        let p = PathBuf::from(override_dir.trim());
        if p.is_dir() {
            for &variant in ModelVariant::all_live_fast() {
                let files = ModelFiles::for_variant(variant, &p);
                if files.verify_all().is_ok() {
                    out.push((variant, files));
                    break;
                }
            }
        }
    }
    for &variant in ModelVariant::all_live_fast() {
        let dir = models_root.join(variant.dir_name());
        if dir.is_dir() {
            let files = ModelFiles::for_variant(variant, &dir);
            if files.verify_all().is_ok() && !out.iter().any(|(v, _)| *v == variant) {
                out.push((variant, files));
            }
        }
    }
    if out.is_empty() {
        let fallback = ModelFiles::sam21_tiny_from_dir(models_dir);
        if fallback.verify_all().is_ok() {
            out.push((ModelVariant::Sam21Tiny1024Fp32, fallback));
        }
    }
    out
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
struct CachedAdapter {
    device_id: i32,
    name: String,
    vendor_id: u32,
    device_pci_id: u32,
    driver_version: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
enum CachedProvider {
    Cpu,
    DirectMl { device_id: i32, adapter_name: String },
}

impl CachedProvider {
    fn from_active(p: &ActiveProvider) -> Self {
        match p {
            ActiveProvider::Cpu => Self::Cpu,
            ActiveProvider::DirectMl { device_id, adapter_name } => Self::DirectMl {
                device_id: *device_id,
                adapter_name: adapter_name.clone(),
            },
        }
    }

    fn to_preference(&self) -> ExecutionPreference {
        match self {
            Self::Cpu => ExecutionPreference::Cpu,
            Self::DirectMl { device_id, .. } => ExecutionPreference::DirectMl { device_id: Some(*device_id) },
        }
    }

    fn display(&self) -> String {
        match self {
            Self::Cpu => "CPU".to_string(),
            Self::DirectMl { device_id, adapter_name } => format!("DirectML (device {device_id}: {adapter_name})"),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
struct CachedVariantBench {
    variant: String,
    provider: Option<String>,
    self_test_passed: bool,
    mean_tracked_ms: Option<f32>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
struct SelectionCacheKey {
    app_version: String,
    /// How the graphs are run (`scancraft_segment::ENGINE_REVISION`); 0 in files from before it was stored.
    #[serde(default)]
    engine: u32,
    ort_version: String,
    dml_version: String,
    adapters: Vec<CachedAdapter>,
    installed_variants: Vec<(String, String)>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
struct SelectionCache {
    key: Option<SelectionCacheKey>,
    auto_chosen_variant: Option<String>,
    auto_provider: Option<CachedProvider>,
    auto_mean_ms: Option<f32>,
    benchmarks: Vec<CachedVariantBench>,
    post_scan_key: Option<SelectionCacheKey>,
    post_scan_provider: Option<CachedProvider>,
    user_override_variant: Option<String>,
}

fn default_selection_cache_path() -> PathBuf {
    default_ai_root().join("selection-cache.json")
}

fn variant_pin_digest(files: &ModelFiles) -> String {
    format!(
        "{}:{}:{}:{}:{}",
        files.vision_encoder.sha256,
        files.mask_decoder.sha256,
        files.memory_attention.sha256,
        files.memory_encoder.sha256,
        files.constants_json.sha256
    )
}

fn hardware_adapters() -> Vec<CachedAdapter> {
    enumerate_dxgi_adapters()
        .into_iter()
        .map(|a| CachedAdapter {
            device_id: a.device_id,
            name: a.name,
            vendor_id: a.vendor_id,
            device_pci_id: a.device_pci_id,
            driver_version: a.driver_version,
        })
        .collect()
}

fn build_cache_key(candidates: &[(ModelVariant, ModelFiles)], adapters: &[CachedAdapter]) -> SelectionCacheKey {
    let mut installed: Vec<(String, String)> = candidates
        .iter()
        .map(|(v, f)| (v.dir_name().to_string(), variant_pin_digest(f)))
        .collect();
    installed.sort();
    SelectionCacheKey {
        app_version: env!("CARGO_PKG_VERSION").to_string(),
        engine: scancraft_segment::ENGINE_REVISION,
        ort_version: ORT_VERSION_PIN.to_string(),
        dml_version: DIRECTML_VERSION_PIN.to_string(),
        adapters: adapters.to_vec(),
        installed_variants: installed,
    }
}

fn load_selection_cache(path: &Path) -> Option<SelectionCache> {
    let bytes = std::fs::read(path).ok()?;
    serde_json::from_slice(&bytes).ok()
}

/// Every read-modify-write of `selection-cache.json` runs under this lock (never held across a
/// benchmark or a model load), so two writers cannot lose each other's change.
static SELECTION_CACHE_LOCK: Mutex<()> = Mutex::new(());

/// Reloads the file, lets `change` edit what is on disk now, saves, and returns what was saved.
/// Fields `change` does not touch (the user's choice, the other engine's key) keep their
/// on-disk values: a benchmark that took 20 s must not write back the copy it read before.
fn update_selection_cache(path: &Path, change: impl FnOnce(&mut SelectionCache)) -> Result<SelectionCache, String> {
    let _guard = SELECTION_CACHE_LOCK.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    let mut cache = load_selection_cache(path).unwrap_or_default();
    change(&mut cache);
    save_selection_cache(path, &cache)?;
    Ok(cache)
}

/// Writes through a temporary file of its own name (two processes or threads never share one).
fn save_selection_cache(path: &Path, cache: &SelectionCache) -> Result<(), String> {
    static TMP_COUNTER: AtomicU64 = AtomicU64::new(0);
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| format!("create {}: {e}", parent.display()))?;
    }
    let bytes = serde_json::to_vec_pretty(cache).map_err(|e| format!("serialize cache: {e}"))?;
    let tmp = path.with_extension(format!("json.{}-{}.tmp", unique_suffix(), TMP_COUNTER.fetch_add(1, Ordering::SeqCst)));
    std::fs::write(&tmp, bytes).map_err(|e| format!("write {}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, path).map_err(|e| {
        let _ = std::fs::remove_file(&tmp);
        format!("save {}: {e}", path.display())
    })
}

/// What a user-chosen variant must show before it replaces the benchmark's winner: a timing on
/// the provider it will be loaded with and, for a DirectML target, a passed GPU-vs-CPU self-test.
/// Loading a variant on an explicit provider skips the self-test, so the benchmark's record is
/// the only evidence. A CPU target needs no self-test (there is nothing to compare against; a
/// variant whose GPU test failed was timed on the CPU and is as good there as the auto winner).
fn override_check(benchmarks: &[CachedVariantBench], variant: ModelVariant, provider: &CachedProvider) -> Result<(), String> {
    let name = variant.display_name();
    let Some(b) = benchmarks.iter().find(|b| b.variant == variant.dir_name()) else {
        return Err(format!("{name} has no benchmark on record"));
    };
    if matches!(provider, CachedProvider::DirectMl { .. }) && !b.self_test_passed {
        return Err(format!("{name} failed its GPU self-test"));
    }
    if b.mean_tracked_ms.is_none() {
        return Err(format!("{name} did not complete the benchmark"));
    }
    if b.provider.as_deref() != Some(provider.display().as_str()) {
        return Err(format!(
            "{name} was only tested on {}, not on {}",
            b.provider.as_deref().unwrap_or("any provider"),
            provider.display()
        ));
    }
    Ok(())
}

/// The user's override when it is installed and passes [`override_check`]; otherwise `None` and
/// the reason when there was an override that was refused.
fn accepted_override(
    cache: &SelectionCache,
    candidates: &[(ModelVariant, ModelFiles)],
    provider: &CachedProvider,
) -> (Option<ModelVariant>, Option<String>) {
    let Some(v) = cache.user_override_variant.as_deref().and_then(ModelVariant::from_dir_name) else {
        return (None, None);
    };
    if !candidates.iter().any(|(cv, _)| *cv == v) {
        return (None, None);
    }
    match override_check(&cache.benchmarks, v, provider) {
        Ok(()) => (Some(v), None),
        Err(why) => (None, Some(why)),
    }
}

fn resolve_cached_live_choice(
    cache: &SelectionCache,
    key: &SelectionCacheKey,
    candidates: &[(ModelVariant, ModelFiles)],
) -> Option<(ModelVariant, CachedProvider, Option<f32>)> {
    if cache.key.as_ref() != Some(key) {
        return None;
    }
    let provider = cache.auto_provider.clone()?;
    let auto_variant = cache
        .auto_chosen_variant
        .as_deref()
        .and_then(ModelVariant::from_dir_name)?;
    let chosen = accepted_override(cache, candidates, &provider).0.unwrap_or(auto_variant);
    let mean_ms = cache
        .benchmarks
        .iter()
        .find(|b| b.variant == chosen.dir_name())
        .and_then(|b| b.mean_tracked_ms)
        .or_else(|| (chosen == auto_variant).then_some(cache.auto_mean_ms).flatten());
    Some((chosen, provider, mean_ms))
}

/// The post-processing settings a slot loads with (the benchmarks use the same function, so what
/// they measure is what the app runs).
pub(crate) fn postprocess_config(kind: FastSlotKind) -> PostprocessConfig {
    PostprocessConfig {
        skip_low_quality_memory: kind.skips_low_quality_memory(),
        run_as_chain: kind.vision_cache_capacity() == 0,
        ..PostprocessConfig::default()
    }
}

fn load_live_engine(models_dir: &Path, models_root: &Path, runtime_dir: &Path, kind: FastSlotKind) -> Result<LoadedLiveEngine, String> {
    let t0 = std::time::Instant::now();
    let candidates = discover_live_candidates(models_dir, models_root);
    if candidates.is_empty() {
        return Err("No verified SAM 2.1 model variants installed".to_string());
    }
    let runtime_files = RuntimeFiles::ort_1244_dml_from_dir(runtime_dir);
    runtime_files.verify_all().map_err(|e| format!("ONNX Runtime check failed: {e}"))?;
    let ort = OrtRuntime::init(&runtime_files).map_err(|e| format!("Could not initialize ONNX Runtime: {e}"))?;
    let config = postprocess_config(kind);

    let cache_path = default_selection_cache_path();
    let adapters = hardware_adapters();
    let key = build_cache_key(&candidates, &adapters);
    let cache = load_selection_cache(&cache_path).unwrap_or_default();

    if let Some((chosen, cached_prov, cached_ms)) = resolve_cached_live_choice(&cache, &key, &candidates) {
        if let Some((_, files)) = candidates.iter().find(|(v, _)| *v == chosen) {
            match Sam2VideoSegmenter::load(&ort, files, cached_prov.to_preference(), config.clone()) {
                Ok((mut segmenter, _)) => {
                    segmenter.set_vision_cache_capacity(kind.vision_cache_capacity());
                    let load_ms = t0.elapsed().as_secs_f32() * 1000.0;
                    let provider_name = segmenter.provider().to_string();
                    let ms_part = cached_ms.map(|m| format!(" ({m:.0} ms/frame)")).unwrap_or_default();
                    let mut summary = format!("{} · {}{}", chosen.display_name(), provider_name, ms_part);
                    if let Some(why) = accepted_override(&cache, &candidates, &cached_prov).1 {
                        log::warn!("Chosen live AI model not used: {why}");
                        summary = format!("{summary} · chosen model not used: {why}");
                    }
                    log::debug!("live_ai engine ({kind:?}) loaded from cache in {load_ms:.1}ms: {summary}");
                    return Ok(LoadedLiveEngine {
                        variant: chosen,
                        models_root: models_root.to_path_buf(),
                        runtime_dir: runtime_dir.to_path_buf(),
                        segmenter,
                        provider_name,
                        summary,
                        load_ms,
                        load_reported: false,
                    });
                }
                Err(e) => log::warn!("Cached live engine load failed ({}): {e}; re-benchmarking", chosen.dir_name()),
            }
        }
    }

    let (mut segmenter, sel) = Sam2VideoSegmenter::load_fastest_variant(
        &ort,
        &candidates,
        ExecutionPreference::Auto,
        config.clone(),
    )
    .map_err(|e| format!("Could not load live SAM 2.1 variant: {e}"))?;

    let auto_provider = CachedProvider::from_active(&sel.provider);
    // Merge only the benchmark's own fields into what is on disk now: the benchmark ran for
    // ~20 s and the user may have picked a variant meanwhile.
    let benchmarks: Vec<CachedVariantBench> = sel
        .benchmarks
        .iter()
        .map(|b| CachedVariantBench {
            variant: b.variant.dir_name().to_string(),
            provider: b.provider.as_ref().map(|p| p.to_string()),
            self_test_passed: b.self_test_passed,
            mean_tracked_ms: b.mean_tracked_ms,
        })
        .collect();
    let cache = update_selection_cache(&cache_path, |cache| {
        cache.key = Some(key);
        cache.auto_chosen_variant = Some(sel.chosen.dir_name().to_string());
        cache.auto_provider = Some(auto_provider.clone());
        cache.auto_mean_ms = Some(sel.mean_tracked_ms);
        cache.benchmarks = benchmarks;
    })
    .unwrap_or_else(|e| {
        log::warn!("Could not save the live AI selection cache: {e}");
        load_selection_cache(&cache_path).unwrap_or_default()
    });

    let mut chosen_variant = sel.chosen;
    let mut chosen_ms = sel.mean_tracked_ms;
    let mut refused: Option<String> = None;
    let (accepted, why) = accepted_override(&cache, &candidates, &auto_provider);
    refused = refused.or(why);
    if let Some(override_v) = accepted.filter(|v| *v != sel.chosen) {
        if let Some((_, files)) = candidates.iter().find(|(v, _)| *v == override_v) {
            match Sam2VideoSegmenter::load(&ort, files, auto_provider.to_preference(), config.clone()) {
                Ok((override_seg, _)) => {
                    segmenter = override_seg;
                    chosen_variant = override_v;
                    if let Some(ms) = cache.benchmarks.iter().find(|b| b.variant == override_v.dir_name()).and_then(|b| b.mean_tracked_ms) {
                        chosen_ms = ms;
                    }
                }
                Err(e) => refused = Some(format!("{} could not be loaded: {e}", override_v.display_name())),
            }
        }
    }
    segmenter.set_vision_cache_capacity(kind.vision_cache_capacity());

    let load_ms = t0.elapsed().as_secs_f32() * 1000.0;
    let provider_name = segmenter.provider().to_string();
    let mut summary = format!("{} · {} ({:.0} ms/frame)", chosen_variant.display_name(), provider_name, chosen_ms);
    if let Some(why) = refused {
        log::warn!("Chosen live AI model not used: {why}");
        summary = format!("{summary} · chosen model not used: {why}");
    }
    log::debug!("live_ai engine ({kind:?}) benchmarked & loaded in {load_ms:.1}ms: {summary}");
    Ok(LoadedLiveEngine {
        variant: chosen_variant,
        models_root: models_root.to_path_buf(),
        runtime_dir: runtime_dir.to_path_buf(),
        segmenter,
        provider_name,
        summary,
        load_ms,
        load_reported: false,
    })
}

fn format_provider(provider: &ActiveProvider, report: Option<&SelfTestReport>) -> String {
    match report {
        Some(r) if matches!(provider, ActiveProvider::DirectMl { .. }) => {
            format!("{provider} · self-test IoU {:.3}", r.frame0_iou.min(r.frame1_iou))
        }
        Some(r) => format!("{provider} ({})", r.message),
        None => provider.to_string(),
    }
}

fn load_engine(models_dir: &Path, runtime_dir: &Path) -> Result<LoadedAiEngine, String> {
    let models = ModelFiles::sam21_tiny_from_dir(models_dir);
    models.verify_all().map_err(|e| format!("AI models check failed: {e}"))?;
    let runtime_files = RuntimeFiles::ort_1244_dml_from_dir(runtime_dir);
    runtime_files.verify_all().map_err(|e| format!("ONNX Runtime check failed: {e}"))?;
    let ort = OrtRuntime::init(&runtime_files).map_err(|e| format!("Could not initialize ONNX Runtime: {e}"))?;

    let cache_path = default_selection_cache_path();
    let adapters = hardware_adapters();
    let key = build_cache_key(&[(ModelVariant::Sam21Tiny1024Fp32, models.clone())], &adapters);
    let cache = load_selection_cache(&cache_path).unwrap_or_default();

    if cache.post_scan_key.as_ref() == Some(&key) {
        if let Some(prov) = &cache.post_scan_provider {
            if let Ok((segmenter, report)) = Sam2VideoSegmenter::load(&ort, &models, prov.to_preference(), postprocess_config(FastSlotKind::PostScan)) {
                return Ok(LoadedAiEngine {
                    models_dir: models_dir.to_path_buf(),
                    runtime_dir: runtime_dir.to_path_buf(),
                    segmenter,
                    report,
                });
            }
        }
    }

    let (segmenter, report) = Sam2VideoSegmenter::load(&ort, &models, ExecutionPreference::Auto, postprocess_config(FastSlotKind::PostScan))
        .map_err(|e| format!("Could not load SAM 2.1 graphs: {e}"))?;
    let provider = CachedProvider::from_active(segmenter.provider());
    let _ = update_selection_cache(&cache_path, |cache| {
        cache.post_scan_key = Some(key);
        cache.post_scan_provider = Some(provider);
    });
    Ok(LoadedAiEngine {
        models_dir: models_dir.to_path_buf(),
        runtime_dir: runtime_dir.to_path_buf(),
        segmenter,
        report,
    })
}

/// Base `%LOCALAPPDATA%/ScanCraft/ai` folder (or `$XDG_DATA_HOME/ScanCraft/ai` on Unix).
pub fn default_ai_root() -> PathBuf {
    let base = std::env::var_os("LOCALAPPDATA")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("XDG_DATA_HOME").map(PathBuf::from))
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local").join("share")))
        .unwrap_or_else(std::env::temp_dir);
    base.join("ScanCraft").join("ai")
}

pub fn default_models_dir() -> PathBuf {
    default_ai_root().join("models").join("sam21-tiny-video-onnx")
}

pub fn default_runtime_dir() -> PathBuf {
    default_ai_root().join("runtime").join(format!("ort-{ORT_VERSION_PIN}-dml"))
}

pub fn effective_models_dir() -> PathBuf {
    std::env::var("SCANCRAFT_SAM2_DIR")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(default_models_dir)
}

pub fn effective_runtime_dir() -> PathBuf {
    std::env::var("SCANCRAFT_ORT_DIR")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(default_runtime_dir)
}

fn dir_bytes(paths: &[&Path]) -> u64 {
    paths.iter().filter_map(|p| std::fs::metadata(p).ok()).map(|m| m.len()).sum()
}

/// Inspects on-disk model and runtime folders and verifies pinned SHA-256 digests.
pub fn inspect_pack_in(models_dir: &Path, runtime_dir: &Path, engine: Option<&SharedAiEngine>) -> AiPackStatus {
    ensure_hash_cache();
    let models = ModelFiles::sam21_tiny_from_dir(models_dir);
    let runtime = RuntimeFiles::ort_1244_dml_from_dir(runtime_dir);
    let models_res = models.verify_all();
    let runtime_res = runtime.verify_all();
    let directml_present = runtime.directml_dll.as_ref().is_some_and(|f| f.verify().is_ok());

    let models_bytes = dir_bytes(&[
        &models.vision_encoder.path,
        &models.mask_decoder.path,
        &models.memory_attention.path,
        &models.memory_encoder.path,
        &models.constants_json.path,
    ]);
    let runtime_bytes = dir_bytes(&[
        &runtime.onnxruntime_dll.path,
        runtime.providers_shared_dll.as_ref().map(|f| f.path.as_path()).unwrap_or_else(|| Path::new("")),
        runtime.directml_dll.as_ref().map(|f| f.path.as_path()).unwrap_or_else(|| Path::new("")),
    ]);

    let models_ready = models_res.is_ok();
    let runtime_ready = runtime_res.is_ok();
    let ready = models_ready && runtime_ready;
    let cache = load_selection_cache(&default_selection_cache_path());
    let provider_summary = engine
        .and_then(SharedAiEngine::provider_summary)
        .unwrap_or_else(|| {
            if let Some(prov) = cache.as_ref().and_then(|c| c.post_scan_provider.as_ref()).filter(|_| ready) {
                format!("{} (cached)", prov.display())
            } else if ready && directml_present {
                "Verified · ready (DirectML self-test runs on first use)".to_string()
            } else if ready {
                "Verified · CPU ready".to_string()
            } else {
                "Not installed".to_string()
            }
        });

    let live_root = live_models_root(models_dir);
    let mut installed_fast = Vec::new();
    let mut live_models_bytes = 0u64;
    for &variant in ModelVariant::all_live_fast() {
        let dir = live_root.join(variant.dir_name());
        let lf = ModelFiles::for_variant(variant, &dir);
        if lf.verify_all().is_ok() {
            installed_fast.push(variant);
            live_models_bytes += dir_bytes(&[
                &lf.vision_encoder.path,
                &lf.mask_decoder.path,
                &lf.memory_attention.path,
                &lf.memory_encoder.path,
                &lf.constants_json.path,
            ]);
        }
    }
    let live_models_ready = !installed_fast.is_empty();
    let mem4_models_ready = OPTIONAL_MEM4_VARIANTS.iter().all(|v| installed_fast.contains(v));
    let live_variant_override = cache
        .as_ref()
        .and_then(|c| c.user_override_variant.as_deref())
        .and_then(ModelVariant::from_dir_name)
        .filter(|v| *v == ModelVariant::Sam21Tiny1024Fp32 && models_ready || installed_fast.contains(v));
    let cached_auto_variant = cache
        .as_ref()
        .and_then(|c| c.auto_chosen_variant.as_deref())
        .and_then(ModelVariant::from_dir_name)
        .filter(|v| installed_fast.contains(v) || (*v == ModelVariant::Sam21Tiny1024Fp32 && models_ready));
    let active_live_variant = engine
        .and_then(SharedAiEngine::active_live_variant)
        .or(live_variant_override)
        .or(cached_auto_variant)
        .or_else(|| installed_fast.first().copied())
        .or_else(|| models_ready.then_some(ModelVariant::Sam21Tiny1024Fp32));
    let live_warming_up = engine.is_some_and(SharedAiEngine::is_live_warming_up);
    let live_download_available = true;

    let live_variant_summary = engine
        .and_then(SharedAiEngine::live_summary)
        .unwrap_or_else(|| {
            if live_warming_up {
                "Warming up live model…".to_string()
            } else if live_models_ready {
                if let (Some(chosen), Some(prov)) = (active_live_variant, cache.as_ref().and_then(|c| c.auto_provider.as_ref())) {
                    let ms = cache
                        .as_ref()
                        .and_then(|c| c.benchmarks.iter().find(|b| b.variant == chosen.dir_name()).and_then(|b| b.mean_tracked_ms));
                    match ms {
                        Some(m) => format!("{} · {} ({m:.0} ms/frame, cached)", chosen.display_name(), prov.display()),
                        None => format!("{} · {} (cached)", chosen.display_name(), prov.display()),
                    }
                } else {
                    let names = installed_fast
                        .iter()
                        .map(|v| v.display_name())
                        .collect::<Vec<_>>()
                        .join(", ");
                    format!("Verified ({names}) · fastest picked on first use")
                }
            } else if models_ready {
                "1024 px fallback (install 512 px Live Pack for ~2.5× faster live tracking)".to_string()
            } else {
                "Not installed".to_string()
            }
        });

    let on_processor = |cached: Option<&CachedProvider>| ready && (!directml_present || matches!(cached, Some(CachedProvider::Cpu)));
    let clean_on_processor = engine.and_then(SharedAiEngine::clean_on_processor).unwrap_or_else(|| on_processor(cache.as_ref().and_then(|c| c.post_scan_provider.as_ref())));
    let live_on_processor = engine.and_then(SharedAiEngine::live_on_processor).unwrap_or_else(|| on_processor(cache.as_ref().and_then(|c| c.auto_provider.as_ref())));

    AiPackStatus {
        models_dir: models_dir.to_path_buf(),
        runtime_dir: runtime_dir.to_path_buf(),
        models_ready,
        runtime_ready,
        directml_present,
        ready,
        models_error: models_res.err().map(|e| e.to_string()),
        runtime_error: runtime_res.err().map(|e| e.to_string()),
        models_bytes,
        runtime_bytes,
        provider_summary,
        live_models_ready,
        live_models_bytes,
        live_variant_summary,
        installed_live_variants: installed_fast,
        mem4_models_ready,
        active_live_variant,
        live_variant_override,
        live_download_available,
        live_warming_up,
        live_models_error: None,
        optional_models_error: None,
        clean_on_processor,
        live_on_processor,
    }
}

/// A fresh status keeps the reason the last download gave for missing fast models for as long as
/// nothing was installed since (same folder, same installed variants): a plain refresh reads the
/// disk and cannot know why a file is absent.
pub fn carry_live_models_error(previous: &AiPackStatus, mut fresh: AiPackStatus) -> AiPackStatus {
    if fresh.live_models_error.is_none()
        && previous.models_dir == fresh.models_dir
        && previous.installed_live_variants == fresh.installed_live_variants
        && previous.mem4_models_ready == fresh.mem4_models_ready
    {
        fresh.live_models_error = previous.live_models_error.clone();
    }
    if fresh.optional_models_error.is_none()
        && previous.models_dir == fresh.models_dir
        && previous.installed_live_variants == fresh.installed_live_variants
        && previous.mem4_models_ready == fresh.mem4_models_ready
    {
        fresh.optional_models_error = previous.optional_models_error.clone();
    }
    fresh
}

pub fn inspect_pack(engine: Option<&SharedAiEngine>) -> AiPackStatus {
    inspect_pack_in(&effective_models_dir(), &effective_runtime_dir(), engine)
}

/// Copies and SHA-256-verifies any matching model graphs or ORT/DirectML DLLs found in `source`
/// into the active AI Pack folders. Accepts either a parent folder containing both or one of them.
pub fn install_from_folder_into(source: &Path, models_dir: &Path, runtime_dir: &Path) -> Result<AiPackStatus, String> {
    if !source.is_dir() {
        return Err(format!("{} is not a folder", source.display()));
    }
    let expected_models = ModelFiles::sam21_tiny_from_dir(Path::new(""));
    let expected_runtime = RuntimeFiles::ort_1244_dml_from_dir(Path::new(""));

    let mut roots = vec![
        source.to_path_buf(),
        source.join("models").join("sam21-tiny-video-onnx"),
        source.join("sam21-tiny-video-onnx"),
        source.join("runtime").join(format!("ort-{ORT_VERSION_PIN}-dml")),
        source.join(format!("ort-{ORT_VERSION_PIN}-dml")),
        source.join("models"),
        source.join("runtime"),
    ];
    roots.retain(|p| p.is_dir());

    let mut copied = 0usize;
    let model_targets = [
        (&expected_models.vision_encoder, "vision_encoder.onnx"),
        (&expected_models.mask_decoder, "mask_decoder.onnx"),
        (&expected_models.memory_attention, "memory_attention.onnx"),
        (&expected_models.memory_encoder, "memory_encoder.onnx"),
        (&expected_models.constants_json, "constants.json"),
    ];
    for (pinned, name) in model_targets {
        if let Some(src) = roots.iter().map(|r| r.join(name)).find(|p| p.is_file()) {
            verify_candidate(&src, &pinned.sha256)?;
            std::fs::create_dir_all(models_dir).map_err(|e| e.to_string())?;
            std::fs::copy(&src, models_dir.join(name)).map_err(|e| format!("copy {name}: {e}"))?;
            copied += 1;
        }
    }
    if let Some(readme) = roots.iter().map(|r| r.join("README.md")).find(|p| p.is_file()) {
        if std::fs::create_dir_all(models_dir).is_ok() {
            let _ = std::fs::copy(readme, models_dir.join("README.md"));
        }
    }

    let mut runtime_targets: Vec<(&scancraft_segment::PinnedFile, &str)> = vec![(&expected_runtime.onnxruntime_dll, "onnxruntime.dll")];
    if let Some(f) = &expected_runtime.providers_shared_dll {
        runtime_targets.push((f, "onnxruntime_providers_shared.dll"));
    }
    if let Some(f) = &expected_runtime.directml_dll {
        runtime_targets.push((f, "DirectML.dll"));
    }
    for (pinned, name) in runtime_targets {
        if let Some(src) = roots.iter().map(|r| r.join(name)).find(|p| p.is_file()) {
            verify_candidate(&src, &pinned.sha256)?;
            std::fs::create_dir_all(runtime_dir).map_err(|e| e.to_string())?;
            std::fs::copy(&src, runtime_dir.join(name)).map_err(|e| format!("copy {name}: {e}"))?;
            copied += 1;
        }
    }
    for notice in ["LICENSE-ORT.txt", "ThirdPartyNotices-ORT.txt", "LICENSE-DirectML.txt", "ThirdPartyNotices-DirectML.txt", "LICENSE.txt", "ThirdPartyNotices.txt"] {
        if let Some(src) = roots.iter().map(|r| r.join(notice)).find(|p| p.is_file()) {
            if std::fs::create_dir_all(runtime_dir).is_ok() {
                let _ = std::fs::copy(src, runtime_dir.join(notice));
            }
        }
    }

    // Also install any verified fast 512 px live variants found under `source`.
    let live_root = live_models_root(models_dir);
    for &variant in ModelVariant::all_live_fast() {
        let cand_dirs = [
            source.join(variant.dir_name()),
            source.join("models").join(variant.dir_name()),
            source.join("exports").join(variant.dir_name()),
            source.join("release-staging").join(variant.dir_name()),
            source.to_path_buf(),
        ];
        for cand_dir in cand_dirs {
            if !cand_dir.is_dir() {
                continue;
            }
            let expected = ModelFiles::for_variant(variant, &cand_dir);
            if expected.verify_all().is_ok() {
                let dst_dir = live_root.join(variant.dir_name());
                std::fs::create_dir_all(&dst_dir).map_err(|e| e.to_string())?;
                for name in ["vision_encoder.onnx", "mask_decoder.onnx", "memory_attention.onnx", "memory_encoder.onnx", "constants.json"] {
                    std::fs::copy(cand_dir.join(name), dst_dir.join(name))
                        .map_err(|e| format!("copy {name}: {e}"))?;
                    copied += 1;
                }
                for opt in ["manifest.json", "LICENSE", "NOTICE"] {
                    let src_opt = cand_dir.join(opt);
                    if src_opt.is_file() {
                        let _ = std::fs::copy(src_opt, dst_dir.join(opt));
                    }
                }
                break;
            }
        }
    }

    if copied == 0 {
        return Err(format!("No SAM 2.1 model files or ONNX Runtime DLLs found in {}", source.display()));
    }
    Ok(inspect_pack_in(models_dir, runtime_dir, None))
}

pub fn install_from_folder(source: &Path) -> Result<AiPackStatus, String> {
    installed_models_may_change()?;
    install_from_folder_into(source, &effective_models_dir(), &effective_runtime_dir())
}

fn verify_candidate(path: &Path, expected_sha256: &str) -> Result<(), String> {
    let actual = sha256_file(path).map_err(|e| e.to_string())?;
    if !actual.eq_ignore_ascii_case(expected_sha256) {
        return Err(format!(
            "SHA-256 mismatch for {}: expected {expected_sha256}, got {actual}",
            path.display()
        ));
    }
    Ok(())
}

fn unique_suffix() -> String {
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_nanos());
    format!("{}-{nanos}", std::process::id())
}

fn same_volume_staging_dir(target_dir: &Path, tag: &str) -> Result<PathBuf, String> {
    let parent = target_dir.parent().unwrap_or_else(|| Path::new("."));
    std::fs::create_dir_all(parent).map_err(|e| format!("create parent {}: {e}", parent.display()))?;
    let dir = parent.join(format!(".scancraft-{tag}-{}", unique_suffix()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).map_err(|e| format!("create staging {}: {e}", dir.display()))?;
    Ok(dir)
}

fn atomic_replace_dir(staged_dir: &Path, dest_dir: &Path) -> Result<(), String> {
    let parent = dest_dir.parent().unwrap_or_else(|| Path::new("."));
    std::fs::create_dir_all(parent).map_err(|e| format!("create parent {}: {e}", parent.display()))?;
    let name = dest_dir.file_name().and_then(|s| s.to_str()).unwrap_or("ai-pack");
    let backup = parent.join(format!(".{name}.backup-{}", unique_suffix()));
    let had_existing = dest_dir.exists();
    if had_existing {
        std::fs::rename(dest_dir, &backup)
            .map_err(|e| format!("back up {} before replace: {e}", dest_dir.display()))?;
    }
    if let Err(e) = std::fs::rename(staged_dir, dest_dir) {
        if had_existing {
            let _ = std::fs::rename(&backup, dest_dir);
        }
        return Err(format!("move staged folder into {}: {e}", dest_dir.display()));
    }
    if had_existing {
        let _ = std::fs::remove_dir_all(&backup);
    }
    Ok(())
}

/// Verifies byte size and SHA-256 of a `.tar.gz` archive from GitHub release `ai-models-sam21-v1`,
/// unpacks into a same-volume staging directory, verifies all model files inside, and moves the
/// variant folder atomically into `dest_dir`.
pub fn install_release_archive_into(archive: &Path, variant: ModelVariant, dest_dir: &Path) -> Result<(), String> {
    if !archive.is_file() {
        return Err(format!("AI model archive {} does not exist", archive.display()));
    }
    let meta = variant.release_archive();
    let actual_bytes = std::fs::metadata(archive)
        .map_err(|e| format!("inspect {}: {e}", archive.display()))?
        .len();
    if actual_bytes != meta.bytes {
        return Err(format!(
            "Archive size mismatch for {}: expected {} bytes, got {} bytes",
            meta.filename, meta.bytes, actual_bytes
        ));
    }
    verify_candidate(archive, meta.sha256)?;

    let staging = same_volume_staging_dir(dest_dir, &format!("stage-{}", variant.dir_name()))?;
    let res = (|| -> Result<(), String> {
        run_tar_extract(archive, &staging)?;
        let extracted = staging.join(variant.dir_name());
        if !extracted.is_dir() {
            return Err(format!(
                "Archive {} did not contain expected folder {}",
                meta.filename,
                variant.dir_name()
            ));
        }
        ModelFiles::for_variant(variant, &extracted)
            .verify_all()
            .map_err(|e| format!("Extracted {} checksum verification failed: {e}", variant.dir_name()))?;
        atomic_replace_dir(&extracted, dest_dir)
    })();
    let _ = std::fs::remove_dir_all(&staging);
    res
}

fn download_variant_from_github(variant: ModelVariant, dest_dir: &Path, base_url: &str) -> Result<(), String> {
    let dl_dir = same_volume_staging_dir(dest_dir, &format!("dl-{}", variant.dir_name()))?;
    let meta = variant.release_archive();
    let archive = dl_dir.join(meta.filename);
    let url = variant.release_url(base_url);
    let res = (|| {
        run_curl(&url, &archive)?;
        install_release_archive_into(&archive, variant, dest_dir)
    })();
    let _ = std::fs::remove_dir_all(&dl_dir);
    res
}

fn download_1024_from_huggingface(models_dir: &Path) -> Result<(), String> {
    let staged = same_volume_staging_dir(models_dir, "hf-1024")?;
    let res = (|| -> Result<(), String> {
        for file in MODEL_DOWNLOAD_FILES {
            let dest = staged.join(file);
            let url = format!("https://huggingface.co/{SAM21_TINY_HF_REPO}/resolve/{SAM21_TINY_HF_COMMIT}/{file}");
            run_curl(&url, &dest)?;
        }
        ModelFiles::sam21_tiny_from_dir(&staged)
            .verify_all()
            .map_err(|e| format!("Hugging Face SAM 2.1 checksum verification failed: {e}"))?;
        atomic_replace_dir(&staged, models_dir)
    })();
    let _ = std::fs::remove_dir_all(&staged);
    res
}

fn download_runtime_nuget(runtime_dir: &Path) -> Result<(), String> {
    let tmp_root = same_volume_staging_dir(runtime_dir, "ort-dml")?;
    let ort_dir = tmp_root.join("ort");
    let dml_dir = tmp_root.join("dml");
    let staged_runtime = tmp_root.join("runtime");

    let dl_res = (|| -> Result<(), String> {
        std::fs::create_dir_all(&ort_dir).map_err(|e| e.to_string())?;
        std::fs::create_dir_all(&dml_dir).map_err(|e| e.to_string())?;
        std::fs::create_dir_all(&staged_runtime).map_err(|e| e.to_string())?;

        let ort_pkg = tmp_root.join("ort.nupkg");
        let dml_pkg = tmp_root.join("dml.nupkg");
        run_curl(
            &format!("https://www.nuget.org/api/v2/package/Microsoft.ML.OnnxRuntime.DirectML/{ORT_VERSION_PIN}"),
            &ort_pkg,
        )?;
        run_curl(
            &format!("https://www.nuget.org/api/v2/package/Microsoft.AI.DirectML/{DIRECTML_VERSION_PIN}"),
            &dml_pkg,
        )?;
        run_tar_extract(&ort_pkg, &ort_dir)?;
        run_tar_extract(&dml_pkg, &dml_dir)?;

        copy_required(&ort_dir.join("runtimes/win-x64/native/onnxruntime.dll"), &staged_runtime.join("onnxruntime.dll"))?;
        copy_required(
            &ort_dir.join("runtimes/win-x64/native/onnxruntime_providers_shared.dll"),
            &staged_runtime.join("onnxruntime_providers_shared.dll"),
        )?;
        let _ = copy_optional(&ort_dir.join("LICENSE.txt"), &staged_runtime.join("LICENSE-ORT.txt"));
        let _ = copy_optional(&ort_dir.join("ThirdPartyNotices.txt"), &staged_runtime.join("ThirdPartyNotices-ORT.txt"));

        copy_required(&dml_dir.join("bin/x64-win/DirectML.dll"), &staged_runtime.join("DirectML.dll"))?;
        let _ = copy_optional(&dml_dir.join("LICENSE.txt"), &staged_runtime.join("LICENSE-DirectML.txt"));
        let _ = copy_optional(&dml_dir.join("ThirdPartyNotices.txt"), &staged_runtime.join("ThirdPartyNotices-DirectML.txt"));

        RuntimeFiles::ort_1244_dml_from_dir(&staged_runtime)
            .verify_all()
            .map_err(|e| format!("Downloaded ONNX Runtime checksum verification failed: {e}"))?;
        atomic_replace_dir(&staged_runtime, runtime_dir)
    })();
    let _ = std::fs::remove_dir_all(&tmp_root);
    dl_res
}

/// The network and unpacking steps of a download, so the order and the failure handling of
/// [`download_pack`] can be tested without a network.
trait PackFetcher {
    /// One model variant from the GitHub release into `dest_dir`.
    fn variant_from_github(&self, variant: ModelVariant, dest_dir: &Path, base_url: &str) -> Result<(), String>;
    /// The 1024 px model from Hugging Face into `models_dir`.
    fn model_1024_from_huggingface(&self, models_dir: &Path) -> Result<(), String>;
    /// The ONNX Runtime + DirectML libraries into `runtime_dir`.
    fn runtime(&self, runtime_dir: &Path) -> Result<(), String>;
}

struct NetworkFetcher;

impl PackFetcher for NetworkFetcher {
    fn variant_from_github(&self, variant: ModelVariant, dest_dir: &Path, base_url: &str) -> Result<(), String> {
        download_variant_from_github(variant, dest_dir, base_url)
    }
    fn model_1024_from_huggingface(&self, models_dir: &Path) -> Result<(), String> {
        download_1024_from_huggingface(models_dir)
    }
    fn runtime(&self, runtime_dir: &Path) -> Result<(), String> {
        download_runtime_nuget(runtime_dir)
    }
}

/// What each part of a full download did. Every part is tried whatever happened before it: a
/// GitHub that cannot be reached must not keep the runtime away (AI stays blocked without it).
#[derive(Debug, Default)]
struct PackDownloadReport {
    /// The 1024 px model failed from GitHub and from Hugging Face.
    model_1024: Option<String>,
    /// The fast 512 px models that did not install, with the reason.
    live: Vec<(ModelVariant, String)>,
    runtime: Option<String>,
}

impl PackDownloadReport {
    /// One sentence for the user about the fast 512 px models, if any is missing.
    fn live_message(&self) -> Option<String> {
        if self.live.is_empty() {
            return None;
        }
        let names = self.live.iter().map(|(v, _)| v.display_name()).collect::<Vec<_>>().join(", ");
        Some(format!("{names} could not be downloaded from GitHub ({})", self.live[0].1))
    }

    /// The failures that block AI altogether (no 1024 px model, no runtime).
    fn blocking_message(&self) -> Option<String> {
        let mut parts = Vec::new();
        if let Some(e) = &self.model_1024 {
            parts.push(e.clone());
        }
        if let Some(e) = &self.runtime {
            parts.push(format!("ONNX Runtime download failed ({e})"));
        }
        (!parts.is_empty()).then(|| parts.join("; "))
    }
}

fn run_pack_download(
    fetcher: &dyn PackFetcher,
    models_dir: &Path,
    runtime_dir: &Path,
    live_root: &Path,
    base_url: &str,
) -> PackDownloadReport {
    let mut report = PackDownloadReport::default();
    if let Err(gh_err) = fetcher.variant_from_github(ModelVariant::Sam21Tiny1024Fp32, models_dir, base_url) {
        if let Err(hf_err) = fetcher.model_1024_from_huggingface(models_dir) {
            report.model_1024 = Some(format!(
                "GitHub AI model download failed ({gh_err}); Hugging Face fallback failed ({hf_err})"
            ));
        }
    }
    for &variant in &DEFAULT_LIVE_VARIANTS {
        let dest = live_root.join(variant.dir_name());
        if let Err(e) = fetcher.variant_from_github(variant, &dest, base_url) {
            report.live.push((variant, e));
        }
    }
    if let Err(e) = fetcher.runtime(runtime_dir) {
        report.runtime = Some(e);
    }
    report
}

/// Downloads the pinned SAM 2.1 models (1024 px + default 512 px `mem2` FP16/FP32 from GitHub
/// release `ai-models-sam21-v1`, with Hugging Face fallback for 1024 px) and ONNX Runtime +
/// DirectML NuGet packages after user consent, and verifies every SHA-256 checksum.
///
/// A fast 512 px model that cannot be fetched is not fatal: the 1024 px model and the runtime are
/// still installed (the live mask then runs on the 1024 px model) and the returned status says
/// why in [`AiPackStatus::live_models_error`]. Only a missing 1024 px model or runtime fails the
/// call.
pub fn download_pack() -> Result<AiPackStatus, String> {
    installed_models_may_change()?;
    let models_dir = effective_models_dir();
    let runtime_dir = effective_runtime_dir();
    let live_root = live_models_root(&models_dir);
    let report = run_pack_download(&NetworkFetcher, &models_dir, &runtime_dir, &live_root, &release_base_url());
    finish_pack_download(report, &models_dir, &runtime_dir, &live_root)
}

fn finish_pack_download(
    report: PackDownloadReport,
    models_dir: &Path,
    runtime_dir: &Path,
    live_root: &Path,
) -> Result<AiPackStatus, String> {
    if let Some(blocking) = report.blocking_message() {
        return Err(match report.live_message() {
            Some(live) => format!("{blocking}; {live}"),
            None => blocking,
        });
    }
    ModelFiles::sam21_tiny_from_dir(models_dir)
        .verify_all()
        .map_err(|e| format!("Downloaded AI model checksum verification failed: {e}"))?;
    RuntimeFiles::ort_1244_dml_from_dir(runtime_dir)
        .verify_all()
        .map_err(|e| format!("Downloaded ONNX Runtime checksum verification failed: {e}"))?;
    let mut live_errors: Vec<String> = report.live_message().into_iter().collect();
    for &variant in &DEFAULT_LIVE_VARIANTS {
        if report.live.iter().any(|(v, _)| *v == variant) {
            continue;
        }
        if let Err(e) = ModelFiles::for_variant(variant, live_root.join(variant.dir_name())).verify_all() {
            live_errors.push(format!("Downloaded {} checksum verification failed: {e}", variant.dir_name()));
        }
    }
    let mut status = inspect_pack_in(models_dir, runtime_dir, None);
    if !live_errors.is_empty() {
        status.live_models_error = Some(live_errors.join("; "));
    }
    Ok(status)
}

fn download_live_variants(variants: &[ModelVariant], optional: bool) -> Result<AiPackStatus, String> {
    installed_models_may_change()?;
    download_live_variants_with(&NetworkFetcher, variants, optional, &effective_models_dir(), &effective_runtime_dir(), &release_base_url())
}

/// Tries every variant; one that fails does not stop the next. An error only when none installed.
/// With `optional` (the mem4 models) a partial failure is recorded in
/// [`AiPackStatus::optional_models_error`], not as the live models' error.
fn download_live_variants_with(
    fetcher: &dyn PackFetcher,
    variants: &[ModelVariant],
    optional: bool,
    models_dir: &Path,
    runtime_dir: &Path,
    base_url: &str,
) -> Result<AiPackStatus, String> {
    let live_root = live_models_root(models_dir);
    let mut failed: Vec<(ModelVariant, String)> = Vec::new();
    for &variant in variants {
        let dest = live_root.join(variant.dir_name());
        if let Err(e) = fetcher.variant_from_github(variant, &dest, base_url) {
            failed.push((variant, e));
        }
    }
    let report = PackDownloadReport { live: failed, ..Default::default() };
    let mut status = inspect_pack_in(models_dir, runtime_dir, None);
    if let Some(msg) = report.live_message() {
        if report.live.len() == variants.len() {
            // This text is the status line: which models it was goes into the log only.
            log::warn!("{msg}");
            let what = if optional { "The AI models with longer memory" } else { "The faster AI models" };
            return Err(format!("{what} could not be downloaded ({})", report.live[0].1));
        }
        if optional {
            status.optional_models_error = Some(msg);
        } else {
            status.live_models_error = Some(msg);
        }
    }
    Ok(status)
}

/// Downloads, verifies, and installs the default 512 px Live AI models (`mem2` FP16 + FP32) from
/// GitHub release `ai-models-sam21-v1`.
pub fn download_live_512_pack() -> Result<AiPackStatus, String> {
    download_live_variants(&DEFAULT_LIVE_VARIANTS, false)
}

/// Downloads, verifies, and installs the optional 4-frame-memory 512 px models (`mem4` FP16 + FP32)
/// from GitHub release `ai-models-sam21-v1`.
pub fn download_mem4_live_pack() -> Result<AiPackStatus, String> {
    download_live_variants(&OPTIONAL_MEM4_VARIANTS, true)
}

fn copy_required(src: &Path, dst: &Path) -> Result<(), String> {
    std::fs::copy(src, dst).map_err(|e| format!("copy {} -> {}: {e}", src.display(), dst.display()))?;
    Ok(())
}

fn copy_optional(src: &Path, dst: &Path) -> Result<(), String> {
    if src.is_file() {
        std::fs::copy(src, dst).map_err(|e| e.to_string())?;
    }
    Ok(())
}

fn run_curl(url: &str, dest: &Path) -> Result<(), String> {
    let tmp = dest.with_extension("part");
    let status = Command::new("curl.exe")
        .args(["-fsSL", "--retry", "2", "-o"])
        .arg(&tmp)
        .arg(url)
        .status()
        .map_err(|e| format!("Failed to launch curl.exe for {url}: {e}"))?;
    if !status.success() {
        let _ = std::fs::remove_file(&tmp);
        return Err(format!("Download failed ({}) for {url}", status));
    }
    let _ = std::fs::remove_file(dest);
    std::fs::rename(&tmp, dest).map_err(|e| format!("Save {}: {e}", dest.display()))?;
    Ok(())
}

fn run_tar_extract(archive: &Path, dest_dir: &Path) -> Result<(), String> {
    let status = Command::new("tar.exe")
        .arg("-xf")
        .arg(archive)
        .arg("-C")
        .arg(dest_dir)
        .status()
        .map_err(|e| format!("Failed to launch tar.exe: {e}"))?;
    if !status.success() {
        return Err(format!("Failed to extract {} ({status})", archive.display()));
    }
    Ok(())
}

/// Tests press the buttons that install and remove the models. The models of the PC they run on
/// must never be touched by that.
fn installed_models_may_change() -> Result<(), String> {
    if cfg!(test) { Err("tests never change the installed AI models".into()) } else { Ok(()) }
}

/// Removes the downloaded AI models and runtime binaries from disk.
pub fn remove_pack(engine: &SharedAiEngine) -> Result<AiPackStatus, String> {
    installed_models_may_change()?;
    engine.unload();
    let models_dir = effective_models_dir();
    let runtime_dir = effective_runtime_dir();
    let live_root = live_models_root(&models_dir);
    if models_dir.exists() {
        std::fs::remove_dir_all(&models_dir).map_err(|e| format!("Remove {}: {e}", models_dir.display()))?;
    }
    for &variant in ModelVariant::all_live_fast() {
        let dir = live_root.join(variant.dir_name());
        if dir.exists() {
            std::fs::remove_dir_all(&dir).map_err(|e| format!("Remove {}: {e}", dir.display()))?;
        }
    }
    if runtime_dir.exists() {
        std::fs::remove_dir_all(&runtime_dir).map_err(|e| format!("Remove {}: {e}", runtime_dir.display()))?;
    }
    Ok(inspect_pack(Some(engine)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_directories_report_not_ready() {
        let root = std::env::temp_dir().join(format!("scancraft-ai-missing-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&root);
        let _ = std::fs::remove_dir_all(&root);
        let status = inspect_pack_in(&root.join("models"), &root.join("runtime"), None);
        assert!(!status.ready);
        assert!(!status.models_ready);
        assert!(!status.runtime_ready);
        assert!(status.models_error.is_some());
        assert!(status.runtime_error.is_some());
    }

    #[test]
    fn install_from_folder_rejects_empty_and_bad_checksum() {
        let root = std::env::temp_dir().join(format!("scancraft-ai-bad-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&root);
        let src = root.join("src");
        let dst_m = root.join("dst_m");
        let dst_r = root.join("dst_r");
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&src).unwrap();

        let err = install_from_folder_into(&src, &dst_m, &dst_r).unwrap_err();
        assert!(err.contains("No SAM 2.1"), "{err}");

        std::fs::write(src.join("constants.json"), b"{}").unwrap();
        let err = install_from_folder_into(&src, &dst_m, &dst_r).unwrap_err();
        assert!(err.contains("SHA-256 mismatch"), "{err}");

        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn verify_candidate_checks_exact_digest() {
        let p = std::env::temp_dir().join(format!("scancraft-ai-hash-{}.bin", std::process::id()));
        crate::app::tests::test_tmp::register(&p);
        std::fs::write(&p, b"scancraft").unwrap();
        let expected = scancraft_segment::sha256_file(&p).unwrap();
        assert!(verify_candidate(&p, &expected).is_ok());
        assert!(verify_candidate(&p, &"0".repeat(64)).is_err());
        let _ = std::fs::remove_file(&p);
    }

    #[test]
    fn the_installer_marker_is_found_until_the_request_is_cleared() {
        let root = std::env::temp_dir().join(format!("scancraft-ai-flag-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&root);
        let (user, shared) = (root.join("user"), root.join("shared"));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&user).unwrap();
        std::fs::create_dir_all(&shared).unwrap();
        let dirs = vec![user.clone(), shared.clone()];
        assert!(startup_download_request_in(&dirs).is_none(), "no marker, no request");
        std::fs::write(shared.join(STARTUP_DOWNLOAD_MARKER), b"").unwrap();
        assert_eq!(
            startup_download_request_in(&dirs),
            Some(shared.join(STARTUP_DOWNLOAD_MARKER)),
            "the machine-wide marker of an all-users install counts"
        );
        assert!(shared.join(STARTUP_DOWNLOAD_MARKER).exists(), "finding it does not answer it");
        std::fs::write(user.join(STARTUP_DOWNLOAD_MARKER), b"").unwrap();
        clear_startup_download_request_in(&dirs);
        assert!(startup_download_request_in(&dirs).is_none(), "clearing removes both markers");
        assert!(!user.join(STARTUP_DOWNLOAD_MARKER).exists() && !shared.join(STARTUP_DOWNLOAD_MARKER).exists());
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn the_plain_words_download_size_matches_the_estimates() {
        let mb = ESTIMATED_MODELS_MB + ESTIMATED_RUNTIME_MB;
        assert!((mb - 600.0).abs() < 10.0, "the wording says about 600 MB, the estimates say {mb}");
        assert!(DOWNLOAD_SENTENCE.contains("about 600 MB"), "{DOWNLOAD_SENTENCE}");
        assert!(INSTALL_TOOLTIP.contains("about 600 MB"), "{INSTALL_TOOLTIP}");
    }

    #[test]
    fn live_models_root_uses_parent_for_standard_subdir() {
        let root = live_models_root(Path::new("/tmp/ai/models/sam21-tiny-video-onnx"));
        assert_eq!(root, Path::new("/tmp/ai/models"));
        let status = inspect_pack_in(
            Path::new("/tmp/ai/nonexistent/sam21-tiny-video-onnx"),
            Path::new("/tmp/ai/nonexistent/runtime"),
            None,
        );
        assert!(!status.live_models_ready);
        assert_eq!(status.live_models_bytes, 0);
    }

    #[test]
    fn selection_cache_invalidates_on_driver_or_variants_and_honors_override() {
        let adapters_v1 = vec![CachedAdapter {
            device_id: 0,
            name: "Radeon 890M".into(),
            vendor_id: 0x1002,
            device_pci_id: 0x150E,
            driver_version: Some("31.0.1.0".into()),
        }];
        let mut adapters_v2 = adapters_v1.clone();
        adapters_v2[0].driver_version = Some("31.0.2.0".into());

        let m_fp16 = ModelFiles::for_variant(ModelVariant::Sam21Tiny512Mem2Fp16, Path::new("/m/fp16"));
        let m_fp32 = ModelFiles::for_variant(ModelVariant::Sam21Tiny512Mem2Fp32, Path::new("/m/fp32"));
        let cands_2 = vec![
            (ModelVariant::Sam21Tiny512Mem2Fp16, m_fp16.clone()),
            (ModelVariant::Sam21Tiny512Mem2Fp32, m_fp32.clone()),
        ];
        let cands_1 = vec![(ModelVariant::Sam21Tiny512Mem2Fp16, m_fp16)];

        let key_v1 = build_cache_key(&cands_2, &adapters_v1);
        let key_v2 = build_cache_key(&cands_2, &adapters_v2);
        let key_1var = build_cache_key(&cands_1, &adapters_v1);

        let mut cache = SelectionCache {
            key: Some(key_v1.clone()),
            auto_chosen_variant: Some(ModelVariant::Sam21Tiny512Mem2Fp16.dir_name().into()),
            auto_provider: Some(CachedProvider::DirectMl { device_id: 0, adapter_name: "Radeon 890M".into() }),
            auto_mean_ms: Some(123.0),
            benchmarks: vec![
                CachedVariantBench {
                    variant: ModelVariant::Sam21Tiny512Mem2Fp16.dir_name().into(),
                    provider: Some("DirectML (device 0: Radeon 890M)".into()),
                    self_test_passed: true,
                    mean_tracked_ms: Some(123.0),
                },
                CachedVariantBench {
                    variant: ModelVariant::Sam21Tiny512Mem2Fp32.dir_name().into(),
                    provider: Some("DirectML (device 0: Radeon 890M)".into()),
                    self_test_passed: true,
                    mean_tracked_ms: Some(154.0),
                },
            ],
            post_scan_key: None,
            post_scan_provider: None,
            user_override_variant: None,
        };

        // Hit on exact key.
        let (v, _, ms) = resolve_cached_live_choice(&cache, &key_v1, &cands_2).expect("cache hit");
        assert_eq!(v, ModelVariant::Sam21Tiny512Mem2Fp16);
        assert_eq!(ms, Some(123.0));

        // Measured by a version that ran the graphs one by one (its file has no engine number): measured again.
        let mut older = serde_json::to_value(&cache).unwrap();
        older["key"].as_object_mut().unwrap().remove("engine").expect("stored in the key");
        let older: SelectionCache = serde_json::from_value(older).unwrap();
        assert!(older.key.is_some() && resolve_cached_live_choice(&older, &key_v1, &cands_2).is_none());
        // Only the live mask pays for the chain.
        assert!(postprocess_config(FastSlotKind::Live).run_as_chain && !postprocess_config(FastSlotKind::PostScan).run_as_chain);

        // Driver version change or installed variant change invalidates.
        assert!(resolve_cached_live_choice(&cache, &key_v2, &cands_2).is_none());
        assert!(resolve_cached_live_choice(&cache, &key_1var, &cands_1).is_none());

        // User override selects fp32 instead of auto fp16.
        cache.user_override_variant = Some(ModelVariant::Sam21Tiny512Mem2Fp32.dir_name().into());
        let (v, _, ms) = resolve_cached_live_choice(&cache, &key_v1, &cands_2).expect("override hit");
        assert_eq!(v, ModelVariant::Sam21Tiny512Mem2Fp32);
        assert_eq!(ms, Some(154.0));

        // Round-trip via JSON file.
        let dir = std::env::temp_dir().join(format!("scancraft-sel-cache-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let path = dir.join("selection-cache.json");
        save_selection_cache(&path, &cache).unwrap();
        let loaded = load_selection_cache(&path).unwrap();
        assert_eq!(loaded, cache);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn install_release_archive_rejects_bad_size_without_touching_dest() {
        let dir = std::env::temp_dir().join(format!("scancraft-rel-arch-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let dest = dir.join("models/sam21-tiny-512-mem2-fp16");
        std::fs::create_dir_all(&dest).unwrap();
        let sentinel = dest.join("keep.txt");
        std::fs::write(&sentinel, b"existing-ok").unwrap();

        let fake_tar = dir.join("scancraft-ai-sam21-tiny-512-mem2-fp16.tar.gz");
        std::fs::write(&fake_tar, b"not-a-valid-tar-gz").unwrap();
        let err = install_release_archive_into(&fake_tar, ModelVariant::Sam21Tiny512Mem2Fp16, &dest).unwrap_err();
        assert!(err.contains("Archive size mismatch"), "{err}");
        assert_eq!(std::fs::read(&sentinel).unwrap(), b"existing-ok");
        assert!(release_base_url().starts_with("https://github.com/Pixelplanet/scancraft/releases/download/"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    // ----- engine slots ---------------------------------------------------------------------

    use std::sync::mpsc;
    use std::time::Duration;

    /// Runs `f` on a thread and fails (instead of hanging the suite) when it takes over 10 s.
    fn within_10s<T: Send + 'static>(f: impl FnOnce() -> T + Send + 'static) -> T {
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let _ = tx.send(f());
        });
        rx.recv_timeout(Duration::from_secs(10)).expect("call blocked on a held engine lock")
    }

    #[test]
    fn a_slot_reloads_only_when_its_epoch_moves_or_it_is_stale() {
        let slot: Slot<u32> = Slot::default();
        let epoch = AtomicU64::new(0);
        let loads = std::cell::Cell::new(0);
        let get = |slot: &Slot<u32>, stale: bool| {
            slot.with(&epoch, |_| stale, || {
                loads.set(loads.get() + 1);
                Ok(loads.get())
            }, |v| Ok(*v))
            .unwrap()
        };
        assert_eq!(get(&slot, false), 1);
        assert_eq!(get(&slot, false), 1, "no change: no reload");
        epoch.fetch_add(1, Ordering::SeqCst);
        assert_eq!(get(&slot, false), 2, "a moved epoch reloads");
        assert_eq!(get(&slot, true), 3, "a stale value reloads");
        slot.drop_value();
        assert_eq!(get(&slot, false), 4, "an unloaded slot loads");
        // A failing load leaves the slot empty and reports the error.
        epoch.fetch_add(1, Ordering::SeqCst);
        let err = slot.with(&epoch, |_| false, || Err::<u32, _>("no models".into()), |v| Ok(*v)).unwrap_err();
        assert_eq!(err, "no models");
        assert!(slot.peek(|v| *v).is_none());
    }

    #[test]
    fn a_loaded_engine_of_an_older_epoch_reads_as_not_loaded() {
        // `is_live_loaded` is `slot_loaded_or_busy` on the live slot: tested here with a value
        // that is really stored (the engine readers cannot hold one without a model).
        let slot: Slot<u32> = Slot::default();
        let epoch = AtomicU64::new(0);
        assert!(!slot_loaded_or_busy(&slot, &epoch), "empty slot");
        slot.with(&epoch, |_| false, || Ok(7), |_| Ok(())).unwrap();
        assert_eq!(slot.peek_current(&epoch, |v| *v), Some(7));
        assert!(slot_loaded_or_busy(&slot, &epoch), "stored and current");
        epoch.fetch_add(1, Ordering::SeqCst);
        assert_eq!(slot.peek(|v| *v), Some(7), "the stale value is still stored");
        assert_eq!(slot.peek_current(&epoch, |v| *v), None, "but a variant change makes it count as unloaded");
        assert!(!slot_loaded_or_busy(&slot, &epoch), "so a warm-up is allowed after a change");
        // In use or loading right now counts as loaded whatever the epoch (no second load).
        let held = slot.cell.lock().unwrap();
        assert!(slot_loaded_or_busy(&slot, &epoch));
        drop(held);
        // The engine's own counter: `invalidate_live` moves it.
        let engine = SharedAiEngine::default();
        let before = engine.live_epoch.load(Ordering::SeqCst);
        engine.invalidate_live();
        assert_eq!(engine.live_epoch.load(Ordering::SeqCst), before + 1);
        assert!(!engine.is_live_loaded());
    }

    /// A panic inside the model (in `load` or `op`) must not leave the slot unusable: the next
    /// use loads again and runs, or says in plain words why it cannot.
    #[test]
    fn a_panic_while_the_slot_is_held_leaves_it_usable_again() {
        let slot: Slot<u32> = Slot::default();
        let epoch = AtomicU64::new(1);
        let loads = std::sync::atomic::AtomicUsize::new(0);
        let mut load = || {
            loads.fetch_add(1, Ordering::SeqCst);
            Ok(11u32)
        };
        // A first use loads the value and runs on it.
        assert_eq!(slot.with(&epoch, |_| false, &mut load, |v| {
            *v += 1;
            Ok(*v)
        }), Ok(12));
        assert_eq!(loads.load(Ordering::SeqCst), 1);
        // The model panics while the slot is held.
        let panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _ = slot.with(&epoch, |_| false, &mut load, |_| -> Result<(), String> { panic!("the model crashed") });
        }));
        assert!(panicked.is_err(), "the panic happens for real");
        // The next use works again: the half-updated value is dropped and loaded anew.
        assert_eq!(slot.with(&epoch, |_| false, &mut load, |v| Ok(*v)), Ok(11), "the next use reloads and runs");
        assert_eq!(loads.load(Ordering::SeqCst), 2, "one new load after the panic");
        assert_eq!(slot.peek(|v| *v), Some(11), "status readers see the value again");
        assert_eq!(slot.peek_current(&epoch, |v| *v), Some(11));
        assert!(slot_loaded_or_busy(&slot, &epoch), "no warm-up runs beside a loaded slot");
        // A second use does not reload, and dropping the value works again.
        assert_eq!(slot.with(&epoch, |_| false, &mut load, |v| Ok(*v)), Ok(11));
        assert_eq!(loads.load(Ordering::SeqCst), 2, "no reload while the value is current");
        slot.drop_value();
        assert_eq!(slot.peek(|v| *v), None);
        // A panic inside the load itself is recovered the same way, and a failing load says why.
        let panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _ = slot.with(&epoch, |_| false, || -> Result<u32, String> { panic!("the runtime crashed") }, |_| Ok(()));
        }));
        assert!(panicked.is_err());
        assert_eq!(slot.with(&epoch, |_| false, &mut load, |v| Ok(*v)), Ok(11), "usable again after a panicking load");
        // A load that fails says why in plain words (the slot is empty, so the load runs).
        slot.drop_value();
        let failing = || -> Result<u32, String> { Err("the models are not installed".to_string()) };
        assert_eq!(slot.with(&epoch, |_| false, failing, |v| Ok(*v)), Err("the models are not installed".to_string()), "a failed load says why in plain words");
    }

    // ----- memory gate -----------------------------------------------------------------------

    #[test]
    fn the_memory_gate_is_off_for_every_slot_unless_the_live_slot_is_asked() {
        for env in [None, Some(""), Some("0"), Some("off"), Some(" 0 ")] {
            assert!(!FastSlotKind::Live.gate_with(env), "live, {env:?}");
            assert!(!FastSlotKind::PostScan.gate_with(env), "post-scan, {env:?}");
        }
        assert!(FastSlotKind::Live.gate_with(Some("1")));
        assert!(FastSlotKind::Live.gate_with(Some(" 1 ")));
        assert!(!FastSlotKind::PostScan.gate_with(Some("1")), "post-scan results are what the PyTorch check validates");
        // And what the slots really load with, when the variable is not set in this process.
        if std::env::var_os("SCANCRAFT_SAM2_MEMORY_GATE").is_none() {
            assert!(!postprocess_config(FastSlotKind::Live).skip_low_quality_memory);
            assert!(!postprocess_config(FastSlotKind::PostScan).skip_low_quality_memory);
        }
    }

    // ----- selection cache -------------------------------------------------------------------

    fn temp_cache_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("scancraft-selcache-{tag}-{}", unique_suffix()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn a_benchmark_never_overwrites_a_variant_picked_while_it_ran() {
        let dir = temp_cache_dir("lost-update");
        let path = dir.join("selection-cache.json");
        let engine = SharedAiEngine::default();
        // The benchmark starts: it has read the cache (no choice yet).
        update_selection_cache(&path, |_| {}).unwrap();
        let read_before_the_benchmark = load_selection_cache(&path).unwrap();
        assert_eq!(read_before_the_benchmark.user_override_variant, None);
        // ~20 s later the user has picked a variant ...
        engine.set_live_variant_override_at(&path, Some(ModelVariant::Sam21Tiny512Mem2Fp32)).unwrap();
        // ... and the benchmark saves. The old code wrote back its own copy: the choice is gone.
        let mut old_way = read_before_the_benchmark.clone();
        old_way.auto_chosen_variant = Some(ModelVariant::Sam21Tiny512Mem2Fp16.dir_name().into());
        save_selection_cache(&path, &old_way).unwrap();
        assert_eq!(load_selection_cache(&path).unwrap().user_override_variant, None, "what the old sequence did");
        engine.set_live_variant_override_at(&path, Some(ModelVariant::Sam21Tiny512Mem2Fp32)).unwrap();
        // The new way merges its fields into what is on disk now.
        let saved = update_selection_cache(&path, |c| {
            c.auto_chosen_variant = Some(ModelVariant::Sam21Tiny512Mem2Fp16.dir_name().into());
            c.auto_mean_ms = Some(110.0);
        })
        .unwrap();
        let on_disk = load_selection_cache(&path).unwrap();
        assert_eq!(saved, on_disk);
        assert_eq!(on_disk.user_override_variant.as_deref(), Some(ModelVariant::Sam21Tiny512Mem2Fp32.dir_name()));
        assert_eq!(on_disk.auto_mean_ms, Some(110.0));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn rebenchmarking_forgets_the_results_but_keeps_the_users_choice() {
        let dir = temp_cache_dir("rebench");
        let path = dir.join("selection-cache.json");
        let engine = SharedAiEngine::default();
        engine.set_live_variant_override_at(&path, Some(ModelVariant::Sam21Tiny512Mem2Fp32)).unwrap();
        update_selection_cache(&path, |c| {
            c.auto_chosen_variant = Some("x".into());
            c.auto_mean_ms = Some(1.0);
            c.benchmarks = vec![CachedVariantBench { variant: "x".into(), provider: None, self_test_passed: true, mean_tracked_ms: Some(1.0) }];
        })
        .unwrap();
        let epoch = engine.live_epoch.load(Ordering::SeqCst);
        engine.rebenchmark_live_at(&path).unwrap();
        let c = load_selection_cache(&path).unwrap();
        assert!(c.benchmarks.is_empty() && c.auto_chosen_variant.is_none() && c.auto_mean_ms.is_none() && c.key.is_none());
        assert_eq!(c.user_override_variant.as_deref(), Some(ModelVariant::Sam21Tiny512Mem2Fp32.dir_name()));
        assert_eq!(engine.live_epoch.load(Ordering::SeqCst), epoch + 1, "loaded engines are out of date");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_variant_change_saves_the_choice_and_marks_the_engines_out_of_date() {
        let dir = temp_cache_dir("set-variant");
        let path = dir.join("nested").join("selection-cache.json");
        let engine = SharedAiEngine::default();
        let epoch = engine.live_epoch.load(Ordering::SeqCst);
        engine.set_live_variant_override_at(&path, Some(ModelVariant::Sam21Tiny512Mem2Fp16)).unwrap();
        assert_eq!(load_selection_cache(&path).unwrap().user_override_variant.as_deref(), Some(ModelVariant::Sam21Tiny512Mem2Fp16.dir_name()));
        engine.set_live_variant_override_at(&path, None).unwrap();
        assert_eq!(load_selection_cache(&path).unwrap().user_override_variant, None);
        assert_eq!(engine.live_epoch.load(Ordering::SeqCst), epoch + 2);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn concurrent_writers_lose_no_update_and_leave_no_temporary_file() {
        let dir = temp_cache_dir("concurrent");
        let path = dir.join("selection-cache.json");
        let threads: Vec<_> = (0..8)
            .map(|t| {
                let path = path.clone();
                std::thread::spawn(move || {
                    for i in 0..10 {
                        update_selection_cache(&path, |c| {
                            c.benchmarks.push(CachedVariantBench {
                                variant: format!("t{t}-{i}"),
                                provider: None,
                                self_test_passed: true,
                                mean_tracked_ms: None,
                            });
                        })
                        .unwrap();
                    }
                })
            })
            .collect();
        for t in threads {
            t.join().unwrap();
        }
        assert_eq!(load_selection_cache(&path).unwrap().benchmarks.len(), 80, "every read-modify-write kept");
        let leftovers: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().to_string())
            .filter(|n| n != "selection-cache.json")
            .collect();
        assert!(leftovers.is_empty(), "{leftovers:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    // ----- warm-up ---------------------------------------------------------------------------

    #[test]
    fn a_warm_up_goes_round_again_when_the_variant_changed_during_its_load() {
        let engine = Arc::new(SharedAiEngine::default());
        engine.warming_live.store(true, Ordering::SeqCst);
        let runs = AtomicU64::new(0);
        // The first load is running when the user changes the variant: the change bumps the
        // epoch and asks for a warm-up, which finds one running and only leaves the request.
        let e = Arc::clone(&engine);
        e.warm_loop(|engine| {
            if runs.fetch_add(1, Ordering::SeqCst) == 0 {
                engine.invalidate_live();
                // `warm_up_live` while the thread runs: no second thread, a request.
                assert!(engine.warming_live.load(Ordering::SeqCst));
                engine.rewarm_requested.store(true, Ordering::SeqCst);
            }
            Ok(())
        });
        assert_eq!(runs.load(Ordering::SeqCst), 2, "the second load follows the new choice");
        assert!(!engine.warming_live.load(Ordering::SeqCst));
        // An epoch change without a request is enough as well.
        let runs = AtomicU64::new(0);
        engine.warming_live.store(true, Ordering::SeqCst);
        engine.warm_loop(|engine| {
            if runs.fetch_add(1, Ordering::SeqCst) == 0 {
                engine.invalidate_live();
            }
            Ok(())
        });
        assert_eq!(runs.load(Ordering::SeqCst), 2);
        // A failing load does not loop.
        let runs = AtomicU64::new(0);
        engine.warming_live.store(true, Ordering::SeqCst);
        engine.warm_loop(|engine| {
            runs.fetch_add(1, Ordering::SeqCst);
            engine.rewarm_requested.store(true, Ordering::SeqCst);
            Err("no models".into())
        });
        assert_eq!(runs.load(Ordering::SeqCst), 1);
        assert!(!engine.warming_live.load(Ordering::SeqCst));
    }

    #[test]
    fn asking_for_a_warm_up_while_one_runs_leaves_a_request_instead_of_being_ignored() {
        let engine = Arc::new(SharedAiEngine::default());
        engine.warming_live.store(true, Ordering::SeqCst);
        engine.warm_up_live_with(|_| panic!("no second thread while one runs"));
        assert!(engine.rewarm_requested.load(Ordering::SeqCst));
        assert!(engine.warming_live.load(Ordering::SeqCst));
        // Nothing running and nothing loadable: a thread starts, fails, and ends.
        let engine = Arc::new(SharedAiEngine::default());
        let (tx, rx) = mpsc::channel();
        engine.warm_up_live_with(move |_| {
            tx.send(()).unwrap();
            Err("no models".into())
        });
        rx.recv_timeout(Duration::from_secs(10)).unwrap();
        for _ in 0..100 {
            if !engine.warming_live.load(Ordering::SeqCst) {
                break;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        assert!(!engine.warming_live.load(Ordering::SeqCst));
    }

    #[test]
    fn a_panic_in_the_warm_up_load_clears_the_flag_and_says_the_failure() {
        let engine = Arc::new(SharedAiEngine::default());
        engine.warming_live.store(true, Ordering::SeqCst);
        // The model panics during the load. The catch here only keeps this test running on the
        // old code, where the panic escapes the loop and skips both of its exits.
        let escaped = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            engine.warm_loop(|_| -> Result<(), String> { panic!("the model crashed") });
        }))
        .is_err();
        assert!(!escaped, "the warm-up loop catches a panic in the model load");
        assert!(
            !engine.warming_live.load(Ordering::SeqCst),
            "a panicking load must not leave the engine warming up until a restart"
        );
        assert!(!engine.is_live_loaded(), "the slot is not left in use either");
        let why = engine.live_warm_up_failure().expect("the failure is said in plain words");
        assert!(why.contains("the model crashed"), "the reason is named: {why}");
        // A later warm-up runs again instead of being deflected, and clears the note.
        let ran = AtomicU64::new(0);
        engine.warming_live.store(true, Ordering::SeqCst);
        engine.warm_loop(|_| {
            ran.fetch_add(1, Ordering::SeqCst);
            Ok(())
        });
        assert_eq!(ran.load(Ordering::SeqCst), 1, "a warm-up runs again after the panic");
        assert!(!engine.warming_live.load(Ordering::SeqCst));
        assert!(engine.live_warm_up_failure().is_none(), "a warm-up that runs again clears the last failure");
    }

    #[test]
    fn a_warm_up_after_a_panicking_one_runs_instead_of_being_deflected() {
        // The review's reproduction, through the real entry point: after a panicking load the
        // flag stayed set, so every later warm-up only set rewarm_requested and returned.
        let engine = Arc::new(SharedAiEngine::default());
        let (tx, rx) = mpsc::channel();
        engine.warm_up_live_with(move |_| {
            tx.send(()).unwrap();
            panic!("the model crashed")
        });
        rx.recv_timeout(Duration::from_secs(10)).unwrap();
        // The warm-up thread ends and clears the flag (old code: it never clears, the wait below
        // runs out and this assertion fails).
        let mut ended = false;
        for _ in 0..100 {
            if !engine.warming_live.load(Ordering::SeqCst) {
                ended = true;
                break;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        assert!(ended, "the panicking warm-up ends and clears the flag");
        assert!(engine.live_warm_up_failure().is_some(), "the failure is noted");
        // A second warm-up runs its load instead of being deflected by the stuck flag.
        let (tx2, rx2) = mpsc::channel();
        engine.warm_up_live_with(move |_| {
            tx2.send(()).unwrap();
            Ok(())
        });
        rx2.recv_timeout(Duration::from_secs(10)).expect("a second warm-up runs its load after the panic");
        for _ in 0..100 {
            if !engine.warming_live.load(Ordering::SeqCst) {
                break;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        assert!(!engine.warming_live.load(Ordering::SeqCst));
        assert!(engine.live_warm_up_failure().is_none(), "the running warm-up cleared the note");
    }

    #[test]
    fn a_successful_load_of_the_live_slot_clears_the_warm_up_note() {
        let engine = Arc::new(SharedAiEngine::default());
        // A background warm-up panics in the model: the note is set, the flag cleared (the F1 fix
        // of the small-faults report).
        engine.warming_live.store(true, Ordering::SeqCst);
        engine.warm_loop(|_| -> Result<(), String> { panic!("the model crashed") });
        assert!(!engine.warming_live.load(Ordering::SeqCst));
        let why = engine.live_warm_up_failure().expect("the panicking warm-up is noted");
        // The live worker's helper loads the model itself, through the live slot's load
        // (`with_live_segmenter_meta` -> `with_fast_segmenter_meta` -> `with_fast_slot`): a
        // successful load clears the note. Nothing else would: `warm_up_live_with` returns early
        // once the slot is loaded, so `warm_loop` never runs again. (The real load needs the
        // installed models, which the test sandbox does not have; the test drives the same wiring
        // the helper's path delegates to, with a stand-in slot and loader.)
        let live = Slot::default();
        engine.with_fast_slot(FastSlotKind::Live, &live, |_| false, || Ok(()), |_| Ok(())).expect("the helper's load succeeds");
        assert!(
            engine.live_warm_up_failure().is_none(),
            "the note survived a successful load of the live slot: {why}"
        );
        // A load that fails keeps the note: the AI still does not run.
        engine.warming_live.store(true, Ordering::SeqCst);
        engine.warm_loop(|_| -> Result<(), String> { panic!("the model crashed") });
        let live2 = Slot::default();
        assert!(engine.with_fast_slot(FastSlotKind::Live, &live2, |_| false, || -> Result<(), String> { Err("no models".to_string()) }, |_| Ok(())).is_err());
        assert!(engine.live_warm_up_failure().is_some(), "a failed load cleared the note");
        // The post-scan slot is its own instance: its load says nothing about the live one.
        let post = Slot::default();
        engine.with_fast_slot(FastSlotKind::PostScan, &post, |_| false, || Ok(()), |_| Ok(())).expect("the post-scan load succeeds");
        assert!(engine.live_warm_up_failure().is_some(), "the post-scan slot cleared the live note");
    }

    /// The review's finding 3: the note tests called `load_fast_slot` directly, so removing the
    /// wrapper from the helper's load path left every test green. They now drive `with_fast_slot`
    /// — the wiring `with_fast_segmenter_meta` (the helper's path) delegates to — with a stand-in
    /// slot and loader; removing the wrapper inside `with_fast_slot` fails them.
    #[test]
    fn a_load_through_the_helpers_wiring_clears_the_note_and_a_failed_one_keeps_it() {
        let engine = SharedAiEngine::default();
        engine.warming_live.store(true, Ordering::SeqCst);
        engine.warm_loop(|_| -> Result<(), String> { panic!("the model crashed") });
        assert!(engine.live_warm_up_failure().is_some(), "the panicking warm-up is noted");
        // The helper's path: `with_live_segmenter_meta` -> `with_fast_segmenter_meta` ->
        // `with_fast_slot`. Driven here with a stand-in slot and loader.
        let slot = Slot::default();
        let out = engine.with_fast_slot(FastSlotKind::Live, &slot, |_| false, || Ok(7u32), |v| Ok(*v + 1));
        assert_eq!(out.expect("the stand-in load succeeds"), 8, "the loaded value did not reach op");
        assert!(engine.live_warm_up_failure().is_none(), "the note survived a load through the helper's wiring");
        // A second run reuses the loaded value (same epoch): no load, and the note stays cleared.
        let mut loads = 0;
        let out2 = engine.with_fast_slot(FastSlotKind::Live, &slot, |_| false, || {
            loads += 1;
            Ok(7u32)
        }, |v| Ok(*v));
        assert_eq!(out2.expect("the loaded value runs"), 7);
        assert_eq!(loads, 0, "the slot reloaded although nothing changed");
        // A failed load keeps the note: the AI still does not run.
        engine.warming_live.store(true, Ordering::SeqCst);
        engine.warm_loop(|_| -> Result<(), String> { panic!("the model crashed") });
        let slot2 = Slot::default();
        assert!(engine.with_fast_slot(FastSlotKind::Live, &slot2, |_| false, || -> Result<u32, String> { Err("no models".to_string()) }, |v| Ok(*v)).is_err());
        assert!(engine.live_warm_up_failure().is_some(), "a failed load cleared the note");
        // The post-scan slot never touches the live note.
        let post = Slot::default();
        engine.with_fast_slot(FastSlotKind::PostScan, &post, |_| false, || Ok(1u32), |v| Ok(*v)).expect("the post-scan load succeeds");
        assert!(engine.live_warm_up_failure().is_some(), "the post-scan slot cleared the live note");
    }

    #[test]
    fn a_warm_up_request_that_finds_the_engine_loaded_clears_the_stale_note() {
        let engine = Arc::new(SharedAiEngine::default());
        // A background warm-up panics: the note is set.
        engine.warming_live.store(true, Ordering::SeqCst);
        engine.warm_loop(|_| -> Result<(), String> { panic!("the model crashed") });
        assert!(engine.live_warm_up_failure().is_some());
        // The worker's helper is loading the model now: it holds the live slot's lock for the
        // whole load (`Slot::with`), which is what `is_live_loaded` sees as busy.
        let loading = engine.live.cell.lock().unwrap();
        let ran = Arc::new(AtomicBool::new(false));
        let ran2 = Arc::clone(&ran);
        engine.warm_up_live_with(move |_| {
            ran2.store(true, Ordering::SeqCst);
            Ok(())
        });
        // No warm-up thread started (the engine is loaded or loading), and the stale note is
        // gone — old code returned early here and kept the note, so every later NeedsClick or
        // Locking showed the old failure although the AI works.
        std::thread::sleep(Duration::from_millis(100));
        assert!(!ran.load(Ordering::SeqCst), "a warm-up ran although the engine is loaded");
        assert!(
            engine.live_warm_up_failure().is_none(),
            "the stale note survived a warm-up request that found the engine loaded"
        );
        drop(loading);
    }

    // ----- override on the CPU ---------------------------------------------------------------

    #[test]
    fn a_choice_that_runs_on_the_cpu_needs_no_gpu_self_test() {
        let bench = |provider: &str, passed: bool, ms: Option<f32>| {
            vec![CachedVariantBench {
                variant: ModelVariant::Sam21Tiny512Mem2Fp32.dir_name().into(),
                provider: Some(provider.into()),
                self_test_passed: passed,
                mean_tracked_ms: ms,
            }]
        };
        let v = ModelVariant::Sam21Tiny512Mem2Fp32;
        let cpu = CachedProvider::Cpu;
        let dml = CachedProvider::DirectMl { device_id: 0, adapter_name: "Radeon".into() };
        // The GPU test failed, the variant was timed on the CPU, the auto winner runs there too.
        assert!(override_check(&bench("CPU", false, Some(900.0)), v, &cpu).is_ok());
        assert!(override_check(&bench("CPU", true, Some(900.0)), v, &cpu).is_ok());
        // A DirectML target still needs the passed self-test ...
        assert!(override_check(&bench(&dml.display(), false, Some(100.0)), v, &dml).unwrap_err().contains("failed its GPU self-test"));
        assert!(override_check(&bench(&dml.display(), true, Some(100.0)), v, &dml).is_ok());
        // ... and a CPU entry still needs a timing and the right provider.
        assert!(override_check(&bench("CPU", false, None), v, &cpu).unwrap_err().contains("did not complete"));
        assert!(override_check(&bench(&dml.display(), true, Some(100.0)), v, &cpu).unwrap_err().contains("only tested on"));
    }

    #[test]
    fn a_cache_clear_that_finds_the_slot_busy_is_done_by_its_next_run() {
        let slot: Slot<u32> = Slot::default();
        let epoch = AtomicU64::new(0);
        slot.with(&epoch, |_| false, || Ok(5), |_| Ok(())).unwrap();
        let cleared = std::cell::Cell::new(0);
        // Free slot: cleared at once, nothing left pending.
        slot.clear_or_defer(|_| cleared.set(cleared.get() + 1));
        assert_eq!(cleared.get(), 1);
        assert!(!slot.take_clear_request());
        // Busy slot: the request is remembered, the next run takes it exactly once.
        {
            let _held = slot.cell.lock().unwrap();
            slot.clear_or_defer(|_| cleared.set(cleared.get() + 1));
        }
        assert_eq!(cleared.get(), 1, "not run on a busy slot");
        assert!(slot.take_clear_request(), "the next run must clear");
        assert!(!slot.take_clear_request(), "and only once");
    }

    #[test]
    fn a_refresh_keeps_the_download_error_until_something_is_installed() {
        let dir = std::env::temp_dir().join(format!("scancraft-carry-err-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let mut previous = inspect_pack_in(&dir.join("m"), &dir.join("r"), None);
        previous.live_models_error = Some("512 px mem2 FP16 could not be downloaded".into());
        let fresh = inspect_pack_in(&dir.join("m"), &dir.join("r"), None);
        assert_eq!(carry_live_models_error(&previous, fresh.clone()).live_models_error, previous.live_models_error);
        // Something got installed since: the old reason no longer applies.
        let mut installed = fresh.clone();
        installed.installed_live_variants.push(ModelVariant::Sam21Tiny512Mem2Fp16);
        assert!(carry_live_models_error(&previous, installed).live_models_error.is_none());
        // Another folder: not carried either.
        let other = inspect_pack_in(&dir.join("m2"), &dir.join("r"), None);
        assert!(carry_live_models_error(&previous, other).live_models_error.is_none());
    }

    #[test]
    fn status_reads_do_not_wait_for_a_load_in_progress() {
        let engine = Arc::new(SharedAiEngine::default());
        let (started_tx, started_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel::<()>();
        let loader = {
            let engine = Arc::clone(&engine);
            std::thread::spawn(move || {
                let _ = engine.live.with(
                    &engine.live_epoch,
                    |_| false,
                    || {
                        started_tx.send(()).unwrap();
                        let _ = release_rx.recv();
                        Err("stopped".to_string())
                    },
                    |_| Ok(()),
                );
            })
        };
        started_rx.recv_timeout(Duration::from_secs(10)).unwrap();
        // While the "load" runs (a real one takes ~20 s), none of the UI thread's reads may wait.
        let e = Arc::clone(&engine);
        within_10s(move || {
            assert!(e.live_summary().is_none());
            assert!(e.active_live_variant().is_none());
            assert!(e.provider_summary().is_none());
            assert!(e.is_live_loaded(), "a busy slot counts as loaded: no second warm-up starts");
            e.clear_vision_caches();
        });
        release_tx.send(()).unwrap();
        loader.join().unwrap();
        assert!(!engine.is_live_loaded());
    }

    #[test]
    fn changing_the_live_variant_never_waits_for_a_busy_live_slot() {
        let dir = std::env::temp_dir().join(format!("scancraft-override-busy-{}", std::process::id()));
        crate::app::tests::test_tmp::register(&dir);
        let _ = std::fs::remove_dir_all(&dir);
        let cache_path = dir.join("selection-cache.json");
        let engine = Arc::new(SharedAiEngine::default());
        // The slot is held, as a warm-up holds it while the models load.
        let held = engine.live.cell.lock().unwrap();
        let before = engine.live_epoch.load(Ordering::SeqCst);
        {
            let (e, path) = (Arc::clone(&engine), cache_path.clone());
            within_10s(move || e.set_live_variant_override_at(&path, Some(ModelVariant::Sam21Tiny512Mem2Fp32)).unwrap());
        }
        drop(held);
        assert_eq!(engine.live_epoch.load(Ordering::SeqCst), before + 1, "both fast engines reload on next use");
        let saved = load_selection_cache(&cache_path).unwrap();
        assert_eq!(saved.user_override_variant.as_deref(), Some(ModelVariant::Sam21Tiny512Mem2Fp32.dir_name()));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn post_scan_fast_mode_has_its_own_segmenter_slot() {
        let engine = SharedAiEngine::default();
        let live = engine.fast_slot(FastSlotKind::Live) as *const Slot<LoadedLiveEngine>;
        let post = engine.fast_slot(FastSlotKind::PostScan) as *const Slot<LoadedLiveEngine>;
        assert_ne!(live, post, "Clean's clicks must not reset the live mask's SAM memory");
        assert_eq!(live, &engine.live as *const _);

        // Holding the live mask's segmenter (a stream running) does not make Clean's AI Object wait.
        // The loader fails at once, so the check does not depend on models installed on this PC
        // (with them, a real load and self-test can take longer than the timeout).
        let engine = Arc::new(engine);
        let held = engine.live.cell.lock().unwrap();
        let e = Arc::clone(&engine);
        let res = within_10s(move || {
            e.fast_slot(FastSlotKind::PostScan).with(
                &e.live_epoch,
                |_| true,
                || Err::<LoadedLiveEngine, String>("no models".into()),
                |_| Ok(()),
            )
        });
        drop(held);
        assert!(res.is_err(), "the failing loader's error comes back");
    }

    #[test]
    fn live_segmenter_keeps_no_vision_cache_and_post_scan_keeps_one() {
        assert_eq!(FastSlotKind::Live.vision_cache_capacity(), 0);
        assert_eq!(FastSlotKind::PostScan.vision_cache_capacity(), scancraft_segment::DEFAULT_VISION_CACHE_CAP);
    }

    // ----- chosen variant must have passed its self-test -------------------------------------

    #[test]
    fn a_chosen_variant_without_a_passed_self_test_is_not_used() {
        let adapters = vec![CachedAdapter {
            device_id: 0,
            name: "Radeon 890M".into(),
            vendor_id: 0x1002,
            device_pci_id: 0x150E,
            driver_version: None,
        }];
        let fp16 = ModelVariant::Sam21Tiny512Mem2Fp16;
        let fp32 = ModelVariant::Sam21Tiny512Mem2Fp32;
        let cands = vec![
            (fp16, ModelFiles::for_variant(fp16, Path::new("/m/fp16"))),
            (fp32, ModelFiles::for_variant(fp32, Path::new("/m/fp32"))),
        ];
        let key = build_cache_key(&cands, &adapters);
        let dml = CachedProvider::DirectMl { device_id: 0, adapter_name: "Radeon 890M".into() };
        let bench = |v: ModelVariant, provider: &str, passed: bool, ms: Option<f32>| CachedVariantBench {
            variant: v.dir_name().into(),
            provider: Some(provider.into()),
            self_test_passed: passed,
            mean_tracked_ms: ms,
        };
        let dml_name = dml.display();
        let mut cache = SelectionCache {
            key: Some(key.clone()),
            auto_chosen_variant: Some(fp16.dir_name().into()),
            auto_provider: Some(dml.clone()),
            auto_mean_ms: Some(120.0),
            benchmarks: vec![bench(fp16, &dml_name, true, Some(120.0)), bench(fp32, &dml_name, true, Some(150.0))],
            user_override_variant: Some(fp32.dir_name().into()),
            ..Default::default()
        };
        // Passed on the provider it loads with: used.
        assert_eq!(resolve_cached_live_choice(&cache, &key, &cands).unwrap().0, fp32);
        assert!(accepted_override(&cache, &cands, &dml).1.is_none());

        // Failed its GPU self-test (the benchmark then fell back to CPU): the auto choice stays.
        cache.benchmarks[1] = bench(fp32, "CPU", false, Some(900.0));
        assert_eq!(resolve_cached_live_choice(&cache, &key, &cands).unwrap().0, fp16);
        let (accepted, why) = accepted_override(&cache, &cands, &dml);
        assert!(accepted.is_none());
        assert!(why.unwrap().contains("failed its GPU self-test"));

        // Passed, but only on another provider than the one it would be loaded on.
        cache.benchmarks[1] = bench(fp32, "CPU", true, Some(900.0));
        assert_eq!(resolve_cached_live_choice(&cache, &key, &cands).unwrap().0, fp16);
        assert!(accepted_override(&cache, &cands, &dml).1.unwrap().contains("only tested on CPU"));

        // No benchmark on record at all.
        cache.benchmarks.truncate(1);
        assert_eq!(resolve_cached_live_choice(&cache, &key, &cands).unwrap().0, fp16);
        assert!(accepted_override(&cache, &cands, &dml).1.unwrap().contains("no benchmark"));

        // An override for a variant that is not installed is simply ignored (no message).
        cache.user_override_variant = Some(ModelVariant::Sam21Tiny512Mem4Fp16.dir_name().into());
        assert_eq!(accepted_override(&cache, &cands, &dml), (None, None));
    }

    // ----- downloads with a stubbed network --------------------------------------------------

    /// Records every call; the GitHub fetch of the listed variants fails, the rest pretends to work.
    struct StubFetcher {
        github_fails_for: Vec<ModelVariant>,
        hf_ok: bool,
        runtime_ok: bool,
        calls: Mutex<Vec<String>>,
    }

    impl StubFetcher {
        fn new(github_fails_for: &[ModelVariant], hf_ok: bool, runtime_ok: bool) -> Self {
            Self { github_fails_for: github_fails_for.to_vec(), hf_ok, runtime_ok, calls: Mutex::new(Vec::new()) }
        }
        fn called(&self, what: &str) -> bool {
            self.calls.lock().unwrap().iter().any(|c| c == what)
        }
    }

    impl PackFetcher for StubFetcher {
        fn variant_from_github(&self, variant: ModelVariant, _dest: &Path, _base: &str) -> Result<(), String> {
            self.calls.lock().unwrap().push(format!("github:{}", variant.dir_name()));
            if self.github_fails_for.contains(&variant) {
                Err("Download failed (exit code: 6) for github".to_string())
            } else {
                Ok(())
            }
        }
        fn model_1024_from_huggingface(&self, _dir: &Path) -> Result<(), String> {
            self.calls.lock().unwrap().push("hf".to_string());
            if self.hf_ok { Ok(()) } else { Err("hf unreachable".to_string()) }
        }
        fn runtime(&self, _dir: &Path) -> Result<(), String> {
            self.calls.lock().unwrap().push("runtime".to_string());
            if self.runtime_ok { Ok(()) } else { Err("nuget unreachable".to_string()) }
        }
    }

    const ALL_GITHUB: [ModelVariant; 3] = [
        ModelVariant::Sam21Tiny1024Fp32,
        ModelVariant::Sam21Tiny512Mem2Fp16,
        ModelVariant::Sam21Tiny512Mem2Fp32,
    ];

    #[test]
    fn github_down_still_fetches_the_runtime_and_names_the_missing_live_models() {
        // GitHub unreachable: the 1024 px model comes from Hugging Face, both 512 px models fail.
        // Before the fix the first 512 px failure returned early and the runtime was never fetched.
        let fetcher = StubFetcher::new(&ALL_GITHUB, true, true);
        let root = Path::new("/nonexistent/scancraft-ai");
        let report = run_pack_download(&fetcher, &root.join("m/sam21-tiny-video-onnx"), &root.join("rt"), &root.join("m"), "https://x");
        assert!(fetcher.called("hf"));
        assert!(fetcher.called("runtime"), "the runtime must be fetched whatever happened to the live models");
        assert!(report.model_1024.is_none() && report.runtime.is_none());
        assert_eq!(report.live.len(), 2);
        assert!(report.blocking_message().is_none(), "missing live models do not block AI");
        let live = report.live_message().unwrap();
        assert!(live.contains("512") && live.contains("exit code: 6"), "{live}");
    }

    #[test]
    fn a_missing_1024_model_or_runtime_is_reported_as_blocking_but_the_rest_still_runs() {
        let fetcher = StubFetcher::new(&ALL_GITHUB, false, false);
        let root = Path::new("/nonexistent/scancraft-ai");
        let report = run_pack_download(&fetcher, &root.join("m/sam21-tiny-video-onnx"), &root.join("rt"), &root.join("m"), "https://x");
        assert!(fetcher.called("github:sam21-tiny-512-mem2-fp16") && fetcher.called("runtime"));
        let msg = report.blocking_message().unwrap();
        assert!(msg.contains("Hugging Face fallback failed") && msg.contains("nuget unreachable"), "{msg}");
        let err = finish_pack_download(report, &root.join("m/sam21-tiny-video-onnx"), &root.join("rt"), &root.join("m")).unwrap_err();
        assert!(err.contains("512"), "the live models' reason is not lost: {err}");

        // Everything reachable: nothing to report.
        let ok = StubFetcher::new(&[], true, true);
        let report = run_pack_download(&ok, &root.join("m/sam21-tiny-video-onnx"), &root.join("rt"), &root.join("m"), "https://x");
        assert!(report.blocking_message().is_none() && report.live_message().is_none());
        assert!(!ok.called("hf"));
    }

    #[test]
    fn the_512_only_download_tries_every_variant_and_says_which_failed() {
        let root = Path::new("/nonexistent/scancraft-ai");
        let models = root.join("m/sam21-tiny-video-onnx");
        // Both fail: an error with the reason.
        let both = StubFetcher::new(&ALL_GITHUB, true, true);
        let err = download_live_variants_with(&both, &DEFAULT_LIVE_VARIANTS, false, &models, &root.join("rt"), "https://x").unwrap_err();
        assert!(err.contains("exit code: 6"), "{err}");
        assert!(err.starts_with("The faster AI models could not be downloaded") && !err.contains("512"), "this is the status line: {err}");
        assert!(both.called("github:sam21-tiny-512-mem2-fp32"), "the second variant is still tried");
        // One fails: the call succeeds and the status names what is missing.
        let one = StubFetcher::new(&[ModelVariant::Sam21Tiny512Mem2Fp16], true, true);
        let status = download_live_variants_with(&one, &DEFAULT_LIVE_VARIANTS, false, &models, &root.join("rt"), "https://x").unwrap();
        assert!(status.live_models_error.unwrap().contains("exit code: 6"));
        // The optional mem4 pack: a partial failure is a note about optional models, not the
        // live models' error (live tracking runs on mem2).
        let one = StubFetcher::new(&[ModelVariant::Sam21Tiny512Mem4Fp16], true, true);
        let status = download_live_variants_with(&one, &OPTIONAL_MEM4_VARIANTS, true, &models, &root.join("rt"), "https://x").unwrap();
        assert!(status.live_models_error.is_none(), "{:?}", status.live_models_error);
        assert!(status.optional_models_error.as_deref().is_some_and(|m| m.contains("exit code: 6")));
        // A plain refresh keeps the note until something is installed.
        let fresh = inspect_pack_in(&models, &root.join("rt"), None);
        assert_eq!(carry_live_models_error(&status, fresh).optional_models_error, status.optional_models_error);
    }
}
