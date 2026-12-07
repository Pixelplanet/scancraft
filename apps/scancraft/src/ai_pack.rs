//! Optional AI Pack manager for SAM 2.1 video segmentation on ONNX Runtime + DirectML.
//!
//! Nothing is ever downloaded automatically. The pack lives outside the repository under
//! `%LOCALAPPDATA%/ScanCraft/ai/` (or `SCANCRAFT_SAM2_DIR` / `SCANCRAFT_ORT_DIR`), and every
//! model graph and runtime binary is verified against its pinned SHA-256 before loading.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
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

/// What the models are for, in plain words: the consent dialog, the AI Segment button's tooltip
/// and the installer's task all say this.
pub const PURPOSE_SENTENCE: &str =
    "AI segmentation lets you pick the object to keep with one click in Clean, and can show a live mask of the object while scanning.";
/// What installing them means for the user: said wherever they are offered. The download and the
/// segmentation run locally; the bundled Microsoft DirectML component has its own licence and
/// diagnostics notice, which the consent dialog shows in full (do not claim "nothing is sent"
/// while that notice is on the same screen).
pub const DOWNLOAD_SENTENCE: &str =
    "It downloads about 600 MB once (SAM 2.1 models and the ONNX Runtime/DirectML libraries) and runs on this PC: your scans and images are not uploaded. The Microsoft DirectML component has its own licence and diagnostics notice.";

/// The label of the download job (the status line shows it while it runs).
pub const DOWNLOAD_JOB_LABEL: &str = "Downloading AI models";

/// The AI Segment ribbon button's tooltip before the models are installed (one static string:
/// ribbon tooltips are `&'static str`).
pub const INSTALL_TOOLTIP: &str =
    "AI segmentation picks the object to keep with one click in Clean. The AI models are not installed: click to install them (about 600 MB once, runs on this PC; your scans and images are not uploaded. The Microsoft DirectML component has its own licence and diagnostics notice).";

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
}

impl AiPackStatus {
    pub fn total_mb(&self) -> f32 {
        (self.models_bytes + self.live_models_bytes + self.runtime_bytes) as f32 / 1_000_000.0
    }
}

/// Shared lazy holder for the loaded ONNX Runtime + verified SAM 2.1 segmenters (1024 px post-scan
/// and fast 512 px live capture).
#[derive(Default)]
pub struct SharedAiEngine {
    inner: Mutex<Option<LoadedAiEngine>>,
    live: Mutex<Option<LoadedLiveEngine>>,
    warming_live: AtomicBool,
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
        let guard = self.inner.lock().ok()?;
        let loaded = guard.as_ref()?;
        Some(format_provider(loaded.segmenter.provider(), loaded.report.as_ref()))
    }

    pub fn live_summary(&self) -> Option<String> {
        let guard = self.live.lock().ok()?;
        let loaded = guard.as_ref()?;
        Some(loaded.summary.clone())
    }

    pub fn active_live_variant(&self) -> Option<ModelVariant> {
        let guard = self.live.lock().ok()?;
        guard.as_ref().map(|l| l.variant)
    }

    pub fn is_live_loaded(&self) -> bool {
        self.live.lock().ok().is_some_and(|g| g.is_some())
    }

    pub fn is_live_warming_up(&self) -> bool {
        self.warming_live.load(Ordering::Relaxed)
    }

    /// Preloads the live SAM 2.1 engine on a background thread when not yet loaded.
    pub fn warm_up_live(self: &Arc<Self>) {
        if self.is_live_loaded() || self.warming_live.swap(true, Ordering::SeqCst) {
            return;
        }
        let engine = Arc::clone(self);
        std::thread::Builder::new()
            .name("scancraft-ai-warmup".into())
            .spawn(move || {
                let res = engine.with_live_segmenter_meta(|_, _| Ok(()));
                if let Err(e) = res {
                    log::debug!("live_ai background warm-up skipped/failed: {e}");
                }
                engine.warming_live.store(false, Ordering::SeqCst);
            })
            .ok();
    }

    /// Saves a user override for the live SAM 2.1 variant (`None` = Auto fastest) and unloads any
    /// previously loaded live engine so the next use loads the chosen variant.
    pub fn set_live_variant_override(&self, variant: Option<ModelVariant>) -> Result<(), String> {
        let cache_path = default_selection_cache_path();
        let mut cache = load_selection_cache(&cache_path).unwrap_or_default();
        cache.user_override_variant = variant.map(|v| v.dir_name().to_string());
        save_selection_cache(&cache_path, &cache)?;
        if let Ok(mut guard) = self.live.lock() {
            *guard = None;
        }
        Ok(())
    }

    /// Clears cached benchmark results, reloads and benchmarks installed live variants, and returns
    /// the refreshed pack status.
    pub fn rebenchmark_live(&self) -> Result<AiPackStatus, String> {
        let cache_path = default_selection_cache_path();
        if let Some(mut cache) = load_selection_cache(&cache_path) {
            cache.key = None;
            cache.auto_chosen_variant = None;
            cache.auto_provider = None;
            cache.auto_mean_ms = None;
            cache.benchmarks.clear();
            let _ = save_selection_cache(&cache_path, &cache);
        }
        if let Ok(mut guard) = self.live.lock() {
            *guard = None;
        }
        self.with_live_segmenter_meta(|_, _| Ok(()))?;
        Ok(inspect_pack(Some(self)))
    }

    pub fn unload(&self) {
        if let Ok(mut guard) = self.inner.lock() {
            *guard = None;
        }
        if let Ok(mut guard) = self.live.lock() {
            *guard = None;
        }
    }

    pub fn clear_vision_caches(&self) {
        if let Ok(mut guard) = self.inner.lock() {
            if let Some(loaded) = guard.as_mut() {
                loaded.segmenter.clear_vision_cache();
            }
        }
        if let Ok(mut guard) = self.live.lock() {
            if let Some(loaded) = guard.as_mut() {
                loaded.segmenter.clear_vision_cache();
            }
        }
    }

    /// Runs `op` with the loaded, SHA-256 verified [`Sam2VideoSegmenter`] (1024 px post-scan
    /// quality, loading once on first use via DirectML hardware self-test with CPU fallback).
    pub fn with_segmenter<T>(&self, op: impl FnOnce(&mut Sam2VideoSegmenter, &str) -> Result<T, String>) -> Result<T, String> {
        ensure_hash_cache();
        let mut guard = self.inner.lock().map_err(|_| "AI engine lock poisoned".to_string())?;
        let models_dir = effective_models_dir();
        let runtime_dir = effective_runtime_dir();

        let needs_reload = match guard.as_ref() {
            Some(loaded) => loaded.models_dir != models_dir || loaded.runtime_dir != runtime_dir,
            None => true,
        };
        if needs_reload {
            let loaded = load_engine(&models_dir, &runtime_dir)?;
            *guard = Some(loaded);
        }
        let loaded = guard.as_mut().ok_or_else(|| "AI engine unavailable".to_string())?;
        let summary = format_provider(loaded.segmenter.provider(), loaded.report.as_ref());
        op(&mut loaded.segmenter, &summary)
    }

    /// Runs `op` with the fastest passing 512 px variant for live capture segmentation (falling
    /// back to the 1024 px post-scan model only if no fast 512 px variant is installed).
    #[allow(dead_code)]
    pub fn with_live_segmenter<T>(&self, op: impl FnOnce(&mut Sam2VideoSegmenter, &str) -> Result<T, String>) -> Result<T, String> {
        self.with_live_segmenter_meta(|seg, meta| op(seg, &meta.summary))
    }

    /// Runs `op` with the live segmenter plus variant, provider and first-load timing metadata.
    pub fn with_live_segmenter_meta<T>(&self, op: impl FnOnce(&mut Sam2VideoSegmenter, &LiveEngineMeta) -> Result<T, String>) -> Result<T, String> {
        ensure_hash_cache();
        let mut guard = self.live.lock().map_err(|_| "Live AI engine lock poisoned".to_string())?;
        let models_dir = effective_models_dir();
        let models_root = live_models_root(&models_dir);
        let runtime_dir = effective_runtime_dir();

        let needs_reload = match guard.as_ref() {
            Some(loaded) => loaded.models_root != models_root || loaded.runtime_dir != runtime_dir,
            None => true,
        };
        if needs_reload {
            let loaded = load_live_engine(&models_dir, &models_root, &runtime_dir)?;
            *guard = Some(loaded);
        }
        let loaded = guard.as_mut().ok_or_else(|| "Live AI engine unavailable".to_string())?;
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

fn save_selection_cache(path: &Path, cache: &SelectionCache) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| format!("create {}: {e}", parent.display()))?;
    }
    let bytes = serde_json::to_vec_pretty(cache).map_err(|e| format!("serialize cache: {e}"))?;
    let tmp = path.with_extension("json.tmp");
    std::fs::write(&tmp, bytes).map_err(|e| format!("write {}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, path).map_err(|e| format!("save {}: {e}", path.display()))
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
    let chosen = cache
        .user_override_variant
        .as_deref()
        .and_then(ModelVariant::from_dir_name)
        .filter(|v| candidates.iter().any(|(cv, _)| cv == v))
        .unwrap_or(auto_variant);
    let mean_ms = cache
        .benchmarks
        .iter()
        .find(|b| b.variant == chosen.dir_name())
        .and_then(|b| b.mean_tracked_ms)
        .or_else(|| (chosen == auto_variant).then_some(cache.auto_mean_ms).flatten());
    Some((chosen, provider, mean_ms))
}

fn load_live_engine(models_dir: &Path, models_root: &Path, runtime_dir: &Path) -> Result<LoadedLiveEngine, String> {
    let t0 = std::time::Instant::now();
    let candidates = discover_live_candidates(models_dir, models_root);
    if candidates.is_empty() {
        return Err("No verified SAM 2.1 model variants installed".to_string());
    }
    let runtime_files = RuntimeFiles::ort_1244_dml_from_dir(runtime_dir);
    runtime_files.verify_all().map_err(|e| format!("ONNX Runtime check failed: {e}"))?;
    let ort = OrtRuntime::init(&runtime_files).map_err(|e| format!("Could not initialize ONNX Runtime: {e}"))?;

    let cache_path = default_selection_cache_path();
    let adapters = hardware_adapters();
    let key = build_cache_key(&candidates, &adapters);
    let mut cache = load_selection_cache(&cache_path).unwrap_or_default();

    if let Some((chosen, cached_prov, cached_ms)) = resolve_cached_live_choice(&cache, &key, &candidates) {
        if let Some((_, files)) = candidates.iter().find(|(v, _)| *v == chosen) {
            match Sam2VideoSegmenter::load(&ort, files, cached_prov.to_preference(), PostprocessConfig::default()) {
                Ok((segmenter, _)) => {
                    let load_ms = t0.elapsed().as_secs_f32() * 1000.0;
                    let provider_name = segmenter.provider().to_string();
                    let ms_part = cached_ms.map(|m| format!(" ({m:.0} ms/frame)")).unwrap_or_default();
                    let summary = format!("{} · {}{}", chosen.display_name(), provider_name, ms_part);
                    log::debug!("live_ai engine loaded from cache in {load_ms:.1}ms: {summary}");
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
        PostprocessConfig::default(),
    )
    .map_err(|e| format!("Could not load live SAM 2.1 variant: {e}"))?;

    let auto_provider = CachedProvider::from_active(&sel.provider);
    cache.key = Some(key);
    cache.auto_chosen_variant = Some(sel.chosen.dir_name().to_string());
    cache.auto_provider = Some(auto_provider.clone());
    cache.auto_mean_ms = Some(sel.mean_tracked_ms);
    cache.benchmarks = sel
        .benchmarks
        .iter()
        .map(|b| CachedVariantBench {
            variant: b.variant.dir_name().to_string(),
            provider: b.provider.as_ref().map(|p| p.to_string()),
            self_test_passed: b.self_test_passed,
            mean_tracked_ms: b.mean_tracked_ms,
        })
        .collect();
    let _ = save_selection_cache(&cache_path, &cache);

    let mut chosen_variant = sel.chosen;
    let mut chosen_ms = sel.mean_tracked_ms;
    if let Some(override_v) = cache
        .user_override_variant
        .as_deref()
        .and_then(ModelVariant::from_dir_name)
        .filter(|v| *v != sel.chosen)
    {
        if let Some((_, files)) = candidates.iter().find(|(v, _)| *v == override_v) {
            if let Ok((override_seg, _)) = Sam2VideoSegmenter::load(&ort, files, auto_provider.to_preference(), PostprocessConfig::default()) {
                segmenter = override_seg;
                chosen_variant = override_v;
                if let Some(ms) = cache.benchmarks.iter().find(|b| b.variant == override_v.dir_name()).and_then(|b| b.mean_tracked_ms) {
                    chosen_ms = ms;
                }
            }
        }
    }

    let load_ms = t0.elapsed().as_secs_f32() * 1000.0;
    let provider_name = segmenter.provider().to_string();
    let summary = format!("{} · {} ({:.0} ms/frame)", chosen_variant.display_name(), provider_name, chosen_ms);
    log::debug!("live_ai engine benchmarked & loaded in {load_ms:.1}ms: {summary}");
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
    let mut cache = load_selection_cache(&cache_path).unwrap_or_default();

    if cache.post_scan_key.as_ref() == Some(&key) {
        if let Some(prov) = &cache.post_scan_provider {
            if let Ok((segmenter, report)) = Sam2VideoSegmenter::load(&ort, &models, prov.to_preference(), PostprocessConfig::default()) {
                return Ok(LoadedAiEngine {
                    models_dir: models_dir.to_path_buf(),
                    runtime_dir: runtime_dir.to_path_buf(),
                    segmenter,
                    report,
                });
            }
        }
    }

    let (segmenter, report) = Sam2VideoSegmenter::load(&ort, &models, ExecutionPreference::Auto, PostprocessConfig::default())
        .map_err(|e| format!("Could not load SAM 2.1 graphs: {e}"))?;
    cache.post_scan_key = Some(key);
    cache.post_scan_provider = Some(CachedProvider::from_active(segmenter.provider()));
    let _ = save_selection_cache(&cache_path, &cache);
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
    }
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

/// Downloads the pinned SAM 2.1 models (1024 px + default 512 px `mem2` FP16/FP32 from GitHub
/// release `ai-models-sam21-v1`, with Hugging Face fallback for 1024 px) and ONNX Runtime +
/// DirectML NuGet packages after user consent, and verifies every SHA-256 checksum.
pub fn download_pack() -> Result<AiPackStatus, String> {
    let models_dir = effective_models_dir();
    let runtime_dir = effective_runtime_dir();
    let live_root = live_models_root(&models_dir);
    let base_url = release_base_url();

    if let Err(gh_err) = download_variant_from_github(ModelVariant::Sam21Tiny1024Fp32, &models_dir, &base_url) {
        download_1024_from_huggingface(&models_dir).map_err(|hf_err| {
            format!("GitHub AI model download failed ({gh_err}); Hugging Face fallback failed ({hf_err})")
        })?;
    }
    for &variant in &DEFAULT_LIVE_VARIANTS {
        let dest = live_root.join(variant.dir_name());
        download_variant_from_github(variant, &dest, &base_url)?;
    }
    download_runtime_nuget(&runtime_dir)?;

    ModelFiles::sam21_tiny_from_dir(&models_dir)
        .verify_all()
        .map_err(|e| format!("Downloaded AI model checksum verification failed: {e}"))?;
    RuntimeFiles::ort_1244_dml_from_dir(&runtime_dir)
        .verify_all()
        .map_err(|e| format!("Downloaded ONNX Runtime checksum verification failed: {e}"))?;
    for &variant in &DEFAULT_LIVE_VARIANTS {
        ModelFiles::for_variant(variant, live_root.join(variant.dir_name()))
            .verify_all()
            .map_err(|e| format!("Downloaded {} checksum verification failed: {e}", variant.dir_name()))?;
    }

    Ok(inspect_pack_in(&models_dir, &runtime_dir, None))
}

fn download_live_variants(variants: &[ModelVariant]) -> Result<AiPackStatus, String> {
    let models_dir = effective_models_dir();
    let runtime_dir = effective_runtime_dir();
    let live_root = live_models_root(&models_dir);
    let base_url = release_base_url();
    for &variant in variants {
        let dest = live_root.join(variant.dir_name());
        download_variant_from_github(variant, &dest, &base_url)?;
    }
    Ok(inspect_pack_in(&models_dir, &runtime_dir, None))
}

/// Downloads, verifies, and installs the default 512 px Live AI models (`mem2` FP16 + FP32) from
/// GitHub release `ai-models-sam21-v1`.
pub fn download_live_512_pack() -> Result<AiPackStatus, String> {
    download_live_variants(&DEFAULT_LIVE_VARIANTS)
}

/// Downloads, verifies, and installs the optional 4-frame-memory 512 px models (`mem4` FP16 + FP32)
/// from GitHub release `ai-models-sam21-v1`.
pub fn download_mem4_live_pack() -> Result<AiPackStatus, String> {
    download_live_variants(&OPTIONAL_MEM4_VARIANTS)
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

/// Removes the downloaded AI models and runtime binaries from disk.
pub fn remove_pack(engine: &SharedAiEngine) -> Result<AiPackStatus, String> {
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
        std::fs::write(&p, b"scancraft").unwrap();
        let expected = scancraft_segment::sha256_file(&p).unwrap();
        assert!(verify_candidate(&p, &expected).is_ok());
        assert!(verify_candidate(&p, &"0".repeat(64)).is_err());
        let _ = std::fs::remove_file(&p);
    }

    #[test]
    fn the_installer_marker_is_found_until_the_request_is_cleared() {
        let root = std::env::temp_dir().join(format!("scancraft-ai-flag-{}", std::process::id()));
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
                    provider: Some("DirectML".into()),
                    self_test_passed: true,
                    mean_tracked_ms: Some(123.0),
                },
                CachedVariantBench {
                    variant: ModelVariant::Sam21Tiny512Mem2Fp32.dir_name().into(),
                    provider: Some("DirectML".into()),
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
}
