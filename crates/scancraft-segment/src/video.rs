//! Stateful SAM 2.1 video segmentation loop and DirectML-vs-CPU adapter self-test.

use crate::chain::{ChainStep, GpuChain};
use crate::graphs::{MaskDecoderOutput, Sam2Graphs, VisionFeatures};
use crate::manifest::{ModelFiles, ModelVariant};
use crate::memory_bank::{MemoryBank, MemoryEntry};
use crate::postprocess::{FrameMask, FrameTimings, PostprocessConfig, threshold_mask};
use crate::preprocess::{FramePrompt, ImageTransform, ResizeMode, preprocess_rgb};
use crate::runtime::{ActiveProvider, ExecutionPreference, OrtRuntime, SelfTestReport, enumerate_dxgi_adapters};
use crate::{Result, SegmentError};
use ort::value::DynValue;
use scancraft_core::RgbImage;
use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::time::Instant;

/// Default number of per-frame vision encoder results kept (post-scan clicks hit it; about 5 MB
/// per entry at 512 px and 20 MB at 1024 px).
pub const DEFAULT_VISION_CACHE_CAP: usize = 32;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct VisionCacheKey {
    frame_index: u64,
    width: u32,
    height: u32,
    channels: u8,
    resize_tag: u8,
    fingerprint: u64,
}

fn fast_rgb_fingerprint(data: &[u8]) -> u64 {
    let mut hash = 0xcbf29ce484222325u64 ^ (data.len() as u64);
    if data.is_empty() {
        return hash;
    }
    let step = (data.len() / 256).max(1);
    for &b in data.iter().step_by(step) {
        hash ^= b as u64;
        hash = hash.wrapping_mul(0x100000001b3);
    }
    hash
}

/// Minimum DirectML-vs-CPU IoU required by the adapter self-test.
pub const SELF_TEST_MIN_IOU: f32 = 0.98;

/// Raised whenever the graphs run differently enough that a stored timing no longer holds (2: as a chain on a card).
pub const ENGINE_REVISION: u32 = 2;

/// Per-variant evaluation entry emitted by [`Sam2VideoSegmenter::load_fastest_variant`].
#[derive(Debug, Clone)]
pub struct VariantBenchmark {
    pub variant: ModelVariant,
    pub provider: Option<ActiveProvider>,
    pub self_test_passed: bool,
    pub mean_tracked_ms: Option<f32>,
    pub note: String,
}

/// Result of benchmarking installed variants on the current hardware adapter.
#[derive(Debug, Clone)]
pub struct VariantSelectionReport {
    pub chosen: ModelVariant,
    pub provider: ActiveProvider,
    pub mean_tracked_ms: f32,
    pub benchmarks: Vec<VariantBenchmark>,
}

/// Stateful SAM 2.1 video segmenter carrying the memory bank across frames.
pub struct Sam2VideoSegmenter {
    graphs: Sam2Graphs,
    /// Runs the graphs without pauses on a graphics card; used while no encoded pictures are kept (live mask).
    chain: Option<GpuChain>,
    bank: MemoryBank,
    config: PostprocessConfig,
    resize_mode: ResizeMode,
    vision_cache: VisionCache,
}

/// A picture's features, in main memory or still on the graphics card.
enum Features {
    Main(Arc<VisionFeatures>),
    Card(DynValue),
}

/// Bounded FIFO cache of encoded frames; capacity 0 stores nothing.
struct VisionCache {
    map: HashMap<VisionCacheKey, (ImageTransform, Arc<VisionFeatures>)>,
    order: VecDeque<VisionCacheKey>,
    cap: usize,
}

impl VisionCache {
    fn new(cap: usize) -> Self {
        Self { map: HashMap::new(), order: VecDeque::new(), cap }
    }

    fn get(&self, key: &VisionCacheKey) -> Option<(ImageTransform, Arc<VisionFeatures>)> {
        self.map.get(key).cloned()
    }

    fn clear(&mut self) {
        self.map.clear();
        self.order.clear();
    }

    fn set_capacity(&mut self, cap: usize) {
        self.cap = cap;
        while self.order.len() > cap {
            if let Some(oldest) = self.order.pop_front() {
                self.map.remove(&oldest);
            }
        }
    }

    fn len(&self) -> usize {
        self.map.len()
    }

    fn push(&mut self, key: VisionCacheKey, tf: ImageTransform, vfeats: Arc<VisionFeatures>) {
        if self.cap == 0 {
            return;
        }
        if let Some(entry) = self.map.get_mut(&key) {
            *entry = (tf, vfeats);
            return;
        }
        while self.order.len() >= self.cap {
            if let Some(oldest) = self.order.pop_front() {
                self.map.remove(&oldest);
            }
        }
        self.order.push_back(key);
        self.map.insert(key, (tf, vfeats));
    }
}

/// Whether a frame's memory is encoded and written to the bank: prompted frames always; others
/// when the caller stores them and, with `skip_low_quality_memory`, only if the object score and
/// predicted IoU are good enough.
fn should_write_memory(is_from_pts: bool, store_in_memory: bool, object_score_logit: f32, iou_score: f32, cfg: &PostprocessConfig) -> bool {
    if is_from_pts {
        return true;
    }
    if !store_in_memory {
        return false;
    }
    !cfg.skip_low_quality_memory || (object_score_logit > cfg.min_object_score && iou_score >= cfg.min_iou)
}

impl Sam2VideoSegmenter {
    /// Loads the four SAM 2.1 graphs using `preference`.
    ///
    /// When `preference` is [`ExecutionPreference::Auto`], tries each DXGI DirectML adapter and
    /// validates it against CPU on a 2-frame synthetic clip before accepting it; if no GPU
    /// adapter passes, falls back to CPU.
    pub fn load(
        runtime: &OrtRuntime,
        models: &ModelFiles,
        preference: ExecutionPreference,
        config: PostprocessConfig,
    ) -> Result<(Self, Option<SelfTestReport>)> {
        models.verify_all()?;

        match preference {
            ExecutionPreference::Cpu => {
                let graphs = Sam2Graphs::load_preverified(runtime, models, ActiveProvider::Cpu, false)?;
                Ok((Self::from_graphs(graphs, config), None))
            }
            ExecutionPreference::DirectMl { device_id } => {
                let id = device_id.unwrap_or(0);
                let adapters = enumerate_dxgi_adapters();
                let adapter_name = adapters
                    .iter()
                    .find(|a| a.device_id == id)
                    .map(|a| a.name.clone())
                    .unwrap_or_else(|| format!("DXGI adapter {id}"));
                let provider = ActiveProvider::DirectMl { device_id: id, adapter_name };
                let graphs = Sam2Graphs::load_preverified(runtime, models, provider, config.run_as_chain)?;
                let mut seg = Self::from_graphs(graphs, config);
                if seg.chain.is_some() {
                    let one_by_one = run_self_test_clip(&mut seg)?;
                    seg.check_chain(&one_by_one);
                    seg.reset();
                }
                Ok((seg, None))
            }
            ExecutionPreference::Auto => {
                let adapters = enumerate_dxgi_adapters();
                let mut last_report = None;
                if !adapters.is_empty() {
                    let mut cpu_ref = Self::from_graphs(Sam2Graphs::load_preverified(runtime, models, ActiveProvider::Cpu, false)?, config.clone());
                    let cpu_clip = run_self_test_clip(&mut cpu_ref)?;

                    for adapter in adapters {
                        let provider = ActiveProvider::DirectMl {
                            device_id: adapter.device_id,
                            adapter_name: adapter.name.clone(),
                        };
                        match Sam2Graphs::load_preverified(runtime, models, provider.clone(), config.run_as_chain) {
                            Ok(graphs) => {
                                let mut cand = Self::from_graphs(graphs, config.clone());
                                match run_self_test_clip(&mut cand) {
                                    Ok(cand_clip) => {
                                        let report = compare_self_test(provider.clone(), &cpu_clip, &cand_clip);
                                        if report.passed {
                                            cand.check_chain(&cand_clip);
                                            cand.reset();
                                            return Ok((cand, Some(report)));
                                        }
                                        log::warn!("DirectML self-test failed for {provider}: {}", report.message);
                                        last_report = Some(report);
                                    }
                                    Err(e) => {
                                        log::warn!("DirectML inference failed during self-test on {provider}: {e}");
                                        last_report = Some(SelfTestReport {
                                            provider,
                                            frame0_iou: 0.0,
                                            frame1_iou: 0.0,
                                            max_logit_diff: f32::INFINITY,
                                            passed: false,
                                            message: e.to_string(),
                                        });
                                    }
                                }
                            }
                            Err(e) => {
                                log::warn!("DirectML session creation failed on {provider}: {e}");
                                last_report = Some(SelfTestReport {
                                    provider,
                                    frame0_iou: 0.0,
                                    frame1_iou: 0.0,
                                    max_logit_diff: f32::INFINITY,
                                    passed: false,
                                    message: e.to_string(),
                                });
                            }
                        }
                    }

                    cpu_ref.reset();
                    return Ok((cpu_ref, last_report));
                }

                let cpu = Self::from_graphs(Sam2Graphs::load_preverified(runtime, models, ActiveProvider::Cpu, false)?, config);
                Ok((cpu, None))
            }
        }
    }

    fn from_graphs((graphs, chain): (Sam2Graphs, Option<GpuChain>), config: PostprocessConfig) -> Self {
        let bank = MemoryBank::new(graphs.constants.clone());
        Self {
            graphs,
            chain,
            bank,
            config,
            resize_mode: ResizeMode::DirectResize,
            vision_cache: VisionCache::new(DEFAULT_VISION_CACHE_CAP),
        }
    }

    /// Keeps the chain only if its masks agree with the graphs run one by one: some drivers may not cope with it.
    /// `one_by_one` is the self-test clip this segmenter has just done that way; its memory is still in the bank. A
    /// third picture follows here, the first one that reads the memory the chain itself has written.
    fn check_chain(&mut self, one_by_one: &ClipOutput) {
        if self.chain.is_none() {
            return;
        }
        let provider = self.provider().clone();
        let third = synthetic_test_frame(76, 64);
        let outcome = self.propagate(2, &third).and_then(|expected| {
            let (clip, chained) = self.without_vision_cache(|seg| Ok::<_, SegmentError>((run_self_test_clip(seg)?, seg.propagate(2, &third)?)))?;
            Ok((compare_self_test(provider.clone(), one_by_one, &clip), expected.mask.iou(&chained.mask)))
        });
        match outcome {
            Ok((report, third_iou)) if report.passed && third_iou >= SELF_TEST_MIN_IOU => return,
            Ok((report, third_iou)) => {
                log::warn!("AI graphs run one by one on {provider}: the chain's self-test {}, third picture IoU={third_iou:.4}", report.message)
            }
            Err(e) => log::warn!("AI graphs run one by one on {provider}: {e}"),
        }
        self.chain = None;
    }

    /// Runs `work` as the live mask runs: without keeping encoded pictures.
    fn without_vision_cache<R>(&mut self, work: impl FnOnce(&mut Self) -> R) -> R {
        let kept = std::mem::replace(&mut self.vision_cache, VisionCache::new(0));
        let result = work(self);
        self.vision_cache = kept;
        result
    }

    /// Evaluates candidate variants in `candidates` via the DirectML-vs-CPU self-test plus a short
    /// warmup + 3-frame timing clip and returns the fastest passing variant.
    ///
    /// Prefers passing DirectML candidates over CPU fallbacks whenever `preference` allows GPU.
    pub fn load_fastest_variant(
        runtime: &OrtRuntime,
        candidates: &[(ModelVariant, ModelFiles)],
        preference: ExecutionPreference,
        config: PostprocessConfig,
    ) -> Result<(Self, VariantSelectionReport)> {
        if candidates.is_empty() {
            return Err(SegmentError::InvalidInput("no model variants supplied".into()));
        }
        // Timed as the live mask runs, whoever asks: the result is kept and shown for it.
        let config = PostprocessConfig { run_as_chain: true, ..config };
        let mut benchmarks = Vec::with_capacity(candidates.len());
        let mut best_gpu: Option<(f32, ModelVariant, Self)> = None;
        let mut best_cpu: Option<(f32, ModelVariant, Self)> = None;

        for (variant, files) in candidates {
            match Self::load(runtime, files, preference.clone(), config.clone()) {
                Ok((mut seg, self_test)) => {
                    let provider = seg.provider().clone();
                    let passed = self_test.as_ref().map(|r| r.passed).unwrap_or(true);
                    match seg.without_vision_cache(benchmark_short_clip) {
                        Ok(mean_ms) => {
                            seg.reset();
                            let is_gpu = matches!(provider, ActiveProvider::DirectMl { .. });
                            let note = self_test
                                .as_ref()
                                .map(|r| format!("{}; bench={mean_ms:.1} ms", r.message))
                                .unwrap_or_else(|| format!("bench={mean_ms:.1} ms"));
                            benchmarks.push(VariantBenchmark {
                                variant: *variant,
                                provider: Some(provider.clone()),
                                self_test_passed: passed,
                                mean_tracked_ms: Some(mean_ms),
                                note,
                            });
                            let target = if is_gpu && passed { &mut best_gpu } else { &mut best_cpu };
                            let replace = target.as_ref().is_none_or(|(best_ms, _, _)| mean_ms < *best_ms);
                            if replace {
                                *target = Some((mean_ms, *variant, seg));
                            }
                        }
                        Err(e) => {
                            benchmarks.push(VariantBenchmark {
                                variant: *variant,
                                provider: Some(provider),
                                self_test_passed: passed,
                                mean_tracked_ms: None,
                                note: format!("benchmark error: {e}"),
                            });
                        }
                    }
                }
                Err(e) => {
                    benchmarks.push(VariantBenchmark {
                        variant: *variant,
                        provider: None,
                        self_test_passed: false,
                        mean_tracked_ms: None,
                        note: format!("load error: {e}"),
                    });
                }
            }
        }

        let Some((best_ms, chosen, mut winner)) = best_gpu.or(best_cpu) else {
            let summary = benchmarks
                .iter()
                .map(|b| format!("{}: {}", b.variant.dir_name(), b.note))
                .collect::<Vec<_>>()
                .join("; ");
            return Err(SegmentError::NoUsableBackend(format!(
                "no SAM 2.1 variant passed loading: {summary}"
            )));
        };
        winner.reset();
        let report = VariantSelectionReport {
            chosen,
            provider: winner.provider().clone(),
            mean_tracked_ms: best_ms,
            benchmarks,
        };
        Ok((winner, report))
    }

    pub fn set_resize_mode(&mut self, mode: ResizeMode) {
        self.resize_mode = mode;
    }

    pub fn provider(&self) -> &ActiveProvider {
        &self.graphs.provider
    }

    pub fn constants(&self) -> &crate::memory_bank::ModelConstants {
        &self.graphs.constants
    }

    /// Clears the memory bank to start segmenting a new object (preserves encoded image features).
    pub fn reset(&mut self) {
        self.bank.clear();
    }

    /// Drops cached per-frame vision encoder features (call when finishing a segmentation session).
    pub fn clear_vision_cache(&mut self) {
        self.vision_cache.clear();
    }

    /// Sets how many encoded frames are kept (`0` keeps none: the live mask never sees a frame
    /// twice, so caching only costs memory there). Excess entries are dropped at once.
    pub fn set_vision_cache_capacity(&mut self, cap: usize) {
        self.vision_cache.set_capacity(cap);
    }

    /// Number of encoded frames currently cached.
    pub fn vision_cache_len(&self) -> usize {
        self.vision_cache.len()
    }

    /// Segments `image` at `frame_index` using `prompt` (initial prompt or mid-sequence re-prompt),
    /// encoding the resulting mask as a conditioning memory.
    pub fn add_prompt(&mut self, frame_index: u64, image: &RgbImage, prompt: &FramePrompt) -> Result<FrameMask> {
        if prompt.is_empty() {
            return Err(SegmentError::InvalidInput("add_prompt requires at least one point or box".into()));
        }
        self.step_internal(frame_index, image, Some(prompt), true)
    }

    /// Propagates the tracked object mask into `image` at `frame_index` using the memory bank.
    pub fn propagate(&mut self, frame_index: u64, image: &RgbImage) -> Result<FrameMask> {
        self.propagate_with_memory(frame_index, image, true)
    }

    /// Propagates the tracked object mask into `image` at `frame_index`, optionally skipping
    /// `memory_encoder` when `store_in_memory` is `false`.
    pub fn propagate_with_memory(&mut self, frame_index: u64, image: &RgbImage, store_in_memory: bool) -> Result<FrameMask> {
        if self.bank.is_empty() {
            return Err(SegmentError::NoPrompt);
        }
        self.step_internal(frame_index, image, None, store_in_memory)
    }

    fn step_internal(
        &mut self,
        frame_index: u64,
        image: &RgbImage,
        prompt: Option<&FramePrompt>,
        store_in_memory: bool,
    ) -> Result<FrameMask> {
        let total_t0 = Instant::now();
        let model_size = self.graphs.constants.image_size;

        if prompt.is_none() && self.vision_cache.cap == 0 && self.chain.is_some() {
            // The bank only changes once everything has worked, so after an error the same picture is done one by one.
            let chained = self.follow_on_card(frame_index, image).and_then(|(tf, preprocess_ms, step)| {
                let timings = FrameTimings {
                    preprocess_ms,
                    vision_encoder_ms: step.submit_vision_ms,
                    memory_attention_ms: step.submit_attention_ms,
                    mask_decoder_ms: step.decode_and_wait_ms,
                    chained: true,
                    ..FrameTimings::default()
                };
                self.finish_step(frame_index, total_t0, tf, Features::Card(step.feats2), step.decoded, timings, false, store_in_memory)
            });
            match chained {
                Ok(mask) => return Ok(mask),
                Err(e) => {
                    log::warn!("AI graphs run one by one from now on: {e}");
                    self.chain = None;
                }
            }
        }

        let resize_tag = match self.resize_mode {
            ResizeMode::DirectResize => 0,
            ResizeMode::Letterbox => 1,
        };
        let cache_key = VisionCacheKey {
            frame_index,
            width: image.width,
            height: image.height,
            channels: image.channels,
            resize_tag,
            fingerprint: fast_rgb_fingerprint(&image.data),
        };
        let empty = FramePrompt::default();
        let (tf, vfeats, input_points, input_labels, preprocess_ms, vision_encoder_ms) =
            if let Some((cached_tf, cached_feats)) = self.vision_cache.get(&cache_key) {
                let t0 = Instant::now();
                let (pts, lbls) = prompt.unwrap_or(&empty).encode(&cached_tf);
                (cached_tf, cached_feats, pts, lbls, t0.elapsed().as_secs_f32() * 1000.0, 0.0)
            } else {
                let t0 = Instant::now();
                let (pixel_values, tf) = preprocess_rgb(image, model_size, self.resize_mode)?;
                let (pts, lbls) = prompt.unwrap_or(&empty).encode(&tf);
                let preprocess_ms = t0.elapsed().as_secs_f32() * 1000.0;

                let t1 = Instant::now();
                let encoded = Arc::new(self.graphs.encode_image(&pixel_values)?);
                let vision_encoder_ms = t1.elapsed().as_secs_f32() * 1000.0;
                self.vision_cache.push(cache_key, tf, Arc::clone(&encoded));
                (tf, encoded, pts, lbls, preprocess_ms, vision_encoder_ms)
            };

        let t2 = Instant::now();
        let cond_feats = if let Some(assembled) = self.bank.assemble_for_frame(frame_index) {
            self.graphs.attend_memory(&vfeats.feats2, &assembled)?
        } else if let Some(no_mem) = &self.graphs.constants.no_memory_embedding {
            let mut out = vfeats.feats2.clone();
            let (_, c, fh, fw) = out.dim();
            if no_mem.len() == c {
                for ch in 0..c {
                    let add = no_mem[ch];
                    for y in 0..fh {
                        for x in 0..fw {
                            out[[0, ch, y, x]] += add;
                        }
                    }
                }
            }
            out
        } else {
            vfeats.feats2.clone()
        };
        let memory_attention_ms = if prompt.is_none() || !self.bank.is_empty() {
            t2.elapsed().as_secs_f32() * 1000.0
        } else {
            0.0
        };

        let t3 = Instant::now();
        let decoded = self
            .graphs
            .decode_mask(&vfeats.feats0, &vfeats.feats1, &cond_feats, &input_points, &input_labels)?;
        let mask_decoder_ms = t3.elapsed().as_secs_f32() * 1000.0;

        let timings = FrameTimings { preprocess_ms, vision_encoder_ms, memory_attention_ms, mask_decoder_ms, ..FrameTimings::default() };
        self.finish_step(frame_index, total_t0, tf, Features::Main(vfeats), decoded, timings, prompt.is_some(), store_in_memory)
    }

    /// Follows the object into `image` with the chain. The memory bank is left as it was.
    fn follow_on_card(&mut self, frame_index: u64, image: &RgbImage) -> Result<(ImageTransform, f32, ChainStep)> {
        let t = Instant::now();
        let (pixel_values, tf) = preprocess_rgb(image, self.graphs.constants.image_size, self.resize_mode)?;
        let (points, labels) = FramePrompt::default().encode(&tf);
        let preprocess_ms = t.elapsed().as_secs_f32() * 1000.0;
        let (chain, bank) = (self.chain.as_mut().ok_or(SegmentError::NoPrompt)?, &self.bank);
        let step = chain.track(&mut self.graphs, &pixel_values, || bank.assemble_for_frame(frame_index).ok_or(SegmentError::NoPrompt), &points, &labels)?;
        Ok((tf, preprocess_ms, step))
    }

    /// Turns the decoder's result into the picture's mask and stores the memory for the next ones.
    #[allow(clippy::too_many_arguments)]
    fn finish_step(
        &mut self,
        frame_index: u64,
        started: Instant,
        tf: ImageTransform,
        features: Features,
        decoded: MaskDecoderOutput,
        timings: FrameTimings,
        is_from_pts: bool,
        store_in_memory: bool,
    ) -> Result<FrameMask> {
        let encode_this = should_write_memory(is_from_pts, store_in_memory, decoded.object_score_logit, decoded.iou_score, &self.config);
        let hr_slice = decoded.high_res_mask.as_slice().ok_or_else(|| SegmentError::InvalidShape {
            name: "high_res_mask",
            detail: "non-contiguous mask".into(),
        })?;
        let s = self.graphs.constants.image_size as usize;
        let config = &self.config;
        let finish = || {
            let t = Instant::now();
            let mut mask = threshold_mask(frame_index, hr_slice, s, s, &tf, decoded.iou_score, decoded.object_score_logit, config, timings);
            mask.timings.postprocess_ms = t.elapsed().as_secs_f32() * 1000.0;
            mask
        };
        // The memory is for the next picture and the mask for this one: the graph runs while the mask is finished.
        let mut frame_mask = if encode_this {
            let (graphs, chain) = (&mut self.graphs, &mut self.chain);
            let (mask, memory) = std::thread::scope(|scope| {
                let finishing = scope.spawn(finish);
                let t = Instant::now();
                let memory = match (&features, chain) {
                    (Features::Card(feats2), Some(chain)) => chain.encode_memory(graphs, feats2, &decoded),
                    (Features::Card(_), None) => Err(SegmentError::InvalidInput("features left on a closed card".into())),
                    (Features::Main(f), _) => graphs.encode_memory(&f.feats2, &decoded.high_res_mask, decoded.object_score_logit, is_from_pts),
                };
                let ms = t.elapsed().as_secs_f32() * 1000.0;
                (finishing.join().unwrap_or_else(|e| std::panic::resume_unwind(e)), memory.map(|m| (m, ms)))
            });
            let ((memory_tokens, memory_pos_enc), memory_encoder_ms) = memory?;
            self.bank.insert(MemoryEntry {
                frame_index,
                memory_tokens,
                memory_pos_enc,
                object_pointer: decoded.object_pointer,
                object_score_logit: decoded.object_score_logit,
                is_conditioning: is_from_pts,
            })?;
            FrameMask { timings: FrameTimings { memory_encoder_ms, ..mask.timings }, ..mask }
        } else {
            finish()
        };
        frame_mask.timings.total_ms = started.elapsed().as_secs_f32() * 1000.0;
        Ok(frame_mask)
    }
}

struct ClipOutput {
    f0: FrameMask,
    f1: FrameMask,
}

fn synthetic_test_frame(cx: usize, cy: usize) -> RgbImage {
    let (w, h) = (128usize, 128usize);
    let mut data = vec![24u8; w * h * 3];
    for y in 0..h {
        for x in 0..w {
            let i = (y * w + x) * 3;
            if x.abs_diff(cx) <= 22 && y.abs_diff(cy) <= 22 {
                data[i] = 230;
                data[i + 1] = 175;
                data[i + 2] = 60;
            } else {
                data[i] = 28;
                data[i + 1] = 36 + ((x + y) % 12) as u8;
                data[i + 2] = 48;
            }
        }
    }
    RgbImage { width: w as u32, height: h as u32, channels: 3, data }
}

fn run_self_test_clip(seg: &mut Sam2VideoSegmenter) -> Result<ClipOutput> {
    seg.reset();
    let img0 = synthetic_test_frame(56, 64);
    let img1 = synthetic_test_frame(66, 64);
    let prompt = FramePrompt::default().with_point(56.0, 64.0, true);
    let f0 = seg.add_prompt(0, &img0, &prompt)?;
    let f1 = seg.propagate(1, &img1)?;
    Ok(ClipOutput { f0, f1 })
}

fn benchmark_short_clip(seg: &mut Sam2VideoSegmenter) -> Result<f32> {
    seg.reset();
    let prompt = FramePrompt::default().with_point(56.0, 64.0, true);
    let img0 = synthetic_test_frame(56, 64);
    let _ = seg.add_prompt(0, &img0, &prompt)?;
    // Warm up on frame 1, then time 3 tracked frames (2..=4).
    let img1 = synthetic_test_frame(60, 64);
    let _ = seg.propagate(1, &img1)?;
    let mut sum_ms = 0.0f32;
    for i in 2..=4usize {
        let img = synthetic_test_frame(60 + i * 2, 64);
        let res = seg.propagate(i as u64, &img)?;
        sum_ms += res.timings.total_ms;
    }
    Ok(sum_ms / 3.0)
}

fn compare_self_test(provider: ActiveProvider, cpu: &ClipOutput, cand: &ClipOutput) -> SelfTestReport {
    let frame0_iou = cpu.f0.mask.iou(&cand.f0.mask);
    let frame1_iou = cpu.f1.mask.iou(&cand.f1.mask);
    let max_logit_diff = (cpu.f0.object_score_logit - cand.f0.object_score_logit)
        .abs()
        .max((cpu.f1.object_score_logit - cand.f1.object_score_logit).abs())
        .max((cpu.f0.iou_score - cand.f0.iou_score).abs())
        .max((cpu.f1.iou_score - cand.f1.iou_score).abs());
    let finite = cand.f0.iou_score.is_finite()
        && cand.f1.iou_score.is_finite()
        && cand.f0.object_score_logit.is_finite()
        && cand.f1.object_score_logit.is_finite();
    let passed = finite && frame0_iou >= SELF_TEST_MIN_IOU && frame1_iou >= SELF_TEST_MIN_IOU;
    let message = if passed {
        format!("passed (f0 IoU={frame0_iou:.4}, f1 IoU={frame1_iou:.4}, max_score_diff={max_logit_diff:.4})")
    } else {
        format!("failed (finite={finite}, f0 IoU={frame0_iou:.4}, f1 IoU={frame1_iou:.4}, max_score_diff={max_logit_diff:.4})")
    };
    SelfTestReport { provider, frame0_iou, frame1_iou, max_logit_diff, passed, message }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ndarray::Array4;

    fn key(i: u64) -> VisionCacheKey {
        VisionCacheKey { frame_index: i, width: 32, height: 32, channels: 3, resize_tag: 0, fingerprint: i }
    }

    fn feats() -> Arc<VisionFeatures> {
        let z = || Array4::<f32>::zeros((1, 1, 1, 1));
        Arc::new(VisionFeatures { feats0: z(), feats1: z(), feats2: z() })
    }

    fn tf() -> ImageTransform {
        ImageTransform::new(32, 32, 64, ResizeMode::DirectResize).unwrap()
    }

    #[test]
    fn fast_rgb_fingerprint_distinguishes_images() {
        let img_a = RgbImage { width: 32, height: 32, channels: 3, data: vec![10; 32 * 32 * 3] };
        let mut img_b = img_a.clone();
        img_b.data[300] = 200;
        assert_ne!(fast_rgb_fingerprint(&img_a.data), fast_rgb_fingerprint(&img_b.data));
    }

    #[test]
    fn vision_cache_is_bounded_fifo() {
        let mut cache = VisionCache::new(DEFAULT_VISION_CACHE_CAP);
        for i in 0..(DEFAULT_VISION_CACHE_CAP + 5) as u64 {
            cache.push(key(i), tf(), feats());
        }
        assert_eq!(cache.len(), DEFAULT_VISION_CACHE_CAP);
        assert!(cache.get(&key(0)).is_none());
        assert!(cache.get(&key(DEFAULT_VISION_CACHE_CAP as u64 + 4)).is_some());
    }

    #[test]
    fn vision_cache_of_capacity_zero_stores_nothing_and_shrinking_drops_entries() {
        // The live mask never sees a frame twice: its segmenter runs with capacity 0.
        let mut cache = VisionCache::new(0);
        for i in 0..10 {
            cache.push(key(i), tf(), feats());
        }
        assert_eq!(cache.len(), 0);
        assert!(cache.get(&key(3)).is_none());

        let mut cache = VisionCache::new(8);
        for i in 0..8 {
            cache.push(key(i), tf(), feats());
        }
        cache.set_capacity(2);
        assert_eq!(cache.len(), 2);
        assert!(cache.get(&key(7)).is_some() && cache.get(&key(6)).is_some() && cache.get(&key(0)).is_none());
        cache.set_capacity(0);
        assert_eq!(cache.len(), 0);
        cache.push(key(9), tf(), feats());
        assert_eq!(cache.len(), 0);
    }

    /// With the real model (`#[ignore]`): a memory step that fails on the card costs no picture, and one that writes
    /// wrong values is found by the check at loading.
    #[test]
    #[ignore]
    fn a_broken_memory_step_on_the_card_ends_the_chain_not_the_mask() {
        use crate::chain::MemoryFault;
        use crate::manifest::RuntimeFiles;
        // Loading a model checks its files, which another test counts.
        let _guard = crate::manifest::tests::HASH_TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let ai = std::path::PathBuf::from(std::env::var("LOCALAPPDATA").unwrap()).join("ScanCraft/ai");
        let runtime = OrtRuntime::init(&RuntimeFiles::ort_1244_dml_from_dir(ai.join("runtime/ort-1.24.4-dml"))).unwrap();
        let files = ModelFiles::for_variant(ModelVariant::Sam21Tiny512Mem2Fp16, ai.join("models").join(ModelVariant::Sam21Tiny512Mem2Fp16.dir_name()));
        let config = PostprocessConfig { run_as_chain: true, ..PostprocessConfig::default() };
        let load = || Sam2VideoSegmenter::load(&runtime, &files, ExecutionPreference::DirectMl { device_id: None }, config.clone()).unwrap().0;
        let run = |seg: &mut Sam2VideoSegmenter| {
            let clip = run_self_test_clip(seg).unwrap();
            (clip.f1, seg.propagate(2, &synthetic_test_frame(76, 64)).unwrap())
        };

        let mut seg = load();
        let (_, expected) = run(&mut seg);
        assert!(!expected.timings.chained, "encoded pictures are kept: one by one");
        seg.set_vision_cache_capacity(0);
        let (_, chained) = run(&mut seg);
        assert!(chained.timings.chained && chained.mask.iou(&expected.mask) >= 0.999);

        seg.chain.as_mut().expect("the chain works on this card").fault = Some(MemoryFault::Fails);
        let (first, after) = run(&mut seg);
        assert!(seg.chain.is_none() && !first.timings.chained && !after.timings.chained);
        assert!(after.mask.iou(&expected.mask) >= 0.999, "IoU {}", after.mask.iou(&expected.mask));

        let mut seg = load();
        seg.chain.as_mut().expect("the chain works on this card").fault = Some(MemoryFault::WrongValues);
        let one_by_one = run_self_test_clip(&mut seg).unwrap();
        seg.check_chain(&one_by_one);
        assert!(seg.chain.is_none(), "wrong memory values must be noticed");
    }

    #[test]
    fn memory_is_written_for_every_frame_unless_the_gate_is_on() {
        // Default (the PyTorch-validated behaviour): a low object score or IoU still writes memory.
        let cfg = PostprocessConfig::default();
        assert!(!cfg.skip_low_quality_memory);
        assert!(should_write_memory(false, true, -3.0, 0.1, &cfg), "default must write absent-object frames like SAM 2");
        assert!(should_write_memory(false, true, 5.0, 0.9, &cfg));
        assert!(!should_write_memory(false, false, 5.0, 0.9, &cfg), "the caller can still ask not to store");

        let gated = PostprocessConfig { skip_low_quality_memory: true, ..PostprocessConfig::default() };
        assert!(!should_write_memory(false, true, -3.0, 0.9, &gated), "absent object skipped with the gate");
        assert!(!should_write_memory(false, true, 5.0, 0.1, &gated), "low IoU skipped with the gate");
        assert!(should_write_memory(false, true, 5.0, 0.9, &gated));
        // A prompted frame is always written, gate or not.
        assert!(should_write_memory(true, true, -3.0, 0.1, &gated));
        assert!(should_write_memory(true, false, -3.0, 0.1, &gated));
    }
}
