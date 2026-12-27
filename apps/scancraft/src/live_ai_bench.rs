//! Real-GPU (`#[ignore]`) baseline and regression benchmarks for the live AI mask and post-scan
//! AI segmentation (`docs/tasks/2026-12-06-ai-live-mask.md`).

use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use glam::Vec3;
use scancraft_core::ColorCamera;
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::types::TurntableMode;
use scancraft_driver::ScanConfig;
use scancraft_io::capture::LiveAiSummary;
use scancraft_segment::{
    ExecutionPreference, FramePrompt, ModelFiles, ModelVariant, OrtRuntime,
    RuntimeFiles, Sam2VideoSegmenter,
};
use tokio::sync::mpsc;

use crate::ai_pack::{
    default_ai_root, effective_models_dir, effective_runtime_dir, postprocess_config, FastSlotKind,
};
use crate::ai_segment::{decode_keyframe, propagate_and_project_3d, run_single_keyframe};
use crate::capture::{CaptureLog, SessionStart};
use crate::live_ai::{LiveAction, LiveAiState, LiveBackend, LiveBackendMeta, LiveSession};
use crate::worker::{new_tracker, scan_worker, WorkerConfig};

/// The live slot's memory gate as the bench runs it (`SCANCRAFT_SAM2_MEMORY_GATE`), for every
/// result line, so a log says which side of the A/B it is.
fn gate_label(kind: FastSlotKind) -> &'static str {
    if postprocess_config(kind).skip_low_quality_memory { "gate=on" } else { "gate=off" }
}

/// Loads one variant exactly as the app's live slot does: its post-processing settings (memory
/// gate from `SCANCRAFT_SAM2_MEMORY_GATE`) and its vision cache capacity (none).
pub(crate) fn load_live_like(ort: &OrtRuntime, files: &ModelFiles) -> Sam2VideoSegmenter {
    let (mut seg, _) =
        Sam2VideoSegmenter::load(ort, files, ExecutionPreference::Auto, postprocess_config(FastSlotKind::Live))
            .expect("load variant");
    seg.set_vision_cache_capacity(FastSlotKind::Live.vision_cache_capacity());
    seg
}

pub(crate) struct RealSingleBackend {
    gate: &'static str,
    variant: String,
    provider: String,
    summary: String,
    load_ms: Mutex<Option<f32>>,
    seg: Mutex<Sam2VideoSegmenter>,
}

impl RealSingleBackend {
    pub(crate) fn new(variant: ModelVariant, seg: Sam2VideoSegmenter, load_ms: f32) -> Self {
        let provider = seg.provider().to_string();
        let summary = format!("{} · {}", variant.display_name(), provider);
        Self {
            gate: gate_label(FastSlotKind::Live),
            variant: variant.dir_name().to_string(),
            provider,
            summary,
            load_ms: Mutex::new(Some(load_ms)),
            seg: Mutex::new(seg),
        }
    }
}

impl LiveBackend for RealSingleBackend {
    fn with_session(&self, op: &mut dyn FnMut(&mut dyn LiveSession, &LiveBackendMeta)) -> Result<(), String> {
        let mut seg = self.seg.lock().map_err(|_| "segmenter mutex poisoned".to_string())?;
        let load_ms = self.load_ms.lock().ok().and_then(|mut l| l.take());
        let meta = LiveBackendMeta {
            variant: self.variant.clone(),
            provider: self.provider.clone(),
            summary: self.summary.clone(),
            load_ms,
        };
        op(&mut *seg, &meta);
        Ok(())
    }
}

pub(crate) fn model_files_for(variant: ModelVariant) -> ModelFiles {
    match variant {
        ModelVariant::Sam21Tiny1024Fp32 => ModelFiles::sam21_tiny_from_dir(effective_models_dir()),
        _ => ModelFiles::for_variant(variant, default_ai_root().join("models").join(variant.dir_name())),
    }
}

pub(crate) fn init_ort() -> (OrtRuntime, f32) {
    let t0 = Instant::now();
    let rt_files = RuntimeFiles::ort_1244_dml_from_dir(effective_runtime_dir());
    rt_files.verify_all().expect("runtime verify_all");
    let ort = OrtRuntime::init(&rt_files).expect("OrtRuntime::init");
    (ort, t0.elapsed().as_secs_f32() * 1000.0)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TargetObject {
    Vase,
    Canister,
    Block,
}

impl TargetObject {
    fn mock(self) -> scancraft_driver::mock::MockObject {
        use scancraft_driver::mock::MockObject;
        match self {
            Self::Vase => MockObject::Vase,
            Self::Canister => MockObject::Canister,
            Self::Block => MockObject::Block,
        }
    }

    fn center_turntable(self) -> Vec3 {
        match self {
            Self::Vase => Vec3::new(0.0, 0.0, 55.0),
            Self::Canister => Vec3::new(66.0, 14.0, 38.0),
            Self::Block => Vec3::new(-62.0, -14.0, 24.0),
        }
    }
}

fn project_turntable_point_to_frame(
    world_pt: Vec3,
    config: &ScanConfig,
    motion: &MockMotion,
    frame_index: u64,
    cam: &ColorCamera,
) -> (f32, f32) {
    let sensor_from_tt = MockDevice::scan_truth(config, motion, frame_index).inverse();
    let p_sensor = sensor_from_tt.transform_point3(world_pt);
    let (px, _) = cam.project_sensor(p_sensor).expect("target center should be visible in frame");
    (px.x / cam.width as f32, px.y / cam.height as f32)
}

// Analytical geometry matching `crates/scancraft-driver/src/mock.rs` for truth leak scoring.
fn vase_radius(z: f32, angle: f32) -> f32 {
    let dz = z - 55.0;
    let contour = 32.0 + 9.0 * (dz * 0.055).cos() - (dz * 0.015).powi(2) * 8.0;
    let flutes = 2.5 * (6.0 * angle).sin();
    (contour + flutes).max(14.0)
}

pub(crate) fn is_vase(p: Vec3, tol_mm: f32) -> bool {
    if p.z < -tol_mm || p.z > 115.0 + tol_mm {
        return false;
    }
    let r = (p.x * p.x + p.y * p.y).sqrt();
    let vr = vase_radius(p.z.clamp(0.0, 115.0), p.y.atan2(p.x));
    r <= vr + tol_mm
}

pub(crate) fn is_canister(p: Vec3, tol_mm: f32) -> bool {
    if p.z < -tol_mm || p.z > 76.0 + tol_mm {
        return false;
    }
    let dx = p.x - 66.0;
    let dy = p.y - 14.0;
    (dx * dx + dy * dy).sqrt() <= 21.0 + tol_mm
}

pub(crate) fn is_block(p: Vec3, tol_mm: f32) -> bool {
    let center = Vec3::new(-62.0, -14.0, 24.0);
    let (s, c) = (-22.0f32.to_radians()).sin_cos();
    let rel = p - center;
    let lx = c * rel.x - s * rel.y;
    let ly = s * rel.x + c * rel.y;
    lx.abs() <= 18.0 + tol_mm && ly.abs() <= 15.0 + tol_mm && rel.z.abs() <= 24.0 + tol_mm
}

#[derive(Default)]
struct LeakCounts {
    total: usize,
    target: usize,
    other_objects: usize,
    table_or_wall: usize,
}

impl LeakCounts {
    fn leak_total(&self) -> usize {
        self.total - self.target
    }
    fn leak_pct(&self) -> f32 {
        if self.total == 0 {
            0.0
        } else {
            self.leak_total() as f32 * 100.0 / self.total as f32
        }
    }
}

fn run_simulator_scenario(
    label: &str,
    backend: Arc<RealSingleBackend>,
    turntable_mode: TurntableMode,
    motion: MockMotion,
    num_frames: u64,
    target: TargetObject,
) -> (LiveAiSummary, LeakCounts) {
    let mut scan_config = ScanConfig::default();
    scan_config.turntable_mode = turntable_mode;
    scan_config.color_texture = true;

    // Pre-generate frames so CPU raytracing does not slow down the live scanner cadence.
    let frames: Vec<_> = (1..=num_frames)
        .map(|i| MockDevice::scan_frame(&scan_config, &motion, i))
        .collect();
    let cam = frames[0].color.as_ref().unwrap().camera.as_ref().unwrap();
    let (nx, ny) = project_turntable_point_to_frame(target.center_turntable(), &scan_config, &motion, 1, cam);

    let backend_gate = backend.gate;
    let state = Arc::new(LiveAiState::with_backend(backend));
    state.set_enabled(true);
    state.act(LiveAction::Include { nx, ny });

    let worker_cfg = WorkerConfig {
        point_pitch_mm: 0.8,
        min_mm: 150.0,
        max_mm: 600.0,
        imu_to_sensor: None,
        laser_metro: None,
        live_mask_off: None,
        transport: None,
        marker_line_pieces: false,
        colour_geometry_version: None, one_layer: false, hybrid_dots: Default::default(), hybrid_movement: false, wide_dots: false, dot_place: false, colour_ahead: None,
    };
    let tracker = new_tracker(&worker_cfg);
    let paused = Arc::new(AtomicBool::new(false));
    let capture = CaptureLog::shared();
    {
        let mut log = capture.lock().unwrap();
        log.begin(SessionStart {
            scan_config: &scan_config,
            device: None,
            capabilities: None,
            settings: serde_json::json!({ "live_ai_segment": true }),
            tracker: serde_json::json!({}),
            info: None,
            target: None,
            pass_dir: None,
            continued: false,
            seeded: false,
            live_ai: true,
            not_recorded: Some("bench".into()),
        });
    }

    let rt = tokio::runtime::Runtime::new().unwrap();
    let (frame_tx, frame_rx) = mpsc::channel(32);
    let (ui_tx, mut ui_rx) = mpsc::channel(64);
    let tracker_w = Arc::clone(&tracker);
    let capture_w = Some((Arc::clone(&capture), 0usize));
    let sc_async = scan_config.clone();

    rt.block_on(async move {
        let worker_handle = tokio::spawn(scan_worker(
            frame_rx,
            ui_tx,
            worker_cfg,
            sc_async.clone(),
            tracker_w,
            paused,
            Arc::clone(&state),
            capture_w,
            crate::worker::MarkerPlan::default(),
        ));
        let drain = tokio::spawn(async move {
            while let Some(_u) = ui_rx.recv().await {}
        });

        for f in frames {
            if frame_tx.send(f).await.is_err() {
                break;
            }
            tokio::time::sleep(Duration::from_millis(motion.period_ms)).await;
        }
        // Let the last frame settle before closing channel.
        tokio::time::sleep(Duration::from_millis(250)).await;
        drop(frame_tx);
        let _ = worker_handle.await;
        let _ = drain.await;
    });

    let (summary, received, ai_held) = {
        let log = capture.lock().unwrap();
        let seg = &log.record.captures[0];
        (seg.live_ai_summary.clone().unwrap_or_default(), seg.frames.received, seg.frames.ai_held)
    };

    // Every keyframe's points are judged with the truth pose of their own frame: what lies off the
    // target is the mask's leak, what the poses got wrong is drift (a separate column). The old
    // judgement used one transform for the whole model and so counted drift as leak.
    let mut scored = crate::live_ai_truth::RunResult::default();
    let log_rows = capture.lock().unwrap().rows.clone();
    crate::live_ai_truth::score_tracking(&scan_config, &motion, target.mock(), &log_rows, &tracker.lock().unwrap(), &mut scored);
    let pose_err_mm = scored.pose_max_mm;
    let counts = LeakCounts {
        total: scored.fused,
        target: scored.fused - scored.off_object,
        other_objects: scored.on_other_objects,
        table_or_wall: scored.off_object - scored.on_other_objects,
    };

    let held_frac = if received > 0 { ai_held as f32 * 100.0 / received as f32 } else { 0.0 };
    println!(
        "[{label}] {} variant={} provider={} recv={} seg={} skipped={} held={} ({:.1}%) fused={} target={} leak={} ({:.1}%: obj={}, other={}) drift={:.2}mm (max pose error vs truth, separate from the leak) sam={:.1}ms (pre={:.1} vis={:.1} mem_attn={:.1} dec={:.1} mem_enc={:.1} post={:.1}) clone={:.2}ms anchor={:.2}ms overlay={:.2}ms mask_depth={:.2}ms age_mean={:.2} age_max={} held_reasons={:?}",
        backend_gate,
        summary.variant.as_deref().unwrap_or("-"),
        summary.provider.as_deref().unwrap_or("-"),
        received,
        summary.frames_segmented,
        summary.frames_skipped_busy,
        ai_held,
        held_frac,
        counts.total,
        counts.target,
        counts.leak_total(),
        counts.leak_pct(),
        counts.other_objects,
        counts.table_or_wall,
        pose_err_mm,
        summary.sam_mean_ms,
        summary.sam_preprocess_mean_ms,
        summary.sam_vision_mean_ms,
        summary.sam_memory_attn_mean_ms,
        summary.sam_decoder_mean_ms,
        summary.sam_memory_enc_mean_ms,
        summary.sam_postprocess_mean_ms,
        summary.clone_mean_ms,
        summary.anchor_mean_ms,
        summary.overlay_mean_ms,
        summary.mask_depth_mean_ms,
        summary.mask_age_mean_frames,
        summary.mask_age_max_frames,
        summary.held_by_reason,
    );
    (summary, counts)
}

#[ignore = "Requires installed SAM 2.1 models + ONNX Runtime/DirectML"]
#[test]
fn baseline_first_load_times() {
    let (ort, ort_ms) = init_ort();
    println!("[load] OrtRuntime verify+init: {ort_ms:.1} ms");

    for (label, variants) in [
        ("1-variant-1024-fp32", vec![ModelVariant::Sam21Tiny1024Fp32]),
        ("1-variant-512-mem2-fp16", vec![ModelVariant::Sam21Tiny512Mem2Fp16]),
        ("4-variants-512-all", ModelVariant::all_live_fast().to_vec()),
    ] {
        let t_hash = Instant::now();
        let mut candidates = Vec::new();
        for v in variants {
            let files = model_files_for(v);
            files.verify_all().unwrap_or_else(|e| panic!("{}: {e}", v.dir_name()));
            candidates.push((v, files));
        }
        let hash_ms = t_hash.elapsed().as_secs_f32() * 1000.0;

        let t_load = Instant::now();
        let (_seg, rep) = Sam2VideoSegmenter::load_fastest_variant(
            &ort,
            &candidates,
            ExecutionPreference::Auto,
            postprocess_config(FastSlotKind::Live),
        )
        .expect("load_fastest_variant");
        let load_ms = t_load.elapsed().as_secs_f32() * 1000.0;
        println!(
            "[load] {label} {}: verify_all={hash_ms:.1} ms, load_fastest_variant={load_ms:.1} ms, total={:.1} ms, chosen={} on {} (bench={:.1} ms)",
            gate_label(FastSlotKind::Live),
            hash_ms + load_ms,
            rep.chosen.dir_name(),
            rep.provider,
            rep.mean_tracked_ms
        );
        for b in &rep.benchmarks {
            println!(
                "  candidate={} provider={:?} passed={} mean_ms={:?} note={}",
                b.variant.dir_name(),
                b.provider.as_ref().map(|p| p.to_string()),
                b.self_test_passed,
                b.mean_tracked_ms,
                b.note
            );
        }
    }
}

#[ignore = "Requires installed SAM 2.1 models + ONNX Runtime/DirectML"]
#[test]
fn baseline_simulator_live_mask() {
    let (ort, _) = init_ort();
    for variant in [ModelVariant::Sam21Tiny1024Fp32, ModelVariant::Sam21Tiny512Mem2Fp16] {
        let files = model_files_for(variant);
        files.verify_all().unwrap();
        let t0 = Instant::now();
        let seg = load_live_like(&ort, &files);
        let load_ms = t0.elapsed().as_secs_f32() * 1000.0;
        let backend = Arc::new(RealSingleBackend::new(variant, seg, load_ms));

        let still = MockMotion { orbit_step_rad: 0.0, period_ms: 66, ..Default::default() };
        let orbit_15fps = MockMotion { orbit_step_rad: 0.012, period_ms: 66, ..Default::default() };
        let orbit_pop4 = MockMotion { orbit_step_rad: 0.025, period_ms: 154, ..Default::default() };
        let turn_15fps = MockMotion { turntable_step_rad: 1.2f32.to_radians(), period_ms: 66, ..Default::default() };

        run_simulator_scenario(&format!("{}-still-vase", variant.dir_name()), Arc::clone(&backend), TurntableMode::HandheldFreeform, still, 45, TargetObject::Vase);
        run_simulator_scenario(&format!("{}-orbit15-vase", variant.dir_name()), Arc::clone(&backend), TurntableMode::HandheldFreeform, orbit_15fps, 60, TargetObject::Vase);
        run_simulator_scenario(&format!("{}-orbit15-block", variant.dir_name()), Arc::clone(&backend), TurntableMode::HandheldFreeform, orbit_15fps, 60, TargetObject::Block);
        run_simulator_scenario(&format!("{}-pop4-block", variant.dir_name()), Arc::clone(&backend), TurntableMode::HandheldFreeform, orbit_pop4, 40, TargetObject::Block);
        run_simulator_scenario(&format!("{}-orbit15-canister", variant.dir_name()), Arc::clone(&backend), TurntableMode::HandheldFreeform, orbit_15fps, 60, TargetObject::Canister);
        run_simulator_scenario(&format!("{}-pop4-canister", variant.dir_name()), Arc::clone(&backend), TurntableMode::HandheldFreeform, orbit_pop4, 40, TargetObject::Canister);
        run_simulator_scenario(&format!("{}-turntable15-vase", variant.dir_name()), Arc::clone(&backend), TurntableMode::TurntableContinuous, turn_15fps, 20, TargetObject::Vase);

        // Mid-sequence exclusion test: lock Vase on frame 1, propagate 2..=3, exclude Canister + anchor on frame 4, propagate 5..=8.
        let mut scan_config = ScanConfig::default();
        scan_config.turntable_mode = TurntableMode::TurntableContinuous;
        scan_config.color_texture = true;
        let mut seg_guard = backend.seg.lock().unwrap();
        seg_guard.reset();
        let f1 = MockDevice::scan_frame(&scan_config, &turn_15fps, 1);
        let cam1 = f1.color.as_ref().unwrap().camera.as_ref().unwrap();
        let (vx, vy) = project_turntable_point_to_frame(TargetObject::Vase.center_turntable(), &scan_config, &turn_15fps, 1, cam1);
        let p1 = FramePrompt::default().with_point(vx * cam1.width as f32, vy * cam1.height as f32, true);
        let m1 = seg_guard.add_prompt(1, &f1.color.as_ref().unwrap().image, &p1).unwrap();
        let mut last_m = m1;
        for idx in 2..=3u64 {
            let fi = MockDevice::scan_frame(&scan_config, &turn_15fps, idx);
            last_m = seg_guard.propagate(idx, &fi.color.as_ref().unwrap().image).unwrap();
        }
        let fg_before = last_m.mask.data.iter().filter(|&&v| v > 127).count();
        let f4 = MockDevice::scan_frame(&scan_config, &turn_15fps, 4);
        let cam4 = f4.color.as_ref().unwrap().camera.as_ref().unwrap();
        let (vx4, vy4) = project_turntable_point_to_frame(TargetObject::Vase.center_turntable(), &scan_config, &turn_15fps, 4, cam4);
        let (cx4, cy4) = project_turntable_point_to_frame(TargetObject::Canister.center_turntable(), &scan_config, &turn_15fps, 4, cam4);
        let p4 = FramePrompt::default()
            .with_point(vx4 * cam4.width as f32, vy4 * cam4.height as f32, true)
            .with_point(cx4 * cam4.width as f32, cy4 * cam4.height as f32, false);
        let m4 = seg_guard.add_prompt(4, &f4.color.as_ref().unwrap().image, &p4).unwrap();
        let fg_after_excl = m4.mask.data.iter().filter(|&&v| v > 127).count();
        let mut ious = vec![m4.iou_score];
        for idx in 5..=8u64 {
            let fi = MockDevice::scan_frame(&scan_config, &turn_15fps, idx);
            let mi = seg_guard.propagate(idx, &fi.color.as_ref().unwrap().image).unwrap();
            ious.push(mi.iou_score);
        }
        println!(
            "[{}-excl] {} fg_before={} fg_after_excl={} f4_iou={:.3} f4_logit={:.2} follow_ious={:?}",
            variant.dir_name(),
            backend.gate,
            fg_before,
            fg_after_excl,
            m4.iou_score,
            m4.object_score_logit,
            ious
        );
    }
}

#[ignore = "Requires ai-desk-scene test project + SAM 2.1 models"]
#[test]
fn baseline_post_scan_ai_segment() {
    let proj_dir = default_ai_root().join("test-projects").join("ai-desk-scene");
    let loaded = crate::project::load(&proj_dir).expect("load ai-desk-scene");
    let pass = &loaded.passes[0];
    let points = pass.surface.as_ref().expect("surface").points.clone();
    println!("[postscan] loaded ai-desk-scene: {} points, {} rgb keyframes", points.len(), pass.rgb_keyframes.len());

    let t_dec = Instant::now();
    let decoded: Vec<_> = pass
        .rgb_keyframes
        .iter()
        .map(|kf| decode_keyframe(kf).expect("decode"))
        .collect();
    let decode_total_ms = t_dec.elapsed().as_secs_f32() * 1000.0;
    println!(
        "[postscan] decode_keyframe x{}: total={:.1} ms ({:.2} ms/kf)",
        decoded.len(),
        decode_total_ms,
        decode_total_ms / decoded.len() as f32
    );

    let t_async_open = Instant::now();
    let async_picking = crate::ai_segment::AiPicking::open_with_options(
        1,
        "Pass 1".into(),
        Arc::new(scancraft_core::PointCloud::from_points(points.clone())),
        scancraft_core::Transform::default(),
        &pass.rgb_keyframes,
        true,
    )
    .expect("open_with_options");
    let async_open_ms = t_async_open.elapsed().as_secs_f32() * 1000.0;
    println!("[postscan] async_open (kf 0 ready immediately): {async_open_ms:.1} ms (decoded={}/{})", async_picking.decoded_count(), async_picking.keyframe_count());
    drop(async_picking);

    // Click the Vase center in keyframe 0.
    let kf0 = &decoded[0].kf;
    let p_sensor = kf0.sensor_pose.inverse().transform_point3(TargetObject::Vase.center_turntable());
    let (px, _) = kf0.camera.project_sensor(p_sensor).expect("vase in kf0");
    let prompt0 = FramePrompt::default().with_point(px.x, px.y, true);
    let prompt0_b = prompt0.clone().with_point(px.x + 8.0, px.y + 8.0, true);
    let picks0 = vec![crate::ai_segment::ImagePick { x: px.x, y: px.y, positive: true }];

    // Cold SharedAiEngine click + warm cached-embedding click + propagate_and_project_3d on 1024-fp32.
    let engine = crate::ai_pack::SharedAiEngine::default();
    let t_cold_click = Instant::now();
    let (m_cold, _) = run_single_keyframe(&engine, &decoded[0].rgb, &prompt0, &picks0, kf0.id).expect("cold click");
    let cold_click_ms = t_cold_click.elapsed().as_secs_f32() * 1000.0;

    let t_warm_cached = Instant::now();
    let (m_cached, _) = run_single_keyframe(&engine, &decoded[0].rgb, &prompt0_b, &picks0, kf0.id).expect("warm cached click");
    let warm_cached_ms = t_warm_cached.elapsed().as_secs_f32() * 1000.0;
    println!(
        "[postscan 1024] {} cold_first_click={:.1} ms (sam={:.1} ms, vis={:.1} ms, iou={:.3}), warm_cached_click={:.1} ms (vis={:.1} ms, dec={:.1} ms)",
        gate_label(FastSlotKind::PostScan),
        cold_click_ms,
        m_cold.timings.total_ms,
        m_cold.timings.vision_encoder_ms,
        m_cold.iou_score,
        warm_cached_ms,
        m_cached.timings.vision_encoder_ms,
        m_cached.timings.mask_decoder_ms
    );

    let pairs: Vec<_> = decoded.iter().map(|d| (d.kf.clone(), d.rgb.clone())).collect();
    let mut prompts_by_kf: Vec<Option<FramePrompt>> = vec![None; pairs.len()];
    prompts_by_kf[0] = Some(prompt0.clone());

    let t_prop_1024 = Instant::now();
    let (masks_1024, labels_1024, prov_1024) = propagate_and_project_3d(&engine, &pairs, &prompts_by_kf, &points).expect("propagate 1024");
    let prop_1024_ms = t_prop_1024.elapsed().as_secs_f32() * 1000.0;
    let sam_1024_mean = masks_1024.iter().map(|m| m.timings.total_ms).sum::<f32>() / masks_1024.len() as f32;
    let kept_1024 = labels_1024.iter().filter(|l| **l == scancraft_segment::PointLabel::Object).count();
    println!(
        "[postscan 1024] {} propagate_and_project_3d total={:.1} ms, sam_mean={:.1} ms/kf, kept={}/{}, provider={}",
        gate_label(FastSlotKind::PostScan),
        prop_1024_ms, sam_1024_mean, kept_1024, points.len(), prov_1024
    );

    // Measure 512 fast path via SharedAiEngine (warm cached click + propagate_and_project_3d_with).
    let t_512_cold = Instant::now();
    let (m_512_first, _) = crate::ai_segment::run_single_keyframe_with(&engine, &decoded[0].rgb, &prompt0, &picks0, kf0.id, true).expect("512 first click");
    let click_512_first_ms = t_512_cold.elapsed().as_secs_f32() * 1000.0;
    let t_512_cached = Instant::now();
    let (m_512_cached, _) = crate::ai_segment::run_single_keyframe_with(&engine, &decoded[0].rgb, &prompt0_b, &picks0, kf0.id, true).expect("512 cached click");
    let click_512_cached_ms = t_512_cached.elapsed().as_secs_f32() * 1000.0;
    let t_prop_512_eng = Instant::now();
    let (masks_512, labels_512, prov_512) = crate::ai_segment::propagate_and_project_3d_with(&engine, &pairs, &prompts_by_kf, &points, true, None, None).expect("propagate 512");
    let prop_512_ms = t_prop_512_eng.elapsed().as_secs_f32() * 1000.0;
    let kept_512 = labels_512.iter().filter(|l| **l == scancraft_segment::PointLabel::Object).count();
    let ious: Vec<f32> = masks_1024.iter().zip(&masks_512).map(|(a, b)| a.mask.iou(&b.mask)).collect();
    let mean_iou = ious.iter().sum::<f32>() / ious.len() as f32;
    let min_iou = ious.iter().copied().fold(f32::INFINITY, f32::min);
    let label_agree = labels_1024.iter().zip(&labels_512).filter(|(a, b)| a == b).count();
    println!(
        "[postscan 512] {} first_click={click_512_first_ms:.1} ms (iou={:.3}), cached_click={click_512_cached_ms:.1} ms (vis={:.1} ms, dec={:.1} ms), propagate_all18={prop_512_ms:.1} ms, kept={kept_512}/{}, provider={prov_512}, 2d_iou_vs_1024 mean={mean_iou:.4} min={min_iou:.4}, 3d_agree={label_agree}/{} ({:.2}%)",
        gate_label(FastSlotKind::PostScan),
        m_512_first.iou_score,
        m_512_cached.timings.vision_encoder_ms,
        m_512_cached.timings.mask_decoder_ms,
        points.len(),
        points.len(),
        label_agree as f32 * 100.0 / points.len() as f32
    );
}

#[ignore = "Requires installed SAM 2.1 models + ONNX Runtime/DirectML"]
#[test]
fn bench_step2_cached_load_times() {
    use scancraft_segment::manifest::{clear_hash_cache, verify_hash_compute_count};

    let root = default_ai_root();
    let sel_cache = root.join("selection-cache.json");
    let _ = std::fs::remove_file(&sel_cache);
    clear_hash_cache();

    // 1. Cold vs cached inspect_pack.
    let h0 = verify_hash_compute_count();
    let t0 = Instant::now();
    let s_cold = crate::ai_pack::inspect_pack(None);
    let inspect_cold_ms = t0.elapsed().as_secs_f32() * 1000.0;
    let h_cold = verify_hash_compute_count() - h0;

    let h1 = verify_hash_compute_count();
    let t1 = Instant::now();
    let _s_cached = crate::ai_pack::inspect_pack(None);
    let inspect_cached_ms = t1.elapsed().as_secs_f32() * 1000.0;
    let h_cached = verify_hash_compute_count() - h1;
    println!(
        "[step2] inspect_pack cold={inspect_cold_ms:.1} ms (hashes={h_cold}), cached={inspect_cached_ms:.1} ms (hashes={h_cached}), live_ready={}",
        s_cold.live_models_ready
    );

    // 2. Cold vs cached live engine load (fresh SharedAiEngine simulates app restart).
    let engine1 = crate::ai_pack::SharedAiEngine::default();
    let t2 = Instant::now();
    let mut cold_meta = None;
    engine1
        .with_live_segmenter_meta(|_seg, meta| {
            cold_meta = Some(meta.clone());
            Ok(())
        })
        .expect("cold live load");
    let live_cold_ms = t2.elapsed().as_secs_f32() * 1000.0;
    drop(engine1);

    let engine2 = crate::ai_pack::SharedAiEngine::default();
    let h2 = verify_hash_compute_count();
    let t3 = Instant::now();
    let mut cached_meta = None;
    engine2
        .with_live_segmenter_meta(|_seg, meta| {
            cached_meta = Some(meta.clone());
            Ok(())
        })
        .expect("cached live load");
    let live_cached_ms = t3.elapsed().as_secs_f32() * 1000.0;
    let h_live_cached = verify_hash_compute_count() - h2;
    println!(
        "[step2] live engine {} cold={live_cold_ms:.1} ms ({:?}), cached_restart={live_cached_ms:.1} ms (hashes={h_live_cached}, {:?})",
        gate_label(FastSlotKind::Live),
        cold_meta.as_ref().map(|m| &m.summary),
        cached_meta.as_ref().map(|m| &m.summary)
    );
    drop(engine2);

    // 3. Cold vs cached 1024 post-scan engine load.
    let engine3 = crate::ai_pack::SharedAiEngine::default();
    let t4 = Instant::now();
    engine3.with_segmenter(|_seg, _prov| Ok(())).expect("cold 1024 load");
    let post_cold_ms = t4.elapsed().as_secs_f32() * 1000.0;
    drop(engine3);

    let engine4 = crate::ai_pack::SharedAiEngine::default();
    let t5 = Instant::now();
    engine4.with_segmenter(|_seg, _prov| Ok(())).expect("cached 1024 load");
    let post_cached_ms = t5.elapsed().as_secs_f32() * 1000.0;
    println!("[step2] post-scan 1024 cold={post_cold_ms:.1} ms, cached_restart={post_cached_ms:.1} ms");
}
