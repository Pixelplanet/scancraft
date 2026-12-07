# Live AI Mask & Post-Scan AI Segmentation Report (2026-12-06)

Branch: `agent/ai-live-mask` (branched from `agent/ui-residues` `2779c1f`, which fixed the Step 1 `dead_pid` test flake on top of `origin/dev` `51643ea`).
GPU under test: **AMD Radeon(TM) 890M Graphics** via ONNX Runtime `1.24.4` + DirectML `1.15.4` (Windows x64).

---

## 1. Baseline (before behaviour changes)

All baseline measurements were taken in `--release` (`apps/scancraft/src/live_ai_bench.rs`) before any segmentation, caching, warping, erosion, or UI behaviour changes.

### 1.1 First-load & model verification (`baseline_first_load_times`)

`OrtRuntime` verify + init: **118.0 ms**.

| Candidate set | `verify_all` | `load_fastest_variant` | Total cold load | Winner & bench clip (128 px) |
| --- | ---: | ---: | ---: | --- |
| 1 variant (`sam21-tiny-video-onnx`, 1024 FP32) | 99.2 ms | 18,795.3 ms | **18,894.5 ms** | 1024 FP32 · DirectML (953.7 ms) |
| 1 variant (`sam21-tiny-512-mem2-fp16`) | 98.3 ms | 6,074.8 ms | **6,173.1 ms** | 512 mem2 FP16 · DirectML (126.9 ms) |
| All 4 fast 512 variants (`all_live_fast()`) | 500.9 ms | 19,586.4 ms | **20,087.3 ms** | 512 mem2 FP16 · DirectML (123.2 ms) |

Per-candidate breakdown in the 4-variant benchmark (each ran a fresh CPU reference build + DirectML self-test + 5-frame clip):
- `sam21-tiny-512-mem2-fp16`: **123.2 ms** (DirectML self-test IoU `1.0000`, `max_score_diff=0.0305`)
- `sam21-tiny-512-mem4-fp16`: **127.5 ms** (DirectML self-test IoU `1.0000`, `max_score_diff=0.0305`)
- `sam21-tiny-512-mem4-fp32`: **151.3 ms** (DirectML self-test IoU `1.0000`, `max_score_diff=0.0000`)
- `sam21-tiny-512-mem2-fp32`: **154.8 ms** (DirectML self-test IoU `1.0000`, `max_score_diff=0.0000`)

### 1.2 Live AI mask on the simulator (`baseline_simulator_live_mask`)

Frames (`640×512` calibrated RGB + depth) were pre-generated with `MockDevice::scan_frame` and paced at real scanner cadence (`66 ms` = 15 fps, `154 ms` = ~6.5 fps POP 4 cadence) into `worker::scan_worker` with the real async `LiveAiRunner` (non-lockstep) and `MockDevice::scan_truth` leak scoring (3.0 mm tolerance against exact analytical Vase / Canister / Block / Turntable / Table+Wall geometry).

| Scenario | Variant | Recv / Seg / Skip | Held (frac) | Hold reasons (`lock / lag / no_depth`) | SAM mean (pre / vis / mem_attn / dec / mem_enc / post) ms | App costs (`clone / anchor / overlay / mask_depth`) ms | Mask age (mean / max) | Fused pts | Background leak (obj / tt / tbl) |
| --- | --- | --- | ---: | --- | --- | --- | --- | ---: | --- |
| Handheld still · Vase (15 fps, 45 f) | `1024-fp32` | 45 / 4 / 39 | 42 (93.3%) | `9 / 33 / 0` | 844.6 (17.2 / 489.8 / 280.5 / 26.6 / 27.6 / 2.8) | 0.31 / 1.15 / 1.33 / 4.86 | 10.00 / 11 | 6,897 | **0 (0.0%)** |
| Handheld orbit · Vase (15 fps, 60 f) | `1024-fp32` | 60 / 6 / 52 | 54 (90.0%) | `6 / 48 / 0` | 752.5 (11.8 / 369.7 / 326.1 / 22.2 / 19.8 / 2.6) | 0.21 / 0.94 / 1.05 / 4.62 | 8.50 / 11 | 8,109 | **285 (3.5%)** (`0 / 285 / 0`) |
| Handheld orbit · Canister (15 fps, 60 f) | `1024-fp32` | 60 / 6 / 52 | 54 (90.0%) | `6 / 48 / 0` | 719.9 (14.4 / 347.8 / 312.9 / 21.9 / 19.5 / 3.2) | 0.22 / 1.39 / 1.50 / 4.68 | 8.50 / 11 | 3,851 | **99 (2.6%)** (`0 / 99 / 0`) |
| Handheld orbit · Canister (6.5 fps POP4, 40 f) | `1024-fp32` | 40 / 7 / 31 | 22 (55.0%) | `3 / 19 / 0` | 739.0 (15.9 / 335.9 / 343.2 / 21.4 / 19.4 / 3.1) | 0.22 / 1.28 / 1.38 / 4.76 | 8.22 / 11 | 4,880 | **308 (6.3%)** (`0 / 245 / 63`) |
| Turntable · Vase (15 fps, 20 f) | `1024-fp32` | 20 / 2 / 16 | 20 (100.0%) | `6 / 8 / 6` | 678.7 (13.9 / 436.1 / 167.1 / 30.1 / 28.0 / 3.1) | 0.35 / 0.99 / 1.32 / 10.19 | — | 0 | *Bug: `NoDepth` held 100%* |
| Handheld still · Vase (15 fps, 45 f) | `512-mem2-fp16` | 45 / 10 / 31 | 14 (31.1%) | `4 / 10 / 0` | 339.4 (34.3 / 170.9 / 71.5 / 30.4 / 17.4 / 15.0) | 0.28 / 2.31 / 3.29 / 16.49 | 9.14 / 11 | 6,757 | **0 (0.0%)** |
| Handheld orbit · Vase (15 fps, 60 f) | `512-mem2-fp16` | 60 / 14 / 25 | 8 (13.3%) | `4 / 4 / 0` | 309.3 (20.9 / 167.9 / 65.3 / 26.6 / 18.3 / 10.3) | 0.49 / 1.69 / 2.16 / 16.52 | 8.79 / 11 | 11,957 | **1,706 (14.3%)** (`222 / 1484 / 0`) |
| Handheld orbit · Canister (15 fps, 60 f) | `512-mem2-fp16` | 60 / 15 / 35 | 5 (8.3%) | `4 / 1 / 0` | 300.9 (20.3 / 164.8 / 62.4 / 23.8 / 17.4 / 12.3) | 0.39 / 1.05 / 1.69 / 19.26 | 8.81 / 11 | 5,195 | **571 (11.0%)** (`0 / 355 / 216`) |
| Handheld orbit · Canister (6.5 fps POP4, 40 f) | `512-mem2-fp16` | 40 / 18 / 20 | 2 (5.0%) | `2 / 0 / 0` | 345.6 (29.9 / 170.5 / 76.6 / 33.9 / 16.2 / 18.6) | 0.43 / 3.63 / 2.91 / 11.86 | 4.68 / 6 | 5,181 | **464 (9.0%)** (`0 / 300 / 164`) |
| Turntable · Vase (15 fps, 20 f) | `512-mem2-fp16` | 20 / 5 / 13 | 20 (100.0%) | `4 / 0 / 16` | 275.4 (18.9 / 159.8 / 52.3 / 22.9 / 13.7 / 7.9) | 0.58 / 1.73 / 2.28 / — | — | 0 | *Bug: `NoDepth` held 100%* |

Key findings from the baseline simulator runs:
1. **Turntable `NoDepth` bug (`worker.rs:332`)**: `worker.rs:332` checks `pipeline.depth.name() == "on-device depth"`, which is `false` whenever `TurntableContinuous` or `TurntableStep` wraps `OnDeviceDepth` inside `TurntableFilter` (`name() == "turntable"`). As a result, live AI masking in Turntable mode currently holds 100% of frames as `NoDepth` and captures nothing.
2. **Stale unwarped mask causes massive background leak on fast variants**: On `1024-fp32` (~750 ms/frame), 90% of frames are held (`Lagging >= 12`). On `512-mem2-fp16` (~309 ms/frame), most frames stay just under the 12-frame lag threshold (`age_mean = 8.8`, `age_max = 11`, ~580 ms old at 15 fps) and fuse with an unwarped, uneroded mask, leaking **14.3% background** (`1,706` points, including `222` points on neighboring objects and `1,484` on the turntable).
3. **Mid-sequence exclusion (`AddPrompt` positive + negative after propagation)**: Tested on real SAM 2.1 over 8 frames (`1024-fp32`: `fg_before=29,089`, `fg_after_excl=28,938`, `f4_iou=0.994`, `f4_logit=18.06`, `follow_ious=[0.9941..0.9953]`; `512-mem2-fp16`: `fg_before=28,915`, `fg_after_excl=28,729`, `f4_iou=0.991`, `f4_logit=16.05`, `follow_ious=[0.9908..0.9920]`).

### 1.3 Post-scan AI Segment (`baseline_post_scan_ai_segment` on `ai-desk-scene`)

Project: `ai-desk-scene` (`201,452` surface points, `18` calibrated `640×512` RGB keyframes).

| Metric | `1024-fp32` (current default) | `512-mem2-fp16` |
| --- | ---: | ---: |
| `decode_keyframe` × 18 (sync) | 68.1 ms (3.78 ms/kf) | 68.1 ms (3.78 ms/kf) |
| Cold first click (`SharedAiEngine` load + self-test + prompt) | **12,877.6 ms** (SAM 458.5 ms, IoU 0.983) | — |
| Warm single click (`run_single_keyframe`) | **447.5 ms** | **185.4 ms** (IoU 0.989) |
| `propagate_and_project_3d` total (18 kfs + 3D vote) | **37,705.0 ms** (SAM 1,992.6 ms/kf) | **7,046.9 ms** (SAM 298.8 ms/kf, proj3D 1,669.2 ms) |
| Kept points | 55,307 / 201,452 | 55,229 / 201,452 |
| 2D mask IoU vs `1024-fp32` (18 kfs) | — | mean **0.9927**, min **0.9888** |
| 3D `PointLabel` agreement vs `1024-fp32` | — | **201,278 / 201,452 (99.91%)** |

---

## 2. Step 2: Fast 512 pack, caching, single-pass hashing & warm-up

### 2.1 GitHub release `ai-models-sam21-v1` archives, atomic install, and Hugging Face fallback

All five SAM 2.1 model variants (`1024-fp32` plus `512-mem2-fp16`, `512-mem2-fp32`, `512-mem4-fp16`, and `512-mem4-fp32`, with `LICENSE` and `NOTICE`; Apache-2.0 from `facebook/sam2.1-hiera-tiny`) are pinned in `crates/scancraft-segment/src/manifest.rs` (`GITHUB_AI_MODELS_RELEASE_BASE` + `ModelVariant::release_archive()`) pointing to GitHub pre-release `ai-models-sam21-v1` (with `SCANCRAFT_SAM2_RELEASE_BASE` override for local tests):

- **Default download ("about 600 MB"):** `1024-fp32` (`146,705,568` B) + `512-mem2-fp16` (`84,666,585` B) + `512-mem2-fp32` (`156,855,648` B) + ONNX Runtime `1.24.4` / DirectML `1.15.4` NuGet packages (`~215 MB`). `mem2-fp32` is included alongside `mem2-fp16` so CPU fallback and adapters where FP16 fails or lags remain self-contained without a second download.
- **On-request optional download ("Install mem4 (~242 MB)"):** `512-mem4-fp16` (`84,667,559` B) + `512-mem4-fp32` (`156,856,600` B) from the modal (`ui_ai::ai_pack_modal` -> `app::download_mem4_live_pack` -> `ai_pack::download_mem4_live_pack`).
- **Atomic verified installation & fallback (`ai_pack.rs`):** `install_release_archive_into` checks the exact `.tar.gz` byte length and archive SHA-256, unpacks with Windows `tar.exe -xf` into a same-volume staging directory, verifies all extracted model files against `manifest.rs` pins, and atomically swaps the directory into place (restoring any prior folder on error). For `1024-fp32`, `download_pack` falls back automatically to the pinned Hugging Face files staged atomically if GitHub cannot be reached.
- Updated consent modal (`ui_ai.rs`), tooltips (`ai_pack.rs`), Windows installer first-start task copy (`packaging/windows/scancraft.iss`: `"about 600 MB"`), and unit tests (`manifest::tests::release_archives_are_distinct_and_pinned_for_all_variants`, `ai_pack::tests::install_release_archive_rejects_bad_size_without_touching_dest`). Verified live GitHub pre-release `HTTP/1.1 200 OK` + matching `Content-Length` on all 5 `.tar.gz` assets (`curl.exe -fsSLI`) and inspected `--release --auto` modal screenshots (`fresh` and `installed`).

### 2.2 Cold vs cached restart load times (`bench_step2_cached_load_times`, `--release`)

| Operation | Before / Cold (empty caches) | After / Cached restart | Speedup |
| --- | ---: | ---: | ---: |
| `inspect_pack` | 217.5 ms (8 file hashes) | **2.4 ms** (0 file hashes) | **90.6×** |
| Live SAM 2.1 engine load (all 4 512 variants) | 27,697.1 ms | **2,535.3 ms** (0 file hashes) | **10.9×** |
| Post-scan 1024 engine load | 12,514.6 ms | **2,817.3 ms** | **4.4×** |

Changes made:
- `(len, mtime)` disk-backed SHA-256 cache in `scancraft-segment::manifest` (`%LOCALAPPDATA%/ScanCraft/ai/hash-cache.json`) plus `Sam2Graphs::load_preverified` so `Sam2VideoSegmenter::load` hashes at most once.
- DXGI adapter `driver_version` queried via `IDXGIDevice` `CheckInterfaceSupport` in `scancraft-segment::runtime`.
- Persistent `selection-cache.json` (`app_version`, ORT/DML pins, GPU adapter + driver version, installed variant pins) in `ai_pack.rs` caching both the winning live variant/provider and the 1024 post-scan provider, plus `user_override_variant`, `Re-run Benchmark`, and background warm-up when enabling the live mask or starting Live Preview.

---

## 3. Step 3 & 4A: Pose-warped live mask, Z-buffer occlusion check, age erosion, and UI workflow

### 3.1 Architecture choice & optimizations

1. **Pose warping + Z-buffer occlusion check (`worker.rs`, `live_ai.rs`)**:
   - Chosen over geometric model reprojection as primary path because during the first second of scanning or while moving into new views, the fused object model does not yet cover newly seen geometry; projecting a partial model would clip new surfaces away.
   - `scan_worker` records `(frame_index, Transform)` in a 64-entry `pose_history` and raw `(frame_index, DepthMap)` in a 24-entry `depth_history`, predicts `T_t` via rigid world-frame orbit step extrapolation `step_mat = T_1 * T_0^-1` (`predict_rel_sensor_m_from_t`), and passes `rel_sensor_m_from_t = T_m^-1 * T_t` plus `mask_depth` to `mask_depth_map_warped`.
   - `mask_depth_map_warped` projects each live depth pixel back into frame `m`'s depth optical frame (`mask_depth`) and rejects any point with `m_opt.z > z_m_obs + 15.0` mm so disoccluded turntable/background behind the object in frame `m` cannot leak through `m`'s depthless 2D silhouette.
   - Fixed `cuts_depth` in `worker.rs` so `TurntableContinuous` / `TurntableStep` + `FullFieldHd` (`pipeline.depth.name() == "turntable"`) is allowed to cut and fuse instead of holding 100% as `NoDepth`.
2. **Time-based lag limit, separable age erosion, and memory optimizations**:
   - Replaced fixed 12-frame `Lagging` cap with time-based `MAX_MASK_LAG_MS = 800` ms (`12` frames fallback when timestamps are `0`).
   - Replaced quadratic mask erosion with separable `O(W * H)` `Mask2D::eroded`, eroding stale warped masks by `1..=3` px (toggleable via UI checkbox `"Trim mask edge when lagging"`).
   - Fixed `memory_bank.rs` for `mem2` blocks (reserve a temporal slot alongside static conditioning blocks when prompts are active) and skipped `memory_encoder` + `bank.insert` when frames are not stored in memory (`video.rs`).
   - Built inset overlays at `<= 480` px width (`build_live_inset_overlay` with `no_dist` fast path and `stride = 2`), only on changed `(frame_index, mask.device_index)`, reducing app overlay cost to `1.7–3.6 ms`.
3. **IO binding / GPU tensor residency assessment**:
   - From `FrameTimings` after Step 3 optimizations:
     - `1024-fp32`: GPU (`vis=344 + mem_attn=314 + dec=25 + mem_enc=22` = **705 ms**, **97%**) vs CPU (`pre=17 + post=5` = **22 ms**, **3%**).
     - `512-mem2-fp16`: GPU (`vis=67 + mem_attn=29 + dec=11 + mem_enc=5` = **112 ms**, **92%**) vs CPU (`pre=6 + post=3.5` = **9.5 ms**, **8%**).
   - Because CPU tensor packing and post-processing take only `3–8%` (`9.5 ms` on 512, `22 ms` on 1024) while DirectML kernel execution is `92–97%`, DirectML IO binding for intermediate memory tensors is not warranted (`< 5 ms` ceiling).

### 3.2 Before vs After simulator results (`baseline_simulator_live_mask`, `--release`)

| Scenario | Variant | Before Held / Age / Leak | After Held | After Age (mean/max) | After `pose_err` | After Background Leak |
| --- | --- | --- | ---: | ---: | ---: | --- |
| Handheld still · Vase | `1024-fp32` | 93.3% / 10.0 / **0.0%** | 84.4% | 9.00 / 12 | 0.00 mm | **0 / 5,124 (0.0%)** |
| Handheld orbit · Vase (15 fps) | `1024-fp32` | 90.0% / 8.5 / **3.5% (285)** | 88.3% | 9.00 / 12 | 0.50 mm | **0 / 6,027 (0.0%)** |
| Handheld orbit · Block (15 fps) | `1024-fp32` | — | 88.3% | 9.00 / 12 | 0.62 mm | **0 / 1,802 (0.0%)** |
| Handheld orbit · Block (POP4 6.5 fps) | `1024-fp32` | — | 92.5% | 4.00 / 5 | 7.54 mm | **0 / 1,857 (0.0%)** |
| Handheld orbit · Canister (15 fps) | `1024-fp32` | 90.0% / 8.5 / **2.6% (99)** | 88.3% | 9.00 / 12 | 17.24 mm | **0 / 2,690 (0.0%)** |
| Handheld orbit · Canister (POP4 6.5 fps) | `1024-fp32` | 55.0% / 8.2 / **6.3% (308)** | 92.5% | 4.00 / 5 | 12.42 mm | **0 / 2,892 (0.0%)** |
| Turntable · Vase (15 fps) | `1024-fp32` | 100.0% held (`NoDepth` bug) | 65.0% | 9.00 / 12 | 3.71 mm | **0 / 1,597 (0.0%)** |
| Handheld still · Vase | `512-mem2-fp16` | 31.1% / 9.1 / **0.0%** | **4.4%** | 3.37 / 4 | 0.79 mm | **0 / 5,846 (0.0%)** |
| Handheld orbit · Vase (15 fps) | `512-mem2-fp16` | 13.3% / 8.8 / **14.3% (1,706)** | **3.3%** | 3.43 / 4 | 0.81 mm | **0 / 9,902 (0.0%)** |
| Turntable · Vase (15 fps) | `512-mem2-fp16` | 100.0% held (`NoDepth` bug) | **10.0%** | 3.06 / 4 | 13.00 mm | **0 / 441 (0.0%)** |
| Handheld orbit · Block (15 fps) | `512-mem2-fp16` | — | 3.3% | 3.38 / 4 | 38.34 mm | 2,971 / 6,133 (48.4%: `obj=2,223`) |
| Handheld orbit · Canister (15 fps) | `512-mem2-fp16` | 8.3% / 8.8 / **11.0% (571)** | 3.3% | 3.38 / 4 | 140.06 mm | 293 / 4,703 (6.2%: `tt=108`) |
| Handheld orbit · Canister (POP4 6.5 fps) | `512-mem2-fp16` | 5.0% / 4.7 / **9.0% (464)** | 2.5% | 1.00 / 1 | 252.43 mm | 807 / 5,650 (14.3%: `tt=363`) |

Per-frame timings (`512-mem2-fp16`): SAM **110.0–120.8 ms/f** (`2.6×` faster than the `301–346 ms` baseline), `clone` **0.11–0.17 ms**, `anchor` **1.03–1.22 ms**, `overlay` **2.17–3.32 ms**, `mask_depth` (with warp + Z-buffer check) **4.98–6.98 ms**.

Diagnostic note across all 4 `512` variants on `orbit15-block` and `pop4-canister`:
- `512-mem2-fp16` (`118.8 ms`) vs `512-mem4-fp16` (`125.4 ms`) vs `512-mem2-fp32` (`140.3 ms`) vs `512-mem4-fp32` (`152.9 ms`) on `orbit15-block`: FP16 + 1 temporal memory slot (`mem2`) allowed SAM's mask on the small untextured block to jump onto neighboring Vase (`obj=4,788`), whereas `512-mem4-fp16` cut neighbor spill to `obj=532` and `512-mem4-fp32` eliminated neighbor spill completely (`obj=0`, `pose_err=7.84 mm`, `table_or_wall` bucket reflects ICP box shift in a scene without static table).
- On `pop4-canister`, all four `512` variants ran every frame (`seg=38–39`, `age=1.00–1.82`) and drifted `251–259 mm` because `Canister` is a rotationally symmetric cylinder whose isolated depth frames cannot constrain yaw in point-to-plane ICP (regardless of mask quality).
  - **Correction (2026-12-07):** the drift came from tracking on the *masked depth* (the can alone). With the whole scene registered and only the can fused, the same case tracks to 0.06 mm / 0.11 mm with the same exact mask; the symmetry only matters when the can is all there is to see. See `2026-12-07-ai-mask-tracking.md` §7.

---

## 4. Step 4B: `live_mask.bin` recording, `--replay-pass`, and host-depth design note

### 4.1 Binary log & deterministic replay (`scancraft-io::live_mask`, `replay.rs`)
- Added optional `pass-<id>/live_mask.bin` (`magic SCLMASK\0`, v1) stored alongside `markers.json` (`bundle.rs` `Item::Core`, project & capture format versions unchanged) containing:
  - `Prompt` events (`Reset`, `Include`, `Exclude`, `Box`) with anchored frame index & timestamp.
  - `Mask` events at SAM resolution with byte-RLE foreground encoding (`~1–3 KB` per segmented frame), `device_index`, `timestamp_ms`, `tracking`, and `iou`.
  - `Gate` events per frame (`Hold`, `Masked`, `TrackOnly`, `mask_device_index`, `erode_px`).
- `scan_worker` drains recorded events (including masks carried from Live Preview) into `CaptureLog::live_masks` and `crate::capture::write`/`read` persists `pass-<id>/live_mask.bin` across Save/Save As/bundle open.
- `apps/scancraft/src/replay.rs` replays any session present in `live_mask.bin` through the same `mask_depth_map_warped` + Z-buffer occlusion check + `Mask2D::eroded` + `predict_rel_sensor_m_from_t` path (`TrackOnly` -> `pipeline.track_only`, `Hold` -> skip, `Masked` -> `pipeline.process`).
- Verified (`app::tests::an_ai_masked_simulator_pass_records_live_masks_and_replays_identically`): simulator capture with `live_ai_segment = true` writes `pass-1/live_mask.bin` and replays with `max_translation_mm < 0.05`, `max_rotation_deg < 0.01`, `state_differs == 0`, and `ai_masked_sessions` empty.

### 4.2 Design note: extending live masking to host-depth modes (VCSEL / Hybrid / Laser Lines)
- Today `worker.rs` enables `cuts_depth` only when the scanner delivers rectified on-device depth matching `SensorFrame::depth` (`FullFieldHd`, including `TurntableContinuous` / `TurntableStep`).
- On POP 4 **VCSEL Rapid** and **Hybrid HD**, depth is computed on the host inside `PassPipeline::run` (`StereoDepth` / `HybridDepth`) rather than arriving pre-filled on `SensorFrame::depth`. Supporting live AI masking in those modes is a two-stage pipeline split (deferred until those modes have moving-scanner validation):
  1. Run the depth stage first (`StereoDepth` / `HybridDepth`) on the raw IR pair to produce a temporary host `DepthMap` with calibrated `PinholeIntrinsics` (or restrict host stereo matching directly to the warped mask bounding box / disparity ROI to also save CPU time).
  2. Feed that host `DepthMap` + live `ColorFrame` through `ai.gate(...)`, passing the masked `DepthMap` (or pre-triangulated points) into `Tracker::register_with` / `register_track_only`.
- On **Laser Lines** (`LineDepth` + `DotPoseEstimator`), pose tracking runs on sparse IR dots rather than dense depth; `mask_depth_map_warped` would mask the decoded 2D laser stripes (in color-reprojected coordinates or after triangulation to 3D `PointCloud` -> `ColorCamera::project_sensor`) while leaving `DotPoseEstimator` untouched so marker/dot tracking keeps running on held frames.

---

## 5. Step 5: Post-scan AI Segment speedups & real-model `--auto` check

### 5.1 Before vs After (`baseline_post_scan_ai_segment` on `ai-desk-scene`, `--release`, Radeon 890M DirectML)

| Operation | Before (Step 1) | After (Step 5) | Speedup |
| --- | ---: | ---: | ---: |
| Tool open to interactive frame (`18` kfs) | 37.5–68.1 ms (blocking UI thread) | **4.9 ms** (kf 0 sync, `1..18` background thread) | **7.7–13.9×** |
| Cold first click (`1024-fp32`) | 12,877.6 ms | **3,612.8 ms** (selection + mtime hash cache) | **3.6×** |
| Warm follow-up click on encoded kf (`1024-fp32`) | 447.5 ms | **92.7 ms** (`vis=0.0 ms`, `dec=61.3 ms`) | **4.8×** |
| Warm follow-up click on encoded kf (`512` toggle) | — | **35.0 ms** (`vis=0.0 ms`, `dec=28.1 ms`) | **12.8×** (vs 1024 baseline) |
| `Propagate All` + 3D vote (`1024-fp32`, 18 kfs) | 37,705.0 ms | **18,020.2 ms** (`kept=55,307/201,452`) | **2.1×** |
| `Propagate All` + 3D vote (`512` fast mode, 18 kfs) | 7,046.9 ms (`mem2-fp16`) | **2,626.0 ms** (`kept=55,230/201,452`, `99.91%` 3D agree, mean 2D IoU `0.9926`, min `0.9886`) | **14.4×** (vs 1024 baseline) |

UX upgrades verified by unit tests and `--auto` inspection:
- **Per-keyframe `VisionFeatures` cache** (`crates/scancraft-segment/src/video.rs`, 32-entry FIFO preserved across `reset()`, cleared on tool close).
- **Click queueing while busy**: left/Shift/right clicks during single-keyframe evaluation are queued (`pending_reprompt`) and run automatically when the active job returns (`ai_segment_queues_clicks_while_busy_and_seeds_from_live_masks`).
- **Automatic live-mask seeding**: `start_ai_picking` reads `pass-<id>/live_mask.bin` prompts (`seed_prompts_from_live_masks`), selects the matching keyframe, and evaluates immediately.
- **512 fast vs 1024 final toggle** + **Cancel & `done / total` progress** on `Propagate All`.

### 5.2 Real-model end-to-end `--auto` verification
Ran `--release` `scancraft.exe --auto` on `Virtual Pro 3D` with real SAM 2.1 (`512 px · mem2 · FP32` on DirectML `AMD Radeon(TM) 890M Graphics`):
- Enabled `liveai` -> inset switched automatically to `Colour`; clicked `liveclick:0.5,0.45` in Live Preview (`Mask follows the object` tight green overlay over the Vase, background dimmed); started scan capture (`8,422` live points -> `8,786` points at stop containing only the Vase geometry); opened `Tool::AiSegment` (`Fast 512 px model (quick preview)` checked); opened AI Models modal (`Installed (797 MB)`, `DirectML ... (cached)`, `Live model: Auto (512 px · mem2 · FP32)`, `Re-run Benchmark`).



