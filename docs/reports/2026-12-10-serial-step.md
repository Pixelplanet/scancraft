# The serial step of a laser + marker scan at 100 fps (2026-12-10)

Branch `agent/j-20261210-153552-b636` (base `agent/metro-check`). No scanner; measured on the
recorded Cross Lines + Marker pass of the shared test set `usb-pop4-v1` (`cross-marker/pass-2`, 249
frames, USB, the scanner in front of a marker turntable), the app's own pipeline and worker.

## 1. The problem

On 2026-12-10 a POP 4 Cross Lines + Marker scan over USB delivered 104 fps (5 018 frames in 48 s),
the app processed 2 929 of them (58 %) and skipped 2 077 for newer ones, with the CPU and GPU
nearly idle: `proc_ms` in `tracking.csv` had a median of 9.6 ms and a 90th percentile of 16.5 ms,
and 104 fps leave 9.6 ms a frame. The frame pool (`2026-12-10-parallel-frames.md`) had already
moved the line extraction and the marker detection to worker threads; what remained on the one
sequential thread was too much.

## 2. Measurements

Sandbox: 6 vCPU "Intel Xeon Processor" (shared, run-to-run noise of 20-30 % on anything CPU-bound),
13 GB, Linux, release build. The numbers below are medians of the whole recording fed 4 times in a
row (996 frames) to one pipeline and tracker (`examples/serial_step_bench.rs`; the model does not
grow because the turntable repeats, the cost per frame stays flat over 4 980 frames: 0.12 ms at the
start, 0.19-0.23 ms from loop 1 to loop 19).

### 2.1 The sequential step of the pipeline (`process_prepared` + `take_new_points` + overlay)

| Stage | Before, ms/frame | After, ms/frame |
| --- | --- | --- |
| laser pairing (Metro, per candidate against 15 model lines) | 1.70 | 0 (pool thread) |
| laser points + normals + cloud | 1.51 | 0 (pool thread) |
| IR-pair fingerprint ("is this the previous pair again?"), twice per frame | ~1.9 | 0 (pool thread, once, 0.25 ms) |
| marker pose logic (`estimate_markers`) | 0.01 | 0.01 |
| registration in the tracker (`register`: voxelising the frame 0.07, `apply_fixed_pose` + `store_frame` 0.04) | 0.15 | 0.15 |
| fusion into the model (its own thread behind the tracker, not on the serial path) | 1.13 | 1.13 |
| **serial step, median / p90 / p99 / max** | **5.71 / 7.54 / 8.42 / 8.94** | **0.19 / 0.25 / 0.32 / 1.71** |

Poses are bit for bit the ones before (`DUMP_POSES`, 996 frames), the fused surface hash is equal,
and a pooled run gives the same poses and the same surface hash as `--sequential` (what a replay
does): the work that moved is the same code (`pair_with`, `cloud_from_pairing`, `ir_fingerprint`),
called from a worker thread.

### 2.2 The whole scan worker loop (`worker_speed`, ignored test, 40 fps in, 747 frames)

| Stage (mean per frame) | Before | After |
| --- | --- | --- |
| `ir_preview` (320 px grey for the UI) | 5.4 ms | 0.35 ms, and not made at all while the UI queue is full |
| pipeline step, `log_frame`, update | 5.3 + ~0.3 ms | 0.2 + ~0.01 ms |
| **one iteration without waiting for a frame** | **8.2-9.3 ms** (40 / 60 fps) | **0.56 ms** (0.9 ms at saturation) |

Before: 8.2-9.3 ms means ~110 fps at best for the loop alone, on a CPU where the tracker was not
fighting a UI and other processes; on the laptop `proc_ms` alone was 9.6 ms, so the loop sat at
its limit and every burst was dropped.

### 2.3 What limits the rate now: the frame pool

Per frame on one pool thread: Steger extraction of both images 12-15 ms, chain linking 1.2-2 ms,
marker detection of both images 28-43 ms (of which the window mean 12.3 -> 4.4 ms after the change
below), Metro pairing + normals 3.3 ms, fingerprint 0.25 ms: ~50-60 ms. 100 fps need `100 x 0.055`
= 5.5 busy cores for it. The app's pool has cores - 2 threads (at most 12), so this 6-core sandbox
cannot show 100 fps end to end (4 pool threads: ~66 fps at best; at 50 fps in 0-23 frames of 747
skipped, at 60 fps 57-142 skipped, depending on what the neighbours did to the CPU). A machine with
8+ cores has the room; whether the user's laptop does has to be read from its `capture.json`
(`frames.skipped_for_newer`) and `tracking.csv` after a scan.

## 3. What changed

1. **IR fingerprint** (`scancraft-markers`). `MarkerTracker` hashed the whole IR pair on the
   sequential thread twice per frame (`is_repeated_ir`, then again in `estimate`): a single FNV
   chain, one dependent multiply per byte, ~1 ms for a 1280x1024 pair. The hash is now eight
   independent lanes (0.25 ms) and made once, by `MarkerDetection` on the pool thread
   (`FrameDetection::fingerprint`); `PoseEstimator::repeats_previous_prepared` uses it.
2. **Metro pairing on the pool** (`scancraft-laser`, `scancraft-pipeline`). In `PairingMode::Metro`
   (the default) the pairing needs only the factory model and the frame's lines, no calibration or
   state. `pair_candidates` / the points-and-normals part of `process_prepared` became free functions
   (`pair_with`, `cloud_from_pairing`, `pairing_stats`) shared by the sequential stage and
   `MetroPairer` (made by `LaserLineDepth::metro_pairer`, cloned model in an `Arc`). The laser
   preparer returns `PreparedGeometry::Paired(PairedFrame)` for frames in the model's 1280x1024
   frame, and `LaserLineDepth::process_paired` does only the bookkeeping (`prepare_frame`,
   baseline); if the depth source no longer pairs by the model alone, it processes the frame from
   scratch. Other modes (planes, Metro + planes, single line, other resolutions) are as before.
3. **Feed** (`worker.rs`, `FrameFeed`). The feed blocked in the pool for the oldest frame in
   flight; frames that arrived meanwhile were submitted late, in a batch, or dropped for newer ones
   while workers were idle. It now waits for either a device frame or a finished frame (the pool
   wakes it, `ParallelFrames::with_wakeup` + `tokio::sync::Notify`) and gives each device frame to a
   worker at once. A frame is dropped for a newer one only when the window is full, i.e. when the
   workers cannot keep up; then the newest frame is held for the first free worker and an older
   held one is replaced by it (review fix: the first version dropped the newest instead, so the
   processed stream lagged by about the window). `worker_speed` also prints the frames lost at the
   32-slot device channel (not part of `skipped_for_newer`). The accounting is unchanged: every arrival counts once in
   `frames.received`, drops in `frames.skipped_for_newer`, a returned frame's `received` is
   1 + the drops since the last one. Controlled comparison with sleeping preparers (T = 60 ms,
   300 frames; old = blocking feed): 4 workers / window 6, arrival every 16 ms (utilisation 0.94):
   old dropped 3, new 0; every 15 ms (1.00): old 20, new 0; 8 workers / window 10, every 8 ms
   (0.94): old 49, new 0; every 7 ms (1.07): old 77, new 0; at utilisation <= 0.88 both 0.
4. **Previews** (`worker.rs`). `ir_preview` took 5.4 ms a frame (an indexed loop over every pixel
   of every cell) and was made for every frame although the UI queue (4 updates) is full most of
   the time at 100 fps and drops the update. The grey path now folds rows with a vectorisable
   maximum (0.35 ms, tested equal to the old loop on 7 sizes) and no preview is made while the
   channel has no room (`color_frame_index` follows the colour image).
5. **Marker detector background** (`scancraft-markers`). `box_mean` computes the columns whose
   window lies inside the image from four contiguous slices of the integral image: 6.1 -> 2.2 ms per
   image, bit for bit the same (tested against the general formula at 9 sizes x 8 radii).
6. **Profiler and benchmarks.** `scancraft_core::prof`: named spans (off: one atomic load), used
   by both benchmarks and left in the hot path (`pl.*`, `laser.*`, `slam.*`, `markers.*`,
   `det.*`, `prep.*`, `worker.*`).

## 4. Tests

- `scancraft-laser/tests/metro_paired.rs` (4): a frame paired ahead of the sequential stage is the
  frame the depth source makes (points, normals, statistics, state) on busy synthetic frames; which
  depth sources have a pairer; frames outside the model's resolution; a stale pairer.
- `scancraft-pipeline/tests/laser_metro_prepared.rs` (2): the pool's `Paired` geometry is the
  cloud `process` makes; no pairing in the pool without the model or off its resolution.
- `scancraft-markers` (3 new): the fingerprint, a repeated pair skipped the same way with the
  detection made ahead, `box_mean` bit-exact.
- `worker.rs` (6 new): a device frame goes to an idle worker while an earlier one is prepared; no
  frame skipped while the workers keep up; drops counted once and in order when they cannot; frames
  in flight at the end of the stream are all returned; the grey preview equals the old loop.
- Benchmarks (not run by `cargo test`):
  - `cargo run --release -p scancraft --example serial_step_bench -- <pass dir> [--loops N] [--fps F]
    [--sequential]` (env `DUMP_POSES`, `FUSED_HASH`): the pipeline step by stage, the pool's work
    per frame, scaling over loops.
  - `SCANCRAFT_USB_DATA=<usb-pop4-v1> cargo test --release -p scancraft --bin scancraft
    worker_speed -- --ignored --nocapture` (env `SCANCRAFT_BENCH_FPS`, `SCANCRAFT_BENCH_LOOPS`,
    `SCANCRAFT_FRAME_WORKERS`, `SCANCRAFT_FRAME_WINDOW`): the whole scan worker at a given frame
    rate, with `frames.received / skipped_for_newer / processed` from the capture record and a span
    table.

## 5. Open

- The frame pool needs ~5.5 cores at 100 fps (Steger and the marker detector are the cost). Next
  levers, none done: Steger with a separable first pass (changes float sums, so not bit-exact),
  the marker detector's `detect_in` (two full-image label arrays per image) and
  `remove_thin_lines`, a GPU pass (`2026-12-10-parallel-frames.md` §6).
- `is_new_keyframe` scans the keyframe list backwards to the last real keyframe, and a pose-led
  pass stores every frame: a scanner that stands still for a very long time makes it O(frames)
  (0.19 -> 0.23 ms over 5 000 frames here). A stored "last keyframe" index would fix it.
- The live AI mask turns the pool off (unchanged); with it the serial step is still the old one.
- Pre-existing, not caused by this work: `usb_recordings_replay_to_the_live_poses` fails on this
  recording on Linux (1 frame's state differs, 0.17 mm; identical numbers before and after the
  change, replays use `process`, not the pool), and the app tests `a_new_pass_hides_the_earlier_ones...`,
  `a_stop_right_after_start...`, `mock_capture_with_color...` time out when run together (4 of 10
  runs of the four capture tests on the unchanged base).
