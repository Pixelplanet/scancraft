# Parallel per-frame stages: laser frames on the laptop's cores (2026-12-10)

Status: implemented on `agent/j-20261209-215816-eb64` (base `agent/metro-check`); synthetic bench
and pipeline-level determinism test pass. Not yet run against a live scanner.

## 1. What was slow

Per laser frame, everything ran on the worker's thread: Steger line extraction in both images,
chain linking, stereo candidates (all in `scancraft_laser::candidates`), then pairing, marker
detection in both images, the marker pose and the geometric tracker. The measured live rate was
20-24 frames/s at ~37-39 ms per frame (`proc_ms` in `tracking.csv`), while the scanner sends
~28 frames/s and Revo Scan gets 89-104 frames/s from the same hardware.

## 2. Design

- **Pure work moved out of the sequential stage.** `LaserLineDepth` now exposes
  `extract_lines(frame, params, pattern)` / `extract_lines_split(...)` (stateless: they read only
  the depth source's parameters and pattern) and `process_prepared(frame, FrameLines)`, which is
  exactly the old `process` body. `process` is `candidates()` + `process_prepared()`, so the
  sequential path is unchanged.
- **Marker detection split from the pose.** `scancraft-markers` gained `FrameDetection` (what a
  frame's detection found) and `MarkerDetection` (a snapshot of the tracker's settings that finds
  a frame's markers without the tracker). `MarkerTracker::estimate_detected(frame, detection,
  last_pose)` applies it and runs the same pose logic; `estimate()` is detection + that logic, so
  behaviour is identical. The right principal-point offset is derived from the rig per frame; if
  it would have to be estimated from on-device depth (stateful), the snapshot returns `None` and
  the pipeline detects that frame sequentially.
- **Pipeline traits.** `DepthSource::preparer()` / `process_prepared()` and
  `PoseEstimator::preparer()` / `estimate_prepared()`; `PassPipeline::preparer()` combines both.
  Implemented for laser lines (both images, optionally one per thread), on-device depth
  (back-projection) and the marker tracker. Other sources/estimators keep the old path (the trait
  defaults call `process` / `estimate`).
- **Bounded, in-order frame pool** (`scancraft_pipeline::parallel::ParallelFrames`): N worker
  threads take frames from a shared queue, prepare them, and a reorder buffer hands them back in
  submission order. The sequential stage (`PassPipeline::process_prepared`) still owns every piece
  of state: pairing, plane calibration, pose history, marker map, tracking and fusion. Results do
  not depend on thread timing.
- **Live integration** (`apps/scancraft/src/worker.rs`): a `FrameFeed` takes frames from the
  device channel, keeps at most a window in flight, and drops the oldest waiting frames when more
  arrive than the window has room for (the existing newest-frame policy). When the pool is off,
  the feed is the old "always the newest frame" loop. The pool is off for marker-map captures, for
  pipelines with nothing to prepare, and (at pass start) with the live AI mask on; while the mask
  is on, prepared work is ignored because the mask rewrites a frame's depth before the sequential
  stage.
- **Switches:** `SCANCRAFT_FRAME_WORKERS` (default: cores - 2, at most 12 for laser, 4 otherwise),
  `SCANCRAFT_FRAME_WINDOW` (default: workers + 2). The pool logs its size at pass start.

## 3. Measurements

Sandbox: Intel Xeon, 12 threads, 23 GB RAM, release build. Synthetic POP-4-shaped frames
(1280 x 1024 raw IR pair, identity rectification, 12 + 12 cross lines, 8 marker discs, plane at
300 mm, 30-40 frames). Example: `crates/scancraft-pipeline/examples/laser_stage_bench.rs`.

| Stage (median per frame) | ms |
| --- | --- |
| Steger extract, one image | 4.1 (left) / 3.9 (right) |
| chain link, one image | 2.4 (left) / 1.8 (right) |
| stereo candidates | 0.1 |
| laser line extraction total (`candidates`) | 16.8 |
| pairing + normals + cloud | 0.1 |
| marker detection, both images, one after the other | 45.1 |
| marker detection, both images, one per thread | 26.6 |
| marker estimate (detection + pose) | 27.1 |
| whole sequential frame (`PassPipeline::process`) | 48.3 |
| whole frame, parallel pool (sequential-stage time; preparation runs on workers) | 2.2 |

Throughput on the same frames (40 frames, one pass, window = workers + 2):

| Configuration | frames/s | speedup |
| --- | --- | --- |
| sequential | 19.9 | 1.00x |
| 2 pool workers (images split) | 44.5 | 2.1x |
| 4 pool workers (images split) | 69.7 | 3.3x |
| 6 pool workers | 80.9 | 3.7x |
| 8 pool workers | 84.4 | 4.1x |
| 10 pool workers | 87.6 | 4.2x |
| 12 pool workers | 91.3 | 4.4x |

The pool saturates at ~90 frames/s on this 12-thread sandbox. Marker detection is
memory-bandwidth-bound (several full-image passes per camera), so it already costs 45 -> 27 ms when
its two images run on two threads, and with 12 frames in flight each frame's work takes about 2.7x
longer than alone: more workers stop helping. The default is cores - 2 (at most 12), i.e. 10 here,
87.6 frames/s. On the user's 16-thread laptop the same 4.1-4.4x on a 37-39 ms frame is well above
100 frames/s of processing room; the real limit should be read from `proc_ms` and the dropped-frame
counters, not from this sandbox.

## 4. Determinism

`crates/scancraft-pipeline/tests/parallel_frames.rs::the_parallel_pipeline_computes_what_the_sequential_one_does`
runs 24 synthetic laser frames with marker tracking through `PassPipeline::process` and through
`ParallelFrames` + `process_prepared` and compares, per frame, the tracking state, pose, inliers,
keyframe and fused point count, plus the sorted set of fused points. Identical (the points' order
is not compared: fusion itself runs on its own threads). Unit tests in `parallel.rs` check that
results come back in submission order however the worker timings differ, and the window.

## 5. What to check live

- `proc_ms` in the pass's `tracking.csv`: it now measures only the sequential stage (pairing, pose,
  tracking, fusion) - the extraction and marker detection happen before it. Compare the `incoming`
  and `processed` rates in the Scan card with the scanner's frame rate.
- `skipped_for_newer` / `frames.received` in `capture.json`: the newest-frame policy is unchanged,
  but with the pool more frames should be processed before they are dropped.
- The pool's log line (`scan worker: frame pool: N threads, window W, split images ...`) at pass
  start, and `RUST_LOG=debug` for the laser-line extraction timings (`laser lines: ... extract X
  ms, link Y, pair Z`).

## 6. GPU version (not built)

The line extraction is the friendly half: `steger::extract` is a separable Gaussian-derivative
filter over the image plus a per-pixel 2x2 Hessian eigen-decomposition and a Taylor step. That maps
directly to wgpu compute: one pass per derivative kernel (row and column, three kernels) into
storage buffers, one pass for the Hessian centre estimate. The colour and depth images are 1.3 MB
each, so upload is negligible; expect a few milliseconds for both images on an iGPU. Chain linking
is union-find over the ~tens of thousands of surviving samples - a graph algorithm that fits a
second compute pass less well and could stay on the CPU. Marker detection is less GPU-friendly:
the line removal uses running min/max (separable, fine) but connected components and per-component
ring statistics are irregular; a tiled GPU implementation would need atomics/compaction and is the
larger of the two jobs. A realistic split is: GPU for Steger + back-projection + box filters, CPU
for linking, components and pairing. Not built.

## 7. Tests

- `scancraft-pipeline`: `parallel::tests::frames_come_back_in_submission_order_whatever_the_worker_timing`,
  `parallel::tests::a_full_window_refuses_new_frames_until_one_is_returned`,
  `tests/parallel_frames.rs::the_parallel_pipeline_computes_what_the_sequential_one_does`.
- Whole crates: `cargo test -q -p scancraft-laser -p scancraft-pipeline -p scancraft-driver` and
  `cargo test -q -p scancraft --bin scancraft`.
