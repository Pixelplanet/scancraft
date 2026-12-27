# Colour features found ahead while frames wait for the AI mask, 2026-12-27

## Result

Hybrid HD with the live AI mask on and Color tracking: the picture-only part of a frame's colour
observation — greyscale, half-resolution pyramid, FAST corners, descriptors, about 11 ms of the
53–62 ms a picture needs on the owner's laptop — now runs on the frame pool while the frame waits
about a quarter of a second for the AI (`apps/scancraft/src/mask_wait.rs`), instead of on the scan
worker's thread when the frame is placed. It uses the same "prepared" mechanism Hybrid HD's stereo
already uses. The pass comes out bit-for-bit the same: features found ahead carry the detector
settings they were found with and are used only when those match the settings the frame needs;
otherwise the features are found in place, so every frame's pose is the in-place one either way.
Measured on the simulator (hand-turned Color pass whose frames wait, 51 pictures, one run):
the in-place feature search drops from 2.14 ms to 0.04 ms per picture on the worker's thread
(50 of 51 pictures covered), `pl.pose` 4.93 → 2.77 ms, the worker's iteration 34.5 → 27.5 ms per
picture. Nothing was measured on the scanner or the owner's laptop. Replay and Track Again are
unchanged (they never run the pool). No limit or tracking rule changed; no new setting.

## The split

`crates/scancraft-color/src/tracker.rs`:

- `FrameFeatures` — the picture-only part of an observation: the features, their full-resolution
  pixel positions, the half-resolution grey size, and the `FeatureConfig` they were found with.
  `FrameFeatures::of(color, config)` is exactly the code `observe` ran before (greyscale →
  `downsample2` → `detect`).
- `ColorTracker::detector_config(cropped)` — the settings a frame's features are found with, moved
  out of `observe` unchanged: the pass's own, widened to twice the features when the depth is
  cropped to the object, with the halved FAST threshold while a frame is short of inliers.
- `observe(..., prepared: Option<FrameFeatures>)` uses prepared features only when
  `prepared.config == detector_config(cropped)`; otherwise it runs `FrameFeatures::of` in place,
  under a new `color.detect_in_place` prof span. Everything that needs depth, mask and poses
  (registration, matching, solving, keyframes) is untouched and always on the frame's turn.
- `estimate_masked_prepared(..., prepared)` is the new entry point; `estimate_masked` delegates
  with `None`.

`crates/scancraft-pipeline`:

- `PreparedPose::Colour(FrameFeatures)`, next to `Markers`.
- `ColorPoseEstimator::preparer()` returns a `ColourPreparer` when `colour_ahead` is on; it finds
  `FrameFeatures` with the cropped settings (`cropped_features_config`) on the pool.
  `estimate_prepared` routes the variant to `estimate_masked_prepared`; any other variant falls
  back to `estimate`.
- `PipelineOptions::colour_ahead: bool`, default `false`; `pipeline_with` copies it to the
  estimator.

`apps/scancraft/src/worker.rs`: the live worker sets
`colour_ahead: mask_waits && config.colour_ahead != Some(false)` — on exactly for a pass whose
frames wait for the live AI mask (Hybrid HD, mask on). `WorkerConfig::colour_ahead: Option<bool>`
is a test override (`None` = as the live app runs it, `Some(false)` = every frame in place).

## Why the result is bit-for-bit the same

`detect` is deterministic — a pure function of the grey image and the settings, pinned by an
existing test — so the same picture and settings give the same features wherever they are found.
The tracker additionally uses a prepared result only when its settings tag equals the settings the
frame needs at estimate time; a mismatch is ignored and the features are found in place. The pose
is therefore the in-place one on every frame by construction, not by measurement.

The mask question: the mask is not an input to the corner search today. It reaches the search only
through `object_only` → `cropped = true` → the widened detector settings (twice the features; the
state-dependent halved threshold). The preparer computes exactly that widened variant, and the tag
match guarantees a frame gets the prepared corners only when they are the corners the in-place
search would have found. (Measured during development with temporary instrumentation, since
removed: in passes whose frames wait, `cropped` is true on every observe — 414 of 414.)

One settings variant is prepared ahead, not two. The halved-threshold variant (a frame short of
inliers, as after a loss) is needed on 2.7 % of frames in good tracking but on nearly all frames
of a sustained loss while the AI still masks (31 of 32 observes in the pause test). Preparing both
variants would about double the pool's per-picture cost (measured 3.5 ms vs 4.1 ms per detect at
640×512 on this sandbox; ~11 ms vs ~23 ms on the owner's scale) on a pool that already runs
Hybrid HD stereo — 2 workers against a 47 ms picture arrival. A saturated pool drops pictures,
the exact regression this change must not cause, so only the common variant is prepared and the
rare one falls back in place, which is today's behaviour: no gain there, no regression. Preparing
both is a follow-up option if the pool ever has headroom.

## Tests (all compare both ways on a simulated Color pass with waiting frames)

1. `scancraft-color` unit test `features_found_ahead_give_the_same_pose_as_found_in_place`
   (tracker.rs): one frame sequence through the tracker (a) in place, (b) with features found
   ahead per frame with the needed settings, (c) with features found with wrong settings, (d) with
   the right settings but halved features. (a) = (b) = (c) bit-for-bit (poses and stats), and (d)
   differs in feature count — proving prepared features are really used when the tag matches, so
   the equality is not vacuous. Both `cropped` false and true, with frame 4 forced into the
   lowered-threshold state. Fails without the tag guard (mutation-checked).
2. `scancraft-pipeline` integration test `tests/colour_ahead.rs`
   `the_pool_computes_what_the_sequential_pipeline_does`: the same 40-frame hand-turned MockDevice
   Color pass through `process` (sequential) and through `ParallelFrames` + `process_prepared` /
   `process_object`, with the object mask (ellipse cut + `ObjectArea`) and without. Tracking rows
   (state, pose bits, inliers, keyframe) and the fused points as a sorted set are identical; prof
   assertions: sequentially every detect is in place, masked on the pool some detects are ahead.
   Fails without the tag guard (mutation-checked).
3. App test `live_ai_truth.rs::colour_features_found_ahead_give_the_same_pass_as_found_in_place`:
   `run_full` on the simulator's hand-turned Color pass with `waits = true`, once as the live app
   runs it (ahead) and once with `colour_ahead = Some(false)` (every frame in place), each also
   with a lost stretch (frames 22–30). The recorded rows' deterministic fields (pose as bits,
   rmse/conflict bits, state, inliers, keyframe) and the fused points as a sorted set are
   identical.

## Requirement 4 (bounded work, nothing left behind)

- Pictures in work ≤ frames that may wait: the pool window is raised to `mask_wait::WINDOW` = 8
  exactly when frames wait, against `MAX_WAITING` = 20 frames in the waiting line.
- A frame the pool cannot take (`try_submit` returns `None` when the window is full) is dropped
  before anything is queued — no work is started for it (the newest-frame policy).
- A waiting frame and its prepared result travel together in one `Waiting`; `waiting.clear()` on
  pause or mask-off drops both, and the pass-end clear does the same. In the prof run, 10 prepares
  ran for frames that were dropped while waiting; their results were discarded with the frames.
- Stop and disconnect drop the pool: `ParallelFrames::drop` shuts the queue and joins the workers,
  each of which finishes only its current job — at most one picture's preparation. Pause submits
  frames unprepared (`try_submit_unprepared`), at no cost.

## Requirement 3 (replay and Track Again)

They build `PipelineOptions` with `..Default::default()` → `colour_ahead: false` and run
sequentially without the pool (the pool exists only in the live worker), so their path is
byte-identical to before. The existing replay and Track Again tests pass unchanged (see
Verification).

## What else of the per-picture time could go (part 5)

Measured with the existing `scancraft_core::prof` spans on the simulator — hand-turned Color pass
whose frames wait, 51 pictures each way; the run quoted here, three earlier runs consistent:
`cargo test --release -p scancraft colour_ahead_profile_table -- --ignored --nocapture --test-threads=1`.
ms per picture (the test divides span totals by the 51 processed pictures; `worker.*` spans count
60 loop iterations because 9 frames arrived but were dropped while waiting):

| span | calls in place | ms/picture in place | calls ahead | ms/picture ahead |
| --- | ---: | ---: | ---: | ---: |
| color.detect_in_place | 51 | 2.142 | 1 | 0.043 |
| color.detect (all threads) | 51 | 1.818 | 61 | 1.992 |
| color.match | 141 | 0.745 | 141 | 0.707 |
| color.solve | 51 | 0.762 | 51 | 0.753 |
| color.known_print | 51 | 0.017 | 51 | 0.019 |
| pl.pose | 51 | 4.931 | 51 | 2.767 |
| pl.register | 51 | 5.092 | 51 | 4.836 |
| pl.run | 51 | 27.561 | 51 | 25.022 |
| slam.record_print | 50 | 0.126 | 50 | 0.127 |
| slam.register | 51 | 5.064 | 51 | 4.808 |
| fusion.job | 49 | 8.684 | 49 | 9.982 |
| worker.iteration | 60 | 34.541 | 60 | 27.486 |
| worker.wait_for_frame | 61 | 14.784 | 61 | 13.771 |

- The feature search moved off the worker's thread as intended: `color.detect_in_place` 51 → 1
  calls. `color.detect` counts all threads, so it stays ~2 ms/picture — the work now happens on
  the pool while the frame waits (61 calls: 50 used, 1 in place, 10 for frames dropped while
  waiting). `pl.pose` and the worker's iteration drop by about the search's cost.
- `color.match`, `color.solve`, `pl.register`, `slam.register` are unchanged within noise.
  `fusion.job` moved +1.3 ms/picture: the pool's threads contend with the background fusion for
  cores on this 4-core sandbox (these spans move by about a millisecond between runs). On the
  owner's laptop the search is 11 ms of 53–62 ms per picture, so the move is worth more there
  than the contention costs.
- **KnownPrint is not optimized.** Measured: `color.known_print` 0.017–0.019 ms + `slam.record_print`
  0.126–0.127 ms per picture — about 0.15 ms against `pl.run`'s 25–28 ms, and `record_print`'s
  history is the median baseline `other_print` compares against, so skipping it on frames that
  track well would change recovery behaviour (a tracking rule). Two new prof spans
  (`color.known_print`, `slam.record_print`) stay so a future measurement can see them.
- Nothing else was taken: the remaining per-picture time is depth registration, matching, solving
  and fusion, each load-bearing for the result; no safe, simple win presented itself.

## Verification

`CARGO_INCREMENTAL=0 cargo test --release -j 4 -p scancraft-color -p scancraft-slam -p scancraft-pipeline -p scancraft -- --skip discovery`
(Linux, 4 cores, one build at a time), exit 0, every suite `0 failed`:

```
test result: ok. 998 passed; 0 failed; 41 ignored; 0 measured; 2 filtered out; finished in 642.27s   (app)
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.55s      (app e2e_pipeline_test)
test result: ok. 19 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 8.90s     (scancraft-color lib)
test result: ok. 124 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 24.54s   (scancraft-pipeline lib)
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 27.78s     (pipeline tests/colour_ahead.rs)
test result: ok. 6 passed; 0 failed; 20 ignored; 0 measured; 0 filtered out; finished in 31.32s   (pipeline tests/colour_geometry.rs)
test result: ok. 2 passed; 0 failed; 1 ignored; 0 measured; 0 filtered out; finished in 27.11s    (pipeline tests/global_marker_map.rs)
test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.03s     (pipeline tests/laser_metro_prepared.rs)
test result: ok. 3 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.36s     (pipeline tests/laser_pose_led.rs)
test result: ok. 5 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 49.09s    (pipeline tests/marker_pass_refine.rs)
test result: ok. 17 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 72.50s   (pipeline tests/mock_turntable.rs)
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.12s     (pipeline tests/parallel_frames.rs)
test result: ok. 3 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 10.13s    (pipeline tests/pause.rs)
test result: ok. 12 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 11.65s   (pipeline tests/track_bench.rs)
test result: ok. 9 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 66.59s    (pipeline tests/tracking_gates.rs)
test result: ok. 3 passed; 0 failed; 1 ignored; 0 measured; 0 filtered out; finished in 8.62s     (pipeline tests/turntable_round_foot.rs)
test result: ok. 11 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 34.93s   (pipeline tests/turntable_table_markers.rs)
test result: ok. 204 passed; 0 failed; 3 ignored; 0 measured; 0 filtered out; finished in 143.27s (scancraft-slam lib)
test result: ok. 0 passed; 0 failed; 1 ignored; 0 measured; 0 filtered out; finished in 0.00s     (slam tests/fine_relief_fusion.rs)
Doc-tests scancraft_color / scancraft_pipeline / scancraft_slam: ok (0 tests each)
```

Totals: 1421 passed, 0 failed, 69 ignored (the pre-change baseline on the same machine: 1418
passed, 0 failed, 68 ignored; the difference is the three new passing tests and the new ignored
profiling test). The app line's "2 filtered out" is `--skip discovery`.

`cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: exit 0 (the target and MinGW
gcc were installed in this sandbox; zstd-sys needs the C compiler). The app's own unit reports as
`Compiling scancraft v0.4.0` under check. That the command really type-checks the app's sources
was probed directly: a deliberate type error temporarily appended to
`apps/scancraft/src/worker.rs` made the same command fail (exit 101) naming that file, and
removing it restored exit 0; the file was restored byte-for-byte from a backup.

## Open

- Preparing the halved-threshold variant too (see above) if the pool ever has headroom.
- No measurement on the scanner or the owner's laptop; the simulator numbers are this sandbox's.

## Follow-up on the owner's laptop (2026-12-27, branch `agent/combined-1227`)

Two recorded passes of an object turned by hand, played at scanner speed through the live AI mask
(DirectML, integrated GPU), Color tracking.

**As merged there was no gain.** The profile shows why: 530 of 621 pictures were still searched on
their turn. The pool searched with the ordinary threshold, but on a small object most pictures are
short of inliers and need the halved one ("~2.7 % in good tracking" above holds for the simulator
only). Every picture was then searched twice.

**Fix:** the pool searches with the settings the last picture left behind
(`ColorTracker::next_cropped_config`, shared through `ColorPoseEstimator::ahead_config`). A result
with other settings than the picture needs is still ignored, so the poses do not change. Test:
`a_small_object_is_searched_ahead_with_the_settings_it_needs` (5 of 40 pictures searched on their
turn; 39 of 40 without the fix).

Four runs each, off and on in turn:

| Recording | | ms per picture (median) | pictures placed | pictures left out |
|---|---|---|---|---|
| 1 | off | 62, 61, 61, 65 | 286, 273, 290, 222 | 303, 321, 300, 319 |
| 1 | on | 49, 54, 50, 48 | 402, 318, 396, 407 | 243, 269, 246, 235 |
| 2 | off | 56, 63, 56, 57 | 427, 311, 501, 477 | 387, 470, 393, 406 |
| 2 | on | 44, 52, 48, 51 | 634, 413, 544, 448 | 276, 370, 343, 355 |

Searched on their turn: 85-93 % of the pictures before, 7-14 % after.

**Still open:** the scanner sends a picture every 47 ms, so some are still left out. What remains is
mostly the search for the place after a gap (`slam.gap`, about 40 ms each time). Places more than
8 degrees or 10 mm off the reference: "off" 137 pictures in one run (up to 20 degrees / 20 mm, kept
over long stretches), 0-3 in the other seven; "on" 19, 4, 2 and five times 0. Tracking that stays
15-20 degrees off is a fault of its own, not of this change.
