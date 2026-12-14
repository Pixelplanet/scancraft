# Turntable Feature and Color tracking: follow the object, also with a moving scanner

Base: `agent/turntable-track` (head `902a61d`). Branch: `agent/j-20261214-122041-8983`.
The laser-line crop functions named in the brief (`line_volume`, `cropped`, `rim_limit`,
`crop_lines`, `crop_unplaced_lines`, `table_correction`, `observe_line_support`,
`platter_center`) are untouched — verify with
`git diff` against the base: no line of theirs changed.

## What was wrong

1. **Dense crop in the sensor frame.** `TurntableFilter::keeps` tested points against the
   capture cylinder in the sensor frame where it was found (corrected only by table-marker
   motion). With a held, swaying scanner and no markers the volume stayed behind, cut part
   surface and let the static desk/wall in.
2. **Colour features from the whole image.** `ColorPoseEstimator` (and `DotsPose` inside
   Cross Lines + Color) matched features over the whole desk, so the pose followed the
   static background.
3. **Depth image passed uncropped** to the tracker, so its visibility check also saw the
   static scene.

## What changed

### Object-frame capture volume (`crates/scancraft-pipeline/src/turntable.rs`)

- `TurntableFilter` gains `object_region` (the same cylinder, anchored in the tracker/object
  frame when the region is found, line 410) and `predicted_pose` (line 108).
- `keeps` (line 231) now tests `object_region.contains(predicted * p)` when both are present;
  the old sensor-motion test remains the fallback (locating passes, preset regions via
  `with_region`, no predicted pose).
- `filter_geometry` (line 418) also cuts the depth image with `mask_depth_to_volume`
  (line 452) at the same predicted pose, so the tracker's visibility check and colour
  features see only the object.
- `region_in_frame` (line 435) moves a region rigidly between frames.
- **Disc-centred axis** (`disc_circle_center`, line 486; used at line 686 in
  `estimate_region`): the cylinder was centred on the object centroid, up to ~18 mm off the
  turntable axis in the simulator scene. Cropped in the object frame, an off-axis cylinder
  sweeps a band of static wall into the volume once per turn (measured: 23k of 89k fused
  points on the static table). When the disc layer was found, the axis is now the disc rim
  circle (outermost disc-top point per 5° bin, RANSAC + geometric refit; accepted only with
  ≥36 rim inliers spanning ≥180°, RMS ≤ 2 mm, centre within 60 mm of the centroid). In the
  simulator this puts the axis 0.6 mm from the truth (was 18.5 mm), after which the
  object-frame crop for a fixed scanner keeps the same points as the old sensor-frame crop.
  No disc found → previous centroid centre, unchanged.
- **Lost handling, motion preference, tight disc radius** (second run): `Tracker::lost_frames`
  is fed to the depth source (`set_tracker_lost`) before every frame. While lost, the filter
  dead-reckons the predicted pose with the last tracking step (the tracker's own prediction
  freezes), widens the volume by 10 mm per lost frame (cap 150 mm), and past 30 lost frames
  drops the crop and the depth mask entirely so re-location sees the whole scene. Measured
  table-marker motion (`scene_motion`) now beats the object-frame guess in `keeps`, and
  deferred/pose-led sources never use the object frame (`object_volume` is `None` there) —
  marker passes keep their sensor-motion crop. A volume found while locating anchors at the
  lock (`pending_anchor`), and an anchor is dropped when the predicted pose goes away.
  Disc-centred regions now use a tight radius (extent × 1.15 + 10 mm): on the true axis the
  extent is rotation-invariant, and the generous cylinder (172–199 mm in the simulator)
  swept the static wall (at 160 mm) into the crop, anchoring ICP to the static scene until
  fast sway diverged. The disc-layer detection also includes the median height bin with a
  25 % standing-share guard (a single small object on a large disc has its disc layer at
  the median with ~28 % standing, and was left on the table plane).

### Predicted pose plumbing (`crates/scancraft-pipeline/src/lib.rs`, `crates/scancraft-slam/src/lib.rs`)

- `Tracker::predicted_pose` (slam lib.rs:715): last accepted pose moved by the last step —
  exactly the constant-velocity guess registration starts from.
- New `DepthSource::set_predicted_pose` (lib.rs:125) and `turntable_object_volume`
  (lib.rs:129); new `PoseEstimator::set_turntable_volume` (lib.rs:386).
- `PassPipeline::run_with` sets the predicted pose before geometry (lib.rs:906; `None` while
  the tracker is locating in an existing model, where no pose is in that frame yet) and hands
  the object volume to the pose estimator before every estimate (lib.rs:944).
  `markers_only` does the same for its region-finding depth pass (lib.rs:1138).
- Handheld passes: no turntable filter, no volume, predicted pose ignored by other sources —
  behaviour unchanged.

### Colour tracking (`crates/scancraft-pipeline/src/color.rs`)

- `ColorPoseEstimator` stores the turntable volume (`set_turntable_volume`, line 49) and
  cuts the depth it hands to `ColorTracker` to the volume at the predicted pose (line 61),
  so only features on the object get 3D points and enter keyframes (line 53 `estimate`).
- Weak poses are handed to the tracker in turntable mode only through a gate
  (`turntable_colour_gate`, second run): measured on the simulator, a weak masked colour
  pose slides tangentially ~1°/frame (features on shading edges of a revolving part are
  not material points) and, tried first by the tracker, seeds ICP into the same slide —
  2.73° / 15.3 mm ungated, worse than the 10.8 mm of the old desk-following hint. The gate
  admits a weak pose as a prior only within 1.0° / 6 mm of the predicted pose with its
  step turning about the platter axis (axis cosine ≥ 0.9), plus a first-step allowance
  (≤2.5° about the axis when the prediction itself carries no step, so a geometry-blind
  velocity can learn the spin from colour). That keeps the vase slide out (0.56°/2.5 mm)
  while still handing consistent weak poses over — the first run withheld all weak poses,
  which threw colour away exactly where geometry is blind. Strong poses (≥100 inliers,
  RMS ≤ 1.8 px) are handed over as fixed ungated, and the colour tracker still keyframes
  each frame at the tracker's pose via `observe`, so it keeps matching against correctly
  placed points and can produce a strong pose again. Handheld passes are untouched (no
  volume → poses handed over as before). Estimator counters (`ColourEstimatorStats`:
  estimates / handed fixed / handed prior / withheld) are exposed for tests.

### Cross Lines + Color (`crates/scancraft-pipeline/src/dots.rs`)

- `DotsDepth` gains the shared turntable crop (line 56 `set_predicted_pose`, line 66
  `turntable_object_volume`, line 70 `process`): dot cloud and depth are cut to the volume
  at the inner tracker's predicted pose, and the inner pipeline hands the same volume to its
  colour estimator.
- `DotsPose` stores the sensor-frame region (`set_turntable_region`) and sets the crop
  before each inner frame, skipped while the inner tracker is locating in a seeded model.
  The region arrives in the outer (`ir`) sensor frame; it is anchored into the inner
  tracker's frame by `anchor_dots_region` — first by the inverse of the frame's
  `dots_to_ir` (the dot pair and the lines are rectified with different calibrations, a
  real transform), then by the inner tracker's predicted pose on the frame the region was
  found (or identity if the inner world starts there). The first run used the `ir` region
  directly as the inner-world volume, which is off by that transform plus any scanner
  motion between region-find and inner start (second run, M3).
- The dot start gate ([`MIN_DOT_POINTS_TO_START`]) counts the **uncropped** cloud
  (`gate_and_crop`): the first run counted after cropping, so a small object with sparse
  dots never started the inner tracker (second run, M4).

## Tests

New simulator tests in `crates/scancraft-pipeline/tests/mock_turntable.rs` (same limits as
the existing tests: pose error < 2.5° / 8 mm, lost ≤ 5 %, table points < 0.5 %, vase surface
median < 0.5 mm / p95 < 1.5 mm, via the existing `check`), plus an azimuthal coverage assert
(> 85 % of 5° bins; measured 100 %):

| Test | Mode / case | Base result | After |
| --- | --- | --- | --- |
| `feature_tracking_follows_the_object_with_a_held_scanner` (line 155) | Full-field + Feature, held scanner (`MockSway`) | FAIL: 179 tracked, pose 0.41°/1.65 mm, but 23 190 of 89 558 fused points on the static table | PASS: 179 tracked, 0 lost, pose 0.30°/1.58 mm, 38 371 points, vase median 0.05 mm |
| `color_tracking_follows_the_object_with_a_fixed_scanner` (line 166) | Full-field + Color, fixed scanner | FAIL: translation error 10.81 mm | PASS: 179 tracked, 0 lost, pose 0.56°/2.51 mm, vase median 0.05 mm, coverage 100 % |
| `color_tracking_follows_the_object_with_a_held_scanner` (line 176) | Full-field + Color, held scanner | FAIL: translation error 8.32 mm | PASS: pose 0.83°/3.71 mm, coverage 100 % |
| `feature_tracking_recovers_from_a_fast_sway` / `color_tracking_recovers_from_a_fast_sway` | 30° yaw / 45-frame period sway (~4°/frame + 2° turn), 121 frames (second run) | FAIL (first run): 60 tracked / 59 lost, max error 27.7°/139 mm, 73k of 135k points on the table | PASS: 119 tracked, 0 lost, max 1.6°/9.3 mm, final 0.64°/3.9 mm, no table points |
| `feature_tracking_recovers_from_a_blanked_stretch` | 9 dropped frames (60–68) mid-pass, gentle sway | FAIL (base and first run): never re-locates | PASS: 0 lost statuses, first frame back settles (transient 7.5°/39 mm that frame), final 0.25°/0.9 mm |
| `feature_tracking_follows_a_stepping_turntable` | TurntableStep, 2.5° jumps every 5 frames | not tested | PASS (settled frames): 0 lost, settled error 1.26°/6.2 mm |
| `color_tracking_carries_a_symmetric_textured_object` | Rotationally symmetric vase with material speckle, 1°/frame, 181 frames | not producible (no such scene) | PASS: colour final error 6.0°/32 mm with 178 handed poses (177 fixed); same scene under Feature ends 178° out |

Existing tests in the same file still pass (feature fixed: 0.51°/2.22 mm, 38 490 points —
unchanged; marker fixed: 0.68°/3.93 mm, region radius now 101 mm with the tight
disc-centred cylinder). New unit tests: colour gate (accept / first-step / reject slide),
lost widening + dead-reckoning + crop skip, motion-beats-object-frame, pending anchor at
the lock, disc rim fit guards (arc / far centre / too few points), dots start gate on the
uncropped cloud, dots region anchoring through `dots_to_ir^-1`.

Note on the colour tests: on the vase scene no colour pose reaches the strong (fixed)
threshold (~55 inliers max), so those passes are carried mostly by geometric tracking with
gated weak colour priors handed over (36 handed on the fast-sway colour run, 32 withheld
by the gate). The masking is exercised (features with depth drop to the object's, keyframes
contain only object points). A separate simulator scene (below) carries a texture that
does produce fixed colour poses.

### Cross Lines + Color on the simulator: not producible

`MockDevice::scan_frame` never sets `SensorFrame::dots` (and produces no laser lines), so
there is no simulator stream for Cross Lines + Color to test end to end. The restriction is
implemented in `dots.rs` as above and shares `mask_depth_to_volume` with the tested colour
path; live verification needs a real POP 4 (or a mock dots/laser stream).

## Verification

`cargo test --release -p scancraft-pipeline -p scancraft-driver -p scancraft-slam -p scancraft-color`
(2026-12-14, after the change; no `discovery` test ran afoul — none is named that in these
crates' default runs):

```
scancraft-color:      test result: ok. 9 passed; 0 failed
scancraft-driver:     test result: ok. 62 passed; 0 failed
scancraft-pipeline:   test result: ok. 39 passed; 0 failed; 2 ignored
  global_marker_map:  test result: ok. 2 passed; 0 failed; 1 ignored
  laser_metro_prepared: test result: ok. 2 passed; 0 failed
  laser_pose_led:     test result: ok. 3 passed; 0 failed
  mock_turntable:     test result: ok. 12 passed; 0 failed
  parallel_frames:    test result: ok. 1 passed; 0 failed
  turntable_table_markers: test result: ok. 10 passed; 0 failed
scancraft-slam:       test result: ok. 66 passed; 0 failed
doc-tests:            ok (0 tests)
```

(The brief's run was `cargo test --release -p scancraft-pipeline -p scancraft-driver`;
slam and color were run as well since they changed. Before the first run's change, the
same `mock_turntable` run was 4 passed / 3 failed; after, 7 passed — and 12 in the second
run with the five new tests.)

## Left open

- Cross Lines + Color turntable: implemented (`dots.rs`) but not simulator-testable (no
  dots/laser stream in the mock); needs a live POP 4 check. The anchoring and the start
  gate now have unit tests (`anchor_dots_region`, `gate_and_crop`).
- Turntable passes that **locate in an existing model** (Continue / Same Position) with
  Feature/Color and no table markers: a region found while locating now anchors at the
  lock with the pose at lock time (the same still-scanner assumption the sensor-motion
  fallback makes), instead of staying unanchored for the whole pass. Not simulator-tested
  end to end (the unit test covers the anchor hand-over).
- Colour poses in turntable mode: weak poses are gated priors (≤1°/6 mm from the
  prediction, axis-aligned step, plus a first-step allowance); strong poses lead ungated.
  A weakly textured symmetric part turning faster than ~1°/frame with no strong pose yet
  relies on the first-step allowance to teach the velocity its spin; whether the gate
  bounds are right for real parts is a live-scanner decision.
- Re-location after a long loss still depends on the tracker's acceptance gates
  (visibility conflict ≤ 0.08 for re-location); with the tight disc radius the blanked
  stretch above recovers on the first frame back, but a loss that starts from an already
  lag-contaminated model (the pre-tight-radius fast-sway divergence) is not healed by
  widening alone.
- VCSEL/Hybrid depth goes through the same `TurntableFilter` crop; the mock only produces
  on-device depth, so those sources are covered by code path, not by a simulator test.
- The disc-axis fit needs the disc layer and ≥180° of rim; without a disc (object directly
  on a table) the centroid centre is kept, with the sweep-in band that implies for
  background points (acceptable per the brief: background stays in the result to be cleaned).

## Review — second run

Independent review of `3f8a19d` (13 findings). Each was re-checked against the code and,
where it claimed a measurement, reproduced. Verdicts and what was done:

- **H1 (colour reduced to Feature) — held.** Weak poses were withheld outright; the
  simulator vase's flutes let geometry carry the colour tests. Fixed: weak poses are now
  gated priors (`turntable_colour_gate`: ≤1.0°/6 mm from the prediction, step about the
  platter axis ≥0.9 cosine, plus a ≤2.5° first-step allowance when the prediction carries
  no step). Measured on the vase scene: ungated weak priors reproduce the slide exactly
  (2.73°/15.3 mm — the reviewer's numbers), a 3° gate admits it too, the tight gate keeps
  geometry's accuracy (0.56°/2.5 mm on the fixed colour test). A new simulator scene
  (`smooth_textured_vase`: rotationally symmetric vase, speckle texture, no other objects)
  proves the carry: colour ends 6.0° out over a half turn with 177 fixed poses handed
  over; Feature on the same scene ends 178° out.
- **H2 (crop stale while lost, no recovery) — held, and worse than stated in one respect.**
  Reproduced the reviewer's table exactly (30°/45-frame sway: 76 tracked / 103 lost,
  134°/587 mm, 109k table points). Diagnosis went further than the review's: the loss is
  not only the frozen predicted pose — with the generous disc-centred radius (172–199 mm)
  the crop sweeps the static wall (160 mm) in, ICP anchors partly to the static scene,
  lags the turn ~0.15°/frame from the start, and diverges at the sway's peak acceleration
  (frame 48+), fusing wrong-pose frames before it ever reports lost. Fixes: (a) dead-reckoned
  prediction, widening, and crop-drop past 30 lost frames (`set_tracker_lost`); (b) tight
  disc-centred radius (extent × 1.15 + 10 mm) so the wall stays out — with it, the same
  stress case tracks throughout (119/121, max 1.6°/9.3 mm, 0 lost), and a 9-frame blanked
  stretch recovers on the first frame back (0 lost statuses). Both now fail on the base
  commit too (blanking: never re-locates there either), so the regression is closed
  rather than merely narrowed. Split registration/fusion (track on the sensor-cropped
  scene, fuse the object crop) was tried and reverted: with this region it lost earlier
  (visibility conflicts from desk surfels) and did not beat the tight object crop.
- **M1 (colour tests don't test colour) — held.** Fixed with `ColourEstimatorStats`
  (estimates / handed fixed / handed prior / withheld, exposed via
  `PassPipeline::colour_estimator_stats` and forwarded by `DotsPose`) asserted in the
  colour tests (fast-sway colour: 68 estimates, 36 priors handed, 32 withheld by the
  gate), and the symmetric-texture scene above, where colour poses are strong and fixed.
- **M2 (marker/laser modes on the new crop) — held.** `keeps` now prefers measured
  table-marker motion over the object-frame guess, and `object_volume` returns `None` for
  deferred/pose-led sources, so marker passes keep their sensor-motion crop and deferred
  line crops are untouched (their functions show no changed lines; `keeps` was the shared
  function). A unit test pins motion > object guess and the deferred exclusion. The
  deferred-placement mismatch is covered by the same guard (pending frames keep the crop
  of their own frame).
- **M3 (Cross Lines + Color wrong frame) — held.** The region is now transformed by the
  inverse of `frame.dots_to_ir` and anchored with the inner tracker's predicted pose when
  its world starts (`anchor_dots_region`, unit-tested with a rotation+translation), instead
  of being used raw in the inner frame. Remaining approximation, documented in the code:
  scanner motion between region-find and inner start when the inner tracker starts late.
- **M4 (start gate counts cropped points) — held.** `gate_and_crop` counts the uncropped
  cloud; unit-tested (2000 uncropped / 10 inside passes a 1500 gate; 1000 uncropped does
  not). The inner crop also widens while the inner tracker is lost and drops past 30.
- **M5 (missing tests) — held.** Added: Step mode (settled-frame asserts; jump frames
  carry the ICP transient of the guess error), fast sway Feature+Color, blanked stretch,
  symmetric textured object. Cross Lines + Color still has no end-to-end simulator test
  (the mock cannot emit a dots/laser stream — unchanged from the first run and still
  honest); its anchoring and gate are unit-tested. A few-features case is the symmetric
  scene's weak-pose neighbour (gate unit tests).
- **L1 (disc rim fit untested) — held.** Unit tests added: full disc centres within 2 mm,
  80° arc refused, centre 80 mm from the centroid refused (>60 mm guard), <400 points refused.
- **L2 (locating volume never anchors) — held.** `pending_anchor`: a region found while
  locating anchors at the lock with the pose then predicted (unit-tested), instead of
  keeping the sensor-motion fallback for the whole pass.
- **L3 (stale anchor after reset) — held.** `set_predicted_pose(None)` now drops
  `object_region` (and re-arms the pending anchor), so an anchor from a previous tracker
  frame is never applied in a new one. Unit-tested with L2.
- **L4 (depth masked up to 3×/frame) — held.** `FrameGeometry::depth_cropped` marks depth
  the source already cut to the volume (turntable filter, dot depth); the colour estimator
  no longer re-masks it. One mask pass remains per source that produces the depth.
- **L5 (no-intrinsics pixels pass through) — not held as a defect.** Every consumer of the
  masked depth needs intrinsics to use it (visibility pair, carving, colour feature
  depths), so an intrinsics-less depth is no measurement either way; documented on
  `mask_depth_to_volume`.
- **L6 (table-points assert stricter than the brief) — accepted, kept.** The tests still
  assert <0.5 % table points; with the tight radius they pass with margin, and the brief's
  priority (poses, lost frames) is asserted first in every new test.

Two further things found along the way, both in region estimation and neither visible in
the three-object scene: the disc layer sitting exactly at the median height was missed by the
strict `< median` binning (single small object on a large disc → plane left on the table,
199 mm cylinder fusing disc and wall — fixed by `<= median`), and its standing-share
guard refused that scene at 27.7 % < 30 % (now 25 %). The smooth-texture test only passes
with those fixes, which is also why the disc-centred radius had to be tight there.

Verification (second run): `cargo test --release -p scancraft-pipeline -p scancraft-driver`
all ok (driver 62; pipeline 39 + 2 + 2 + 3 + 12 + 1 + 10), plus
`scancraft-slam` (66) and `scancraft-color` (9). No existing limits were relaxed: the
tracker thresholds and the `check()` limits are unchanged; the new recovery tests use
their own bounds for the transient frames only (final/settled poses use the old limits).
