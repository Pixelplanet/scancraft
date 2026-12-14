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
- Weak poses are **not handed to the tracker in turntable mode** (line 80): measured on the
  simulator, a weak masked colour pose slides tangentially ~1°/frame (features on shading
  edges of a revolving part are not material points) and, tried first by the tracker, seeds
  ICP into the same slide — 2.73° / 15.3 mm, worse than the 10.8 mm of the old desk-following
  hint. Withholding weak poses lets the geometric tracker follow its velocity guess on the
  cropped cloud; strong poses (≥100 inliers, RMS ≤ 1.8 px) are still handed over as fixed,
  and the colour tracker still keyframes each frame at the tracker's pose via `observe`, so
  it keeps matching against correctly placed points and can produce a strong pose again.
  Handheld passes are untouched (no volume → poses handed over as before).

### Cross Lines + Color (`crates/scancraft-pipeline/src/dots.rs`)

- `DotsDepth` gains the shared turntable crop (line 56 `set_predicted_pose`, line 66
  `turntable_object_volume`, line 70 `process`): dot cloud and depth are cut to the volume
  at the inner tracker's predicted pose, and the inner pipeline hands the same volume to its
  colour estimator.
- `DotsPose` stores the sensor-frame region (`set_turntable_region`, line 127) and sets the
  crop before each inner frame (line 136), skipped while the inner tracker is locating in a
  seeded model. The inner world starts in the sensor frame the region was found in, so the
  sensor-frame region is the volume in inner-world coordinates.

## Tests

New simulator tests in `crates/scancraft-pipeline/tests/mock_turntable.rs` (same limits as
the existing tests: pose error < 2.5° / 8 mm, lost ≤ 5 %, table points < 0.5 %, vase surface
median < 0.5 mm / p95 < 1.5 mm, via the existing `check`), plus an azimuthal coverage assert
(> 85 % of 5° bins; measured 100 %):

| Test | Mode / case | Base result | After |
| --- | --- | --- | --- |
| `feature_tracking_follows_the_object_with_a_held_scanner` (line 155) | Full-field + Feature, held scanner (`MockSway`) | FAIL: 179 tracked, pose 0.41°/1.65 mm, but 23 190 of 89 558 fused points on the static table | PASS: 179 tracked, 0 lost, pose 0.30°/1.58 mm, 38 371 points, vase median 0.05 mm |
| `color_tracking_follows_the_object_with_a_fixed_scanner` (line 166) | Full-field + Color, fixed scanner | FAIL: translation error 10.81 mm | PASS: 179 tracked, 0 lost, pose 0.51°/2.22 mm, vase median 0.06 mm, coverage 100 % |
| `color_tracking_follows_the_object_with_a_held_scanner` (line 176) | Full-field + Color, held scanner | FAIL: translation error 8.32 mm | PASS: pose 0.30°/1.58 mm, coverage 100 % |

Existing tests in the same file still pass with base-identical numbers (feature fixed:
0.51°/2.22 mm, 38 490 points; marker fixed: 0.66°/3.86 mm).

Note on the colour tests: in the simulator no colour pose reaches the strong (fixed)
threshold (~55 inliers max with only ~30 features getting depth from the small, mostly
uniformly coloured objects), so these passes are carried by geometric tracking on the
object-cropped cloud with weak colour poses withheld — not by colour poses leading. The
masking itself is exercised (features with depth drop to the object's ~30/frame, keyframes
contain only object points); a textured real object is what would produce fixed poses.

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
scancraft-pipeline:   test result: ok. 30 passed; 0 failed; 2 ignored
  global_marker_map:  test result: ok. 2 passed; 0 failed; 1 ignored
  laser_metro_prepared: test result: ok. 2 passed; 0 failed
  laser_pose_led:     test result: ok. 3 passed; 0 failed
  mock_turntable:     test result: ok. 7 passed; 0 failed
  parallel_frames:    test result: ok. 1 passed; 0 failed
  turntable_table_markers: test result: ok. 10 passed; 0 failed
scancraft-slam:       test result: ok. 66 passed; 0 failed
doc-tests:            ok (0 tests)
```

Before the change, the same `mock_turntable` run was 4 passed / 3 failed (the three new
tests above); after, 7 passed.

## Left open

- Cross Lines + Color turntable: implemented (`dots.rs`) but not simulator-testable (no
  dots/laser stream in the mock); needs a live POP 4 check.
- Turntable passes that **locate in an existing model** (Continue / Same Position) with
  Feature/Color and no table markers: while locating, no predicted pose is trusted, and a
  region found during locating gets no object-frame anchor, so the crop stays on the old
  sensor-motion fallback for that pass. Anchoring after the lock needs the sensor pose at
  region-find time in the model frame, which the tracker does not expose.
- Colour poses in turntable mode lead only when strong (≥100 inliers). On weakly textured
  objects the geometric tracker carries the pass (as in the simulator tests); whether a
  weaker-but-consistent colour pose should be allowed to nudge ICP (e.g. gated against the
  velocity prediction) is left for a live-scanner decision.
- VCSEL/Hybrid depth goes through the same `TurntableFilter` crop; the mock only produces
  on-device depth, so those sources are covered by code path, not by a simulator test.
- The disc-axis fit needs the disc layer and ≥180° of rim; without a disc (object directly
  on a table) the centroid centre is kept, with the sweep-in band that implies for
  background points (acceptable per the brief: background stays in the result to be cleaned).
