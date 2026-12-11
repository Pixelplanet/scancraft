# Full-field HD + Marker: timing and fusion of marker-placed depth (2026-12-11)

Branch `agent/ff-marker` (base `agent/integ-1210`, `24b9dd6`). No scanner; measured offline on two
private recordings of the same scene that the user made on 2026-12-11 with a POP 4 over USB
(firmware v5.3.99, ScanCraft 0.3.0): a Full-field HD + Marker pass (object General, 806 frames)
and a Cross Lines + Marker pass of two sessions, the reference surface (laser scans of this
scanner measure about 0.1 mm). The recordings are not in the repository and not published.

## 1. The report

"I just did a scan with Marker tracking and mode Full-field HD and the quality is very bad." The
fused Full-field cloud was a band 3-4 mm thick on a cylinder and about 8 mm on a rounded-square
part, with loose sheets 9-30 mm above the surface; the laser pass of the same scene is one thin
layer.

## 2. Causes (measured by replay against the laser surface)

1. **Timing.** Each depth image belongs to an instant about 16 ms after the IR pair whose marker
   pose places it. Marker poses are used as they are (`HintKind::Fixed`, no ICP), so the lag goes
   straight into the model and grows with the scanner's speed. Raw frames placed at IR time:
   median 0.468 mm from the laser surface; at IR + 16 ms: 0.341 mm (one clear minimum; -20 ms
   gives 0.765 mm, +30 ms 0.419 mm). This was the cause that survived an attempt to refute it.
2. **Fusion.** Dense depth kept every 0.5 mm voxel any frame touched: frames whose poses differ by
   a few tenths of a millimetre stayed separate layers (std 0.34-0.37 mm in 1 mm patches), stray
   depth stayed, and carving needed 3 mm + 0.5 % of the depth.
3. **Motion blur** inside a frame (spread against the laser 0.38 mm below 25 mm/s, 0.78 mm above
   200 mm/s). Software can only keep the worst frames out.
4. A fixed marker pose was never checked against the model (visibility conflicts up to 0.25 were
   fused).
5. The second packet of each pair (same IR, new depth) is dropped as `no_geometry`.

Marker pose precision (fit RMS 0.10 mm median) is not a significant cause.

## 3. What changed

Only Full-field HD with Marker or Global Marker tracking
(`scancraft_pipeline::marker_depth_defaults`); laser lines (pose-led already), Feature and Color
tracking, VCSEL and Hybrid are unchanged.

- **Depth timing** (`crates/scancraft-pipeline/src/depth_timing.rs`, `DepthTiming::pop4_usb`, USB
  only: Wi-Fi was not measured). A frame with a fixed marker pose reports its pose and state at
  once, but its depth waits for the next marker pose and is then fused at the pose interpolated
  to IR + 16 ms (linear translation, spherical rotation; extrapolated from the last motion when
  no next pose comes within 400 ms, and at the end of a pass: `PassPipeline::flush_deferred`,
  called by the scan worker and the replay before `finish`). The fused surface lags one frame
  interval (about 160 ms).
- **Speed gates.** Speed from the marker poses: above 200 mm/s a frame is followed but not fused;
  above 80 mm/s the state says `Slow` (the viewport's "Slow down"). On this recording 93 of 403
  tracked frames are now `Slow`.
- **Fusion rules** (`scancraft_slam::DenseMarkerFusion`, `Tracker::use_dense_marker_fusion`,
  also set by `project::tracker_config` so a rebuilt or replayed pass gets them):
  - observations merge into a surfel up to 2 mm *along its normal* (and one voxel across), so
    the frames of one surface average into one layer
    (`SurfaceFilter::merge_along_normal_mm`); the two sides of a thin wall stay apart (normals
    must agree within 60 degrees);
  - a surfel is output once 3 observations merged into it *and* it has neighbourhood support
    (`SurfaceFilter::min_observations`), so stray patches one or two frames saw are not kept;
  - every frame is fused (not only keyframes), as for pose-led laser frames;
  - carve margin 1 mm + 0.3 % of the depth (was 3 mm + 0.5 %);
  - a frame whose fixed pose sees through more than 12 % of the model (visibility conflict) is
    followed but not fused.
  - A tracker whose model was fused without these rules (a pass from before them, continued)
    keeps its plain fusion: the observation minimum would hide surface fused one keyframe at a
    time.
- **Optional, off by default:** a short point-to-plane refinement of the marker pose against the
  model (`DenseMarkerFusion::refine`, kept only within 2 mm / 1 degree and when it lowers the RMS
  to 90 %). It is the best setting on this recording (table below) but it is off: with a version
  that had it on, the simulator test of a continued Marker pass placed poses up to 1.4 mm off the
  truth where the marker poses were within 0.25 mm, and on a marker turntable (scanner still,
  background static) the alignment would be pulled by the background.
- **Not adopted:** fusing the repeat-IR packets at their own time + 19 ms
  (`DepthTiming::repeat_offset_ms`, kept as a setting, `None` by default). It made every number
  worse (table, step 4).
- Measurement harness: `apps/scancraft/src/ff_vs_laser.rs` (an ignored test, all paths from the
  environment, writes nothing into the repository) on top of `replay::replay_pass_tuned`; the
  metrics script stays with the private data.

## 4. Numbers

Every step replayed with the same code through the app's replay; the Full-field cloud placed on
the laser surface with one fixed transform (fitted once on the baseline). "10 mm": fused points
with a laser point within 10 mm. "Under": points whose nearest laser point lies within 1 mm across
the laser normal (the laser covers that spot), which leaves out the many places the laser pass did
not see. Thickness: spread along the normal in 1 mm-radius patches, table / object. Frames: the
stored frames' own points at the pose they were fused with. Completeness: laser points with a
fused Full-field point within 1 mm.

| Step | Fused points | 10 mm median | 10 mm p90 | within 0.5 mm % | under median | under p90 | under > 3 mm % | std | p5-p95 | frames median | frames p90 | completeness % |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0 baseline (0.3.0) | 1 087 300 | 0.915 | 3.04 | 30.9 | 0.755 | 2.13 | 3.76 | 0.365 / 0.335 | 1.06 / 0.96 | 0.485 | 1.66 | 85.3 |
| 1 timing only | 933 957 | 0.654 | 2.67 | 41.1 | 0.509 | 1.60 | 1.69 | 0.353 / 0.327 | 1.03 / 0.94 | 0.337 | 1.22 | 87.5 |
| (fusion rules, no timing) | 373 553 | 0.592 | 2.48 | 44.7 | 0.459 | 1.52 | 1.48 | 0.325 / 0.271 | 0.91 / 0.75 | 0.443 | 1.55 | 82.1 |
| 2 timing + fusion rules | 329 258 | 0.336 | 2.20 | 61.6 | 0.245 | 0.94 | 0.70 | 0.264 / 0.210 | 0.73 / 0.58 | 0.323 | 1.13 | 85.2 |
| **3 + speed / conflict gates (app default)** | **319 783** | **0.324** | **2.13** | **62.9** | **0.238** | **0.86** | **0.61** | **0.256 / 0.208** | **0.71 / 0.58** | **0.319** | **1.11** | **85.1** |
| 3b + pose refinement (option, off) | 288 536 | 0.271 | 2.12 | 69.2 | 0.204 | 0.65 | 0.55 | 0.182 / 0.160 | 0.51 / 0.44 | 0.256 | 0.95 | 85.2 |
| 4 + repeat-IR packets (not adopted) | 459 168 | 0.610 | 2.57 | 44.5 | 0.443 | 1.78 | 1.62 | 0.325 / 0.280 | 0.91 / 0.77 | 0.392 | 1.46 | 85.8 |

Against the targets set for this fix (app default, step 3):

| Target | Before | After | Met |
| --- | --- | --- | --- |
| median within 10 mm <= 0.45 mm | 0.915 | 0.324 | yes |
| p90 within 10 mm <= 1.2 mm | 3.04 | 2.13 | no: points beside the laser pass's coverage; where the laser covers, p90 0.86 |
| within 0.5 mm >= 55 % | 30.9 % | 62.9 % | yes |
| patch p5-p95 <= 0.5 mm | 1.06 / 0.96 | 0.71 / 0.58 | no (0.51 / 0.44 with the refinement) |
| patch std <= 0.18 mm | 0.365 / 0.335 | 0.256 / 0.208 | no (0.182 / 0.160 with the refinement) |
| < 1 % more than 3 mm off where the laser covers | 3.76 % | 0.61 % | yes |
| raw frames median <= 0.35 mm, p90 <= 1.35 mm | 0.485 / 1.66 | 0.319 / 1.11 | yes |
| completeness drop <= 5 points | 85.3 % | 85.1 % | yes |

The cross-sections show one layer where there were 3-8 mm bands, and the loose sheets are gone;
a few isolated points 9-13 mm off remain. Sweeps that did not help enough to change the defaults
(app default otherwise): fusion only below 100 mm/s (std 0.244 / 0.194), merge 3 mm (0.240 /
0.201), 4 observations (0.255 / 0.199, completeness 83.6 %). The rest of the layering is the
frame-to-frame pose noise of the marker poses plus motion blur; only the pose refinement removes
more of it.

## 5. Unchanged

- The laser pass of the same scene replays exactly as before: 2807 rows, every pose and state
  identical, 101 865 fused points with identical coordinates.
- `usb-pop4-v1`, replayed with this branch and with the base commit: VCSEL + Feature (20 frames,
  0.0084 mm from live, 3 110 fused points) and Single Line + Marker (117 frames, 1.555 mm from
  live, 3 states, 2 044 fused points) give identical numbers on both; Cross Lines + Marker differs
  from its live run (1 state, 0.17 mm) identically on both, so `usb_recordings_replay_to_the_live_poses`
  fails on the base commit as well (the recordings predate later laser-plane changes). A
  Full-field + Marker pass of 2026-12-11 that never saw markers replays to 0 fused points, as live.
- Feature tracking and laser lines take none of the new code paths (`marker_depth_defaults`
  returns nothing for them; tests in `depth_timing.rs` and `project.rs`).

## 6. Open

- The 16 ms offset was measured over USB only; Wi-Fi gets the fusion rules but no timing until
  it is measured.
- Pose refinement: make it safe for a scanner standing in front of a marker turntable (static
  background) and for continued passes, then measure it again; it would meet the layering
  targets on this recording.
- A static test with the scanner: depth coverage and plane RMS with the fill LED at 0 and 34 in
  Full-field + Marker (coverage was 7 % of the pixels on this scan).
- A handheld rescan of the scene with the new build, slower than 80 mm/s, to confirm on screen.

## 7. Review fixes

- **Speed gates count turning.** Slow (80 mm/s) and the fusion limit (200 mm/s) used only the
  speed of the scanner's origin, so a wrist turn (40 deg/s sweeps a surface 300 mm away at about
  210 mm/s while the origin moves little) was fused. The speed is now the surface's: the median
  displacement of up to 64 of the frame's own points between the two marker poses
  (`depth_timing::surface_speed`; the origin's speed when a frame has no points). Replay of the
  same recording, app defaults, before -> after: Slow rows 93 -> 122, stored frames 381 -> 372,
  fused points 319 783 -> 321 220, median within 10 mm 0.324 -> 0.322 mm, within 0.5 mm
  62.9 -> 63.0 %, where the laser covers median 0.238 -> 0.236 mm / p90 0.862 -> 0.857 mm,
  patch std table / object 0.256 / 0.208 -> 0.248 / 0.211 mm, p5-p95 0.71 / 0.58 -> 0.69 / 0.59,
  stored frames' own points median 0.319 -> 0.316 mm / p90 1.106 -> 1.096 mm, completeness
  85.1 -> 85.1 %. A small gain: few frames of this recording turn fast without also sliding fast.
  The laser pass replays as before (2807 rows, states identical to live, 101 865 points).
- **Passes from before the rules keep their fusion.** The pass flag `dense_marker_fusion`
  (`PassMeta`, saved as an optional pass field) is set for new Full-field + Marker / Global Marker
  passes; `project::tracker_config` applies the rules only to passes that have it. A pass saved
  by 0.3.0 is rebuilt, and continued, with the plain fusion it was captured with (before, the
  rebuild applied the rules to it, so the continue guard never kept the old fusion).
- **Pause.** A frame still waiting for its marker pose is fused at the first frame after Pause
  (placed by the motion before it), so it is a frame the user can see and discard while paused
  instead of one fused into the model after frames were discarded.
- **Capture record.** The keyframe a waiting frame becomes is written on that frame's own row of
  `tracking.csv` and of the replay rows (`PassPipeline::take_deferred_keyframes`,
  `capture::put_late_keyframes`); the waiting frame's own status names none. The points fused at
  the end of a pass (and at a pause) are added to `fused_points` and to the session's last row,
  live and in the replay alike.
