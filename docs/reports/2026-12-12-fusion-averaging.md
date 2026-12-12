# Fusion that averages: fine relief through the surfel model (2026-12-12)

Branch `agent/j-20261212-132350-f818`, base `agent/fusion-avg` (`32287b7`). Pool job
`j-20261212-132350-f818`. The real Full-field + Marker scan stays private; the maintainer replays
it locally (see §6).

## 1. The problem

A handheld Full-field HD + Marker scan of a part with a 0.16 mm deep engraved logo showed the logo
much softer than a laser scan, although the plain mean of the very same frames at the same marker
poses (per 0.5 mm cell) had depth/noise 9.7. `SurfaceModel` turned that input into 1.7.

Cause (reproduced by `crates/scancraft-slam/tests/fine_relief_fusion.rs`): `insert_observed` first
joined an observation to the **nearest surfel in 3D within one voxel** (0.3 mm) and applied the
merge-along-normal rule only when that found nothing. Full-field points scatter by about 0.28 mm
along the normal per frame, about one voxel, so each observation joined the surfel *its own noise*
put it nearest to: observations were sorted by height into stacked surfels, and every surfel kept a
scatter of 0.1 mm however many frames it had seen (positive feedback: a higher surfel attracts the
higher observations).

## 2. The change (`crates/scancraft-slam/src/surface.rs`)

Only with `merge_along_normal_mm > 0` (the dense marker rules, `DenseMarkerFusion`); every other mode
(feature, laser, plain Full-field, VCSEL, Hybrid, imported) runs the exact code it ran before.

1. **Lateral-first association.** The nearest-in-3D rule no longer runs first. Candidates are the
   surfels facing the same way (normals within 60 degrees), at most the merge distance (2 mm) from the
   observation along the surfel's normal and at most one voxel across it. Among the candidates inside a
   height band (`MERGE_BAND_FRACTION` x 2 mm = 0.7 mm, or `MERGE_SLACK_MM` = 0.4 mm beyond the candidate
   nearest in height, so a displaced sheet is still one sheet) the **laterally nearest** wins, whatever
   its height. Candidates further off in height are other layers and are used only when nothing is in
   the band. The running mean then averages the frames of a column.
2. **A search that finds the column.** The probe along the normal used the *observed* normal, which is
   noisy (about 17 degrees with the measured 12 degrees per axis) and left the surface's column after two
   voxels, missed the surfel there and started a layer of its own (this also made a scanner held still
   grow the model without end). The probe now follows the normal of the nearest surfel found in the
   3 x 3 x 3 voxels around the observation (a second ring if those are empty) and goes out to the band
   first, to the merge distance only when nothing is inside it.
3. `merge()`, confidence, carving, output filter, views and `Info` (52 bytes, test unchanged) are
   untouched.

Cost: the insertion of one observation takes about 1.5 us instead of 0.96 us in the dense marker mode
(background fusion thread; `TIMING=1` in `fine_relief_fusion`); other modes unchanged (0.6 us).

## 3. Before / after: the synthetic fine-relief test

`fine_relief_fusion` (face with a 0.16 mm deep, 2.5 mm wide groove, 150 frames, 0.4 mm pixels,
0.2 mm pixel noise, per-frame pose error 0.2 mm along / 0.48 mm across, normal noise 12 degrees per
axis, real `SurfaceModel`, voxel 0.3 mm, merge 2 mm, min 3 observations). Mean of 4 seeds. "Median"
= median of the surfel heights per 0.5 mm cell, "mean" = their mean; depth/noise = groove depth over the
std of the flat cells. Plain mean = the same input points averaged per cell (what averaging reaches).

| case | before: median / mean | **after: median / mean** | plain mean |
| --- | --- | --- | --- |
| device noise only | 3.19 / 4.34 | **8.36 / 9.76** | 12.2 |
| + normal noise 12 deg | 2.05 / 2.73 | **7.88 / 9.38** | 12.3 |
| + frame offset 0.2 | 1.44 / 1.99 | **5.89 / 6.60** | 11.2 |
| **Full-field today (all measured noise)** | **1.38 / 1.80** | **6.32 / 6.61** | 10.6 |
| Full-field today, merge 0 (plain 3D merge, rule off) | 1.08 / 1.76 | 1.08 / 1.76 (unchanged) | 10.7 |
| Full-field today, voxel 0.5 | 0.97 / 1.05 | **6.96 / 7.06** | 10.9 |
| Full-field today, 40 frames | 1.51 / 1.87 | **3.34 / 3.78** | 5.7 |
| offset only (no pixel / normal noise) | 4.18 / 5.35 | **19.7 / 23.2** | 25.9 |
| laser-like (px 0.05, offset 0.05) | 33.1 / 37.6 | **37.4 / 42.6** | 45.4 |

The groove depth stays 0.153-0.160 mm in every case (truth 0.16). Required: Full-field today >= 5
(**6.3**), groove 0.15-0.16 (**0.156**), laser-like >= today (**33 -> 37**): met. The remaining gap to
the plain mean is the surfel model itself: one observation per voxel per frame (0.3 mm, the plain mean
uses every pixel) and the pose errors common to a frame, which a surfel that missed some frames does
not average out.

`fine_relief_keeps_depth_over_noise` (not ignored, 3 seeds) is the regression test: >= 5 for both
statistics, groove 0.14-0.175, laser-like >= 30. It fails on `32287b7` (1.4).
`fine_relief_through_the_fusion` (`--ignored`) prints the table above.

## 4. The other duties, measured (`tests/fusion_geometry.rs`, 60 frames, same noise, 3 seeds)

The synthetic scenes of `tools/eval/run.sh --quick` do **not** reach this code (the dense marker rules
exist only in tracker passes of Full-field + Marker; Merge, Reconstruct and Make Solid work on the
fused points): base `32287b7` and this branch give identical results, 2465 numbers compared,
`compare.py` prints "No compared number differs" (quick pass 529 s / 262 s, 14 scenes, 33 Plane Cut,
3 alignment scenes, 29 isolation passes). So the geometry was measured through the fusion itself:
distance of every output surfel from the exact surface (mean / p95 / mean within 1 mm of the edge /
share beyond 0.5 mm), merge rule off ("3D", the other modes), old rule, new rule.

| scene | 3D (rule off) | old along-normal rule (`32287b7`) | **new** |
| --- | --- | --- | --- |
| sharp edge 90 deg | 0.350 / 0.79 / 0.30 / 26 % | 0.228 / 0.66 / 0.26 / 12 % | **0.119 / 0.48 / 0.16 / 4.8 %** |
| shallow bend 30 deg | 0.304 / 0.66 / 0.28 / 18 % | 0.169 / 0.49 / 0.20 / 4.8 % | **0.067 / 0.20 / 0.09 / 0.6 %** |
| thin wall 0.8 mm, opposite normals | 0.245 / 0.54 / - / 7.6 % | 0.139 / 0.37 / - / 1.1 % | **0.040 / 0.12 / - / 0 %** |
| slot, floor 1.5 mm below the rim | 0.297 / 0.65 / - / 16 % | 0.198 / 0.57 / - / 7.1 % | **0.103 / 0.42 / - / 3.2 %** |

Edges and corners are not rounded more than before (the near-edge distance falls 0.26 -> 0.16 mm; the
rest is the pose error itself, a lateral 0.35 mm per frame that no fusion can undo), both sides of the
thin wall stay (1374 / 1422 surfels, none in between), the slot keeps its floor (230-588 surfels per
face as before in proportion) and its walls.

Holding still (same pose and sampling, only the pixel noise differs; `a_scanner_held_still_adds_almost_nothing`):
stored surfels after 20 / 100 / 300 frames: old **1831 / 2366 / 2813** (+19 % over frames 100-300),
new **1593 / 1612 / 1646** (+2 %, saturating). Carving: new unit test
`surface_placed_wrongly_is_still_carved_with_the_dense_rules` (a wrong sheet seen 3 times is carved by 3
views, the plane stays); the tracker-level carve tests of `scancraft-slam` pass unchanged.

Layers: same-facing sheets closer than the merge distance (2 mm) were one layer before (the old rule
merged them too, and more of them: lower/upper sheet of a 1.5 mm gap with 0.32 mm noise came out at
100.49 / 101.08 old, 100.31 / 101.28 new for a true 100.0 / 101.5) and still are, by design: frames of
one surface may be a millimetre off each other. Sheets beyond it stay apart and unbiased (new test
`noisy_frames_average_and_layers_beyond_the_merge_distance_stay_apart`, gaps 2.6 and 3.5 mm,
0.25 mm pixel scatter, 0.2 mm frame error: heights within 0.08 mm). Opposite normals (thin walls) are
never merged (normal agreement), covered by the old unit test and the new scene above.

## 5. Things I tried that did not help (removed)

- A neighbour **prior** for surfels born late (height from confirmed neighbours, weight up to 40
  observations): no change in the numbers; removed.
- **One vote per frame and surfel** (the pixels of a frame that fall into a surfel merge as their mean):
  no measurable gain (the input is already thinned to one point per voxel per frame); removed.
- A wider association radius (1.3-2 voxels across): fewer surfels, lower resolution, no noise gain.
- A fast hasher for the voxel table: no speed gain.
- The decisive steps were the lateral-first association (1.4 -> 3.3), the relative height slack for
  displaced sheets (-> 5.4) and the probe along the surfel's normal with the second ring (-> 6.3,
  and held-still stability).

## 6. Not done / open

- **Noise-aware weights** (distance, view angle): not implemented. The synthetic input has uniform
  noise, so a gain cannot be shown, and the angle dependence is unknown (the brief says Full-field noise
  is lower at oblique views). With noise growing like distance and distances within +-20 % over a scan
  the inverse-variance gain is a few percent of the variance (estimate, not measured). `Info` has no
  spare weight field now; adding one means a 4-byte increase and a pose-error-dominated model would not
  profit. Suggest measuring on the private recording before building it.
- **Pose refinement** (`DenseMarkerFusion::refine`) stays **off**. `Tracker` measurement
  `refinement_on_fine_relief` (`--ignored`, 120 frames, marker poses wrong by 0.2/0.35 mm and 0 / 0.1 /
  0.3 deg): depth/noise 6.3 off against 6.1-6.3 on at 0 deg, 5.4 / 5.9 at 0.1 deg, 5.8 / 5.8 at 0.3 deg
  (the 1 mm / 0.5 deg limit changed nothing; the differences of the 2 mm / 1 deg row are seed noise), the
  stored pose error is the same (mean 0.371 mm, worst 1.07 mm) with or without it: on a flat face with a 0.16 mm groove the alignment has
  nothing to hold on to, so this scene shows neither a gain nor harm. The earlier simulator finding (up to
  1.4 mm moved poses) is not contradicted; without a scene with real 3D structure and a truth this
  check cannot show it safe, so it is not turned on. The maintainer can replay the private scan with
  `FFM_*` knobs of `apps/scancraft/src/ff_vs_laser.rs` (refine on/off) now that the fusion no longer
  hides the pose-error gain.
- **Other modes keep the 3D-nearest rule.** ICP-placed Full-field (no marker rules), feature and
  VCSEL/Hybrid passes have the same height-sorting (the "merge 0" row: 1.08). The along-normal rule
  would likely help them too but changes their output (laser/feature replays, carving margins) and was
  out of the brief; worth its own measurement.
- The real scan was not replayed (private). Expected from the synthetic: depth/noise from about 1.7 to
  about 5-6.5 (the plain mean of the real frames is 9.7); real frames add noise sources the synthetic
  input lacks.
- **Layers 1-2 mm apart** (the brief's "back of a slot"): both sheets stay (slot floor, the 1.5 mm
  two-sheet case above), but sheets closer than the merge distance still pull each other by 0.2-0.3 mm
  at 0.32 mm pixel noise (old rule 0.4-0.5 mm). The merge distance is shared with the frame-offset
  tolerance, so tightening it needs the real recording to pick a value.
- Per-surfel noise of young surfels (born late in a gap) stays higher; a per-cell median over 2-3
  surfels is sensitive to them (median 6.3 against mean 6.6).

## 7. Verification

- `cargo test --release -p scancraft-slam`: lib 67 passed (1 ignored: the refinement measurement),
  `fine_relief_fusion` 1 passed (+1 ignored table), `fusion_geometry` 2 passed (+1 ignored table). The
  regression tests fail on `32287b7` (fine relief 1.4; edge rounding 0.22 mm; held-still growth).
- `scancraft-pipeline`: all pass. App (`-p scancraft`, `--skip discovery`): 601 passed, 0 failed, 24
  ignored when run alone; in the full-workspace run 5 app tests failed with the known load flake
  ("Capture ended: the scanner stopped sending frames") and passed when rerun alone (5 of 5).
- `cargo test --release --workspace --exclude scancraft-splat --no-fail-fast -- --skip discovery`:
  982 passed in the crates other than the app, 1 failed:
  `scancraft-driver recording::tests::a_full_queue_drops_records_instead_of_blocking` ("a 1 MB queue
  cannot take 16 MB at once": the recorder keeps up on this fast Linux sandbox and drops nothing). It
  fails the same way alone and the crate does not depend on `scancraft-slam`, so it is not this change.
  `scancraft-splat` could not be built here (the `train_splat` example's LTO build was killed by the
  sandbox's 13 GB memory limit), and it does not depend on the slam crate either.
- `tools/eval/run.sh --quick` base vs branch: no number differs (§4).

## 8. Review round (run 2)

The review's result.md did not reach this run (not in the message, the sandbox or on the remote), so
there were no findings to work from. Instead the diff was read again for correctness and cost. Found
and changed: only a leftover no-op (`let _ = layer`) in the two-sheet test helper. Noted, not changed:
a `Vec` is allocated per dense-mode insertion (about 1.5 us per observation in all, measured in §2,
background thread; a scratch buffer would need `&mut self` in the lookup for a gain below the noise of
the measurement), and the second probe ring (98 more voxel lookups) runs only for an observation with
no surfel around it, i.e. when new surface is created. Tests re-run: `fine_relief_fusion`,
`scancraft-slam`, `scancraft-pipeline` pass. If the review had findings, send its text again.
