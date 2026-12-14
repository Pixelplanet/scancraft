# Turntable tracking: re-review fixes (never cut part surface)

2026-12-14, branch `agent/j-20261214-142702-e979` on `agent/turntable-merge` (HEAD `19e2d42`).
Findings from the independent review of the merge (H1, M1–M5, L1, L2; L3 out of scope).
Each finding was reproduced with a test on the base branch before fixing.

## Per finding

### H1 + M4 — capture radius (held, fixed)

- `estimate_region` (`turntable.rs`, now `estimate_region_detailed`): when the disc rim
  fit succeeds, the radius is `max(extent x 1.15 + 10, fitted_disc_radius + 15)` instead of
  only the tight value. The fitted disc radius comes from `disc_circle_fit`
  (`disc_circle_center` kept as a wrapper returning the centre).
- Growth: `TurntableFilter::observe_growth` bins points just outside the current radius
  (probe band +80 mm) into 10 mm object-frame voxels. A voxel hit in one contiguous
  episode (gap > 3 frames resets the episode — a wall plane revisiting a voxel half a
  turn later must not extend the span) spanning >= 25 frames and >= 60 deg of turn
  confirms part surface and grows both the object-frame and sensor-frame radii to
  `voxel_max_radius + 5`. Thresholds were measured against the failure modes: a rotating
  wall plane dwells in a tangent voxel for up to ~40 deg of turn (one voxel spanning
  40 deg/40 frames at 1 deg/frame false-confirmed at a 40 deg threshold, radius
  99 -> 184 mm, tracking lost), and episode revisits after half a turn must not count.
  The turn accumulation canonicalises the step quaternion sign first (q and -q are the
  same rotation, but `to_axis_angle` reads w<0 as a ~360 deg turn — one such step
  inflated the accumulated turn by a full turn and falsely confirmed wall voxels).
  Growth runs only in the object-frame crop (no measured table-marker motion, no
  user-set radius).
- M4 floor: the detailed estimate carries the visible extent; the filter stores the
  pre-merge floor (`extent x radius_factor + auto_margin`) and `line_volume` never goes
  below it before adding its own margin. The Marker split zone reads
  `TurntableRegion.radius_mm` (`lib.rs` CarrierRegion), so it inherits disc+15/growth.
- Rim guard (found necessary by the blanked-stretch regression below): at disc+15 the
  crop admits a crescent of static disc-side/table points beyond the rim whenever the
  predicted pose is tilted (sway error, colour drift). `keeps` therefore rejects points
  beyond the fitted rim + 2 mm below 10 mm above the disc plane (20 mm while the
  prediction is uncertain: stale step, lost, unconfirmed, or just after a frame-index
  gap). Part surface beyond the rim (handle, spout, arm) stands higher than that over
  the disc edge. Inactive without a disc fit (preset regions, laser deferred path).

Tests (fail on base, pass after):
- `disc_fitted_radius_covers_the_disc_plus_margin`: base radius 56.0 mm (extent 40, disc
  100); after: >= fitted disc (~99.5) + 15 and < 140 (wall stays out); `line_volume`
  >= 108.
- `confirmed_part_surface_grows_the_radius_but_static_points_do_not`: base stays 50;
  after: grows to 85 (part at 80 + margin), not to the static wall plane at 120.
- `a_feature_hidden_at_the_start_is_kept_when_it_turns_into_view` (rendered depth, tab
  reaching 85 mm hidden behind the body in the pooling frames): base fuses 0 tab points
  beyond 62 mm; after: radius grows 75 -> 95 mm as the tab turns in, > 200 tab points
  fused, 0 lost frames.

### M1 — depth mask decision (held, fixed)

`object_volume()` returns `None` when measured table-marker motion is present, so the
depth image uses the same decision as `keeps` (no object-frame mask while `motion` is
measured; the depth passes as it did before the Feature/Color merge).

Test `measured_motion_also_disables_the_object_frame_depth_mask`: base masked the depth
to zero under a shifted object volume despite motion; after: volume None, depth unchanged.

### M2 — long-loss crop (held, fixed)

- `Tracker::has_unconfirmed()` (slam) exposes the re-location state;
  `DepthSource::set_tracker_unconfirmed` carries it (pipeline `lib.rs`, both call sites).
- The crop follows the re-located pose while unconfirmed (never dead reckoning across
  it), widened by `UNCONFIRMED_WIDEN_MM` (30 mm), so the confirming frame — the one that
  may fuse — is always cropped.
- The crop is now **never dropped**, however long the loss. The previous past-30-frames
  skip fed the tracker the whole scene, whose desk/wall surfels dominate the source
  sample: every acceptance gate (inlier ratio over the source, re-location seeds matched
  by source centroid) then becomes unreachable, so re-location after >30 lost frames
  could never succeed (measured: recovery frames stuck at ratio ~0.3, conflict ~0.3).
  Instead the widening is staged (`widened`): grows 10 mm/lost frame to +60 early
  (completeness for the guess alignment), then tightens to +30 at >=30 lost (purity for
  re-location; dead-reckoning drift in turntable capture is bounded by the sway
  amplitude, so the object stays largely inside).
- While the prediction is uncertain (stale step, lost, unconfirmed, or the frame follows
  a frame-index gap), the effective plane margin rises by 10 mm (`widened`): a tilted
  predicted plane otherwise admits ~1000 disc-top surfels into the source and costs the
  recovery alignment its inlier ratio (measured at the blanked-stretch return frame:
  ratio 0.394 vs the 0.4 gate, source 4814 vs 3344 with the bump; accepted at 0.467).
- Backstop for direct acceptance after a long loss (no re-location intermediate):
  `DepthSource::crop_skipped_now()`; the pipeline discards a keyframe stored from a
  crop-skipped frame (`Tracker::discard_from`). With the never-skip crop this is
  currently dormant (kept as the guard if a skip is ever reintroduced).

Tests:
- `unconfirmed_relocation_crops_at_the_relocated_pose` (filter): base dead-reckoned to
  ~6 deg and skipped the crop at 40 lost frames; after: crop at the re-located 70 deg,
  widened +30, far static point still cropped. (Uses the new trait method; does not
  compile on the base branch.)
- `lost_frames_widen_and_dead_reckon_never_skip_the_crop` (updated existing test: the
  past-30 skip assertion is replaced by the never-skip/staged-widening behaviour above).
- `a_relocation_is_exposed_as_unconfirmed_until_confirmed` (slam): forced re-location
  against keyframes is exposed, predicted pose is the re-located pose, cleared by the
  confirming frame. (New API; does not compile on base.)
- Simulator `feature_tracking_recovers_from_a_lost_stretch_with_depth_present` (L1
  below) and the existing `feature_tracking_recovers_from_a_blanked_stretch` (passes
  again: 0 lost, final 0.22 deg / 0.92 mm; transient 8.71 deg / 44.93 mm inside its
  existing 10 deg / 45 mm recovery bounds — the base transient was 7.46 / 38.91, the
  margin bump trades a little transient accuracy for the acceptance).

### M3 — colour hand-over (held, fixed)

- `turntable_colour_gate(..., allow_first_step)`: the 2.5 deg allowance applies only when
  the estimator arms it — from construction/`restart()` until the tracker accepts a step
  (`observe` Tracking/Slow clears it) — not whenever the prediction is still.
- Strong (fixed) colour poses in turntable mode pass the visibility check before
  fusion: `Tracker::set_fixed_conflict_gate` (set per frame by the pipeline when a
  turntable volume is in force) refuses fusion (follows the pose, stores nothing, does
  not carve) when the conflict exceeds `max_visibility_conflict`. Handheld frames have
  no volume, gate off, behaviour unchanged.

Tests:
- `a_still_prediction_without_first_step_does_not_admit_an_axial_slide` (colour gate;
  new signature, does not compile on base).
- `fixed_pose_behind_a_visibility_conflict_is_not_fused_when_the_gate_is_on` (slam):
  gated: followed, no keyframe; ungated control: stored. (New API; does not compile on
  base.)

### M5 — dots dead reckoning (held, fixed)

`DeadReckonedPose` (turntable.rs) now backs both `TurntableFilter` and `DotsDepth`:
last-step learning while tracking (only sane one-frame steps are learned — a step
spanning a gap/loss would otherwise be dead-reckoned per lost frame), dead reckoning
while lost, re-located pose while unconfirmed, clear on locating.
`DotsDepth::turntable_object_volume` uses the reckoned pose with the same staged
widening as the filter (never dropped).

Test `dot_crop_dead_reckons_while_the_inner_tracker_is_lost`: base crop pose frozen at
4 deg; after: 6/8/10 deg for lost frames 1/2/3.

### L1 — simulator lost path + hidden feature (held, fixed)

- `feature_tracking_recovers_from_a_lost_stretch_with_depth_present`
  (`tests/mock_turntable.rs`): for 36 frames the depth image is a flat plane at 400 mm
  (dense, in-window, inside the crop, unalignable: the tracker reports Lost and
  `lost_frames` passes 30), fixed scanner at 0.5 deg/frame (dead reckoning is then the
  exact turntable rotation and re-location seeds land in the correct flute basin — the
  vase flutes repeat every 60 deg, and at 2 deg/frame a seed >30 deg out locks a period
  off, measured 120 deg error). Recovery re-locates immediately on the first real frame
  (max lost 36), settles to 0.21 deg / 1.05 mm (usual limits), and the fused model
  snapshot 8 tracked frames after recovery contains 0 static-table points (fused and
  registration model). The snapshot timing matters: later keyframes carve a polluted
  model clean again, so an end-of-pass check would miss an uncropped confirming frame
  (the first version of this test asserted at pass end and passed on the base branch).
  An earlier construction with per-pixel noise depth never reached the tracker (the
  edge filter empties such clouds before registration), and a mirrored image aligns
  too well locally to be refused — the flat plane is the construction that reaches the
  alignment gates.
- Hidden-feature coverage: `a_feature_hidden_at_the_start_is_kept_when_it_turns_into_view`
  above, plus the growth unit test. A full mock-scene mug/handle object was not added;
  the rendered-depth tab test exercises the same path (pooling frames, estimate,
  growth, fusion) at the pipeline level.

### L2 — disc layer (held, fixed)

In `estimate_region_detailed` step 3 the layer is raised only when it lies within 40 mm
of the table plane (`top <= 40`) AND `disc_circle_fit` succeeds on its rim; the fit's
centre/radius then drive step 4 (no second fit). If either gate fails the plane stays on
the table (keep-more: the disc then counts toward the extent).

Test `a_part_shoulder_must_not_become_the_disc_layer`: column+shoulder at 50 mm (base
raises the plane to the shoulder, offset 50.0, column cut) and a quarter-disc layer at
30 mm whose rim fit fails (base raises, offset ~30); after: plane stays on the table in
both, column body kept.

## Verification

`cargo test --release -p scancraft-pipeline -p scancraft-driver -p scancraft-slam -p scancraft-color`
(no test named `discovery` ran):

```
scancraft-color:      test result: ok. 9 passed; 0 failed
scancraft-driver:     test result: ok. 62 passed; 0 failed (+1 doc-test)
scancraft-pipeline:   test result: ok. 53 passed; 0 failed; 2 ignored
  global_marker_map:   2 passed; 0 failed; 1 ignored
  laser_metro_prepared: 2 passed; 0 failed
  laser_pose_led:      3 passed; 0 failed
  mock_turntable:     13 passed; 0 failed
  parallel_frames:     1 passed; 0 failed
  turntable_table_markers: 10 passed; 0 failed
scancraft-slam:       test result: ok. 68 passed; 0 failed
```

The new lost-stretch simulator test also fails on the base branch as
written (never recovers: snapshot `None`, lost frames 90), verified in a
scratch worktree at `19e2d42` with only the test file copied over.

Base-branch failures recorded before the fix: the six base-compilable tests
(disc radius 56.0, shoulder offset 50.0, growth stuck at 50, motion depth mask,
handle 0 points, dots crop frozen at 4 deg) all failed on `19e2d42` as written;
the new-API tests (unconfirmed filter/slam, colour gate signature, fixed-conflict
gate) do not compile on the base branch. No existing pose-error or lost-frame limits
were relaxed; handheld behaviour is unchanged (no volume -> no colour gate, no fixed
gate, no growth). One existing unit test's expectation changed with the behaviour it
pinned (`lost_frames_widen_then_skip...`, now never-skip; see M2).

## Left open

- Growth and the rim guard run only in the object-frame crop (Feature/Color, no
  measured table-marker motion) plus the guard in the sensor-motion branch; marker
  passes rely on the disc+15 initial radius and the laser floor for a part feature
  beyond disc+15. The rim guard cuts a flat flange overhanging the rim within 10 mm
  (20 mm while uncertain) of the disc top — the measured trade for keeping the static
  crescent out of recovery alignments. A static coaxial housing ring is
  indistinguishable from part surface by the growth rule (both sweep through object
  voxels as discrete points); growth could extend to it — its points are rotationally
  symmetric (no "no turn" pull) and background is acceptable per the owner decision,
  but it is worth a live check.
- The fixed-conflict gate is on only while a turntable volume is in force at
  registration (anchored, not locating). Strong colour poses handed over while
  locating/pending use the tracker's existing locating gates.
- Deferred (depth-timing) frames fused later from pending crops taken during a long
  loss are not covered by the pipeline backstop (their crop already happened, widened
  and rim-guarded at their own frame); marker fixed poses make a 30-frame loss in that
  path unlikely.
- L3 (user-region anchoring, mask cost) unchanged, as scoped. `with_region` regions
  get no growth and no rim guard (no disc fit), only the sensor-motion/object crops
  they had.
- Cross Lines + Color dead reckoning is unit-tested (`DotsDepth` with a frozen
  predicted pose); the mock cannot emit a dots stream, so it still needs a live POP 4
  check. Growth thresholds (40 deg of turn was tried first and false-confirmed the
  wall; 60 deg/25 frames since) and the rim-guard heights were measured on the
  simulator's wall/disc geometry; a live check with a real handle/spout part and a
  held scanner is still worthwhile.

## Review (run 2: the 2026-12-14 re-review, findings 1-10)

The re-review's base (`19e2d42..571dbe3`) was checked finding by finding; each
fix below has a test that failed on the base as written (recorded per finding)
and passes now. No test limits were relaxed.

1. **HIGH, radius floor (held).** The sensor-frame region now keeps the
   pre-merge floor (`1.5*extent + 25`) at disc-fitted extents too, so the
   Marker split zone and Marker-pass crop are no smaller than at `0944380`
   (extent 90/disc 100: 115 -> 160 mm). The object-frame Feature/Color crop
   keeps the tight disc radius instead: at the floored radius the wall enters
   the crop and both simulator recoveries fail (measured, then split). Test
   `sensor_region_keeps_the_pre_merge_floor_for_large_extents` (base: 114.5 mm).
2. **MEDIUM, shelf-fed growth (held).** Growth voxels carry their
   (radius, height) ring's single-frame azimuthal coverage; a voxel whose ring
   filled >= 150 deg in any frame (a static surface of revolution — a shelf
   fed growth to 145 mm in the scratch measurement, 144.99 mm in ours) never
   confirms. Test `a_static_shelf_does_not_grow_the_radius`.
3. **MEDIUM, frame-index gap flag (held).** The delivery-gap flag now reads
   timestamp spacing (> 1.5x the running frame period), not frame indices,
   which count driver packets (dropped duplicates jump the index at normal
   spacing). Test `delivery_gap_is_read_from_timestamps_not_frame_indices`.
4. **MEDIUM, long-loss crop with a moving scanner (held in the unit sense).**
   Late widening now grows with the reckoned per-frame step past 30 lost
   frames (30 mm + 0.15 x step x frames past 30, capped +120; the factor was
   measured down from 0.5, which admitted the wall). Unit test
   `late_loss_widening_grows_with_the_reckoned_step` (base: +30 mm at 40 lost
   frames of 40 mm steps). End to end, a constant-orbit scanner (~0.3 deg/frame)
   with a 36-frame flat-plane loss now recovers (`..._with_a_moving_scanner`,
   settled 0.04 deg / 0.28 mm); a reversing sine sway over the same blank does
   not re-locate even gently — that is the re-location seed basin, not the
   crop, and is left open below.
5. **MEDIUM, rim guard cuts low overhang (held, with a measured refinement).**
   The guard is 20 mm on uncertain frames and 10 mm on certain frames, but
   growth-confirmed voxels are exempt on certain frames, so a confirmed flange
   is never cut and the backfill (item 8) restores its early surface; the
   depth mask carries the same guard and exemption, and guarded points are
   excluded from growth. A purely uncertain-only guard was tried first and
   failed the colour simulator pass (colour poses drift without looking
   stale: 333 static-table points fused), hence the certain-frame guard with
   the exemption. Tests `rim_guard_exempts_confirmed_part_surface` (base: cut
   on every frame), `depth_mask_carries_the_rim_guard`.
6. **MEDIUM, blanked transient margin (held; mitigation partial).** The first
   frame back after >= 15 fed lost frames in turntable capture now tracks but
   does not fuse (its keyframe is discarded; the accepted pose stands).
   Extending the discard to gap/unconfirmed frames was tried and measured to
   strand the tracker (the discarded keyframe is the bridge it converges
   along), so it stays scoped to long fed losses. The blanked-stretch
   transient is unchanged at 8.71 deg / 44.93 mm inside its existing 10/45
   bounds — the margin bump that costs it is also what makes the return
   alignment accept (removing it for stale/gap frames breaks that recovery,
   measured), so the spent margin is reported, not hidden.
7. **LOW, step learned across a loss (held).** A step is learned only when the
   previous fed frame was clean tracking, so a multi-frame recovery step is
   marked stale instead of becoming the one-frame velocity (up to 6x too
   large). Test `a_step_spanning_a_lost_spell_is_not_learned`.
8. **LOW, pre-confirmation surface lost (held).** Probe-band points are held
   (last 120 frames, object frame) and backfilled into the confirming frame
   at the grown radius, so the first ~60 deg of a feature's visibility is
   fused retroactively. Test `growth_backfills_points_seen_before_confirmation`.
9. **LOW, dead code and test hygiene (held).** `disc_circle_center` removed
   (its test now uses `disc_circle_fit`, centre and radius); the lost-stretch
   doc comment corrected (flat plane, not hash noise); the snapshot waits on
   a stable fused count instead of a fixed 300 ms sleep.
10. **LOW, fixed-pose gate scope and dead backstop (held).** The visibility
    gate now applies to colour fixed poses in turntable capture, and to
    marker fixed poses only with measured table-marker motion
    (`PoseEstimator::is_colour`, `DepthSource::fixed_conflict_gate_enabled`);
    marker poses in fixed-scanner turntable passes are no longer refused for
    disagreeing with the crop guess. The always-false `crop_skipped_now`
    backstop is removed (trait, filter, dots clone); the pipeline's long-loss
    gate (item 6) replaces it. Tests
    `fixed_conflict_gate_follows_measured_motion` plus the existing slam gate
    test.

Verification (run 2): `cargo test --release -p scancraft-pipeline
-p scancraft-driver -p scancraft-slam -p scancraft-color` — all suites pass
(color 9, driver 62 + 1 doc, pipeline 62 lib + 2/2/3/14/1/10 integration,
slam 68), no compiler warnings. The six new run-2 unit tests failed on the
base as written (floor 114.5 mm, shelf growth to 145.0 mm, gap flag from the
index jump, +30 mm late widening, flange cut, recovery step learned); the
new-API tests (timestamp-gap feeding is behavioural and base-compilable; the
depth-mask guard and the gate flags are new signatures) — the depth-mask test
compares against the old unguarded mask, which keeps the crescent pixel.

Left open from run 2: re-location after a long loss under a reversing sway
(item 4 — seeds land outside the flute basin; the crop is not the binding
constraint there); growth still does not run with measured table-marker
motion (the floored initial radius covers Marker passes, item 1); the
certain-frame rim guard still cuts an overhanging flange's surface until its
voxel confirms (~60 deg of turn, backfilled after), so a flange seen only
briefly at the rim can still lose its lowest slice on certain frames.
