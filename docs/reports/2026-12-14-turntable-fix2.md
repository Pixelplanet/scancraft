# Turntable tracking: re-review fixes (never cut part surface)

2026-12-14, branch `agent/j-20261214-142702-e979` on `agent/turntable-merge` (HEAD `19e2d42`).
Findings from the independent review of the merge (H1, M1–M5, L1, L2; L3 out of scope).
The first sections describe the historical fixes. Fix round 3 below records verification against the actual round-2 head and supersedes its crop and fusion behaviour.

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
- The crop-skip backstop from this iteration was dormant and removed in
  round 2. Round 3 registers recovery crops for tracking only.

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
5. **MEDIUM, rim guard cuts low overhang (partial at round 2).** The shipped
   guard was 20 mm on uncertain frames and disabled on certain frames
   (`rim_guard_only_cuts_on_uncertain_frames`). The depth mask carried the
   same guard (`depth_mask_carries_the_rim_guard`). No certain-frame guard
   or growth-voxel exemption shipped. The uncertain-only guard left 333
   static points in the colour simulator, and it could cut part surface on
   recovery frames that still fused. Both defects are addressed below.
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
10. **LOW, fixed-pose gate and dead backstop (partial at round 2).** The
    gate applied to colour fixed poses when an object-frame volume was in
    force. The attempted Marker branch could never fire because measured
    table motion disables that volume. The dormant crop-skip backstop was
    removed and the long-loss discard took its place.

The independent run against `1a7de42` disproved the earlier claim that the
round-2 suite was green. The checked-in colour simulator failed deterministically
at 333 of 54,889 static points. The verification below gives results for the
corrected branch.

Left open from run 2: re-location after a long loss under a reversing sway
(seed basin), growth with measured table-marker motion, and the low crop on
recovery frames still eligible for fusion. The last of these is addressed below.

## Fix round 3

Base `1a7de42`, branch `agent/j-20261214-175426-2b2a`. Source references
below are relative to `crates/scancraft-pipeline` unless noted.

1. **High 1 held.** `color_tracking_carries_a_symmetric_textured_object`
   counted 333 of 54,889 points as static on the base. It now counts
   103 of 46,668 (0.22%), within the same 0.5% limit. Re-fitting the supporting table plane alone left the
   count at 333. The crop now reobserves the platter top and validates
   its rim against the initial disc fit in the current sensor frame
   (`src/turntable.rs:1000`). It removes only samples close to that
   observed top and within the fitted footprint (1.5 mm fit tolerance)
   from the regular and split-fusion point clouds. Applying that extra
   filter to feature depth as well changed the colour correspondences and
   failed the same simulator, so depth retains its volume mask. Insufficient
   fit evidence leaves the ordinary crop in force.
2. **High 2 held.** In
   `feature_tracking_recovers_from_a_blanked_stretch` the base fused frame
   69 at 8.71° / 44.93 mm. The same test now checks all fused frames
   against 2.5° / 8 mm and requires fusion to resume at frame 70
   (`tests/mock_turntable.rs:99`). The gap frame goes through
   `register_track_only` so it updates the pose without creating a
   keyframe, adding surface, or carving (`src/lib.rs:946`,
   `src/lib.rs:1025`). The existing tracked-pose bounds remain in force.
   `delivery_gap_is_read_from_timestamps_not_frame_indices` passes
   before and after. The return frame still tracks at 8.71° / 44.93 mm,
   with zero lost frames and a final error of 0.25° / 0.91 mm.
3. **Medium 3 held.** The 100°, 120° and 140° static shelf arcs each grew
   the 50 mm radius to 135 mm on the base. All three now leave it at 50 mm
   in `partial_static_shelf_arcs_do_not_grow_the_radius`. The growth
   veto accumulates occupied 5° sectors for each object-frame radius/height
   ring and measures its span across frames (`src/turntable.rs:862`).
   `a_static_shelf_does_not_grow_the_radius` and
   `a_feature_hidden_at_the_start_is_kept_when_it_turns_into_view` still
   pass in the base and final runs.
4. **Medium 4 held.** `the_first_fused_frame_keeps_a_low_foot_overhanging_the_disc`
   gave zero foot points on the base and now fuses more than 20. The +10 mm
   recovery plane margin and 20 mm rim guard now share the track-only
   predicate for gap, lost and unconfirmed object-frame crops. A stale
   step at startup alone does not trigger either cut
   (`src/turntable.rs:527`, `src/turntable.rs:692`). The two
   existing guard tests `rim_guard_only_cuts_on_uncertain_frames` and
   `depth_mask_carries_the_rim_guard` pass before and after.
5. **Low 5 held.** On the base, measured Marker motion set the gate
   flag and simultaneously disabled the volume that the pipeline
   required. The unreachable branch and its flag are removed. The check
   at `src/lib.rs:1023` retains the colour gate. Marker fixed-pose behaviour
   stays as before, and
   `a_full_turn_is_tracked_and_fused_with_markers_on_the_turntable` passes
   before and after.
6. **Low 6 held.** The base trace shows frame 67 entering with 36 lost
   frames, reporting `Slow`, then discarding keyframe 14 in the
   fixed-scanner run and keyframe 8 in the moving-scanner run. Recovery now follows that pose or
   confirms re-location through the track-only API and never creates that
   keyframe. The next eligible frame can fuse. Removed the uncalled
   `delivery_gap_now` method. Both
   `feature_tracking_recovers_from_a_lost_stretch_with_depth_present`
   and `feature_tracking_recovers_from_a_lost_stretch_with_a_moving_scanner`
   pass before and after.
7. **Low 7 held.** The base backfilled a probe seen only on a delivery-gap
   frame. `growth_does_not_backfill_points_from_a_delivery_gap` now passes,
   and `growth_backfills_points_seen_before_confirmation` still backfills
   clean observations. The growth path only samples and emits backfill
   with a clean one-frame prediction. Gap, lost, unconfirmed and stale-step
   frames supply no probes or backfill (`src/turntable.rs:862`,
   `src/turntable.rs:968`). Clean backfill still uses the predicted pose.
8. **Low 8 held and accepted.** A layer above 40 mm or an unsuccessful rim
   fit keeps the lower table plane, preserving more points
   (`src/turntable.rs:1448`). `a_part_shoulder_must_not_become_the_disc_layer`
   passes before and after. The fallback can admit platter and background.

### Round 3 verification

`cargo test --release -p scancraft-pipeline -p scancraft-driver -p scancraft-slam -p scancraft-color --no-fail-fast -- --skip discovery --nocapture`

```text
scancraft-color
test result: ok. 9 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.99s

scancraft-driver
test result: ok. 61 passed; 0 failed; 0 ignored; 0 measured; 1 filtered out; finished in 7.20s

scancraft-pipeline
test result: ok. 64 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 3.42s

global_marker_map
test result: ok. 2 passed; 0 failed; 1 ignored; 0 measured; 0 filtered out; finished in 24.53s

laser_metro_prepared
test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.02s

laser_pose_led
test result: ok. 3 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.07s

mock_turntable
test result: ok. 14 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 51.29s

parallel_frames
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.57s

turntable_table_markers
test result: ok. 10 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 22.00s

scancraft-slam
test result: ok. 68 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 7.12s

scancraft-color doctests
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s

scancraft-driver doctests
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.04s

scancraft-pipeline doctests
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s

scancraft-slam doctests
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
```

The focused base reproductions used only the test changes and, for the
long-loss check, a trace at the old discard call. No existing pose-error,
lost-frame or table-point limit was relaxed.
`without_turntable_mode_the_static_table_holds_the_pose_still` passes
before and after. The release build emits three pre-existing Linux
dead-code warnings from the Revopoint driver.

### Round 3 open issues

No live scanner or Windows verification. Long-loss re-location during
reversing sway still needs work. Coverage from a partially visible fixture
and timestamp cadence should be checked on the scanner. Disc filtering
falls back to the existing cylinder when the fit is ambiguous. A late
feature still needs enough clean observations to expand the cylinder, and
clean-frame backfill can inherit small prediction errors. Deferred laser
placement and measured table-marker crops keep their own pose/crop rules.

## Review of round 3

1. **High — cadence latch held.** On `0e5cf15`, a 110 ms interval after a
   56 ms one entered recovery, as did each 110 ms interval after a stable
   66 ms stream slowed down. `note_frame_timing` now compares the delivery
   interval to 2.5 times the upper end of six recent intervals. Similar
   long intervals on consecutive deliveries or with one short interval
   between them are treated as a cadence change. An isolated gap still
   withholds fusion and invalidates the dead-reckoning step. Tests cover
   56/110 ms and 56/255 ms in both phases, pairs arriving after a short
   uniform run, a 66-to-110 ms slowdown, and an isolated gap.
2. **High — static shelf growth and permanent ring veto both held.**
   The baseline accepted a stationary 55° shelf and grew from 50 to
   115 mm. Both the opposite-handle case and the late handle sharing a
   ring with static clutter stayed at 50 mm. The probe now combines
   continuous occupancy of a 10 mm object-frame voxel with a sensor-frame
   check that rejects points in persistent 5 mm cells during the turn.
   Evidence expires when its local episode ends. The 55°–85° shelf sweep
   and both handle cases pass, along with the existing wider shelf tests.
3. **Medium — colour reference contamination held.** The baseline test
   anchored a pending observation at a shifted recovery pose.
   `PassPipeline` reports recovery separately to `ColorPoseEstimator`,
   which drops the pending observation and preserves its first-step
   allowance. The test verifies an empty colour map after the shifted
   `Slow` pose and verifies that the fixture seeds a keyframe on acceptance
   of a clean pose.
4. **Medium — recovery velocity and backward correction held.**
   The baseline extrapolated the full jump and accepted a backward
   prediction correction as a motion step. Direct recovery from loss,
   confirmation of a re-location, and turntable recovery now clear the
   extrapolated velocity on both ICP and fixed-pose paths. Turntable
   recovery gives ICP twice its ordinary iteration budget so a stale
   guess can settle without the jump helping the next alignment.
   `DeadReckonedPose` skips the difference between the first prediction
   after recovery and the next extrapolated prediction. Tests cover
   direct loss and delivery-gap recovery with fixed hints and ICP, and
   the backward correction after either type of recovery.
5. **Low — backfill loss and the test gaps held.** A growth frame with no
   keyframe consumed early probe samples on the baseline. The pipeline
   now offers eligible held points to dense fusion and retires them after
   a keyframe receives them. Alignment uses the current frame. The
   delayed-keyframe regression checks retention and one-time consumption.
   The long-loss simulator checks 2.5° / 8 mm on each fused frame after
   recovery. This asserts against a baseline frame 68 at 2.07° / 10.02 mm.
   A Color blanked-stretch test exercises the same fusion limits, and a
   focused platter test checks the observed centre and rim, clearance
   above the top, and the recovery gate. The platter behaviour already
   passed the focused check on round 3.

Split fusion uses its explicit depth mask. A split keyframe does not
consume historic probe points, which have no historic mask coverage
recorded. The sensor-frame probe check targets stationary fixtures in
the sensor view and needs hardware validation with a held scanner.
Very short delivery gaps can fall within the normal cadence envelope.

### Review verification

`cargo test --release --no-fail-fast -p scancraft-pipeline -p scancraft-driver -p scancraft-slam -p scancraft-color` passed on `b9b1fdd` with 248 passed, zero failed, and three ignored. Discovery ran.

| Suite | Passed | Ignored |
| --- | ---: | ---: |
| scancraft-pipeline unit tests | 74 | 2 |
| global_marker_map | 2 | 1 |
| laser_metro_prepared | 2 | 0 |
| laser_pose_led | 3 | 0 |
| mock_turntable | 15 | 0 |
| parallel_frames | 1 | 0 |
| turntable_table_markers | 10 | 0 |
| scancraft-driver unit tests and doctests | 63 | 0 |
| scancraft-slam | 69 | 0 |
| scancraft-color | 9 | 0 |

Feature and Color both resumed fusion on frame 70 after the simulated
delivery gap. Every fused frame met the 2.5° / 8 mm bounds. The two
36-frame loss tests also met those bounds on each fused frame after
recovery. The symmetric textured object test still placed 103 of 46,668
fused points on the static table (0.22%, below the 0.5% limit). Verification
was on Linux with simulated input. Live POP 4 and Windows checks remain open.

## Fix round 4

Base `1f646fa`, branch `agent/j-20261214-190727-b15b`. All five findings
held. The before results come from running the added tests against the
base implementation. Pipeline paths below are relative to
`crates/scancraft-pipeline`.

1. **High 1 — static shelves grew the radius.** The 60°/100°/180°/360°
   fixtures started at 50 mm. The held-scanner fixture on the base grew
   to about 175/185/185/185 mm. The dense fixed-scanner fixture grew to
   about 134/195/195/195 mm. Both now stay at 50 mm for all four arcs
   (`held_scanner_static_shelf_arcs_do_not_grow_the_radius`,
   `dense_static_shelf_arcs_do_not_grow_the_radius`). Growth uses 10 mm
   object-frame cells and tests static occupancy in table coordinates by
   undoing the accumulated turn about the platter axis. The table
   buckets use 5 mm radial/height cells and 7.5° sectors. A persistent
   table bucket excludes its points from the growth evidence. All input
   points contribute to the spatial buckets, so earlier scanlines
   gaining or losing points cannot change which portion of the scene
   supplies evidence (`src/turntable.rs:1013`). The existing
   `a_feature_hidden_at_the_start_is_kept_when_it_turns_into_view` passes
   before and after, as do the opposite-handle and late-handle cases.
2. **High 2 — depthless frames hid delivery gaps.**
   `depthless_stretch_withholds_the_first_usable_frame` and
   `depthless_frame_cannot_consume_a_transport_gap` fused frame 69 on
   the base at 7.52° / 39.11 mm error. On the fix, frame 69 is
   track-only, fusion resumes at 70, and every fused pose meets the
   existing 2.5° / 8 mm limits. Both ordinary and prepared depth now
   commit timing only after geometry survives the crop
   (`src/turntable.rs:965`). The prepared-cloud regression
   `geometry_outside_the_crop_cannot_consume_a_delivery_gap` shows
   that an empty crop leaves the next usable frame in recovery.
   `capture_sequence_detects_a_drop_at_normal_timestamp_spacing`
   catches a skipped capture at an ordinary timestamp interval.
   The mock supplies the optional `SensorFrame::capture_sequence` on
   capture and replay (`crates/scancraft-core/src/frame.rs:324`,
   `crates/scancraft-driver/src/mock.rs:1257` and `:1428`). POP 4
   streams use their device timestamps because their frame indices
   are assigned on the receiver.
3. **Medium 3 — a dropped frame could raise the cadence threshold.**
   The steady and POP 4 regressions failed at 132 ms and 566 ms on the
   base. Both now enter recovery, as do the subsequent 198 ms and
   622 ms intervals in those tests
   (`a_dropped_steady_frame_cannot_raise_the_gap_threshold`,
   `a_dropped_pop4_pair_cannot_raise_the_gap_threshold`). After
   warm-up, the timestamp fallback uses 1.75× the upper accepted
   cadence. A higher interval must recur before it can raise that
   upper bound (`src/turntable.rs:916`). The steady regression also
   checks that an isolated 110 ms interval at a 66 ms cadence leaves
   the next 132 ms drop detectable. The existing paired-cadence and
   rate-change checks still pass.
4. **Medium 4 — a refused fixed colour pose advanced the pose and
   colour references.** The multi-frame
   `conflicted_fixed_colour_pose_cannot_move_or_record_the_pass`
   changed both the current pose and its prediction on the base and
   added one colour reference and one RGB recording keyframe. The
   visibility gate now reports loss before changing the accepted pose
   or velocity (`crates/scancraft-slam/src/lib.rs:1349`). The
   estimator drops the pending observation on loss
   (`src/color.rs:172`) and the recorder only takes tracked frames
   (`src/lib.rs:1096`). The test checks that all four remain intact
   on refusal and that frame 4 can seed both colour paths.
5. **Low 5 — backfill included unconfirmed clutter.**
   `backfill_excludes_probe_points_without_confirmed_growth` found
   clutter in the base backfill. The fix keeps earlier samples in
   2 mm spatial buckets, then offers them only from confirmed growth
   cells and their immediate neighbours (`src/turntable.rs:766`).
   The part still backfills, including when its first offer does not
   become a keyframe. The existing early-probe and delayed-keyframe
   tests pass.

### Round 4 verification

`cargo test --release --no-fail-fast -p scancraft-pipeline -p scancraft-driver -p scancraft-slam -p scancraft-color -- --skip discovery`

```text
scancraft-color
test result: ok. 9 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.64s

scancraft-driver
test result: ok. 61 passed; 0 failed; 0 ignored; 0 measured; 1 filtered out; finished in 8.58s

scancraft-pipeline
test result: ok. 82 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 5.62s

global_marker_map
test result: ok. 2 passed; 0 failed; 1 ignored; 0 measured; 0 filtered out; finished in 36.47s

laser_metro_prepared
test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.09s

laser_pose_led
test result: ok. 3 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 2.06s

mock_turntable
test result: ok. 17 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 108.46s

parallel_frames
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.60s

turntable_table_markers
test result: ok. 10 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 32.04s

scancraft-slam
test result: ok. 69 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 7.59s

scancraft-color doctests
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s

scancraft-driver doctests
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.02s

scancraft-pipeline doctests
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s

scancraft-slam doctests
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
```

All ten new regressions failed on the base and passed on the fix. The
release run passed 257 tests with three ignored and discovery filtered
out. Existing pose-error, lost-frame and table-point limits were kept.
The handheld simulator also passed. Release Clippy with `--no-deps
--tests` on the same packages completed with existing warnings, and
`git diff --check` passed.

### Round 4 open issues

Live POP 4 and Windows verification remain open. The timestamp fallback
needs an established cadence and can confuse repeated drops with a
sustained cadence change. The table-frame comparison estimates the
turn from the object pose, so sustained scanner yaw and nearly
axisymmetric overhangs still need live validation. Long-loss
re-location during reversing sway remains open.

## Review of round 4

Reviewed the five findings against `36cf29d`.

1. **Static background growth held.** A predicted object pose includes scanner
   yaw. Radius growth now removes that component when a calibrated IMU is
   available. Without an IMU, a change in scanner height or platter normal, or a
   reversal of the estimated turn, starts a new growth episode. Static and
   object-frame probe cells now use the same three-frame maximum interval
   between hits. The
   fast-sway shelf and sustained-orbit fixtures grew to about 155 mm on round 4
   and stay at 50 mm now. The intermittent shelf also stays at 50 mm. The
   rendered stepping-and-sway wall test uses the known disc crop and exact
   tracker poses. Round 4 grew from 115 to 176.4 mm at frame 36, and the fix
   holds 115 mm through the pass with the wall outside the crop. A second
   rendered regression uses the real tracker and fusion with the known disc
   and no calibrated IMU. Round 4 grew to 171.4 mm at frame 73. The fix holds
   115 mm and fuses the object with zero wall points. The existing hidden-tab
   test still verifies that part surface can grow the radius and be fused.
   [Growth](../../crates/scancraft-pipeline/src/turntable.rs#L1086)
   [Rendered fusion regression](../../crates/scancraft-pipeline/src/turntable.rs#L2778)
2. **Pose changes on unusable frames held.** The filter stages the predicted
   pose, lost status and turn until a frame has points after cropping. A gap
   invalidates the velocity estimate before the predicted pose can replace the
   last good step. Regression tests cover depthless input and an empty prepared
   crop before loss, and depthless input after recovery. Round 4 lost the
   learned 2 mm step and spent the recovery rebase. The tests now preserve both.
   [Frame staging](../../crates/scancraft-pipeline/src/turntable.rs#L1014)
3. **Repeated and early timestamp gaps held.** The timestamp fallback treats
   intervals above 400 ms as gaps even during warm-up, and excludes them from
   cadence learning. An explicit capture sequence still takes precedence.
   Tests cover repeated 660 ms and 566 ms stalls, and a 660 ms stall after one
   warm-up interval. The existing 56/255 ms paired-cadence tests still pass.
   [Cadence implementation](../../crates/scancraft-pipeline/src/turntable.rs#L926)
4. **Mock timestamp-only coverage held.** The fixture now removes only the
   capture sequence, preserving RGB and the other payloads. Both the colour
   blanked-stretch test and the depthless-stretch test exercise timestamp-only
   delivery. The colour test with the round 4 packet copy handed zero colour
   poses to the tracker. Both tests now withhold frame 69 and resume fusion on
   frame 70, within the existing 2.5° and 8 mm limits.
   [Mock delivery tests](../../crates/scancraft-pipeline/tests/mock_turntable.rs#L297)
5. **Extra work in the dense growth loop held.** The probe now builds the pose
   matrix once per frame and rejects points using squared radii before the square root,
   azimuth calculation, or map lookups. The frame's deduplication map and
   sorting buffer are reused. The probe still examines every point, preserving
   coverage when the number of valid pixels per scanline changes.
   Seven runs of the release dense-shelf test per revision gave a median user
   CPU time of 3.13 s on round 4 and 2.91 s after the fix. In three runs of
   the same release Feature full-turn test per revision, median wall time
   was 12.51 s on round 3, 13.14 s on round 4, and 12.92 s after the fix.
   The matched full-turn test measured a 5% increase from round 3 to round 4.
   [Growth loop](../../crates/scancraft-pipeline/src/turntable.rs#L1130)

Calibrated IMU compensation assumes the sample describes the scanner orientation
near the depth frame. Sustained pure yaw without an independent orientation
measurement remains ambiguous. Timestamp-only streams can still confuse smaller
repeated drops with a cadence change. A separate trial with automatic region
initialization during fast sway lost 30 of 95 frames. Both passing wall
regressions start with a known region. Live POP 4 and Windows verification
remain open.


### Verification after review

The requested release command passed 267 tests with three ignored and zero
failures, including discovery, the mock turntable suite and the table-marker
suite. The two rendered wall regressions also passed in a focused rerun with
calibrated IMU input disabled for the full tracker and fusion case.

```sh
cargo test --release --no-fail-fast -p scancraft-pipeline -p scancraft-driver -p scancraft-slam -p scancraft-color
cargo clippy --release -p scancraft-pipeline -p scancraft-driver -p scancraft-slam -p scancraft-color --tests --no-deps
```

Release Clippy completed with warnings and `git diff --check` passed.
