# Turntable without a support plane: the platter axis from motion, one angle, a crop, loop closure

2026-12-20 · branch `agent/j-20261220-194946-df87` (base `agent/tracking-appfix`, `64f6b11`)
· `crates/scancraft-pipeline/src/turntable_axis.rs` (new), `src/lib.rs`, `src/turntable.rs`,
`crates/scancraft-slam/src/lib.rs`, `crates/scancraft-driver/src/mock.rs` (test fields),
`crates/scancraft-pipeline/tests/turntable_axis.rs` (new).

## 1. What this is

A turntable pass whose support-plane search finds nothing (state `NoSupport`) used to fuse the
whole view at the object pose: the static desk, wall and turntable base smeared into arcs, static
structure in the registration model drove the visibility conflict up until frames were lost, a
re-location could jump to a symmetric view, and nothing constrained the pose to the one degree of
freedom the scene actually has.

For eligible `NoSupport` passes the pipeline now:

1. **Fits the platter axis from the accepted poses** (screw axes of consecutive pose pairs,
   robust least squares, quality gates, two-window consistency) — no support plane needed.
2. **Fuses nothing until the axis and the capture volume are known** (safe start), then crops
   every frame to a cylinder about the axis and **rebuilds the model from the stored keyframes
   with the crop**, so nothing fused at a wrong pose remains.
3. **Constrains every accepted pose to the one-angle model**: the pose is predicted from the
   measured angular rate, refused (lost) when its off-axis part exceeds 1.5° / 3 mm, and fused at
   the pose **projected onto the axis**; re-location may only land near the predicted angle.
4. **Closes the loop** after each full revolution against the first revolution's keyframes
   (1-DoF correction, refused when keyframes disagree), and rebuilds the fused model.

Eligible passes: turntable mode, Feature or Color tracking, light source Full-field HD, Hybrid HD
or VCSEL Rapid (`axis_mode_eligible`, `lib.rs`). Laser and marker paths, handheld passes and
supported turntables never enter the mode (test `supported_handheld_and_marker_passes_never_enter_the_axis_mode`).

## 2. Design

### 2.1 Safe start (phases `Collecting` → `AxisKnown` → `Cropping`)

Before the volume is derived **no frame is fused** (`AxisMode::defers_fusion`; the tracker's
`register_turntable_deferred` aligns the frame, stores the keyframe with its **full** cloud as
registration sample, and fuses nothing). Justification: any scenery fused before the axis is
known would sit at the object pose and could not be removed later except by a rebuild — so the
start fuses nothing at all and keeps everything needed for the rebuild. Tracking still runs (poses
are accepted and fed to the estimator), so the axis fit has data from the first frames.

**Only frames the base path would fuse are deferred** (`if axis_active && fuse` in `process`).
A near-held frame (the range map sees a near obstruction) or any other frame the base would not
fuse keeps its base path — track only, nothing stored — so a held frame's cloud can never reach
the keyframes the rebuild later fuses. This was found by the app's near-hold test
(`worker::tests::near_held_worker_frames_follow_pose_and_replay_without_fusion`, Hybrid HD +
Feature + NoSupport is an eligible config): without the gate the safe-start branch sat first in
the branch chain and stored held frames' clouds deferred, which would have put corrupt points
into the rebuild. With the gate the test passes unmodified on this branch (it fails on the
first version of the mode; verified against the base worktree, where it passes).

Feature tracking has no pose estimator of its own (pure ICP); on a `NoSupport` view ICP locks
onto the static desk behind the object (a no-motion lock — verified during development). The safe
start therefore also restricts **registration** to the near layer: `AxisMode::observe_near_limit`
chooses the depth split once from the first full cloud (the same gap search `registration_limit`
uses), and `split_near_layer` applies it to the registration view while the volume is not derived
(Hybrid HD keeps its own split against a remote wall). The split is a property of the view, not of
the truth: it separates the turning assembly from the static background by a depth gap.

### 2.2 Axis fit (`AxisEstimator`)

Every accepted pose is kept (bounded window of 600). Consecutive pairs give a relative motion;
pairs turning 0.02–20° contribute a screw axis. When at least `MIN_PAIRS = 6` pairs span at least
`MIN_TURN_DEG = 30°` of turn, `fit_axis` (robust least squares over the screw axes) returns the
axis line, and the fit is accepted only when:

- residual ≤ `MAX_FIT_RESIDUAL_MM = 3 mm`,
- spread of the pair axes ≤ `MAX_FIT_SPREAD_DEG = 2°`,
- the first and second half of the pairs fit the **same** axis (≤ 1.5° / 8 mm apart) — two
  consistent windows, so a fit that only holds over one stretch of the pass is refused and the
  estimator keeps trying as the turn grows.

The 30° minimum (raised from 15° during development) matters for Color: the fit error becomes a
systematic surface offset through the on-axis projection, and a longer window halved Color's axis
error (0.41° → 0.23°) and its vase surface noise (median 1.15 → 0.65 mm).

### 2.3 Capture volume (`derive_volume`)

From the stored keyframes (their full clouds, at their accepted poses) the volume is derived once
the confirmed turning surface spans `VOLUME_MIN_SPAN_DEG = 60°`:

- a 10 mm voxel grid about the axis confirms cells occupied at many different angles (what turns
  with the platter);
- **only points nearer than the safe start's near limit take part** — a static plane
  perpendicular to the axis (the desk) is invariant under rotation, so without the near filter
  every world voxel would be re-occupied at every angle by *different* material and the span test
  would false-confirm the desk. This is the same separation the safe start relies on, and it is
  the mode's main assumption (see §7);
- radius = confirmed extent + `VOLUME_RADIUS_MARGIN_MM = 30 mm`; top = extent + 40 mm;
- bottom: the dominant thin layer perpendicular to the axis at an extreme of the confirmed surface
  (the platter top; thin side ≤ `PLATTER_LAYER_MAX_THIN_SIDE_MM = 20 mm`) cuts the volume 3 mm
  into the thin side; otherwise a safe margin (`VOLUME_BOTTOM_SAFE_MM = 12 mm`) beyond the
  confirmed surface. The axis direction's sign is arbitrary, so the layer logic is sign-agnostic.

Between `AxisKnown` and the derivation, registration is cropped to a **provisional** generous
cylinder (r 250 mm, ±400 mm about the axis) — enough to keep the desk out of ICP while the volume
is derived. Derivation is retried as the turn grows, not every frame (it reads every keyframe).

### 2.4 Crop and rebuild

Once derived, every frame's depth is masked to the volume (`mask_depth_to_axis_volume`) before
registration, fusion, colour registration and the registration model — points outside never reach
any of them. The model is then **rebuilt from the stored keyframes with the crop**
(`Tracker::rebuild_cropped`): each keyframe contributes only points inside the volume (capped at
20 k points per keyframe; free-space views of pre-crop frames are dropped, since those frames
never carved live). Scenery fused before the axis was known cannot remain — nothing was fused
before, and the rebuild re-derives the model from the keyframes under the crop.

### 2.5 One-angle model in the tracker (`TurnAxisModel`)

Set per frame by the pipeline while the axis is known (`None` for every other pass — tracking is
exactly as before):

- **Prediction**: the reference pose rotated about the axis by `angle + rate·dt` (rate measured
  over a 3 s window) is the alignment's starting guess and `Tracker::predicted_pose`.
- **Refusal**: an accepted pose whose off-axis rotation exceeds `OFF_AXIS_DEG = 1.5°` or off-axis
  translation exceeds `OFF_AXIS_MM = 3 mm` (at 300 mm) is **lost**, never fused at a wrong pose.
- **Projection**: within tolerance, the pose is fused at the pose **projected onto the axis**, so
  a wandering screw axis (Color's 17–25 mm spread on the owner's round object) never reaches the
  model.
- **Re-location**: a recovered pose (re-location, confirmation, return from loss) must sit within
  `max_recovery_step_deg = min(rate·dt + 15°, 170°)` of the **predicted** angle, on top of the
  turn limit of `64f6b11` — a symmetric view 173° away is refused even when it lands on the axis.

### 2.6 Loop closure (`Tracker::turntable_loop_closure`)

When the unwrapped angle passes a full turn, candidate keyframes of the first revolution (within
±25° of `angle_now − 360°`) are registered against; each gives a misclosure `e_k`, and under a
linear drift model the revolution's misclosure is `E_k = e_k·angle_now/(angle_k − angle_now)`.
The closure is **refused** when fewer than 2 candidates agree within 1.5°, when they disagree, or
when |correction| > 30°; otherwise the 1-DoF correction is distributed over the revolution (the
angle state is re-anchored; keyframes move by at most the measured error) and the fused model is
rebuilt. Retried as the turn grows after a refusal.

## 3. Tests

`crates/scancraft-pipeline/tests/turntable_axis.rs` — end to end through `Pipeline` and `Tracker`
on the simulator's turntable scene from a **65° elevation view the support search refuses**
(table normal's sensor-up component cos 65° = 0.42 < 0.5) over a platter floating 220 mm above the
static desk, no wall, depth window 150–700 mm; the test asserts the state really is `NoSupport`.
Depth noise grows with distance (0.2 mm at 300 mm, 1 mm at 700 mm). **The true pose is never fed
to the code under test**; all assertions are against the simulator's truth. Run:
`cargo test --release -p scancraft-pipeline --test turntable_axis -- --nocapture`.

| Case | Test | Result (Feature unless noted) |
| --- | --- | --- |
| a + f | `no_support_pass_fits_the_axis_crops_the_desk_and_fuses_the_object` | 150 tracked / 0 lost; axis at frame 22 (31.5° of turn, ≈1.4 s at 66 ms); fit residual 0.01 mm, spread 0.07°, 21 pairs; **axis error 0.000° / 0.05 mm**; volume at frame 43 (r 133 mm); 54 850 fused points, **0 on the static desk**; vase side 6 347 pts, median **0.05 mm**, p95 0.15 mm; pose error after cropping < 1°, translation < 3 mm (Feature) / < 8 mm (Color — the rotation bound at the ~450 mm lever arm). Color: axis error **0.234° / 0.36 mm** (residual 0.16 mm, spread 0.93°), 69 984 fused, 0 desk, vase median 0.65 mm / p95 1.09 mm |
| b | `round_object_off_centre_and_box_are_covered_within_half_a_degree` | pose error max 0.14°, final 0.12°; 97 truth samples on the canister side + block top, filtered by **visibility in the simulator's own depth renders** (strict 1.5 mm depth match in ≥ 2 sampled frames — surfaces the camera never sees or sees for one grazing instant cannot be fused by any pipeline and are excluded explicitly, printed, not hidden): 87 well-visible, **80 within 2 mm**; **block top 100 %** of visible samples; the 7 misses (2.2–6.7 mm) are all canister silhouette arcs at ≥ 65° incidence |
| c | `dropout_and_return_relocks_on_the_axis_without_a_symmetric_jump` | 30-frame depth dropout (≈2 s): resumes at the first frame after the gap, max pose error after the axis **0.35°** (a symmetric re-lock would show ≈180°), final 0.32°, 0 desk points |
| d | `slow_fast_and_stop_restart_passes_track_the_turn` | slow 0.3°/frame × 240: axis at 102, crop at 238, max err 0.04°; fast 1°/frame × 150: axis at 32, crop at 65, max err 0.10°; stop 2 s + restart: 150/0, standstill err 0.10°, restart max err 0.24° |
| e | `two_revolutions_close_the_loop_and_land_on_the_first_turn` | 500 frames (748°): 500/0, **1 closure**, max err 0.17°, **final 0.04°**, vase median 0.06 mm |
| f | axis error + time | in case a above; cost test below |
| g | `supported_handheld_and_marker_passes_never_enter_the_axis_mode` | supported pass: state `Cropped` reached, axis mode stays `Collecting` with no fit/volume, fusion from the first frames, no lost frame in 40; handheld / Marker / CrossLines configs carry no axis mode |
| cost | `axis_mode_cost_per_frame_at_live_size` | see §5 |

### 3.1 These tests fail on the base branch

The test file uses `pipeline.axis_mode()`, `AxisPhase`, `AxisFit`, `AxisVolume` and the mock
fields `view_elevation_deg` / `angle_offset_rad` / `static_wall`, none of which exist on
`64f6b11`; on the base worktree it does not compile, and the base code on the same scene
mis-tracks and smears (§3.2 has both outputs).

### 3.2 Base-branch outputs

Compile check of this test file on the base worktree (`64f6b11`, only the three mock test fields
applied so the scene can be expressed at all) — 8 errors, the axis-mode API does not exist:

```
error[E0432]: unresolved import `scancraft_pipeline::AxisPhase`
error[E0425]: cannot find type `AxisFit` in crate `scancraft_pipeline`
error[E0425]: cannot find type `AxisVolume` in crate `scancraft_pipeline`
error[E0599]: no method named `axis_mode` found for struct `PassPipeline`   (6 sites)
error: could not compile `scancraft-pipeline` (test "turntable_axis") due to 8 previous errors
```

Behaviourally, the same scene on the base code (base worktree, test `turntable_before.rs` — not
part of this branch — runs the identical 150-frame pass and asserts the base mis-behaves):

```
BASE Feature: 150 tracked, 0 lost; max pose error 61.0 deg, final 61.0 deg;
  1015972 fused points, 936659 in the desk band (0 off the true plane);
  vase side 15957 points, median distance to truth 0.90 mm
BASE Color: 150 tracked, 0 lost; max pose error 6.4 deg, final 6.4 deg;
  1393005 fused points, 1312395 in the desk band (7043 off the true plane);
  vase side 9017 points, median distance to truth 0.66 mm
test result: ok. 1 passed; 0 failed
```

Against the branch's numbers on the same scene (case a): 54 850 / 69 984 fused points, **0** desk
points, pose error < 1°, vase median 0.05 / 0.65 mm. The base fuses ~19–20× more points (the static
desk into the cloud — Color also 7 043 of them off the true plane, i.e. genuinely smeared) and
mis-reads the turn by 6–61°. Feature's vase surface lands 18× further from the truth (0.90 mm
against 0.05 mm); Color's median is similar (0.66 against 0.65 mm) — its failure shows in the pose
error, the point-count explosion and the off-plane smear instead. This is the owner's scenery smear
and Color under-read, reproduced on the simulator.

## 4. Unchanged behaviour elsewhere

- Supported turntables, handheld passes, marker and laser modes never enter the axis mode
  (eligibility is config-only; the mode additionally requires state `NoSupport`, and `axis_active`
  is recomputed after the support search inside `process`, so frame 1 cannot fuse the full view).
- The mock's three new fields default to the old behaviour (`view_elevation_deg: None`,
  `angle_offset_rad: 0.0`, `static_wall: true`); `SceneState::default()` never drew the wall on
  the base either (`static_table` was already false there).
- Existing suites (below) pass unchanged; the turntable tests of `mock_turntable.rs`,
  `turntable_table_markers.rs`, `tracking_gates.rs` etc. pin poses and fused counts.

## 5. Cost

`axis_mode_cost_per_frame_at_live_size` times `Pipeline::process` (registration + tracking +
fusion; the tracker is passed in) at live size — 640×512 depth — excluding the simulator's
raycast render. Measured on this 6-core sandbox, release build, nothing else running:

```
Feature: 47 timed frames after cropping, clouds 305..305k points (median 305k),
  process median 61.0 ms, p95 117.2 ms, max 126.6 ms; one-time rebuild at derivation 542.1 ms
Color:   47 timed frames after cropping, clouds 305..305k points (median 305k),
  process median 82.1 ms, p95 94.0 ms, max 97.0 ms; one-time rebuild at derivation 520.5 ms
```

The simulator's clouds (305 k measured points) are larger than the live Hybrid HD target
(150–250 k), so these numbers are conservative on cloud size. The per-frame median sits in the
same range as the existing processing cost (~55–65 ms at live size); the mode's added per-frame
work is the volume mask over the depth image plus a smaller registration model, but a
base-vs-branch delta was not isolated. The one-time model rebuild at derivation costs ~0.5 s
once per pass (it re-reads every stored keyframe under the crop); the p95/max include frames
where the volume derivation was retried. The live budget (~47 ms/frame total) is already
exceeded by existing processing per the brief — this mode does not change that picture
materially at these cloud sizes, but the rebuild spike and the derivation retries should be
watched on the owner's machine.

## 6. Suite summaries

`cargo test --release -p scancraft-pipeline` (10 test binaries, all ok — the 7-test/163 s line is
`turntable_axis`):

```
test result: ok. 93 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 3.95s
test result: ok. 2 passed; 0 failed; 1 ignored; 0 measured; 0 filtered out; finished in 23.17s
test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.02s
test result: ok. 3 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.00s
test result: ok. 16 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 58.92s
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.54s
test result: ok. 9 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 120.78s
test result: ok. 7 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 163.04s
test result: ok. 10 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 27.31s
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
```

`cargo test --release -p scancraft-slam`:

```
test result: ok. 108 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 10.48s
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
```

`cargo test --release -p scancraft --bin scancraft -- --skip discovery`:

```
test result: ok. 694 passed; 0 failed; 29 ignored; 0 measured; 2 filtered out; finished in 232.41s
```

(The app suite includes `worker::tests::near_held_worker_frames_follow_pose_and_replay_without_fusion`
unmodified — see §2.1 for the interaction bug it caught in the first version of the mode.)

## 7. Limitations and open issues

- **A pass whose platter never turns far enough fuses nothing.** The safe start defers fusion
  until the axis is fitted (≥ 30° of consistent turn); a stationary pass, or one whose fit is
  refused, fuses nothing for its whole length rather than falling back to the base behaviour.
  This is the conservative choice under "never add points at a wrong position", and every real
  pass observed so far (4–11°/s) fits within 3–8 s, but it needs a product decision: a bounded
  patience (e.g. fall back to base fusion after ~10 s without a fit, with a status line saying
  why) is the recommended follow-up. Not implemented here for time.

- **The near-layer split is the load-bearing assumption.** Both the safe start (registration) and
  the volume derivation (which points may confirm turning surface) rely on a depth gap between the
  turning assembly and the static background. On a view where the background is *closer* than the
  object, or touches it in depth, the split cannot separate them; the fit then refuses (quality
  gates) and the pass behaves like the base code (no crop, no axis model) rather than fusing at
  wrong poses — but the smear is not fixed there. A support-plane-free view with the desk in front
  of the object is the known hole.
- **Surfaces that slide along themselves** (a box top, anything round about the axis) still cannot
  be told from static scenery point by point; the mode does not try — it constrains the *pose*,
  not per-point classification (the discarded residual-classification design is not repeated).
- **Color's simulator noise**: Color's estimator is noisier than Feature's in the simulator
  (axis spread 0.93° vs 0.07°), which shows as ~0.65 mm median surface noise after projection.
  The owner's live metrics (turn-rate agreement, screw-axis spread) are the real test.
- **Drift injection end-to-end is not feasible** without feeding poses to the code under test
  (the tracker is self-consistent with the frames it sees); case e runs two real revolutions
  without injected bias and asserts the closure fires and the final error stays < 0.5°. A
  slam-internal unit test of the correction arithmetic was skipped for time (Keyframe fields are
  private).
- The volume bottom cuts 3 mm into the platter layer: the platter rim below that is not fused.
  The platter is scenery that turns (legitimate at its true position), not part surface.
- Laser/marker paths were not touched; Hybrid HD's own fringe path was not exercised by these
  tests (the mock emits no fringes) — the axis mode applies to Hybrid only through the shared
  dense-depth path.

## 8. What the owner's six live checks should show

1. **No frame lost that the base tracked.** The mode only *refuses* poses that are off-axis
   (> 1.5° / 3 mm) or recoveries far from the predicted angle; on a genuine turntable pass the
   true pose is on the axis, so refusals should be rare. Watch the refusal log lines
   (`pose refused … off the turntable axis`, `recovery refused … from the predicted turntable
   angle`): a burst of them means the axis fit or the rate estimate is wrong, not that frames are
   untrackable.
2. **Color's turn rate within 5 % of Feature's on the round object.** Every accepted Color pose is
   projected onto the fitted axis, so its off-axis wander (the 17–25 mm screw-axis spread) can no
   longer shorten the measured turn; the angle state advances by the on-axis angle only.
3. **Screw-axis spread < 6 mm.** The fitted axis is one robust line over ≥ 30° of turn with a
   two-window consistency check; per-frame screw axes no longer enter the model at all (poses are
   projected), so the spread that matters is the fit residual (simulator: 0.01–0.16 mm).
4. **Drift < 0.5° per revolution.** Loop closure measures the misclosure against first-revolution
   keyframes each full turn and distributes it (1 DoF); refused closures are retried as the turn
   grows. Simulator: final error 0.04° after 748°.
5. **No symmetric flip on the box.** Re-location must land within `rate·dt + 15°` (capped 170°)
   of the predicted angle on top of the turn limit; a 173° symmetric view is refused and the pass
   stays lost rather than locking wrong. Simulator dropout test: re-lock at the first frame after
   the gap, max error 0.35°.
6. **No scenery smear.** Nothing is fused before the volume exists; after that, points outside
   the cylinder never reach fusion, ICP, colour registration or the model, and the model is
   rebuilt from the keyframes under the crop. Simulator: 0 fused desk points in every test; the
   base code on the same scene smears (§3.2).

## 9. Review (2026-12-20, independent review of this branch; fixes in `15731fe`/`c79118e`/`688135b` and this run's M5/M7 commit)

The review's 13 findings were checked against the code and with scratch probes (never committed).
Status below is what exists in the tree now; "fails before" means the test fails on `1c2cba2`
(verified in a scratch worktree at that commit).

| Finding | Status | Evidence in the tree |
| --- | --- | --- |
| H1 scenery returns on rebuild | **Fixed** | `Keyframe::crop_to` + `rebuild_cropped` crops every stored keyframe (incl. discarded), so reopen/discard/restore rebuild only what the crop keeps. Test `rebuilds_after_the_crop_keep_the_scenery_out` fails before (580 012 desk points on reopen). Probe after: reopen 55 840 pts / 0 desk (was 629 732 / 91 %). |
| H2 static wall defeats the mode | **Fixed (fallback)** | With the wall on, no depth gap exists, so the safe start cannot separate the turning assembly from the scenery. After `ABANDON_FRAMES` (90) deferred frames without a near-layer split the mode now steps back: the one-angle model is removed, the model is rebuilt from the stored keyframes and the pass continues with base tracking (warning in the log) instead of fusing nothing forever, silently. Test `static_wall_behind_the_platter_abandons_the_mode_instead_of_fusing_nothing` fails before (the mode never gave up) and passes after (abandons, then fuses). Two motion-mask variants were tried first and reverted (edge-dominated moving set starves registration; a fixed mask goes stale) — documented in the test. The wall case still tracks no better than the base (which also mis-tracks there); the fix is the honest fallback, not wall tracking. |
| H3 estimator fragile under pose noise | **Fixed** | Adaptive-baseline pairs (5–20°, non-overlapping) + signed-turn gate. Test `axis_estimator_fits_under_realistic_pose_noise` fails before (2.59 mm axis error at ρ=0.02°); after: fit at 31° of turn, dir error ≤ 0.08°, pos error 0.45/1.01/1.96 mm at ρ=0.02/0.05/0.1°. |
| M1 closure on an unplaced frame | **Fixed** | `turntable_loop_closure` refuses lost/tentative frames (stale `current_pose`); the pipeline also gates on a placed status and does not mark the attempt. Test `loop_closure_refuses_a_frame_that_was_not_placed` fails before (closure applied −3.14° on a lost frame, keyframes rotated). |
| M2 wrong axis frozen; stationary platter fits | **Fixed** | Signed-turn gate (jitter no longer accumulates), `MAX_AXIS_REFUSALS=8` drops a fit that keeps refusing (`AxisMode::observe_axis_refusal`, fed by `TrackingStatus::axis_refused`), `MAX_HALF_DISAGREE_MM` 8→6 mm. Tests `axis_estimator_refuses_a_stationary_platter` (bogus fit at frame 492 before) and `axis_mode_drops_a_fit_that_keeps_refusing_the_motion` (new API; compile error before). |
| M3 re-location refused after the fact | **Fixed** | `axis_consistent` filters starts inside the fits loop and the re-location loop. Test `relocation_skips_starts_the_axis_model_would_refuse` fails before (pass stays lost; the 90° twin was taken and refused). |
| M4 projection fused without re-validation | **Fixed** | The projected pose is scored (inliers/ratio/rmse/conflict) before fusion; refused if degraded. Test `projected_poses_are_revalidated_before_fusion` fails before (all five angles 10–50° accepted at a 2.5 mm-offset axis); after: 10–20° pass, 30°+ refused at a perfect 0.000 fit rmse. |
| M5 frozen test noise; no unchanged-behaviour guard | **Fixed** | Depth noise varies per pixel and per frame (well-mixed hash). New `tests/turntable_axis_guard.rs` pins the passes the mode must not touch — supported turntable Feature/Color and handheld Feature, 60 frames each: tracked/lost frames, fused points, keyframe count and a pose digest over every accepted frame (21 946 / 22 023 / 46 741 fused). Verified identical on `1c2cba2` (pre-fixes), on `688135b` and on the fixed tree — the pin holds across the whole branch. Case (e) still injects no drift (on this near-axisymmetric scene an on-axis drift is almost unobservable to the closure's alignment; see the M7 test comment). |
| M6 Hybrid fuses only the split view after crop | **Fixed** | The source `full_cloud` is kept through the crop, masked to the volume (`crop_cloud_to_axis_volume`). Not exercised by the simulator (no Hybrid fringes) — code-level fix only. |
| M7 closure does not rotate colour keyframes | **Fixed** | `turntable_loop_closure` returns `AxisClosure { correction_rad, angle_now_rad }`; the pipeline re-poses its stored RGB keyframes with the same linear-in-angle distribution (`scancraft_color::repose_keyframes_after_closure`, anchored at the angle cropping started) and sends an `AxisClosureNotice` so the app re-poses the keyframe copies it already exported (they are what gets saved). Tests: three `scancraft-color` unit tests (distribution, ±π unwrapping, clamping, camera offset preserved), `loop_closure_reposes_the_stored_rgb_keyframes` end to end — fails before (RGB keyframes moved 0.0000° while the tracker keyframes moved 0.0123°), after: 0.0122° vs 0.0123° — and the app test `a_loop_closure_notice_reposes_the_stored_rgb_keyframes` (stored copies re-posed, keyframes arriving with the notice not corrected twice). Movement is measured with a stable small-angle metric (`Quat::angle_between`'s approximate acos has a ~0.04° noise floor, larger than the natural correction). |
| L1–L3 (memory, rebuild thinning, unmeasured cost) | Open | L1 partly eased by H1 (deferred keyframe memory 15.5 M → 9.0 M points in probe). Rest unchanged. |

Additional issue found while writing the M1 test (pre-existing, not from the review): the
closure's ±25° candidate window exceeds the ICP convergence basin, so edge candidates converge to
wrong poses and the agreement check refuses most closures end to end (in the 500-frame scene the
first closure fired only at frame 461, by luck). The arithmetic itself is correct (review
verified; the M1 test reproduces the −3.14° staleness correction exactly). Follow-up: narrow the
window to the basin (~±10°) or rank candidates by inliers.

### Suite summaries after the fixes (final run)

- `cargo test --release -p scancraft-slam`: 108 passed + `axis_model` 3 passed (M1/M3/M4; all three fail on `1c2cba2`).
- `cargo test --release -p scancraft-color`: 13 passed, including the three M7 re-pose unit tests.
- `cargo test --release -p scancraft-pipeline`: all 11 binaries ok — among them `turntable_axis`
  13 passed (the original 7 + H1 rebuild, H3 noise, M2 stationary, M2 refit, H2 wall, M7 colour
  re-pose) and the new `turntable_axis_guard` 1 passed (M5 pin). Before-runs: the H1/H3/M2-stationary
  tests fail on `1c2cba2`; the H2 wall test fails on `688135b` (the mode never gave up); the M7 test
  fails on `688135b` (RGB keyframes moved 0.0000° vs the tracker's 0.0123°); the guard test passes
  with identical digests on `1c2cba2`, `688135b` and the fixed tree.
- `cargo test --release -p scancraft --bin scancraft -- --skip discovery`: 695 passed, 0 failed,
  29 ignored (includes the app-side `axis_closure` plumbing and its test).
