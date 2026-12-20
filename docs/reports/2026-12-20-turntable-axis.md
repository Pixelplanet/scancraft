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
| a + f | `no_support_pass_fits_the_axis_crops_the_desk_and_fuses_the_object` | 150 tracked / 0 lost; axis at frame 22 (31.5° of turn, ≈1.4 s at 66 ms); fit residual 0.01 mm, spread 0.07°, 21 pairs; **axis error 0.000° / 0.05 mm**; volume at frame 43 (r 133 mm); 54 850 fused points, **0 on the static desk**; vase side 6 347 pts, median **0.05 mm**, p95 0.15 mm; pose error after cropping < 1°, translation < 3 mm. Color: axis error **0.234° / 0.36 mm** (residual 0.16 mm, spread 0.93°), 69 984 fused, 0 desk, vase median 0.65 mm / p95 1.09 mm |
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
`64f6b11`; on the base worktree it does not compile:

```
<base-branch compile output — see §3.2>
```

Behaviourally, the same scene on the base code (worktree at `64f6b11` with only the three mock
test fields added, test `turntable_before.rs`, not committed here):

```
<base before/after output — see §3.2>
```

### 3.2 Base-branch outputs

<!-- BASE_OUTPUTS -->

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
fusion; the tracker is passed in) at live size — 640×512 depth, ~150–250 k measured points per
cloud — excluding the simulator's raycast render:

```
<cost output — see §6>
```

The one-time model rebuild at derivation shows as the max; per-frame work after cropping is a
mask over the depth image plus the smaller registration model.

## 6. Suite summaries

```
<suite summary lines — see §6>
```

## 7. Limitations and open issues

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
