# Colour + geometry tracking, stage 2: the joint fit

Built by job j-20261222-075711-450a, reworked after its review by job j-20261222-124309-b713
(this text describes the reworked code). Off by default; replay switch in section 7. Stage 1:
[2026-12-21-colour-geometry-s1](2026-12-21-colour-geometry-s1.md). Simulator only: no scanner and none
of the owner's recordings were available.

## 1. In short

- With `joint`, a frame's pose comes from its colour matches and its surface fitted together. Where a
  fit starts (colour pose, measured motion, last pose) decides nothing: all results compete under one
  cost, and a frame is fused only when its own measurements decide the pose.
- The review's three findings were all real and are fixed (section 5).
- On five new scenes like the owner's turntable passes (weak texture, 6-10 degrees a frame, a still desk
  in view, even / uneven / stop-and-go) no frame is lost and 90 % of the frames are within 1.5-2.5 mm.
  Stage 1 and the reviewed stage 2 lose the turn there (40-70 mm).
- Off and stage 1 are bit-identical to the code before this rework (section 8).
- `slam.register` takes 30-50 % of the reviewed stage 2's time, and less than stage 1 on every scene
  timed (section 6).
- Not solved: about 1 % of the turn is lost over a pass. It adds up over the keyframes; there is no loop
  closure.

## 2. What the code does

The scene is two bodies: the object turns, the desk, wall and clutter stand still and are in the same
frame. A pose for the object must not be decided by measurements of the desk.

**Colour matches** (`scancraft-color/src/tracker.rs`, `ColorTrackerConfig::apply_joint`):

- `robust_solve`: triad hypotheses ranked by truncated reprojection error over all matches, the best five
  refined without widening the gate again. The old solve started at a 16 px gate, where matches on the
  still desk pull the pose towards "no motion" (unit test: 2.13 degrees off, robust 0.20).
- `refine_matches`: each match is placed to a fraction of a pixel by aligning the image patch
  (`image_ops::align_patch`); features sit on a 2 px grid otherwise.
- `surface_depth`: depth of the surface at the feature's own pixel. The nearest sample's depth makes the
  turn of a round part 2-3 % short.
- `older_match_margin` 16: of nearly equal matches the one in the older keyframe, so the pose hangs on
  fewer links of the chain.
- A colour keyframe is anchored at the joint pose (`accept_joint`), and only on a decided frame.

**The frame** (`scancraft-slam/src/joint.rs`, `Tracker::joint_frame`):

1. *What moved.* The depth image is compared with that of a keyframe at least 3 degrees or 5 mm back, over
   5x5 pixels. When more than 2 % of the points changed (by 1 mm), unchanged points and still matches on
   unchanged pixels may be background: they do not pull at a pose that does not explain them, do not count in
   the surface misfit or the surface's information, and do not enter the model. When nothing changed, still
   matches count only if there are clearly more of them than the background has been giving (the object
   stopped).
2. *Fits.* A strong colour pose (25 or more supporting matches, 2.5 px or better) is fitted from there. If
   it is weak, missing or its fit is doubtful, the measured motion and the last pose are fitted too, side
   by side. Schedules (surface gates mm / colour gates px): from a colour pose 4, 2 / 6, 4; from the motion or last
   pose 30, 15, 8, 4, 2 / 24, 16, 8, 5, 4; challenger 15, 8, 4, 2 / 16, 8, 5, 4. Gates above 4 mm use every fourth
   point.
3. *Cost.* The same number of surface points and the same matches for every candidate; a match a pose does
   not explain costs the full gate. Explaining more matches can only lower the cost.
4. *Challenge.* When the best fit is doubtful, two more fits start 8 mm to either side of it along the
   direction the measurements see least (the spin of a round object).
5. *Verdict.* **Decided**: no clearly different pose (0.75 degrees or 3 mm) costs nearly as little (within 4
   matches' worth), no strong colour pose contradicts it, and the measurements hold it in every direction
   (`pinned`). Only such a frame may be fused. **Followed**: undecided, but a fit that explains the frame as
   well as the best agrees with the motion measured so far: tracked, not fused, at most 5 in a row.
   **Dropped**: lost. The motion is only a start and a check, never a pose.

After 3 lost frames the older relocation chain runs, and what it finds needs the same evidence
(`joint_vouches`).

**Replaced, and why.** The review showed that the acceptance was a chain of exceptions, each leaving a way
round the others. Removed: the ordered first/second fit with a per-row normalised cost, the legacy fit as an
unchecked fall-back, the weak-hint guard with its counter, and the `veto` switch with its "30 accepted frames"
rule. The one rule above takes their place; a pose the colour contradicts is always refused.

Scope is unchanged: plain Color passes, turntable mode (or `all-scope`), no capture volume. Feature, marker,
laser and cropped passes never see it. `recommended()` and capture version 1 stay anchor + edge, new passes
record version 0.

## 3. The maths of the joint rows

Parametrisation as `align`: the pose T = (R, t) is world ← sensor; the update delta = (w, v) acts as R ← exp(w)·R, t ← exp(w)·t + v. Accumulation in f64.

**Geometric row (unchanged).** X = R·p + t, r_g = n·(X − q), J_g = [X×n, n].

**Colour row** for an observation (world point m, normalised image coordinate (xh, yh)), with Mo the scanner→depth-optical matrix [[1,0,0],[0,0,−1],[0,1,0]] (i.e. (x,y,z) → (x,−z,y)):

```
s   = R^T (m − t)                        // sensor frame
Lc  = camera.rotation · Mo               // 3×3, constant per frame (sensor_to_color is affine)
c   = Lc·s + camera.translation
r_c = fx · (c.x/c.z − xh, c.y/c.z − yh)  // pixels; the row is skipped when c.z ≤ 1 mm
ds/dw = R^T [m]_x,  ds/dv = −R^T         // s' = R^T exp(−w)(m − exp(w)t − v) ≈ R^T(m − w×m − t − v)
dr/dc = fx · [[1/c.z, 0, −c.x/c.z²], [0, 1/c.z, −c.y/c.z²]]
J_c (2×6) = dr/dc · Lc · [ R^T [m]_x | −R^T ]
```

`fx` is used for both rows (`Corr.norm` is normalised and `rms_px` is in fx units). Test (b) checks J_c against central differences of r_c under the update rule (eps 1e-6 rad / 1e-4 mm, relative error < 1e-4) and that `Lc·s + translation == camera.sensor_to_color(s)`.

**Normal equations per iteration** (gate index g):

```
H = Σ_geo ρ_g J_g^T J_g + λ_c Σ_col ρ_c J_c^T J_c
b = −(Σ_geo ρ_g J_g^T r_g + λ_c Σ_col ρ_c J_c^T r_c)
λ_c = κ · σ_g² / σ_c²;  σ_g = 0.5 mm, κ = 4.0, σ_c = clamp(proposal_rms_px, 1.0, 3.0)
colour Huber h_c = 1.5·σ_c: ρ_c = 1 if |r_c| ≤ h_c else h_c/|r_c|
colour gate per ICP gate: see the schedules in section 2; beyond the gate ρ_c = 0
```

The existing damping `1e-6·trace + 1e-9` is computed from H **after** the colour rows are added, then `solve6`. The `used < 12` check stays on geometry rows only. With `colour = None` nothing is added and `align()` does exactly the same float operations as before (bit-identity test (a)).

**The solve is re-centred.** With colour rows present, the twist is re-centred on the source centroid c (world frame at the guess) with L = clamp(RMS radius, 10, 1000) mm: M = [[I/L, 0], [skew(c)/L, I]], x = M·y, solve (M^T·H·M)·y = M^T·b, then x = M·y. Reason, measured: the Levenberg damping `1e-6·trace(H)` acts on the raw world-origin parametrisation, where a spin about a distant axis has huge leverage (the trace is dominated by the translation rows ~ |c|²), which crushed the colour information in the spin direction by ~40× — the joint fit then moved the pose almost exclusively by translation and left the spin to geometry, exactly the direction the colour rows exist to constrain. Re-centring makes the damping isotropic in pose space. With `colour = None` the re-centring is not applied, so `align()` is untouched. (`ata` accumulates only the upper triangle; any full-matrix transform mirrors first.)

**Diagnostics.** `JointDiag`: colour support and RMS at 4 px, `weak_ratio` (smallest over largest
eigenvalue of the surface's information) and `spin_dir_info_share` (the colour rows' share along that
direction). `surface_info` / `colour_info` in mm at the frame's RMS radius are what `pinned` judges. The noise of the
normals makes even a round surface look as if it held its spin, so surface information counts only above
1 % of its best direction (10 % when the pose explains less than a third of the matches).

`JointColourConfig` lists every parameter with its meaning; `--cg-tracker` sets `kappa` and `keep_share`.

## 4. Numbers

Same frames for every row. Object error: how far eight points on the object are from where they should
stay. `fused_wrong`: keyframes more than 2.5 degrees or 8 mm from the truth *since the first frame*, so
drift over a long turn counts. "As reviewed" is commit `0462642`.

- SL*: the live-like passes, 60 frames. SLO 6, SLE 8, SLF 10 degrees a frame, even; SLU 7, uneven (+-30 %);
  SLS 7, stopping dead for 4 frames after every 10. SLE's colour poses have about 25 inliers.
- SC2 0.25 degrees a frame, SC2W with stretches of 8-24 matches, SHT uneven then stop-and-go, SC3 0.75
  degrees over 390 degrees, SC60(n) the box pass (n: 0.8 mm depth noise; 150 frames), SHH handheld
  (stage 2 with `all-scope`).
- SC3 stands at 185 mm now. At 150 mm the vase came nearer than the 100 mm the simulator's depth is
  clamped at, its front became a flat plate, and every tracker lost it there.

| scene | options | lost | turn ratio | object error median / 90 % / max mm | max step mm | max error deg / mm | fused_wrong |
| --- | --- | --- | --- | --- | --- | --- | --- |
| SLO | off | 52 | -0.001 | 40.11 / 45.27 / 51.46 | 9.77 | 66.00 / 227.62 | 4 |
| SLO | stage 1 | 52 | -0.001 | 40.16 / 45.29 / 51.49 | 9.73 | 66.00 / 227.66 | 4 |
| SLO | stage 2 as reviewed | 52 | -0.001 | 40.16 / 45.29 / 51.49 | 9.73 | 66.00 / 227.66 | 4 |
| SLO | **stage 2 now** | 0 | 0.990 | 1.05 / 2.02 / 2.09 | 0.12 | 3.42 / 12.41 | 18 |
| SLE | off | 11 | 0.149 | 52.08 / 69.23 / 69.98 | 4.88 | 177.19 / 387.48 | 48 |
| SLE | stage 1 | 11 | 0.140 | 51.42 / 69.23 / 69.99 | 5.20 | 177.82 / 387.40 | 48 |
| SLE | stage 2 as reviewed | 37 | 0.185 | 42.45 / 65.32 / 67.78 | 4.85 | 151.07 / 387.40 | 22 |
| SLE | **stage 2 now** | 0 | 0.993 | 0.95 / 1.77 / 1.93 | 0.15 | 3.15 / 12.50 | 15 |
| SLU | off | 4 | 0.151 | 52.12 / 69.10 / 70.00 | 5.51 | 179.36 / 386.99 | 50 |
| SLU | stage 1 | 4 | 0.115 | 50.15 / 68.53 / 69.88 | 8.95 | 173.28 / 386.88 | 49 |
| SLU | stage 2 as reviewed | 30 | 0.209 | 51.94 / 68.42 / 69.83 | 5.45 | 172.03 / 386.88 | 24 |
| SLU | **stage 2 now** | 0 | 0.993 | 0.86 / 1.49 / 1.59 | 0.13 | 2.61 / 10.20 | 10 |
| SLS | off | 57 | 0.000 | 6.35 / 45.16 / 45.16 | 6.35 | 59.00 / 203.09 | 0 |
| SLS | stage 1 | 57 | 0.000 | 6.35 / 45.16 / 45.16 | 6.35 | 59.00 / 203.09 | 0 |
| SLS | stage 2 as reviewed | 57 | 0.000 | 6.35 / 45.16 / 45.16 | 6.35 | 59.00 / 203.09 | 0 |
| SLS | **stage 2 now** | 0 | 0.990 | 0.66 / 1.55 / 1.63 | 0.12 | 2.66 / 8.19 | 4 |
| SLF | off | 21 | 0.099 | 51.88 / 69.00 / 69.95 | 7.57 | 175.84 / 386.98 | 38 |
| SLF | stage 1 | 21 | 0.149 | 51.88 / 68.99 / 69.98 | 6.41 | 176.98 / 386.98 | 38 |
| SLF | stage 2 as reviewed | 32 | 0.210 | 61.09 / 69.57 / 69.96 | 6.08 | 176.26 / 386.98 | 27 |
| SLF | **stage 2 now** | 0 | 0.991 | 1.56 / 2.53 / 2.95 | 0.15 | 4.83 / 15.02 | 30 |
| SC2 | off | 0 | 0.361 | 19.89 / 38.16 / 43.05 | 0.22 | 75.90 / 203.95 | 25 |
| SC2 | stage 1 | 0 | 0.520 | 11.32 / 28.47 / 33.27 | 1.09 | 56.76 / 157.59 | 40 |
| SC2 | stage 2 as reviewed | 0 | 0.974 | 1.16 / 1.85 / 2.17 | 0.32 | 3.54 / 10.10 | 27 |
| SC2 | **stage 2 now** | 0 | 0.990 | 0.24 / 0.64 / 0.74 | 0.12 | 1.20 / 3.37 | 0 |
| SC2W | off | 0 | 0.350 | 20.61 / 38.70 / 43.64 | 0.20 | 77.13 / 206.73 | 23 |
| SC2W | stage 1 | 0 | 0.455 | 10.96 / 31.67 / 37.23 | 1.48 | 64.26 / 176.35 | 37 |
| SC2W | stage 2 as reviewed | 0 | 0.947 | 1.76 / 3.40 / 4.55 | 1.28 | 7.45 / 21.83 | 48 |
| SC2W | **stage 2 now** | 0 | 0.989 | 0.28 / 0.70 / 0.80 | 0.14 | 1.30 / 3.67 | 0 |
| SHT | off | 0 | 0.384 | 19.48 / 34.75 / 36.68 | 0.20 | 63.19 / 176.92 | 22 |
| SHT | stage 1 | 0 | 0.666 | 9.98 / 21.19 / 22.81 | 0.99 | 38.04 / 110.26 | 41 |
| SHT | stage 2 as reviewed | 0 | 0.966 | 1.44 / 2.21 / 2.55 | 0.30 | 4.16 / 11.98 | 21 |
| SHT | **stage 2 now** | 0 | 0.991 | 0.27 / 0.56 / 0.68 | 0.09 | 1.09 / 3.06 | 0 |
| SC3 | off | 5 | 0.554 | 55.07 / 67.96 / 69.77 | 0.53 | 170.70 / 361.18 | 137 |
| SC3 | stage 1 | 0 | 0.572 | 57.14 / 67.14 / 69.51 | 2.31 | 166.44 / 363.91 | 160 |
| SC3 | stage 2 as reviewed | 24 | 0.921 | 3.69 / 33.50 / 41.20 | 7.47 | 72.10 / 210.18 | 178 |
| SC3 | **stage 2 now** | 0 | 0.990 | 1.10 / 2.18 / 2.42 | 0.15 | 3.96 / 12.59 | 91 |
| SC60 | off | 0 | -0.000 | 18.34 / 32.02 / 35.40 | 0.94 | 44.70 / 217.41 | 0 |
| SC60 | stage 1 | 0 | -0.000 | 18.32 / 32.01 / 35.40 | 0.38 | 44.70 / 217.42 | 0 |
| SC60 | stage 2 as reviewed | 0 | -0.000 | 18.18 / 32.01 / 35.42 | 0.27 | 44.70 / 217.37 | 0 |
| SC60 | **stage 2 now** | 0 | 0.988 | 0.28 / 0.48 / 1.72 | 1.68 | 2.09 / 10.24 | 0 |
| SC60n | off | 0 | -0.000 | 18.18 / 32.01 / 35.43 | 2.32 | 44.71 / 217.37 | 0 |
| SC60n | stage 1 | 0 | -0.000 | 18.18 / 32.01 / 35.43 | 2.17 | 44.71 / 217.37 | 0 |
| SC60n | stage 2 as reviewed | 0 | -0.000 | 18.19 / 32.02 / 35.43 | 0.27 | 44.70 / 217.35 | 0 |
| SC60n | **stage 2 now** | 0 | 0.973 | 1.03 / 1.44 / 2.45 | 2.34 | 2.99 / 14.76 | 6 |
| SHH | off | 0 | 0.808 | 9.56 / 15.66 / 17.69 | 0.23 | 29.27 / 82.33 | 72 |
| SHH | stage 2 as reviewed | 1 | 0.954 | 1.02 / 1.33 / 4.64 | 3.09 | 7.60 / 21.49 | 4 |
| SHH | **stage 2 now** | 0 | 0.996 | 0.15 / 0.30 / 0.36 | 0.08 | 0.58 / 1.60 | 0 |

The simulated live-like passes are harder for stage 1 than the owner's recordings (there 4-5 mm median on
the round object), because the desk fills more of the picture. They show that the evidence rule holds
where a start alone does not; they do not predict the live numbers.

**Almost no texture** (`cg_live_without_texture_fuses_nothing_wrong`): with 2-6 matches agreeing on a round
object nothing measures its spin. Those frames are lost (59 of 60, and 49 of 60 at 17 inliers and 10
degrees a frame), and nothing wrong is fused.

## 5. Review

| finding | reproduced on the reviewed code | now | test (fails before) |
| --- | --- | --- | --- |
| High: static matches without a colour pose freeze the pass | yes: the pose fell behind 1 degree a frame, 8 after 8 frames, state Tracking | still matches and unchanged surface do not decide a pose while something moves | `static_matches_without_a_colour_pose_do_not_freeze_the_pass`, scene `cg_sc60_s2_joint` |
| High: the weak-hint guard covers one frame only | yes: frame 1 dropped, frame 2 accepted at the same wrong hint and fused | guard gone; the verdict has no memory of having dropped a frame, and the fall-back needs the same evidence | `a_weak_contradicted_pose_is_never_fused_after_a_drop_either` |
| Medium: the joint cost rewards fewer colour matches | yes: a pose explaining 32 matches cost 0.0331, one explaining 11 cost 0.0147 | unexplained matches cost the full gate, same rows for all | `the_joint_cost_prefers_the_pose_that_explains_more_matches` |

Also pinned: `an_object_that_stops_is_tracked_as_stopped`,
`the_evidence_chooses_between_a_weak_colour_pose_and_the_measured_motion`,
`a_pose_the_colour_contradicts_is_dropped`, `robust_solve_is_not_dragged_by_static_matches`.

**Bounds the first version marked as known-failing**

| bound | result |
| --- | --- |
| SC2, SC2W, SHT: `fused_wrong` 0 | fault, fixed: 27 / 48 / 21 -> 0 |
| SC3: turn ratio in 0.98-1.02 | fault, fixed: 0.990 |
| SC2 register time at most stage 1 + 1.5 ms | fault, fixed: below stage 1 (section 6) |
| Stage 1 on SC2: colour poses read the turn, no more than twice the restarts | fault of the colour solve, fixed for `joint` (asserted in `cg_sc2_s2_joint`); stage 1 itself is left as it was recorded with |
| SC2W stage 1 shows a jump above 3 mm | not a property of that scene; the live-like SLE shows it (5.2 mm, `cg_live_s1_shows_the_defect`) |
| SC2 at most 1.0 degree / 3 mm, SHT at most 1.0 degree over the whole pass | **not met**: 1.20 degrees / 3.37 mm and 1.09 degrees, after 120 degrees of turn |

The last one is not a fit that went astray: started at the true motion in every frame, and nowhere else, it
gives the same poses (`cg_the_truth_as_start_changes_nothing`: SC2 median 0.24 against 0.25 mm, SC3 and SLE
equal). Each keyframe is placed against the ones before it and the small errors add up, about 1 % of the
turn; only recognising an earlier view could remove it. `cg_s2_plan_error_bounds` keeps the bound as a
known limit, with SC3 (3.96 degrees / 12.6 mm after 390 degrees).

**Correction.** Both reports explained the short turn of the colour poses as a "simulator fidelity gap".
That was wrong. Its causes were in the code, each measured by itself: the solve dragged by still matches, the
2 px feature grid, the nearest-sample depth on a round surface, and matching only the newest keyframes.

## 6. Time per frame

Median `slam.register`, one scene at a time on an otherwise idle 6-core sandbox, reviewed build and new
build one after the other, ms:

| scene | stage 1 (new build) | stage 2 as reviewed | stage 2 now |
| --- | --- | --- | --- |
| SC2 | 46.9 (36.4 in the reviewed build, same code path: noise) | 52.2 | 18.6 |
| SC2W | - | 50.8 | 25.2 |
| SHT | - | 48.4 | 19.3 |
| SC3 | 49.6 | 100.1 | 42.2 |
| SLE | 87.2 | 167.5 | 65.6 |
| SLO | 118.3 | 315.9 | 97.1 |

The colour estimate takes 14-19 ms with `joint` against 12-24 ms before (the new colour steps cost 1.4-2.2 ms
on SC2, SHT and SC3). Registration of the live-like passes is still above the 47 ms budget: there every frame is a
keyframe and most need several fits. The saving comes from not running a complete older fit after the
joint one had placed the frame, and from the coarse gates on a quarter of the points. `align_joint` itself costs
0.93 of `align` (`align_joint_bench`).

## 7. Replaying a recorded pass

```
scancraft --replay-pass <project> <pass id> --colour-geometry anchor,edge,joint --colour-diag <csv>
```

Compare with `--colour-geometry anchor,edge` (stage 1); a handheld pass needs `,all-scope`. In the CSV the last
column, `joint_verdict`, says per frame `Decided`, `Followed` (tracked, not fused) or `Dropped`; `fit_start`
names the start that won (`joint`, `joint-velocity`, `joint-current`, `joint-challenge`);
`joint_colour_support` is the number of matches behind the pose. The token `veto` is gone and answers with an
error.

What to look at first: the slow 60-frame pass's late frames (wanted: 90 % under 4 mm), the round object (median
4-5 mm, 90 % under 8 mm), and how many frames are `Dropped`.

## 8. Verification

- Suites, release: slam 125, color 18, pipeline 96 + 49 in its integration tests, app 697 passed
  (`-- --skip discovery`), 0 failed.
- Bit identity with `0462642`: hash of every frame's pose bits and lost / skipped / keyframe flags, 18 runs
  equal (SC3 with the same camera distance in both). Off: SC2, SC3, SC2W, SC60, SXC, SCS, SHH, a Feature turntable pass, a handheld Marker pass; stage 1:
  SC2, SC3, SC2W, SCS, SHH (`all-scope`); `joint` where it must not act: SCS and SXC (cropped), Feature, Marker.
- Scenes: `cargo test --release -p scancraft-pipeline --test colour_geometry -- --ignored cg_`. The scenes run
  side by side as processes with `cg_probe` (`CG_SCENE`, `CG_SPEC`, `CG_FRAMES`, `CG_DUMP`, and `CG_CACHE=<dir>`,
  which keeps rendered frames at about 2 MB each).
- Not run: the scanner, and the owner's recordings.

## 9. Open

- The live check on the owner's recordings; `joint` stays off until then.
- Drift over the keyframe chain (loop closure).
- Register time on fast, weakly textured passes.
- The static guard (S2) and the keyframe database (S5) of the plan are not built.
