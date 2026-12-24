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
- On five scenes like the owner's turntable passes (weak texture, 6-10 degrees a frame, a still desk
  in view, even / uneven / stop-and-go) no frame is lost and 90 % of the frames are within 0.5-1.8 mm.
  Stage 1 and the reviewed stage 2 lose the turn there (40-70 mm).
- On 24 further passes with random settings that were not made for this code, 22 keep every frame. On 12
  more with very little texture or up to 14 degrees a frame, 3 do. In none of the 36 was a frame fused after
  a jump to a wrong pose; what is left is a slow drift, 1-8 mm at the end of most passes and 16 mm in the worst
  (a small object at 350 mm; section 4).
- Off and stage 1 are bit-identical to the code before this rework (section 8).
- `slam.register` takes about a third of the reviewed stage 2's time, and 35-70 % of stage 1's on the
  scenes timed (section 6).
- Not solved: the turn is measured 0.5-3 % short, more on small or far objects; there is no loop closure to
  take it out.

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
- `moving_pose`: when most of the matches a colour pose rests on did not move in the image, it is the desk's
  pose. The matches that did move are then solved by themselves, and the joint fit gets the one of the two
  that explains more of the matches that count.
- A colour keyframe is anchored at the joint pose (`accept_joint`), and only on a decided frame.

**The frame** (`scancraft-slam/src/joint.rs`, `Tracker::joint_frame`):

1. *What moved.* The depth image is compared with that of a keyframe at least 3 degrees or 5 mm back, over
   5x5 pixels. When more than 2 % of the points changed (by 1 mm), unchanged points and still matches on
   unchanged pixels may be background: they do not pull at a pose that does not explain them, do not count in
   the surface misfit, the inlier ratio, the object's centre and size or the surface's information, and do
   not enter the model. The model of the first frame still holds the desk; where the desk is still in place
   it does not count as hiding the object (`background`). When nothing changed, still
   matches count only if there are clearly more of them than the background has been giving (the object
   stopped).
2. *Fits.* A strong colour pose (25 or more supporting matches, 2.5 px or better) is fitted from there. If
   it is weak, missing or its fit is doubtful, the measured motion and the last pose are fitted too, side
   by side. Schedules (surface gates mm / colour gates px): from a colour pose 4, 2 / 6, 4; from the motion or last
   pose 30, 15, 8, 4, 2 / 24, 16, 8, 5, 4; challenger 15, 8, 4, 2 / 16, 8, 5, 4. Gates above 4 mm use every fourth
   point.
   In a fit a match weighs 8 times what it weighs when fits are compared (`fit_weight`): the errors of
   neighbouring surface points are not independent, and the plain sum of thousands of them held back every
   turn by 1-3 %.
3. *Cost.* The same number of surface points and the same matches for every candidate; a match a pose does
   not explain costs the full gate. Explaining more matches can only lower the cost.
4. *Challenge.* When the best fit is doubtful, two more fits start 8 mm to either side of it along the
   direction the measurements see least (the spin of a round object).
5. *Verdict.* **Decided**: no clearly different pose (0.75 degrees or 3 mm) costs nearly as little (within 4
   matches' worth), no strong colour pose contradicts it, and the measurements hold it in every direction
   (`pinned`). The matches count for that only when the pose explains more of them than chance would: three
   standard deviations above 30 % (13 of 20, 21 of 40, 44 of 100), or at least 8 where the pose is within
   10 degrees / 10 mm of where the measured motion leads. Otherwise the surface has to hold the pose alone,
   and counts for less when it fits worse than its noise. Only such a frame may be fused. **Followed**: undecided, but a fit that explains the frame as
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
λ_c = κ · σ_g² / σ_c² (times fit_weight = 8 in a fit);  σ_g = 0.5 mm, κ = 4.0, σ_c = clamp(proposal_rms_px, 1.0, 3.0)
colour Huber h_c = 1.5·σ_c: ρ_c = 1 if |r_c| ≤ h_c else h_c/|r_c|
colour gate per ICP gate: see the schedules in section 2; beyond the gate ρ_c = 0
```

The existing damping `1e-6·trace + 1e-9` is computed from H **after** the colour rows are added, then `solve6`. The `used < 12` check stays on geometry rows only. With `colour = None` nothing is added and `align()` does exactly the same float operations as before (bit-identity test (a)).

**The solve is re-centred.** With colour rows present, the twist is re-centred on the source centroid c (world frame at the guess) with L = clamp(RMS radius, 10, 1000) mm: M = [[I/L, 0], [skew(c)/L, I]], x = M·y, solve (M^T·H·M)·y = M^T·b, then x = M·y. Reason, measured: the Levenberg damping `1e-6·trace(H)` acts on the raw world-origin parametrisation, where a spin about a distant axis has huge leverage (the trace is dominated by the translation rows ~ |c|²), which crushed the colour information in the spin direction by ~40× — the joint fit then moved the pose almost exclusively by translation and left the spin to geometry, exactly the direction the colour rows exist to constrain. Re-centring makes the damping isotropic in pose space. With `colour = None` the re-centring is not applied, so `align()` is untouched. (`ata` accumulates only the upper triangle; any full-matrix transform mirrors first.)

**Diagnostics.** `JointDiag`: colour support and RMS at 4 px, `weak_ratio` (smallest over largest
eigenvalue of the surface's information) and `spin_dir_info_share` (the colour rows' share along that
direction). `surface_info` / `colour_info` in mm at the frame's RMS radius are what `pinned` judges. The noise of the
normals makes even a round surface look as if it held its spin, so surface information counts only above
1 % of its best direction (10 % when the matches do not hold the pose, see section 2).

`JointColourConfig` lists every parameter with its meaning; `--cg-tracker` sets `kappa`, `keep_share`
and `fit_weight`.

## 4. Numbers

Same frames for every row. Object error: how far eight points on the object are from where they should
stay. `fused_wrong`: keyframes more than 2.5 degrees or 8 mm from the truth *since the first frame*, so
drift over a long turn counts. "As reviewed" is commit `0462642`.

- SL*: the live-like passes, 60 frames. SLO 6, SLE 8, SLF 10 degrees a frame, even; SLU 7, uneven (+-30 %);
  SLS 7, stopping dead for 4 frames after every 10. SLE's colour poses have about 25 inliers.
- SC2 0.25 degrees a frame, SC2W with stretches of 8-24 matches, SHT uneven then stop-and-go, SC3 0.75
  degrees over 390 degrees, SC60(n) the box pass (n: 0.8 mm depth noise, about three times the scanner's; 150 frames), SHH handheld
  (stage 2 with `all-scope`).
- SC3 stands at 185 mm now. At 150 mm the vase came nearer than the 100 mm the simulator's depth is
  clamped at, its front became a flat plate, and every tracker lost it there.

| scene | options | lost | turn ratio | object error median / 90 % / max mm | max step mm | max error deg / mm | fused_wrong |
| --- | --- | --- | --- | --- | --- | --- | --- |
| SLO | off | 52 | -0.001 | 40.11 / 45.27 / 51.46 | 9.77 | 66.00 / 227.62 | 4 |
| SLO | stage 1 | 52 | -0.001 | 40.16 / 45.29 / 51.49 | 9.73 | 66.00 / 227.66 | 4 |
| SLO | stage 2 as reviewed | 52 | -0.001 | 40.16 / 45.29 / 51.49 | 9.73 | 66.00 / 227.66 | 4 |
| SLO | **stage 2 now** | 0 | 0.995 | 0.40 / 0.93 / 1.01 | 0.28 | 1.60 / 5.32 | 0 |
| SLE | off | 11 | 0.149 | 52.08 / 69.23 / 69.98 | 4.88 | 177.19 / 387.48 | 48 |
| SLE | stage 1 | 11 | 0.140 | 51.42 / 69.23 / 69.99 | 5.20 | 177.82 / 387.40 | 48 |
| SLE | stage 2 as reviewed | 37 | 0.185 | 42.45 / 65.32 / 67.78 | 4.85 | 151.07 / 387.40 | 22 |
| SLE | **stage 2 now** | 0 | 0.995 | 0.54 / 1.14 / 1.29 | 0.32 | 2.11 / 8.36 | 4 |
| SLU | off | 4 | 0.151 | 52.12 / 69.10 / 70.00 | 5.51 | 179.36 / 386.99 | 50 |
| SLU | stage 1 | 4 | 0.115 | 50.15 / 68.53 / 69.88 | 8.95 | 173.28 / 386.88 | 49 |
| SLU | stage 2 as reviewed | 30 | 0.209 | 51.94 / 68.42 / 69.83 | 5.45 | 172.03 / 386.88 | 24 |
| SLU | **stage 2 now** | 0 | 0.996 | 0.34 / 0.76 / 0.95 | 0.23 | 1.50 / 4.11 | 0 |
| SLS | off | 57 | 0.000 | 6.35 / 45.16 / 45.16 | 6.35 | 59.00 / 203.09 | 0 |
| SLS | stage 1 | 57 | 0.000 | 6.35 / 45.16 / 45.16 | 6.35 | 59.00 / 203.09 | 0 |
| SLS | stage 2 as reviewed | 57 | 0.000 | 6.35 / 45.16 / 45.16 | 6.35 | 59.00 / 203.09 | 0 |
| SLS | **stage 2 now** | 0 | 0.995 | 0.35 / 0.50 / 0.61 | 0.26 | 0.88 / 2.19 | 0 |
| SLF | off | 21 | 0.099 | 51.88 / 69.00 / 69.95 | 7.57 | 175.84 / 386.98 | 38 |
| SLF | stage 1 | 21 | 0.149 | 51.88 / 68.99 / 69.98 | 6.41 | 176.98 / 386.98 | 38 |
| SLF | stage 2 as reviewed | 32 | 0.210 | 61.09 / 69.57 / 69.96 | 6.08 | 176.26 / 386.98 | 27 |
| SLF | **stage 2 now** | 0 | 0.993 | 1.14 / 1.77 / 2.08 | 0.24 | 3.40 / 11.32 | 22 |
| SC2 | off | 0 | 0.361 | 19.89 / 38.16 / 43.05 | 0.22 | 75.90 / 203.95 | 25 |
| SC2 | stage 1 | 0 | 0.520 | 11.32 / 28.47 / 33.27 | 1.09 | 56.76 / 157.59 | 40 |
| SC2 | stage 2 as reviewed | 0 | 0.974 | 1.16 / 1.85 / 2.17 | 0.32 | 3.54 / 10.10 | 27 |
| SC2 | **stage 2 now** | 0 | 0.993 | 0.19 / 0.45 / 0.63 | 0.36 | 1.04 / 2.80 | 0 |
| SC2W | off | 0 | 0.350 | 20.61 / 38.70 / 43.64 | 0.20 | 77.13 / 206.73 | 23 |
| SC2W | stage 1 | 0 | 0.455 | 10.96 / 31.67 / 37.23 | 1.48 | 64.26 / 176.35 | 37 |
| SC2W | stage 2 as reviewed | 0 | 0.947 | 1.76 / 3.40 / 4.55 | 1.28 | 7.45 / 21.83 | 48 |
| SC2W | **stage 2 now** | 0 | 0.992 | 0.19 / 0.54 / 0.80 | 0.33 | 1.29 / 3.52 | 0 |
| SHT | off | 0 | 0.384 | 19.48 / 34.75 / 36.68 | 0.20 | 63.19 / 176.92 | 22 |
| SHT | stage 1 | 0 | 0.666 | 9.98 / 21.19 / 22.81 | 0.99 | 38.04 / 110.26 | 41 |
| SHT | stage 2 as reviewed | 0 | 0.966 | 1.44 / 2.21 / 2.55 | 0.30 | 4.16 / 11.98 | 21 |
| SHT | **stage 2 now** | 0 | 0.995 | 0.18 / 0.36 / 0.60 | 0.28 | 0.98 / 2.65 | 0 |
| SC3 | off | 5 | 0.554 | 55.07 / 67.96 / 69.77 | 0.53 | 170.70 / 361.18 | 137 |
| SC3 | stage 1 | 0 | 0.572 | 57.14 / 67.14 / 69.51 | 2.31 | 166.44 / 363.91 | 160 |
| SC3 | stage 2 as reviewed | 24 | 0.921 | 3.69 / 33.50 / 41.20 | 7.47 | 72.10 / 210.18 | 178 |
| SC3 | **stage 2 now** | 0 | 0.990 | 1.03 / 2.00 / 2.26 | 0.36 | 3.69 / 11.68 | 64 |
| SC60 | off | 0 | -0.000 | 18.34 / 32.02 / 35.40 | 0.94 | 44.70 / 217.41 | 0 |
| SC60 | stage 1 | 0 | -0.000 | 18.32 / 32.01 / 35.40 | 0.38 | 44.70 / 217.42 | 0 |
| SC60 | stage 2 as reviewed | 0 | -0.000 | 18.18 / 32.01 / 35.42 | 0.27 | 44.70 / 217.37 | 0 |
| SC60 | **stage 2 now** | 0 | 0.982 | 0.54 / 0.74 / 1.01 | 0.91 | 1.14 / 5.38 | 0 |
| SC60n | off | 0 | -0.000 | 18.18 / 32.01 / 35.43 | 2.32 | 44.71 / 217.37 | 0 |
| SC60n | stage 1 | 0 | -0.000 | 18.18 / 32.01 / 35.43 | 2.17 | 44.71 / 217.37 | 0 |
| SC60n | stage 2 as reviewed | 0 | -0.000 | 18.19 / 32.02 / 35.43 | 0.27 | 44.70 / 217.35 | 0 |
| SC60n | **stage 2 now** | 0 | 0.961 | 1.09 / 1.57 / 1.66 | 0.42 | 2.21 / 11.05 | 24 |
| SHH | off | 0 | 0.808 | 9.56 / 15.66 / 17.69 | 0.23 | 29.27 / 82.33 | 72 |
| SHH | stage 2 as reviewed | 1 | 0.954 | 1.02 / 1.33 / 4.64 | 3.09 | 7.60 / 21.49 | 4 |
| SHH | **stage 2 now** | 0 | 0.998 | 0.20 / 0.31 / 0.35 | 0.34 | 0.35 / 1.08 | 0 |

The simulated live-like passes are harder for stage 1 than the owner's recordings (there 4-5 mm median on
the round object), because the desk fills more of the picture. They show that the evidence rule holds
where a start alone does not; they do not predict the live numbers.

**Held-out passes.** 36 more live-like passes of 60 frames, drawn to cover the settings, not to suit the
code. The first 24 found five faults that the scenes above do not show: the desk's matches taken for the
object's, the first frame's desk hiding the right pose, the frame's size measured over the desk, and two ways
to pick up a lost pass at a wrong pose (9 of 20 matches agreeing by chance; a surface trusted although it
fitted to 1.4 mm). They are fixed, and these scenes are no longer untouched; the last 12 were only used to
choose the 10 degree / 10 mm tolerance and to find the last of those faults. The name gives degrees a frame,
distance mm, texture contrast, texture cell mm, offset from the axis mm, depth noise mm, turn (0 even, 1
uneven by 50 %, 2 six frames on, five off). Any of them runs with `CG_SCENE=<name>` (section 8).

| pass | lost | turn ratio | object error median / 90 % / max mm | max step mm | worst fused mm |
| --- | --- | --- | --- | --- | --- |
| `H_-6_210_0.3_11_30_0.3_2` | 0 | 0.978 | 1.0 / 2.1 / 2.4 | 0.2 | 2.4 |
| `H_-8_230_0.25_8_25_0.2_0` | 0 | 0.986 | 1.7 / 3.8 / 4.2 | 0.3 | 4.2 |
| `H_-9_220_0.3_10_55_0.2_0` | 0 | 0.986 | 3.1 / 5.1 / 6.0 | 0.4 | 6.0 |
| `H_10_240_0.5_8_35_0.3_2` | 0 | 0.982 | 1.8 / 3.4 / 3.8 | 0.4 | 3.8 |
| `H_12_220_0.5_8_40_0.2_0` | 0 | 0.986 | 3.1 / 5.6 / 6.3 | 0.3 | 6.3 |
| `H_2_250_0.3_9_20_0.5_2` | 0 | 0.985 | 0.5 / 0.8 / 3.2 | 3.2 | 0.9 |
| `H_3_230_0.25_9_40_0.3_0` | 0 | 0.991 | 0.7 / 0.9 / 0.9 | 0.2 | 0.9 |
| `H_5_230_0.22_10_50_0.4_1` | 0 | 0.983 | 1.0 / 2.5 / 2.7 | 0.3 | 2.7 |
| `H_6_230_0.2_10_0_0.3_1` | 0 | 0.985 | 2.0 / 4.0 / 4.3 | 0.6 | 4.3 |
| `H_7_260_0.4_7_10_0.2_0` | 0 | 0.982 | 3.0 / 5.2 / 5.8 | 0.4 | 5.8 |
| `H_8_300_0.5_8_40_0.3_0` | 0 | 0.975 | 3.7 / 6.4 / 7.3 | 0.3 | 7.3 |
| `H_9_250_0.35_8_60_0.3_1` | 0 | 0.986 | 2.9 / 4.9 / 5.4 | 0.3 | 5.4 |
| `H_-10_250_0.45_10_30_0.4_1` | 38 | 0.971 | 1.1 / 2.2 / 2.9 | 0.4 | 2.8 |
| `H_-5_290_0.3_8_0_0.5_1` | 0 | 0.976 | 3.8 / 6.2 / 6.6 | 0.3 | 6.6 |
| `H_-7_280_0.35_9_70_0.4_1` | 0 | 0.981 | 3.5 / 6.3 / 6.8 | 0.6 | 6.8 |
| `H_1.5_240_0.25_9_60_0.3_0` | 0 | 0.990 | 0.5 / 0.8 / 0.9 | 0.6 | 0.9 |
| `H_11_235_0.35_6_50_0.3_0` | 0 | 0.980 | 4.1 / 7.1 / 8.3 | 0.4 | 8.3 |
| `H_4_320_0.4_9_55_0.3_2` | 0 | 0.956 | 1.6 / 2.8 / 3.3 | 0.2 | 3.3 |
| `H_6_200_0.25_12_15_0.2_2` | 0 | 0.984 | 0.6 / 1.4 / 1.7 | 0.3 | 1.7 |
| `H_6_350_0.6_7_-30_0.2_1` | 0 | 0.968 | 8.6 / 14.2 / 15.8 | 0.9 | 15.8 |
| `H_7_215_0.18_9_35_0.2_0` | 0 | 0.991 | 1.3 / 2.4 / 2.7 | 0.2 | 2.7 |
| `H_8_260_0.28_11_-40_0.3_2` | 34 | 0.964 | 2.2 / 3.4 / 5.6 | 0.7 | 3.4 |
| `H_8_330_0.4_8_40_0.2_0` | 0 | 0.977 | 3.7 / 5.8 / 7.0 | 0.5 | 7.0 |
| `H_9_270_0.3_7_45_0.3_0` | 0 | 0.980 | 3.7 / 6.1 / 6.7 | 0.4 | 6.7 |
| *little texture or very fast* | | | | | |
| `H_-12_220_0.3_9_40_0.4_1` | 48 | - | 0.3 / 0.9 / 1.2 | 0.3 | 1.2 |
| `H_-4_250_0.12_9_30_0.3_1` | 59 | - | 0.0 / 0.0 / 0.0 | 0.0 | 0.0 |
| `H_-7_260_0.2_9_-40_0.3_2` | 0 | 0.985 | 3.1 / 4.8 / 5.9 | 0.8 | 5.9 |
| `H_-8_240_0.22_13_35_0.3_2` | 47 | - | 0.5 / 0.5 / 0.6 | 0.2 | 0.6 |
| `H_10_300_0.35_12_50_0.4_0` | 57 | - | 0.0 / 0.1 / 0.1 | 0.1 | 0.1 |
| `H_12_240_0.25_10_20_0.3_0` | 50 | - | 0.2 / 0.5 / 0.5 | 0.2 | 0.3 |
| `H_14_230_0.35_9_25_0.3_0` | 19 | 0.983 | 3.2 / 4.5 / 5.3 | 0.4 | 5.3 |
| `H_5_280_0.2_12_30_0.5_0` | 0 | 0.974 | 2.9 / 4.9 / 5.5 | 0.6 | 5.5 |
| `H_6_240_0.18_10_20_0.3_0` | 0 | 0.986 | 1.8 / 3.2 / 3.5 | 0.3 | 3.5 |
| `H_7_225_0.15_10_45_0.2_0` | 54 | - | 0.1 / 0.3 / 0.3 | 0.1 | 0.0 |
| `H_8_215_0.16_8_10_0.3_1` | 49 | - | 0.5 / 0.5 / 0.6 | 0.4 | 0.6 |
| `H_9_230_0.2_11_30_0.4_1` | 50 | - | 0.2 / 0.2 / 0.5 | 0.7 | 0.5 |

- The error grows slowly in every pass and never by a jump (largest step of a fused frame below 2 mm). Where the
  object is far or small in the picture the colour poses themselves read the turn 2-4 % short, and the joint
  pose follows them: 14 mm at 90 % for the pass at 350 mm.
- A lost pass stays lost when nothing in later frames says clearly where the object is.
- SC60n over 600 frames is lost at frame 239: with 0.8 mm of depth noise the share of the model in front of the
  measured surface creeps up to the 12 % limit. The code before this round's fixes lost it at frame 219 and
  then fused frames 20 mm off.

**Almost no texture** (`cg_live_without_texture_fuses_nothing_wrong`): with 2-6 matches agreeing on a round
object nothing measures its spin. Those frames are lost (52 and 50 of 60), and nothing wrong is fused.

## 5. Review

| finding | reproduced on the reviewed code | now | test (fails before) |
| --- | --- | --- | --- |
| High: static matches without a colour pose freeze the pass | yes: the pose fell behind 1 degree a frame, 8 after 8 frames, state Tracking | still matches and unchanged surface do not decide a pose while something moves | `static_matches_without_a_colour_pose_do_not_freeze_the_pass`, scene `cg_sc60_s2_joint` |
| High: the weak-hint guard covers one frame only | yes: frame 1 dropped, frame 2 accepted at the same wrong hint and fused | guard gone; the verdict has no memory of having dropped a frame, and the fall-back needs the same evidence | `a_weak_contradicted_pose_is_never_fused_after_a_drop_either` |
| Medium: the joint cost rewards fewer colour matches | yes: a pose explaining 32 matches cost 0.0331, one explaining 11 cost 0.0147 | unexplained matches cost the full gate, same rows for all | `the_joint_cost_prefers_the_pose_that_explains_more_matches` |

New faults found on the way, each with a test that fails without its fix:
`a_handful_of_matches_counts_only_where_the_motion_leads`,
`the_moved_matches_have_their_own_pose_when_the_desk_outvotes_them`, scenes `cg_live_held_out_s2_joint` and
`cg_live_lost_pass_is_not_picked_up_wrong`. Also pinned: `an_object_that_stops_is_tracked_as_stopped`,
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
| SHT at most 1.0 degree / 3 mm over the whole pass | met: 0.98 degrees / 2.65 mm (`cg_sht_s2_joint`) |
| SC2 at most 1.0 degree / 3 mm over the whole pass | **just missed**: 1.04 degrees / 2.80 mm after 120 degrees of turn |

The last one, and SC3 with the same bound (3.69 degrees / 11.7 mm after 390 degrees), are not fits that went
astray: started at the true motion in every frame, and nowhere else, they give the same poses
(`cg_the_truth_as_start_changes_nothing`: SC2 median 0.18 against 0.19 mm, SC3 1.01 against 1.03, SLE equal).
The measurements read the turn 0.7 % and 1 % short. An earlier version of this report blamed only the chain of
keyframes. Half of it was the weight of the surface against the matches (`fit_weight`; SLE 1.8 -> 1.1 mm at 90 %,
SLO 2.0 -> 0.9). `cg_s2_plan_error_bounds` keeps the bound as a known limit.

**Correction.** Both reports explained the short turn of the colour poses as a "simulator fidelity gap".
That was wrong. Its causes were in the code, each measured by itself: the solve dragged by still matches, the
2 px feature grid, the nearest-sample depth on a round surface, and matching only the newest keyframes.

## 6. Time per frame

`slam.register`, median / 90 % in ms, one scene at a time on an otherwise idle 6-core sandbox, all three in one
session (the first 120 frames, SC3 80, SLE and SLO 40):

| scene | stage 1 | stage 2 as reviewed | stage 2 now |
| --- | --- | --- | --- |
| SC2 | 30.8 / 42.6 | 44.9 / 62.4 | 16.2 / 35.8 |
| SC2W | 27.0 / 37.7 | 49.7 / 68.2 | 16.5 / 36.7 |
| SHT | 33.3 / 37.6 | 44.8 / 58.1 | 15.8 / 35.4 |
| SC3 | 47.0 / 59.8 | 83.4 / 116.5 | 26.7 / 39.3 |
| SLE | 80.2 / 92.2 | 175.2 / 495.0 | 56.0 / 67.6 |
| SLO | 211.6 / 363.6 | 240.3 / 413.6 | 77.3 / 96.6 |

The colour estimate takes 12-16 ms with `joint` against 12-13 ms before. Registration of the live-like
passes is still above the 47 ms budget: there every frame is a keyframe and most need several fits. It grows
with the surface in view: `H_8_300_0.5_8_40_0.3_0`, with much desk, takes 222 ms (stage 1 218). The saving comes from not running a complete older fit after the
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

- Suites, release: slam 126, color 19, pipeline 96 + 49 in its integration tests, app 697 passed
  (`-- --skip discovery`), 0 failed.
- Bit identity with `0462642`: hash of every frame's pose bits and lost / skipped / keyframe flags, 18 runs
  equal (SC3 with the same camera distance in both). Off: SC2, SC3, SC2W, SC60, SXC, SCS, SHH, a Feature
  turntable pass, a handheld Marker pass; stage 1: SC2, SC3, SC2W, SCS, SHH (`all-scope`); `joint` where it must not act: SCS and SXC (cropped), Feature, Marker.
- Scenes: `cargo test --release -p scancraft-pipeline --test colour_geometry -- --ignored cg_`. The scenes run
  side by side as processes with `cg_probe` (`CG_SCENE`, `CG_SPEC`, `CG_FRAMES`, `CG_DUMP`, and `CG_CACHE=<dir>`,
  which keeps rendered frames at about 2 MB each; delete it afterwards).
  Three ignored tests keep known limits and fail: `cg_s2_plan_error_bounds`, and for stage 1 alone
  `cg_sc2_s1_plan_criteria` and `cg_sc2_s1_restart_budget` (section 5).
- Not run: the scanner, and the owner's recordings.

## 9. Open

- The live check on the owner's recordings; `joint` stays off until then.
- The turn read 0.5-3 % short (matches on small or far objects; loop closure).
- `fit_weight` 8 was chosen on the simulator. With noisier live matches a lower value may be better:
  `--cg-tracker fit_weight=3`.
- Register time on fast, weakly textured passes.
- The static guard (S2) and the keyframe database (S5) of the plan are not built.
