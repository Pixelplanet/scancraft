# Colour + geometry tracking, stage 2 — S3 colour constraints export + `align_joint`, S4 the joint fit in steady tracking, and their S6 replay switches

Job j-20261222-075711-450a, branch `agent/j-20261222-075711-450a` (base `agent/j-20261221-182327-8148`, head `7255748` = stage 1). Builds plan stages **S3 and S4** plus their part of **S6** on top of stage 1 (`docs/reports/2026-12-21-colour-geometry-s1.md`). **S2 (static guard) and S5 (keyframe database) are not built**; where the plan text references them, this report says so. Four brief overrides sit on top of the plan text (section 4); the brief wins where they differ.

## 1. What was built

- **S3, library.** `crates/scancraft-slam/src/colour_constraints.rs` (new): `ColourObservation`, `ColourConstraints` (all deduplicated matches, the scaled camera, `proposal: Option<Transform>`, support/RMS, pass-median support), `residual_px`, `support`, `confident`. `crates/scancraft-slam/src/point_to_plane.rs`: `align_joint` with `ColourTerms`, `JointDiag` (`colour_support`, `colour_rms_px`, `weak_ratio`, `spin_dir_info_share`), `JointResult { geometry, diag, cost }`, and an own-code cyclic Jacobi 6×6 eigensolver (`jacobi6`). `align()` is bit-identical to before (test (a): pose, inliers, rmse exactly equal, f32 `==`, on three scenes). `pivot_diff` (plan §3.2) lives in `scancraft_slam` and is used by every stage-2 pose comparison.
- **S3, plumbing.** `ColorTracker` keeps `last_corrs`/`last_camera`/`proposal` and exports `last_constraints(pass_median_support)`; `TrackKeyframe` gains `id`, `Corr` gains `keyframe`. `ColorPoseEstimator` exports the constraints when the joint stage is armed and the pass has no capture volume — **before** the `pose?` early return, so a frame without a colour pose still hands its matches over (brief item 1). `PoseEstimator::colour_constraints()` (default `None`); `run_with` sets them on the tracker between the estimate and `set_frame_context`; slam clears them in `register_with` after `register()` and in `set_frame_context`, like the hint.
- **S4, tracker.** `TrackerConfig.joint_colour: JointColourConfig` (section 3), tracker setters `set_joint_colour` / `set_joint_veto` / `set_colour_constraints`, `FitDiag` gains `joint: Option<JointDiag>` and `colour_disagreed: bool`, and `register()` gains the joint block (section 4): J1 from the proposal, J2 from the velocity start, geometry judged alone exactly as the legacy chain judges it, `colour_agrees`, the veto, and the weak-hint guard (brief item 3) with its `weak_hint_drops()` counter. Relocation, the challenge, `locate_step`, `seeded_start` and the confirming/returning paths keep the old code unchanged. Prof span `cg.joint` wraps the joint block.
- **S4, pipeline arming.** `ColourGeometryOptions` gains `joint` and `veto_geometry_only`; `parse` accepts the tokens `joint`, `veto`, `all-scope` (and still refuses the unbuilt `guard`, `cgate`, `db`). Per frame in `run_with`: `joint_now = cg.joint && scope_ok && no_volume && colour_pose`, `veto_now = cg.veto_geometry_only && scope_ok && no_volume && colour_pose && accepted_frames >= 30` (the plan's static-guard half does not exist — S2 is not built). Scope mirrors the stage-1 review finding F4: the options act only on plain Color passes (`colour_geometry_for` returns off for every other tracking mode and, at scope Turntable, for non-turntable modes), and `no_volume` keeps capture-volume (cropped/supported) passes bit-identical.
- **S6 part.** `--cg-tracker key=value,...` on the replay CLI (`kappa`, `keep_share`; unknown keys refused), applied through the existing replay tuning closures; six new columns at the **end** of `colour_diag.csv` after `state`: `joint_colour_support, joint_colour_rms_px, joint_weak_ratio, joint_spin_dir_info_share, colour_disagreed, weak_hint_drop`.
- **Simulator.** `MockMotion.weak_texture: Option<WeakTexture>` (opt-in, default bit-identical — the driver's default-scene hash test stays green) and the **SC2W** scene (section 5); the harness gains the owner's object-error metric (`object_errors`: mean distance of eight vase surface points from where they should stay in the world, aligned at the first tracked frame), the single-frame step, `match_runs`, and the S4 counters (`colour_disagreed`, `weak_hint_drops`).
- **Deliberately unchanged:** `ColourGeometryOptions::recommended()` stays anchor+edge, so capture version 1 (`for_capture_version(1) = recommended()`) replays exactly what stage 1 produced; `worker::COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES` stays **0**; `PoseHint` and `TrackingStatus` gain no field (grep-verified).

## 2. The maths of the joint rows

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
colour gate per ICP gate (30, 15, 8, 4, 2 mm): [16, 16, 8, 4, 4] px, last value reused; beyond the gate ρ_c = 0
```

The existing damping `1e-6·trace + 1e-9` is computed from H **after** the colour rows are added, then `solve6`. The `used < 12` check stays on geometry rows only. Live rms 1.3–1.7 px gives λ_c ≈ 0.35–0.6 mm²/px². With `colour = None` nothing is added and `align()` does exactly the same float operations as before (bit-identity test (a)).

**Deviation from the plan text — the solve is re-centred.** With colour rows present, the twist is re-centred on the source centroid c (world frame at the guess) with L = clamp(RMS radius, 10, 1000) mm: M = [[I/L, 0], [skew(c)/L, I]], x = M·y, solve (M^T·H·M)·y = M^T·b, then x = M·y. Reason, measured: the Levenberg damping `1e-6·trace(H)` acts on the raw world-origin parametrisation, where a spin about a distant axis has huge leverage (the trace is dominated by the translation rows ~ |c|²), which crushed the colour information in the spin direction by ~40× — the joint fit then moved the pose almost exclusively by translation and left the spin to geometry, exactly the direction the colour rows exist to constrain. Re-centring makes the damping isotropic in pose space. With `colour = None` the re-centring is not applied, so `align()` is untouched. (`ata` accumulates only the upper triangle; any full-matrix transform mirrors first.)

**Scoring and diagnostics.** Geometry is scored as now (inliers, ratio, rmse at the 2 mm gate). Colour support and rms come from `support(final pose, 4 px)`. `JointResult.cost` = (Σ_geo r² + λ·Σ_col w·r²) / (n_geo + n_col) at the final pose — the normalised joint cost the weak-proposal start comparison uses (brief item 2). `weak_ratio` = λ_min/λ_max of the re-centred geometric Hessian of the last iteration (own-code cyclic Jacobi 6×6, ≤ 50 sweeps, deterministic stop); `spin_dir_info_share` = the share of the total information (geometry + colour) along the weakest geometric eigenvector that comes from colour. Both are logging/diagnostic only (test (h) pins the eigensolver: reconstructs random SPD matrices to < 1e-10·trace, V orthonormal, eigenvalues sorted).

**Tests (a)–(h)** all pass in `point_to_plane.rs`'s test module: (a) bit identity; (b) Jacobian; (c) null direction — a cylinder r 40 mm whose spin geometry cannot see: geometry-only spin error 3 ± 0.3°, joint < 0.15°, translation < 0.3 mm, colour_support ≥ 55, weak_ratio < 1e-3; (d) plane slide (10, 6) mm: joint error < 0.3 mm, geometry-only > 9 mm; (e) 30 % outliers at 20–80 px: joint spin error < 0.2°; (f) box corner with colour biased 3 px: joint translation error < 0.3 mm (geometry wins where strong); (g) cross-check against the linearised MAP form `d* = (H_g + λH_c)⁻¹ λH_c x_c` within 0.02° / 0.05 mm; (h) `jacobi6`.

## 3. Parameter values (every one)

`JointColourConfig` defaults (`crates/scancraft-slam/src/lib.rs`):

| parameter | value | meaning |
| --- | --- | --- |
| `sigma_geo_mm` | 0.5 | geometry noise σ_g in λ_c |
| `kappa` | 4.0 | colour weight κ in λ_c = κ·σ_g²/σ_c² |
| `sigma_px_min` / `sigma_px_max` | 1.0 / 3.0 | clamp of σ_c = proposal_rms_px |
| `huber_sigmas` | 1.5 | colour Huber threshold h_c = 1.5·σ_c |
| `gates_px` | [16, 16, 8, 4, 4] | colour gate per ICP gate (30/15/8/4/2 mm), last reused |
| `support_gate_px` | 4.0 | gate for `support()` in `colour_agrees` and the weak-hint guard |
| `keep_share` | 0.75 | required share of the proposal's support |
| `min_support` | 15 | minimum colour support with a proposal |
| `rms_factor` / `rms_floor_px` | 1.5 / 2.5 | rms ≤ max(floor, factor·proposal_rms) |
| `weak_proposal_inliers` | 25 | below this a proposal is weak (brief item 2) |
| `min_support_no_proposal` | 8 | minimum colour support without a proposal (brief item 1) |
| `weak_hint_apart_deg` / `_mm` | 0.75 / 3.0 | pivot distance above which the weak-hint guard compares the two legacy results (brief item 3) |
| `weak_hint_clear_share` | 0.10 | "clearly better" = best > other AND best ≥ 1.1·other |

Wiring constants: constraints exported from **≥ 8 matches** (with or without a pose); without a proposal `proposal_rms_px = 2.0` (middle of the σ_c clamp), `proposal_support = 0`, `confident()` false; `pass_median_support` = running median of the proposal support over the last 50 handed-over frames; `confident()` = support ≥ max(0.6·pass_median, 20) && rms ≤ 2.5. Arming (section 1): `joint_now`, `veto_now` as above; steady state only (`!confirming && !returning && !recovery_only && state != Lost && !locating`). J2 runs only when its start differs from the proposal by > 0.2° or > 1 mm (pivot). `--cg-tracker` exposes `kappa` and `keep_share`.

## 4. The four brief overrides and how each is implemented

1. **Colour rows without a colour pose.** `ColourConstraints.proposal` is `Option<Transform>`. The pipeline exports the constraints before the `pose?` early return in `ColorPoseEstimator::estimate`, so a frame with 8–19 matches (no RANSAC pose) still hands its matches to the joint fit; J2 (velocity start) is then the only start and uses the same gates and Huber weights. Without a proposal `colour_agrees` becomes: ≥ 8 observations within 4 px of the joint pose **and** at least as many as at the velocity start.
2. **Weak proposals are no blind start.** Below `weak_proposal_inliers` (25) both J1 (proposal) and J2 (velocity) run and the better `JointResult.cost` (geometry + colour terms at the final pose, normalised by the rows used) wins among the fits that pass the gates — not the first that passes. With a strong proposal the plan's order holds: J1 first, break on pass, J2 only if J1 fails and the starts differ.
3. **The legacy fall-back must not reintroduce the jumps.** When both joint fits fail and the legacy chain accepted the **hint** start that came from a weak proposal (hint pose == proposal pose within 0.05°/0.05 mm pivot, support < 25), the velocity start also runs; if the two results are more than 0.75° or 3 mm (pivot) apart, the one with more combined support (geometry inliers + colour observations within 4 px) wins if it is clearly better (≥ 10 %); if neither is clearly better the frame is **dropped** (`reject_registration`, nothing fused) and counted in `weak_hint_drops()`. Only with `joint` on; with it off everything is bit-identical. The counter is exported per frame as the `weak_hint_drop` CSV column and reported per scene in the harness.
4. **SC2W** — section 5.

## 5. The SC2W scene (brief item 4)

SC2W = SC2 (smooth vase on a turntable, 0.25°/frame, forced NoSupport) with `MockMotion.weak_texture = Some(WeakTexture { period_deg: 30.0, width_deg: 3.0, start_deg: 10.1, contrast: 0.79 })`: inside angle windows of 3° every 30° of turntable angle, the vase dots' contrast is scaled by 0.79 (the existing `texture_contrast` path), opt-in and default bit-identical. At 0.25°/frame a window lasts 12 frames and recurs every 120 frames: windows at frames 42–53, 162–173, 282–293, 402–413 of a 480-frame pass.

**Mechanism choice (deviation from the brief's example):** a material-fixed azimuth contrast profile cannot produce 10–15-frame stretches — the camera sees ~140° of the vase's azimuth at once, so any azimuth profile washes out a large share of the visible dots for most of the pass. Indexing the washout by turntable angle makes a narrow stripe sweep across the visible face for exactly width/step frames.

**Measured.** Matches inside the windows: 16–23 (brief band 8–24 ✓), mixing no-pose frames (inliers < 20) and weak 20–23-inlier poses — both live regimes of the brief. Static floor (contrast 0): 0–5 matches, so the scene cannot produce the live jumps' *biased* weak poses (section 9). Match-band runs (8–24 matches) of 10–15 frames materialise at windows 1 and 4 at the stage-1 and stage-2 option sets — measured stage 1: runs (39, 12) and (402, 14); stage 2: (40, 11) and (402, 14). At baseline the tracker keeps one keyframe per frame, so inside a window it matches against keyframes that are themselves washed out (same dots, same appearance) and the matches stay above the band — measured baseline runs [(42, 12), (408, 1)]. Windows 2–3 show only scattered short runs at every option set. The band test asserts ≥ 2 stretches of 10–15 frames at the stage-1 and stage-2 option sets, where the brief's defect and fix are measured, and documents the baseline behaviour in its comment.

## 6. Numbers

**SC2W (brief item 4's scene, 480 frames, single-threaded release).** Object error = the owner's metric (mean distance of eight vase surface points from where they should stay in the world); max step = largest single-frame change of that error.

| config | turn ratio | object err med / p90 / max mm | max step mm | lost | fused_wrong | ms register | fit starts |
| --- | --- | --- | --- | --- | --- | --- | --- |
| baseline (off) | 0.350 | 20.61 / 38.70 / 43.64 | 0.20 @404 | 0 | 23 | 38.16 | hint-dominated (Prior 469) |
| stage 1 (anchor,edge) | 0.455 | 10.96 / 31.67 / 37.23 | 1.48 @238 | 0 | 37 | 33.51 | hint=376, velocity=103, start_world=1 |
| stage 2 (anchor,edge,joint) | **0.947** | **1.76 / 3.40 / 4.55** | **1.28 @415** | 0 | 48 | 45.86 | joint=303, joint-velocity=160, hint=5, velocity=11, start_world=1 |

Stage 2 cuts the object error median 20.61 → 1.76 mm (stage 1: 10.96) and holds the max single step at 1.28 mm — **the brief's ≤ 1.5 mm bound is met** (`cg_sc2w_s2_steps_bounded` passes). The joint fit takes 463 of 480 frames. Two bounds are asserted as known-failing (section 9): stage 1 shows no jump > 3 mm (max 1.48 mm) and stage 2 still fuses 48 wrong frames.

**The S4 scene table** (`cg_s4_scene_table`, every cg_ scene at baseline / stage 1 / stage 2, same process, single-threaded release; SC2's rows were measured while the app suite was still running, all other rows on an idle machine — metric numbers are deterministic and load-independent, only the ms columns of the SC2 rows carry load noise). Stage 2 = `anchor,edge,joint` (SHH: `anchor,edge,joint,all-scope`; SCS is cropped, so every switch stays disarmed there by the F4 scoping).

| scene | config | turn ratio | max err ° / mm | fused_wrong | lost | object err med / p90 / max mm | max step mm | ms pose | ms register | fit starts | disagreed / weak-drops |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| SC2 | base | 0.361 | 75.90 / 203.95 | 25 | 0 | 19.89 / 38.16 / 43.05 | 0.22 | 17.54 | 35.38 | hint=479, sw=1 | 0 / 0 |
| SC2 | S1 | 0.520 | 56.76 / 157.59 | 40 | 0 | 11.32 / 28.47 / 33.27 | 1.09 | 18.14 | 38.53 | hint=389, vel=90, sw=1 | 0 / 0 |
| SC2 | S2 | **0.974** | **3.54 / 10.10** | 27 | 0 | **1.16 / 1.85 / 2.17** | **0.32** | 10.76 | 47.25 | joint=294, jv=179, vel=6, sw=1 | 1 / 0 |
| SC3 | base | 0.554 | 108.22 / 222.63 | 86 | 160 | 20.91 / 55.83 / 56.71 | 0.69 | 9.37 | 29.60 | hint=357, vel=1, current=1, sw=1 | 0 / 0 |
| SC3 | S1 | 0.563 | 101.39 / 202.64 | 85 | 160 | 22.09 / 52.84 / 54.17 | 0.84 | 9.75 | 30.75 | hint=190, vel=168, current=1, sw=1 | 0 / 0 |
| SC3 | S2 | **0.976** | **29.43 / 75.41** | 114 | 153 | **2.91** / 17.45 / 17.78 | 2.00 | 9.19 | 44.79 | joint=128, jv=205, vel=28, hint=3, current=2, sw=1 | 23 / 1 |
| SHT | base | 0.384 | 63.19 / 176.92 | 22 | 0 | 19.48 / 34.75 / 36.68 | 0.20 | 9.76 | 28.61 | hint=479, sw=1 | 0 / 0 |
| SHT | S1 | 0.666 | 38.04 / 110.26 | 41 | 0 | 9.98 / 21.19 / 22.81 | 0.99 | 9.71 | 30.16 | hint=392, vel=87, sw=1 | 0 / 0 |
| SHT | S2 | **0.966** | **4.16 / 11.98** | 21 | 0 | **1.44 / 2.21 / 2.55** | **0.30** | 10.84 | 47.25 | joint=348, jv=127, vel=4, sw=1 | 2 / 0 |
| SC60 | base | 0.000 | 179.67 / 571.37 | 0 | 0 | — | — | 13.86 | 143.21 | fixed=211, hint=388, sw=1 | 0 / 0 |
| SC60 | S1 | −0.000 | 179.70 / 571.58 | 0 | 0 | — | — | 13.25 | 160.04 | fixed=8, hint=591, sw=1 | 0 / 0 |
| SC60 | S2 | −0.000 | 179.70 / 571.58 | 0 | 0 | — | — | 11.47 | 227.35 | joint=599, sw=1 | 0 / 0 |
| SC60n | base | 0.000 | 179.68 / 571.53 | 0 | 0 | — | — | 13.09 | 177.02 | fixed=191, hint=408, sw=1 | 0 / 0 |
| SC60n | S1 | −0.000 | 179.70 / 571.59 | 0 | 0 | — | — | 12.93 | 202.97 | fixed=9, hint=590, sw=1 | 0 / 0 |
| SC60n | S2 | −0.000 | 179.70 / 571.59 | 0 | 0 | — | — | 15.43 | 383.14 | joint=599, sw=1 | 0 / 0 |
| SCS | base | 0.662 | 42.75 / 120.79 | 77 | 0 | 9.02 / 10.71 / 25.51 | 0.84 | 7.76 | 12.65 | fixed=56, hint=340, vel=83, sw=1 | 0 / 0 |
| SCS | S1 | 0.662 | 42.75 / 120.79 | 77 | 0 | identical | identical | 6.74 | 10.90 | identical | 0 / 0 |
| SCS | S2 | 0.662 | 42.75 / 120.79 | 77 | 0 | identical | identical | 7.67 | 12.59 | identical | 0 / 0 |
| SHH | base | 0.808 | 29.27 / 82.33 | 72 | 0 | 9.56 / 15.66 / 17.69 | 0.23 | 11.20 | 34.22 | hint=299, sw=1 | 0 / 0 |
| SHH | S1 | 0.808 | 29.27 / 82.33 | 72 | 0 | identical (scope Turntable = off on handheld) | identical | 11.45 | 35.67 | identical | 0 / 0 |
| SHH | S2 (all-scope) | **0.954** | **7.60 / 21.49** | **4** | 1 | **1.02 / 1.33 / 4.64** | 3.09 | 11.33 | 63.26 | hint=185, joint=95, jv=17, imu=1, sw=1 | 185 / 1 |

(sw = start_world, jv = joint-velocity. SCS base/S1/S2 are bit-identical — asserted by `cg_scs_s2_bit_identical`, which passes; SHH base/S1 likewise, asserted in `cg_shh_s2_joint_all_scope`.)

**What the table shows.** On every NoSupport vase scene the joint fit transforms the pass: the turn ratio lands at 0.95–0.98 where baseline and stage 1 sat at 0.35–0.67, and the object-error median drops to 1.0–2.9 mm from 10–22 mm. The mechanism is visible in the fit-start histograms: the joint fit (J1 + J2) takes 473 of 480 frames on SC2, 475 on SHT, 463 of 480 on SC2W and 333 of 520 on SC3, where stage 1 let the legacy hint start decide nearly every frame. SC2's plan ratio bound [0.97, 1.03] is **met for the first time** (0.974; stage 1 could not meet it at 0.520). SC60/SC60n stay frozen at this framing (stage-1 report §6: the box framing gives colour no turn to see, prop 0.000) — the joint fit takes every frame there and converges to the same pose the legacy chain found, so stage 2 neither fixes nor breaks those scenes; their stage-1 bounds (lost ≤ baseline, ratio within 0.01, fused_wrong unchanged) all hold. SCS stays bit-identical (cropped → switches disarmed). SHH at scope All improves on every error metric (fused_wrong 72 → 4) but the joint fit takes only 112 of 300 frames there; on the other 185 the legacy hint start is accepted with `colour_disagreed` set (veto off — section 9).

**Bench** (`crates/scancraft-slam/examples/align_joint_bench.rs`, 3000 surfels + 200 observations, both fits started from the same wrong guess so neither breaks early): `align` 3.86 ms, `align_joint` with colour 3.57 ms → **ratio 0.92–0.93, bound ≤ 1.10 met** — the colour rows add little next to the geometry rows (the ratio is within noise of 1.0; the first version of the bench was unfair — target == source let `align` break early — and was fixed by starting both fits from the same wrong guess).

## 7. Timings

Median `slam.register` per frame, same run, baseline → stage 1 → stage 2 (table above): SC2 35.38 → 38.53 → 47.25 ms; SC3 29.60 → 30.75 → 44.79; SHT 28.61 → 30.16 → 47.25; SC60 143.21 → 160.04 → 227.35; SC60n 177.02 → 202.97 → 383.14; SCS 12.65 → 10.90 → 12.59 (bit-identical runs, differences are noise); SHH 34.22 → 35.67 → 63.26; SC2W 38.16 → 33.51 → 45.86 (second run: 35.22 → 48.16 for S1 → S2). SC2 was re-measured in a second same-run triple on a quieter machine (only one other suite concurrent): **30.95 → 34.03 → 45.09 ms**, metric numbers identical — the table's SC2 rows carry the load noise, the deltas do not. `color_estimate_ms` is untouched by the joint stage (it runs before registration): SC2 17.54 → 18.14 → 10.76 ms (the drop is stage-1 keyframe spacing, not the joint fit).

**The plan's cost bound — median `slam.register` on SC2 ≤ stage 1 + 1.5 ms in the same run — is NOT met** (+8.7 ms on SC2 in the table run, +11.1 ms in the quieter re-run; +14.0 on SC3, +17.1 on SHT, +29.3 on SHH, +67.3/+180.2 on SC60/SC60n, +12.4 on SC2W). Reported honestly, with what is measured and what is hypothesis:

- The bench (`align_joint_bench`) shows `align_joint` itself is not slower than `align` on the same target (ratio 0.92–0.93): the colour rows are cheap next to the geometry rows.
- The cost is that the joint path **runs a full coarse-to-fine fit on frames where the legacy chain's first passing start was cheaper**, and on weak-proposal frames it runs **both** starts (brief item 2). On SC2 the median proposal support is 24 inliers — below `weak_proposal_inliers` 25 — so most frames run J1 *and* J2; the fit histogram shows joint=294 + joint-velocity=179.
- Likely secondary driver (hypothesis, not profiled): when the colour and geometry terms disagree, the combined update stays above the iteration loop's early-break threshold (`|ω| < 1e-5 rad && |dt| < 1e-3 mm`) longer, so more iterations per gate run. On the degenerate SC60 scenes (frozen framing, terms fighting) this is worst — hence +40…90 % there.
- Against the owner's ~47 ms/frame live budget: the simulator clouds are larger than the live passes' (SC60's register is 143 ms even at baseline), so the absolute numbers do not transfer; the *relative* cost does. The `cg.joint` prof span wraps the joint block, so the owner's live replays measure the real cost per frame in `colour_diag.csv`-era tooling. If the cost is too high live, the cheapest lever is `weak_proposal_inliers` (fewer both-start frames) via a config change, or running J2 only when J1's cost is within a margin — not built here.

SC2W's ms come from two runs (the first while the app suite was still running, the second with one other suite concurrent): register 38.16 → 33.0–35.2 → 45.9–48.2 ms — load noise of ±2 ms, metric numbers identical across runs (the simulator is deterministic). The stage-2 delta on SC2W is +12…15 ms over stage 1: every weak-window frame runs both joint starts there, the worst case for the cost.

## 8. Replay switches (the S6 part built here)

- `--replay-pass ... --colour-geometry <spec>` (stage 1) now also accepts `joint`, `veto`, `all-scope`; e.g. `--colour-geometry anchor,edge,joint`.
- `--cg-tracker kappa=…,keep_share=…` overrides the joint weights through the existing replay tuning closures; unknown keys are refused with an error (unit test `cg_tracker_spec_parses_and_refuses_unknown_keys`).
- `colour_diag.csv` gains six columns at its end (after `state`): `joint_colour_support`, `joint_colour_rms_px`, `joint_weak_ratio`, `joint_spin_dir_info_share`, `colour_disagreed`, `weak_hint_drop` (the tracker's cumulative counter diffed per frame). Old columns are untouched, so stage-1 CSV tooling keeps working.
- Capture records are **not** extended here: `colour_geometry_version` stays absent/0 for new passes (`COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES = 0`), and version 1 still maps to `recommended()` = anchor+edge, so every existing record replays bit-identically. The owner A/B is `--colour-geometry anchor,edge` (stage 1) vs `--colour-geometry anchor,edge,joint` (stage 2) on the same recording.

## 9. What failed / known-failing bounds (asserted as such, not weakened)

Every unmet bound below is asserted in the tree as a `#[ignore = "known failing: …"]` test carrying the measured values, so the gap stays visible instead of being silently relaxed:

| bound | measured | test |
| --- | --- | --- |
| SC2W stage 1 must show an accepted single-frame step > 3 mm | max step **1.48 mm** @238 (480 frames) | `cg_sc2w_s1_jump_bound` |
| SC2W stage 2 must fuse nothing wrong (fused_wrong = 0) | **48** fused_wrong, max err 7.45° / 21.83 mm | `cg_sc2w_s2_fused_wrong_bound` |
| SC2 stage 2: max err ≤ 1.0° / ≤ 3 mm, fused_wrong = 0 | 3.54° / 10.10 mm, 27 (base 75.90° / 203.95 mm / 25; S1 56.76° / 157.59 mm / 40) | `cg_sc2_s2_plan_error_bounds` |
| SC3 stage 2: turn ratio ∈ [0.98, 1.02] | **0.976** (base 0.554, S1 0.563) | `cg_sc3_s2_plan_ratio_bound` |
| SHT stage 2: max err ≤ 1.0°, fused_wrong = 0 | 4.16°, 21 (base 63.19° / 22; S1 38.04° / 41) | `cg_sht_s2_plan_error_bounds` |
| plan cost bound: SC2 register ≤ S1 + 1.5 ms | +8.7…11.1 ms over two same-run triples (section 7) | printed by `cg_sc2_s2_joint`, discussed in §7 |

**Why the SC2W stage-1 jump bound is not met (measured, with the likely mechanism labeled):** the matches that survive the washout are vase dots fixed on the object, so the weak poses are *unbiased*; geometry — which sees the turn through the offset vase — corrects them, and the defect shows as smooth drift (stage-1 ratio 0.455, object error growing through and after the windows), not as jumps. The live jumps need *biased* weak poses (matches dominated by static structure); SC2W's static floor is 0–5 matches (measured at contrast 0), so it cannot produce them. A scene with static-dominated weak matches is the missing piece for reproducing the live jump mechanism in the simulator.

**Why the SC2W stage-2 fused_wrong bound is not met:** the residual error is turn *under-read* about the platter axis (ratio 0.947 → ~6.4° over the pass's 120° of truth turn; the 21.8 mm error translation matches the camera's ~150 mm distance from the axis), accumulating inside the weak windows where the colour rows are few — the joint fit cannot constrain a direction no row constrains. Stage 1 is worse on every other measure (ratio 0.455, object median 10.96 mm against 1.76 mm), so the bound is asserted as known-failing rather than met by weakening the scene.

**Why the per-scene error bounds are not met:** same root cause as stage 1's simulator fidelity gap (stage-1 report §6) plus the weak-window under-read above — the simulator's NoSupport colour view under-reads the turn (proposals 0.35–0.55 where live C2 over-reads 1.44×), and the joint fit can only recover what the rows measure. The improvements are an order of magnitude (SC2 max err 75.90° → 3.54°), but the plan's absolute thresholds (1.0° / 3 mm / 0) were written expecting proposals that read ≈ 1.0.

**SC3 mixed result, reported honestly:** fused_wrong rises 86 → 114 and the max single step reaches 2.00 mm @255 (baseline 0.69 mm) even as the ratio (0.976), max err (108.22° → 29.43°) and object median (20.91 → 2.91 mm) improve strongly and lost falls 160 → 153. The fast scene's weak frames still jump occasionally; `colour_disagreed` fired on 23 frames and the weak-hint guard dropped 1.

**SHH at scope All:** the joint fit takes only 112 of 300 frames; on 185 frames the joint fits fail and the legacy hint start is accepted with `colour_disagreed` set (recorded, not vetoed — the veto is off by default). With `veto` on, those frames would be *dropped* instead (lost), which is the owner's rule "never fuse at a guessed pose" taken literally — at the cost of many lost frames on a handheld pass. The max single step is 3.09 mm at the last frame. This is the scene to watch on the live handheld replays, with `--colour-geometry anchor,edge,joint,veto,all-scope` as the A/B.

## 10. Deviations from the plan (complete list)

1. **`recommended()` unchanged** (anchor+edge, no joint): capture version 1 must keep replaying bit-identically to stage 1; the joint stage is reachable through `parse` and the replay CLI. The plan's "version 1 = recommended() = anchor, edge, guard, joint" is not implementable without S2 (guard), which this job does not build.
2. **Re-centred joint solve** (section 2): the plan's raw world-origin parametrisation let the Levenberg damping crush the colour information in the spin direction ~40× (measured); the re-centring is applied only when colour rows are present, so `align()` is bit-identical.
3. **SC2W washout indexed by turntable angle**, not a material-fixed azimuth profile (section 5) — the brief's example cannot produce 10–15-frame stretches at this framing.
4. **Veto condition**: the plan's `static guard active || turntable_state == Cropped` cannot exist (S2 not built; Cropped passes are kept bit-identical by the F4 scoping, so the veto would never arm there anyway). Implemented as `accepted_frames_this_pass >= 30` only, off by default.
5. **`JointResult` carries `cost`** (not in the plan's API sketch) for the brief item 2 comparison; `ColourTerms` carries `support_gate_px` for the same reason.
6. **Prof spans**: only `cg.joint` is added; `cg.static_mask`/`cg.purge` (S2) and `cg.guided_match` (S5) are not built.
7. The plan's S4 test list item "a copy of `color_tracking_carries_a_symmetric_textured_object` with `recommended()`, bounded at < 2 deg (today < 10)" cannot move on that scene: it is **cropped** (the turntable filter finds its support, region radius 117.5 mm), and the stage-1 review finding F4's scoping — which postdates the plan text — keeps every colour-geometry switch disarmed on a capture-volume pass. Measured: base / `anchor,edge` / `anchor,edge,joint` all give error 6.12 deg / 36.22 mm, bit-identical. The copy exists as `color_tracking_carries_a_symmetric_textured_object_with_colour_geometry_switches` and pins exactly that (plus the carry asserts); the plan's < 2 deg bound is unreachable there by design, not by weakness. The other list items (`mock_turntable` Color tests, `without_turntable_mode_the_static_table_holds_the_pose_still`, `tracking_gates` Color tests) pass unchanged in the workspace run (section 12).

## 11. What this predicts for the owner's live checks

The owner's live measurements showed stage 1 fixed the feedback loop and what remained was **single jumps at weak-colour frames**: 20–24-inlier proposals (rms 1.6–2.1 px) used as the first ICP hint (C60: one accepted 18.8 mm step; C2: 5.2/4.9/3.7 mm steps), and 11–19-match frames with no colour pose sliding 1–3 mm/frame on the round object. Stage 2 targets exactly those two regimes:

1. **Weak proposals (20–24 inliers)** now run both starts and the better joint cost wins (brief item 2), and the legacy fall-back cross-checks a weak hint start against the velocity start, dropping the frame when neither explains it (brief item 3). On the simulator this is what holds SC2W's max step at 1.28 mm and SC2's at 0.32 mm.
2. **No-pose frames (11–19 matches)** now hand their matches to the joint fit as colour rows from the velocity start (brief item 1) instead of sliding geometry-only.

What to watch on the live replays (`--replay-pass <project> <id> --colour-geometry anchor,edge,joint --colour-diag <csv>`, A/B against `anchor,edge`):

- **The jump frames themselves**: C60's 18.8 mm step frame and C2's 5.2/4.9/3.7 mm steps should either take a joint start or be dropped (`weak_hint_drop` column = 1, state Lost for that frame, nothing fused). The owner's rule is "never fuse at a wrong pose; drop the frame instead" — the guard implements exactly that, and `weak_hint_drops` counts how often it fires.
- **`colour_disagreed`**: frames where the legacy chain accepted a pose the colour observations disagree with. On the simulator this is rare on turntable scenes (0–23) but common on the handheld scene (185 of 300) — if live handheld passes show the same, the `veto` token is the follow-up (it drops those frames instead; expect more lost frames).
- **The cost**: `cg.joint` prof span and the register ms column; section 7's relative costs are the predictor, the live absolute is what matters against the ~47 ms budget.
- **fused_wrong on the live passes** (stage-1 report's yellow flag): stage 2 lowers it on every simulator scene except SC3 (86 → 114) — watch SC3's live twin (C3 fast) specifically.

Open points (from the plan, still open): per-surfel static vote as a fallback, pose-graph correction of fused frames, colour/depth time offset (pairing within 15 ms), photometric term. New from this stage: a simulator scene with *static-dominated* weak matches (biased weak poses) to reproduce the live jump mechanism — SC2W's static floor is 0–5 matches and cannot; and the joint fit's cost on weak frames (both starts) against the live budget (section 7).

## 12. Verification

All runs on this branch, release profile, 6-core sandbox; no scanner was available (the owner validates on private live recordings).

- **App suite** — `cargo test --release -p scancraft --bin scancraft -- --skip discovery`: **697 passed, 0 failed, 29 ignored** (stage 1 had 696; the +1 is the `--cg-tracker` parse test).
- **Workspace crates** — `cargo test --release -p scancraft-slam -p scancraft-color -p scancraft-pipeline -p scancraft-driver`: all green. slam **122 passed** (includes the joint tests (a)–(h) and the five S4 tracker unit tests: `joint_fit_holds_the_spin_geometry_cannot_see`, `joint_fit_refuses_a_pose_the_colour_disagrees_with` (veto off → legacy accept with `colour_disagreed`, veto on → Lost, nothing fused), `veto_ignores_a_proposal_that_is_not_confident`, `weak_hint_guard_drops_a_frame_neither_start_explains`, `joint_flags_without_constraints_change_nothing`); color **15 passed**; driver **70 passed** (includes the default-scene hash test proving `weak_texture` is opt-in and bit-identical by default); pipeline lib **96 passed** plus every integration suite: colour_geometry 4 (non-ignored), global_marker_map 2, laser_metro_prepared 2, laser_pose_led 3, mock_turntable 17 (incl. the new `color_tracking_carries_a_symmetric_textured_object_with_colour_geometry_switches`, deviation 7), parallel_frames 1, tracking_gates 9, turntable_table_markers 10, doc 1. Feature, marker, laser and turntable behaviour is unchanged with default options.
- **Harness** (all `#[ignore]` slow scene tests, run explicitly, single-threaded release):
  - `cg_s4_scene_table` — complete; every number in section 6 comes from it.
  - `cg_scs_s2_bit_identical` — **pass**: 480 frames bit-identical (cropped pass, switches disarmed).
  - `cg_feature_twins_are_bit_identical` — **pass**: F-SC2 / F-SC60 / F-SXC, 120 frames each, bit-identical off vs `recommended()` **and** off vs the full stage-2 spec `anchor,edge,joint,veto,all-scope`.
  - SC2W suite — 3 passed (`cg_sc2w_s1_vs_s2`, `cg_sc2w_s2_steps_bounded` — the brief's ≤ 1.5 mm bound met at 1.28 mm, `cg_sc2w_weak_stretches_in_the_match_band`), 2 failed **as designed** (the known-failing bounds of section 9, with exactly the documented values).
  - Per-scene S4 tests — **pass**: `cg_sc2_s2_joint` (ratio bound met, all improvements, ≥ 400 joint frames), `cg_sc3_s2_joint`, `cg_sht_s2_joint`, `cg_sc60_s2_joint` (both box scenes), `cg_shh_s2_joint_all_scope` (incl. "SHH scope Turntable: 300 frames bit-identical"). Known-failing, failing with exactly the documented values: `cg_sc2_s2_plan_error_bounds`, `cg_sc3_s2_plan_ratio_bound`, `cg_sht_s2_plan_error_bounds`.
  - Metric numbers reproduce exactly across repeated runs (the simulator is deterministic); only ms columns carry load noise (section 7 cites two runs where they differ).
- **Bit-identity greps**: `PoseHint` and `TrackingStatus` gain no field; `align()` bit-identical with `colour = None` (test (a), f32 `==`); `recommended()` and capture version 1 unchanged, so existing records replay bit-identically.
- **Bench**: `cargo run --release -p scancraft-slam --example align_joint_bench` — joint/align ratio 0.92–0.93 (bound ≤ 1.10).
- **Not run**: live scanner passes and the owner's private recordings (no scanner in this sandbox); `tools/eval/run.sh --quick` (belongs to the full S6, not this job's S6 part — no eval-number changes are possible here because no non-Color code path changed: the joint block is armed only by the new options, off by default).
