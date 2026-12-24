# After Stop: close the turn (`close_pass`)

2026-12-24 · branch `agent/j-20261224-175000-b1eb` · base `agent/drift-base` (`d7125308`)

> **Status:** Step 1 baseline recorded before any closure code. Four-state evaluation, ablation
> checks, timing/memory and 20 fresh random scenes will be added as the stages complete.

## 1. Setup and colour weight 3

All simulator scenes in `crates/scancraft-pipeline/tests/after_pass.rs` set colour weight 3
explicitly on the tracker (`TrackerConfig { joint_colour: JointColourConfig { fit_weight: 3.0, .. }, .. }`)
with stage-2 colour-geometry (`ColourGeometryOptions::parse("anchor,edge,joint")`; handheld
sweeps keep the default `Turntable` scope so they match the app's handheld tracking).
Nothing in `scancraft-slam`, `scancraft-color/src/tracker.rs`, or `scancraft-pipeline/src` was
modified.

Errors are measured on all kept (non-discarded) stored keyframes aligned to exact simulator truth
at the first kept frame, using the 8 reference points on the scanned part (`object_mm`) and the
exact `f64` rotation error (`deg`).

## 2. Step 1 baseline (live and live + `refine_pass`, before any closure code)

Command:
`cargo test --release -j 4 -p scancraft-pipeline --test after_pass -- --ignored --nocapture ap_baseline`

| Scene | Frames | Lost | Stored kf | Pictures | Live med / p95 mm | Live med / p95 deg | `refine_pass` med / p95 mm | `refine_pass` decision |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `SC3` (390°) | 520 | 0 | 260 | 71 | 0.51 / 0.86 | 0.77 / 1.41 | 0.51 / 0.86 | Unchanged (shape does not hold) |
| `SLE_420` | 55 | 0 | 55 | 14 | 0.22 / 0.29 | 0.17 / 0.45 | 0.22 / 0.29 | Unchanged (shape does not hold) |
| `SLU_420` | 63 | 0 | 63 | 16 | 0.17 / 0.29 | 0.22 / 0.40 | 0.17 / 0.29 | Unchanged (too few frames fit) |
| `SLS_420` | 88 | 0 | 63 | 20 | 0.19 / 0.39 | 0.17 / 0.62 | 0.19 / 0.39 | Unchanged (shape does not hold) |
| `SLO_420` | 72 | 0 | 72 | 18 | 0.10 / 0.21 | 0.08 / 0.30 | 0.10 / 0.21 | Unchanged (shape does not hold) |
| `SLF_420` | 44 | 0 | 44 | 11 | 0.21 / 0.57 | 0.28 / 0.92 | 0.21 / 0.57 | Unchanged (shape does not hold) |
| `SF_071_247` (420°) | 78 | 0 | 78 | 20 | 2.81 / 4.43 | 6.24 / 10.18 | 2.81 / 4.43 | Unchanged (shape does not hold) |
| `SF_060_311` (420°) | 78 | 40 | 36 | 9 | 1.75 / 2.95 | 4.70 / 7.93 | 1.75 / 2.95 | Unchanged (shape does not hold) |
| `SF_037_180` (420°) | 78 | 56 | 17 | 4 | 1.60 / 2.81 | 6.64 / 11.52 | 1.60 / 2.81 | Unchanged (shape does not hold) |
| `REP_c9_r1` | 72 | 71 | 1 | 1 | 0.00 / 0.00 | 0.00 / 0.00 | 0.00 / 0.00 | Unchanged (too few frames) |
| `REP_c45_r2` | 72 | 71 | 1 | 1 | 0.00 / 0.00 | 0.00 / 0.00 | 0.00 / 0.00 | Unchanged (too few frames) |
| `REP_c6_r2` | 72 | 71 | 1 | 1 | 0.00 / 0.00 | 0.00 / 0.00 | 0.00 / 0.00 | Unchanged (too few frames) |
| `REP_c9_r2` | 72 | 71 | 1 | 1 | 0.00 / 0.00 | 0.00 / 0.00 | 0.00 / 0.00 | Unchanged (too few frames) |
| `REP_c8_r3_d5` | 86 | 27 | 54 | 14 | 0.10 / 0.30 | 0.07 / 0.44 | 0.10 / 0.30 | Unchanged (too few frames fit) |
| `REP_c8_r3_d6` | 72 | 32 | 36 | 9 | 0.26 / 0.53 | 0.39 / 0.81 | 0.26 / 0.53 | Unchanged (shape does not hold) |
| `REP_cyl_r3_ar` | 86 | 27 | 54 | 14 | 0.17 / 0.23 | 0.13 / 0.33 | 0.17 / 0.23 | Unchanged (too few frames fit) |
| `REP_cyl_r4_ar` | 62 | 4 | 53 | 14 | 0.22 / 52.46 | 0.34 / 97.08 | 0.22 / 52.46 | Unchanged (shape does not hold) |
| `REP_vase_r4_ar` | 55 | 23 | 16 | 4 | 67.43 / 69.66 | 148.88 / 168.67 | 67.43 / 69.66 | Unchanged (shape does not hold) |
| `REP_box_r2` | 62 | 61 | 1 | 1 | 0.00 / 0.00 | 0.00 / 0.00 | 0.00 / 0.00 | Unchanged (too few frames) |
| `REP_cyl_45deg` | 72 | 0 | 72 | 18 | 0.38 / 0.74 | 0.62 / 1.22 | 0.38 / 0.74 | Unchanged (shape does not hold) |
| `SC2` (120°) | 480 | 0 | 81 | 22 | 0.26 / 0.48 | 0.37 / 0.74 | 0.26 / 0.48 | Unchanged (shape does not hold) |
| `HH_PLAIN` (0→135→0°) | 92 | 0 | 92 | 22 | 2.24 / 29.26 | 3.67 / 49.41 | 2.24 / 29.26 | Unchanged (shape does not hold) |
| `HH_PRINT` (0→135→0°) | 92 | 0 | 92 | 23 | 1.40 / 1.65 | 0.49 / 0.67 | 1.40 / 1.65 | Unchanged (shape does not hold) |

### Baseline observations

1. `refine_pass` left all 23 smooth/symmetric scenes unchanged (as expected: shape alone cannot
   hold the turn of a smooth round part).
2. On `SC3` with stage-2 fixes (`agent/drift-base`) and `fit_weight = 3.0`, live drift is already
   smaller than the earlier stage-2 note (1.41° p95 / 1.62° max, 0.86 mm object error vs the
   earlier 3.2° / 9.9 mm camera-origin figure before patch weighting).
3. `SF_071_247` shows strong live drift (10.18° p95 / 4.43 mm) across a full 420° turn with 0 lost
   frames and 20 RGB pictures; `SF_060_311` and `SF_037_180` lose 40 and 56 of 78 frames, leaving
   only 9 and 4 RGB pictures respectively.
4. `KeyframeSelector` keeps one picture per 4-frame window (`window = 4`), so fast-turning
   420° live-like passes (`SLF_420` at 10°/frame: 44 frames) produce only 11 pictures (~40° apart).
5. `HH_PLAIN` drifts to 29.26 mm / 49.41° p95 without table texture, while `HH_PRINT` tracks to
   1.65 mm / 0.67° p95 with table texture (still above the 0.8 mm move threshold and refused by
   `refine_pass`).
