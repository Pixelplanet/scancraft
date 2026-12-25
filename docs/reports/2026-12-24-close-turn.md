# After Stop: close the turn (`close_pass`)

2026-12-24 · branch `agent/j-20261224-175000-b1eb` · base `agent/drift-base` (`d7125308`)

## 1. Summary

Implemented after-stop loop closure (`scancraft_refine::close_pass`) in
`crates/scancraft-refine/src/closure/{mod,view,pairs}.rs` for finished Color passes, wired
`--replay-pass ... --after-pass` in `apps/scancraft/src/{cli,main,replay}.rs`, and added the
standalone saved-project example `crates/scancraft-refine/examples/close_pass.rs`.

- All calculations run in `f64` with fixed deterministic seeds and input-order reduction (bit-for-bit
  identical on 1 vs 6 threads).
- No assumptions on turntable axis, speed, smoothness, or turntable vs hand-held capture.
- Every accepted loop is fitted jointly from print and surface (with per-view still-background
  stripping, surface-gap check, drift bound, shifted-window + cross-view rival check expanding to
  all loops on any sampled rival hit, and `pair::look` free-space check), solved with the existing
  `graph::solve` alongside firm consecutive same-session live steps (`live_step_sigma_mm = 0.1` mm),
  and accepted only after passing the proof (`min(4, loops)` hold-out folds, loop weights, turn
  links, round stability, and on single-overlap passes `single_overlap_drift`). Otherwise all frame
  and picture poses stay bit-for-bit unchanged.
- **Limit of hold-out on a single overlap:** on a single 360°+ overlap or out-and-back sweep, all
  loops span the same gap, so hold-out checks internal consistency and stability across loops rather
  than detecting a constant bias shared by every loop; preventing a consistently biased single
  overlap rests on the pair checks plus the `single_overlap_drift` bound (and multi-turn
  cross-checks on 2+ turns).

## 2. Setup and colour weight 3

All simulator scenes in `crates/scancraft-pipeline/tests/after_pass.rs` set colour weight 3
explicitly on the tracker (`TrackerConfig { joint_colour: JointColourConfig { fit_weight: 3.0, .. }, .. }`)
with stage-2 colour-geometry (`ColourGeometryOptions::parse("anchor,edge,joint")`). Turntable
passes use `TurntableContinuous`; hand-held sweeps (`HH_PLAIN`, `HH_PRINT`, and hand-held random
scenes) use `HandheldFreeform`.
Nothing in `scancraft-slam`, `scancraft-color`, `scancraft-pipeline/src`, or
`scancraft-refine/src/{graph,frame,pair,math,refine,holdout}.rs` was modified.

One small build dependency outside the brief's file list was needed: adding
`scancraft-refine.workspace = true` to `apps/scancraft/Cargo.toml` so `apps/scancraft/src/replay.rs`
can call `scancraft_refine::close_pass`. `apps/scancraft/src/cli.rs` parses `--after-pass` into
`cli.after_pass` and `apps/scancraft/src/main.rs` passes it directly into `replay_pass_cli`.

Errors are measured on all kept (non-discarded) stored keyframes aligned to exact simulator truth
at the first kept frame, using the 8 reference points on the scanned part (`object_mm`) and the
exact `f64` rotation error (`deg`).

## 3. Step 1 baseline and Step 5 four-state evaluation

Command (baseline, before closure code):
`cargo test --release -j 4 -p scancraft-pipeline --test after_pass -- --ignored --nocapture ap_baseline`

Command (four states + reverse order):
`cargo test --release -j 4 -p scancraft-pipeline --test after_pass -- --ignored --nocapture ap_four_states`

All 23 target scenes plus an extra edged `BOX_390` scene for order comparison:

| Scene | Stored kf | Pics | Live med/p95 mm (p95°) | `refine_pass` med/p95 mm | `close_pass` outcome | `close_pass` med/p95 mm (p95°) | `refine`+`close` med/p95 mm (p95°) | `close`+`refine` med/p95 mm | Loops (>1°/2mm, >3°/5mm, max) |
| --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: | --- |
| `SC3` (390°) | 260 | 71 | 0.51 / 0.86 (1.41°) | 0.51 / 0.86 (Unch) | **Corrected** | **0.17 / 0.25 (0.27°)** | **0.17 / 0.25 (0.27°)** | 0.17 / 0.25 (Unch) | 11 (0, 0, 0.10° / 0.09 mm) |
| `SLE_420` | 55 | 14 | 0.22 / 0.29 (0.45°) | 0.22 / 0.29 (Unch) | Unch(Unclear) | 0.22 / 0.29 (0.45°) | 0.22 / 0.29 (0.45°) | 0.22 / 0.29 (Unch) | 2 (0, 0, 0.04° / 0.03 mm) |
| `SLU_420` | 63 | 16 | 0.17 / 0.29 (0.40°) | 0.17 / 0.29 (Unch) | Unch(Unclear) | 0.17 / 0.29 (0.40°) | 0.17 / 0.29 (0.40°) | 0.17 / 0.29 (Unch) | 1 (0, 0, 0.05° / 0.02 mm) |
| `SLS_420` | 63 | 20 | 0.19 / 0.39 (0.62°) | 0.19 / 0.39 (Unch) | Unch(Unclear) | 0.19 / 0.39 (0.62°) | 0.19 / 0.39 (0.62°) | 0.19 / 0.39 (Unch) | 2 (0, 0, 0.08° / 0.05 mm) |
| `SLO_420` | 72 | 18 | 0.10 / 0.21 (0.30°) | 0.10 / 0.21 (Unch) | Unch(Unclear) | 0.10 / 0.21 (0.30°) | 0.10 / 0.21 (0.30°) | 0.10 / 0.21 (Unch) | 2 (0, 0, 0.00° / 0.00 mm) |
| `SLF_420` | 44 | 11 | 0.21 / 0.57 (0.92°) | 0.21 / 0.57 (Unch) | Unch(TooFew) | 0.21 / 0.57 (0.92°) | 0.21 / 0.57 (0.92°) | 0.21 / 0.57 (Unch) | 0 |
| `SF_071_247` (420°) | 78 | 20 | 2.81 / 4.43 (10.18°) | 2.81 / 4.43 (Unch) | Unch(Unclear) | 2.81 / 4.43 (10.18°) | 2.81 / 4.43 (10.18°) | 2.81 / 4.43 (Unch) | 2 (0, 0, 0.14° / 0.12 mm) |
| `SF_060_311` (420°) | 36 | 9 | 1.75 / 2.95 (7.93°) | 1.75 / 2.95 (Unch) | Unch(TooFew) | 1.75 / 2.95 (7.93°) | 1.75 / 2.95 (7.93°) | 1.75 / 2.95 (Unch) | 0 |
| `SF_037_180` (420°) | 17 | 4 | 1.60 / 2.81 (11.52°) | 1.60 / 2.81 (Unch) | Unch(TooFew) | 1.60 / 2.81 (11.52°) | 1.60 / 2.81 (11.52°) | 1.60 / 2.81 (Unch) | 0 |
| `REP_c9_r1` | 94 | 22 | 41.62 / 69.30 (163.79°) | 41.62 / 69.30 (Unch) | Unch(TooFew) | 41.62 / 69.30 (163.79°) | 41.62 / 69.30 (163.79°) | 41.62 / 69.30 (Unch) | 0 |
| `REP_c45_r2` | 82 | 23 | 46.61 / 69.45 (165.58°) | 46.61 / 69.45 (Unch) | Unch(TooFew) | 46.61 / 69.45 (165.58°) | 46.61 / 69.45 (165.58°) | 46.61 / 69.45 (Unch) | 0 |
| `REP_c6_r2` | 95 | 26 | 53.38 / 69.81 (171.51°) | 53.38 / 69.81 (Unch) | Unch(TooFew) | 53.38 / 69.81 (171.51°) | 53.38 / 69.81 (171.51°) | 53.38 / 69.81 (Unch) | 0 |
| `REP_c9_r2` | 114 | 25 | 49.51 / 69.75 (170.31°) | 49.51 / 69.75 (Unch) | Unch(TooFew) | 49.51 / 69.75 (170.31°) | 49.51 / 69.75 (170.31°) | 49.51 / 69.75 (Unch) | 0 |
| `REP_c8_r3_d5` | 80 | 24 | 52.87 / 69.80 (171.26°) | 52.87 / 69.80 (Unch) | Unch(NeverBack) | 52.87 / 69.80 (171.26°) | 52.87 / 69.80 (171.26°) | 52.87 / 69.80 (Unch) | 0 |
| `REP_c8_r3_d6` | 106 | 24 | 55.14 / 69.92 (174.36°) | 55.14 / 69.92 (Unch) | Unch(NeverBack) | 55.14 / 69.92 (174.36°) | 55.14 / 69.92 (174.36°) | 55.14 / 69.92 (Unch) | 0 |
| `REP_cyl_r3_ar` | 68 | 18 | 49.42 / 69.82 (171.70°) | 49.42 / 69.82 (Unch) | Unch(TooFew) | 49.42 / 69.82 (171.70°) | 49.42 / 69.82 (171.70°) | 49.42 / 69.82 (Unch) | 0 |
| `REP_cyl_r4_ar` | 113 | 28 | 52.44 / 52.70 (97.68°) | 52.44 / 52.70 (Unch) | Unch(Unclear) | 52.44 / 52.70 (97.68°) | 52.44 / 52.70 (97.68°) | 52.44 / 52.70 (Unch) | 1 (0, 0, 0.09° / 0.03 mm) |
| `REP_vase_r4_ar` | 95 | 21 | 47.58 / 69.62 (167.98°) | 47.58 / 69.62 (Unch) | Unch(Unclear) | 47.58 / 69.62 (167.98°) | 47.58 / 69.62 (167.98°) | 47.58 / 69.62 (Unch) | 0 |
| `REP_box_r2` | 156 | 38 | 1.85 / 6.02 (1.17°) | 1.85 / 6.02 (Unch) | Unch(TooFew) | 1.85 / 6.02 (1.17°) | 1.85 / 6.02 (1.17°) | 1.85 / 6.02 (Unch) | 0 |
| `REP_cyl_45deg` | 86 | 22 | 0.35 / 0.77 (1.26°) | 0.35 / 0.77 (Unch) | Unch(Unclear) | 0.35 / 0.77 (1.26°) | 0.35 / 0.77 (1.26°) | 0.35 / 0.77 (Unch) | 2 (0, 0, 0.01° / 0.01 mm) |
| `SC2` (120°) | 81 | 22 | 0.26 / 0.48 (0.74°) | 0.26 / 0.48 (Unch) | Unch(NeverBack) | 0.26 / 0.48 (0.74°) | 0.26 / 0.48 (0.74°) | 0.26 / 0.48 (Unch) | 0 |
| `HH_PLAIN` (0→135→0°) | 92 | 22 | 2.24 / 29.26 (49.41°) | 2.24 / 29.26 (Unch) | Unch(TooFew) | 2.24 / 29.26 (49.41°) | 2.24 / 29.26 (49.41°) | 2.24 / 29.26 (Unch) | 0 |
| `HH_PRINT` (0→135→0°) | 92 | 23 | 1.40 / 1.65 (0.67°) | 1.40 / 1.65 (Unch) | **Corrected** | **0.33 / 0.55 (0.19°)** | **0.33 / 0.55 (0.19°)** | 0.33 / 0.55 (Unch) | 21 (0, 0, 0.24° / 0.21 mm) |
| `BOX_390` (extra) | 260 | 72 | 0.50 / 0.68 (1.11°) | 0.50 / 0.68 (Unch) | **Corrected** | **0.08 / 0.16 (0.22°)** | **0.08 / 0.16 (0.22°)** | 0.08 / 0.16 (Unch) | 33 (0, 0, 0.08° / 0.10 mm) |

### Target check & observations

1. **`SC3` (390°):** `0.51 / 0.86 mm (1.41° p95)` → **`0.17 / 0.25 mm (0.27° p95)`** (`Corrected`,
   11 loops, 100% truth surface area preserved; target `<= 1.0° / 2.0 mm` at 95%).
2. **`SC2` and all 11 `REP_*` scenes:** all 11 repeat scenes now track `68–156` stored frames
   (`18–38` pictures) and all stay bit-for-bit `Unchanged` in both State 3 and State 4.
3. **`HH_PRINT`:** `1.40 / 1.65 mm (0.67°)` → **`0.33 / 0.55 mm (0.19°)`** (`Corrected`, 21 loops,
   **3.00×** better at p95, **4.2×** better at median, 100% of truth surface voxels preserved).
   **`HH_PLAIN`:** `Unchanged` (never worse).
4. **Loop accuracy across all 24 scenes:** `77` accepted loops, **`0` above 1° / 2 mm (0.00%)**,
   **`0` above 3° / 5 mm**, worst loop `0.24° / 0.21 mm`.
5. **No scene worse than live** (or worse than `refine_pass`) in any state.
6. **Small far scenes (`SF_071_247`, `SF_060_311`, `SF_037_180`):** **`0/3` `Corrected`** (all
   `Unchanged`, none worse). `KeyframeSelector` keeps one RGB picture per 4-frame window
   (`window = 4`), so fast-turning 420° simulator passes (`44–78` frames → `4–20` pictures,
   21–40° apart) yield only 0–2 loop pairs across the 60° overlap (< `min_loops = 3` or
   < `min_views = 12`). The same sparse picture spacing explains `SLE_420..SLF_420` (whose live
   errors are already 0.10–0.22 mm median).
7. **Recommended app order (`refine_pass` → `close_pass`):** Run `refine_pass` first, then
   `close_pass`. On edged/asymmetric parts where `refine_pass` acts, it removes bad/contradictory
   frame groups (which `close_pass` never discards) and takes out geometric drift first; if the
   pass then fits within 0.8 mm, `close_pass` returns `AlreadyFits`. On smooth round parts,
   `refine_pass` refuses cleanly (`Unchanged`, bit-for-bit) and `close_pass` closes the turn from
   print + surface together.

## 4. Speed and memory (600 stored frames)

Command:
`cargo test --release -j 4 -p scancraft-pipeline --test after_pass -- --ignored --nocapture --test-threads=1 ap_perf_600`

- Input: `PERF_600` — **600 stored frames** (`127` RGB pictures, `127` views, `202` turn links,
  `260` loop candidates capped, `42` accepted loops, `Outcome::Corrected`).
- Wall time of `close_pass`: **`0.81 s` on 4 threads** (sandbox has 4 CPU cores; target `<= 60 s`
  on 6 cores).
- Memory (`/proc/self/status`): `VmRSS 1070.1 -> 1129.1 MB`, `VmHWM 1108.4 -> 1129.1 MB`
  (**`close_pass` memory delta: `59.0 MB`**; the 1070 MB baseline before `close_pass` is the 600
  uncompressed simulator frames in memory).

## 5. Rule ablations (each rule switched off once)

Commands:
- Front-end rules (1–8): `cargo test --release -j 4 -p scancraft-pipeline --test after_pass -- --ignored --nocapture --test-threads=1 ap_ablations`
- Solver/proof rules (9–14): `cargo test --release -j 4 -p scancraft-refine --lib -- --skip discovery each_proof_and_clarity_rule_blocks_its_failure_mode`

| # | Rule (`ClosureSettings`) | Test / scenario | Default (ON) | Switched OFF |
| --- | --- | --- | --- | --- |
| 1 | `check_repeat` | `ap_ablations` (`REP_c9_r1`, 94 kf / 22 pics) | 0 views kept, 14 skipped | 14 views kept, 0 skipped |
| 2 | `filter_still_pixels` | `ap_ablations` (`ABL_DESK_PX`, turning vase before still printed desk) | Rejected (0 wrong) | Accepted, **19.98° wrong** |
| 3 | `filter_still_surface` | `ap_ablations` (`ABL_DESK_SURF`, turning vase before still plain desk) | 0.056° / 0.020 mm (542 pts) | 0.070° / **0.079 mm** (2,495 pts, **4.0× worse mm**) |
| 4 | `use_surface` | `ap_ablations` (`SC3` loops) | 11 loops, mean 0.019° / 0.018 mm | 11 loops, mean **0.062° / 0.101 mm** (**3.3× / 5.6× worse**) |
| 5 | `check_surface_gap` | `ap_ablations` (`ABL_GAP`, 2 mm shifted box surface) | Rejected | Accepted (surface median **0.933 mm**) |
| 6 | `check_drift_bound` | `ap_ablations` (`ABL_DRIFT`, 16° live drift > 15° cap) | Rejected | Accepted (diff **15.95°**) |
| 7 | `check_rival` | `ap_ablations` / `repeating_45deg_print_gives_no_loop` (`REP_cyl_45deg_step55`) | 0 loops | **4 loops** admitted |
| 8 | `check_free_space` | `ap_ablations` (`ABL_FREE`, 40 mm through-surface depth) | Through-surface loop rejected (20 loops) | Through-surface loop accepted (21 loops) |
| 9 | `check_neighbour_agree` | `each_proof_and_clarity_rule_blocks_its_failure_mode` | `Unchanged(LoopsUnclear)` | `Corrected` (disagreeing neighbour loops) |
| 10 | `check_proof_hidden` | `each_proof_and_clarity_rule_blocks_its_failure_mode` | `Unchanged(NotProven("hidden_loops"))` | `Corrected` (720° 4°-off loops) |
| 11 | `check_proof_weights` | `each_proof_and_clarity_rule_blocks_its_failure_mode` | `Unchanged(NotProven("loop_weights"))` | `Corrected` (40% outlier loops) |
| 12 | `check_proof_turn` | `each_proof_and_clarity_rule_blocks_its_failure_mode` | `Unchanged(NotProven("turn_links"))` | `Corrected` (degraded turn links) |
| 13 | `check_proof_rounds` | `each_proof_and_clarity_rule_blocks_its_failure_mode` | `Unchanged(NotProven("round_stability"))` | `Corrected` (unstable hold-out rounds) |
| 14 | `check_proof_single_overlap` | `each_proof_and_clarity_rule_blocks_its_failure_mode` | `Unchanged(NotProven("single_overlap_drift"))` | `Corrected` (420°, 1% drift, all loops 4° off) |

Note: running `ap_ablations` caught a bug in `pairs.rs` where `check_surface_gap` had been gated
behind `if s.use_surface && s.check_surface_gap` instead of `if s.check_surface_gap`; fixed before
freezing the library.

## 6. Design notes vs "Facts from recordings"

1. **Per-view static background stripping:** Checking `rel_live.angle_deg() >= 3°` only on pair
   `(a, b)` misses still desks on 360° loops (where `rel_live ≈ 0°`). Stripping static features
   per view against a nearby view turning >= 3° (and checking that same neighbour in
   `sample_surface`) removes still desks even at 360° loops and before `repeat_distance`, while
   preserving 100% of printed-table features on hand-held sweeps.
2. **Cross-view rival check for 45° repeating cylinders:** Under directional lighting on a curved
   cylinder, steered BRIEF flips across a 45° within-view shift (`mean Hamming ≈ 112`). Comparing
   view `a` against up to 24 far views `c` (`direct >= 35°` from both `a` and `b`) near identity
   with 3D rigid RANSAC catches large-step rotational repeats under any lighting with 0 false
   rejections on non-repeating scenes.
3. **Hidden-loop proof and single-overlap bias:** If 10% of loops are outliers, the 95th percentile
   of *all* loops is mathematically guaranteed to be an outlier even at truth poses. Hold-out
   medians (`hidden_live_median_mm`, `hidden_pred_median_mm`) are scored over *all* hidden loops,
   while `hidden_pred_p95_mm` is scored on agreeing loops (`final_weight > 0.3`), paired with
   `loop_weight_above_03_share >= 0.7`. Because hold-out cannot catch a constant bias shared by
   every loop across a single overlap, `check_proof_single_overlap` bounds the median agreeing loop
   deviation from live (`max_deg = (2.5 + 0.01 * way_deg).min(6.0)`) whenever the loop graph lacks
   a multi-turn cross-check (`has_multi_turn_cross_check`: two loops in series spanned by a third).
4. **Firm consecutive live steps (`live_step_links`):** Refitted turn links on centred smooth round
   parts are noisier (`0.17–0.26°`) than the stored live steps (`0.06–0.07°`). Keeping a firm
   consecutive live-step link (`live_step_sigma_mm = 0.1` mm) for every same-session view pair
   (plus soft 1.5 mm bridges only across disconnected cross-session boundaries) keeps the solver
   from degrading accurate live steps while `graph::solve`'s `FIRM_CUT` still drops any jumped step
   and Union-Find connectivity still carries turnaround views on `HH_PRINT`.

## 7. Random hold-out tables (`ap_random_20` repeated + fresh `ap_random_fresh_20`)

### 7.1 Repeated 20 random scenes (`2026122401..=2026122420`)

Repeated on post-review code (`f1eb90e7`, with `HandheldFreeform` on hand-held sweeps, tracked
repeats, and firm live steps):
`cargo test --release -j 4 -p scancraft-pipeline --test after_pass -- --ignored --nocapture --test-threads=1 ap_random_20`

| Scene | Parameters | kf | Pics | Live med/p95 mm (p95°) | Outcome | Close med/p95 mm (p95°) | Loops (>1°/2mm, >3°/5mm, max) |
| --- | --- | ---: | ---: | ---: | --- | ---: | --- |
| `RND_01` | `hh Cylinder s=1.03 d=243 dp=0.53 st=3.2d*39` | 78 | 20 | 0.82 / 1.20 (0.27°) | **Corrected** | **0.11 / 0.29 (0.08°)** | 14 (0, 0, 0.04° / 0.07 mm) |
| `RND_02` | `hh Cylinder s=1.02 d=274 dp=0.00 st=2.9d*38` | 49 | 12 | 1.57 / 1.97 (2.76°) | Unch(TooFew) | 1.57 / 1.97 (2.76°) | 0 |
| `RND_03` | `tt Box 439d s=0.83 d=237 c=0.30 off=47 dp=0.00 rep=0` | 95 | 32 | 0.93 / 1.85 (3.62°) | Unch(NeverBack) | 0.93 / 1.85 (3.62°) | 0 |
| `RND_04` | `hh Box s=0.85 d=252 dp=0.53 st=3.3d*46` | 92 | 23 | 1.13 / 1.68 (0.54°) | **Corrected** | **0.10 / 0.29 (0.11°)** | 18 (0, 0, 0.13° / 0.40 mm) |
| `RND_05` | `tt Box 420d s=0.84 d=168 c=0.23 off=42 dp=0.55 rep=0` | 133 | 31 | 0.35 / 0.81 (1.47°) | **Corrected** | **0.11 / 0.26 (0.44°)** | 10 (0, 0, 0.25° / 0.15 mm) |
| `RND_06` | `tt Box 203d s=0.73 d=250 c=0.48 off=39 dp=0.00 rep=0` | 101 | 24 | 1.16 / 1.77 (3.65°) | Unch(NeverBack) | 1.16 / 1.77 (3.65°) | 0 |
| `RND_07` | `tt Box 450d s=0.83 d=158 c=0.42 off=18 dp=0.00 rep=0` | 131 | 40 | 0.55 / 0.82 (1.60°) | Unch(NeverBack) | 0.55 / 0.82 (1.60°) | 0 |
| `RND_08` | `tt Vase 423d s=1.01 d=210 c=0.26 off=6 dp=0.00 rep=0` | 191 | 45 | 0.19 / 0.29 (0.47°) | Unch(AlreadyFits) | 0.19 / 0.29 (0.47°) | 11 (0, 0, 0.19° / 0.14 mm) |
| `RND_09` | `tt Vase 440d s=0.81 d=232 c=0.32 off=46 dp=0.00 rep=0` | 201 | 47 | 1.23 / 2.11 (4.24°) | **Corrected** | **0.21 / 0.33 (0.58°)** | 17 (0, 0, 0.23° / 0.18 mm) |
| `RND_10` | `tt Vase 208d s=0.85 d=177 c=0.39 off=35 dp=0.00 rep=0` | 39 | 11 | 0.08 / 0.16 (0.29°) | Unch(TooFew) | 0.08 / 0.16 (0.29°) | 0 |
| `RND_11` | `hh Box s=0.90 d=266 dp=0.59 st=3.2d*51` | 102 | 26 | 1.42 / 1.81 (0.54°) | **Corrected** | **0.15 / 0.34 (0.14°)** | 26 (0, 0, 0.03° / 0.23 mm) |
| `RND_12` | `tt Cylinder 412d s=1.01 d=194 c=0.39 off=25 dp=0.00 rep=0` | 191 | 43 | 0.32 / 0.48 (0.77°) | **Corrected** | **0.11 / 0.16 (0.21°)** | 13 (0, 0, 0.12° / 0.07 mm) |
| `RND_13` | `tt Box 440d s=1.00 d=206 c=0.50 off=42 dp=0.00 rep=0` | 156 | 37 | 0.62 / 0.86 (1.40°) | **Corrected** | **0.08 / 0.15 (0.14°)** | 22 (0, 0, 0.10° / 0.13 mm) |
| `RND_14` | `hh Cylinder s=0.93 d=285 dp=0.38 st=2.9d*45` | 90 | 23 | 0.91 / 2.03 (0.48°) | **Corrected** | **0.12 / 0.33 (0.12°)** | 26 (0, 0, 0.11° / 0.23 mm) |
| `RND_15` | `tt Cylinder 407d s=1.07 d=177 c=0.21 off=33 dp=0.00 rep=0` | 123 | 34 | 0.12 / 0.25 (0.36°) | Unch(NeverBack) | 0.12 / 0.25 (0.36°) | 0 |
| `RND_16` | `tt Vase 428d s=1.05 d=225 c=0.49 off=10 dp=0.00 rep=0` | 120 | 29 | 0.59 / 1.07 (1.67°) | **Corrected** | **0.14 / 0.18 (0.22°)** | 5 (0, 0, 0.06° / 0.04 mm) |
| `RND_17` | `tt Vase 462d s=0.87 d=188 c=0.31 off=5 dp=0.00 rep=2` | 40 | 9 | 48.76 / 60.77 (166.83°) | Unch(TooFew) | 48.76 / 60.77 (166.83°) | 0 |
| `RND_18` | `tt Vase 168d s=1.08 d=224 c=0.55 off=32 dp=0.00 rep=0` | 49 | 15 | 0.18 / 0.37 (0.53°) | Unch(TooFew) | 0.18 / 0.37 (0.53°) | 0 |
| `RND_19` | `tt Vase 462d s=0.99 d=201 c=0.49 off=40 dp=0.00 rep=2` | 131 | 30 | 63.97 / 64.32 (136.49°) | Unch(TooFew) | 63.97 / 64.32 (136.49°) | 0 |
| `RND_20` | `tt Box 431d s=0.80 d=238 c=0.34 off=42 dp=0.43 rep=0` | 136 | 39 | 1.51 / 1.94 (3.89°) | Unch(NeverBack) | 1.51 / 1.94 (3.89°) | 0 |

- **`9/20` `Corrected`** (including `4/5` hand-held scenes: `RND_01`, `RND_04`, `RND_11`, `RND_14`),
  **`162` accepted loops**, **`0` > 1° / 2 mm (0.00%)**, **`0` > 3° / 5 mm** (worst `0.25° / 0.40 mm`),
  **`0` regressions** (`RND_08` is now `Unch(AlreadyFits)`).
- Every scene stored `>= 39` frames / `>= 9` pictures (repeats `RND_17` = 40/9, `RND_19` = 131/30,
  both `Unchanged`; open passes `RND_06`, `RND_10`, `RND_18` all `Unchanged`).

### 7.2 Fresh hold-out: 20 never-used random scenes (`2026122501..=2026122520`)

Run **once** on frozen post-review code (`f1eb90e7`), never inspected before running:
`cargo test --release -j 4 -p scancraft-pipeline --test after_pass -- --ignored --nocapture --test-threads=1 ap_random_fresh_20`

| Scene | Parameters | kf | Pics | Live med/p95 mm (p95°) | Outcome | Close med/p95 mm (p95°) | Loops (>1°/2mm, >3°/5mm, max) |
| --- | --- | ---: | ---: | ---: | --- | ---: | --- |
| `FRH_01` | `tt Vase 421d s=0.89 d=197 c=0.50 off=44 dp=0.43 rep=0` | 204 | 45 | 0.61 / 1.20 (2.20°) | **Corrected** | **0.11 / 0.16 (0.17°)** | 17 (0, 0, 0.14° / 0.07 mm) |
| `FRH_02` | `tt Vase 447d s=0.98 d=167 c=0.39 off=33 dp=0.00 rep=0` | 89 | 21 | 0.13 / 0.31 (0.32°) | Unch(NeverBack) | 0.13 / 0.31 (0.32°) | 0 |
| `FRH_03` | `tt Cylinder 411d s=1.08 d=203 c=0.53 off=19 dp=0.00 rep=0` | 169 | 39 | 0.10 / 0.14 (0.16°) | Unch(AlreadyFits) | 0.10 / 0.14 (0.16°) | 12 (0, 0, 0.13° / 0.08 mm) |
| `FRH_04` | `hh Cylinder s=0.95 d=295 dp=0.00 st=2.8d*51` | 101 | 24 | 43.98 / 45.15 (7.78°) | Unch(Unclear) | 43.98 / 45.15 (7.78°) | 0 |
| `FRH_05` | `tt Vase 440d s=0.81 d=206 c=0.50 off=36 dp=0.00 rep=0` | 97 | 30 | 0.98 / 1.96 (3.97°) | Unch(NeverBack) | 0.98 / 1.96 (3.97°) | 0 |
| `FRH_06` | `tt Cylinder 423d s=0.89 d=222 c=0.42 off=24 dp=0.00 rep=0` | 133 | 32 | 0.96 / 1.38 (2.53°) | **Corrected** | **0.20 / 0.31 (0.55°)** | 4 (0, 0, 0.14° / 0.08 mm) |
| `FRH_07` | `tt Cylinder 171d s=0.90 d=245 c=0.29 off=26 dp=0.00 rep=0` | 33 | 11 | 0.68 / 1.22 (2.07°) | Unch(TooFew) | 0.68 / 1.22 (2.07°) | 0 |
| `FRH_08` | `hh Cylinder s=0.76 d=272 dp=0.00 st=3.1d*44` | 82 | 21 | 2.17 / 4.91 (10.64°) | Unch(Unclear) | 2.17 / 4.91 (10.64°) | 0 |
| `FRH_09` | `tt Cylinder 169d s=0.90 d=215 c=0.33 off=20 dp=0.00 rep=0` | 35 | 10 | 0.11 / 0.32 (0.56°) | Unch(TooFew) | 0.11 / 0.32 (0.56°) | 0 |
| `FRH_10` | `tt Vase 426d s=1.07 d=239 c=0.24 off=7 dp=0.00 rep=0` | 128 | 31 | 0.14 / 0.21 (0.22°) | Unch(AlreadyFits) | 0.14 / 0.21 (0.22°) | 4 (0, 0, 0.09° / 0.12 mm) |
| `FRH_11` | `hh Cylinder s=0.83 d=278 dp=0.42 st=2.8d*49` | 98 | 25 | 1.25 / 1.90 (0.74°) | **Corrected** | **0.17 / 0.43 (0.20°)** | 23 (0, 0, 0.08° / 0.13 mm) |
| `FRH_12` | `hh Vase s=1.07 d=262 dp=0.00 st=2.6d*55` | 99 | 23 | 1.33 / 3.28 (4.85°) | Unch(Unclear) | 1.33 / 3.28 (4.85°) | 24 (0, 0, 0.09° / 0.20 mm) |
| `FRH_13` | `tt Vase 439d s=1.04 d=155 c=0.52 off=14 dp=0.43 rep=0` | 141 | 32 | 0.45 / 2.46 (3.87°) | **Corrected** | **0.21 / 0.29 (0.39°)** | 13 (0, 0, 0.10° / 0.08 mm) |
| `FRH_14` | `tt Vase 395d s=0.96 d=183 c=0.29 off=12 dp=0.00 rep=0` | 144 | 33 | 0.41 / 0.67 (1.13°) | Unch(NeverBack) | 0.41 / 0.67 (1.13°) | 0 |
| `FRH_15` | `tt Cylinder 447d s=0.82 d=163 c=0.48 off=13 dp=0.00 rep=0` | 133 | 32 | 0.59 / 1.04 (2.06°) | **Corrected** | **0.15 / 0.23 (0.44°)** | 11 (0, 0, 0.11° / 0.05 mm) |
| `FRH_16` | `tt Box 394d s=1.03 d=159 c=0.42 off=36 dp=0.00 rep=0` | 182 | 40 | 0.20 / 4.45 (6.54°) | Unch(NotPrv:single_overlap_drift) | 0.20 / 4.45 (6.54°) | 16 (0, 0, 0.11° / 0.06 mm) |
| `FRH_17` | `tt Vase 407d s=0.77 d=249 c=0.46 off=2 dp=0.00 rep=0` | 43 | 14 | 0.16 / 0.45 (0.97°) | Unch(TooFew) | 0.16 / 0.45 (0.97°) | 0 |
| `FRH_18` | `tt Cylinder 416d s=0.74 d=239 c=0.21 off=12 dp=0.00 rep=0` | 129 | 38 | 3.36 / 5.91 (12.99°) | Unch(NeverBack) | 3.36 / 5.91 (12.99°) | 0 |
| `FRH_19` | `hh Box s=1.10 d=289 dp=0.61 st=2.9d*40` | 80 | 20 | 0.93 / 1.48 (0.40°) | **Corrected** | **0.11 / 0.27 (0.08°)** | 14 (0, 0, 0.03° / 0.11 mm) |
| `FRH_20` | `tt Box 438d s=1.09 d=237 c=0.53 off=12 dp=0.00 rep=0` | 204 | 48 | 0.95 / 1.20 (1.81°) | **Corrected** | **0.19 / 0.23 (0.33°)** | 22 (0, 0, 0.10° / 0.09 mm) |

- **`7/20` `Corrected`** (all 7 improved **4.4×–8.5×** at p95), **`160` accepted loops**,
  **`0` > 1° / 2 mm (0.00%)**, **`0` > 3° / 5 mm** (worst `0.14° / 0.20 mm`), **`0` regressions**
  across all 20 fresh scenes (every scene tracked `>= 33` kf / `>= 10` pics).
- Near-centred accurate passes (`FRH_03`, `FRH_10` with `off=7`) stayed `Unch(AlreadyFits)`.
- Trade-off of Finding 2: `FRH_16` (single 394° overlap with `6.54°` live drift and 16 accurate
  loops) was conservatively refused by `single_overlap_drift` (`6.0°` cap); a second turn
  (multi-turn cross-check) lifts that cap.

## 8. Open items

1. **Real POP 4 recordings:** all measurements above are on exact-truth simulator passes; run
   `--replay-pass ... --after-pass` and `examples/close_pass` on the real turntable and hand-held
   recordings (P1–P5) next (including verifying `live_step_sigma_mm = 0.1` mm on real passes,
   real tracker jumps, and multi-session passes).
2. **Sparse pictures on fast 420° turns (`SF_071_247`):** `KeyframeSelector`'s 4-frame window leaves
   only 20 pictures (~21° apart) on a 78-frame 420° turn, yielding 2 loops (< `min_loops = 3`).
3. **App UI integration:** not wired into the GUI yet (headless `--after-pass` and `examples/close_pass` only).

## 9. Review

An independent review raised 7 findings (1 high, 2 medium, 4 low). All 7 held, each was reproduced
with a failing test before fixing, fixed, and verified after fixing:

1. **HIGH — Corrected centred printed round parts got worse (live steps dropped from pose graph):**
   - *Cause:* `bridge_unlinked_steps` added consecutive live steps only where no turn link existed;
     on centred printed vases, refitted turn links are noisier (`0.17–0.26°` mean abs) than the
     stored live steps (`0.06–0.07°`), bending the trajectory despite accurate loops.
   - *Pre-fix failures:* `scancraft_refine::closure::tests::noisy_turn_links_do_not_degrade_accurate_live_steps`
     (`live_max = 0.400° -> solved_max = 0.456°`); `after_pass::centred_printed_vase_does_not_get_worse`
     failed on `RV_2p5_400_plain` (anchored `0.345 / 0.504 mm (0.82°) -> 0.613 / 0.856 mm (1.05°)`,
     best-rigid `0.119 / 0.246 -> 0.355 / 0.512 mm`).
   - *Fix (`608a8cee`):* replaced `bridge_unlinked_steps` with `live_step_links`, adding a firm
     consecutive live-step link (`ClosureSettings::live_step_sigma_mm = 0.1` mm) for every
     same-session consecutive view pair and a soft `1.5` mm bridge only across disconnected
     cross-session steps. `graph::solve`'s `FIRM_CUT` still drops jumped steps.
   - *Post-fix verification:*
     - `RV_2p5_400_plain`: `Corrected` (8 loops), anchored `0.345 / 0.504 (0.82°) -> 0.140 / 0.246 mm (0.25°)` (**2.05×** better p95), best-rigid `0.119 / 0.246 -> 0.116 / 0.180 mm`.
     - `RV_3p0_420_plain`: `Corrected` (6 loops), anchored `0.359 / 0.540 (0.88°) -> 0.178 / 0.220 mm (0.30°)` (**2.45×** better p95), best-rigid `0.130 / 0.274 -> 0.078 / 0.118 mm`.
     - `RV_2p5_400_desk`: `Corrected` (9 loops), anchored `0.250 / 0.348 (0.55°) -> 0.113 / 0.230 mm (0.22°)` (**1.51×** better p95), best-rigid `0.092 / 0.189 -> 0.113 / 0.194 mm`.
     - `RND_08`: `Unchanged(AlreadyFits)` (`0.19 / 0.29 mm` unchanged; was `0.25 / 0.36 mm`).
     - Edge cases (`firm_live_steps_recover_across_tracker_jump_and_multi_session_boundary`):
       a `4°` mid-pass tracker jump and a `3.5°` two-session boundary offset (with no cross-session
       turn links) both recover to `< 0.2°` max pose error.
     - Verified on repeated `ap_four_states` (0 regressions across 24 scenes; `SC3` `0.86 -> 0.25 mm`,
       `HH_PRINT` `1.65 -> 0.55 mm`), repeated `ap_random_20` (9/20 `Corrected`, 0/162 bad loops,
       0 regressions), and fresh never-seen `ap_random_fresh_20` (7/20 `Corrected`, 0/160 bad
       loops, 0 regressions; see §§3 and 7). Real POP 4 recordings (P1–P5) remain open (§8).

2. **MEDIUM — Hold-out proof accepted consistently biased loops on a single overlap:**
   - *Cause:* on one overlap (e.g. 420° turn), all loops span the same gap so hold-out cannot see
     a constant bias shared by every loop; `hidden_pred_median_mm` also excluded low-weight loops.
   - *Pre-fix failure:* `scancraft_refine::closure::tests::single_overlap_biased_loops_far_from_live_are_refused`
     failed on `(420°, 1% drift, 4° off)` (accepted, `4.20° -> 4.25°`, hidden `6.58 -> 0.06 mm`).
   - *Fix (`608a8cee`):* corrected the report's description (§1, §6), scored `hidden_live_median_mm`
     and `hidden_pred_median_mm` over *all* hidden loops, and added `has_multi_turn_cross_check` +
     `ClosureSettings::check_proof_single_overlap` (default `true`): without a multi-turn
     cross-check, refuses with `NotProven("single_overlap_drift")` when the median agreeing loop
     exceeds `max_deg = (2.5 + 0.01 * way_deg).min(6.0)` or `max_mm = 5.0 + max_deg.to_radians() * lever`.
     Both `(1%, 4°)` and `(2%, 6°)` are now refused, and rule #14 is ablated in §5.

3. **MEDIUM — Hand-held random scenes and fine repeat scenes stored only 1–4 frames:**
   - *Cause:* `random_scene` ran hand-held sweeps with `TurntableContinuous` (all 5 hand-held seeds
     stored 1 frame); fine repeat scenes (`REP_c9_r1`, `c45_r2`, `c6_r2`, `c9_r2`, `box_r2`) had
     `force_no_support: true`, dropping stage-2 `joint` tracking on frame 2.
   - *Fix (`f1eb90e7`):* switched `random_scene` hand-held sweeps to `HandheldFreeform`, kept
     normal platter support (`force_no_support: false`) on off-centre/box repeat scenes at `3–4°`/frame
     (same `TrackingMode::Color`, `anchor,edge,joint`, `fit_weight = 3.0`), added minimum stored
     frame/picture assertions to `ap_four_states` (`kf >= 16, pics >= 4`, `REP_*` `kf >= 40, pics >= 12`),
     `ap_random_20`/`ap_random_fresh_20` (`kf >= 20, pics >= 6`), and `ap_ablations` #1, and added
     `after_pass::repeat_and_random_handheld_scenes_track_multiple_frames`. All 11 `REP_*` scenes
     now store `68–156` keyframes (`18–38` pics, `0–2` lost), and `check_repeat` runs on `94` kf /
     `22` pics (`14` views skipped ON vs `14` views kept OFF).

4. **LOW — `check_free_space` and `check_drift_bound` lacked non-ignored tests:**
   - *Fix (`f1eb90e7`):* added `after_pass::drift_bound_and_free_space_rules_reject_bad_loops` in
     the normal test suite (switching off either rule alone fails the test).

5. **LOW — Rival check was only sampled above 60 loops:**
   - *Pre-fix failure:* `after_pass::rival_check_expands_to_all_loops_when_sample_finds_a_rival`
     (`max_rival_checks = 2` on `REP_cyl_45deg_step55`) failed (`2 of 4` rival loops survived).
   - *Fix (`e2ab54bb`):* in `closure/pairs.rs`, if any sampled loop fails `ratio > max_rival_ratio`,
     all remaining unchecked loops are checked too before filtering. Now `0` survive.

6. **LOW — With exactly 3 loops, the empty 4th hold-out block gave a free pass:**
   - *Pre-fix failure:* `scancraft_refine::closure::tests::three_loops_have_no_free_fourth_holdout_round`
     failed (`round_p95_mm = [0.683, 0.439, 1.097, 0.0]`, `rounds_within_1mm = 3`).
   - *Fix (`608a8cee`):* run `folds = l_count.min(4)` real folds and count `rounds_within_1mm` over
     `round_p95[..folds]`. Now returns `NotProven("round_stability")`.

7. **LOW — `--after-pass` was read twice and CLI test only hit `Unchanged`:**
   - *Fix (`1711926a`):* `apps/scancraft/src/main.rs` passes `cli.after_pass` directly to
     `replay_pass_cli(.., after_pass: bool)` and the `std::env::args()` scan was removed. Added an
     `after_pass = false` check (no `after-pass.json`) and
     `replay_pass_after_pass_corrects_full_turn_and_updates_outputs`, which reaches
     `Outcome::Corrected` on a 145-frame box pass and verifies updated `-after.csv`, `-after.ply`,
     and `after-pass.json`.
