# After Stop: close the turn (`close_pass`)

2026-12-24 · branch `agent/j-20261224-175000-b1eb` · base `agent/drift-base` (`d7125308`)

## 1. Summary

Implemented after-stop loop closure (`scancraft_refine::close_pass`) in
`crates/scancraft-refine/src/closure/{mod,view,pairs}.rs` for finished Color passes, wired
`--replay-pass ... --after-pass` in `apps/scancraft/src/{cli,replay}.rs`, and added the
standalone saved-project example `crates/scancraft-refine/examples/close_pass.rs`.

- All calculations run in `f64` with fixed deterministic seeds and input-order reduction (bit-for-bit
  identical on 1 vs 6 threads).
- No assumptions on turntable axis, speed, smoothness, or turntable vs hand-held capture.
- Every accepted loop is fitted jointly from print and surface (with per-view still-background
  stripping, surface-gap check, drift bound, shifted-window + cross-view rival check, and
  `pair::look` free-space check), solved with the existing `graph::solve`, and accepted only after
  passing the 4-fold loop hold-out proof. Otherwise all frame and picture poses stay bit-for-bit
  unchanged.

## 2. Setup and colour weight 3

All simulator scenes in `crates/scancraft-pipeline/tests/after_pass.rs` set colour weight 3
explicitly on the tracker (`TrackerConfig { joint_colour: JointColourConfig { fit_weight: 3.0, .. }, .. }`)
with stage-2 colour-geometry (`ColourGeometryOptions::parse("anchor,edge,joint")`; hand-held
sweeps keep the default `Turntable` scope so they match the app's tracking).
Nothing in `scancraft-slam`, `scancraft-color`, `scancraft-pipeline/src`, or
`scancraft-refine/src/{graph,frame,pair,math,refine,holdout}.rs` was modified.

One small build dependency outside the brief's file list was needed: adding
`scancraft-refine.workspace = true` to `apps/scancraft/Cargo.toml` so `apps/scancraft/src/replay.rs`
can call `scancraft_refine::close_pass`. `apps/scancraft/src/main.rs` was left untouched (`cli.rs`
parses `--after-pass`, and `replay_pass_cli` checks `std::env::args()` while delegating to testable
`replay_pass_cli_with`).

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
| `SC3` (390°) | 260 | 71 | 0.51 / 0.86 (1.41°) | 0.51 / 0.86 (Unch) | **Corrected** | **0.18 / 0.27 (0.33°)** | **0.18 / 0.27 (0.33°)** | 0.18 / 0.27 (Unch) | 11 (0, 0, 0.10° / 0.09 mm) |
| `SLE_420` | 55 | 14 | 0.22 / 0.29 (0.45°) | 0.22 / 0.29 (Unch) | Unch(Unclear) | 0.22 / 0.29 (0.45°) | 0.22 / 0.29 (0.45°) | 0.22 / 0.29 (Unch) | 2 (0, 0, 0.04° / 0.03 mm) |
| `SLU_420` | 63 | 16 | 0.17 / 0.29 (0.40°) | 0.17 / 0.29 (Unch) | Unch(Unclear) | 0.17 / 0.29 (0.40°) | 0.17 / 0.29 (0.40°) | 0.17 / 0.29 (Unch) | 1 (0, 0, 0.05° / 0.02 mm) |
| `SLS_420` | 63 | 20 | 0.19 / 0.39 (0.62°) | 0.19 / 0.39 (Unch) | Unch(Unclear) | 0.19 / 0.39 (0.62°) | 0.19 / 0.39 (0.62°) | 0.19 / 0.39 (Unch) | 2 (0, 0, 0.08° / 0.05 mm) |
| `SLO_420` | 72 | 18 | 0.10 / 0.21 (0.30°) | 0.10 / 0.21 (Unch) | Unch(Unclear) | 0.10 / 0.21 (0.30°) | 0.10 / 0.21 (0.30°) | 0.10 / 0.21 (Unch) | 2 (0, 0, 0.00° / 0.00 mm) |
| `SLF_420` | 44 | 11 | 0.21 / 0.57 (0.92°) | 0.21 / 0.57 (Unch) | Unch(TooFew) | 0.21 / 0.57 (0.92°) | 0.21 / 0.57 (0.92°) | 0.21 / 0.57 (Unch) | 0 |
| `SF_071_247` (420°) | 78 | 20 | 2.81 / 4.43 (10.18°) | 2.81 / 4.43 (Unch) | Unch(Unclear) | 2.81 / 4.43 (10.18°) | 2.81 / 4.43 (10.18°) | 2.81 / 4.43 (Unch) | 2 (0, 0, 0.14° / 0.12 mm) |
| `SF_060_311` (420°) | 36 | 9 | 1.75 / 2.95 (7.93°) | 1.75 / 2.95 (Unch) | Unch(TooFew) | 1.75 / 2.95 (7.93°) | 1.75 / 2.95 (7.93°) | 1.75 / 2.95 (Unch) | 0 |
| `SF_037_180` (420°) | 17 | 4 | 1.60 / 2.81 (11.52°) | 1.60 / 2.81 (Unch) | Unch(TooFew) | 1.60 / 2.81 (11.52°) | 1.60 / 2.81 (11.52°) | 1.60 / 2.81 (Unch) | 0 |
| `REP_c9_r1` | 1 | 1 | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (Unch) | Unch(TooFew) | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (Unch) | 0 |
| `REP_c45_r2` | 1 | 1 | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (Unch) | Unch(TooFew) | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (Unch) | 0 |
| `REP_c6_r2` | 1 | 1 | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (Unch) | Unch(TooFew) | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (Unch) | 0 |
| `REP_c9_r2` | 1 | 1 | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (Unch) | Unch(TooFew) | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (Unch) | 0 |
| `REP_c8_r3_d5` | 54 | 14 | 0.10 / 0.30 (0.44°) | 0.10 / 0.30 (Unch) | Unch(NeverBack) | 0.10 / 0.30 (0.44°) | 0.10 / 0.30 (0.44°) | 0.10 / 0.30 (Unch) | 0 |
| `REP_c8_r3_d6` | 36 | 9 | 0.26 / 0.53 (0.81°) | 0.26 / 0.53 (Unch) | Unch(TooFew) | 0.26 / 0.53 (0.81°) | 0.26 / 0.53 (0.81°) | 0.26 / 0.53 (Unch) | 0 |
| `REP_cyl_r3_ar` | 54 | 14 | 0.17 / 0.23 (0.33°) | 0.17 / 0.23 (Unch) | Unch(NeverBack) | 0.17 / 0.23 (0.33°) | 0.17 / 0.23 (0.33°) | 0.17 / 0.23 (Unch) | 0 |
| `REP_cyl_r4_ar` | 53 | 14 | 0.22 / 52.46 (97.08°) | 0.22 / 52.46 (Unch) | Unch(NeverBack) | 0.22 / 52.46 (97.08°) | 0.22 / 52.46 (97.08°) | 0.22 / 52.46 (Unch) | 0 |
| `REP_vase_r4_ar` | 16 | 4 | 67.43 / 69.66 (168.67°) | 67.43 / 69.66 (Unch) | Unch(TooFew) | 67.43 / 69.66 (168.67°) | 67.43 / 69.66 (168.67°) | 67.43 / 69.66 (Unch) | 0 |
| `REP_box_r2` | 1 | 1 | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (Unch) | Unch(TooFew) | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (0.00°) | 0.00 / 0.00 (Unch) | 0 |
| `REP_cyl_45deg` | 72 | 18 | 0.38 / 0.74 (1.22°) | 0.38 / 0.74 (Unch) | Unch(Unclear) | 0.38 / 0.74 (1.22°) | 0.38 / 0.74 (1.22°) | 0.38 / 0.74 (Unch) | 2 (0, 0, 0.01° / 0.01 mm) |
| `SC2` (120°) | 81 | 22 | 0.26 / 0.48 (0.74°) | 0.26 / 0.48 (Unch) | Unch(NeverBack) | 0.26 / 0.48 (0.74°) | 0.26 / 0.48 (0.74°) | 0.26 / 0.48 (Unch) | 0 |
| `HH_PLAIN` (0→135→0°) | 92 | 22 | 2.24 / 29.26 (49.41°) | 2.24 / 29.26 (Unch) | Unch(TooFew) | 2.24 / 29.26 (49.41°) | 2.24 / 29.26 (49.41°) | 2.24 / 29.26 (Unch) | 0 |
| `HH_PRINT` (0→135→0°) | 92 | 23 | 1.40 / 1.65 (0.67°) | 1.40 / 1.65 (Unch) | **Corrected** | **0.30 / 0.65 (0.17°)** | **0.30 / 0.65 (0.17°)** | 0.30 / 0.65 (Unch) | 21 (0, 0, 0.24° / 0.21 mm) |
| `BOX_390` (extra) | 260 | 72 | 0.50 / 0.68 (1.11°) | 0.50 / 0.68 (Unch) | **Corrected** | **0.09 / 0.18 (0.26°)** | **0.09 / 0.18 (0.26°)** | 0.09 / 0.18 (Unch) | 33 (0, 0, 0.08° / 0.10 mm) |

### Target check & observations

1. **`SC3` (390°):** `0.51 / 0.86 mm (1.41° p95)` → **`0.18 / 0.27 mm (0.33° p95)`** (`Corrected`,
   11 loops, 100% truth surface area preserved; target `<= 1.0° / 2.0 mm` at 95%).
2. **`SC2` and all 11 `REP_*` scenes:** all bit-for-bit `Unchanged` in both State 3 and State 4.
3. **`HH_PRINT`:** `1.40 / 1.65 mm (0.67°)` → **`0.30 / 0.65 mm (0.17°)`** (`Corrected`, 21 loops,
   **2.54×** better at p95, **4.6×** better at median, 100% of 10,915 truth surface voxels
   preserved). **`HH_PLAIN`:** `Unchanged` (never worse).
4. **Loop accuracy across all 24 scenes:** `76` accepted loops, **`0` above 1° / 2 mm (0.00%)**,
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
- Wall time of `close_pass`: **`0.72 s` on 4 threads** (sandbox has 4 CPU cores; target `<= 60 s`
  on 6 cores).
- Memory (`/proc/self/status`): `VmRSS 1070.1 -> 1129.9 MB`, `VmHWM 1108.2 -> 1129.9 MB`
  (**`close_pass` memory delta: `59.9 MB`**; the 1070 MB baseline before `close_pass` is the 600
  uncompressed simulator frames in memory).

## 5. Rule ablations (each rule switched off once)

Commands:
- Front-end rules (1–8): `cargo test --release -j 4 -p scancraft-pipeline --test after_pass -- --ignored --nocapture --test-threads=1 ap_ablations`
- Solver/proof rules (9–13): `cargo test --release -j 4 -p scancraft-refine --lib -- --skip discovery each_proof_and_clarity_rule_blocks_its_failure_mode`

| # | Rule (`ClosureSettings`) | Test / scenario | Default (ON) | Switched OFF |
| --- | --- | --- | --- | --- |
| 1 | `check_repeat` | `ap_ablations` (`REP_c9_r1`) | 0 views kept, 1 skipped | 1 view kept, 0 skipped |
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
3. **Hidden-loop p95 with 10% outlier loops:** If 10% of loops are outliers, the 95th percentile
   of *all* loops is mathematically guaranteed to be an outlier even at truth poses. Scoring
   hold-out predictions on agreeing loops (`final_weight > 0.3`), paired with the separate
   `loop_weight_above_03_share >= 0.7` gate, tolerates 10% outlier loops while still refusing 4°-off
   biased loops over 720°.
4. **Disconnected turnaround views (`HH_PRINT`):** Bridging only index-span gaps (`l.a <= i && l.b >= i + 1`)
   left an isolated turnaround view with degree 0 when a longer skip-link straddled it; switching
   `bridge_unlinked_steps` to Union-Find connectivity brought `HH_PRINT` p95 down from 1.29 mm to
   0.65 mm (`2.54×` better than live).

## 7. Final hold-out: 20 fresh random scenes (run once on frozen code)

Run **once** after committing frozen library code (`b41c3d4f`), with seeds `2026122401..=2026122420`:
`cargo test --release -j 4 -p scancraft-pipeline --test after_pass -- --ignored --nocapture --test-threads=1 ap_random_20`

| Scene | Parameters | kf | Pics | Live med/p95 mm (p95°) | Outcome | Close med/p95 mm (p95°) | Loops (>1°/2mm, >3°/5mm, max) |
| --- | --- | ---: | ---: | ---: | --- | ---: | --- |
| `RND_01` | `hh Cylinder s=1.03 d=243 dp=0.53 st=3.2d*39` | 1 | 1 | 0.00 / 0.00 (0.00°) | Unch(TooFew) | 0.00 / 0.00 (0.00°) | 0 |
| `RND_02` | `hh Cylinder s=1.02 d=274 dp=0.00 st=2.9d*38` | 1 | 1 | 0.00 / 0.00 (0.00°) | Unch(TooFew) | 0.00 / 0.00 (0.00°) | 0 |
| `RND_03` | `tt Box 439d s=0.83 d=237 c=0.30 off=47 dp=0.00 rep=0` | 95 | 32 | 0.93 / 1.85 (3.62°) | Unch(NeverBack) | 0.93 / 1.85 (3.62°) | 0 |
| `RND_04` | `hh Box s=0.85 d=252 dp=0.53 st=3.3d*46` | 1 | 1 | 0.00 / 0.00 (0.00°) | Unch(TooFew) | 0.00 / 0.00 (0.00°) | 0 |
| `RND_05` | `tt Box 420d s=0.84 d=168 c=0.23 off=42 dp=0.55 rep=0` | 133 | 31 | 0.35 / 0.81 (1.47°) | **Corrected** | **0.15 / 0.23 (0.28°)** | 10 (0, 0, 0.25° / 0.15 mm) |
| `RND_06` | `tt Box 203d s=0.73 d=250 c=0.48 off=39 dp=0.00 rep=0` | 101 | 24 | 1.16 / 1.77 (3.65°) | Unch(NeverBack) | 1.16 / 1.77 (3.65°) | 0 |
| `RND_07` | `tt Box 450d s=0.83 d=158 c=0.42 off=18 dp=0.00 rep=0` | 131 | 40 | 0.55 / 0.82 (1.60°) | Unch(NeverBack) | 0.55 / 0.82 (1.60°) | 0 |
| `RND_08` | `tt Vase 423d s=1.01 d=210 c=0.26 off=6 dp=0.00 rep=0` | 191 | 45 | 0.19 / 0.29 (0.47°) | **Corrected** | 0.25 / 0.36 (0.39°) | 11 (0, 0, 0.19° / 0.14 mm) |
| `RND_09` | `tt Vase 440d s=0.81 d=232 c=0.32 off=46 dp=0.00 rep=0` | 201 | 47 | 1.23 / 2.11 (4.24°) | **Corrected** | **0.18 / 0.26 (0.41°)** | 17 (0, 0, 0.23° / 0.18 mm) |
| `RND_10` | `tt Vase 208d s=0.85 d=177 c=0.39 off=35 dp=0.00 rep=0` | 39 | 11 | 0.08 / 0.16 (0.29°) | Unch(TooFew) | 0.08 / 0.16 (0.29°) | 0 |
| `RND_11` | `hh Box s=0.90 d=266 dp=0.59 st=3.2d*51` | 1 | 1 | 0.00 / 0.00 (0.00°) | Unch(TooFew) | 0.00 / 0.00 (0.00°) | 0 |
| `RND_12` | `tt Cylinder 412d s=1.01 d=194 c=0.39 off=25 dp=0.00 rep=0` | 191 | 43 | 0.32 / 0.48 (0.77°) | **Corrected** | **0.10 / 0.22 (0.28°)** | 13 (0, 0, 0.12° / 0.07 mm) |
| `RND_13` | `tt Box 440d s=1.00 d=206 c=0.50 off=42 dp=0.00 rep=0` | 156 | 37 | 0.62 / 0.86 (1.40°) | **Corrected** | **0.09 / 0.19 (0.25°)** | 22 (0, 0, 0.10° / 0.13 mm) |
| `RND_14` | `hh Cylinder s=0.93 d=285 dp=0.38 st=2.9d*45` | 1 | 1 | 0.00 / 0.00 (0.00°) | Unch(TooFew) | 0.00 / 0.00 (0.00°) | 0 |
| `RND_15` | `tt Cylinder 407d s=1.07 d=177 c=0.21 off=33 dp=0.00 rep=0` | 123 | 34 | 0.12 / 0.25 (0.36°) | Unch(NeverBack) | 0.12 / 0.25 (0.36°) | 0 |
| `RND_16` | `tt Vase 428d s=1.05 d=225 c=0.49 off=10 dp=0.00 rep=0` | 120 | 29 | 0.59 / 1.07 (1.67°) | **Corrected** | **0.13 / 0.19 (0.24°)** | 5 (0, 0, 0.06° / 0.04 mm) |
| `RND_17` | `tt Vase 403d s=0.87 d=188 c=0.31 off=5 dp=0.00 rep=2` | 8 | 3 | 0.09 / 0.13 (0.20°) | Unch(TooFew) | 0.09 / 0.13 (0.20°) | 0 |
| `RND_18` | `tt Vase 168d s=1.08 d=224 c=0.55 off=32 dp=0.00 rep=0` | 49 | 15 | 0.18 / 0.37 (0.53°) | Unch(TooFew) | 0.18 / 0.37 (0.53°) | 0 |
| `RND_19` | `tt Vase 403d s=0.99 d=201 c=0.49 off=40 dp=0.00 rep=2` | 7 | 2 | 0.05 / 0.07 (0.10°) | Unch(TooFew) | 0.05 / 0.07 (0.10°) | 0 |
| `RND_20` | `tt Box 431d s=0.80 d=238 c=0.34 off=42 dp=0.43 rep=0` | 136 | 39 | 1.51 / 1.94 (3.89°) | Unch(NeverBack) | 1.51 / 1.94 (3.89°) | 0 |

### Hold-out summary & honest finding

- **`6/20` `Corrected`**, **`78` accepted loops**, **`0` loops > 1° / 2 mm (0.00%)**, **`0` loops > 3° / 5 mm** (worst `0.25° / 0.18 mm`).
- **0 repeat scenes corrected** (`RND_17`, `RND_19` unchanged), **0 open passes corrected** (`RND_06`, `RND_10`, `RND_18` unchanged).
- **5 of 6 `Corrected` scenes improved 2.2×–8.1× at p95** (`RND_05`, `RND_09`, `RND_12`, `RND_13`, `RND_16`).
- **1 minor median regression on `RND_08` (not tuned after the run):** live error was already
  `0.193 / 0.293 mm (0.47°)` and moved to `0.254 / 0.365 mm (0.39°)` (`+0.061 mm` median vs
  0.05 mm target; `+0.072 mm` p95 within 0.10 mm target; rotation *improved* from `0.47°` to
  `0.39°`, and all 11 loops were `< 0.19° / 0.14 mm`). Cause: `RND_08` was already within the
  single-frame noise floor (~0.2 mm), yet `moved_max_mm` over the full stored-frame point lever
  exceeded `0.8 mm` so `AlreadyFits` did not block it, and pinning the entire pass strictly to
  frame 0 transferred ~0.06 mm of frame 0's individual depth noise across the trajectory.

## 8. Open items

1. **Real POP 4 recordings:** all measurements above are on exact-truth simulator passes; run
   `--replay-pass ... --after-pass` and `examples/close_pass` on the real turntable and hand-held
   recordings (P1–P5) next.
2. **Already-accurate passes (`RND_08`):** consider computing `moved_max_mm` on the views' object
   lever (not uncropped background points) or checking `gap_before_mm` in `AlreadyFits` so a pass
   already at ~0.2 mm stays unchanged.
3. **Sparse pictures on fast 420° turns (`SF_071_247`):** `KeyframeSelector`'s 4-frame window leaves
   only 20 pictures (~21° apart) on a 78-frame 420° turn, yielding 2 loops (< `min_loops = 3`).
4. **App UI integration:** not wired into the GUI yet (headless `--after-pass` and `examples/close_pass` only).
