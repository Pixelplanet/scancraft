# Colour + geometry tracking, stage 1 — S0 instrumentation, S1 proposal-anchored colour keyframes, S6 replay switches

> **Correction, 2026-12-22.** Where this report calls the colour poses' short turn a "simulator fidelity
> gap", it is wrong: the causes were in the colour tracker (still matches dragging the solve, the 2 px feature
> grid, nearest-sample depth, matching only the newest keyframes). They are fixed for the `joint` option
> only, see [stage 2](2026-12-22-colour-geometry-s2.md) section 5; stage 1 behaves as described here.

2026-12-21 · branch `agent/j-20261221-182327-8148` (base `64f6b11`) · job j-20261221-182327-8148

Stages built: **S0** (instrumentation, simulator scenes, defect-showing baselines), **S1**
(colour keyframes anchored at the colour proposal, spaced forced keyframes, silhouette
depth-edge rejection) and the **replay part of S6** (capture-record version, CLI/env switches,
`colour_diag.csv`). S2–S5 are not built; their places stay open — `ColourGeometryOptions` has
only `scope`, `anchor_at_proposal`, `edge_reject`, and `parse` refuses the later-stage tokens
(`guard`, `joint`, `veto`, `cgate`, `db`) rather than silently ignoring them.

Everything sits behind `PipelineOptions::colour_geometry` (default off) and applies only to
plain `TrackingMode::Color` on a turntable mode (scope `All` also reaches handheld Color). The
DotsPose inner pipeline (Cross Lines + Color) always gets `off()` — pinned by a test. Feature,
marker and laser passes never see the options (pinned by the bit-identical twin tests below).
`worker::COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES` is **0** — the owner flips it after local
validation; this job did not.

## 1. What was built

| Commit | Content |
| --- | --- |
| `df69a5d` | Default-scene byte hashes (depth/IR/colour of frames 1, 50, 200, turntable + handheld) committed **first**, before any edit; still green |
| `d91aeca` | S0 instrumentation: slam `pivot_diff`, `FitDiag`/`last_fit()` (reset in `set_frame_context` and `register`, `start` labels at the accepted fit, `fixed_fit` gates, `colour_diff_*` vs the colour hint); scancraft-color `ColorTrackCounters`, `AcceptEvent`/`AcceptKind`, `Corr.kf`, `static_consistent_matches`; pipeline `ColourFrameRecord`/`colour_record()`; module doc corrected (no Kabsch refit; 2D-only matches dropped under `require_depth`) |
| `fcdc777` | Simulator scenes: `vase_offset_mm`, `spin_cue_only_on_object`, `texture_cell_mm`/`texture_contrast`, `static_clutter` (box + rim arc, own hash texture), `turn_profile`/`turned_angle` (`Constant`, `Uneven`, `StopGo`, `Reverse`, `Switch`), `depth_noise_mm` |
| `28925bc` | `TurntableConfig::force_no_support` (tests only) + `PassPipeline::force_turntable_no_support` (keeps the platter depth; optional Hybrid near split) |
| `2ccc2d3` | Replay diagnostics: `ReplayTuning::colour_diag` → `colour_diag.csv` (one row per frame: colour pose, kind, withheld, inliers, depth_inliers, rms_px, accept kind, dev_deg/dev_mm, fit start, fixed-fit gates, colour_diff, final pose, state). `TrackRow` (tracking.csv) untouched |
| `913a063` | S1 wiring: `ColourGeometryOptions` on `PipelineOptions`, `KeyframeAnchor::ColourProposal` accept path (pivot-distance agreement gate, proposal-anchored world points, spaced forced keyframes), `DepthInColor::depth_range_at` + `observe()` edge rejection, `ColorTrackerConfig::colour_geometry()` |
| `1546add` | S1 unit tests (4 new in scancraft-color; the 10 pre-existing pass unchanged) |
| `c8301a6` | Simulator: static clutter on the camera's azimuth (near side), opt-in `camera_distance_mm` (default `None` = bit-identical) |
| `21ffbf8` | Pipeline: `colour_counters()` on the estimator trait, `for_capture_version`, `is_colour_geometry_pass` |
| `316f82f` | App S6: `capture.json` settings `colour_geometry_version` (Color turntable passes only), replay maps version → options (unknown version = error, not off), CLI `--colour-geometry <spec>` / `--colour-diag <csv>`, env `SCANCRAFT_REPLAY_COLOUR_GEOMETRY` / `SCANCRAFT_REPLAY_COLOUR_DIAG` in `replay_local_recording`, 2 app tests |
| `8293949` | Harness `tests/colour_geometry.rs` + `tests/common/colour_metrics.rs` (all plan scenes, §3.3 metrics, defect asserts, S1 comparisons), `scan-modes.md` note |
| `f715d79` | Harness: vase scenes' far depth window scaled to the framing (section 3) |
| `a8ef0c1` | First report draft + S1 comparison asserts (numbers since superseded by the retune below) |
| this commit | Texture retuned to cell 12 mm × contrast 0.2 (section 4 — the 0.3 draft sat outside the live inlier regime); SHH moved to the tuned texture; S1 comparison asserts restructured to what holds at the tuned texture, plan criteria printed (sections 6, 9); this report with the final numbers |

## 2. Parameter values (S1)

`ColorTrackerConfig::colour_geometry()` = `apply_anchor()` + `apply_edge()` on the legacy
defaults (run 2, after the review — section 12; the run-1 values are kept below for the
run-1 numbers in sections 5-7):

| Field | Value | Meaning |
| --- | --- | --- |
| `anchor` | `ColourProposal` | keyframes anchored at the colour proposal, world points = `proposal * sensor_point` |
| `anchor_agree_deg` / `anchor_agree_mm` | **0.75° / 3.0 mm** (run 1: 1.5° / 5.0 mm) | pivot-distance agreement gate between final pose and proposal; tightened in run 2 (F5) so it is no looser in rotation than the legacy world-origin gate it replaces (~0.76° at the live 300 mm origin distance) |
| `anchor_min_inliers` / `anchor_max_rms_px` | 25 / 2.5 px | strength gate: a weak estimate anchors nothing (`RefusedWeak`) |
| `forced_keyframe_min_step` | `Some((1.0°, 3.0 mm))` | below the 80-inlier floor a keyframe is forced only once the proposal moved this far (pivot) from the newest keyframe, else `RefusedClose` |
| `match_keyframes` | **5** (run 1: 3) | run 2 (F6): spaced keyframes are further apart in pose, so the anchored mode matches more of them |
| `edge_reject_mm` | `Some(8.0)` | a feature whose 3×3 depth neighbourhood spans more than this gets no 3D point — **only without `require_depth`** (run 2, F4): under `require_depth` a point-less feature is dropped outright, which cost cropped passes most of their colour |
| **scope** | **NoSupport passes only** (run 2, F4) | `ColorPoseEstimator` swaps the tracker to the legacy config whenever a capture volume is set, so cropped/supported passes run legacy exactly (bit-identical, asserted) |

Legacy defaults are unchanged (`FinalPose` anchor, world-origin 4 mm / 2°, `None` forced step,
`None` edge reject, `match_keyframes` 3, restart streak 5); all 10 pre-existing scancraft-color
tests pass unchanged. The two pipeline switches map independently through
`ColorTrackerConfig::apply_anchor()` / `apply_edge()`; both on = `colour_geometry()`. Capture
version 1 = `recommended()` = {scope Turntable, anchor_at_proposal, edge_reject} — with the
run-2 scoping, version 1 acts on NoSupport Color turntable passes only.

Mechanism unit test `proposal_anchoring_does_not_inherit_icp_slide` (textured plane rolling
0.5°/frame, final pose keeping 50 % of the proposal's step — a simulated ICP slide): legacy
anchoring leaves the proposal at **12.99° against a truth of 19.50°** at frame 40 (the confirmed
feedback loop); `colour_geometry()` keeps it at **19.53°** and the final-pose rate over the last
20 frames is **0.499 deg/frame against a truth of 0.5**. The other run-1 tests pin the
agreement gate (2° off refused, 0.3° off accepted), the forced-keyframe spacing, and the
depth-edge rejection; run 2 added `a_biased_proposal_beyond_the_gate_never_enters_the_map`
(F5: a 1.0°-biased proposal is refused and never enters the map under the tightened gate).

## 3. Scene framing — the plan's scenes needed one correction (read this before the numbers)

At the simulator's default framing (camera 330 mm, depth window 150–450 mm) a forced-NoSupport
Color pass **freezes**: the whole frame is registered, the static platter/desk/wall outnumber the
object in both the colour matches and the ICP correspondences, colour says "still" (often
`Fixed`) and geometry agrees. Measured on the SC2 motion at 480 frames: turn ratio 0.001,
proposals 0.001, max err 118.8° (= the full truth turn), Fixed 126. **No live pass shows this** —
live C2 keeps ~50 % of the colour step and C60 follows at 0.82 — so the live passes must have the
object dominating the frame, and the simulator scene has to reproduce that regime or its numbers
say nothing about live.

Two changes were needed, both opt-in so the default scenes stay bit-identical (hash test green):

1. **`MockMotion::camera_distance_mm`** (new, default `None`): the vase scenes frame at **150 mm**,
   which puts the vase over most of the frame, as an operator framing a part does.
2. **The depth window scales with the framing.** With the window left wide (80–450 mm) at 150 mm
   the static far desk and wall still fill the pass and it freezes again (SC2 200 frames: ratio
   0.167, share 0.007, proposals 1.09; S1 could not be evaluated there at all — section 9). The
   far limit is now the live Full-field window's 500 mm scaled by the framing (150/330 →
   **227 mm**); the near limit stays at **80 mm** so it never cuts through the turning vase (a
   sensor-fixed near edge pulls tracking towards "no motion", mock.rs). With that window the
   scenes track at all (section 5), and with the tuned texture (section 4) they sit in the live
   inlier regime.

Also corrected: the static clutter was first implemented on the far side (the azimuth the camera
looks along); the plan says "centred on the camera azimuth" and "the 140° that face the camera",
and the C60 mechanism is *near-layer* structure, so it now sits on the camera's azimuth (near
side). Note the clutter box (130 mm radius) is below the camera at 150 mm framing and out of
frame there; it is in frame at the default 330 mm (SC60).

SC60/SC60n/SXC keep the default 330 mm framing and the 150–450 mm window, as the plan specifies.
At that framing SC60 still freezes (ratio 0.000) and shows its defect through the visibility
conflict (0.101 > 0.08) rather than through losses as live C60 does; with the true device window
(250–500 mm) it freezes with conflict 0.063 — the simulator's static content at 330 mm is heavier
than live C60's view. This is a simulator fidelity limit, not a code path difference.

## 4. Simulator texture tuning (S0e)

Target (the brief's words): median colour inliers on the smooth vase **30–80** (live 33–62) and
never `Fixed` (live fact #1: every estimate is a Prior; `Fixed` needs ≥ 100 inliers). The measured
basis adds two regime facts the texture must also reproduce: every live frame is below the
80-inlier keyframe floor, so **every accepted frame is a keyframe** (fact #4 — the odometry regime
S1's forced-keyframe spacing exists for), and the fit always starts from the colour hint.

100-frame sweep on the forced vase scene at the section-3 framing (cell mm × contrast; "Fixed" =
Fixed estimates out of ~100; ratio = final turn ratio, prop = proposals'):

| cell × contrast | forced: median / max inliers, Fixed | forced ratio (prop) | cropped: median, Fixed |
| --- | --- | --- | --- |
| 7 × 1.0 | 192 / 265, 99 | 1.030 (1.030) | 211, 99 |
| 7 × 0.5 | 178 / 260, 99 | 1.045 (1.045) | 185, 99 |
| 7 × 0.3 | 134 / 190, 86 | 0.988 (0.988) | 135, 86 |
| 7 × 0.2 | 69 / 90, 0 | 0.627 (0.624) | 71, 8 |
| 7 × 0.0 | 0 / 0, 0 | 0.453 (0.000) | 0, 0 |
| 12 × 1.0 | 102 / 139, 52 | 0.991 (0.993) | 100, 50 |
| 12 × 0.5 | 97 / 126, 37 | 1.001 (1.002) | 93, 35 |
| 12 × 0.3 | 85 / 105, 5 | 0.938 (0.926) | 68, 9 |
| **12 × 0.2 (chosen)** | **37 / 52, 0** | **0.507 (0.502)** | **41, 5** (withheld 45, prop 0.962) |
| 4 × 0.5 | 272 / 362, 99 | 1.009 (1.009) | 447, 99 |

**The 100-frame window under-diverges — tuning decisions must use full-length probes.** At
12 × 0.3 the 100-frame run reads ratio 0.938, but the full 480-frame SC2 baseline at the same
settings reads 0.802; the divergence grows over the pass (the same effect makes the chosen
12 × 0.2 read median 37 inliers at 100 frames against 49 at 480 — the longer run sees more of
the vase's texture). The decisive comparison is therefore the full 480-frame SC2 baseline at
the two candidate settings:

| 480-frame SC2 baseline | median inliers | Fixed | forced keyframes | ratio (prop) | max err | accept kinds |
| --- | --- | --- | --- | --- | --- | --- |
| cell 12 × **0.3** | 88 | **74 / 479** | **64 / 480** | 0.802 (0.797) | 23.4° | Forced 64, RefusedClose 415 |
| cell 12 × **0.2** (chosen) | **49** (max 66) | **0** | **479 / 480** | 0.361 (0.360) | 75.9° | Forced 479, Restart 1 |

Chosen: **`texture_cell_mm = 12.0`, `texture_contrast = 0.2`** (`TUNED_CELL_MM`/`TUNED_CONTRAST`
in the harness). Rationale:

- **0.3 misses the brief's target on the long run** (median 88 > 80) and, worse, leaves the scene
  **outside the live regime**: 74 `Fixed` estimates (live: none) and only 64 of 480 frames below
  the inlier floor, so the every-frame-is-a-keyframe odometry (fact #4) barely occurs and S1's
  forced-keyframe spacing has almost nothing to act on. Its S1 numbers (section 6) look better
  precisely because the scene is healthier than live.
- **0.2 meets the target on every vase scene** (baseline medians: SC2 49, SC3 42, SHT 49, SCS 48,
  SHH 64 — live 33–62), **never `Fixed`** on the forced scenes, and **every baseline frame is a
  forced keyframe** (479/480 on SC2/SHT) — facts #1 and #4 reproduced. The fit-start histogram is
  `hint=479 start_world=1`: the colour hint chain carries every frame, as live.
- **Trade-off, stated as a fidelity gap:** at 0.2 the colour proposals **under-read** the turn
  (0.36) where live C2 **over-reads** (5.63°/s against a true 3.91°/s, ≈ 1.44×, fact #3). At
  live-like inlier counts this simulator measures the turn *worse* than the live scanner does.
  Section 6 shows what that means for S1's outcome criteria; the owner's live A/B is the arbiter.

SHH (handheld) now also uses the tuned texture — see section 9, item 11.

## 5. Baseline numbers (S0 acceptance; options off = the old code bit for bit)

All scenes Color unless noted; vase scenes at 150 mm framing, window 80–227 mm, tuned texture
(section 4); SC60/SC60n/SXC at 330 mm, window 150–450 mm, default motion. `ratio` = final poses'
turn about the truth axis over the truth's turn (tracked frames after 20); `prop` = the colour
proposals' own ratio; `share` = Σ signed final steps / Σ signed colour corrections about the axis
(the kept share; live C2 = 0.50 — signed sums, so it can exceed 1 or go negative when steps
cancel); err = max relative pose error vs truth; fused_wrong = fused (slam-keyframe) frames whose
cumulative relative error vs frame 0 exceeds 2.5° / 8 mm; ms = median `pl.pose` / `slam.register`
/ `color_estimate` from the final single-threaded suite run on an otherwise idle 6-core sandbox
(earlier batch runs under parallel load showed the same ordering with inflated absolutes —
section 7).

| scene | tracked / lost | ratio (prop) | share | max err ° / mm | fused_wrong | max conflict | Prior / Fixed / withheld | med inliers | ms pose / reg / color | truth turn |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| SC2 (480 f, 0.25°/f, forced) | 480 / 0 | **0.361** (0.360) | 1.211 | 75.90 / 203.95 | 25 | 0.007 | 479 / **0** / 0 | **49** | 9.41 / 27.76 / 9.41 | 120° |
| SC3 (520 f, 0.75°/f, forced) | 360 / 160 | **0.554** (0.553) | 1.204 | 108.22 / 222.63 | 86 | 0.116 | 357 / **0** / 0 | **42** | 9.24 / 29.22 / 9.23 | 269° |
| SC60 (600 f, 0.3°/f, forced) | 600 / 0 | 0.000 (0.001) | 0.001 | 179.67 / 571.37 | 0 | **0.101** | 388 / 211 / 0 | 96 | 11.82 / 121.72 / 11.82 | 180° |
| SC60n (SC60 + 0.8 mm noise) | 600 / 0 | 0.000 (0.001) | 0.002 | 179.68 / 571.53 | 0 | 0.091 | 408 / 191 / 0 | 95 | 12.83 / 174.54 / 12.83 | 180° |
| SXC (520 f, 0.75°/f, cropped) | 520 / 0 | 1.000 (0.999) | 1.365 | 0.81 / 3.02 | 0 | 0.003 | 488 / 0 / 21 | 45 | 4.82 / 19.13 / 4.82 | 389° |
| SHT (480 f, Uneven→StopGo, forced) | 480 / 0 | **0.384** (0.383) | 1.176 | 63.19 / 176.92 | 22 | 0.008 | 479 / **0** / 0 | **49** | 9.30 / 27.22 / 9.30 | 105° |
| SCS (480 f, cropped vase) | 480 / 0 | 0.662 (**0.989**) | 0.108 | 42.75 / 120.79 | 77 | 0.000 | 340 / 56 / 74 | 48 | 6.12 / 10.12 / 6.12 | 120° |
| SHH (300 f, handheld, tuned texture) | 300 / 0 | 0.808 (0.809) | 0.971 | 29.27 / 82.33 | 72 | 0.001 | 299 / **0** / 0 | 64 | 9.25 / 28.41 / 9.25 | 150° |

Defect asserts (all green; they stay green forever because off = the old code):

- **SC2** `ratio < 0.9 ∨ share < 0.8 ∨ max_rot_err > 4°` → 0.361 < 0.9 ✓ (and err 75.9° > 4°).
  Reproduces **C2's under-turn and drift**, in the live inlier regime (median 49, never Fixed,
  479/480 frames forced keyframes = measured basis #1/#4). Accept kinds: `Forced=479 Restart=1`;
  fit starts `hint=479 start_world=1` — the hint chain carries every frame, as live.
- **SC3** `drift > 0.5°/rev ∨ ratio < 0.97` → 0.554 < 0.97 ✓ (and, after the run-2 metric fix
  in section 12/F2, drift now measures **20.35°/rev over 200 pairs** — pairs may span loss
  gaps, so the run-1 claim that no revolution pairs survive the losses was wrong). Reproduces
  **C3** (fast turn): under-turn plus 160 lost frames with max conflict 0.116.
- **SC60** `lost > 0 ∨ max conflict > 0.08` → conflict **0.101** > 0.08 ✓. Reproduces **C60's
  mechanism** (static near-layer structure standing in front of the measurement) through the
  visibility conflict; at this framing the pass freezes instead of losing frames (section 3).
  Unaffected by the texture retune (default motion).

**SCS is the scene that reproduces live C2's *pattern* most closely:** the proposals read the turn
almost perfectly (0.989) while the final pose keeps 0.662 — colour measures, geometry drops part
of the step (live C2 keeps 0.50). Its forced-NoSupport twin SC2 does *not* reproduce that pattern
(proposals under-read too, 0.360). The difference between the twins is what colour sees: cropped
passes depth-mask colour to the object; NoSupport registers whole frames (measured basis #6), so
the static platter, desk and clutter share the colour map. This contrast is the key evidence for
the section-6 analysis.

Fit-start histograms (baseline): SC2 `hint=479 start_world=1`; SC3 `current=1 hint=357
start_world=1 velocity=1`; SC60 `fixed=211 hint=388 start_world=1`; SXC `hint=488 start_world=1
velocity=31`; SHT `hint=479 start_world=1`; SCS `fixed=56 hint=340 start_world=1 velocity=83`;
SHH `hint=299 start_world=1`. Accept-kind histograms and the full counter sets are quoted in
section 6 and printed by every test run (`print_run`).

## 6. S1 numbers against the baseline (anchor + edge)

**Run-1 numbers below** (gate 1.5°/5.0 mm, match_keyframes 3, S1 active on all Color turntable
passes). Run 2's review fixes changed the config (section 2) and the scoping (S1 acts on
NoSupport passes only) — the **final numbers are in section 12**; the run-1 table is kept
because sections 4-5 and the tuning discussion reference it.

| scene | ratio base → S1 | prop base → S1 | max err ° base → S1 | fused_wrong | lost | med inliers | color ms base → S1 (same run) | plan criteria |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| SC2 | 0.361 → **0.600** | 0.360 → 0.509 | 75.90 → **50.02** | 25 → **44** | 0 → 0 | 49 → 33 | 9.41 → 9.25 | gap closure **37 %** (plan ≥ 50 %) ✗; prop 0.509 ∉ [0.97, 1.03] ✗; **fused_wrong +19 ✗**; lost ✓; cost ✓ |
| SC3 | 0.554 → **0.561** | 0.553 → 0.499 | 108.22 → **92.29** | 86 → 85 | 160 → 158 | 42 → 21 | 9.26 → 9.08 | ratio within 0.01 ✓; lost ≤ ✓; forced/10° 13.30 → 0.93 (**14×**, plan ≥ 3×) ✓ — **all met** |
| SHT | 0.384 → **0.644** | 0.383 → 0.598 | 63.19 → **38.06** | 22 → 37 | 0 → 0 | 49 → 36 | 9.22 → 9.05 | lost ≤ ✓ (the only plan assert for SHT); ratio +0.26, err −40 % |
| SXC | 1.000 → 1.000 | 0.999 → 0.930 | 0.81 → 1.29 | 0 → 0 | 0 → 0 | 45 → 27 | 4.84 → 4.71 | ratio ✓; lost ✓; forced/10° 12.4 → 2.2 (5.5×, plan ≥ 3×) ✓ |
| SC60 | 0.000 → −0.000 | 0.001 → 0.000 | 179.67 → 179.70 | 0 → 0 | 0 → 0 | 96 → 67 | 11.50 → 11.20 | lost ✓; ratio within 0.01 ✓; Fixed estimates 211 → 8 (edge rejection stops static `Fixed`) |
| Feature twins (F-SC2, F-SC60, F-SXC) | — | — | — | — | — | — | — | **bit-identical off vs recommended, 120 frames each** ✓ |

Accept counters behind the numbers (baseline → S1):

- **SC2**: `added 480 → 38` (forced keyframes spaced **12.6×** — the mechanism working),
  `Forced 479 → 29`, and S1's gates all fire: `RefusedDeviation 104, RefusedClose 223,
  RefusedWeak 66, RefusedUnanchored 49`; `restarts 1 → 9`; `static_consistent 0 → 917` (the
  counter needs ≥ 1° between keyframe and pose, so at one-keyframe-per-frame baseline it cannot
  fire — the 917 are real static-consistent matches once keyframes are spaced).
- **SC3**: `added 359 → 55`, `Forced 357 → 25`, `RefusedDeviation 39, RefusedClose 77,
  RefusedWeak 73, RefusedUnanchored 118`, `restarts 2 → 30`.
- **SHT**: `added 480 → 32`, `RefusedDeviation 139, RefusedClose 193, RefusedWeak 60,
  RefusedUnanchored 56`, `restarts 1 → 10`.
- **SXC**: `withheld 21 → 147`, `added 485 → 122` (Added 4 + Forced 87 + Restart 31) — edge
  rejection under `require_depth` drops silhouette features, so colour is weaker and geometry
  carries the pass (fit starts shift to `velocity=304`); ratio and lost unchanged.

**Which plan criteria are not met, and why (say so, do not silently deviate):**

- **SC2's outcome criteria are not met** (prop 0.509 vs [0.97, 1.03]; gap closure 37 % vs ≥ 50 %;
  fused_wrong 25 → 44). Root cause, with evidence: at the tuned texture the NoSupport vase
  scene's colour proposals **themselves under-read the turn** (0.360 at baseline). Anchoring
  keyframes at the proposal cannot recover a turn colour never measured — the mechanism unit
  test proves the anchoring math itself (19.53° against 19.50° truth, section 2), and the
  cropped twin **SCS proves this scene can measure the turn when colour is depth-masked to the
  object** (prop 0.989 at baseline, median inliers 48 — the same inlier count as SC2's 49). What
  differs is what colour sees (section 5): NoSupport registers whole frames, so static structure
  shares the colour map and pulls the estimate towards "no motion". Live C2 is also NoSupport
  but its colour **over**-reads (1.44×) — the live object must dominate its colour view far more
  than the simulator vase does at ~49 inliers. **This is a simulator fidelity gap, not a code-path
  difference**, and it is why the plan's SC2 acceptance numbers (written expecting proposals that
  read ≈ 1.0) do not hold here. S1 still improves both ratios (proposals 0.36 → 0.51, final 0.36
  → 0.60), halves the keyframe count, and cuts color ms; the test asserts those improvements and
  prints the plan criteria with their measured values.
- **fused_wrong rises on SC2 (25 → 44) and SHT (22 → 37).** fused_wrong counts fused frames whose
  cumulative error vs frame 0 exceeds 2.5° / 8 mm; in these scenes the pass under-turns massively
  (truth 120°, estimated 43–77°), so many late frames are far off and S1 shifts which frames
  cross the threshold. **Yellow flag against the owner rule "never fuse at a wrong pose": on the
  live replays, watch fused_wrong** (per-frame poses are in `colour_diag.csv`). If S1 raises it
  live, dropping instead of fusing needs the S4 veto work.
- **SC3 meets all its plan criteria at the tuned texture** — at 0.3 it did not (ratio 0.763
  against baseline 0.828, lost 166 against 163): the fast-scene worry does not reproduce in the
  live inlier regime. Ratio 0.561 vs 0.554 (within 0.01), lost 158 ≤ 160, forced keyframes per
  10° down 14× (plan ≥ 3×), max err 108.2° → 92.3°.
- **Restarts rise** (SC2 1 → 9, SC3 2 → 30, SHT 1 → 10): when the agreement gate refuses a
  deviating final pose the pending observation sometimes never anchors and the map restarts from
  a geometry pose (`RefusedUnanchored`). Each restart re-anchors colour at an ICP pose,
  partially re-introducing the lag S1 removes. Watch the accept-kind column live.
- **SXC is neutral** (ratio 1.000 both, lost 0 both); colour gets weaker (inliers 45 → 27,
  withheld 21 → 147) because edge rejection drops silhouette features under `require_depth`.
- **SC60**: S1 is not the C60 fix (that is S2's static guard, not built here). The pass stays
  frozen at this framing; edge rejection cut the static `Fixed` estimates 211 → 8.

For reference, the superseded 0.3-texture numbers (regime contradicting live facts, section 4):
SC2 baseline ratio 0.802 → S1 0.937 (gap closure 68 %, prop 0.928, err 23.4° → 8.6°, fused_wrong
41 → 40); SC3 baseline 0.828 → S1 0.763 (worse), lost 163 → 166. They are quoted so the owner
can see how much of S1's apparent benefit came from the scene being healthier than live.

## 7. Timings

`color_estimate_ms` median, same run, baseline → S1 (final single-threaded suite, idle 6-core
sandbox): SC2 9.41 → 9.25 ms; SC3 9.26 → 9.08 ms; SHT 9.22 → 9.05 ms; SXC 4.84 → 4.71 ms; SC60
11.50 → 11.20 ms. **S1 never costs more than the baseline in these runs** (plan criterion:
within +0.3 ms ✓ everywhere) — with keyframes spaced, colour matches against fewer, older
keyframes and often refuses early. Earlier batch runs with 4–5 scenes in parallel on the same
6 cores showed the same ordering with inflated absolutes (e.g. SC2 12.52 → 10.85 ms), so the
conclusion is load-independent; the owner's live replay measures the real cost.
`slam.register` dominates the frame cost (10–175 ms depending on scene); S1 does not touch it.
No `cg.anchor` prof span was added (no new timing was needed).

## 8. Replay switches (S6) — the owner's A/B

- **Capture record**: `capture.json` settings gain optional `colour_geometry_version` (absent =
  0 = off), written only for plain Color turntable passes (`is_colour_geometry_pass`); a Feature
  pass records nothing new (test). `worker::COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES = 0` — flip
  after local validation. Version 1 = {scope Turntable, anchor, edge}. Replay maps the recorded
  version through `ColourGeometryOptions::for_capture_version`; an unknown version is an **error**,
  not off (replaying with different rules than the pass ran with would silently give different
  poses). A pass without the field replays bit-identically to before (test).
- **CLI**: `scancraft --replay-pass <project> <id> [--colour-geometry <spec>] [--colour-diag
  <csv>]`; the spec overrides the recorded version (`ColourGeometryOptions::parse`: `anchor`,
  `edge`, `all-scope`, `off`; later-stage tokens are refused with an error).
- **Env for the ignored live test**: `SCANCRAFT_REPLAY_COLOUR_GEOMETRY` (e.g. `anchor,edge`) and
  `SCANCRAFT_REPLAY_COLOUR_DIAG` (csv path) in `replay_local_recording`; without them it behaves
  exactly as today.
- **App test**: a simulator Color turntable recording made with version 1 replays to the live
  poses (< 0.0001 mm), run twice in one process; a Feature pass records nothing new.
- `colour_diag.csv` columns: frame, device_ms, turntable_state, colour pose (qx qy qz qw tx ty
  tz), kind, withheld, inliers, depth_inliers, rms_px, accept kind, dev_deg, dev_mm, fit start,
  fixed-fit gates (inliers/limit/ratio/rmse/conflict/passed), colour_diff_deg/mm, final pose,
  state.

Suggested owner procedure per live pass (C2, C3, C60, XC, and the Feature passes): replay once
with no override (recorded version = off for old passes) and once with
`--colour-geometry anchor,edge --colour-diag <csv>`; compare net turn rate against the Feature
pass, lost frames, fused-wrong frames, and the cost columns; the Feature passes must stay
bit-identical (0.000 mm).

## 9. Deviations from the plan (complete list)

1. **§3.3 colour-share numerator/denominator appear swapped.** The plan's literal wording (colour
   step in the numerator, final step in the denominator) would read C2 as 2.0, not the measured
   0.50; the harness computes share = Σ final step / Σ colour correction, matching the measured
   basis and the `< 0.8` defect threshold. Documented in `colour_metrics.rs`.
2. **Scene framing (section 3)** — the biggest one: `camera_distance_mm` added (opt-in, default
   bit-identical), vase scenes at 150 mm, far window scaled to 227 mm; without it the forced
   scenes freeze and no live pass does. The static clutter moved to the camera's azimuth (near
   side). SC60 at the default framing freezes instead of losing frames; its defect shows via the
   visibility conflict.
3. **`AcceptKind::RefusedUnanchored` added** — the legacy `accept()` has a return path (geometry-
   only final pose while colour holds a map and is not restarting) that none of the listed kinds
   describes; it is counted and reported separately.
4. **`ColourGeometryOptions::parse` refuses the later-stage tokens** (`guard`, `joint`, `veto`,
   `cgate`, `db`) with an error instead of accepting them: the struct has only the S1 fields, and
   silently accepting a token whose stage is not built would run a pass with less than its name
   says.
5. **`TurnProfile::Switch { at, before, after }` added** — SHT needs a profile that changes
   mid-pass (Uneven for 240 frames, then StopGo); the plan's four profiles cannot express it.
6. **Harness metric bugs found and fixed during bring-up**: (a) `theta_deg` must canonicalise the
   quaternion sign (q and −q are the same rotation; without it per-frame angles cancel — a first
   SXC run read ratio 0.04 with max err 0.81°); (b) drift-per-revolution pairs must sum per-frame
   steps (prefix sums), because a 360° relative rotation canonicalises to ~0°.
7. **Test-only hooks**: `WorkerConfig::colour_geometry_version` / app
   `colour_geometry_version_override` (None in the app) let the version-1 replay test make a live
   run with version 1 without flipping the constant; new passes still use the constant.
8. **S1 acceptance criteria not met on SC2** (proposal ratio, gap closure, fused_wrong) — section
   6, with the root-cause evidence. The plan's criteria assume the tuned scene's proposals read
   ≈ 1.0; at live-like inlier counts this simulator's NoSupport colour under-reads, so the
   criteria are reported as not met rather than retuned. **The plan's parameter values were not
   retuned.** SC3's criteria, not met at the first texture, are met at the tuned one.
9. `JointDiag` (S3) is absent — `FitDiag.joint` does not exist yet; S3 adds it.
10. No `cg.anchor` prof span (section 7).
11. **SHH uses the tuned texture** (the plan's SHH row names no texture). At the default strong
    texture SHH showed no defect and contradicted live fact #1 (ratio 1.007, max err 2.0°,
    inliers 221, **all 299 estimates Fixed**); with the tuned texture it reads ratio 0.808, max
    err 29.3°, inliers 64, never Fixed. SHH is baseline-only (the options do not reach handheld
    at scope Turntable).
12. **Tuning used full-length probes, not the 100-frame sweep** (section 4): the 100-frame window
    under-diverges (12 × 0.3 reads 0.938 at 100 frames, 0.802 at 480), so the texture choice was
    made on 480-frame baselines. The sweep table is kept for reference and `cg_texture_tuning`
    re-runs it.
13. **Run 2, review F5: the agreement gate is 0.75°/3.0 mm, not the brief's 1.5°/5.0 mm** —
    tightened so the proposal gate is no looser in rotation than the legacy world-origin gate it
    replaces; the measured sim cost (SC2 ratio 0.600 → 0.520) is in section 12.
14. **Run 2, review F4: the S1 switches act on NoSupport passes only.** With a capture volume set
    (cropped/supported), the estimator runs the legacy tracker config exactly (bit-identical,
    asserted). The plan's SXC forced-keyframe criterion is therefore not applicable on cropped
    passes; the ablation evidence is in section 12.
15. **Run 2, review F6: `match_keyframes` 5 in the anchored mode** (spaced keyframes are further
    apart in pose). The restart streak stays at the legacy 5 — lengthening it to 15 was measured
    and reverted (section 12); the restart rise on the NoSupport sim scenes remains open and is
    flagged for the owner's live A/B.
16. **Run 2, review F2: the drift metric compares the absolute truth turn** (the signed test never
    fired on these negative-turn scenes); SC3/SXC drift values now exist and section 5 is
    corrected. **Review F1:** the brief's SC2 criteria are asserted verbatim in
    `cg_sc2_s1_plan_criteria`, marked known-failing (section 12).

## 10. What the simulator predicts for the owner's live checks

**Run 2 update (section 12 has the final numbers):** the config changed (gate 0.75°/3.0 mm,
match 5) and S1 now acts on NoSupport passes only.

- **C2 (slow, round object)**: expect improvement, magnitude uncertain. The sim's slow forced
  scene gains turn ratio (0.36 → ~0.52 at the final config) with lost unchanged and cost lower;
  the mechanism unit test says anchoring works when colour measures the turn — and live C2's
  colour over-reads, i.e. measures it. But the sim's NoSupport colour under-reads, so the sim
  cannot promise the net rate lands within 5 % of the Feature pass (3.91°/s); that is exactly
  what the live A/B must measure. **Watch fused_wrong and the Restart accept kind**
  (section 12, F1/F6): both rose in the sim's forced vase scenes.
- **C3 (fast)**: run 1 said neutral-to-slightly-better; run 2's final numbers are in section 12.
  Still check C3 early live.
- **C60 (box, static near-layer structure)**: S1 is not the C60 fix (S2's static guard). Expect
  no C60 improvement from this stage; edge rejection still cuts the sim's static `Fixed`
  estimates 211 → 8.
- **XC (cropped controller)**: **bit-identical in the sim** — after the run-2 scoping (F4) the
  switches are inactive on cropped passes, so a live XC replay with version 1 runs the legacy
  colour config exactly (0.000 mm against the off replay). XC's drift goal stays with S4/S5.
- **Feature passes**: bit-identical in the sim (three twins, 120 frames each); the options never
  reach a Feature pipeline, so live Feature replays must also be 0.000 mm.
- **Cost**: S1 was never more expensive than baseline in any sim scene; expect ≤ +0.5 ms live.

## 11. Verification

Run-1 verification, at 32cd28a (kept for the run-1 numbers in sections 5-7); the run-2
verification at the final commit state is in section 12. All suites `--release` (simulator
tests always: dev is opt-level 1).

- `cargo test --release -p scancraft-color -p scancraft-slam -p scancraft-driver -p scancraft-pipeline`
  — **336 passed, 0 failed** in total: scancraft-color 14 (10 pre-existing unchanged + 4 new S1),
  scancraft-slam 109, scancraft-driver 70 (incl. the default-scene hash test), scancraft-pipeline
  lib 96 + 2 ignored, and the integration targets mock_turntable 16, tracking_gates 9,
  global_marker_map 2 + 1 ignored, laser_metro_prepared 2, laser_pose_led 3, parallel_frames 1,
  turntable_table_markers 10, colour_geometry non-ignored 3 (smoke, options parse, DotsPose-off).
- Ignored `cg_` scenes: `cargo test --release -p scancraft-pipeline --test colour_geometry --
  --ignored --nocapture --test-threads=1` — **15 passed, 0 failed** (2208 s, single-threaded on an
  idle sandbox): all baselines with their defect asserts, the S1 comparisons (SC2 asserts the
  ratio improvements and prints the plan criteria; SC3 and SXC assert the plan criteria through
  `check_s1_fast_scene`; SC60, SHT lost ≤ baseline), the Feature twins bit-identical ×3, and the
  texture sweep. Every number in sections 4–7 comes from this run; earlier parallel batch runs
  reproduced all counts and ratios exactly (only ms differed).
- `cargo test --release -p scancraft --bin scancraft -- --skip discovery` — **696 passed,
  0 failed**, 29 ignored (incl. the 2 new S6 tests: version-1 recording replays to the live poses
  < 0.0001 mm twice in one process; a Feature pass records nothing new; a pass without the field
  replays bit-identically).
- `cargo test --release -p scancraft --test e2e_pipeline_test` — 1 passed.
- Default-scene hashes equal at every commit (the hash test is in the driver suite, green above).

## 12. Review — run 2: fixes for the independent review of 32cd28a

The independent review of run 1 (HEAD 32cd28a) returned 10 findings (1 high, 5 medium, 4 low).
Each was treated as a claim to check, verified against the code, and re-measured on the
simulator before fixing. Verdicts: **all six high/medium findings held**; of the lows, F7, F8
and F10 are fixed, F9 is accepted as a documented limit (its effect is bounded by the new
ablation). Every fix has a test that fails on the pre-fix code and passes now; the scene-level
tests run the full pipeline end to end and never feed the true pose to the tracker (truth is
used by the metrics only).

### F1 (high) — SC2 plan criteria not met, asserts relaxed — held, made explicit

The run-1 test asserted only improvements and printed the plan criteria. Now
`cg_sc2_s1_anchor_edge` asserts what holds (both turn ratios improve, lost ≤ baseline, color ms
within +0.3) and prints the plan criteria with their values, and the new
**`cg_sc2_s1_plan_criteria`** asserts the brief's four SC2 criteria verbatim — proposals within
[0.97, 1.03], gap closure ≥ 50 %, fused_wrong ≤ baseline, lost ≤ baseline — marked
`#[ignore = "known failing: S1 plan criteria not met on the SC2 sim scene ..."]`. It fails
loudly (run-2 final config: prop 0.496, gap closure ~25 %, fused_wrong 40 vs 25; lost 0 ≤ 0
holds) instead of being asserted away, and goes green when the scene or the mechanism meets the
criteria. Root cause unchanged and now backed by the ablation (F4): the sim's NoSupport colour
under-reads the turn at live-like inlier counts (fidelity gap), so anchoring cannot recover a
turn colour never measured. `COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES` stays **0**; the owner's
live A/B must check fused_wrong from `colour_diag.csv` (accept kind + dev columns).

### F2 (medium) — drift-per-revolution metric never evaluated — held, fixed

`colour_metrics.rs` compared the **signed** truth turn against +360°, but these scenes'
sensor-in-turntable-frame turn is negative (SXC total −389.25°), so no pair ever qualified.
Fixed to `(turn.abs() - 360.0).abs() <= 2.0`. New unit test
`drift_per_revolution_counts_pairs_when_the_truth_turn_is_negative` drives `compute()` with a
−0.75°/frame truth (fails on the old metric: 0 pairs; passes now: ~200 pairs, drift 0 and ~2°/rev
for a 2°/rev lead). SXC tests assert `rev_pairs > 0` wherever the tracked truth turn ≥ 362°.
New measurements: **SXC baseline drift 0.30°/rev over 200 pairs** (was "0.00 over 0 pairs");
**SC3 baseline 20.35°/rev over 200 pairs** (pairs may span loss gaps — the run-1 §5 claim that
no pairs survive the losses is corrected there). The brief's drift criterion is now measurable.

### F3 (medium) — baselines do not reproduce the live mechanism — held, pinned

`cg_scs_baseline` now asserts the live-pattern mechanism on SCS (the scene that reproduces it):
proposals within [0.97, 1.03] (0.989), colour share < 0.8 (0.108), ratio < 0.9 (0.662). The
SC2/SC3/SC60 baseline tests state plainly in comments that they are **not** live reproductions,
with the numbers (SC2 prop 0.360 vs live over-read 1.44×; SC3 share 1.204 vs live 0.86; SC60
frozen at this framing, defect via conflict 0.101). SCS cannot be an S1 *acceptance* scene after
the F4 fix — S1 is inactive on cropped passes by design — so no simulator scene can be one; that
is stated in `cg_scs_s1_anchor_edge` and the owner's live A/B is the arbiter.

### F4 (medium) — S1 degrades colour on cropped passes, unasserted — held, fixed and asserted

The new ablation tests separated the cause (numbers below measured on the pre-fix code, where
S1 was still active on cropped passes). On SXC (cropped): **edge-only was never the
problem** (identical to baseline once gated), **anchor-only was**: withheld 21 → 164, colour
estimates 509 → 390, restarts 3 → 25, median inliers 45 → 31, fit starts shift to velocity —
with **no** ratio benefit (1.000 both) and no drift benefit (0.30 → 0.29°/rev). The ablation
test panicked on these asserts before the fix and passes now. Fix, two layers:
(a) tracker: edge rejection drops a feature's 3D point only when the feature stays 2D-only
anyway (not under `require_depth`); (b) pipeline: `ColorPoseEstimator` swaps the tracker to the
**legacy config whenever a capture volume is set** — cropped/supported passes run legacy
exactly. Asserted: on SXC and SCS every S1 variant (anchor-only, edge-only, anchor+edge) is
**bit-identical to the baseline** (520/480 frames, poses and lost/skipped flags) — the strongest
form of the owner rule "supported-turntable behaviour must not get worse". Deviation: the
plan's SXC forced-keyframe criterion (↓3× per 10°) is not applicable on cropped passes; live XC
shows no step-drop defect (share 1.00) for S1 to fix, and XC's drift goal stays with S4/S5.

### F5 (medium) — a biased proposal can enter the map, untested — held, fixed

The agreement gate was 1.5°/5.0 mm at the pivot — about 2× looser in rotation than the legacy
world-origin gate it replaces (~0.76° at the live 300 mm origin distance). Tightened to
**0.75°/3.0 mm**. New unit test `a_biased_proposal_beyond_the_gate_never_enters_the_map`
drives a deliberately biased proposal: 1.0° off the final pose (inside the old gate, outside the
new) → `RefusedDeviation`, keyframe count unchanged, map does not hold the biased pose — **fails
on the old gate, passes now**; 0.5° (inside) → accepted and the keyframe is anchored at the
proposal, not the final. Sim cost, measured honestly (final suite): on SC2-S1 the
final-vs-proposal deviation has p50 0.736° / p90 2.481° / max 4.795°; 187 of 480 frames (39 %)
deviate more than 0.75° from the proposal (91 = 19 % more than 1.5°), and 126 of 480 estimates
(26 %) are refused by the gate (`RefusedDeviation`). The SC2 ratio reads 0.520 instead of 0.600
at the old gate (fused_wrong 40 instead of 44). Live deviations are expected far smaller (live
shares 0.50-1.00 of a ~0.3-1°/frame step ⇒ ~0.1-0.3°), so the gate should rarely fire live; the
owner's A/B confirms.

### F6 (medium) — restarts re-anchor at the ICP pose and rise — held, mitigations measured, budget asserted known-failing

Both candidate mitigations were implemented and measured during run 2. `match_keyframes`
3 → 5 in the anchored mode: **kept** (committed; spaced keyframes sit further apart in pose, so
the anchored mode matches more of them) but it did not reduce restarts. Lengthening the restart
streak 5 → 15: **reverted** after measuring — on SC2 anchor+edge it made things worse (ratio
0.520 → 0.392, fused_wrong 40 → 48): the stale map is kept longer during failure bursts than the
restart costs. (Both measurements were run-2 experiments on scratch builds; the committed tree
keeps streak 5, and the in-tree ablation test pins the final-config numbers below.) The reviewer's
suggested budget is now asserted in the new **`cg_sc2_s1_restart_budget`** (restarts ≤ 2×
baseline on SC2), marked known-failing exactly like F1's plan-criteria test: it fails loudly
("restarts 13 > 2x baseline 1") instead of being asserted away, and goes green when the
mechanism or the scene meets the budget. The restart
behaviour is therefore unchanged and the rise (final suite: SC2 1 → 13, SC3 2 → 33, SHT 1 → 14)
is **open**: the estimate-failure bursts that trigger restarts come from the sim's NoSupport
colour under-read making proposal-anchored keyframes mutually inconsistent (a fidelity-gap
symptom), and each restart re-anchors the map at the final pose, re-baking lag. Owner: watch the
accept-kind column (`Restart`) and `refused_*` counters in `colour_diag.csv` on the live replays.

### Low findings

- **F7 fixed**: the gate test's accept side now really sits 0.3° off the proposal (was 0.0) and
  asserts `dev_deg ≈ 0.3`.
- **F8 fixed**: the simulator's static clutter azimuth is the rig's base yaw, not the per-frame
  swayed yaw (with `sway` it used to rotate with the camera); without sway nothing changes —
  the default-scene hash test stays green.
- **F9 accepted as a documented limit**: `edge_reject_mm = 8.0` is an absolute depth span over a
  3×3 neighbourhood, ignoring pixel footprint, distance and slope. The new ablation bounds its
  effect (SC2 edge-only ≈ baseline: ratio 0.354 vs 0.361, fused_wrong 24 vs 25; SC60 static
  Fixed estimates 211 → 8 kept). Footprint/slope scaling is S2+ work.
- **F10 fixed**: `colour_diag.csv` writes `turntable_state` without debug quotes.

### Final config and scene numbers (run 2)

Config: gate 0.75°/3.0 mm, match_keyframes 5, restart streak 5 (legacy), edge rejection only
without `require_depth`, both switches active on NoSupport passes only. All numbers from the
final single-threaded suite run (see Verification below); baselines unchanged from section 5
except where the metric fix adds drift values.

| Scene (frames) | turn ratio base → S1 | proposals base → S1 | fused_wrong | lost | restarts | drift °/rev (pairs) | color ms base → S1 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| SC2 (480) | 0.361 → **0.520** | 0.360 → 0.496 | 25 → **40** | 0 → 0 | 1 → 13 | — (120° turn) | 9.07 → 9.06 |
| SC2 anchor-only (ablation) | 0.361 → 0.545 | 0.360 → 0.547 | 25 → 33 | 0 → 0 | 1 → 12 | — | 9.07 → 9.05 |
| SC2 edge-only (ablation) | 0.361 → 0.354 | 0.360 → 0.353 | 25 → 24 | 0 → 0 | 1 → 1 | — | 9.07 → 9.08 |
| SC3 (360 tracked / 520 est) | 0.554 → **0.563** | 0.553 → 0.441 | 86 → 85 | 160 → 160 | 2 → 33 | 20.35 → 19.63 (200) | 9.07 → 9.04 |
| SC60 (600) | 0.000 → −0.000 | 0.001 → 0.000 | 0 → 0 | 0 → 0 | 1 → 1 | — | 11.43 → 11.14 |
| SHT (480) | 0.384 → **0.666** | 0.383 → 0.548 | 22 → **41** | 0 → 0 | 1 → 14 | — | 9.03 → 8.99 |
| SXC (520, cropped) | 1.000 → 1.000, **bit-identical** | 0.999 → 0.999 | 0 → 0 | 0 → 0 | 3 → 3 | 0.30 → 0.30 (200) | 4.72 → 4.73 |
| SCS (480, cropped) | 0.662 → 0.662, **bit-identical** | 0.989 → 0.989 | 77 → 77 | 0 → 0 | 2 → 2 | — | 6.01 → 6.00 |
| SHH (300, baseline only) | 0.808 | 0.809 | 72 | 0 | 1 | — | 8.93 |
| SC60n (600, baseline only) | 0.000 | 0.001 | 0 | 0 | 1 | — | 12.79 |
| Feature twins (120 each) | F-SC2, F-SC60, F-SXC **bit-identical** off vs recommended | | | | | | |

- **SC2 plan criteria** (asserted verbatim in the known-failing `cg_sc2_s1_plan_criteria`):
  proposals 0.496 ∉ [0.97, 1.03] ✗; gap closure 25 % < 50 % ✗; fused_wrong 40 > 25 ✗;
  lost 0 ≤ 0 ✓. The test fails on the first criterion and goes green when the scene or the
  mechanism meets all four.
- **SC3 plan criteria** (asserted in `cg_sc3_s1_anchor_edge`): ratio within 0.01 (0.563 vs
  0.554) ✓; lost ≤ baseline (160 = 160) ✓; forced keyframes per 10° down ≥ 3× (13.30 → 0.30,
  44×) ✓.
- **SC60** stays frozen at this framing (section 3); its defect shows via max visibility
  conflict 0.101 > 0.08 (baseline), and S1 leaves it frozen (static Fixed estimates 211 → 8,
  conflict 0.103).
- **Deviation, final vs proposal at the pivot** (printed by every run): SC2 baseline p50 0.088°
  / max 0.466° (0 frames > 0.75°); SC2-S1 p50 0.736° / p90 2.481° / max 4.795° (187 of 480
  frames > 0.75°, 91 > 1.5°); SC3-S1 p50 0.740° / max 4.542°; SHT-S1 p50 0.555° / max 3.806°;
  SXC p50 0.295° / max 0.922° (7 > 0.75°, identical under S1). This is the sim's NoSupport
  fidelity gap showing up as proposal-vs-geometry disagreement, and it is what the tightened
  gate refuses (F5).
- ms = colour pose estimate per frame, single-threaded on an idle sandbox; `slam.register`
  dominates frame cost and is untouched by S1. S1 is never above baseline on color ms.

### Verification (run 2)

All runs `--release` on Linux, final binary (HEAD of this branch), single-threaded where noted.

- Workspace suites `cargo test --release -p scancraft-color -p scancraft-slam -p scancraft-driver
  -p scancraft-pipeline`: **0 failed** — color 15, slam 109, driver 70 (incl. the default-scene
  hash test), pipeline lib 96 + 2 ignored, colour_geometry non-ignored 4 (smoke, options parse,
  DotsPose-off, and the new drift-metric unit test) + 20 ignored, mock_turntable 16,
  tracking_gates 9, turntable_table_markers 10, global_marker_map 2 + 1 ignored,
  laser_metro_prepared 2, laser_pose_led 3, parallel_frames 1.
- App `cargo test --release -p scancraft --bin scancraft -- --skip discovery`: **696 passed,
  0 failed**, 29 ignored. `cargo test --release -p scancraft --test e2e_pipeline_test`:
  1 passed.
- Ignored cg_ suite, single-threaded on an idle sandbox, final binary (HEAD): `cargo test
  --release -p scancraft-pipeline --test colour_geometry -- --ignored --nocapture
  --test-threads=1` — **18 passed, 2 failed** (3250 s). Both failures are the intended
  known-failing tests: `cg_sc2_s1_plan_criteria` ("plan: proposals' own turn ratio 0.496 not
  within [0.97, 1.03]") and `cg_sc2_s1_restart_budget` ("review F6: restarts 13 > 2x baseline
  1"); every other scene test passes, including the new ablation tests and the bit-identity
  asserts on SXC, SCS and the Feature twins. All numbers in the table above come from this run
  and reproduce exactly across repeated runs.
- Fail-before evidence for the new tests (checked during run 2 against the pre-fix code):
  the drift-metric unit test counts 0 pairs under the old signed comparison; the
  biased-proposal test fails under the old 1.5° gate (the 1.0° bias is accepted there);
  `cg_sxc_ablation_...` panicked before the F4 pipeline fix (withheld 164 vs 21, restarts 25
  vs 3) and now asserts bit-identity; the SXC/SCS bit-identity asserts fail while S1 is active
  on cropped passes. The two known-failing tests (F1, F6) fail on the current code by design
  and go green when their criteria are met.

## 13. Validation on live recordings (2026-12-22)

Ten turntable passes recorded live on 2026-12-20 (POP 4, Hybrid HD, USB, scanner fixed, no support
plane found; the recordings are private), replayed with this branch.

**Truth.** The colour pictures of the Color passes show the white marker dots on the platter. Their
tracks give the platter axis and its angle for every colour frame (reprojection 0.2-0.7 px, frame
jitter 0.004-0.016 deg; true speeds 4.2-4.3 and 12.0 deg/s, motor wobble 0.1-0.3 deg RMS). Error = how
far points at 60 mm radius on the turning object wander in the tracked world. About 1-2 mm of the
numbers can come from the measured axis and scale: compare variants, not absolute values.

| Color pass | variant | lost | median mm | p90 mm | max mm | turn measured / true |
|---|---|---|---|---|---|---|
| round object, slow | before | 0 | 26.2 | 62.8 | 68.7 | 0.665 |
| | stage 1 | 0 | 4.7 | 5.9 | 8.3 | 0.988 |
| round object, fast | before | 0 | 14.8 | 24.1 | 30.7 | 0.935 |
| | stage 1 | 0 | 3.9 | 7.6 | 10.5 | 1.004 |
| box, slow | before | 174 | 7.4 | 87.0 | 88.6 | 0.632 |
| | stage 1 | 0 | 2.4 | 11.9 | 17.7 | 0.996 |
| controller, fast | before | 0 | 3.4 | 6.1 | 9.0 | 0.987 |
| | stage 1 | 0 | 2.8 | 3.8 | 6.0 | 0.994 |
| controller, slow | before | 0 | 2.1 | 3.7 | 4.1 | 0.986 |
| | stage 1 | 0 | 2.1 | 3.3 | 3.6 | 0.988 |

- **Off changes nothing:** poses, states and clouds are identical to `agent/tracking-appfix` (64f6b11)
  on all ten passes (five Color, five Feature).
- **`anchor` and `anchor,edge` give identical poses** on the four passes compared. The depth-edge rule
  works but has nothing to reject: of 50,000 features with depth per pass, 0-1 have a 3x3 depth range
  above 8 mm (about 1,000 above 2 mm).
- **What is left are single jumps**, not drift: frames with 20-24 colour inliers whose pose is still the
  first ICP start (one accepted 18.8 mm step on the box). Two quick rules were tried and dropped: no
  start from a pose under 25 inliers, and preferring the fit from the constant-velocity start. Both cure
  the box and make the fast round object worse (median 3.9 -> 11.5 and 5.9 mm). Stage 2 (one fit for
  colour and surface) is the answer to test.
- Feature under-reads the turn of the round object (ratio 0.93 slow, 0.97 fast), so it is no reference
  for Color there.
