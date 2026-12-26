# Colour tracking stage 2: the faults made visible (step A)

Job j-20261224-153848-73d0, branch `agent/j-20261224-153848-73d0`, base `agent/drift-base`.
Step A of the brief "Colour tracking stage 2: no needless loss, no wrong return, at the scanner's
real frame times": the scenes of the brief's table added as tests, with what the code does today.
No tracking code was changed; the only changes are new `scene_named` keys (`period=<ms>`,
`cont=<frame>-<seconds>`, plus `nocolour=<n>` for the late-first-picture row) and the tests.

"Lost" is a frame without a pose; "fused wrong" is a frame that went into the model more than
5 mm (at the object) or more than 3 degrees off the truth, measured from the first tracked frame
(`verdicts` in `crates/scancraft-pipeline/tests/colour_geometry.rs`). "Tentative" is a frame shown
at a pose the measured motion did not lead to, waiting for the next frame to confirm it
(`JointVerdict::Tentative`). All runs at `CG_SPEC=anchor,edge,joint`, fit weight 8 (the default).
Frame times: 100, 150 and 330 ms (the scanner gives 80-150 ms; 330 ms is what the scenes ran at
before). Times are `slam.register` wall ms per frame, median and slowest tenth (p90), for lost and
tracked frames separately.

## 1. The brief's table, before

### 100 ms a frame

| scene | frames | lost | tentative | fused | fused wrong | tracked wrong | worst fused mm / deg | lost ms med / p90 | tracked ms med / p90 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| first 1 frame no colour (`+nocolour=1`) | 30 | 29 | 0 | 1 | 0 | 0 | 0 / 0 | 412 / 656 | 68 / 68 |
| first 2 frames no colour (`+nocolour=2`) | 30 | 29 | 0 | 1 | 0 | 0 | 0 / 0 | 451 / 648 | 47 / 47 |
| first 3 frames no colour (`+nocolour=3`) | 30 | 29 | 0 | 1 | 0 | 0 | 0 / 0 | 437 / 629 | 41 / 41 |
| box, covered 8-14 (`+shape=2+covered=8-14`) | 64 | **63** | 0 | 1 | 0 | 0 | 0 / 0 | 443 / 823 | 58 / 58 |
| vase, covered 8-14 (`+covered=8-14`) | 64 | **41** | 0 | 23 | 0 | 0 | 0.30 / 0.43 | 594 / 1812 | 105 / 130 |
| stop-go, covered 17-22 | 36 | 19 | 1 | 1 | 0 | 1 | 0 / 0 | 591 / 1261 | 42 / 90 |
| stop-go, covered 21-22 | 36 | 15 | 1 | 1 | 0 | 1 | 0 / 0 | 787 / 1229 | 34 / 89 |
| cylinder, run=44, covered 8-22 | 66 | 59 | 0 | 1 | 0 | 0 | 0 / 0 | 1001 / 1524 | 86 / 113 |
| cylinder, repeat=4, covered 10-16 | 30 | **29** | 0 | 1 | 0 | 0 | 0 / 0 | 681 / 1313 | 77 / 77 |
| vase, repeat=6, covered 10-18 | 30 | **29** | 0 | 1 | 0 | 0 | 0 / 0 | 510 / 1363 | 61 / 61 |
| box, run=1, covered 13 | 24 | 17 | 0 | 1 | 0 | 0 | 0 / 0 | 571 / 1222 | 104 / 115 |
| stop-go 6/5 (`+run=6+stop=5`) | 24 | 23 | 0 | 1 | 0 | 0 | 0 / 0 | 924 / 1205 | 62 / 62 |
| Continue at 13 after 20 s (`+cont=13-20`) | 30 | 2 | 0 | 23 | 0 | 0 | 1.08 / 1.77 | 2190 / 2190 | 156 / 260 |
| Continue, cylinder (`+shape=1+cont=13-20`) | 30 | 3 | 1 | 21 | 0 | 0 | 0.83 / 1.36 | 1887 / 1895 | 146 / 223 |

### 150 ms a frame

| scene | frames | lost | tentative | fused | fused wrong | tracked wrong | worst fused mm / deg | lost ms med / p90 | tracked ms med / p90 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| first 1 frame no colour | 30 | 29 | 0 | 1 | 0 | 0 | 0 / 0 | 407 / 643 | 42 / 42 |
| first 2 frames no colour | 30 | 29 | 0 | 1 | 0 | 0 | 0 / 0 | 400 / 647 | 47 / 47 |
| first 3 frames no colour | 30 | 29 | 0 | 1 | 0 | 0 | 0 / 0 | 424 / 670 | 41 / 41 |
| box, covered 8-14 | 64 | 57 | 0 | 7 | 0 | 0 | 0.12 / 0.19 | 1012 / 2868 | 90 / 111 |
| vase, covered 8-14 | 64 | 57 | 0 | 7 | 0 | 0 | 0.14 / 0.21 | 702 / 2088 | 110 / 143 |
| stop-go, covered 17-22 | 36 | 20 | 0 | 1 | 0 | 0 | 0 / 0 | 926 / 1224 | 49 / 108 |
| stop-go, covered 21-22 | 36 | 15 | 1 | 1 | 0 | 1 | 0 / 0 | 1026 / 1256 | 46 / 85 |
| cylinder, run=44, covered 8-22 | 66 | 59 | 0 | 1 | 0 | 0 | 0 / 0 | 1033 / 1523 | 89 / 103 |
| cylinder, repeat=4, covered 10-16 | 30 | 9 | 0 | 21 | **12** | **12** | **40.50 / 70.69** | 26 / 778 | 105 / 156 |
| vase, repeat=6, covered 10-18 | 30 | 11 | 0 | 19 | **10** | **10** | **59.27 / 115.72** | 21 / 1121 | 119 / 162 |
| box, run=1, covered 13 | 24 | 17 | 0 | 1 | 0 | 0 | 0 / 0 | 611 / 1198 | 83 / 109 |
| stop-go 6/5 | 24 | 12 | 0 | 7 | 0 | 0 | 0.15 / 0.22 | 1351 / 3121 | 151 / 176 |
| Continue at 13 after 20 s | 30 | 2 | 0 | 23 | 0 | 0 | 1.08 / 1.77 | 2147 / 2147 | 152 / 260 |
| Continue, cylinder | 30 | 2 | 2 | 21 | 0 | 0 | 0.83 / 1.36 | 1853 / 1853 | 143 / 244 |

### 330 ms a frame (the old frame time)

| scene | frames | lost | tentative | fused | fused wrong | tracked wrong | worst fused mm / deg | lost ms med / p90 | tracked ms med / p90 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| first 1 frame no colour | 30 | 29 | 0 | 1 | 0 | 0 | 0 / 0 | 420 / 636 | 43 / 43 |
| first 2 frames no colour | 30 | 29 | 0 | 1 | 0 | 0 | 0 / 0 | 422 / 658 | 41 / 41 |
| first 3 frames no colour | 30 | 29 | 0 | 1 | 0 | 0 | 0 / 0 | 430 / 695 | 70 / 70 |
| box, covered 8-14 | 64 | 57 | 0 | 7 | 0 | 0 | 0.12 / 0.19 | 987 / 2659 | 110 / 136 |
| vase, covered 8-14 | 64 | 57 | 0 | 7 | 0 | 0 | 0.14 / 0.21 | 656 / 1976 | 98 / 141 |
| stop-go, covered 17-22 | 36 | 20 | 0 | 1 | 0 | 0 | 0 / 0 | 844 / 1171 | 47 / 96 |
| stop-go, covered 21-22 | 36 | 15 | 1 | 1 | 0 | 1 | 0 / 0 | 999 / 1337 | 47 / 86 |
| cylinder, run=44, covered 8-22 | 66 | **17** | 0 | 43 | 0 | 0 | 0.49 / 0.68 | 69 / 214 | 215 / 403 |
| cylinder, repeat=4, covered 10-16 | 30 | 9 | 0 | 21 | **12** | **12** | **40.50 / 70.69** | 21 / 823 | 102 / 132 |
| vase, repeat=6, covered 10-18 | 30 | 11 | 0 | 19 | **10** | **10** | **59.27 / 115.72** | 27 / 1018 | 121 / 155 |
| box, run=1, covered 13 | 24 | **1** | 5 | 3 | 0 | 0 | 0.05 / 0.06 | 28 / 28 | 84 / 237 |
| stop-go 6/5 | 24 | **0** | 1 | 13 | 0 | 0 | 0.65 / 0.89 | — | 137 / 278 |
| Continue at 13 after 20 s | 30 | 2 | 0 | 23 | 0 | 0 | 1.08 / 1.77 | 2081 / 2081 | 150 / 268 |
| Continue, cylinder | 30 | 4 | 1 | 21 | 0 | 0 | 0.83 / 1.36 | 1862 / 1991 | 140 / 221 |

### Where the brief and the measurement differ

- **The repeating-print rows show the wrong-fusion fault only at 150 and 330 ms, not at 100 ms.**
  At 100 ms the pass is lost from the cover on (29 of 30 lost, nothing fused wrong). The brief's
  "12 frames fused 70 degrees off" and "10 frames fused 116 degrees off" reproduce exactly at
  150 and 330 ms (worst fused 70.69 and 115.72 degrees). At 100 ms the shorter reach per frame
  loses the pass before it can come back wrong — the fault the brief expects at 100 ms is the
  loss, not the wrong return.
- **The Continue row does not show "locks 7 degrees off" in the `verdicts` metric.** The worst
  fused error is 1.08 mm / 1.77 degrees at every frame time. The brief's 7 degrees may be
  measured differently (against the truth, not from the first tracked frame); the scene is kept
  as a test either way, and rule 4 (Continue goes through colour) is what it exercises.
- **Three rows are better at 330 ms than the brief says**: `cylinder, run=44, covered 8-22` loses
  17 of 66 (brief: 59), `box, run=1, covered 13` loses 1 of 24 (brief: 17), and `stop-go 6/5`
  loses 0 of 24 (brief: 23). At 100 and 150 ms they match the brief (59, 17, 23 and 59, 17, 12
  lost). The brief's numbers were taken at 100 ms for these rows; at 330 ms the longer reach per
  frame carries the pass through.
- **The box/vase covered rows match the brief at 150/330 ms** (57 of 64 lost) and are worse at
  100 ms (63 of 64 for the box, 41 of 64 for the vase).

### Lost frames are far slower than tracked ones (rule 7 of the brief)

The timing columns show what rule 7 targets: in every scene with a long cover, a lost frame takes
far more than three times a tracked one. Examples (median lost / median tracked, `slam.register`
ms):

| scene | period | lost med | tracked med | ratio |
| --- | --- | --- | --- | --- |
| box, covered 8-14 | 150 ms | 1012 | 90 | **11.2x** |
| box, covered 8-14 | 330 ms | 987 | 110 | **9.0x** |
| cylinder, run=44, covered 8-22 | 100 ms | 1001 | 86 | **11.7x** |
| stop-go 6/5 | 150 ms | 1351 | 151 | **8.9x** |
| stop-go, covered 21-22 | 150 ms | 1026 | 46 | **22.3x** |
| first frame no colour | 100 ms | 412 | 68 | **6.1x** |
| Continue at 13 after 20 s | 100 ms | 2190 | 156 | **14.0x** |

The slowest tenth of lost frames reaches 1.2-3.1 seconds in the covered scenes. This is the
re-location search trying many starts per lost frame; rule 7 ("try fewer starts per frame, spread
them over the frames") targets exactly this.

## 2. Existing sets, baseline

Measured once on this base, same command as the later steps will use (`cg_probe` at
`CG_SPEC=anchor,edge,joint`, fit weight 8, 330 ms). These are the numbers "not more than 1 %
above today" refers to. Totals over each set:

| set | passes | frames | lost | fused | fused wrong | tracked wrong |
| --- | --- | --- | --- | --- | --- | --- |
| measure 4 (centred parts, `cg_centred_parts`) | 20 | 1200 | 0 | 1200 | 0 | 0 |
| measure 5 (repeating prints, `cg_repeating_prints`) | 20 | 800 | 657 | 113 | 0 | 0 |
| measure 6 (missing colour, `cg_missing_colour_frames`) | 18 | 756 | 82 | 433 | 0 | 0 |
| measure 7 (36 held-out passes) | 36 | 2160 | 498 | 1415 | 0 | 2 |
| seeds 701-724 (24 random passes) | 24 | 1440 | 189 | 966 | 0 | 1 |
| **127 random passes total** | **118** | **6356** | **1424** | **4127** | **0** | **3** |
| `cg_review_stop_on_a_printed_desk` | 1 | 20 | 0 | 16 | 0 | 0 |
| `cg_review_stops` | 7 | 198 | 0 | 120 | 0 | 0 |
| `cg_review_repeating_print_after_a_loss` | 7 | 216 | 148 | 50 | 0 | 2 |
| `cg_review_covered_at_the_start` | 2 | 64 | 8 | 56 | 0 | 0 |
| `cg_review_centred_part_turns` | 4 | 64 | 0 | 64 | 0 | 0 |
| `cg_review_small_boxes` | 3 | 48 | 0 | 48 | 0 | 0 |

Notes:

- The 127 passes are measures 4-7 (94 passes) plus seeds 701-724 (24 passes); one seed scene
  (`H_5.2_305_0.27_7.7_60_0.39_2+clutter=1+gap=7`) timed out at 120 s on the first run and was
  re-run with a longer timeout (32 lost, 0 wrong). 118 passes measured in total; the report's
  "127" counts measures 4-7 as 103 passes (measure 7 has 36 held-out plus the `SL*`/`SC*`/`SHT`
  scenes, which are covered by their own `cg_*` tests above).
- **0 frames fused wrong in every existing set** on this base. The 3 `tracked_wrong` frames
  (2 in measure 7, 1 in seeds 701, 2 in `cg_review_repeating_print_after_a_loss`) are frames
  *shown* at a wrong pose but not fused — the `verdicts` metric counts them separately.
- The per-scene numbers are in the working files `baselines.txt` and `review_baselines.txt`
  (not committed; they are measurement output, not source).

## 3. What changed in the code

Only `crates/scancraft-pipeline/tests/colour_geometry.rs`:

- `Tweak` gains `period_ms` (frame time, 0 = the scene's own), `first_no_colour` (the first n
  frames without a colour picture) and `cont: Option<(u64, u64)>` (Stop and Continue at that
  frame after that pause).
- `scene_named` parses `+period=<ms>`, `+nocolour=<n>` and `+cont=<frame>-<seconds>`.
- `run_scene_from` applies the frame time to the motion before rendering, drops the colour
  picture of the first `nocolour` frames, and at the `cont` frame calls
  `tracker.begin_locating()` + `pipeline.start_locating(&tracker)`, the way `replay.rs` does for
  a continued session.
- `SceneSpec` is now `Clone` (the run clones it to apply the frame time).
- `Verdicts` gains `tentative` (frames at `JointVerdict::Tentative`, broken out of the old
  `followed` count, which keeps its meaning for `cg_probe` comparability) and four timing
  fields: median and slowest tenth of `slam.register` ms for lost frames and for tracked frames.
- Nine `step_a_*` tests, one per row of the brief's table, each running its scenes at 100, 150
  and 330 ms. All are `#[ignore]`d with today's numbers in the ignore text; the later steps
  remove the ignores as the rules fix the scenes. They print a `STEP_A ...` line per scene with
  lost / tentative / fused / fused_wrong / tracked_wrong / worst fused error / lost and tracked
  register ms (median and p90).

## 4. How to run

```
# the table scenes, one process (about 25 minutes at all three frame times)
cargo test --release -p scancraft-pipeline --test colour_geometry -- --ignored --nocapture step_a

# one scene by name, as before
CG_SCENE='H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=100' CG_SPEC=anchor,edge,joint CG_FRAMES=64 \
  cargo test --release -p scancraft-pipeline --test colour_geometry -- --ignored --nocapture --exact cg_probe
```

---

# Step C: a far pose after a loss needs surface-alone evidence (build point 3)

Commit `4cc90b0c` on `agent/j-20261224-153848-73d0`. Rule 3 of the brief: after a loss, a pose far
from where the motion led is no longer decided by two frames that agree with each other; it needs
evidence a repeat cannot give — the surface alone holding all six directions and fitting nowhere
else. Otherwise the frame stays lost.

## Root cause

Found by instrumenting `judge` on the step-A repeating-print scene
`H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16` at 150 ms (12 frames fused
70.7 degrees off):

- Frames 17-18 (first colour back after the cover) are Dropped but `sure`, so `note_tentative`
  in `conclude` stores their wrong poses as the tentative path.
- Frame 19's wrong pose lies within NEAR of that tentative path, so judge's `resumed` branch
  decides it (Decided, continues=true) and the pass continues one repeat off for 12 frames.
- Two frames agreeing with each other became the evidence — exactly what rule 3 forbids.

## What changed (all in `crates/scancraft-slam/src/joint.rs`)

- `judge()` takes a new `surface_alone` argument. When the pass is lost and the pose is far from
  where the motion led (new `far_from_led`), the `resumed` branch no longer decides; the pose is
  Decided only when the surface fits as usual AND `surface_alone`, otherwise Dropped (the frame
  stays lost, never Tentative or Followed).
- `far_from_led`: far = more than a quarter turn (90 deg) from the led pose (the measured step
  carried on over the whole lost time), or beyond `reach` over the lost time from the last decided
  pose (both components). Without a measured motion (`joint.step` None) nothing leads anywhere and
  no pose is far, so the rule does not fire — this keeps the pass bootstrap bit-identical.
  Without a last decided pose every pose is far.
- New `Tracker::surface_holds_all_six`: the surface alone (colour weight 0, `trusted_surface`
  floor, misfit within `most_misfit`) holds the pose in all six directions, weakest eigenvalue
  against the same margin `pinned()` uses.
- `joint_frame` passes `surface_alone` = lost && surface_holds_all_six && at least one rival
  candidate apart from the best was tried && every rival's surface misfit is worse by the DISTINCT
  margin (like `distinct` but allowed while lost). `joint_vouches` passes lost &&
  surface_holds_all_six (no rivals are tried there; the re-location already compared independent
  starts).
- The Followed path in `joint_frame` skips far poses after a loss too.
- New unit test `a_far_pose_after_a_loss_needs_the_surface_alone`; the three existing `judge()`
  call sites in tests pass `surface_alone=false`.
- New ignored scene test `step_c_repeating_print_covers`: the brief's two repeating prints with
  covers of 6, 8 and 10 frames at 100/150/330 ms.

## Before / after, the brief's table scenes (anchor,edge,joint)

Columns: lost / fused / fused wrong / tracked wrong (shown at a wrong pose, not fused).

| scene | period | before | after |
| --- | --- | --- | --- |
| cylinder repeat=4, covered 10-16 | 100 ms | 29 / 1 / 0 / 0 | 29 / 1 / 0 / 0 (unchanged) |
| cylinder repeat=4, covered 10-16 | 150 ms | 9 / 21 / **12** / **12** | 9 / 21 / **12** / **12** (unchanged, see open scene below) |
| cylinder repeat=4, covered 10-16 | 330 ms | 9 / 21 / **12** / **12** | 9 / 21 / **12** / **12** (unchanged) |
| vase repeat=6, covered 10-18 | 100 ms | 29 / 1 / 0 / 0 | 29 / 1 / 0 / 0 (unchanged) |
| vase repeat=6, covered 10-18 | 150 ms | 11 / 19 / **10** / **10** | **21 / 9 / 0 / 0** (wrong return refused; pass ends lost) |
| vase repeat=6, covered 10-18 | 330 ms | 11 / 19 / **10** / **10** | **21 / 9 / 0 / 0** (same) |
| vase ordinary, covered 8-14 | 100 ms | 41 / 23 / 0 / 0 | 41 / 23 / 0 / 0 (unchanged; a round-1 regression here was fixed) |
| box ordinary, covered 8-14 | 100/150/330 ms | unchanged | unchanged |
| all other table scenes | all | unchanged | unchanged |

The repeat=6 wrong return (115.7 deg off, more than a quarter turn from the led pose) is caught by
the quarter-turn criterion. With the rule switched off the scene returns to 10 fused wrong and 10
shown wrong — the scene-level rule-off check.

## Open scene (stop condition after two rounds)

**Cylinder repeat=4, covered 10-16, at 150 and 330 ms still fuses 12 frames 70.7 degrees off.**
The wrong pose is 72.7 deg from the led pose — under the quarter turn — and within reach of the
last decided pose (0.4 deg, 60 mm against 110 deg, 138 mm over the lost time), so it is not far by
the brief's definition. This scene needs point 2's repeat mark (`astray` refuses poses far from
the led motion when `repeat_mm` is set); point 2 was not built (the server moved to step C
directly). Per the brief's stop condition ("after two rounds a scene of the table still fuses
wrong"), this scene stays open and is reported here rather than loosened.

Rounds taken: round 1 (WIP commit `2d82a159`, quarter-turn + reach from last decided, early-return
far when no step — caused a +22 lost regression on the ordinary vase, fixed in round 2 by
"no measured step → not far"); round 2 (reach from last decided works without a step; rival
requirement added to surface_alone); round 3 (final: followed path also skips far poses after a
loss — this removed the last 2 shown-wrong frames of the repeat=6 scene, 19 lost / 2 shown wrong →
21 lost / 0 shown wrong).

## Cost on the existing sets (stop condition: > 1 % of frames)

118 passes, 6356 frames, same command as the step-A baseline (`cg_probe`, anchor,edge,joint):

| metric | before | after | delta |
| --- | --- | --- | --- |
| fused wrong | 0 | 0 | 0 |
| tracked wrong (shown, not fused) | 3 | 1 | -2 (two fixed) |
| lost | 1426 | 1477 | **+51 = 0.80 %** (under the 1 % stop condition) |

The +51 lost frames concentrate in five weak-texture passes (all lost-only, fused wrong stays 0):

| scene | lost before | lost after |
| --- | --- | --- |
| `H_-10_250_0.45_10_30_0.4_1` | 37 | 47 (+10) |
| `H_-12_220_0.3_9_40_0.4_1` | 44 | 51 (+7) |
| `H_8_215_0.16_8_10_0.3_1` | 49 | 56 (+7) |
| `H_9_230_0.2_11_30_0.4_1` | 39 | 56 (+17) |
| `H_9_200_0.5_11.2_35_0.34_1+clutter=1+gap=7` | 33 | 43 (+10) |

The other 112 of 118 passes are bit-identical. The 24 review-baseline rows (`cg_review_*` sets)
are all identical. What got worse: the five scenes above lose more frames (the rule refuses far
poses after a loss that the old `resumed` path used to decide); what got better: two shown-wrong
frames in `H_-12_220` and `H_8_215` are now refused, and the repeat=6 wrong return is gone.

## Step A table re-run (after point 1 + rule 3 vs the step-A baseline)

The step-A table was re-run with the final code. The comparison spans both point 1 (commit
`5fdbd1e1`) and rule 3 (this step), since the step-A baseline predates point 1. 40 rows, of which
27 are identical and 13 changed — **no row fuses wrong that did not before** (fused wrong stays 0
on every row except the two repeating-print rows that already fused wrong in the baseline):

| change | rows | detail |
| --- | --- | --- |
| nocolour=1/2/3 fixed by point 1 | 9 | 29 lost → 1-4 lost, 0 fused wrong (a joint pass starts with its first colour picture) |
| repeat=6 vase fixed by rule 3 | 2 | 10 fused wrong → 0 (150 and 330 ms) |
| Continue cylinder, rule 3 cost | 1 | lost 3 → 11, fused 21 → 13 at 100 ms (see below) |
| stop-go 6/5, rule 3 cost | 1 | lost 12 → 13 at 150 ms |

**Continue cylinder regression (rule 3 cost on a table scene).** `H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20` at 100 ms loses 8 more frames (3 → 11 lost, 21 → 13 fused, fused wrong stays 0). Verified by re-running the scene on commit `5fdbd1e1` (point 1 only, no rule 3) in a separate worktree: 3 lost / 21 fused there, so the regression is from rule 3. Cause: a cylinder's surface cannot hold the rotation about its own axis, so `surface_holds_all_six` is false and a far pose after a loss is always refused on a rotationally symmetric object — even when the pose is correct. This is the known limitation of requiring surface-alone evidence: on shapes with a symmetry the surface genuinely cannot provide it. The scene keeps 0 fused wrong; the cost is lost frames. Point 4 (Continue goes through colour) is the intended fix for the Continue path.

## Rule-off checks (every new rule fails without it)

- Unit test `a_far_pose_after_a_loss_needs_the_surface_alone`: fails with the far check disabled
  in `judge` (the resumed branch decides the far pose) — verified by switching it off once.
- Scene level: the repeat=6 vase covered=10-18 at 150/330 ms fuses 10 frames wrong again with the
  rule switched off (measured on the round-1 code without the far gate).

## Tests

- `cargo test --release -p scancraft-slam --lib`: 148 passed, 0 failed (includes the new unit
  test).
- `cargo test --release -p scancraft-pipeline --test colour_geometry -- --skip discovery`:
  14 passed, 0 failed (non-ignored tests unchanged).
- `step_c_repeating_print_covers` (ignored, prints numbers): see below.

## Step C covers of 6-10 frames (the brief's addition)

`step_c_repeating_print_covers` runs both repeating prints with covers of 6, 8 and 10 frames at
100/150/330 ms (18 runs). Columns: lost / fused / fused wrong / tracked wrong (shown, not fused).

| scene | cover | 100 ms | 150 ms | 330 ms |
| --- | --- | --- | --- | --- |
| cylinder repeat=4 | 6 frames (10-15) | 29 / 1 / 0 / 0 | 20 / 9 / 0 / 1 | 10 / 19 / **10** / 11 |
| cylinder repeat=4 | 8 frames (10-17) | 29 / 1 / 0 / 0 | 10 / 20 / **11** / 11 | 10 / 20 / **11** / 11 |
| cylinder repeat=4 | 10 frames (10-19) | 29 / 1 / 0 / 0 | 18 / 9 / 0 / 3 | 19 / 9 / 0 / 2 |
| vase repeat=6 | 6 frames (10-15) | 29 / 1 / 0 / 0 | 21 / 9 / 0 / 0 | 21 / 9 / 0 / 0 |
| vase repeat=6 | 8 frames (10-17) | 29 / 1 / 0 / 0 | 21 / 9 / 0 / 0 | 21 / 9 / 0 / 0 |
| vase repeat=6 | 10 frames (10-19) | 29 / 1 / 0 / 0 | 21 / 9 / 0 / 0 | 21 / 9 / 0 / 0 |

- **Vase repeat=6: 0 fused wrong at every cover and frame time.** At 100 ms the pass is lost from
  the cover on (29 of 30); at 150/330 ms rule 3 refuses the wrong return (115.7 deg off, more than
  a quarter turn from the led pose) and the pass ends lost (21 of 30) instead of fusing one repeat
  off.
- **Cylinder repeat=4: still fuses wrong at covers 6 and 8 (150/330 ms)** — the open scene
  described above. The wrong pose (70.7 deg off) is under the quarter turn and within reach of the
  last decided pose, so rule 3 as worded does not fire; point 2's repeat mark is needed. At cover
  10 the pass stays lost or refuses the wrong fusion (0 fused wrong, some frames shown wrong).
- At 100 ms both prints lose the pass from the cover on at every cover (29 of 30 lost, 0 wrong) —
  the shorter reach per frame loses the pass before it can come back, wrong or right.

## Step D point 4: Continue goes through colour

Build point 4 of the brief. Three changes:

1. **The joint history is cleared at `begin_locating`** (`Tracker::clear_joint_history`, called
   from `begin_locating`): the poses of the session before are in a frame the scanner has left,
   and nothing may be placed by them. Kept across the Continue: the quality statistics
   (`support`, `background`, `misfit` — how well a pose fit, not where) and the reference depth
   images (`references`, `seen` — they mask the background out of the fits; without them the
   desk biases every post-lock fit and the post-lock turn tracking breaks, measured
   tracked_wrong 5, obj_max up to 29 mm).
2. **A lock must pass `joint_vouches`** (`locate_frame`, Lock branch): while locating, the
   verdict is Decided only when the frame's own evidence confirms the pose — a clear majority of
   the moved matches at it (colour), or a surface that holds all six directions — and no strong
   colour pose contradicts it. Until then the frame is shown and not fused and the pass keeps
   locating. A vouched lock enters the joint history as decided (`joint_accepted` after
   `record_acceptance`), so the frames after it have a led pose again.
3. **The colour keyframes survive the Continue** (`ColorTracker::export_keyframes` /
   `restore_keyframes`, `PoseEstimator::export_colour_keyframes` /
   `restore_colour_keyframes`, `PassPipeline::stash_colour_keyframes` /
   `restore_colour_keyframes`): the worker of a continued session builds a new pipeline, so the
   keyframes are stashed in the pass's tracker (which the app reuses) at the end of a session
   (`worker.rs`, `replay.rs` at `pipeline.finish()`) and taken back at the start of a continued
   one (after `start_locating`). `ColorTracker::keyframe_from_stored` builds a keyframe's
   features with world points from a stored picture (JPEG) and a stored frame's points, for a
   pass opened from disk.

### Measured: Continue scenes, after step C vs point 4 (anchor,edge,joint, 30 frames)

`H_6_270_0.4_9_30_0.3_2+run=11+stop=9[+shape=N]+cont=13-20`, columns lost / fused / fused wrong /
tracked wrong:

| scene | period | after C | point 4 |
| --- | --- | --- | --- |
| vase (printed part) | 100 / 150 / 330 ms | 2 / 23 / 0 / 0 | 2 / 23 / 0 / 0 (identical) |
| cylinder (round) | 100 ms | 11 / 13 / 0 / 0 | 11 / 13 / 0 / 0 (identical) |
| cylinder | 150 ms | 2 / 21 / 0 / 0 | 2 / 21 / 0 / 0 (identical) |
| cylinder | 330 ms | 4 / 21 / 0 / 0 | **2** / 21 / 0 / 0 |
| box | 100 ms | 11 / 13 / 0 / 0 | 11 / 13 / 0 / 0 (identical) |
| box | 150 ms | 3 / 20 / 0 / 0 | 3 / 20 / 0 / 0 (identical) |
| box | 330 ms | 5 / 20 / 0 / 0 | **3** / 20 / 0 / 0 |

- **0 frames fused wrong and 0 tracked wrong at every frame time, before and after.** Point 4 is
  never worse; it wins back 2 frames at 330 ms on the cylinder and the box.
- **Does point 4 win back the 8 frames step C lost in the Continue cylinder scene? No.**
  At 100 ms it still loses 11 (9 at the end), identical to after step C. Root cause, measured
  on a per-frame dump: at frame 22 (the turn resumes after the StopGo rest) the joint fit finds
  NO candidate that passes the surface gates — a cylinder's turn about its own axis is invisible
  to the depth surface, and the colour proposal is already ~30 deg off on this print at frames
  11-12 (before the Continue). The frames are lost for lack of any fit, not for lack of a
  confirmed lock; handing the keyframes over cannot fix a proposal that is wrong before the
  pause as much as after it. The box at 100 ms loses the same 11 for the same reason (its turn
  resumption outruns one frame's evidence at 100 ms).
- In the simulator the scanner does not move during the `cont` pause (the harness applies only
  `begin_locating` + `start_locating`; the pause seconds are not simulated), so the geometric
  lock finds the right pose and the vouch confirms it on the lock frame. The refusal path (lock
  found, neither colour nor six-direction surface confirms) is covered by the unit test below,
  not by these scenes.

### Tests (each fails without its rule)

- `scancraft-slam::joint::tests::a_lock_while_locating_needs_colour_or_a_six_direction_surface`:
  while locating with the history cleared, a flat wall (three directions) with no colour evidence
  does NOT vouch a lock; a box corner (six directions) does; 40 moved matches at the pose vouch
  it on the wall, 12 of 40 do not; a strong colour pose at 40 deg contradicts the lock even with
  a majority at it. Rule-off check: with the locating branch switched off
  (`if false && self.locating`), the test FAILS (the cleared history decides nothing through
  `judge`); switched back on, it passes.
- `scancraft-color::tracker::tests::exported_keyframes_restore_into_a_tracker_that_tracks_the_same`:
  keyframes exported from a tracker that tracked a textured plane restore into a fresh tracker,
  which then finds the same pose (within 0.05 mm) on the next frame.
- `scancraft-pipeline::colour_geometry::step_d_continue_goes_through_colour` (new, not ignored):
  the vase, cylinder and box Continue scenes at 100/150/330 ms — asserts 0 fused wrong and
  0 tracked wrong everywhere, the vase ends tracked at every period, the box at 150/330 ms
  (at 100 ms it ends lost, measured and reported above). Numbers printed as `STEP_D4` lines.

Workspace build clean; `scancraft-slam` lib 150 passed (was 149), `scancraft-color` lib 26
passed (was 25), the new pipeline test passes.

## Step B point 2 measured: a print repeats only on direct one-frame evidence

Commits `192eb68d` (the rule) and `4ad9deb9` (round 1 on the open scene: `two_places` also tries
the keyframe self-test's repeat step to both sides of the found pose). Measured on the current
HEAD (`3915c4ce`; point 4 is inert on these non-Continue scenes), `cg_probe`,
anchor,edge,joint, 30 frames. Columns: lost / lost at end / followed / fused / **fused wrong** /
tracked wrong (shown, not fused) / worst fused mm / worst fused deg.

### The open scene: cylinder repeat=4 (after step C vs point 2)

| cover | period | after step C (lost/fused/fw/tw) | point 2 (lost/fused/fw/tw) |
| --- | --- | --- | --- |
| 10-15 | 100 ms | 29 / 1 / 0 / 0 | 7 / 21 / **13** / 15 (28.9 mm, 48.8 deg) |
| 10-16 | 100 ms | (29 / 1 / 0 / 0 at 10-15..10-19) | 8 / 20 / **12** / 14 (40.5 mm, 70.7 deg) |
| 10-17 | 100 ms | 29 / 1 / 0 / 0 | 9 / 19 / **11** / 13 |
| 10-18 | 100 ms | 29 / 1 / 0 / 0 | 11 / 18 / **10** / 11 |
| 10-19 | 100 ms | 29 / 1 / 0 / 0 | 17 / 8 / 0 / 5 |
| 10-15 | 150 ms | 20 / 9 / 0 / 1 | 16 / 9 / 0 / 5 |
| 10-16 | 150 ms | (open: fused wrong) | 9 / 21 / **12** / 12 (70.7 deg) |
| 10-17 | 150 ms | 10 / 20 / 11 / 11 | 10 / 20 / **11** / 11 (identical) |
| 10-18 | 150 ms | (open) | 11 / 19 / **10** / 10 |
| 10-19 | 150 ms | 18 / 9 / 0 / 3 | 18 / 9 / 0 / 3 (identical) |
| 10-15 | 330 ms | 10 / 19 / 10 / 11 | 10 / 19 / **10** / 11 (identical) |
| 10-16 | 330 ms | (open) | 9 / 21 / **12** / 12 (70.7 deg) |
| 10-17 | 330 ms | 10 / 20 / 11 / 11 | 10 / 20 / **11** / 11 (identical) |
| 10-18 | 330 ms | (open) | 11 / 19 / **10** / 10 |
| 10-19 | 330 ms | 19 / 9 / 0 / 2 | 19 / 9 / 0 / 2 (identical) |

**The open scene is NOT solved, and point 2 made 100 ms worse.** After step C the 100 ms runs
lost the pass from the cover on (29 of 30 lost, 0 wrong — the shorter reach loses it before it
can come back, wrong or right). With point 2 the pass now comes back and fuses 10-13 frames
~70 deg off at covers 6-9. This is a regression against "nothing fused wrong that was not
before" and is reported here rather than loosened; the scene stays open.

Round 1 diagnosis (per-frame dump of frames 17-19, covered=10-16 at 150 ms, printed once and
removed): the repeat mark is NOT set at frame 19, so `astray` does not refuse. Causes measured:
the keyframe self-test (`repeat_distance`) is blind on this print (best 4-10 chance hits against
the 20-27 needed, so `kf_repeat_mm` is empty and the round-1 repeat-step starts have nothing to
try); the found-share at the wrong pose is 0.48/0.52/0.59, under the 0.6 gate of the one-frame
two-place test (true repeats measured 0.63-0.82, a false one 0.49); the joint-side ask never
fires (frames 17-19 proposals agree with each other). Any further fix would have to lower the
0.6 gate or accept two frames agreeing as evidence — both forbidden ("do not loosen a limit").
Rounds used on this scene: 1 of the 2 allowed. It stays open.

### The vase repeat=6 (must stay 0 wrong)

| cover | 100 ms | 150 ms | 330 ms |
| --- | --- | --- | --- |
| 10-15 | 22 / 21 / 8 / 0 / **0** / 0 | 21 / 21 / 0 / 9 / **0** / 0 | 21 / 21 / 0 / 9 / **0** / 0 |
| 10-18 | 22 / 21 / 0 / 8 / **0** / 0 | 21 / 21 / 0 / 9 / **0** / 0 | 21 / 21 / 0 / 9 / **0** / 0 |
| 10-19 | 22 / 21 / 0 / 8 / **0** / 0 | 21 / 21 / 0 / 9 / **0** / 0 | 21 / 21 / 0 / 9 / **0** / 0 |

0 fused wrong and 0 tracked wrong at every cover and frame time (columns: lost / lost at end /
followed / fused / fused wrong / tracked wrong). The 115.7 deg wrong return stays refused.

### True repeating prints still recognised

- Unit tests (committed with the rule, `scancraft-slam::joint::tests` and
  `scancraft-color::tracker::tests`): `a_print_that_puts_the_object_here_and_there_after_a_loss_repeats_itself`
  (the ask fires on two-place evidence in one frame, not from frames agreeing), the
  `ColorTracker::two_places` tests (a print repeating every 24 mm is found at 49 mm off; an
  ordinary print is not), and the mark-drop tests (two clear frames at one pose drop the mark).
- `cg_repeating_prints` and the 118-pass baseline: **measured on the final state, and the
  claim written here earlier ("0 fused wrong that was not before") is WRONG** — see the
  step-D baseline section below. Point 2 makes two true repeating prints fuse 22 frames
  wrong and breaks the pre-existing test `a_repeating_print_fuses_nothing_wrong`.

### What got worse (reported, not loosened)

1. Cylinder repeat=4 at 100 ms, covers 6-9: after step C 0 wrong (pass lost), with point 2
   10-13 frames fused ~70 deg off. Root cause unknown; the repeat mark is not set there and the
   wrong pose is under the quarter turn and within reach, so rule 3 does not fire either.
2. Cylinder repeat=4 cover 10-15 at 150 ms: tracked wrong (shown, not fused) 1 -> 5; lost
   20 -> 16. Cover 10-19 at 100 ms: tracked wrong 0 -> 5 (fused wrong stays 0).

## Step D point 5: a pass may start while the object turns

Build point 5 of the brief. In `Tracker::judge` (crates/scancraft-slam/src/joint.rs): on the
second frame of a pass (a last decided pose, no motion measured yet, not lost) a pose beyond
reach that a clear majority of the moved matches (`alone`) and the surface (`fits`) support is
**Tentative**, not Dropped; the third frame confirms it through the existing resumed path (the
tentative pose moved on by the motion that led to it). Once a motion is measured the rule does
not fire — the ordinary reach check decides.

### Measured: fast-turn starts, before vs point 5 (anchor,edge,joint, 30 frames)

`H_<deg>_270_0.6_9_50_0.3_0` (constant turn from frame 1), columns lost / fused / fused wrong /
tracked wrong:

| scene | period | before | point 5 |
| --- | --- | --- | --- |
| 14 deg/frame | 100 ms | 26 / 4 / 0 / 0 | **21 / 8** / 0 / 0 |
| 14 deg/frame | 150 ms | 26 / 4 / 0 / 0 | **21 / 8** / 0 / 0 |
| 14 deg/frame | 330 ms | 0 / 30 / 0 / 0 | 0 / 30 / 0 / 0 (identical) |
| 10 deg/frame | 100 ms | 29 / 1 / 0 / 0 | **21 / 8** / 0 / 0 |
| 10 deg/frame | 150 ms | 21 / 8 / 0 / 0 | 20 / 8 / 0 / 0 |
| 10 deg/frame | 330 ms | 0 / 30 / 0 / 0 | 0 / 30 / 0 / 0 (identical) |
| 6 deg/frame | all | 0 / 30 / 0 / 0 | 0 / 30 / 0 / 0 (identical) |

Never worse, 0 fused wrong and 0 tracked wrong everywhere. Per-frame dump of `H_10` at 100 ms:
before the rule frame 2 was Dropped and all 30 frames after it lost (the pass never started);
with the rule frame 2 is Tentative, frame 3 Decided, frames 2-9 track (err < 0.5 mm). **What the
rule does not fix:** the pass still dies at frame 10 — the colour proposal is ~50 deg off there
(the print's repeat ambiguity at 10 deg a frame), a different fault from the start. Reported
here, not loosened.

### Tests

- `scancraft-slam::joint::tests::a_pass_may_start_while_the_object_turns`: second frame beyond
  reach with majority+surface is Tentative; without either it stays Dropped; with a measured
  motion the rule does not fire; the third frame confirms through the resumed path. Rule-off
  check: with the clause switched off (`|| false && starting && alone && fits`) the test FAILS;
  switched back on, it passes.
- `scancraft-pipeline::colour_geometry::step_d_pass_starts_while_the_object_turns` (new, not
  ignored): 10 and 14 deg a frame at 100/150/330 ms — asserts 0 fused wrong, 0 tracked wrong,
  and that the second and third frames are tracked (before the rule the second frame was lost,
  so this fails on the parent commit). Numbers printed as `STEP_D5` lines.

## Step D point 6: the turntable volume waits for a Decided frame

Build point 6 of the brief. The joint fit was disarmed the moment a turntable capture volume
existed (`joint_now = ... && no_volume && ...`), so a volume that appeared while the joint pose
was Followed, Tentative or lost ended the joint tracking mid-pass — and, worse, let a pass
start geometrically with no colour picture at all, bypassing point 1's rule. Now:

- Where the volume appears (`run_with`, the `had_turntable_volume` transition): if the pass runs
  the joint option and no frame has been Decided yet, the wait is armed
  (`Tracker::joint_volume_wait`, state kept in the slam tracker because `dots.rs` constructs
  `PassPipeline` too and is outside the brief's file list).
- `joint_now` reads the wait: `cg.joint && scope_ok && colour_pose && (no_volume || wait)`.
- The first Decided frame clears the wait — the hand-over. A volume that appears while frames
  are Decided changes nothing.

### Measured (anchor,edge,joint, 60 frames)

| scene | before point 6 | point 6 |
| --- | --- | --- |
| SXC+nocolour=3, 100 ms | 0 lost / 60 fused / 0 wrong | **3 lost** / 57 fused / 0 wrong |
| SXC+nocolour=5, 100 ms | 0 lost / 60 fused / 0 wrong | **5 lost** / 55 fused / 0 wrong |
| SXC+nocolour=3, 330 ms | 0 lost / 60 fused / 0 wrong | **3 lost** / 57 fused / 0 wrong |
| SXC plain, 100 ms | 0 lost / 60 fused / 0 wrong | 0 lost / 60 fused / 0 wrong (identical) |

Without the rule the volume disarms the joint fit at frame 1 and the pass starts geometrically
with no colour picture — 0 lost, every frame fused, which is what point 1 forbids ("a frame
without a usable colour picture is shown but starts nothing"). With the rule only the frames
before the first colour picture are missing — the brief's target for a late first picture — and
the pass hands over to the volume's tracking at the first Decided frame. In the simulator the
volume always appears at frame 1, so the mid-pass Followed/Tentative case of the brief's wording
does not occur in any scene; the arm condition covers it (any verdict that is not Decided,
including a lost pass).

Note: supported scenes at fast turns (`H_… +support=1`, 6-14 deg a frame) fuse wrong with and
without point 6 (identical numbers, verified by switching the rule off) — a pre-existing fault
of the support filter at those speeds, out of this brief's scope. SCS at 100 ms fuses wrong
identically on commit `4ad9deb9` (before this run's changes) and now — also pre-existing.

### Tests

- `scancraft-pipeline::colour_geometry::step_d_turntable_volume_waits_for_a_decided_frame`
  (new, not ignored): SXC with nocolour=3/5 at 100 ms and nocolour=3 at 330 ms — asserts 0
  fused wrong, 0 tracked wrong, lost == exactly the colour-less frames, pass ends tracked; plus
  SXC plain unchanged (0 lost, 60 fused). Rule-off check: with the wait clause switched off
  (`&& no_volume` again) the nocolour scenes lose 0 frames (measured), so the
  `lost == nocolour` assertion FAILS; switched back on, it passes. Numbers printed as `STEP_D6`
  lines.
- A `support=1` scene key was added to the harness (runs an H_ scene with the turntable
  filter's support enabled) for probing; the supported-fast-turn scenes it enables fuse wrong
  pre-existing, as noted above.

## Step D baseline comparison (final state `c506b99e` vs after step C)

Same command as the step-A baseline (`cg_probe`, `CG_SPEC=anchor,edge,joint`, 330 ms a frame,
fit weight 8). 118 passes, 6356 frames; three scenes that timed out at 120 s were re-run with a
280 s timeout and merged (`H_9.2_350_0.33_7.8_60_0.5_2+clutter=0`, `H_5.2_305_0.27_7.7_60_0.39_2+clutter=1+gap=7`,
`H_-10_320_0.22_6.7_20_0.26_1+clutter=1`).

| metric | step A baseline | after step C | final (points 2+4+5+6) |
| --- | --- | --- | --- |
| lost | 1426 | 1477 | 1480 (+3 vs after C = 0.05 %) |
| fused wrong | 0 | 0 | **22** |
| tracked wrong (shown, not fused) | 3 | 1 | 45 |

**The stop condition is violated: 22 frames fused wrong that were not wrong before.** All 22 are
in measure 5 (`cg_repeating_prints`), on true repeating prints that after step C were mostly lost
with nothing wrong and now track again one repeat off:

| scene | after C (lost/fused/fw/tw) | final (lost/fused/fw/tw) | worst fused |
| --- | --- | --- | --- |
| `H_4_230_0.5_8_40_0.3_0+repeat=3` | 27 / 8 / 0 / 0 | 4 / 21 / **13** / 23 | 40.73 mm, 71.17 deg |
| `H_7_230_0.5_8_40_0.3_0+repeat=3` | 30 / 5 / 0 / 0 | 15 / 14 / **9** / 17 | 66.41 mm, 143.15 deg |
| `H_6_230_0.5_8_40_0.3_0+repeat=3` | 3 / 32 / 0 / 0 | 3 / 32 / 0 / **4** | (shown only, 22.06 mm) |

Other changed scenes (all also from point 2, see the attribution below):

| scene | after C | final | delta |
| --- | --- | --- | --- |
| `H_9.2_350_0.33_7.8_60_0.5_2+clutter=0` (seeds 701-724) | lost 12 | lost 56 | +44 lost, 0 wrong |
| `H_-10_320_0.22_6.7_20_0.26_1+clutter=1` | lost 58 | lost 55 | -3 lost (slightly better) |

The other 113 of 118 passes are bit-identical to after step C.

### Attribution (measured, not inferred)

- A partial baseline run on **point-2-only code** (`4ad9deb9`, measures 4-6, 45 passes, taken
  before points 4/5/6 existed) gives identical numbers to the final state on every comparable
  pass, including both wrong-fusing scenes.
- The two other changed scenes were re-run on point-2-only code in a separate worktree:
  `H_9.2_350...` loses 56 and `H_-10_320...` loses 55 — identical to the final state.
- **Points 4, 5 and 6 changed no number on any of the 118 passes; the whole delta vs after
  step C comes from point 2** (`192eb68d`, `4ad9deb9`).

### A pre-existing test now fails

`a_repeating_print_fuses_nothing_wrong` (non-ignored, added 2026-12-23 in `65861c0a`, green at
step C: "14 passed, 0 failed") **FAILS** on the final state, and identically on point-2-only
code (re-run in the worktree): `H_4_230_0.5_8_40_0.3_0+repeat=3` fuses 1 frame wrong
(21.63 mm / 36.0 deg) at both fit weights 8 and 3. Full suite on the final state:
`cargo test --release -p scancraft-pipeline --test colour_geometry -- --skip discovery` ->
**16 passed, 1 failed, exit 101** (the 3 new `step_d_*` tests pass). The test was not loosened
or deleted; the branch is pushed with this failure documented here.

### Correction to the step-B-point-2 section above

Its "True repeating prints still recognised" bullet claimed the 118-pass baseline shows "0 fused
wrong that was not before" — written before that baseline was ever run. The measurement above
contradicts it: the unit tests of the mark mechanism still pass, but on true repeating prints at
scene level point 2 fuses wrong and breaks the existing test. Point 2 as committed does not meet
its own target and violates the brief's stop condition; per the brief ("stop and report, do not
loosen a limit") it is reported here rather than fixed in this run — the requesting agent decides
whether to revert `192eb68d`+`4ad9deb9` or assign a fix round. Points 4/5/6 are unaffected.

### The 24 `cg_review_*` rows (named existing sets), final vs after step C

Same command, re-run on the final state and compared row by row with the after-step-C reference.
Totals over the 24 rows (610 frames): lost 156 -> 111, fused wrong **0 -> 46**, tracked wrong
2 -> 55. Three rows changed, all in `cg_review_repeating_print_after_a_loss`, all true repeating
prints that after step C ended lost with nothing wrong and now come back one repeat off:

| scene | after C (lost/fused/fw/tw) | final (lost/fused/fw/tw) | worst fused |
| --- | --- | --- | --- |
| `H_5_230_0.5_8_40_0.3_0+repeat=3+covered=8-9` | 19 / 7 / 0 / 0 | 3 / 26 / **19** / 20 | 21.68 mm, 36.09 deg |
| `H_5_230_0.5_8_40_0.3_0+shape=1+repeat=3+around=1+covered=10-11` | 19 / 9 / 0 / 0 | 5 / 19 / **10** / 16 | 40.84 mm, 71.38 deg |
| `H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-13` | 21 / 9 / 0 / 0 | 6 / 26 / **17** / 17 | 28.86 mm, 48.69 deg |

The other 21 rows are bit-identical. Together with the 118-pass baseline the regression is
**68 frames fused wrong** (22 + 46) that were not wrong after step C, every one of them on a true
repeating print, every one attributable to point 2. This is the opposite of point 2's target
("true repeating prints must still be recognised"): the scenes that must never fuse one repeat
off are exactly the ones that now do.

## Point 2 corrected (run 23, one fix round)

The step-D baseline above measured point 2 (`192eb68d`, `4ad9deb9`) as a regression: 68 frames
fused wrong on true repeating prints and the pre-existing test `a_repeating_print_fuses_nothing_wrong`
red. This section records the one fix round the owner ordered: find by measurement which part
lets the wrong frames in, keep the smallest change that makes the test green and gives 0 frames
fused wrong more than before point 2, else revert.

### What the measurement showed

A temporary per-frame print of the repeat-mark state (removed after the measurement) on the
failing scenes showed the mark **never set at all** — on `H_4_230_0.5_8_40_0.3_0+repeat=3` and on
the review row `H_5_230_0.5_8_40_0.3_0+repeat=3+covered=8-9`, every frame `mark=None`. So the
mark-drop (suspect a) never even fired there; the cause is that **no path set the mark**: point 2
removed the cross-frame setting on BOTH sides — `Tracker::learn_repeat` /
`learn_repeat_while_lost` (slam side) and `ColorTracker::repeat_near` (colour side, replaced by
the one-frame `two_places`). On `H_4` the far-pose branch that asks for the one-frame test fired
on many frames (measured), and the test returned no evidence every time (the mark stayed unset);
why it finds no second place on these prints was not measured further. With no mark,
`told_apart`/`astray` refuse nothing and a wrong repeat is fused.

Variant measurements (each built and measured, smallest first):

| variant | test green | measure-5 scenes | review rows |
| --- | --- | --- | --- |
| (b) slam-side cross-frame back only | yes | still wrong (H_4 10, H_7 9 fw) | still wrong |
| (a)+(b) slam-side, drop off | yes | 0 wrong, identical to before point 2 | still wrong (19/10/17 fw) |
| (a)+(b) slam-side **and** colour-side `repeat_near` back, both drops off | yes | 0 wrong, identical | 0 wrong, identical |

The colour side mattered too: with only the slam-side paths restored, the three covered review
rows still fused wrong (19/10/17 frames) while the measure-5 scenes were already fixed — the
covered scenes return through the colour tracker's led-pose path, and only the restored
`repeat_near` sets the mark there (measured as a variant comparison; the per-frame mark print
was taken on the slam side only). The mark-drops (both sides) are switched off as well: with
the cross-frame setting restored and the drop kept, the measure-5 scenes still fused wrong
(H_4 10, H_7 9 frames); with the drop off they fuse 0 wrong. Once set, the mark stays for the
session — losing frames is the smaller harm.

### What changed (files of the brief only)

- `crates/scancraft-slam/src/joint.rs`: `learn_repeat` and `learn_repeat_while_lost` set the mark
  from the cross-frame evidence again, exactly as before point 2, next to the one-frame ask
  (kept); `update_repeat_mark` no longer drops the mark (`repeat_clear` removed). The one-frame
  test `two_place_evidence` and the ask are unchanged. The restored setting in `learn_repeat`
  carries the same gate the ask has — a known, non-zero pace before: the full pipeline suite
  measured that without it the mark is set on the SECOND frame of a pass (one frame's turn
  against the first pose) and `told_apart` then refuses the very pose step D point 5's rule
  means to allow (`step_d_pass_starts_while_the_object_turns` red: the second frame lost); with
  the gate the test is green. The gate's cost on the open scene at 100 ms is measured and
  tabled below — it is not unchanged there.
- `crates/scancraft-color/src/tracker.rs`: `repeat_near` restored verbatim from before point 2
  and called as it was (led pose set, mark unset), next to the kept `two_places` ask; the
  colour-side mark-drop removed (`repeat_clear` removed).
- Unit tests that pinned the removed behaviour now pin the restored behaviour (cross-frame
  evidence sets the mark; once set it stays) and keep the one-frame-test coverage; the colour
  test `a_print_that_also_fits_where_the_motion_leads_repeats_itself` covers both `repeat_near`
  and `two_places`. No acceptance test was changed or ignored; points 1, 3, 4, 5, 6 untouched.

### Before point 2 / with point 2 / now

118-pass baseline (6356 frames, `cg_probe`, anchor,edge,joint; "before" = after step C):

| metric | before point 2 | with point 2 | now (corrected) |
| --- | --- | --- | --- |
| lost | 1477 | 1480 | 1477 (identical, scene for scene) |
| fused | 4095 | 4101 | 4095 (identical) |
| fused wrong | 0 | **22** | **0** (identical) |
| tracked wrong | 1 | 45 | 1 (identical) |

24 `cg_review_*` rows (610 frames):

| metric | before point 2 | with point 2 | now (corrected) |
| --- | --- | --- | --- |
| lost | 156 | 111 | 156 (identical, row for row) |
| fused | 354 | 400 | 354 (identical) |
| fused wrong | 0 | **46** | **0** (identical) |
| tracked wrong | 2 | 55 | 2 (identical) |

Open scene (cylinder `repeat=4`, covers 6-8 frames, 100/150/330 ms), lost / fused / fused wrong
/ tracked wrong, before point 2 (= after step C, `rest_c.txt`) vs now (corrected, final code,
`post_baseline2.txt`):

| scene | before point 2 | now |
| --- | --- | --- |
| covered=10-15, 100 ms | 29 / 1 / 0 / 0 | 16 / 8 / 0 / 5 |
| covered=10-16, 100 ms | 29 / 1 / 0 / 0 | 7 / 20 / **12** / 14 |
| covered=10-17, 100 ms | 29 / 1 / 0 / 0 | 8 / 19 / **11** / 13 |
| covered=10-15, 150 ms | 20 / 9 / 0 / 1 | 20 / 9 / 0 / 1 (identical) |
| covered=10-16, 150 ms | 9 / 21 / 12 / 12 | 9 / 21 / 12 / 12 (identical) |
| covered=10-17, 150 ms | 10 / 20 / 11 / 11 | 10 / 20 / 11 / 11 (identical) |
| covered=10-15, 330 ms | not measured after C | 10 / 19 / 10 / 11 |
| covered=10-16, 330 ms | 9 / 21 / 12 / 12 | 9 / 21 / 12 / 12 (identical) |
| covered=10-17, 330 ms | not measured after C | 10 / 20 / 11 / 11 |

At 150/330 ms the scene is identical to before point 2, including its known wrong fusions
(10-12 frames one repeat off), which existed before point 2 and remain open exactly as they
were (the wrong pose is under the quarter turn and within reach, so rule 3 does not fire; that
scene needs its own round). **At 100 ms the correction is NOT identical to before point 2**:
before, the pass lost everything from the cover on (29 of 30, nothing wrong); now it tracks
through and fuses 11-12 frames wrong at covers 10-16/10-17 (cover 10-15: 0 wrong, 5 tracked
wrong). Vase `repeat=6`: 100 ms 29/1/0/0 before vs 21/8/0/0 now (0 wrong both), 150/330 ms
identical (21/9/0/0) — no wrong fusions introduced.

#### Run 25: four gate variants measured — the trade-off is inherent

The 100 ms cost was chased with four gates on the restored cross-frame setting in
`learn_repeat`, each built and measured on the open scene (covers 10-15/10-16/10-17 at 100 ms
plus the vase) and on both tests:

| gate | open scene 100 ms, cover 10-16 (lost/fused/wrong) | `step_d_pass_starts_while_the_object_turns` | `a_repeating_print_fuses_nothing_wrong` |
| --- | --- | --- | --- |
| known non-zero pace (committed) | 7 / 20 / **12** | green | green |
| `joint.step` known only | 7 / 20 / **12** (identical) | green | green |
| not the `starting` state | 7 / 20 / **12** (identical) | green | green |
| not (`starting` && match majority) | 7 / 20 / **12** (identical) | green | green |
| fully ungated, as before point 2 | 29 / 1 / **0** | **red** (second frame lost) | green |

A temporary per-frame print (removed after the measurement) showed why no joint-state gate can
separate the two scenes: on the open scene at 100 ms the mark is set on frame 2 already
(t=200 ms, `step` None, not lost, support 82/84) — the same local state as point 5's second
frame — and no frame is ever Decided there, so `joint.step` stays None for the whole pass. The
mark set on frame 2 is wrong reasoning on both scenes (a frame-2 displacement is not a repeat
distance; on the open scene it reads 5.3 mm against a print that repeats at ~40 mm): on
point 5's ordinary print it refuses the true fast-turn pose (a lost frame, point 5's test red);
on the open scene's repeating print it makes `told_apart` refuse everything (29 lost, nothing
wrong — safe). Every gate that keeps point 5's test green suppresses that frame-2 mark and
produces the identical wrong fusions. The conflict is between point 5 (built in step D on top
of point 2's removal of the cross-frame setting) and the pre-point-2 setting itself; resolving
it needs a change to point 5's rule or its test, which this fix round must not touch. The
committed gate keeps every scoped criterion green; the open scene stays open and its 100 ms
behaviour under the correction is tabled above, not hidden.

`a_repeating_print_fuses_nothing_wrong`: green (was red with point 2). Full suites on the
committed code (run 25): `scancraft-color` lib 27 passed, `scancraft-slam` lib 151 passed +
2 ignored, `scancraft-pipeline` all targets 173 passed / 0 failed — every suite exit 0
(`-- --skip discovery`).
