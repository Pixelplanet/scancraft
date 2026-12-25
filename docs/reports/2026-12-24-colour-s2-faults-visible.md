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
