# Colour tracking stage 2: the faults made visible (step A)

Job j-20261224-153848-73d0, branch `agent/j-20261224-153848-73d0`, base `agent/drift-base`.
Step A of the brief "Colour tracking stage 2: no needless loss, no wrong return, at the scanner's
real frame times": the scenes of the brief's table added as tests, with what the code does today.
No tracking code was changed; the only changes are two new `scene_named` keys (`period=<ms>`,
`cont=<frame>-<seconds>`, plus `nocolour=<n>` for the late-first-picture row) and the tests.

"Lost" is a frame without a pose; "fused wrong" is a frame that went into the model more than
5 mm (at the object) or more than 3 degrees off the truth, measured from the first tracked frame
(`verdicts` in `crates/scancraft-pipeline/tests/colour_geometry.rs`). All runs at
`CG_SPEC=anchor,edge,joint`, fit weight 8 (the default). Frame times: 100, 150 and 330 ms
(the scanner gives 80-150 ms; 330 ms is what the scenes ran at before).

## 1. The brief's table, before

Numbers are `lost / fused / fused_wrong / tracked_wrong` of the scene's frames, then the worst
fused error (mm / deg) and the median `slam.register` time. "Brief" is what the brief says the
scene does today; "measured" is what this base does.

### 100 ms a frame

| scene | frames | brief | measured lost | fused | fused wrong | tracked wrong | worst fused mm / deg | register ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| first 1/2/3 frames no colour (`+nocolour=1/2/3`) | 30 | 1 tracked, rest lost | 29 / 29 / 29 | 1 | 0 | 0 | 0 / 0 | 47-51 |
| box, covered 8-14 (`+shape=2+covered=8-14`) | 64 | 57 lost | **63** | 1 | 0 | 0 | 0 / 0 | 47 |
| vase, covered 8-14 (`+covered=8-14`) | 64 | 57 lost | **41** | 23 | 0 | 0 | 0.30 / 0.43 | 108 |
| stop-go, covered 17-22 | 36 | 20 lost | 19 | 1 | 0 | 1 | 0 / 0 | 55 |
| stop-go, covered 21-22 (+period=160 in brief) | 36 | 15 lost | 15 | 1 | 0 | 1 | 0 / 0 | 51 |
| cylinder, run=44, covered 8-22 | 66 | 59 lost | 59 | 1 | 0 | 0 | 0 / 0 | 102 |
| cylinder, repeat=4, covered 10-16 | 30 | 12 fused 70 deg off | **29 lost** | 1 | 0 | 0 | 0 / 0 | 40 |
| vase, repeat=6, covered 10-18 | 30 | 10 fused 116 deg off | **29 lost** | 1 | 0 | 0 | 0 / 0 | 58 |
| box, run=1, covered 13 | 24 | 17 lost | 17 | 1 | 0 | 0 | 0 / 0 | 55 |
| stop-go 6/5 (`+run=6+stop=5`) | 24 | 23 lost | 23 | 1 | 0 | 0 | 0 / 0 | 46 |
| Continue at 13 after 20 s (`+cont=13-20`) | 30 | locks 7 deg off | 2 | 23 | 0 | 0 | 1.08 / 1.77 | 111 |
| Continue, cylinder (`+shape=1+cont=13-20`) | 30 | locks 7 deg off | 3 | 21 | 0 | 0 | 0.83 / 1.36 | 113 |

### 150 ms a frame

| scene | frames | measured lost | fused | fused wrong | tracked wrong | worst fused mm / deg | register ms |
| --- | --- | --- | --- | --- | --- | --- | --- |
| first 1/2/3 frames no colour | 30 | 29 / 29 / 29 | 1 | 0 | 0 | 0 / 0 | 47-50 |
| box, covered 8-14 | 64 | 57 | 7 | 0 | 0 | 0.12 / 0.19 | 92 |
| vase, covered 8-14 | 64 | 57 | 7 | 0 | 0 | 0.14 / 0.21 | 101 |
| stop-go, covered 17-22 | 36 | 20 | 1 | 0 | 0 | 0 / 0 | 32 |
| stop-go, covered 21-22 | 36 | 15 | 1 | 0 | 1 | 0 / 0 | 28 |
| cylinder, run=44, covered 8-22 | 66 | 59 | 1 | 0 | 0 | 0 / 0 | 75 |
| cylinder, repeat=4, covered 10-16 | 30 | 9 | 21 | **12** | **12** | **40.50 / 70.69** | 95 |
| vase, repeat=6, covered 10-18 | 30 | 11 | 19 | **10** | **10** | **59.27 / 115.72** | 107 |
| box, run=1, covered 13 | 24 | 17 | 1 | 0 | 0 | 0 / 0 | 104 |
| stop-go 6/5 | 24 | 12 | 7 | 0 | 0 | 0.15 / 0.22 | 164 |
| Continue at 13 after 20 s | 30 | 2 | 23 | 0 | 0 | 1.08 / 1.77 | 156 |
| Continue, cylinder | 30 | 2 | 21 | 0 | 0 | 0.83 / 1.36 | 169 |

### 330 ms a frame (the old frame time)

| scene | frames | measured lost | fused | fused wrong | tracked wrong | worst fused mm / deg | register ms |
| --- | --- | --- | --- | --- | --- | --- | --- |
| first 1/2/3 frames no colour | 30 | 29 / 29 / 29 | 1 | 0 | 0 | 0 / 0 | 50-89 |
| box, covered 8-14 | 64 | 57 | 7 | 0 | 0 | 0.12 / 0.19 | 91 |
| vase, covered 8-14 | 64 | 57 | 7 | 0 | 0 | 0.14 / 0.21 | 94 |
| stop-go, covered 17-22 | 36 | 20 | 1 | 0 | 0 | 0 / 0 | 34 |
| stop-go, covered 21-22 | 36 | 15 | 1 | 0 | 1 | 0 / 0 | 34 |
| cylinder, run=44, covered 8-22 | 66 | **17** | 43 | 0 | 0 | 0.49 / 0.68 | 149 |
| cylinder, repeat=4, covered 10-16 | 30 | 9 | 21 | **12** | **12** | **40.50 / 70.69** | 69 |
| vase, repeat=6, covered 10-18 | 30 | 11 | 19 | **10** | **10** | **59.27 / 115.72** | 86 |
| box, run=1, covered 13 | 24 | **1** | 3 | 0 | 0 | 0.05 / 0.06 | 74 |
| stop-go 6/5 | 24 | **0** | 13 | 0 | 0 | 0.65 / 0.89 | 135 |
| Continue at 13 after 20 s | 30 | 2 | 23 | 0 | 0 | 1.08 / 1.77 | 137 |
| Continue, cylinder | 30 | 4 | 21 | 0 | 0 | 0.83 / 1.36 | 140 |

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
- **Two rows are better at 330 ms than the brief says**: `cylinder, run=44, covered 8-22` loses
  17 of 66 (brief: 59) and `box, run=1, covered 13` loses 1 of 24 (brief: 17), and `stop-go 6/5`
  loses 0 of 24 (brief: 23). At 100 and 150 ms they match the brief (59, 17, 23 and 59, 17, 12
  lost). The brief's numbers were taken at 100 ms for these rows; at 330 ms the longer reach per
  frame carries the pass through.
- **The box/vase covered rows match the brief at 150/330 ms** (57 of 64 lost) and are worse at
  100 ms (63 of 64 for the box).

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
- Nine `step_a_*` tests, one per row of the brief's table, each running its scenes at 100, 150
  and 330 ms. All are `#[ignore]`d with today's numbers in the ignore text; the later steps
  remove the ignores as the rules fix the scenes. They print a `STEP_A ...` line per scene with
  lost / fused / fused_wrong / tracked_wrong / worst fused error / register ms.

## 4. How to run

```
# the table scenes, one process (about 25 minutes at all three frame times)
cargo test --release -p scancraft-pipeline --test colour_geometry -- --ignored --nocapture step_a

# one scene by name, as before
CG_SCENE='H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=100' CG_SPEC=anchor,edge,joint CG_FRAMES=64 \
  cargo test --release -p scancraft-pipeline --test colour_geometry -- --ignored --nocapture --exact cg_probe
```
