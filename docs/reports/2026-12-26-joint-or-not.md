# Joint or not: measuring the combined colour+shape tracking for Color on the turntable

Job j-20261226-040013-5164 · branch `agent/j-20261226-040013-5164` · base `agent/j-20261224-153848-73d0` (HEAD `6baf7c84`).
No tracking code was changed. The only commits on this branch are `tools/eval/joint_or_not.py` (the run runner) and this report.
Every number below comes from run output kept outside the repo; nothing is estimated. What was not measured is listed in section 8.

## Summary

**Question:** should the app switch on the joint colour+shape tracking (`joint`) for Color mode on the turntable, and with which fit weight?

**What was run:** three variants over the same 202 simulated scenes (9 078 frames each; 606 runs, plus 20 weight runs = 626 runs, all exit 0):

| variant | spec | lost | fused | fused wrong | tracked wrong | fused-frame error med / p95 / max (mm) | register ms per frame (all / tracked) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| (a) off — today's app default | `CG_SPEC=off` | 3 522 (38.8 %) | 2 109 | **1 790** | 4 973 | 37.53 / 74.83 / 141.82 | 158.2 / 104.4 |
| (b) joint, weight 3 | `anchor,edge,joint`, `fit_weight=3` | 2 699 (29.7 %) | 5 246 | **79** | 95 | 0.17 / 0.69 / 40.56 | 168.6 / 127.0 |
| (c) joint, default weight | `anchor,edge,joint` (weight 8) | 2 709 (29.8 %) | 5 247 | **79** | 97 | 0.20 / 0.83 / 40.54 | 166.1 / 124.7 |

"Wrong" is one limit for all variants, as in `docs/reports/2026-12-24-colour-s2-faults-visible.md`: more than **5 mm** off at the object or more than **3°** off, measured relative to the first tracked frame. All 79 wrong fusions under (b) and (c) are in one scene family (below). Excluding them, the worst fused frame is 1.39 mm under (b) and 1.58 mm under (c); the 319 frames (a) fuses without being wrong reach 1.81 mm.

**Where joint is better.** In 195 of the 202 scenes (b) fuses no more wrong frames than (a); in 74 scenes it is strictly better (fewer wrong fusions and no more lost frames). Per kind of scene, wrong fusions (a) → (b) and lost frames (a) → (b):

| kind of scene | scenes | fused wrong (a)→(b) | lost (a)→(b) | reading |
| --- | --- | --- | --- | --- |
| plain object with print | 49 | 590 → 0 | 594 → 107 | better on both |
| missing colour pictures | 36 | 443 → 0 | 562 → 219 | better on both |
| centred round part | 12 | 37 → 0 | 37 → 0 | better on both |
| start while turning | 9 | 89 → 0 | 357 → 262 | better on both |
| static object (stops) | 17 | 70 → 0 | 52 → 36 | better on both |
| no texture | 8 | 161 → 0 | 186 → 230 | fewer wrong, more lost |
| covered (no repeating print) | 20 | 93 → 0 | 560 → 628 | fewer wrong, more lost |
| repeating print (not covered) | 20 | 249 → 0 | 381 → 657 | fewer wrong, more lost |
| repeating print, covered | 31 | 58 → **79 (worse)** | 793 → 560 | **more wrong**, fewer lost |

**Where joint is worse.** Exactly one family: the cylinder with a four-times repeating print (`repeat=4`) while it is covered for 6-8 frames. In 7 scene rows (covers 10-16 and 10-17 at 100/150/330 ms, plus cover 10-15 at 330 ms) (a) fuses 3 wrong frames and (b) fuses 10-12, about 40.5 mm / 70° off — one print repeat off. The first wrong fusion is at frame 19-21; the diagnosis columns show `verdict=Decided accept=Added start=joint` — the joint fit decides the pose one repeat off and fuses it, where (a) is lost at those frames. The same 12 wrong frames appear at every weight tried (2, 3, 5, 8) on the cover 10-16 row: **the weight does not change this failure**. This is the open scene of the 2026-12-24 report; this measurement adds that off is safer than joint there. The vase with a six-times repeating print (`repeat=6`) is not affected: joint fuses 0 wrong frames on all its rows, and the cylinder rows with cover 10-15 at 100/150 ms are not affected either (0 wrong fusions under (b)).

**Lost frames.** (b) loses ≥10 % more frames than (a) in 50 scenes (section 4.2, appendix B). But of the 872 frames that (b) loses and (a) tracks in those scenes, **871 are wrong under (a)** by the same limit — mostly frames (a) shows or fuses at a wrong pose that (b) refuses. The clearest case is the pure repeating prints: (b) loses 657 of 800 frames where (a) loses 381, but (a) fuses 249 wrong frames there. 49 of the 50 scenes have wrong fusions under (a); the 50th (`H_-10_320...clutter=1`) has (a) tracking all 58 frames wrong and fusing none, while (b) loses all 58.

**Which weight.** (b) and (c) are nearly identical overall (79 vs 79 wrong fusions; 2 699 vs 2 709 lost). On the ten scenes where they differ most (section 5), weight 3 is worse than 8 on exactly one — the covered vase `H_8_240...covered=8-14` at 100 ms: 57 lost vs 40 (weights 2 and 5 also lose 57 there; (a) loses 56 with 3 wrong fusions) — and better on three (`H_9.2_350...clutter=0`: 1 vs 12 lost; the Continue cylinder at 100 ms: 2 vs 11; `H_5.2_305...gap=7`: 23 vs 32). The fused-frame error grows with the weight almost everywhere (e.g. `H_8_330`: worst fused frame 0.42 / 0.51 / 0.71 / 1.02 mm at weights 2 / 3 / 5 / 8). Weight 2 behaves like 8 on lost-frame counts in two scenes, weight 5 like 3. On the owner's five recordings (per the brief, not re-measured here) weight 3 was clearly better than 8; the simulator shows a smaller, mixed difference, with the lower weight giving the smaller errors.

**A lost pass (section 6).** (a) re-tracks after a median of 16.5 frames (max 44), and 41 of its 42 recoveries are at a wrong pose (19 fused there). (b) re-tracks after a median of 2 frames (max 19); 39 of its 54 recoveries are right, 15 wrong — 14 of the 15 in the `repeat=4` family above. (c): median 2 frames, 17 of 57 wrong. Passes that end lost: 116 scenes under (a) (2 781 frames), 79 under (b) (2 484), 80 under (c) (2 453).

**What speaks against switching it on.**

1. The `repeat=4` covered cylinder fuses 10-12 wrong frames per pass under joint at every weight, where off fuses 3. If a turntable part can have a repeating print that gets covered, this family is the risk, and no weight fixes it.
2. On pure repeating prints joint loses 657 of 800 frames (off: 381) — the model stays small, though what off adds there is wrong (249 wrong fusions).
3. Cost: about +20 % register ms per tracked frame (127.0 vs 104.4 median over all scenes), and joint's *lost* frames are expensive — in the repeating-print set a lost frame costs a median of ~762 ms under (b) against ~172 ms under (a), because the joint fit is computed and the frame is then dropped (`verdict=Dropped`). On a live scanner that can cost frames.
4. Everything here is the simulator. The owner's five recordings were not available in this sandbox; on them joint was 0 % wrong with weight 3 better than 8 (per the brief). The simulator agrees on the ordinary scenes and adds one failure family the recordings may not contain — that was not checked.

No advice beyond this: the numbers above are what the runs show. The decision, and any fix for the `repeat=4` family, is the owner's.

## 1. What was measured

### 1.1 The three variants, and what the app runs today

(a) is what a new Color turntable pass runs today. `apps/scancraft/src/worker.rs:215`:

```rust
/// The colour-geometry capture version new passes run and record (S6 of the colour-geometry
/// plan, `docs/reports/2026-12-21-colour-geometry-s1.md`): 0 = off, 1 = S1 (colour keyframes
/// anchored at the colour proposal, silhouette depth-edge rejection) on turntable Color passes.
/// New Color turntable passes apply it through `ColourGeometryOptions::for_capture_version` and
/// record it in `capture.json` (`colour_geometry_version`); a replay maps the recorded version
/// back, so passes recorded before this field existed replay bit-identically. Every other pass
/// records nothing. THE OWNER FLIPS THIS TO 1 AFTER VALIDATING S1 ON LOCAL REPLAYS.
pub const COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES: u8 = 0;
```

`apps/scancraft/src/worker.rs:668-669` maps that version through `ColourGeometryOptions::for_capture_version` (`crates/scancraft-pipeline/src/lib.rs:1697`), where `0 => Ok(Self::off())` (line 1699). So the app default is **off**, and `cg_probe` with `CG_SPEC=off` measures exactly that. The joint fit is only reachable through the spec parser (`anchor,edge,joint`), never through a capture version — which is why (b) and (c) are set through `CG_SPEC`/`CG_JOINT`, not through the app constant.

| variant | `CG_SPEC` | `CG_JOINT` | fit weight |
| --- | --- | --- | --- |
| (a) | `off` | — | — |
| (b) | `anchor,edge,joint` | `fit_weight=3` | 3 |
| (c) | `anchor,edge,joint` | — (default) | 8 (`crates/scancraft-slam/src/joint.rs:131`, `fit_weight: 8.0`) |

Weights 2 and 5 were run as `CG_JOINT=fit_weight=2` / `fit_weight=5` on ten scenes (section 5).

### 1.2 The "wrong" limit

One and the same for all variants, as in the 2026-12-24 report: a frame is **wrong** when its pose is more than **5 mm** off at the object or more than **3°** off, measured **relative to the first tracked frame** (`verdicts` in `crates/scancraft-pipeline/tests/colour_geometry.rs`: `mm > 5.0 || deg > 3.0` on the relative pose). **Fused wrong** = a wrong frame that became a keyframe (went into the model). **Tracked wrong** = shown at a wrong pose but not fused. Because the metric is relative to the first tracked frame, a frame that returns to the first frame's pose reads 0 even on a repeating print — one such frame exists in the data (section 4.2). The per-frame CSVs written with `CG_DUMP` carry `err_mm` and `rot_err_deg` of the same relative pose; the CSV-derived lost / fused / fused-wrong / tracked-wrong counts match the test's RESULT line exactly on every run, so the two ways of counting agree.

### 1.3 The scenes

202 distinct scenes, each run under all three variants (606 runs), plus 20 weight runs (section 5) = **626 runs**:

| set | scenes | frames each | what it is |
| --- | --- | --- | --- |
| measure 4 | 20 | 60 | centred round parts (`cg_centred_parts`) |
| measure 5 | 20 | 40 | repeating prints (`cg_repeating_prints`) |
| measure 6 | 18 | 42 | missing colour frames (`cg_missing_colour_frames`) |
| measure 7 | 36 | 60 | held-out passes (report 2026-12-23 §9) |
| seeds 701-724 | 24 | 60 | random passes (report 2026-12-23 §9) |
| review | 24 | 16-32 | the `cg_review_*` rows of the 2026-12-24 report |
| stepA | 42 | 24-66 | the step-A table scenes at 100/150/330 ms (`step_a_*` tests) |
| open | 18 | 30 | the open scenes (below) |

The 118 baseline passes are measures 4-7 + seeds 701-724 (6 356 frames), as in the 2026-12-24 report. Two notes on the brief's counts:

- The step-A tests define **42** scene-runs, not 40 (the report's "40 rows" is a miscount; its own section-1 tables list 14 rows × 3 frame times = 42). All 42 were run.
- The open scenes overlap the step-A rows: cylinder cover 10-16 and vase cover 10-18 are step-A rows, so those six ran once, in the step-A set, and the open set holds the other 18. Together the open family is: cylinder `repeat=4` with covers of 6, 7 and 8 frames (`covered=10-15`, `10-16`, `10-17`) and vase `repeat=6` with covers of 6-10 frames (`covered=10-15` … `10-19`), each at 100/150/330 ms — 24 rows in total.

### 1.4 How the runs were done, and how they were checked

- Built once: `CARGO_INCREMENTAL=0 cargo test --release -j 4 -p scancraft-pipeline --test colour_geometry --no-run`, then the test binary started directly per scene and variant: `<bin> --ignored --nocapture --exact cg_probe --test-threads=1` with `CG_SCENE`, `CG_SPEC`, `CG_FRAMES`, `CG_JOINT`, `CG_CACHE`, `CG_DUMP` set. Four runs at a time (4 cores).
- Runner: `tools/eval/joint_or_not.py` (committed). It emits the job list, runs it, skips jobs whose output already exists (a stopped run goes on), and records every exit code and "test result" line. **All 626 runs exit 0 with "test result: ok"; no failures, no timeouts.**
- `CG_CACHE` kept the rendered frames on disk between runs; verified bit-identical to no cache (same pose bits and RESULT line on a probe scene).
- `CG_DUMP` wrote one CSV per run with every frame's lost / keyframe / err_mm / rot_err_deg / verdict / accept / register_ms. All error and timing statistics in this report are computed from these CSVs (median and p95 over the pooled frames of the group; p95 = the value at index `int(0.95·(n-1))` of the sorted errors); the counts were cross-checked against the RESULT lines.
- **Setup validation:** variant (c) reproduces the 2026-12-24 report's corrected-code baseline exactly — the 118 baseline passes: 1 477 lost / 4 095 fused / 0 fused wrong / 1 tracked wrong, and the 24 review rows: 156 / 354 / 0 / 2 (the report's "now (corrected)" tables give the same four numbers for both). Variant (b) on the open scene cover 10-16 at 100 ms gives 7 lost / 12 fused wrong, matching the report's step-B-point-2 measurement.
- Times are `slam.register` wall ms measured on this 4-core sandbox with 4 runs in parallel. They say "joint costs about this much more per frame than off", not absolute live numbers.

## 2. Results

### 2.1 All 202 scenes (9 078 frames per variant)

| variant | lost | fused | fused wrong | tracked wrong | fused error med / p95 / max (mm) | fused, not wrong: n, med / p95 / max (mm) | ms/frame all / tracked |
| --- | --- | --- | --- | --- | --- | --- | --- |
| (a) off | 3 522 (38.8 %) | 2 109 | 1 790 | 4 973 | 37.53 / 74.83 / 141.82 | 319; 0.00 / 1.09 / 1.81 | 158.2 / 104.4 |
| (b) joint w3 | 2 699 (29.7 %) | 5 246 | 79 | 95 | 0.17 / 0.69 / 40.56 | 5 167; 0.17 / 0.64 / 1.39 | 168.6 / 127.0 |
| (c) joint w8 | 2 709 (29.8 %) | 5 247 | 79 | 97 | 0.20 / 0.83 / 40.54 | 5 168; 0.20 / 0.76 / 1.58 | 166.1 / 124.7 |

Reading: (a) fuses 2 109 frames and 1 790 of them (84.9 %) are wrong, so its fused-error columns mostly describe wrong data. (b) and (c) fuse ~2.5× as many frames and 79 (1.5 %) are wrong, all in the one family of section 4.1; without those, their worst fused frame is 1.39 / 1.58 mm. (a) loses 823 more frames than (b) overall.

### 2.2 Per set

| set | var | scenes | frames | lost | fused | fw | tw | fused err med/p95/max (mm) | ms/f all / tracked |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| measure 4 | a | 20 | 1 200 | 0 | 93 | 73 | 1 170 | 37.05 / 69.62 / 70.00 | 86.0 / 86.0 |
| measure 4 | b | 20 | 1 200 | 0 | 1 200 | 0 | 0 | 0.14 / 0.48 / 0.72 | 104.9 / 104.9 |
| measure 4 | c | 20 | 1 200 | 0 | 1 200 | 0 | 0 | 0.15 / 0.39 / 0.65 | 101.1 / 101.1 |
| measure 5 | a | 20 | 800 | 381 | 269 | 249 | 399 | 32.16 / 54.95 / 57.69 | 171.8 / 117.7 |
| measure 5 | b | 20 | 800 | 657 | 113 | 0 | 0 | 0.05 / 0.33 / 0.38 | 762.1 / 107.0 |
| measure 5 | c | 20 | 800 | 657 | 113 | 0 | 0 | 0.08 / 0.30 / 0.35 | 698.8 / 99.7 |
| measure 6 | a | 18 | 756 | 228 | 261 | 234 | 418 | 56.30 / 69.83 / 70.00 | 133.8 / 97.4 |
| measure 6 | b | 18 | 756 | 82 | 433 | 0 | 0 | 0.15 / 0.36 / 0.54 | 117.0 / 102.8 |
| measure 6 | c | 18 | 756 | 82 | 433 | 0 | 0 | 0.16 / 0.43 / 0.72 | 128.7 / 119.8 |
| measure 7 | a | 36 | 2 160 | 994 | 542 | 505 | 1 123 | 50.96 / 96.34 / 126.01 | 218.3 / 121.3 |
| measure 7 | b | 36 | 2 160 | 540 | 1 389 | 0 | 0 | 0.23 / 0.70 / 1.39 | 242.9 / 166.2 |
| measure 7 | c | 36 | 2 160 | 539 | 1 390 | 0 | 0 | 0.32 / 0.92 / 1.58 | 226.5 / 158.2 |
| seeds 701-724 | a | 24 | 1 440 | 280 | 628 | 497 | 1 002 | 33.33 / 76.41 / 141.82 | 123.5 / 105.9 |
| seeds 701-724 | b | 24 | 1 440 | 178 | 968 | 0 | 2 | 0.29 / 0.79 / 1.34 | 146.2 / 123.4 |
| seeds 701-724 | c | 24 | 1 440 | 199 | 959 | 0 | 1 | 0.29 / 0.84 / 1.32 | 130.4 / 107.6 |
| review | a | 24 | 610 | 242 | 70 | 46 | 344 | 9.62 / 52.87 / 75.37 | 239.4 / 143.6 |
| review | b | 24 | 610 | 155 | 354 | 0 | 2 | 0.11 / 0.32 / 1.09 | 295.9 / 242.4 |
| review | c | 24 | 610 | 156 | 354 | 0 | 2 | 0.13 / 0.40 / 1.27 | 279.6 / 238.9 |
| stepA | a | 42 | 1 572 | 911 | 210 | 168 | 481 | 26.23 / 63.17 / 102.94 | 234.8 / 157.0 |
| stepA | b | 42 | 1 572 | 762 | 590 | 36 | 38 | 0.17 / 40.38 / 40.54 | 194.3 / 143.1 |
| stepA | c | 42 | 1 572 | 750 | 599 | 36 | 42 | 0.18 / 40.34 / 40.50 | 189.3 / 140.9 |
| open | a | 18 | 540 | 486 | 36 | 18 | 36 | 1.56 / 9.50 / 9.50 | 348.1 / 120.6 |
| open | b | 18 | 540 | 325 | 199 | 43 | 53 | 0.06 / 40.53 / 40.56 | 122.3 / 108.7 |
| open | c | 18 | 540 | 326 | 199 | 43 | 52 | 0.10 / 40.51 / 40.54 | 137.7 / 122.2 |

The stepA and open rows carry all 79 wrong fusions of (b)/(c): stepA 36 (the three cylinder cover-10-16 rows, 12 each) + open 43 (cover 10-15 at 330 ms: 10; cover 10-17: 11 each at 100/150/330 ms). Every other set has 0 wrong fusions under (b) and (c). Measure 5's ms/f "all" column shows the cost of joint's dropped frames (section 7, point 3): 762.1 ms median over all frames against 107.0 ms over tracked frames, because most frames there are lost and each lost frame still runs the joint fit.

## 3. Per kind of scene

| kind | var | scenes | frames | lost | fused | fw | tw | fused err med/p95/max (mm) | ms/f all / tracked |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| plain object with print | a | 49 | 2 808 | 594 | 740 | 590 | 2 024 | 33.91 / 88.14 / 141.82 | 101.4 / 90.6 |
| plain object with print | b | 49 | 2 808 | 107 | 2 465 | 0 | 0 | 0.19 / 0.70 / 1.39 | 115.7 / 112.7 |
| plain object with print | c | 49 | 2 808 | 117 | 2 458 | 0 | 0 | 0.23 / 0.84 / 1.58 | 111.9 / 108.8 |
| repeating print | a | 20 | 800 | 381 | 269 | 249 | 399 | 32.16 / 54.95 / 57.69 | 171.8 / 117.7 |
| repeating print | b | 20 | 800 | 657 | 113 | 0 | 0 | 0.05 / 0.33 / 0.38 | 762.1 / 107.0 |
| repeating print | c | 20 | 800 | 657 | 113 | 0 | 0 | 0.08 / 0.30 / 0.35 | 698.8 / 99.7 |
| repeating print, covered | a | 31 | 936 | 793 | 89 | 58 | 112 | 4.88 / 45.58 / 75.37 | 344.6 / 127.0 |
| repeating print, covered | b | 31 | 936 | 560 | 337 | 79 | 93 | 0.06 / 40.52 / 40.56 | 133.6 / 108.6 |
| repeating print, covered | c | 31 | 936 | 562 | 337 | 79 | 92 | 0.10 / 40.50 / 40.54 | 149.2 / 122.5 |
| missing colour pictures | a | 36 | 1 566 | 562 | 495 | 443 | 869 | 51.24 / 69.98 / 85.00 | 168.5 / 108.2 |
| missing colour pictures | b | 36 | 1 566 | 219 | 931 | 0 | 2 | 0.18 / 0.44 / 0.99 | 153.3 / 139.5 |
| missing colour pictures | c | 36 | 1 566 | 229 | 930 | 0 | 1 | 0.20 / 0.57 / 1.13 | 146.9 / 133.7 |
| no texture | a | 8 | 480 | 186 | 169 | 161 | 286 | 56.37 / 78.79 / 87.24 | 185.2 / 131.9 |
| no texture | b | 8 | 480 | 230 | 222 | 0 | 0 | 0.37 / 0.60 / 0.67 | 314.4 / 193.8 |
| no texture | c | 8 | 480 | 230 | 223 | 0 | 0 | 0.44 / 0.82 / 1.09 | 297.9 / 175.0 |
| centred round part | a | 12 | 544 | 37 | 49 | 37 | 493 | 38.27 / 72.78 / 73.53 | 102.4 / 95.6 |
| centred round part | b | 12 | 544 | 0 | 511 | 0 | 0 | 0.16 / 0.52 / 0.82 | 167.9 / 167.9 |
| centred round part | c | 12 | 544 | 0 | 511 | 0 | 0 | 0.14 / 0.47 / 0.67 | 176.3 / 176.3 |
| start while turning | a | 9 | 540 | 357 | 98 | 89 | 173 | 55.86 / 122.65 / 126.01 | 272.4 / 117.7 |
| start while turning | b | 9 | 540 | 262 | 222 | 0 | 0 | 0.18 / 0.70 / 1.07 | 348.0 / 125.4 |
| start while turning | c | 9 | 540 | 262 | 221 | 0 | 0 | 0.23 / 0.83 / 1.19 | 347.6 / 119.0 |
| static object (stops) | a | 17 | 470 | 52 | 87 | 70 | 401 | 43.02 / 59.02 / 69.62 | 191.9 / 178.8 |
| static object (stops) | b | 17 | 470 | 36 | 293 | 0 | 0 | 0.10 / 0.34 / 1.34 | 210.1 / 198.5 |
| static object (stops) | c | 17 | 470 | 45 | 285 | 0 | 0 | 0.13 / 0.45 / 1.08 | 238.7 / 223.7 |
| covered (no repeating print) | a | 20 | 934 | 560 | 113 | 93 | 216 | 18.53 / 66.80 / 102.94 | 235.7 / 128.4 |
| covered (no repeating print) | b | 20 | 934 | 628 | 152 | 0 | 0 | 0.16 / 0.53 / 1.09 | 643.8 / 118.7 |
| covered (no repeating print) | c | 20 | 934 | 607 | 169 | 0 | 4 | 0.19 / 0.46 / 1.27 | 537.7 / 124.8 |

Which variant fuses fewer wrong frames, which loses more, per kind:

- **Better on both** (fewer wrong fusions and no more lost frames under (b)): plain object with print, missing colour pictures, centred round part, start while turning, static object.
- **Fewer wrong, more lost**: no texture, covered without repeating print, repeating print. In the repeating-print kind the trade is extreme: 249 wrong fusions under (a) become 0, at the price of 276 more lost frames (381 → 657 of 800).
- **Worse**: repeating print, covered — 58 → 79 wrong fusions. This kind contains the 7 bad rows of section 4.1; its other 24 rows are better under (b) (e.g. the vase `repeat=6` rows: 0 wrong fusions under (b)).

## 4. Every scene where (b) is worse than (a)

Criteria, both from the brief: (b) fuses more wrong frames than (a), or (b) loses ≥10 % more frames than (a) (`lost_b > 1.1·lost_a` with `lost_a > 0`, or the difference ≥ 10 % of the frames). **57 scenes match: 7 on the first criterion, 50 on the second, none on both.** The full list with onset frame and diagnosis is appendix B.

### 4.1 (b) fuses more wrong frames: 7 scenes

All are the cylinder `H_7_230_0.56_8_50_0.3_0` with `shape=1+repeat=4+around=1` — a four-times repeating print — while covered:

| scene (all `H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+…`) | (a) lost / fw | (b) lost / fw | first wrong fusion in (b) | (b) diagnosis at that frame | (a) at that frame |
| --- | --- | --- | --- | --- | --- |
| covered=10-15, 330 ms | 25 / 3 | 10 / 10 | frame 21 | Decided, Added, start=joint, 162 matches, 52 inliers, err 40.45 mm / 70.59° | lost |
| covered=10-16, 100 ms | 25 / 3 | 7 / 12 | frame 19 | Decided, Added, start=joint, 188 matches, 101 inliers, 40.37 mm / 70.45° | lost |
| covered=10-16, 150 ms | 25 / 3 | 9 / 12 | frame 19 | Decided, Added, start=joint, 190 matches, 101 inliers, 40.38 mm / 70.46° | lost |
| covered=10-16, 330 ms | 25 / 3 | 9 / 12 | frame 19 | same as 150 ms | lost |
| covered=10-17, 100 ms | 25 / 3 | 8 / 11 | frame 20 | Decided, Added, start=joint, 168 matches, 86 inliers, 40.40 mm / 70.49° | lost |
| covered=10-17, 150 ms | 25 / 3 | 10 / 11 | frame 20 | Decided, Added, start=joint, 168 matches, 85 inliers, 40.39 mm / 70.48° | lost |
| covered=10-17, 330 ms | 25 / 3 | 10 / 11 | frame 20 | same as 150 ms | lost |

What the diagnosis columns show: at the onset frame the joint fit **decides** the pose (`verdict=Decided`, `accept=Added`, `start=joint`) with plenty of matches and inliers, but the pose is one print repeat off (~40.5 mm / ~70°), and it is fused. Under (a) the same frames are lost; (a)'s 3 wrong fusions happen elsewhere in the pass. Not in this list: the cylinder rows with cover 10-15 at 100 and 150 ms (0 wrong fusions under (b), 19 lost) and all vase `repeat=6` rows (0 wrong fusions under (b)). Section 5 shows the same 12 wrong frames at weights 2, 3, 5 and 8 on the cover-10-16 row.

### 4.2 (b) loses ≥10 % more frames: 50 scenes

By kind: repeating print 16, covered 10, static object (stops) 8, missing colour pictures 5, start while turning 4, no texture 3, repeating print covered 3, plain object with print 1. The full list is appendix B; the pattern from the diagnosis columns:

- At the onset frame, (b) reads `verdict=Dropped accept=NoPending` in 44 of the 50 scenes (the joint fit ran, often with 100+ matches, and the frame was dropped) and `- NoPending` in the 6 Continue rows; (a) tracks that frame.
- Of the 872 frames that (b) loses and (a) tracks across these 50 scenes, **871 are wrong under (a)** by the same 5 mm / 3° limit. The one exception is frame 37 of `H_-10_320_0.22_6.7_20_0.26_1+clutter=1`, which reads err 0.000 / 0.000° with `start=fixed accept=RefusedClose` — a frame that returns to the first tracked frame's pose on a repeating print; the relative metric reads it as 0, so it is counted as not wrong (section 1.2).
- 49 of the 50 scenes have wrong **fusions** under (a); the 50th (`H_-10_320...clutter=1`) has (a) tracking all 58 frames wrong (tracked wrong 58, fused wrong 0) while (b) loses all 58.
- So "loses more" almost always means "refuses frames that (a) shows or fuses wrong", not "loses good frames". The scenes where the extra lost frames are the real cost are the covered/stop rows where (a) re-tracks and (b) stays lost (appendix B, e.g. `H_9_270...run=44+covered=8-22`: (a) re-tracks after 41 frames, (b) never; `H_7_270...covered=17-22`: (a) loses 6-7, (b) loses 20).

## 5. Weight: (b) against (c), and weights 2 and 5

**(b) vs (c) over all 202 scenes:** nearly identical — 79 vs 79 wrong fusions (the same 7 scenes), 2 699 vs 2 709 lost, 95 vs 97 tracked wrong, fused error med 0.17 vs 0.20 mm. No scene was found where (b) fuses wrong and (c) does not, or the reverse.

**Ten scenes that differ most, at four weights** (w2 and w5 are extra runs; w3 = (b), w8 = (c); `fw` = fused wrong, `wf` = worst fused frame error in mm):

| scene | w | frames | lost | fused | fw | tw | wf mm | fused med mm |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| H_8_240_0.5_9_30_0.3_0+covered=8-14+period=100 | 2 | 64 | 57 | 6 | 0 | 0 | 0.15 | 0.090 |
| " | 3 | 64 | 57 | 6 | 0 | 0 | 0.14 | 0.080 |
| " | 5 | 64 | 57 | 6 | 0 | 0 | 0.14 | 0.100 |
| " | 8 | 64 | **40** | 23 | 0 | 0 | 0.30 | 0.150 |
| H_9.2_350_0.33_7.8_60_0.5_2+clutter=0 | 2 | 60 | 12 | 20 | 0 | 0 | 1.46 | 0.670 |
| " | 3 | 60 | **1** | 28 | 0 | 0 | 1.34 | 0.670 |
| " | 5 | 60 | 12 | 20 | 0 | 0 | 1.25 | 0.410 |
| " | 8 | 60 | 12 | 20 | 0 | 0 | 1.13 | 0.490 |
| H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=100 | 2 | 30 | 11 | 13 | 0 | 0 | 0.67 | 0.060 |
| " | 3 | 30 | **2** | 21 | 0 | 0 | 0.65 | 0.160 |
| " | 5 | 30 | 2 | 21 | 0 | 0 | 0.73 | 0.160 |
| " | 8 | 30 | 11 | 13 | 0 | 0 | 0.83 | 0.060 |
| H_5.2_305_0.27_7.7_60_0.39_2+clutter=1+gap=7 | 2 | 60 | 23 | 17 | 0 | 0 | 0.26 | 0.090 |
| " | 3 | 60 | 23 | 17 | 0 | 0 | 0.31 | 0.110 |
| " | 5 | 60 | 23 | 17 | 0 | 0 | 0.39 | 0.140 |
| " | 8 | 60 | **32** | 16 | 0 | 0 | 0.50 | 0.160 |
| H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=150 | 2 | 30 | 19 | 9 | 0 | 2 | 0.14 | 0.050 |
| " | 3 | 30 | 19 | 9 | 0 | 2 | 0.16 | 0.060 |
| " | 5 | 30 | 19 | 9 | 0 | 2 | 0.18 | 0.070 |
| " | 8 | 30 | 20 | 9 | 0 | 1 | 0.21 | 0.080 |
| H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=150 | 2 | 30 | 9 | 21 | **12** | 12 | 40.56 | 40.390 |
| " | 3 | 30 | 9 | 21 | **12** | 12 | 40.54 | 40.380 |
| " | 5 | 30 | 9 | 21 | **12** | 12 | 40.52 | 40.370 |
| " | 8 | 30 | 9 | 21 | **12** | 12 | 40.50 | 40.350 |
| H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=100 | 2 | 36 | 20 | 1 | 0 | 0 | 0.00 | 0.000 |
| " | 3 | 36 | 20 | 1 | 0 | 0 | 0.00 | 0.000 |
| " | 5 | 36 | 20 | 1 | 0 | 0 | 0.00 | 0.000 |
| " | 8 | 36 | 19 | 1 | 0 | 1 | 0.00 | 0.000 |
| H_9_200_0.5_11.2_35_0.34_1+clutter=1+gap=7 | 2 | 60 | 42 | 10 | 0 | 1 | 0.39 | 0.260 |
| " | 3 | 60 | 42 | 10 | 0 | 1 | 0.39 | 0.250 |
| " | 5 | 60 | 43 | 10 | 0 | 0 | 0.40 | 0.240 |
| " | 8 | 60 | 43 | 10 | 0 | 0 | 0.40 | 0.230 |
| H_14_230_0.35_9_25_0.3_0 | 2 | 60 | 17 | 37 | 0 | 0 | 0.35 | 0.180 |
| " | 3 | 60 | 17 | 37 | 0 | 0 | 0.36 | 0.190 |
| " | 5 | 60 | 17 | 37 | 0 | 0 | 0.40 | 0.190 |
| " | 8 | 60 | 16 | 37 | 0 | 0 | **0.88** | 0.560 |
| H_8_330_0.4_8_40_0.2_0 | 2 | 60 | 0 | 60 | 0 | 0 | 0.42 | 0.170 |
| " | 3 | 60 | 0 | 60 | 0 | 0 | 0.51 | 0.230 |
| " | 5 | 60 | 0 | 60 | 0 | 0 | 0.71 | 0.320 |
| " | 8 | 60 | 0 | 60 | 0 | 0 | **1.02** | 0.450 |

For context, variant (a) on these ten scenes: covered=8-14@100 loses 56 with 3 wrong fusions; `H_9.2_350` loses 4 with 21 wrong fusions (worst 141.82 mm); the Continue cylinder loses 1 with 7 wrong fusions; `H_5.2_305` loses 0 with 2 wrong fusions; the two `repeat=4` rows lose 25 with 3 wrong fusions; `H_7_270 covered=17-22` loses 6 with 7 wrong fusions; `H_9_200` loses 16 with 40 wrong fusions; `H_14_230` loses 53 with 4 wrong fusions; `H_8_330` loses 0 with 0 wrong fusions but 58 tracked wrong.

Answers to the brief's weight questions:

- **Is there a scene where weight 3 is worse than the default (8)?** Yes, exactly one of the ten: `H_8_240...covered=8-14+period=100` — 57 lost at w3 against 40 at w8 (w2 and w5 also lose 57). Weight 3 is better than 8 on three scenes (`H_9.2_350...clutter=0`: 1 vs 12 lost; the Continue cylinder: 2 vs 11; `H_5.2_305...gap=7`: 23 vs 32) and equal on the rest.
- **Weights 2 and 5:** w2 behaves like w8 on lost counts in two scenes (12 lost on `H_9.2_350`, 11 on the Continue cylinder, where w3 gets 1-2) and like w3 elsewhere; w5 behaves like w3 on lost counts everywhere here. The fused-frame error grows monotonically with the weight on the scenes that fuse every frame (`H_8_330`: 0.42/0.51/0.71/1.02 mm worst at w2/3/5/8; `H_14_230`: 0.35/0.36/0.40/0.88).
- **The open scene does not depend on the weight:** the cover-10-16 row fuses the same 12 wrong frames (~40.5 mm) at all four weights.

## 6. A lost pass: how long until it is found again

A "recovery" is a lost stretch that ends with the pass tracked again; the number is the frames from the end of the lost stretch to the first tracked frame. Counted over all 202 scenes from the per-frame CSVs:

| variant | lost stretches | recoveries | median frames to re-track | max | scenes with a lost stretch never re-tracked | scenes ending lost (frames) | recoveries at a wrong pose (fused there) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| (a) off | 158 | 42 | **16.5** | 44 | 94 | 116 (2 781) | **41 of 42** (19) |
| (b) joint w3 | 133 | 54 | **2** | 19 | 67 | 79 (2 484) | 15 of 54 (5) |
| (c) joint w8 | 137 | 57 | **2** | 40 | 61 | 80 (2 453) | 17 of 57 (5) |

- Under (a) a lost pass comes back slowly (median 16.5 frames) and almost always **wrong**: 41 of 42 recoveries are at a pose over the 5 mm / 3° limit, and 19 of those are fused there. Example: `H_-10_250_0.45_10_30_0.4_1` — lost frames 17-48, re-tracked at frame 49 at 71.5 mm / 123.9° off, fused.
- Under (b) and (c) the pass comes back fast (median 2 frames) and usually right: 39 of 54 (b) and 40 of 57 (c) recoveries are within the limit. The wrong recoveries are almost all the `repeat=4` family: 14 of (b)'s 15 and 13 of (c)'s 17 — the pass re-tracks one print repeat off, which is exactly the failure of section 4.1 (mostly shown wrong, not fused; the fused ones are the 79 wrong fusions).
- Examples: the Continue scenes (`...cont=13-20`): (a) loses frame 13 and re-tracks after 1 frame but fuses 7-8 wrong frames there; (b) loses frames 13-14, re-tracks after 2 frames, 0 wrong. The `nocolour=1` scenes: (a) loses frames 5-30 and never re-tracks; (b) loses only frame 1. The covered vase `H_8_240...covered=8-14@100`: (a) re-tracks after 28 frames (wrong) and is lost again at the end; (b) w3 never re-tracks (57 lost), (c) w8 re-tracks after 40 frames (40 lost). The long-covered cylinder `H_9_270...run=44+covered=8-22@100`: (a) re-tracks after 41 frames, (b) and (c) never.

## 7. What speaks against switching it on

1. **The `repeat=4` covered cylinder fuses wrong at every weight, and worse than off.** 7 scene rows, 10-12 wrong fusions per pass under (b)/(c) against 3 under (a), ~40.5 mm / ~70° off (one print repeat), onset frame 19-21, `Decided/Added/start=joint`. Weights 2, 3, 5, 8 all fuse the same 12 wrong frames on the cover-10-16 row. This is the known open scene of the 2026-12-24 report; the new measurement is that off is safer there. If the owner's parts can show a repeating print that gets covered, this is the risk that speaks against switching on as-is.
2. **Pure repeating prints lose most of their frames under joint.** 657 of 800 lost under (b)/(c) against 381 under (a) — but (a) fuses 249 wrong frames there, so the trade is wrong data against no data, not good data against no data (871 of the 872 frames (b) loses but (a) tracks, over all 50 lost-worse scenes, are wrong under (a)).
3. **Cost.** About +20 % register ms per tracked frame (127.0 vs 104.4 median over all scenes; per set, e.g. measure 7: 166.2 vs 121.3 ms). And joint's lost frames are expensive: in measure 5 a lost frame costs a median of ~762 ms under (b) against ~172 ms under (a) — the fit is computed and the frame is then dropped (`verdict=Dropped`, 100+ matches in the CSV). On a live scanner, slow frames can mean dropped frames. (Sandbox wall ms, 4 runs in parallel — relative numbers only.)
4. **Everything is the simulator.** The owner's five recordings were not re-measured here (not available in this sandbox); per the brief, joint was 0 % wrong on them with weight 3 clearly better than 8. The simulator agrees with that on the ordinary scenes and adds the one failure family above, which the recordings may not contain — that was not checked.

## 8. What was not measured

- The owner's five real recordings and any live scanner run — not available in this sandbox. Everything above is the simulator (`cg_probe` scenes).
- Weights other than 2, 3, 5, 8, and weights 2/5 only on the ten scenes of section 5 (not on all 202).
- Absolute live frame times: all ms numbers are sandbox wall ms with 4 runs in parallel.
- Whether the `repeat=4` family occurs in the owner's recordings.
- The app itself was not run; variant (a) was measured through `cg_probe` with `CG_SPEC=off`, which is the spec the app's constant maps to (section 1.1), not through a scripted app run.

## Appendix A. All 202 scenes × 3 variants

One row per scene and variant. `fw` = fused wrong, `tw` = tracked wrong, err = fused-frame error in mm (median / p95 / max over that run's fused frames), ms/f = median register ms over all frames / over tracked frames. Generated from the per-frame CSVs; the counts match the RESULT lines.

```text
set	kind	scene	var	frames	lost	fused	fw	tw	err_med	err_p95	err_max	ms_f_all	ms_f_tracked
measure4	centred round part	H_6_230_0.3_9_0_0.3_0+off=0+clutter=0	a	60	0	1	0	59	0.000	0.000	0.000	75.8	75.8
measure4	centred round part	H_6_230_0.3_9_0_0.3_0+off=0+clutter=0	b	60	0	60	0	0	0.127	0.161	0.167	136.3	136.3
measure4	centred round part	H_6_230_0.3_9_0_0.3_0+off=0+clutter=0	c	60	0	60	0	0	0.105	0.282	0.315	141.1	141.1
measure4	centred round part	H_6_230_0.3_9_0_0.3_0+off=0+clutter=1	a	60	0	1	0	59	0.000	0.000	0.000	75.0	75.0
measure4	centred round part	H_6_230_0.3_9_0_0.3_0+off=0+clutter=1	b	60	0	60	0	0	0.120	0.160	0.165	136.2	136.2
measure4	centred round part	H_6_230_0.3_9_0_0.3_0+off=0+clutter=1	c	60	0	60	0	0	0.115	0.272	0.313	136.2	136.2
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=1+clutter=0	a	60	0	1	0	59	0.000	0.000	0.000	84.6	84.6
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=1+clutter=0	b	60	0	60	0	0	0.098	0.133	0.166	107.2	107.2
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=1+clutter=0	c	60	0	60	0	0	0.185	0.345	0.406	109.5	109.5
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=1+clutter=1	a	60	0	1	0	59	0.000	0.000	0.000	84.0	84.0
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=1+clutter=1	b	60	0	60	0	0	0.099	0.125	0.179	92.6	92.6
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=1+clutter=1	c	60	0	60	0	0	0.192	0.362	0.418	107.3	107.3
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=2+clutter=0	a	60	0	3	2	59	7.313	7.313	60.630	93.5	93.5
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=2+clutter=0	b	60	0	60	0	0	0.133	0.170	0.194	102.3	102.3
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=2+clutter=0	c	60	0	60	0	0	0.105	0.163	0.180	104.5	104.5
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=2+clutter=1	a	60	0	3	2	59	10.953	10.953	62.373	95.0	95.0
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=2+clutter=1	b	60	0	60	0	0	0.114	0.150	0.165	117.8	117.8
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=2+clutter=1	c	60	0	60	0	0	0.104	0.150	0.194	111.1	111.1
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=3+clutter=0	a	60	0	5	4	59	54.411	54.462	69.905	95.7	95.7
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=3+clutter=0	b	60	0	60	0	0	0.148	0.216	0.269	104.2	104.2
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=3+clutter=0	c	60	0	60	0	0	0.149	0.207	0.220	99.6	99.6
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=3+clutter=1	a	60	0	5	4	59	52.024	54.461	70.000	96.6	96.6
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=3+clutter=1	b	60	0	60	0	0	0.138	0.200	0.250	113.7	113.7
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=3+clutter=1	c	60	0	60	0	0	0.138	0.193	0.209	107.7	107.7
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=5+clutter=0	a	60	0	7	6	59	46.989	62.456	69.620	90.7	90.7
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=5+clutter=0	b	60	0	60	0	0	0.108	0.174	0.192	109.0	109.0
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=5+clutter=0	c	60	0	60	0	0	0.153	0.349	0.430	101.5	101.5
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=5+clutter=1	a	60	0	5	4	59	44.172	46.986	62.454	107.6	107.6
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=5+clutter=1	b	60	0	60	0	0	0.110	0.162	0.197	111.7	111.7
measure4	plain object with print	H_6_230_0.3_9_0_0.3_0+off=5+clutter=1	c	60	0	60	0	0	0.162	0.361	0.439	109.1	109.1
measure4	centred round part	H_8_220_0.4_9_0_0.3_0+off=0+clutter=0	a	60	0	1	0	58	0.000	0.000	0.000	70.1	70.1
measure4	centred round part	H_8_220_0.4_9_0_0.3_0+off=0+clutter=0	b	60	0	60	0	0	0.213	0.269	0.295	96.7	96.7
measure4	centred round part	H_8_220_0.4_9_0_0.3_0+off=0+clutter=0	c	60	0	60	0	0	0.084	0.156	0.191	86.4	86.4
measure4	centred round part	H_8_220_0.4_9_0_0.3_0+off=0+clutter=1	a	60	0	1	0	58	0.000	0.000	0.000	75.9	75.9
measure4	centred round part	H_8_220_0.4_9_0_0.3_0+off=0+clutter=1	b	60	0	60	0	0	0.192	0.249	0.279	105.2	105.2
measure4	centred round part	H_8_220_0.4_9_0_0.3_0+off=0+clutter=1	c	60	0	60	0	0	0.088	0.168	0.183	90.2	90.2
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=1+clutter=0	a	60	0	1	0	58	0.000	0.000	0.000	80.5	80.5
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=1+clutter=0	b	60	0	60	0	0	0.306	0.701	0.725	98.5	98.5
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=1+clutter=0	c	60	0	60	0	0	0.285	0.613	0.650	82.5	82.5
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=1+clutter=1	a	60	0	1	0	58	0.000	0.000	0.000	85.6	85.6
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=1+clutter=1	b	60	0	60	0	0	0.288	0.656	0.683	84.3	84.3
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=1+clutter=1	c	60	0	60	0	0	0.269	0.584	0.616	107.4	107.4
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=2+clutter=0	a	60	0	5	4	58	37.125	58.045	58.058	85.5	85.5
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=2+clutter=0	b	60	0	60	0	0	0.132	0.180	0.222	115.3	115.3
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=2+clutter=0	c	60	0	60	0	0	0.178	0.283	0.377	103.5	103.5
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=2+clutter=1	a	60	0	5	4	58	37.137	58.040	58.054	84.2	84.2
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=2+clutter=1	b	60	0	60	0	0	0.136	0.187	0.237	95.6	95.6
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=2+clutter=1	c	60	0	60	0	0	0.189	0.295	0.385	85.2	85.2
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=3+clutter=0	a	60	0	9	8	58	37.061	62.895	69.617	78.5	78.5
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=3+clutter=0	b	60	0	60	0	0	0.395	0.620	0.665	93.8	93.8
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=3+clutter=0	c	60	0	60	0	0	0.306	0.468	0.499	85.9	85.9
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=3+clutter=1	a	60	0	9	8	58	37.288	58.082	69.957	83.7	83.7
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=3+clutter=1	b	60	0	60	0	0	0.369	0.585	0.631	99.0	99.0
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=3+clutter=1	c	60	0	60	0	0	0.279	0.418	0.445	97.5	97.5
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=5+clutter=0	a	60	0	15	14	58	37.048	69.544	69.629	75.5	75.5
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=5+clutter=0	b	60	0	60	0	0	0.240	0.453	0.493	102.1	102.1
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=5+clutter=0	c	60	0	60	0	0	0.187	0.378	0.445	104.2	104.2
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=5+clutter=1	a	60	0	14	13	58	38.969	69.544	69.963	89.5	89.5
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=5+clutter=1	b	60	0	60	0	0	0.230	0.436	0.477	85.3	85.3
measure4	plain object with print	H_8_220_0.4_9_0_0.3_0+off=5+clutter=1	c	60	0	60	0	0	0.178	0.360	0.427	92.9	92.9
measure5	repeating print	H_4_230_0.5_4.5_40_0.3_0+repeat=2	a	40	9	15	14	30	33.869	54.434	56.211	162.1	131.1
measure5	repeating print	H_4_230_0.5_4.5_40_0.3_0+repeat=2	b	40	39	1	0	0	0.000	0.000	0.000	774.3	48.9
measure5	repeating print	H_4_230_0.5_4.5_40_0.3_0+repeat=2	c	40	39	1	0	0	0.000	0.000	0.000	691.2	59.5
measure5	repeating print	H_4_230_0.5_6_40_0.3_0+repeat=2	a	40	11	14	13	28	28.828	49.809	52.757	117.3	112.6
measure5	repeating print	H_4_230_0.5_6_40_0.3_0+repeat=2	b	40	39	1	0	0	0.000	0.000	0.000	750.4	45.0
measure5	repeating print	H_4_230_0.5_6_40_0.3_0+repeat=2	c	40	39	1	0	0	0.000	0.000	0.000	661.2	44.8
measure5	repeating print	H_4_230_0.5_8_40_0.3_0+repeat=3	a	40	14	13	12	25	29.918	41.367	44.532	122.7	90.6
measure5	repeating print	H_4_230_0.5_8_40_0.3_0+repeat=3	b	40	27	8	0	0	0.035	0.057	0.057	685.6	105.8
measure5	repeating print	H_4_230_0.5_8_40_0.3_0+repeat=3	c	40	27	8	0	0	0.048	0.066	0.129	642.8	102.3
measure5	repeating print	H_4_230_0.5_9_40_0.3_0+repeat=1	a	40	9	15	14	30	33.861	54.949	57.340	125.2	117.7
measure5	repeating print	H_4_230_0.5_9_40_0.3_0+repeat=1	b	40	39	1	0	0	0.000	0.000	0.000	818.7	43.1
measure5	repeating print	H_4_230_0.5_9_40_0.3_0+repeat=1	c	40	39	1	0	0	0.000	0.000	0.000	688.0	60.9
measure5	repeating print	H_4_230_0.5_9_40_0.3_0+repeat=2	a	40	12	12	11	27	34.242	52.357	55.160	115.7	95.8
measure5	repeating print	H_4_230_0.5_9_40_0.3_0+repeat=2	b	40	29	6	0	0	0.032	0.089	0.109	780.8	117.9
measure5	repeating print	H_4_230_0.5_9_40_0.3_0+repeat=2	c	40	29	6	0	0	0.051	0.081	0.092	680.6	87.7
measure5	repeating print	H_5_230_0.5_4.5_40_0.3_0+repeat=2	a	40	15	16	15	24	33.044	54.629	57.672	170.7	134.3
measure5	repeating print	H_5_230_0.5_4.5_40_0.3_0+repeat=2	b	40	39	1	0	0	0.000	0.000	0.000	787.9	49.0
measure5	repeating print	H_5_230_0.5_4.5_40_0.3_0+repeat=2	c	40	39	1	0	0	0.000	0.000	0.000	743.5	58.9
measure5	repeating print	H_5_230_0.5_6_40_0.3_0+repeat=2	a	40	17	15	14	22	27.847	47.535	51.359	146.1	114.9
measure5	repeating print	H_5_230_0.5_6_40_0.3_0+repeat=2	b	40	39	1	0	0	0.000	0.000	0.000	823.7	73.8
measure5	repeating print	H_5_230_0.5_6_40_0.3_0+repeat=2	c	40	39	1	0	0	0.000	0.000	0.000	754.5	73.2
measure5	repeating print	H_5_230_0.5_8_40_0.3_0+repeat=3	a	40	17	17	16	22	35.247	50.773	55.382	142.2	113.2
measure5	repeating print	H_5_230_0.5_8_40_0.3_0+repeat=3	b	40	0	40	0	0	0.162	0.331	0.355	106.5	106.5
measure5	repeating print	H_5_230_0.5_8_40_0.3_0+repeat=3	c	40	0	40	0	0	0.141	0.300	0.330	101.5	101.5
measure5	repeating print	H_5_230_0.5_9_40_0.3_0+repeat=1	a	40	17	15	14	22	30.712	47.645	51.448	156.5	129.1
measure5	repeating print	H_5_230_0.5_9_40_0.3_0+repeat=1	b	40	39	1	0	0	0.000	0.000	0.000	823.1	117.3
measure5	repeating print	H_5_230_0.5_9_40_0.3_0+repeat=1	c	40	39	1	0	0	0.000	0.000	0.000	756.0	61.9
measure5	repeating print	H_5_230_0.5_9_40_0.3_0+repeat=2	a	40	17	17	16	22	34.243	51.838	55.501	142.0	112.8
measure5	repeating print	H_5_230_0.5_9_40_0.3_0+repeat=2	b	40	30	5	0	0	0.021	0.026	0.052	847.6	140.0
measure5	repeating print	H_5_230_0.5_9_40_0.3_0+repeat=2	c	40	30	5	0	0	0.071	0.073	0.096	889.1	166.1
measure5	repeating print	H_6_230_0.5_4.5_40_0.3_0+repeat=2	a	40	19	18	17	20	33.737	55.947	57.689	159.3	120.1
measure5	repeating print	H_6_230_0.5_4.5_40_0.3_0+repeat=2	b	40	39	1	0	0	0.000	0.000	0.000	836.6	47.1
measure5	repeating print	H_6_230_0.5_4.5_40_0.3_0+repeat=2	c	40	39	1	0	0	0.000	0.000	0.000	756.4	45.7
measure5	repeating print	H_6_230_0.5_6_40_0.3_0+repeat=2	a	40	21	15	14	18	28.687	49.093	50.868	212.0	120.4
measure5	repeating print	H_6_230_0.5_6_40_0.3_0+repeat=2	b	40	39	1	0	0	0.000	0.000	0.000	858.1	81.3
measure5	repeating print	H_6_230_0.5_6_40_0.3_0+repeat=2	c	40	39	1	0	0	0.000	0.000	0.000	809.5	77.4
measure5	repeating print	H_6_230_0.5_8_40_0.3_0+repeat=3	a	40	22	13	12	17	30.985	43.328	46.128	266.3	125.0
measure5	repeating print	H_6_230_0.5_8_40_0.3_0+repeat=3	b	40	3	32	0	0	0.171	0.361	0.383	108.5	107.2
measure5	repeating print	H_6_230_0.5_8_40_0.3_0+repeat=3	c	40	3	32	0	0	0.113	0.325	0.350	100.0	96.6
measure5	repeating print	H_6_230_0.5_9_40_0.3_0+repeat=1	a	40	19	17	16	20	32.164	55.904	57.691	149.2	121.0
measure5	repeating print	H_6_230_0.5_9_40_0.3_0+repeat=1	b	40	39	1	0	0	0.000	0.000	0.000	780.3	78.5
measure5	repeating print	H_6_230_0.5_9_40_0.3_0+repeat=1	c	40	39	1	0	0	0.000	0.000	0.000	741.2	106.7
measure5	repeating print	H_6_230_0.5_9_40_0.3_0+repeat=2	a	40	21	15	14	18	30.896	48.730	50.098	242.7	123.9
measure5	repeating print	H_6_230_0.5_9_40_0.3_0+repeat=2	b	40	31	4	0	0	0.045	0.061	0.082	944.4	159.7
measure5	repeating print	H_6_230_0.5_9_40_0.3_0+repeat=2	c	40	31	4	0	0	0.097	0.128	0.141	958.0	156.8
measure5	repeating print	H_7_230_0.5_4.5_40_0.3_0+repeat=2	a	40	22	12	11	17	35.164	52.255	57.142	232.0	118.9
measure5	repeating print	H_7_230_0.5_4.5_40_0.3_0+repeat=2	b	40	39	1	0	0	0.000	0.000	0.000	744.3	46.6
measure5	repeating print	H_7_230_0.5_4.5_40_0.3_0+repeat=2	c	40	39	1	0	0	0.000	0.000	0.000	645.9	71.2
measure5	repeating print	H_7_230_0.5_6_40_0.3_0+repeat=2	a	40	23	13	12	16	37.000	55.101	57.257	249.9	120.9
measure5	repeating print	H_7_230_0.5_6_40_0.3_0+repeat=2	b	40	39	1	0	0	0.000	0.000	0.000	872.1	47.2
measure5	repeating print	H_7_230_0.5_6_40_0.3_0+repeat=2	c	40	39	1	0	0	0.000	0.000	0.000	790.8	49.3
measure5	repeating print	H_7_230_0.5_8_40_0.3_0+repeat=3	a	40	36	2	1	3	4.482	0.000	8.965	401.7	125.6
measure5	repeating print	H_7_230_0.5_8_40_0.3_0+repeat=3	b	40	30	5	0	0	0.046	0.047	0.047	1004.8	153.6
measure5	repeating print	H_7_230_0.5_8_40_0.3_0+repeat=3	c	40	30	5	0	0	0.058	0.073	0.076	1060.4	102.8
measure5	repeating print	H_7_230_0.5_9_40_0.3_0+repeat=1	a	40	37	1	0	2	0.000	0.000	0.000	336.1	118.8
measure5	repeating print	H_7_230_0.5_9_40_0.3_0+repeat=1	b	40	39	1	0	0	0.000	0.000	0.000	708.6	47.0
measure5	repeating print	H_7_230_0.5_9_40_0.3_0+repeat=1	c	40	39	1	0	0	0.000	0.000	0.000	627.1	72.7
measure5	repeating print	H_7_230_0.5_9_40_0.3_0+repeat=2	a	40	23	14	13	16	35.894	54.198	55.976	244.9	129.6
measure5	repeating print	H_7_230_0.5_9_40_0.3_0+repeat=2	b	40	39	1	0	0	0.000	0.000	0.000	801.8	85.5
measure5	repeating print	H_7_230_0.5_9_40_0.3_0+repeat=2	c	40	39	1	0	0	0.000	0.000	0.000	808.5	119.0
measure6	missing colour pictures	BOX+deg=6+gap=2	a	42	0	1	0	41	0.000	0.000	0.000	236.4	236.4
measure6	missing colour pictures	BOX+deg=6+gap=2	b	42	0	40	0	0	0.216	0.229	0.236	668.0	668.0
measure6	missing colour pictures	BOX+deg=6+gap=2	c	42	0	40	0	0	0.251	0.286	0.309	621.8	621.8
measure6	missing colour pictures	BOX+deg=6+gap=3	a	42	0	1	0	41	0.000	0.000	0.000	226.4	226.4
measure6	missing colour pictures	BOX+deg=6+gap=3	b	42	0	40	0	0	0.101	0.120	0.152	582.1	582.1
measure6	missing colour pictures	BOX+deg=6+gap=3	c	42	0	40	0	0	0.070	0.132	0.159	544.9	544.9
measure6	missing colour pictures	BOX+deg=6+gap=7	a	42	0	1	0	41	0.000	0.000	0.000	222.2	222.2
measure6	missing colour pictures	BOX+deg=6+gap=7	b	42	0	41	0	0	0.151	0.170	0.209	412.2	412.2
measure6	missing colour pictures	BOX+deg=6+gap=7	c	42	0	41	0	0	0.177	0.210	0.255	375.9	375.9
measure6	missing colour pictures	H_6_230_0.3_9_30_0.3_0+gap=2	a	42	38	1	0	3	0.000	0.000	0.000	248.3	103.6
measure6	missing colour pictures	H_6_230_0.3_9_30_0.3_0+gap=2	b	42	1	20	0	0	0.190	0.398	0.415	193.7	199.8
measure6	missing colour pictures	H_6_230_0.3_9_30_0.3_0+gap=2	c	42	1	20	0	0	0.206	0.347	0.401	217.5	221.0
measure6	missing colour pictures	H_6_230_0.3_9_30_0.3_0+gap=3	a	42	38	1	0	3	0.000	0.000	0.000	249.1	98.7
measure6	missing colour pictures	H_6_230_0.3_9_30_0.3_0+gap=3	b	42	0	28	0	0	0.128	0.176	0.183	108.0	108.0
measure6	missing colour pictures	H_6_230_0.3_9_30_0.3_0+gap=3	c	42	0	28	0	0	0.200	0.257	0.266	132.0	132.0
measure6	missing colour pictures	H_6_230_0.3_9_30_0.3_0+gap=7	a	42	38	1	0	3	0.000	0.000	0.000	235.0	122.6
measure6	missing colour pictures	H_6_230_0.3_9_30_0.3_0+gap=7	b	42	0	36	0	0	0.138	0.177	0.201	123.3	123.3
measure6	missing colour pictures	H_6_230_0.3_9_30_0.3_0+gap=7	c	42	0	36	0	0	0.115	0.150	0.200	130.4	130.4
measure6	missing colour pictures	SC2W+gap=2	a	42	0	5	1	7	0.775	1.316	1.872	35.1	35.1
measure6	missing colour pictures	SC2W+gap=2	b	42	1	7	0	0	0.024	0.026	0.036	46.6	46.9
measure6	missing colour pictures	SC2W+gap=2	c	42	1	7	0	0	0.034	0.050	0.055	45.3	44.9
measure6	missing colour pictures	SC2W+gap=3	a	42	0	5	1	12	1.057	1.748	2.106	34.8	34.8
measure6	missing colour pictures	SC2W+gap=3	b	42	0	7	0	0	0.019	0.043	0.044	39.1	39.1
measure6	missing colour pictures	SC2W+gap=3	c	42	0	7	0	0	0.034	0.060	0.060	43.8	43.8
measure6	missing colour pictures	SC2W+gap=7	a	42	0	5	1	12	1.090	1.749	2.236	44.2	44.2
measure6	missing colour pictures	SC2W+gap=7	b	42	0	6	0	0	0.048	0.062	0.073	34.0	34.0
measure6	missing colour pictures	SC2W+gap=7	c	42	0	6	0	0	0.061	0.076	0.091	23.4	23.4
measure6	missing colour pictures	SLE+gap=2	a	42	0	40	39	41	56.661	69.809	69.991	96.5	96.5
measure6	missing colour pictures	SLE+gap=2	b	42	41	1	0	0	0.000	0.000	0.000	265.7	63.5
measure6	missing colour pictures	SLE+gap=2	c	42	41	1	0	0	0.000	0.000	0.000	232.6	55.0
measure6	missing colour pictures	SLE+gap=3	a	42	0	41	40	41	57.452	69.765	69.975	88.5	88.5
measure6	missing colour pictures	SLE+gap=3	b	42	0	28	0	0	0.371	0.465	0.543	88.6	88.6
measure6	missing colour pictures	SLE+gap=3	c	42	0	28	0	0	0.489	0.632	0.725	102.0	102.0
measure6	missing colour pictures	SLE+gap=7	a	42	0	42	41	41	56.248	69.683	69.989	97.9	97.9
measure6	missing colour pictures	SLE+gap=7	b	42	0	36	0	0	0.203	0.364	0.475	82.9	82.9
measure6	missing colour pictures	SLE+gap=7	c	42	0	36	0	0	0.243	0.455	0.600	87.9	87.9
measure6	missing colour pictures	SLO+gap=2	a	42	38	2	1	3	5.403	0.000	10.806	318.6	124.9
measure6	missing colour pictures	SLO+gap=2	b	42	1	20	0	0	0.225	0.284	0.295	193.3	199.3
measure6	missing colour pictures	SLO+gap=2	c	42	1	20	0	0	0.223	0.306	0.314	198.4	198.5
measure6	missing colour pictures	SLO+gap=3	a	42	38	2	1	3	5.397	0.000	10.795	366.8	108.5
measure6	missing colour pictures	SLO+gap=3	b	42	0	28	0	0	0.161	0.215	0.221	113.7	113.7
measure6	missing colour pictures	SLO+gap=3	c	42	0	28	0	0	0.144	0.236	0.264	122.7	122.7
measure6	missing colour pictures	SLO+gap=7	a	42	38	2	1	3	5.403	0.000	10.806	396.0	104.4
measure6	missing colour pictures	SLO+gap=7	b	42	0	36	0	0	0.151	0.191	0.197	110.1	110.1
measure6	missing colour pictures	SLO+gap=7	c	42	0	36	0	0	0.135	0.178	0.194	127.8	127.8
measure6	missing colour pictures	SLU+gap=2	a	42	0	37	36	41	61.579	69.830	69.999	112.8	112.8
measure6	missing colour pictures	SLU+gap=2	b	42	38	1	0	0	0.000	0.000	0.000	375.0	68.2
measure6	missing colour pictures	SLU+gap=2	c	42	38	1	0	0	0.000	0.000	0.000	387.9	76.4
measure6	missing colour pictures	SLU+gap=3	a	42	0	37	36	41	61.522	69.833	69.999	98.2	98.2
measure6	missing colour pictures	SLU+gap=3	b	42	0	22	0	0	0.191	0.231	0.232	81.7	81.7
measure6	missing colour pictures	SLU+gap=3	c	42	0	22	0	0	0.175	0.285	0.291	77.1	77.1
measure6	missing colour pictures	SLU+gap=7	a	42	0	37	36	41	61.432	69.815	69.999	109.0	109.0
measure6	missing colour pictures	SLU+gap=7	b	42	0	36	0	0	0.195	0.248	0.255	62.0	62.0
measure6	missing colour pictures	SLU+gap=7	c	42	0	36	0	0	0.202	0.275	0.297	85.9	85.9
measure7	start while turning	H_-10_250_0.45_10_30_0.4_1	a	60	40	16	15	19	69.772	74.268	74.491	329.2	214.2
measure7	start while turning	H_-10_250_0.45_10_30_0.4_1	b	60	47	7	0	0	0.116	0.176	0.183	1140.9	309.6
measure7	start while turning	H_-10_250_0.45_10_30_0.4_1	c	60	47	7	0	0	0.122	0.176	0.194	1063.6	345.6
measure7	start while turning	H_-12_220_0.3_9_40_0.4_1	a	60	42	18	17	17	47.596	69.605	69.992	214.0	96.9
measure7	start while turning	H_-12_220_0.3_9_40_0.4_1	b	60	51	6	0	0	0.210	0.267	0.289	377.4	176.1
measure7	start while turning	H_-12_220_0.3_9_40_0.4_1	c	60	51	6	0	0	0.218	0.308	0.338	421.0	126.7
measure7	no texture	H_-4_250_0.12_9_30_0.3_1	a	60	21	17	16	38	63.884	74.062	74.636	175.8	143.9
measure7	no texture	H_-4_250_0.12_9_30_0.3_1	b	60	59	1	0	0	0.000	0.000	0.000	600.7	159.1
measure7	no texture	H_-4_250_0.12_9_30_0.3_1	c	60	59	1	0	0	0.000	0.000	0.000	607.9	51.5
measure7	centred round part	H_-5_290_0.3_8_0_0.5_1	a	60	7	10	9	52	66.226	72.778	73.329	252.9	249.3
measure7	centred round part	H_-5_290_0.3_8_0_0.5_1	b	60	0	60	0	0	0.207	0.340	0.355	348.2	348.2
measure7	centred round part	H_-5_290_0.3_8_0_0.5_1	c	60	0	60	0	0	0.273	0.476	0.492	378.8	378.8
measure7	plain object with print	H_-6_210_0.3_11_30_0.3_2	a	60	0	39	38	59	31.317	52.343	54.342	77.0	77.0
measure7	plain object with print	H_-6_210_0.3_11_30_0.3_2	b	60	0	34	0	0	0.140	0.541	0.583	56.0	56.0
measure7	plain object with print	H_-6_210_0.3_11_30_0.3_2	c	60	0	34	0	0	0.143	0.496	0.551	56.3	56.3
measure7	no texture	H_-7_260_0.2_9_-40_0.3_2	a	60	47	1	0	12	0.000	0.000	0.000	573.3	133.1
measure7	no texture	H_-7_260_0.2_9_-40_0.3_2	b	60	0	34	0	0	0.356	0.528	0.538	179.6	179.6
measure7	no texture	H_-7_260_0.2_9_-40_0.3_2	c	60	0	34	0	0	0.425	0.609	0.627	174.9	174.9
measure7	plain object with print	H_-7_280_0.35_9_70_0.4_1	a	60	43	16	15	16	76.208	97.343	98.091	1094.4	290.4
measure7	plain object with print	H_-7_280_0.35_9_70_0.4_1	b	60	0	59	0	0	0.600	0.735	0.886	262.4	262.4
measure7	plain object with print	H_-7_280_0.35_9_70_0.4_1	c	60	0	57	0	0	0.716	0.926	1.069	309.4	309.4
measure7	plain object with print	H_-8_230_0.25_8_25_0.2_0	a	60	41	15	13	17	18.428	40.157	44.581	199.9	149.3
measure7	plain object with print	H_-8_230_0.25_8_25_0.2_0	b	60	0	60	0	0	0.425	0.768	0.877	102.0	102.0
measure7	plain object with print	H_-8_230_0.25_8_25_0.2_0	c	60	0	60	0	0	0.544	0.965	1.104	99.9	99.9
measure7	plain object with print	H_-8_240_0.22_13_35_0.3_2	a	60	26	17	16	33	62.240	74.656	75.647	119.3	113.4
measure7	plain object with print	H_-8_240_0.22_13_35_0.3_2	b	60	45	7	0	0	0.041	0.087	0.117	643.6	235.0
measure7	plain object with print	H_-8_240_0.22_13_35_0.3_2	c	60	45	7	0	0	0.089	0.148	0.171	642.3	225.8
measure7	plain object with print	H_-9_220_0.3_10_55_0.2_0	a	60	36	24	23	23	45.616	69.214	69.984	284.5	88.0
measure7	plain object with print	H_-9_220_0.3_10_55_0.2_0	b	60	0	60	0	0	0.634	1.144	1.326	80.6	80.6
measure7	plain object with print	H_-9_220_0.3_10_55_0.2_0	c	60	0	60	0	0	0.743	1.372	1.578	104.9	104.9
measure7	plain object with print	H_1.5_240_0.25_9_60_0.3_0	a	60	51	1	0	6	0.000	0.000	0.000	591.5	114.0
measure7	plain object with print	H_1.5_240_0.25_9_60_0.3_0	b	60	0	58	0	0	0.101	0.227	0.295	96.6	96.6
measure7	plain object with print	H_1.5_240_0.25_9_60_0.3_0	c	60	0	59	0	0	0.186	0.394	0.466	107.3	107.3
measure7	start while turning	H_10_240_0.5_8_35_0.3_2	a	60	54	3	2	5	56.854	56.854	61.983	290.1	160.2
measure7	start while turning	H_10_240_0.5_8_35_0.3_2	b	60	0	31	0	0	0.181	0.430	0.451	116.2	116.2
measure7	start while turning	H_10_240_0.5_8_35_0.3_2	c	60	0	30	0	0	0.209	0.426	0.448	120.7	120.7
measure7	start while turning	H_10_300_0.35_12_50_0.4_0	a	60	31	20	19	28	115.021	125.643	126.012	680.0	296.8
measure7	start while turning	H_10_300_0.35_12_50_0.4_0	b	60	59	1	0	0	0.000	0.000	0.000	1637.1	133.6
measure7	start while turning	H_10_300_0.35_12_50_0.4_0	c	60	59	1	0	0	0.000	0.000	0.000	1688.7	118.8
measure7	start while turning	H_11_235_0.35_6_50_0.3_0	a	60	56	2	1	3	27.668	0.000	55.335	559.8	241.3
measure7	start while turning	H_11_235_0.35_6_50_0.3_0	b	60	0	60	0	0	0.139	0.255	0.329	122.1	122.1
measure7	start while turning	H_11_235_0.35_6_50_0.3_0	c	60	0	60	0	0	0.158	0.321	0.416	117.6	117.6
measure7	start while turning	H_12_220_0.5_8_40_0.2_0	a	60	45	15	14	14	42.169	55.682	59.004	277.8	104.0
measure7	start while turning	H_12_220_0.5_8_40_0.2_0	b	60	0	60	0	0	0.473	0.964	1.069	66.9	66.9
measure7	start while turning	H_12_220_0.5_8_40_0.2_0	c	60	0	60	0	0	0.449	1.046	1.193	71.6	71.6
measure7	start while turning	H_12_240_0.25_10_20_0.3_0	a	60	36	18	17	23	63.511	75.811	75.987	170.3	149.3
measure7	start while turning	H_12_240_0.25_10_20_0.3_0	b	60	30	18	0	0	0.219	0.275	0.313	618.8	277.2
measure7	start while turning	H_12_240_0.25_10_20_0.3_0	c	60	31	18	0	0	0.277	0.379	0.397	676.0	298.2
measure7	start while turning	H_14_230_0.35_9_25_0.3_0	a	60	53	5	4	6	45.627	51.988	53.969	265.1	138.3
measure7	start while turning	H_14_230_0.35_9_25_0.3_0	b	60	17	37	0	0	0.187	0.303	0.363	276.1	207.0
measure7	start while turning	H_14_230_0.35_9_25_0.3_0	c	60	16	37	0	0	0.556	0.779	0.875	253.4	198.2
measure7	plain object with print	H_2_250_0.3_9_20_0.5_2	a	60	0	6	5	58	23.872	31.640	35.831	34.8	34.8
measure7	plain object with print	H_2_250_0.3_9_20_0.5_2	b	60	1	33	0	0	0.133	0.252	0.283	164.7	165.1
measure7	plain object with print	H_2_250_0.3_9_20_0.5_2	c	60	0	35	0	0	0.205	0.348	0.676	138.2	138.2
measure7	plain object with print	H_3_230_0.25_9_40_0.3_0	a	60	20	16	15	38	30.898	50.720	53.868	167.3	136.4
measure7	plain object with print	H_3_230_0.25_9_40_0.3_0	b	60	0	60	0	0	0.162	0.217	0.247	99.7	99.7
measure7	plain object with print	H_3_230_0.25_9_40_0.3_0	c	60	0	60	0	0	0.230	0.281	0.299	92.9	92.9
measure7	plain object with print	H_4_320_0.4_9_55_0.3_2	a	60	0	1	0	59	0.000	0.000	0.000	64.6	64.6
measure7	plain object with print	H_4_320_0.4_9_55_0.3_2	b	60	0	35	0	0	0.258	0.407	0.450	449.1	449.1
measure7	plain object with print	H_4_320_0.4_9_55_0.3_2	c	60	0	35	0	0	0.433	0.583	0.623	409.8	409.8
measure7	plain object with print	H_5_230_0.22_10_50_0.4_1	a	60	37	16	15	22	24.114	48.063	51.941	536.2	193.9
measure7	plain object with print	H_5_230_0.22_10_50_0.4_1	b	60	0	60	0	0	0.399	0.602	0.641	136.1	136.1
measure7	plain object with print	H_5_230_0.22_10_50_0.4_1	c	60	0	60	0	0	0.573	0.845	0.896	153.6	153.6
measure7	no texture	H_5_280_0.2_12_30_0.5_0	a	60	4	20	19	55	77.171	87.099	87.238	281.1	274.1
measure7	no texture	H_5_280_0.2_12_30_0.5_0	b	60	0	60	0	0	0.382	0.642	0.672	596.4	596.4
measure7	no texture	H_5_280_0.2_12_30_0.5_0	c	60	0	60	0	0	0.408	0.719	0.748	543.3	543.3
measure7	plain object with print	H_6_200_0.25_12_15_0.2_2	a	60	0	35	34	59	45.059	59.752	61.886	85.0	85.0
measure7	plain object with print	H_6_200_0.25_12_15_0.2_2	b	60	0	30	0	0	0.207	0.501	0.544	54.1	54.1
measure7	plain object with print	H_6_200_0.25_12_15_0.2_2	c	60	0	30	0	0	0.216	0.564	0.616	50.8	50.8
measure7	centred round part	H_6_230_0.2_10_0_0.3_1	a	60	17	13	12	42	62.378	71.973	72.033	122.2	108.9
measure7	centred round part	H_6_230_0.2_10_0_0.3_1	b	60	0	53	0	0	0.195	0.348	0.450	152.8	152.8
measure7	centred round part	H_6_230_0.2_10_0_0.3_1	c	60	0	53	0	0	0.229	0.387	0.464	152.3	152.3
measure7	no texture	H_6_240_0.18_10_20_0.3_0	a	60	13	18	17	46	63.770	76.201	76.360	146.2	146.0
measure7	no texture	H_6_240_0.18_10_20_0.3_0	b	60	0	60	0	0	0.298	0.557	0.611	212.5	212.5
measure7	no texture	H_6_240_0.18_10_20_0.3_0	c	60	0	60	0	0	0.376	0.751	0.815	179.2	179.2
measure7	plain object with print	H_6_350_0.6_7_-30_0.2_1	a	60	0	1	0	58	0.000	0.000	0.000	52.3	52.3
measure7	plain object with print	H_6_350_0.6_7_-30_0.2_1	b	60	0	60	0	0	0.670	1.335	1.393	493.2	493.2
measure7	plain object with print	H_6_350_0.6_7_-30_0.2_1	c	60	0	60	0	0	0.706	1.489	1.501	459.1	459.1
measure7	no texture	H_7_215_0.18_9_35_0.2_0	a	60	7	50	49	52	64.824	69.902	69.994	110.5	109.6
measure7	no texture	H_7_215_0.18_9_35_0.2_0	b	60	0	60	0	0	0.463	0.565	0.606	93.0	93.0
measure7	no texture	H_7_215_0.18_9_35_0.2_0	c	60	0	60	0	0	0.684	0.935	1.089	87.0	87.0
measure7	no texture	H_7_225_0.15_10_45_0.2_0	a	60	42	16	15	17	26.346	50.266	52.651	345.3	135.8
measure7	no texture	H_7_225_0.15_10_45_0.2_0	b	60	59	1	0	0	0.000	0.000	0.000	439.4	59.1
measure7	no texture	H_7_225_0.15_10_45_0.2_0	c	60	59	1	0	0	0.000	0.000	0.000	378.2	64.6
measure7	plain object with print	H_7_260_0.4_7_10_0.2_0	a	60	21	15	14	38	65.948	74.277	74.369	180.8	164.2
measure7	plain object with print	H_7_260_0.4_7_10_0.2_0	b	60	0	60	0	0	0.096	0.178	0.194	169.2	169.2
measure7	plain object with print	H_7_260_0.4_7_10_0.2_0	c	60	0	60	0	0	0.108	0.203	0.238	147.8	147.8
measure7	no texture	H_8_215_0.16_8_10_0.3_1	a	60	0	43	42	59	44.762	68.899	69.946	106.8	106.8
measure7	no texture	H_8_215_0.16_8_10_0.3_1	b	60	56	3	0	0	0.033	0.033	0.064	240.6	118.6
measure7	no texture	H_8_215_0.16_8_10_0.3_1	c	60	56	4	0	0	0.039	0.043	0.043	183.6	122.1
measure7	plain object with print	H_8_260_0.28_11_-40_0.3_2	a	60	32	15	14	27	65.184	75.612	75.636	753.2	193.4
measure7	plain object with print	H_8_260_0.28_11_-40_0.3_2	b	60	32	12	0	0	0.209	0.402	0.452	1109.7	295.9
measure7	plain object with print	H_8_260_0.28_11_-40_0.3_2	c	60	32	12	0	0	0.318	0.621	0.696	1056.4	236.4
measure7	plain object with print	H_8_300_0.5_8_40_0.3_0	a	60	24	22	21	35	100.803	107.670	108.257	392.0	302.9
measure7	plain object with print	H_8_300_0.5_8_40_0.3_0	b	60	0	60	0	0	0.161	0.250	0.272	361.2	361.2
measure7	plain object with print	H_8_300_0.5_8_40_0.3_0	c	60	0	60	0	0	0.134	0.228	0.253	303.8	303.8
measure7	plain object with print	H_8_330_0.4_8_40_0.2_0	a	60	0	1	0	58	0.000	0.000	0.000	55.1	55.1
measure7	plain object with print	H_8_330_0.4_8_40_0.2_0	b	60	0	60	0	0	0.229	0.470	0.511	481.6	481.6
measure7	plain object with print	H_8_330_0.4_8_40_0.2_0	c	60	0	60	0	0	0.445	0.969	1.016	412.0	412.0
measure7	no texture	H_9_230_0.2_11_30_0.4_1	a	60	52	4	3	7	39.173	43.064	45.996	249.9	133.5
measure7	no texture	H_9_230_0.2_11_30_0.4_1	b	60	56	3	0	0	0.066	0.066	0.125	621.5	261.1
measure7	no texture	H_9_230_0.2_11_30_0.4_1	c	60	56	3	0	0	0.099	0.099	0.115	504.2	229.5
measure7	plain object with print	H_9_250_0.35_8_60_0.3_1	a	60	54	4	3	5	59.847	61.689	64.960	730.3	200.7
measure7	plain object with print	H_9_250_0.35_8_60_0.3_1	b	60	28	26	0	0	0.319	0.492	0.520	852.5	228.4
measure7	plain object with print	H_9_250_0.35_8_60_0.3_1	c	60	28	26	0	0	0.492	0.665	0.701	686.2	200.4
measure7	plain object with print	H_9_270_0.3_7_45_0.3_0	a	60	42	9	8	17	53.686	62.591	71.264	545.1	219.2
measure7	plain object with print	H_9_270_0.3_7_45_0.3_0	b	60	0	60	0	0	0.249	0.505	0.522	288.2	288.2
measure7	plain object with print	H_9_270_0.3_7_45_0.3_0	c	60	0	60	0	0	0.398	0.966	0.994	211.9	211.9
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=100	a	30	25	4	3	4	4.692	6.269	9.497	395.4	150.4
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=100	b	30	16	8	0	5	0.048	0.067	0.136	250.2	125.8
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=100	c	30	16	8	0	5	0.080	0.114	0.160	243.3	138.5
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=150	a	30	25	4	3	4	4.692	6.269	9.497	391.1	134.4
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=150	b	30	19	9	0	2	0.057	0.081	0.160	225.5	113.0
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=150	c	30	20	9	0	1	0.078	0.096	0.206	334.2	91.9
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=330	a	30	25	4	3	4	4.692	6.269	9.497	399.8	119.7
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=330	b	30	10	19	10	11	40.411	40.522	40.541	91.2	92.0
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=330	c	30	10	19	10	11	40.403	40.505	40.513	126.7	130.7
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=100	a	30	25	4	3	4	4.692	6.269	9.497	346.8	121.4
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=100	b	30	8	19	11	13	40.422	40.535	40.555	94.2	114.7
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=100	c	30	8	19	11	13	40.399	40.515	40.523	102.7	137.9
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=150	a	30	25	4	3	4	4.692	6.269	9.497	334.7	161.8
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=150	b	30	10	20	11	11	40.409	40.539	40.560	97.3	115.0
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=150	c	30	10	20	11	11	40.397	40.535	40.543	103.9	120.7
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=330	a	30	25	4	3	4	4.692	6.269	9.497	308.5	122.8
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=330	b	30	10	20	11	11	40.409	40.539	40.560	91.8	102.5
open	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=330	c	30	10	20	11	11	40.397	40.535	40.543	112.2	119.3
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-15+period=100	a	30	28	1	0	1	0.000	0.000	0.000	349.2	85.8
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-15+period=100	b	30	21	8	0	0	0.037	0.068	0.076	360.8	94.4
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-15+period=100	c	30	21	8	0	0	0.054	0.077	0.082	368.4	100.8
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-15+period=150	a	30	28	1	0	1	0.000	0.000	0.000	390.1	136.8
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-15+period=150	b	30	21	9	0	0	0.042	0.077	0.090	510.5	108.7
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-15+period=150	c	30	21	9	0	0	0.155	0.223	0.250	517.1	94.0
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-15+period=330	a	30	28	1	0	1	0.000	0.000	0.000	348.3	88.9
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-15+period=330	b	30	21	9	0	0	0.042	0.077	0.090	537.7	118.3
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-15+period=330	c	30	21	9	0	0	0.155	0.223	0.250	516.0	92.9
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-16+period=100	a	30	28	1	0	1	0.000	0.000	0.000	345.4	132.4
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-16+period=100	b	30	21	8	0	0	0.037	0.068	0.076	193.2	127.0
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-16+period=100	c	30	21	8	0	0	0.054	0.077	0.082	118.7	96.2
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-16+period=150	a	30	28	1	0	1	0.000	0.000	0.000	368.4	112.5
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-16+period=150	b	30	21	9	0	0	0.042	0.077	0.090	122.4	105.9
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-16+period=150	c	30	21	9	0	0	0.155	0.223	0.250	190.7	130.8
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-16+period=330	a	30	28	1	0	1	0.000	0.000	0.000	365.9	123.6
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-16+period=330	b	30	21	9	0	0	0.042	0.077	0.090	163.4	92.2
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-16+period=330	c	30	21	9	0	0	0.155	0.223	0.250	169.2	101.0
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-17+period=100	a	30	28	1	0	1	0.000	0.000	0.000	381.1	85.0
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-17+period=100	b	30	21	8	0	0	0.037	0.068	0.076	140.0	122.5
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-17+period=100	c	30	21	8	0	0	0.054	0.077	0.082	157.0	142.2
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-17+period=150	a	30	28	1	0	1	0.000	0.000	0.000	322.7	90.3
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-17+period=150	b	30	21	9	0	0	0.042	0.077	0.090	133.1	112.5
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-17+period=150	c	30	21	9	0	0	0.155	0.223	0.250	205.0	168.5
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-17+period=330	a	30	28	1	0	1	0.000	0.000	0.000	338.4	129.3
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-17+period=330	b	30	21	9	0	0	0.042	0.077	0.090	134.4	99.6
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-17+period=330	c	30	21	9	0	0	0.155	0.223	0.250	143.1	123.2
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-19+period=100	a	30	28	1	0	1	0.000	0.000	0.000	340.7	82.8
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-19+period=100	b	30	21	8	0	0	0.037	0.068	0.076	110.2	109.3
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-19+period=100	c	30	21	8	0	0	0.054	0.077	0.082	164.7	148.9
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-19+period=150	a	30	28	1	0	1	0.000	0.000	0.000	322.1	121.5
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-19+period=150	b	30	21	9	0	0	0.042	0.077	0.090	95.4	91.8
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-19+period=150	c	30	21	9	0	0	0.155	0.223	0.250	169.9	163.1
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-19+period=330	a	30	28	1	0	1	0.000	0.000	0.000	315.6	126.2
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-19+period=330	b	30	21	9	0	0	0.042	0.077	0.090	151.1	136.3
open	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-19+period=330	c	30	21	9	0	0	0.155	0.223	0.250	174.4	129.7
review	static object (stops)	BOX+deg=7+dist=300+run=9+stop=4	a	30	0	1	0	29	0.000	0.000	0.000	290.8	290.8
review	static object (stops)	BOX+deg=7+dist=300+run=9+stop=4	b	30	0	20	0	0	0.107	0.336	0.345	361.8	361.8
review	static object (stops)	BOX+deg=7+dist=300+run=9+stop=4	c	30	0	20	0	0	0.129	0.459	0.470	411.6	411.6
review	static object (stops)	BOX+deg=8+dist=280+run=8+stop=4	a	30	0	1	0	29	0.000	0.000	0.000	240.8	240.8
review	static object (stops)	BOX+deg=8+dist=280+run=8+stop=4	b	30	0	21	0	0	0.120	0.146	0.149	386.6	386.6
review	static object (stops)	BOX+deg=8+dist=280+run=8+stop=4	c	30	0	21	0	0	0.148	0.212	0.222	459.5	459.5
review	static object (stops)	BOX+deg=8+dist=300+run=7+stop=3	a	30	0	1	0	29	0.000	0.000	0.000	322.2	322.2
review	static object (stops)	BOX+deg=8+dist=300+run=7+stop=3	b	30	0	21	0	0	0.171	0.222	0.223	548.1	548.1
review	static object (stops)	BOX+deg=8+dist=300+run=7+stop=3	c	30	0	21	0	0	0.219	0.309	0.311	511.1	511.1
review	static object (stops)	BOX+deg=8+dist=300+run=9+stop=4	a	30	0	5	4	29	58.034	62.992	69.617	257.8	257.8
review	static object (stops)	BOX+deg=8+dist=300+run=9+stop=4	b	30	0	21	0	0	0.164	0.197	0.201	462.8	462.8
review	static object (stops)	BOX+deg=8+dist=300+run=9+stop=4	c	30	0	21	0	0	0.201	0.257	0.259	432.1	432.1
review	centred round part	H_-5_280_0.3_9_0_0.3_0+off=0+desk=0.3	a	16	0	1	0	15	0.000	0.000	0.000	41.7	41.7
review	centred round part	H_-5_280_0.3_9_0_0.3_0+off=0+desk=0.3	b	16	0	16	0	0	0.102	0.129	0.134	358.2	358.2
review	centred round part	H_-5_280_0.3_9_0_0.3_0+off=0+desk=0.3	c	16	0	16	0	0	0.107	0.146	0.164	377.6	377.6
review	plain object with print	H_4_230_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.1+first=47	a	16	0	10	9	15	17.843	25.325	28.069	121.0	121.0
review	plain object with print	H_4_230_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.1+first=47	b	16	0	16	0	0	0.279	0.333	0.346	99.0	99.0
review	plain object with print	H_4_230_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.1+first=47	c	16	0	16	0	0	0.291	0.350	0.365	99.9	99.9
review	plain object with print	H_4_250_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.2	a	16	0	1	0	15	0.000	0.000	0.000	181.5	181.5
review	plain object with print	H_4_250_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.2	b	16	0	16	0	0	0.259	0.315	0.337	168.9	168.9
review	plain object with print	H_4_250_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.2	c	16	0	16	0	0	0.251	0.329	0.349	168.0	168.0
review	plain object with print	H_4_270_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.3+first=31	a	16	0	1	0	15	0.000	0.000	0.000	36.4	36.4
review	plain object with print	H_4_270_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.3+first=31	b	16	0	16	0	0	0.173	0.267	0.312	311.2	311.2
review	plain object with print	H_4_270_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.3+first=31	c	16	0	16	0	0	0.176	0.259	0.305	250.9	250.9
review	repeating print, covered	H_5_230_0.5_8_40_0.3_0+repeat=3+covered=8-9	a	30	23	5	4	6	4.902	9.816	20.629	312.8	130.4
review	repeating print, covered	H_5_230_0.5_8_40_0.3_0+repeat=3+covered=8-9	b	30	19	7	0	0	0.027	0.035	0.038	298.2	188.2
review	repeating print, covered	H_5_230_0.5_8_40_0.3_0+repeat=3+covered=8-9	c	30	19	7	0	0	0.051	0.079	0.096	258.8	147.2
review	repeating print, covered	H_5_230_0.5_8_40_0.3_0+shape=1+repeat=3+around=1+covered=10-11	a	30	21	5	4	8	4.879	9.783	21.748	269.2	98.2
review	repeating print, covered	H_5_230_0.5_8_40_0.3_0+shape=1+repeat=3+around=1+covered=10-11	b	30	19	9	0	0	0.034	0.074	0.094	441.0	83.0
review	repeating print, covered	H_5_230_0.5_8_40_0.3_0+shape=1+repeat=3+around=1+covered=10-11	c	30	19	9	0	0	0.048	0.135	0.158	689.0	154.6
review	repeating print, covered	H_5_230_0.5_9_40_0.3_0+repeat=3+covered=8-9	a	30	8	17	16	21	30.361	49.323	52.868	137.1	126.5
review	repeating print, covered	H_5_230_0.5_9_40_0.3_0+repeat=3+covered=8-9	b	30	19	7	0	0	0.050	0.056	0.065	383.0	173.7
review	repeating print, covered	H_5_230_0.5_9_40_0.3_0+repeat=3+covered=8-9	c	30	19	7	0	0	0.086	0.126	0.128	515.9	125.7
review	static object (stops)	H_5_250_0.4_9_40_0.3_2+shape=1+desk=0.4+run=10+stop=100	a	26	19	1	0	6	0.000	0.000	0.000	491.6	40.2
review	static object (stops)	H_5_250_0.4_9_40_0.3_2+shape=1+desk=0.4+run=10+stop=100	b	26	0	11	0	0	0.055	0.104	0.120	84.2	84.2
review	static object (stops)	H_5_250_0.4_9_40_0.3_2+shape=1+desk=0.4+run=10+stop=100	c	26	0	11	0	0	0.117	0.186	0.220	89.1	89.1
review	covered	H_6_230_0.4_9_30_0.3_0+covered=2-3	a	32	31	1	0	0	0.000	0.000	0.000	305.9	90.9
review	covered	H_6_230_0.4_9_30_0.3_0+covered=2-3	b	32	4	28	0	0	0.210	0.278	0.312	114.9	114.9
review	covered	H_6_230_0.4_9_30_0.3_0+covered=2-3	c	32	4	28	0	0	0.255	0.315	0.358	117.7	117.7
review	repeating print, covered	H_6_240_0.5_8_40_0.3_0+shape=1+repeat=2+around=1+covered=9-11	a	30	22	4	3	7	18.410	22.193	25.888	387.2	141.6
review	repeating print, covered	H_6_240_0.5_8_40_0.3_0+shape=1+repeat=2+around=1+covered=9-11	b	30	29	1	0	0	0.000	0.000	0.000	1027.1	134.9
review	repeating print, covered	H_6_240_0.5_8_40_0.3_0+shape=1+repeat=2+around=1+covered=9-11	c	30	29	1	0	0	0.000	0.000	0.000	1053.4	56.4
review	covered	H_6_250_0.4_9_30_0.3_0+shape=1+scale=0.86+desk=0.5+covered=2-3	a	32	17	1	0	14	0.000	0.000	0.000	113.7	31.0
review	covered	H_6_250_0.4_9_30_0.3_0+shape=1+scale=0.86+desk=0.5+covered=2-3	b	32	4	28	0	0	0.264	0.949	1.092	300.7	300.7
review	covered	H_6_250_0.4_9_30_0.3_0+shape=1+scale=0.86+desk=0.5+covered=2-3	c	32	4	28	0	0	0.332	1.099	1.270	252.3	252.3
review	centred round part	H_6_270_0.3_9_0_0.3_0+off=0+clutter=1	a	16	0	1	0	15	0.000	0.000	0.000	135.8	135.8
review	centred round part	H_6_270_0.3_9_0_0.3_0+off=0+clutter=1	b	16	0	16	0	0	0.096	0.191	0.267	272.8	272.8
review	centred round part	H_6_270_0.3_9_0_0.3_0+off=0+clutter=1	c	16	0	16	0	0	0.130	0.275	0.387	261.7	261.7
review	centred round part	H_6_300_0.3_9_0_0.3_0+off=0	a	16	0	1	0	15	0.000	0.000	0.000	118.8	118.8
review	centred round part	H_6_300_0.3_9_0_0.3_0+off=0	b	16	0	16	0	0	0.123	0.219	0.237	517.9	517.9
review	centred round part	H_6_300_0.3_9_0_0.3_0+off=0	c	16	0	16	0	0	0.150	0.313	0.335	424.7	424.7
review	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-13	a	32	27	4	3	4	4.692	6.269	9.497	444.3	129.5
review	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-13	b	32	21	9	0	0	0.057	0.081	0.160	543.3	82.4
review	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-13	c	32	21	9	0	0	0.078	0.096	0.206	465.2	119.1
review	repeating print, covered	H_7_260_0.45_8_20_0.3_0+shape=2+repeat=2+covered=12-15	a	32	17	2	1	14	37.685	0.000	75.371	294.0	230.5
review	repeating print, covered	H_7_260_0.45_8_20_0.3_0+shape=2+repeat=2+covered=12-15	b	32	19	11	0	0	0.072	0.109	0.110	859.0	152.7
review	repeating print, covered	H_7_260_0.45_8_20_0.3_0+shape=2+repeat=2+covered=12-15	c	32	20	11	0	0	0.101	0.125	0.156	776.7	143.2
review	static object (stops)	H_7_280_0.5_9_25_0.3_2+desk=0.6+run=9+stop=100	a	26	0	1	0	25	0.000	0.000	0.000	41.4	41.4
review	static object (stops)	H_7_280_0.5_9_25_0.3_2+desk=0.6+run=9+stop=100	b	26	0	10	0	0	0.064	0.088	0.089	173.6	173.6
review	static object (stops)	H_7_280_0.5_9_25_0.3_2+desk=0.6+run=9+stop=100	c	26	0	10	0	0	0.067	0.108	0.121	188.3	188.3
review	static object (stops)	H_8.5_320_0.5_9_57_0.3_2+scale=1.24+desk=0.5+run=15+stop=100	a	26	13	1	0	12	0.000	0.000	0.000	1015.6	52.5
review	static object (stops)	H_8.5_320_0.5_9_57_0.3_2+scale=1.24+desk=0.5+run=15+stop=100	b	26	0	16	0	0	0.103	0.183	0.195	251.7	251.7
review	static object (stops)	H_8.5_320_0.5_9_57_0.3_2+scale=1.24+desk=0.5+run=15+stop=100	c	26	0	16	0	0	0.121	0.216	0.228	324.8	324.8
review	static object (stops)	H_8.5_320_0.5_9_57_0.3_2+shape=1+scale=1.24+desk=0.5+run=15+stop=100	a	20	14	1	0	5	0.000	0.000	0.000	1913.5	55.0
review	static object (stops)	H_8.5_320_0.5_9_57_0.3_2+shape=1+scale=1.24+desk=0.5+run=15+stop=100	b	20	0	16	0	0	0.076	0.106	0.124	238.0	238.0
review	static object (stops)	H_8.5_320_0.5_9_57_0.3_2+shape=1+scale=1.24+desk=0.5+run=15+stop=100	c	20	0	16	0	0	0.078	0.133	0.148	334.2	334.2
review	repeating print, covered	H_8_240_0.50_7_50_0.3_0+repeat=4+around=1+covered=10-11	a	32	30	1	0	1	0.000	0.000	0.000	547.1	110.5
review	repeating print, covered	H_8_240_0.50_7_50_0.3_0+repeat=4+around=1+covered=10-11	b	32	21	6	0	2	0.017	0.039	0.059	744.0	113.0
review	repeating print, covered	H_8_240_0.50_7_50_0.3_0+repeat=4+around=1+covered=10-11	c	32	21	6	0	2	0.044	0.073	0.109	847.6	93.2
review	centred round part	H_8_285_0.3_8_0_0.3_0	a	16	0	3	2	15	9.747	9.747	19.359	202.8	202.8
review	centred round part	H_8_285_0.3_8_0_0.3_0	b	16	0	16	0	0	0.054	0.189	0.196	334.5	334.5
review	centred round part	H_8_285_0.3_8_0_0.3_0	c	16	0	16	0	0	0.118	0.278	0.287	326.8	326.8
seeds701_724	start while turning	H_-10_320_0.22_6.7_20_0.26_1+clutter=1	a	60	0	1	0	58	0.000	0.000	0.000	50.0	50.0
seeds701_724	start while turning	H_-10_320_0.22_6.7_20_0.26_1+clutter=1	b	60	58	2	0	0	0.017	0.000	0.033	2164.4	416.6
seeds701_724	start while turning	H_-10_320_0.22_6.7_20_0.26_1+clutter=1	c	60	58	2	0	0	0.019	0.000	0.039	1847.7	382.2
seeds701_724	centred round part	H_-3.1_280_0.5_8.8_0_0.35_2+clutter=1	a	60	0	4	3	59	12.237	16.913	38.270	181.1	181.1
seeds701_724	centred round part	H_-3.1_280_0.5_8.8_0_0.35_2+clutter=1	b	60	0	35	0	0	0.176	0.313	0.333	312.8	312.8
seeds701_724	centred round part	H_-3.1_280_0.5_8.8_0_0.35_2+clutter=1	c	60	0	35	0	0	0.165	0.341	0.363	222.5	222.5
seeds701_724	plain object with print	H_-4.2_225_0.5_8.1_50_0.33_1+clutter=0	a	60	51	8	7	8	8.190	12.750	14.598	347.6	116.1
seeds701_724	plain object with print	H_-4.2_225_0.5_8.1_50_0.33_1+clutter=0	b	60	0	60	0	0	0.372	0.583	0.607	127.6	127.6
seeds701_724	plain object with print	H_-4.2_225_0.5_8.1_50_0.33_1+clutter=0	c	60	0	60	0	0	0.337	0.453	0.471	112.3	112.3
seeds701_724	plain object with print	H_-4_245_0.25_10.6_45_0.33_0+clutter=1	a	60	46	6	5	13	28.859	41.055	48.692	455.1	147.0
seeds701_724	plain object with print	H_-4_245_0.25_10.6_45_0.33_0+clutter=1	b	60	0	60	0	0	0.360	0.548	0.570	197.3	197.3
seeds701_724	plain object with print	H_-4_245_0.25_10.6_45_0.33_0+clutter=1	c	60	0	60	0	0	0.437	0.634	0.648	185.1	185.1
seeds701_724	centred round part	H_-5.3_275_0.23_8.6_0_0.39_1+clutter=0	a	60	13	12	11	46	64.278	73.099	73.525	204.8	205.0
seeds701_724	centred round part	H_-5.3_275_0.23_8.6_0_0.39_1+clutter=0	b	60	0	59	0	0	0.431	0.773	0.818	405.0	405.0
seeds701_724	centred round part	H_-5.3_275_0.23_8.6_0_0.39_1+clutter=0	c	60	0	59	0	0	0.377	0.617	0.674	261.3	261.3
seeds701_724	plain object with print	H_-6.1_255_0.39_8.4_5_0.28_2+clutter=0+cut=285	a	60	0	35	0	0	0.267	0.692	0.906	68.8	68.8
seeds701_724	plain object with print	H_-6.1_255_0.39_8.4_5_0.28_2+clutter=0+cut=285	b	60	0	35	0	0	0.394	0.488	0.518	64.0	64.0
seeds701_724	plain object with print	H_-6.1_255_0.39_8.4_5_0.28_2+clutter=0+cut=285	c	60	0	35	0	0	0.456	0.558	0.611	50.9	50.9
seeds701_724	missing colour pictures	H_-6_310_0.29_7.8_0_0.3_2+clutter=0+cut=340+gap=7	a	60	0	39	32	53	5.629	28.287	29.170	92.5	92.5
seeds701_724	missing colour pictures	H_-6_310_0.29_7.8_0_0.3_2+clutter=0+cut=340+gap=7	b	60	0	28	0	1	0.273	0.365	0.382	95.3	95.3
seeds701_724	missing colour pictures	H_-6_310_0.29_7.8_0_0.3_2+clutter=0+cut=340+gap=7	c	60	0	28	0	1	0.328	0.444	0.473	85.6	85.6
seeds701_724	missing colour pictures	H_-7.3_205_0.3_7_35_0.31_0+clutter=0+gap=7	a	60	0	60	59	59	62.125	69.952	69.999	107.7	107.7
seeds701_724	missing colour pictures	H_-7.3_205_0.3_7_35_0.31_0+clutter=0+gap=7	b	60	0	52	0	0	0.316	0.390	0.406	89.8	89.8
seeds701_724	missing colour pictures	H_-7.3_205_0.3_7_35_0.31_0+clutter=0+gap=7	c	60	0	52	0	0	0.153	0.245	0.259	59.0	59.0
seeds701_724	plain object with print	H_-7.9_310_0.37_7.4_15_0.27_1+clutter=0+cut=340	a	60	0	60	52	52	8.327	22.373	25.455	96.0	96.0
seeds701_724	plain object with print	H_-7.9_310_0.37_7.4_15_0.27_1+clutter=0+cut=340	b	60	0	50	0	0	0.694	0.996	1.011	86.1	86.1
seeds701_724	plain object with print	H_-7.9_310_0.37_7.4_15_0.27_1+clutter=0+cut=340	c	60	0	50	0	0	0.819	1.277	1.316	74.0	74.0
seeds701_724	plain object with print	H_-8_305_0.47_9_40_0.34_2+clutter=1+cut=335	a	60	33	20	19	26	43.553	60.802	63.082	327.9	182.0
seeds701_724	plain object with print	H_-8_305_0.47_9_40_0.34_2+clutter=1+cut=335	b	60	0	32	0	0	0.426	0.698	0.772	74.8	74.8
seeds701_724	plain object with print	H_-8_305_0.47_9_40_0.34_2+clutter=1+cut=335	c	60	0	32	0	0	0.553	0.855	0.948	60.3	60.3
seeds701_724	missing colour pictures	H_-9.7_310_0.5_7.8_30_0.33_0+clutter=1+gap=7	a	60	6	23	21	52	52.485	73.356	74.363	410.8	405.1
seeds701_724	missing colour pictures	H_-9.7_310_0.5_7.8_30_0.33_0+clutter=1+gap=7	b	60	0	52	0	0	0.514	0.940	0.991	506.5	506.5
seeds701_724	missing colour pictures	H_-9.7_310_0.5_7.8_30_0.33_0+clutter=1+gap=7	c	60	0	52	0	0	0.636	1.066	1.133	465.0	465.0
seeds701_724	plain object with print	H_-9_215_0.24_9.3_15_0.48_0+clutter=1+cut=245	a	60	0	57	56	59	56.256	69.936	69.999	87.5	87.5
seeds701_724	plain object with print	H_-9_215_0.24_9.3_15_0.48_0+clutter=1+cut=245	b	60	0	58	0	0	0.126	0.191	0.214	78.6	78.6
seeds701_724	plain object with print	H_-9_215_0.24_9.3_15_0.48_0+clutter=1+cut=245	c	60	0	58	0	0	0.092	0.243	0.259	70.0	70.0
seeds701_724	plain object with print	H_3.4_275_0.59_7.5_5_0.3_0+clutter=1+cut=305	a	60	0	15	14	58	37.163	66.964	69.328	80.9	80.9
seeds701_724	plain object with print	H_3.4_275_0.59_7.5_5_0.3_0+clutter=1+cut=305	b	60	0	60	0	0	0.257	0.394	0.441	69.5	69.5
seeds701_724	plain object with print	H_3.4_275_0.59_7.5_5_0.3_0+clutter=1+cut=305	c	60	0	60	0	0	0.277	0.435	0.487	64.5	64.5
seeds701_724	plain object with print	H_4.3_220_0.55_11.5_35_0.25_1+clutter=0+cut=250	a	60	0	60	0	0	0.730	1.219	1.339	67.0	67.0
seeds701_724	plain object with print	H_4.3_220_0.55_11.5_35_0.25_1+clutter=0+cut=250	b	60	0	60	0	0	0.072	0.479	0.509	60.6	60.6
seeds701_724	plain object with print	H_4.3_220_0.55_11.5_35_0.25_1+clutter=0+cut=250	c	60	0	60	0	0	0.157	0.346	0.394	50.5	50.5
seeds701_724	plain object with print	H_4.9_340_0.51_7.4_35_0.49_0+clutter=0	a	60	0	24	23	59	76.994	84.231	85.930	419.8	419.8
seeds701_724	plain object with print	H_4.9_340_0.51_7.4_35_0.49_0+clutter=0	b	60	0	60	0	0	0.734	1.080	1.099	795.4	795.4
seeds701_724	plain object with print	H_4.9_340_0.51_7.4_35_0.49_0+clutter=0	c	60	0	60	0	0	0.714	0.984	1.003	692.6	692.6
seeds701_724	missing colour pictures	H_5.1_340_0.39_6.8_30_0.41_2+clutter=1+gap=7	a	60	0	9	8	59	63.513	81.187	84.995	52.5	52.5
seeds701_724	missing colour pictures	H_5.1_340_0.39_6.8_30_0.41_2+clutter=1+gap=7	b	60	1	30	0	0	0.205	0.265	0.301	732.3	728.5
seeds701_724	missing colour pictures	H_5.1_340_0.39_6.8_30_0.41_2+clutter=1+gap=7	c	60	1	30	0	0	0.332	0.436	0.554	672.1	665.6
seeds701_724	missing colour pictures	H_5.2_305_0.27_7.7_60_0.39_2+clutter=1+gap=7	a	60	0	3	2	59	7.885	7.885	12.049	453.9	453.9
seeds701_724	missing colour pictures	H_5.2_305_0.27_7.7_60_0.39_2+clutter=1+gap=7	b	60	23	17	0	0	0.107	0.279	0.312	724.3	379.2
seeds701_724	missing colour pictures	H_5.2_305_0.27_7.7_60_0.39_2+clutter=1+gap=7	c	60	32	16	0	0	0.162	0.354	0.502	1251.1	269.3
seeds701_724	missing colour pictures	H_7.1_335_0.51_6.5_45_0.24_2+clutter=0+cut=365+gap=7	a	60	32	17	16	27	34.510	53.377	55.776	143.2	106.5
seeds701_724	missing colour pictures	H_7.1_335_0.51_6.5_45_0.24_2+clutter=0+cut=365+gap=7	b	60	1	30	0	0	0.228	0.534	0.598	85.7	84.1
seeds701_724	missing colour pictures	H_7.1_335_0.51_6.5_45_0.24_2+clutter=0+cut=365+gap=7	c	60	1	30	0	0	0.301	0.591	0.651	77.4	77.1
seeds701_724	plain object with print	H_7.3_240_0.28_7.5_60_0.48_0+clutter=1+cut=270	a	60	0	59	58	59	57.464	68.109	69.849	90.7	90.7
seeds701_724	plain object with print	H_7.3_240_0.28_7.5_60_0.48_0+clutter=1+cut=270	b	60	0	60	0	0	0.378	0.562	0.581	67.0	67.0
seeds701_724	plain object with print	H_7.3_240_0.28_7.5_60_0.48_0+clutter=1+cut=270	c	60	0	60	0	0	0.561	0.806	0.863	54.4	54.4
seeds701_724	plain object with print	H_7.9_225_0.32_9.2_20_0.24_0+clutter=0	a	60	33	20	19	26	30.032	53.385	54.632	144.9	121.0
seeds701_724	plain object with print	H_7.9_225_0.32_9.2_20_0.24_0+clutter=0	b	60	0	60	0	0	0.228	0.329	0.338	85.1	85.1
seeds701_724	plain object with print	H_7.9_225_0.32_9.2_20_0.24_0+clutter=0	c	60	0	60	0	0	0.230	0.301	0.359	96.9	96.9
seeds701_724	missing colour pictures	H_9.1_220_0.21_10.6_20_0.45_2+clutter=1+gap=7	a	60	36	12	11	23	38.106	55.715	58.582	127.7	99.6
seeds701_724	missing colour pictures	H_9.1_220_0.21_10.6_20_0.45_2+clutter=1+gap=7	b	60	26	15	0	0	0.287	0.433	0.440	236.6	144.3
seeds701_724	missing colour pictures	H_9.1_220_0.21_10.6_20_0.45_2+clutter=1+gap=7	c	60	26	15	0	0	0.407	0.567	0.585	256.8	147.3
seeds701_724	missing colour pictures	H_9.2_245_0.32_8.6_20_0.27_2+clutter=0+gap=7	a	60	10	21	20	49	67.681	76.271	76.410	151.5	141.6
seeds701_724	missing colour pictures	H_9.2_245_0.32_8.6_20_0.27_2+clutter=0+gap=7	b	60	26	15	0	0	0.153	0.272	0.276	382.1	152.3
seeds701_724	missing colour pictures	H_9.2_245_0.32_8.6_20_0.27_2+clutter=0+gap=7	c	60	26	15	0	0	0.091	0.303	0.317	339.0	158.1
seeds701_724	plain object with print	H_9.2_350_0.33_7.8_60_0.5_2+clutter=0	a	60	4	22	21	55	126.169	141.720	141.817	417.9	403.3
seeds701_724	plain object with print	H_9.2_350_0.33_7.8_60_0.5_2+clutter=0	b	60	1	28	0	0	0.668	0.749	1.340	780.2	745.2
seeds701_724	plain object with print	H_9.2_350_0.33_7.8_60_0.5_2+clutter=0	c	60	12	20	0	0	0.475	0.601	1.131	1334.6	1135.9
seeds701_724	missing colour pictures	H_9_200_0.5_11.2_35_0.34_1+clutter=1+gap=7	a	60	16	41	40	43	62.912	69.785	69.999	115.4	108.2
seeds701_724	missing colour pictures	H_9_200_0.5_11.2_35_0.34_1+clutter=1+gap=7	b	60	42	10	0	1	0.288	0.367	0.394	193.5	119.1
seeds701_724	missing colour pictures	H_9_200_0.5_11.2_35_0.34_1+clutter=1+gap=7	c	60	43	10	0	0	0.256	0.314	0.399	223.0	93.6
stepA	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=100	a	24	1	3	2	16	12.107	12.107	22.407	126.3	127.0
stepA	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=100	b	24	17	1	0	0	0.000	0.000	0.000	562.1	86.4
stepA	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=100	c	24	17	1	0	0	0.000	0.000	0.000	668.2	125.9
stepA	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=150	a	24	1	3	2	16	12.107	12.107	22.407	127.1	128.4
stepA	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=150	b	24	17	1	0	0	0.000	0.000	0.000	590.7	103.6
stepA	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=150	c	24	17	1	0	0	0.000	0.000	0.000	696.2	129.2
stepA	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=330	a	24	1	3	2	16	12.107	12.107	22.407	129.9	130.3
stepA	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=330	b	24	1	3	0	0	0.034	0.034	0.034	95.4	95.9
stepA	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=330	c	24	1	3	0	0	0.034	0.034	0.049	100.2	106.4
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=100	a	30	1	9	8	28	45.214	54.992	61.738	171.0	167.9
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=100	b	30	2	23	0	0	0.185	0.323	1.339	168.4	152.6
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=100	c	30	2	23	0	0	0.179	0.388	1.084	209.4	205.5
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=150	a	30	1	9	8	28	45.214	54.992	61.738	170.4	169.6
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=150	b	30	2	23	0	0	0.185	0.323	1.339	204.1	200.1
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=150	c	30	2	23	0	0	0.179	0.388	1.084	240.2	233.8
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=330	a	30	1	9	8	28	45.214	54.992	61.738	169.9	169.7
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=330	b	30	2	23	0	0	0.185	0.323	1.339	182.7	176.3
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=330	c	30	2	23	0	0	0.179	0.388	1.084	191.5	184.2
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=100	a	30	1	8	7	28	44.264	53.019	57.624	185.3	184.2
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=100	b	30	2	21	0	0	0.163	0.453	0.653	141.2	137.7
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=100	c	30	11	13	0	0	0.063	0.244	0.829	187.6	172.1
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=150	a	30	1	8	7	28	44.264	53.019	57.624	168.1	166.2
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=150	b	30	2	21	0	0	0.163	0.453	0.653	148.0	144.7
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=150	c	30	2	21	0	0	0.159	0.538	0.829	205.3	202.4
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=330	a	30	1	8	7	28	44.264	53.019	57.624	169.3	169.3
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=330	b	30	2	21	0	0	0.163	0.453	0.653	177.8	162.7
stepA	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=330	c	30	2	21	0	0	0.159	0.538	0.829	158.5	157.1
stepA	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=100	a	30	25	4	3	4	4.692	6.269	9.497	382.1	157.7
stepA	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=100	b	30	7	20	12	14	40.374	40.503	40.522	86.5	99.0
stepA	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=100	c	30	7	20	12	14	40.331	40.467	40.475	98.0	118.1
stepA	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=150	a	30	25	4	3	4	4.692	6.269	9.497	349.4	127.0
stepA	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=150	b	30	9	21	12	12	40.382	40.523	40.543	95.2	103.1
stepA	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=150	c	30	9	21	12	12	40.352	40.489	40.496	107.0	114.8
stepA	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=330	a	30	25	4	3	4	4.692	6.269	9.497	418.9	131.3
stepA	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=330	b	30	9	21	12	12	40.382	40.523	40.543	85.4	87.9
stepA	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=330	c	30	9	21	12	12	40.352	40.489	40.496	128.9	130.9
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=100	a	36	6	8	7	14	15.049	29.258	33.590	44.6	74.1
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=100	b	36	20	1	0	0	0.000	0.000	0.000	114.2	47.8
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=100	c	36	19	1	0	1	0.000	0.000	0.000	133.4	50.5
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=150	a	36	7	8	7	13	19.161	29.275	33.616	36.0	80.6
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=150	b	36	20	1	0	0	0.000	0.000	0.000	140.1	67.9
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=150	c	36	20	1	0	0	0.000	0.000	0.000	105.6	58.1
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=330	a	36	7	8	7	13	19.161	29.275	33.616	27.6	46.3
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=330	b	36	20	1	0	0	0.000	0.000	0.000	122.5	50.4
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=330	c	36	20	1	0	0	0.000	0.000	0.000	108.6	53.6
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=100	a	36	2	8	7	14	15.049	29.258	33.590	30.6	33.2
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=100	b	36	16	1	0	0	0.000	0.000	0.000	129.1	53.9
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=100	c	36	15	1	0	1	0.000	0.000	0.000	140.3	40.3
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=150	a	36	2	8	7	14	15.049	29.258	33.590	42.8	52.5
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=150	b	36	16	1	0	0	0.000	0.000	0.000	131.1	55.3
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=150	c	36	15	1	0	1	0.000	0.000	0.000	122.2	55.9
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=330	a	36	2	8	7	14	15.049	29.258	33.590	43.0	44.2
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=330	b	36	16	1	0	0	0.000	0.000	0.000	115.1	39.2
stepA	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=330	c	36	15	1	0	1	0.000	0.000	0.000	128.3	46.2
stepA	covered	H_8_240_0.5_9_30_0.3_0+covered=8-14+period=100	a	64	56	4	3	7	61.121	63.175	66.797	267.3	160.1
stepA	covered	H_8_240_0.5_9_30_0.3_0+covered=8-14+period=100	b	64	57	6	0	0	0.089	0.115	0.141	832.4	151.4
stepA	covered	H_8_240_0.5_9_30_0.3_0+covered=8-14+period=100	c	64	40	23	0	0	0.151	0.293	0.300	476.0	154.6
stepA	covered	H_8_240_0.5_9_30_0.3_0+covered=8-14+period=150	a	64	56	4	3	7	61.121	63.175	66.797	249.9	155.6
stepA	covered	H_8_240_0.5_9_30_0.3_0+covered=8-14+period=150	b	64	57	7	0	0	0.072	0.129	0.142	787.2	107.8
stepA	covered	H_8_240_0.5_9_30_0.3_0+covered=8-14+period=150	c	64	57	7	0	0	0.072	0.133	0.143	720.2	140.1
stepA	covered	H_8_240_0.5_9_30_0.3_0+covered=8-14+period=330	a	64	56	4	3	7	61.121	63.175	66.797	296.0	144.0
stepA	covered	H_8_240_0.5_9_30_0.3_0+covered=8-14+period=330	b	64	57	7	0	0	0.072	0.129	0.142	807.5	127.2
stepA	covered	H_8_240_0.5_9_30_0.3_0+covered=8-14+period=330	c	64	57	7	0	0	0.072	0.133	0.143	738.1	146.3
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=1+period=100	a	30	26	1	0	3	0.000	0.000	0.000	291.0	128.8
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=1+period=100	b	30	1	28	0	0	0.107	0.199	0.251	151.4	153.3
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=1+period=100	c	30	1	28	0	0	0.140	0.203	0.269	127.0	129.1
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=1+period=150	a	30	26	1	0	3	0.000	0.000	0.000	313.7	143.2
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=1+period=150	b	30	1	29	0	0	0.203	0.309	0.369	178.5	178.8
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=1+period=150	c	30	1	29	0	0	0.227	0.302	0.366	155.2	156.4
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=1+period=330	a	30	26	1	0	3	0.000	0.000	0.000	305.3	163.0
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=1+period=330	b	30	1	29	0	0	0.203	0.309	0.369	148.1	148.9
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=1+period=330	c	30	1	29	0	0	0.227	0.302	0.366	175.3	177.3
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=2+period=100	a	30	26	1	0	3	0.000	0.000	0.000	320.3	123.5
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=2+period=100	b	30	2	27	0	0	0.101	0.195	0.257	159.9	163.8
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=2+period=100	c	30	2	27	0	0	0.096	0.180	0.218	131.3	131.9
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=2+period=150	a	30	26	1	0	3	0.000	0.000	0.000	310.0	161.2
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=2+period=150	b	30	2	28	0	0	0.245	0.342	0.397	161.8	163.7
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=2+period=150	c	30	2	28	0	0	0.300	0.379	0.439	159.3	160.7
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=2+period=330	a	30	26	1	0	3	0.000	0.000	0.000	317.9	161.4
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=2+period=330	b	30	2	28	0	0	0.245	0.342	0.397	151.0	159.4
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=2+period=330	c	30	2	28	0	0	0.300	0.379	0.439	143.3	145.8
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=3+period=100	a	30	26	1	0	3	0.000	0.000	0.000	335.2	146.0
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=3+period=100	b	30	3	26	0	0	0.199	0.281	0.341	161.9	168.6
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=3+period=100	c	30	3	26	0	0	0.247	0.318	0.380	138.1	139.2
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=3+period=150	a	30	26	1	0	3	0.000	0.000	0.000	327.1	135.0
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=3+period=150	b	30	3	27	0	0	0.233	0.328	0.391	159.7	159.9
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=3+period=150	c	30	3	27	0	0	0.302	0.375	0.438	136.1	138.6
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=3+period=330	a	30	26	1	0	3	0.000	0.000	0.000	309.2	145.8
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=3+period=330	b	30	3	27	0	0	0.233	0.328	0.391	193.4	199.3
stepA	missing colour pictures	H_8_240_0.5_9_30_0.3_0+nocolour=3+period=330	c	30	3	27	0	0	0.302	0.375	0.438	141.8	144.5
stepA	covered	H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=100	a	64	52	11	10	11	22.897	31.398	31.398	279.4	195.4
stepA	covered	H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=100	b	64	57	6	0	0	0.040	0.051	0.058	1273.6	156.8
stepA	covered	H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=100	c	64	57	6	0	0	0.049	0.066	0.070	1172.5	161.8
stepA	covered	H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=150	a	64	52	11	10	11	22.897	31.398	31.398	274.9	196.8
stepA	covered	H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=150	b	64	57	7	0	0	0.081	0.095	0.097	1197.3	155.5
stepA	covered	H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=150	c	64	57	7	0	0	0.089	0.111	0.118	978.9	120.9
stepA	covered	H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=330	a	64	52	11	10	11	22.897	31.398	31.398	284.0	196.7
stepA	covered	H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=330	b	64	57	7	0	0	0.081	0.095	0.097	1095.5	140.6
stepA	covered	H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period=330	c	64	57	7	0	0	0.089	0.111	0.118	1123.4	124.0
stepA	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-18+period=100	a	30	28	1	0	1	0.000	0.000	0.000	307.0	90.6
stepA	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-18+period=100	b	30	21	8	0	0	0.037	0.068	0.076	94.6	91.5
stepA	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-18+period=100	c	30	21	8	0	0	0.054	0.077	0.082	120.3	102.5
stepA	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-18+period=150	a	30	28	1	0	1	0.000	0.000	0.000	329.5	125.1
stepA	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-18+period=150	b	30	21	9	0	0	0.042	0.077	0.090	125.4	107.3
stepA	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-18+period=150	c	30	21	9	0	0	0.155	0.223	0.250	112.9	94.1
stepA	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-18+period=330	a	30	28	1	0	1	0.000	0.000	0.000	333.4	87.3
stepA	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-18+period=330	b	30	21	9	0	0	0.042	0.077	0.090	116.9	82.9
stepA	repeating print, covered	H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-18+period=330	c	30	21	9	0	0	0.155	0.223	0.250	168.8	100.3
stepA	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=100	a	24	0	8	7	23	42.569	52.102	59.015	169.8	169.8
stepA	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=100	b	24	12	6	0	0	0.023	0.048	0.166	336.4	166.9
stepA	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=100	c	24	12	6	0	0	0.031	0.062	0.148	428.4	219.7
stepA	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=150	a	24	0	8	7	23	42.569	52.102	59.015	163.5	163.5
stepA	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=150	b	24	12	6	0	0	0.023	0.048	0.166	240.9	165.9
stepA	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=150	c	24	12	6	0	0	0.031	0.062	0.148	299.4	181.8
stepA	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=330	a	24	0	8	7	23	42.569	52.102	59.015	170.7	170.7
stepA	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=330	b	24	0	13	0	0	0.197	0.367	0.449	196.5	196.5
stepA	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=330	c	24	0	13	0	0	0.237	0.541	0.651	243.3	243.3
stepA	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=100	a	66	53	3	2	6	85.371	85.371	102.941	552.1	65.3
stepA	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=100	b	66	59	1	0	0	0.000	0.000	0.000	1023.3	117.0
stepA	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=100	c	66	59	1	0	0	0.000	0.000	0.000	1062.4	129.7
stepA	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=150	a	66	53	3	2	6	85.371	85.371	102.941	525.4	60.5
stepA	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=150	b	66	59	1	0	0	0.000	0.000	0.000	886.1	118.0
stepA	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=150	c	66	59	1	0	0	0.000	0.000	0.000	1089.4	115.6
stepA	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=330	a	66	53	3	2	6	85.371	85.371	102.941	464.1	69.6
stepA	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=330	b	66	17	43	0	0	0.213	0.512	0.537	177.8	213.2
stepA	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=330	c	66	17	43	0	0	0.228	0.453	0.487	179.4	225.7
```

## Appendix B. The 57 scenes where (b) is worse than (a), with onset frame and diagnosis

`criterion`: FW-worse = (b) fuses more wrong frames than (a); lost-worse = (b) loses ≥10 % more frames. `onset` = the first frame where (b) is wrong-fused (FW-worse rows) or where (b)'s extra lost stretch begins (lost-worse rows). `b@onset` = (b)'s diagnosis columns at that frame (verdict, accept, start, matches, inliers); `a@onset` = (a)'s err_mm / rot_err_deg at that frame and whether it was a keyframe. Where (a) is lost at that frame, its err_mm is the error of the pose it still holds (the dump evaluates every frame's held pose), not a fresh measurement.

```text
criterion	kind	scene	a_lost/fw/tw	b_lost/fw/tw	c_lost/fw/tw	onset_frame	b@onset	a@onset_err_mm/deg_kf
lost-worse	start while turning	H_-10_250_0.45_10_30_0.4_1	40/15/19	47/0/0	47/0/0	14	Dropped NoPending - m=110 i=21	72.913/133.895 kf=0
lost-worse	start while turning	H_-10_320_0.22_6.7_20_0.26_1+clutter=1	0/0/58	58/0/0	58/0/0	3	Dropped NoPending - m=101 i=85	16.608/23.909 kf=0
lost-worse	start while turning	H_-12_220_0.3_9_40_0.4_1	42/17/17	51/0/0	51/0/0	10	Dropped NoPending - m=134 i=10	51.303/94.259 kf=1
lost-worse	no texture	H_-4_250_0.12_9_30_0.3_1	21/16/38	59/0/0	59/0/0	2	Dropped NoPending - m=32 i=31	2.914/3.981 kf=0
lost-worse	plain object with print	H_-8_240_0.22_13_35_0.3_2	26/16/33	45/0/0	45/0/0	16	Dropped NoPending - m=71 i=18	62.240/80.016 kf=1
lost-worse	start while turning	H_10_300_0.35_12_50_0.4_0	31/19/28	59/0/0	59/0/0	2	Dropped NoPending - m=90 i=80	10.172/9.998 kf=0
lost-worse	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=100	1/2/16	17/0/0	17/0/0	11	Dropped NoPending - m=76 i=48	12.107/14.001 kf=1
lost-worse	covered	H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period=150	1/2/16	17/0/0	17/0/0	11	Dropped NoPending - m=76 i=48	12.107/14.001 kf=1
lost-worse	repeating print	H_4_230_0.5_4.5_40_0.3_0+repeat=2	9/14/30	39/0/0	39/0/0	2	Dropped NoPending - m=126 i=83	2.004/3.243 kf=0
lost-worse	repeating print	H_4_230_0.5_6_40_0.3_0+repeat=2	11/13/28	39/0/0	39/0/0	2	Dropped NoPending - m=140 i=107	2.004/3.243 kf=0
lost-worse	repeating print	H_4_230_0.5_8_40_0.3_0+repeat=3	14/12/25	27/0/0	27/0/0	14	Dropped NoPending - m=211 i=146	29.918/50.604 kf=1
lost-worse	repeating print	H_4_230_0.5_9_40_0.3_0+repeat=1	9/14/30	39/0/0	39/0/0	2	Dropped NoPending - m=75 i=45	2.004/3.243 kf=0
lost-worse	repeating print	H_4_230_0.5_9_40_0.3_0+repeat=2	12/11/27	29/0/0	29/0/0	12	Dropped NoPending - m=179 i=117	24.904/41.668 kf=0
lost-worse	missing colour pictures	H_5.2_305_0.27_7.7_60_0.39_2+clutter=1+gap=7	0/2/59	23/0/0	32/0/0	28	Dropped NoPending - m=0 i=0	93.483/88.420 kf=0
lost-worse	repeating print	H_5_230_0.5_4.5_40_0.3_0+repeat=2	15/15/24	39/0/0	39/0/0	2	Dropped NoPending - m=117 i=74	2.465/4.017 kf=1
lost-worse	repeating print	H_5_230_0.5_6_40_0.3_0+repeat=2	17/14/22	39/0/0	39/0/0	2	Dropped NoPending - m=134 i=101	2.464/4.016 kf=1
lost-worse	repeating print	H_5_230_0.5_9_40_0.3_0+repeat=1	17/14/22	39/0/0	39/0/0	2	Dropped NoPending - m=64 i=38	2.465/4.018 kf=1
lost-worse	repeating print	H_5_230_0.5_9_40_0.3_0+repeat=2	17/16/22	30/0/0	30/0/0	11	Dropped NoPending - m=194 i=82	27.589/46.188 kf=1
lost-worse	repeating print, covered	H_5_230_0.5_9_40_0.3_0+repeat=3+covered=8-9	8/16/21	19/0/0	19/0/0	14	Dropped NoPending - m=176 i=110	33.066/56.355 kf=1
lost-worse	repeating print	H_6_230_0.5_4.5_40_0.3_0+repeat=2	19/17/20	39/0/0	39/0/0	2	Dropped NoPending - m=98 i=46	3.024/4.893 kf=1
lost-worse	repeating print	H_6_230_0.5_6_40_0.3_0+repeat=2	21/14/18	39/0/0	39/0/0	2	Dropped NoPending - m=107 i=75	3.015/4.884 kf=1
lost-worse	repeating print	H_6_230_0.5_9_40_0.3_0+repeat=1	19/16/20	39/0/0	39/0/0	2	Dropped NoPending - m=49 i=27	3.034/4.902 kf=1
lost-worse	repeating print	H_6_230_0.5_9_40_0.3_0+repeat=2	21/14/18	31/0/0	31/0/0	10	Dropped NoPending - m=172 i=68	34.065/58.220 kf=1
lost-worse	repeating print, covered	H_6_240_0.5_8_40_0.3_0+shape=1+repeat=2+around=1+covered=9-11	22/3/7	29/0/0	29/0/0	2	Dropped NoPending - m=134 i=104	5.396/6.008 kf=0
lost-worse	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=100	1/8/28	2/0/0	2/0/0	14	- NoPending - m=204 i=157	42.633/66.000 kf=0
lost-worse	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=150	1/8/28	2/0/0	2/0/0	14	- NoPending - m=204 i=157	42.633/66.000 kf=0
lost-worse	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period=330	1/8/28	2/0/0	2/0/0	14	- NoPending - m=204 i=157	42.633/66.000 kf=0
lost-worse	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=100	1/7/28	2/0/0	11/0/0	14	- NoPending - m=193 i=143	43.019/65.993 kf=0
lost-worse	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=150	1/7/28	2/0/0	2/0/0	14	- NoPending - m=193 i=143	43.019/65.993 kf=0
lost-worse	static object (stops)	H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=330	1/7/28	2/0/0	2/0/0	14	- NoPending - m=193 i=143	43.019/65.993 kf=0
lost-worse	no texture	H_7_225_0.15_10_45_0.2_0	42/15/17	59/0/0	59/0/0	2	Dropped NoPending - m=27 i=24	3.181/5.208 kf=1
FW-worse	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-15+period=330	25/3/4	10/10/11	10/10/11	21	Decided Added joint m=162 i=52	100.921/134.105 kf=0
FW-worse	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=100	25/3/4	7/12/14	7/12/14	19	Decided Added joint m=188 i=101	93.239/120.105 kf=0
FW-worse	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=150	25/3/4	9/12/12	9/12/12	19	Decided Added joint m=190 i=101	93.239/120.105 kf=0
FW-worse	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period=330	25/3/4	9/12/12	9/12/12	19	Decided Added joint m=190 i=101	93.239/120.105 kf=0
FW-worse	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=100	25/3/4	8/11/13	8/11/13	20	Decided Added joint m=168 i=86	97.259/127.105 kf=0
FW-worse	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=150	25/3/4	10/11/11	10/11/11	20	Decided Added joint m=168 i=85	97.259/127.105 kf=0
FW-worse	repeating print, covered	H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-17+period=330	25/3/4	10/11/11	10/11/11	20	Decided Added joint m=168 i=85	97.259/127.105 kf=0
lost-worse	repeating print	H_7_230_0.5_4.5_40_0.3_0+repeat=2	22/11/17	39/0/0	39/0/0	2	Dropped NoPending - m=99 i=39	6.223/6.871 kf=0
lost-worse	repeating print	H_7_230_0.5_6_40_0.3_0+repeat=2	23/12/16	39/0/0	39/0/0	2	Dropped NoPending - m=100 i=63	6.163/6.848 kf=0
lost-worse	repeating print	H_7_230_0.5_9_40_0.3_0+repeat=2	23/13/16	39/0/0	39/0/0	2	Dropped NoPending - m=110 i=76	6.188/6.857 kf=0
lost-worse	repeating print, covered	H_7_260_0.45_8_20_0.3_0+shape=2+repeat=2+covered=12-15	17/1/14	19/0/0	20/0/0	29	Dropped NoPending - m=98 i=32	78.801/163.994 kf=0
lost-worse	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=100	6/7/14	20/0/0	19/0/1	32	Dropped NoPending - m=153 i=102	4.558/7.000 kf=1
lost-worse	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=150	7/7/13	20/0/0	20/0/0	33	Dropped NoPending - m=126 i=57	8.997/14.023 kf=1
lost-worse	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period=330	7/7/13	20/0/0	20/0/0	33	Dropped NoPending - m=126 i=57	8.997/14.023 kf=1
lost-worse	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=100	2/7/14	16/0/0	15/0/1	32	Dropped NoPending - m=153 i=102	4.558/7.000 kf=1
lost-worse	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=150	2/7/14	16/0/0	15/0/1	32	Dropped NoPending - m=153 i=102	4.558/7.000 kf=1
lost-worse	covered	H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period=330	2/7/14	16/0/0	15/0/1	32	Dropped NoPending - m=153 i=102	4.558/7.000 kf=1
lost-worse	no texture	H_8_215_0.16_8_10_0.3_1	0/42/59	56/0/0	56/0/0	5	Dropped NoPending - m=31 i=14	19.671/32.642 kf=1
lost-worse	missing colour pictures	H_9.2_245_0.32_8.6_20_0.27_2+clutter=0+gap=7	10/20/49	26/0/0	26/0/0	35	Dropped NoPending - m=0 i=0	74.525/174.823 kf=1
lost-worse	missing colour pictures	H_9_200_0.5_11.2_35_0.34_1+clutter=1+gap=7	16/40/43	42/0/1	43/0/0	7	Dropped NoPending - m=0 i=0	23.476/39.190 kf=0
lost-worse	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=100	0/7/23	12/0/0	12/0/0	13	Dropped NoPending - m=124 i=47	40.551/62.995 kf=1
lost-worse	static object (stops)	H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period=150	0/7/23	12/0/0	12/0/0	13	Dropped NoPending - m=124 i=47	40.551/62.995 kf=1
lost-worse	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=100	53/2/6	59/0/0	59/0/0	94	Dropped NoPending - m=55 i=44	113.691/117.000 kf=0
lost-worse	covered	H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period=150	53/2/6	59/0/0	59/0/0	94	Dropped NoPending - m=55 i=44	113.691/117.000 kf=0
lost-worse	missing colour pictures	SLE+gap=2	0/39/41	41/0/0	41/0/0	2	Dropped NoPending - m=0 i=0	3.750/6.142 kf=1
lost-worse	missing colour pictures	SLU+gap=2	0/36/41	38/0/0	38/0/0	2	Dropped NoPending - m=0 i=0	3.269/5.354 kf=1
```
