# Pass check on real passes

2026-12-24 · branch `agent/pass-check-real` · base `3ef80b0c` (on `dev` `46057e88`) · head before this report `f3655199` ·
`crates/scancraft-refine` only (not wired into the app yet)

Nine private passes (seven on a turntable scored against platter truth, two handheld table-top passes scored against
table-dot truth) were run through `refine_pass`. Before this branch, most frames on real passes were left as
"not checked", flat-sided parts had worse 95th-percentile errors after checking, round smooth jars were reported as
"improved" while over a third of frames remained far off, and dense passes ran slowly.

The changes below were tuned on two passes only (one Color turntable controller pass and one Feature turntable smooth
jar pass) and checked on the other seven, then checked against the simulated benchmarks including fresh held-out seeds
7 and 8 run once at the end.

## 1. Before and after on the nine private passes

Turntable passes are scored against platter rotation (`wrong`: > 3° or > 15 mm; `far`: > 10° or > 40 mm). Handheld
table-top passes are scored against table dots with rigid consensus alignment. Times in the "after" column are single
sequential runs on 8 threads; baseline ("before") runs were recorded on 24 threads.

| Private pass | Frames | Wrong % (before → after) | Far % (before → after) | Median deg / mm (before → after) | p95 deg / mm (before → after) | Set aside (right) | Not checked (before → after) | Time (8 thr) | Summary |
| --- | ---: | --- | --- | --- | --- | ---: | --- | ---: | --- |
| Turntable controller (Color) | 1,182 | 50.0 → **0.0** (old: 45.7) | 7.4 → **0.0** (old: 0.0) | 2.99 / 3.9 → **0.30 / 1.8** | 11.7 / 12.4 → **0.8 / 2.2** | 0 (0) | 967 → **0** | **48.7 s** | Changed, places improved |
| Turntable controller (Feature) | 1,206 | 0.0 → **0.0** (old: 0.0) | 0.0 → **0.0** (old: 0.0) | 0.62 / 2.0 → **0.12 / 1.7** | 1.0 / 2.2 → **0.3 / 2.2** | 0 (0) | 1,002 → **1** | **50.5 s** | Changed, places improved |
| Turntable box (Color) | 506 | 54.1 → **0.0** (old: 51.9) | 12.6 → **0.0** (old: 2.9) | 5.67 / 9.3 → **0.22 / 2.9** | 11.3 / 13.6 → **0.4 / 3.9** (old: 19.9 mm) | 0 (0) | 389 → **1** | 30.6 s | Changed, 505 improved, weak-direction warning |
| Turntable box (Feature) | 517 | 0.8 → **0.0** (old: 0.0) | 0.0 → **0.0** (old: 0.0) | 1.30 / 2.2 → **0.73 / 2.2** | 2.3 / 3.2 → **0.9 / 3.1** | 0 (0) | 405 → **1** | 28.0 s | Changed, 516 improved, weak-direction warning |
| Turntable smooth jar A (Color) | 823 | 77.2 → **6.8** (old: 57.9) | 60.9 → **0.0** (old: 30.7) | 13.30 / 15.4 → **1.38 / 3.7** | 44.1 / 49.4 → **3.2 / 5.0** | 10 (0) | 475 → **2** | 66.2 s | Changed, 811 improved, weak-direction warning |
| Turntable smooth jar B (Color) | 359 | 97.1 → **28.4** (old: 43.3) | 70.9 → **0.0** (old: 37.2) | 18.44 / 22.6 → **1.38 / 4.1** | 91.0 / 88.4 → **8.1 / 8.8** | 1 (0) | 152 → **0** | 21.5 s | Changed, 358 improved, weak-direction warning |
| Turntable smooth jar (Feature) | 960 | 60.2 → **18.8** (old: 16.1) | 27.5 → **0.0** (old: 0.0) | 4.47 / 7.9 → **1.83 / 3.1** | 15.2 / 18.2 → **4.1 / 5.0** | 1 (0) | 6 → **1** | 66.6 s | Changed, 958 improved, weak-direction warning |
| Handheld table-top A (Feature) | 636 | 3.5 → 3.5 | 0.0 → 0.0 | 0.27 / 1.7 → 0.27 / 1.7 | 2.2 / 11.2 → 2.2 / 11.2 | 0 (0) | all → all | 53.3 s | Unchanged (surface can slide along itself) |
| Handheld table-top B (Color) | 324 | 33.9 → 33.9 | 21.0 → 21.0 | 0.22 / 1.1 → 0.22 / 1.1 | 14.6 / 41.4 → 14.6 / 41.4 | 0 (0) | all → all | 30.9 s | Unchanged (surface can slide along itself) |

Every set-aside frame on the seven turntable passes was genuinely wrong (jar A: 10 frames 12.0–17.4° off before; jar B:
1 frame 76.6° / 75.9 mm off; Feature jar: 1 frame 8.9° / 11.5 mm off). **Zero right frames were set aside across all
nine passes.**

## 2. What changed

1. **Sparse free-space coverage and local quality (`91573a8a`).** Real `FreeSpaceView` cells drop to zero whenever one
   pixel drops out, leaving 0–55 % of a frame's points covered and preventing most pairs from being formed. Added a
   closed-then-eroded interior coverage fallback (`Near::covers`) used symmetrically when either frame has a sparse view,
   computed `Usual` from pairs turning ≥ 2.5° (within 8 stored frames), added per-frame `local_quality` clamped to
   `[0.80, 1.00] × usual.quality`, and folded contiguous identical "not checked" runs.
2. **Flat-face slide separation (`b0ca4f1f`).** On flat-sided boxes, disturbed starts along a flat face failed the
   discrete rival test even though the midpoint fit equally well. Added a midpoint barrier test (`values[at]/weight <
   0.05`, midpoint clearly-score `< 1.0`, conflict within limit) and narrowed `local_quality` to `±4` frames. This
   removed the baseline box regression (p95 19.9 mm → 3.9 mm, wrong 51.9 % → 0.0 %).
3. **Honest summary wording (`373c9d05`).** On dense passes (~25 correlated links per frame), summing `loose_info` hid
   weak directions. Added `weakest_share` per link, capped correlated-link scaling in the free-direction check, flagged
   passes where ≥ 75 % of main frames have median `weakest_share < 0.025`, and added `Report::summary()`. Both
   controllers get zero weak-direction warnings; all three smooth jars and both boxes report the weak-direction warning.
4. **Handheld table-top retry rejected (uncommitted prototype reverted).** Retrying refused table-top passes without
   their dominant plane left the Feature handheld pass refused and made the Color handheld pass worse against dot truth:
   wrong 33.9 % → 37.5 %, far 21.0 % → 23.2 %, p95 14.6° / 41.4 mm → 16.1° / 42.1 mm, setting aside 18 of 18 scored
   right frames (9.7 % of the pass), and increasing runtime from 91 s to 635 s. Kept the refusal.
5. **Exact speedups (`b2c043ea`).** Dense Cholesky in `graph::solve()` dominated runtime on 1,000+ frame loops (up to
   874 s on 6 threads). Replaced it for `free_count > 80` with a deterministic block-sparse SSOR-PCG solver (dense
   Cholesky fallback), added stack 6×6 `place_one` + adjacency index in `holdout.rs`, switched `done` in `refine.rs` to
   track last-tried relative poses, and cached redundant `equations`/`judge`/`eigen` calls in `pair.rs`. Approximate
   pairing/screening shortcuts were tried first and reverted after hurting both flat-sided boxes. Determinism check on
   smooth jar B: 1 thread vs 8 threads CSVs are byte-for-byte identical (SHA-256 `B73E95A7…`).
6. **Unlinked group quality check (`f3655199`).** Passing a drifted unlinked tail's own depressed `local_quality` to
   `pass.places()` allowed wrong tail frames in two simulated `held` cases to escape as `NotChecked`. Judging unlinked
   groups against pass-wide `usual` restored `color-held` and `feature-held` seed 1 to 0.0 % wrong and lowered both
   smooth jar passes slightly (28.9 % → 28.4 %, 18.9 % → 18.8 %).

## 3. Verification

### Tests

Command: `cargo test --release -j 5 -p scancraft-refine -p scancraft-pipeline -- --skip discovery` · **exit code 0**

- `scancraft-refine`: unit tests 10 passed, 0 failed; `tests/checks.rs` 26 passed, 0 failed
- `scancraft-pipeline`: unit tests 99 passed, 0 failed, 2 ignored; integration tests 59 passed, 0 failed, 21 ignored
  (`colour_geometry` 4/20 ign, `global_marker_map` 2/1 ign, `laser_metro_prepared` 2, `laser_pose_led` 3,
  `mock_turntable` 16, `parallel_frames` 1, `pass_refine` 1, `track_bench` 11, `tracking_gates` 9,
  `turntable_table_markers` 10)
- Total: **194 passed, 0 failed, 23 ignored**.

### Simulated benchmark (`track_bench --refine`, Feature & Color cases)

Seeds 0–3 ran on `b2c043ea` (with the three `held` cases of seeds 1–2 re-run on `f3655199`); held-out seeds 7 and 8 ran
once at the very end on `f3655199`.

| Seed | Cases | ≥ 10 % wrong before (excl. `color-vase`) | Mean wrong % (before → after) | Max left % | `color-vase` refused | Good passes worse | Worse wrong % |
| --- | ---: | ---: | --- | ---: | --- | ---: | ---: |
| 0 (clean) | 3 | 0 | — | 0.0 | — | 0 | 0 |
| 1 | 20 | 10 | 33.3 → 0.0 | 0.0 | yes | 0 | 0 |
| 2 | 20 | 10 | 30.9 → 0.8 | 6.3 | yes | 0 | 0 |
| 3 | 20 | 10 | 29.0 → 0.0 | 0.0 | yes | 0 | 0 |
| 7 (held out) | 20 | 7 | 34.7 → 1.3 | 7.1 | yes | 0 | 0 |
| 8 (held out) | 20 | 12 | 31.5 → 0.2 | 2.1 | yes | 0 | 0 |

Right points kept were ≥ 100 % on every pass of all six seeds.

### Hard passes (`hard_passes`)

| Seed | Code | Faults total | Known `half-way` | Known `sides 2x8` | Right frames lost |
| --- | --- | ---: | ---: | ---: | ---: |
| 1 | `b2c043ea` | 17 | 14 | 1 | 2 (half-size blocks) |
| 2 | `b2c043ea` | 16 | 15 | 1 | 0 |
| 7 (held out) | `f3655199` | 16 | 15 | 1 | 0 |
| 8 (held out) | `f3655199` | 16 | 15 | 1 | 0 |

## 4. What got worse / targets missed

- **Smooth jars remain partially wrong within 10°:** smooth jar A (Color) has 6.8 %, smooth jar (Feature) 18.8 %, and
  smooth jar B (Color) 28.4 % wrong frames (all `far` = 0.0 %, p95 3.2–8.1° vs 15.2–91.0° before). The summary now
  warns honestly that the shape holds one direction only weakly, because geometry alone cannot lock rotation on a
  nearly axisymmetric jar without colour.
- **Turntable Feature smooth jar wrong share vs baseline:** 18.8 % vs old 16.1 % (though on 959 kept frames vs old 762,
  which had set aside 198 frames; median 1.83° vs 1.89°, p95 4.1° / 5.0 mm vs 4.8° / 5.9 mm).
- **Speed target (≤ 60 s per 1,000 frames on 8 threads):** met on both 1,000+ frame controller passes (41.2 s and
  41.9 s per 1,000 frames); smooth jar A (66.2 s for 823 frames) and Feature smooth jar (66.6 s for 960 frames) run
  slightly above 60 s per 1,000 frames.
- **Minor benchmark deltas:**
  - `hard_passes` seed 1 (run on `b2c043ea` before `f3655199`) lost 1–2 right frames on two half-size block cases
    (`block gap 78 drift 1.5 half` aside 1, `block gap 78 drift 2 half` aside 2; worst error still improved 0.96° →
    0.22° and 1.04° → 0.22°). Seeds 2, 7, and 8 had zero right frames lost.
  - Seed 1 `feature-held-fast` set aside 1 right frame (coverage by right frames still rose 67.8 % → 71.9 %, wrong
    52.1 % → 0.0 %).
  - Held-out seed 7 `feature-table-normal` dipped 0.43 points in `coverage_right` (57.9 % → 57.4 %) while improving
    wrong 3.0 % → 0.0 %, worst 1.75° → 0.09°, p95 0.87 → 0.64 mm, and right points 103.1 %.

## 5. What was not run

- No live scanner connection and no ScanCraft app UI integration or GUI testing.
- `discovery` tests were skipped (`--skip discovery`), and only the 20 Feature/Color cases (plus 3 clean cases for seed
  0) of `track_bench` were tracked and refined.
- Seeds 0–3 were not re-run in full after `f3655199` (only the three `held` cases of seeds 1–2 were re-run, and
  `hard_passes` seeds 1–2 were not re-run after `f3655199`).
- App integration ("Check Pass" button, undo step, preview) remains future work pending review.
