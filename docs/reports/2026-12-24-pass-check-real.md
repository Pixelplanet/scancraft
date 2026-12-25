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

## Review

2026-12-25 · a review of `3ef80b0c..665240a5` gave seven findings. Findings 3, 4 and 7 (wording of the summary, folding of
groups; no pose changes) were done in `f2a176af`, `ba867786` and `3e30ff5d`. This section covers 1, 2, 5 and 6.
"Before" is `ba867786`.

**1. A pass with sparse views became worse, without a warning (fixed).** Views worn by dropped pixels judge only about a
fifth of the covered points, so wrong frames joined by side faces and the right ones were set aside. Where the view cannot
say, the measured surface (the coverage fallback) now also shows free space. Simulated pass (block with boss, two turns,
1 % dropouts, the last 60 frames turned by 90°), wrong share and right frames set aside, noise seeds 11 / 12 / 13:
before 30 → 10.3 / 26.3 / 15.3 %, 0 / 17 / 2; after 30 → 6.0 / 8.5 / 21.3 %, 0 / 0 / 0. These passes are not left as they
were: the wrong frames that can be seen are set aside, and the summary says free space could not be checked everywhere.

**2. The capped link count refused a part that could be repaired (fixed).** The refusal counts every link of a frame
again; the count of at most about six links a frame only words the warning "frames can slide". The reviewer's placement
of the boss was not refused by either version here; a boss on an end face, seen from 425 mm, is (43 of 200 frames with the
capped count, limit 40). That pass now goes from 49.6 to 0 % wrong.

**5. Hard passes the older code fixed were left wrong (fixed).** When the hold-out proves no gain and the loosened local
limits admitted a link, the pass is solved again with the usual limits alone; the result is taken only if it is proven.
All of the reviewer's cases (`hard_passes` seeds 11 and 12) end at 0 % wrong.

**6. A test for each rule.** Switched off and seen failing: the second try, the coverage fallback, the measured surface
as free space. Tests that fail by construction when their rule is removed (not run that way): local quality, small-sample
guard in `Look::conflict`, reference pairs turning at least 2.5°, the capped count (two tests). Two rules have no case of
their own; **proposed for removal, not removed**:

- `fit_judged` in `contradicts`: since fix 1 it equals the judged count.
- The midpoint flat-slide test: no pair found where it decides. With it off, four of the private passes (two boxes, the
  Color controller, the Feature smooth jar) stay at the same wrong share; the Color box median goes 0.21° → 0.19°, the
  Feature box median 0.73° → 0.76° and p95 0.9° → 1.0°.

### Before and after

Nine private passes: seven rows are identical. Color box: median 0.22° → 0.21°, p95 3.9 → 4.0 mm. Smooth jar A: wrong
6.8 → **7.0 %**, median 3.7 → 3.8 mm, p95 5.0 → 5.1 mm (slightly worse, from fix 1). No right frame set aside.

Simulator: `track_bench --refine` seeds 1, 2 and 9 give identical results, `hard_passes` seed 9 too (19 faults both
times). `hard_passes` seed 1: 17 → **18 faults**. One case is worse: `block gap 140 half-way 10 half` was refused and is
now moved (from fix 2: it was one of the cases the capped count refused) (worst 10.00° / 47.5 mm → 10.10° / 48.9 mm, wrong share unchanged). `block gap 31 drift 1.5 half`, left alone
before, is now repaired (worst 0.96° → 0.14°).

### Open

- A jump of 10° half-way through a pass with a gap is still often made worse (wrong share up by as much as 6 points)
  while reported as improved. Known before; 15 of the faults above.
- Sparse worn views: up to a fifth of the pass can stay wrong (noise seed 13 above).
- A pass with half its frames turned as a whole can stay about half wrong, with right frames set aside and the pass
  reported as changed: `review_passes --parts brick --faults fifthturn` (72°), 50 → 48 % (29 right frames aside) and
  45 % (33 aside). The same before and after this work.
- No button in the app, no GUI test, no scanner.

Tests on the final code: `cargo test --release -j 8 -p scancraft-refine -p scancraft-pipeline -- --skip discovery`,
exit code 0, 206 passed, 0 failed, 23 ignored (`scancraft-refine`: 16 unit, 32 in `tests/checks.rs`). `track_bench`
seed 10 gives identical results before and after, like seeds 1, 2 and 9.

## Independent review fixes (2026-12-25, branch `agent/j-20261225-140804-aea0`)

An independent review of `c1cc213c` found ten issues (six high/medium, two low, plus the two open cases above). Six
focused commits (`560701cc..b561d4e7`) fix them, each with its own failing-first test in `crates/scancraft-refine`:

- **B (`560701cc`) — Thin real walls are no free space:** replaced closed `Near::interior_low` with unclosed 5-cell
  `Near::measured_low`, an asymmetric 3×3 foreground-jump guard, and O(1) 4-axis ray enclosure (`encloses_ray`).
  `Frame::before_surface` now returns `Option<bool>` so closed or stripped gaps are not counted as free space while
  surface fit (`covered` / `fit_judged`, which stays distinct from `judged` again) is still judged. Multi-fin heatsink
  (5×1.6 mm), thin fin and thin rod drop from up to 8 right frames aside (2.8 % false conflict) to 0.0000 conflict and 0
  right frames aside (`thin_walls_are_not_called_free_space_through_closed_gaps`).
- **A (`d0e266bc`) — The kept part is checked against itself:** deterministic `Pass::self_contradictions` samples up to
  600 overlapping pairs inside `main` with the same `max_through` measure as `against`. When contradictions remain
  (`>= 1.5 %`, `>= 4` pairs), `split_contradicting` splits `main` into internally agreeing sides before other groups are
  judged, continuing only if one side holds at least 1.5× the points of the runner-up and is self-consistent, otherwise
  refusing. Final moved poses and stored `main` before set-aside are re-checked so "improved" or set-aside never runs
  against a self-contradicting `main` (`a_contaminated_main_group_on_a_sparse_pass_does_not_set_aside_right_frames`,
  `a_half_turned_brick_pass_never_reports_improved_while_half_wrong`).
- **C (`61c3396d`) — No proof, no move:** when `few` (`far.len() * 8 <= main.len()`) proves 0 frames wrong individually,
  refuse instead of clearing `changed` and moving all of `main`; the strict second try (`run(..., true)`) now requires
  `strict_retry_proven` (single-frame proof, or doubled relative/absolute hold-out margin). `open_rim_cup(3mm)` and all
  fault-free `good short` / `probe5` passes stay bit-identical (`a_good_open_rim_cup_pass_is_left_bit_for_bit`).
- **D (`9f356a8e`) — No-evidence group not carried across a jump:** when a non-contradicting group shares too little
  surface (`fit_judged < min_judged`) and two or more candidate places span a persistent step in `main`
  (`has_jump_between > hold.cut * hold.mm`, immune to single-frame outliers), leave the group at its stored poses and
  state in both its `NotChecked` verdict and `Report::summary()` that its place could not be determined
  (`a_group_without_evidence_is_not_carried_across_a_jump`). Smooth drift still carries unchecked groups.
- **E (`d77c79a0`) — Truthful summaries and flat-surface symmetry notice:** sparse views and unchecked frames are named
  on `"No clear gain"` and `Decision::Changed` as well as `"Nothing to improve"`; aside-only `"Changed."` never prints
  `"Nothing to improve"`; `"the places of the others improved"` is never said when any frame is unchecked (and now
  handles 12–19 frame passes); `Verdict::SetAside` uses `Evidence::contradicts_by_free_for` (same `conflict - 2 *
  usual.through` measure as the decision); `flat_surfaces_dominate` warns in plain wording (`docs/architecture/ui-wording.md`)
  when flat surfaces dominate so 90- or 180-degree turns cannot be ruled out without a telling feature
  (`summary_warns_on_flat_faced_symmetry_and_sparse_changed_passes`).
- **F (`b561d4e7`) — Low-priority fixes:** 1–2 frame groups require stronger evidence before set-aside (`pairs >= 4`,
  doubled free-space/fit thresholds, 0.80 carried-quality floor matching `local_quality`); kept the midpoint flat-slide
  test and added `midpoint_flat_slide_test_marks_smooth_slide_weak_and_keeps_link_sound` (on 300 mm `brick` pairs where
  `directions[0].1 <= surely_held_mm` and `smooth_slide` decides) plus
  `one_or_two_frame_groups_are_not_set_aside_on_borderline_half_res_fit`.

### Before (`c1cc213c`) and after (`b561d4e7`)

Seeds `101..=106` plus three new unused seeds `701, 702, 703` (9 seeds total; release builds, `CARGO_INCREMENTAL=0`,
`-j 4`). Wrong share is mean across the group (`start -> end`); right aside and good passes changed are totals across
the group; time is mean seconds per pass.

| Suite / group | Passes | Wrong % before (`c1cc213c`) | Wrong % after (`b561d4e7`) | Right aside B -> A | Good chg B -> A | Time/pass B -> A |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `review_passes` `block` `sparse 0` `good` (9 seeds) | 9 | 0.0 -> 0.0 | 0.0 -> 0.0 | 0 -> 0 | 0 -> 0 | 8.9 -> 9.9 s |
| `review_passes` `block` `sparse 0` `sym` (9 seeds) | 9 | 29.7 -> 0.1 | 29.7 -> 0.1 | 0 -> 0 | — | 10.2 -> 11.5 s |
| `review_passes` `block` `sparse 0` `driftturn` (9 seeds) | 9 | 49.6 -> 0.0 | 49.6 -> 0.0 | 0 -> 0 | — | 12.2 -> 13.7 s |
| `review_passes` `block` `sparse 0` `jumpturn` (9 seeds, 50/50) | 9 | 50.0 -> 15.3 | 50.0 -> 16.9 | 312 -> 198 | — | 10.3 -> 10.7 s |
| `review_passes` `block` `sparse 0` `fifthturn` (9 seeds, 50/50) | 9 | 50.0 -> 5.6 | 50.0 -> 16.7 | 241 -> 0 | — | 16.1 -> 16.1 s |
| `review_passes` `block` `SPARSE=1` `sym` (9 seeds) | 9 | 29.7 -> 11.9 | 29.7 -> 0.0 | 57 -> 0 | — | 10.3 -> 10.2 s |
| `review_passes` `block` `SPARSE=1` `driftturn` (9 seeds) | 9 | 49.6 -> 13.2 | 49.6 -> 0.0 | 0 -> 0 | — | 13.0 -> 13.2 s |
| `review_passes` `block` `SPARSE=1` `jumpturn`/`fifthturn` (18, 50/50) | 18 | 50.0 -> 35.5 | 50.0 -> 50.0 | 793 -> 0 | — | 10.3 -> 10.0 s |
| `review_passes` `block` `SPARSE=1 BOTH=1` `sym` (9 seeds) | 9 | 29.7 -> 16.3 | 29.7 -> 0.0 | 85 -> 0 | — | 10.4 -> 7.6 s |
| `review_passes` `block` `SPARSE=1 BOTH=1` `driftturn` (9 seeds) | 9 | 49.6 -> 15.4 | 49.6 -> 0.0 | 44 -> 0 | — | 14.0 -> 10.7 s |
| `review_passes` `block` `SPARSE=1 BOTH=1` `jump`/`fifth` (18, 50/50) | 18 | 50.0 -> 28.7 | 50.0 -> 50.0 | 942 -> 0 | — | 11.4 -> 8.4 s |
| `review_passes` `brick` `sparse 0` `good`/`sym`/`jump`/`drift` (36) | 36 | 32.2 -> 0.0 | 32.2 -> 0.0 | 0 -> 0 | 0 -> 0 | 10.1 -> 9.8 s |
| `review_passes` `brick` `sparse 0` `fifthturn` (9 seeds, 50/50) | 9 | 50.0 -> 28.7 | 50.0 -> 30.0 | 132 -> 0 | — | 11.9 -> 11.4 s |
| `review_passes` `brick` `SPARSE=1` `sym`/`drift` (18) | 18 | 39.4 -> 0.0 | 39.4 -> 0.0 | 0 -> 0 | — | 13.3 -> 12.5 s |
| `review_passes` `brick` `SPARSE=1` `jumpturn` (9 seeds, 50/50) | 9 | 50.0 -> 0.0 | 50.0 -> 5.6 | 0 -> 0 | — | 11.9 -> 12.0 s |
| `review_passes` `brick` `SPARSE=1` `fifthturn` (9 seeds, 50/50) | 9 | 50.0 -> 23.2 | 50.0 -> 32.4 | 50 -> 174 | — | 15.2 -> 14.2 s |
| `review_passes` `brick` `SPARSE=1 BOTH=1` `sym`/`drift` (18) | 18 | 39.4 -> 0.0 | 39.4 -> 0.0 | 0 -> 0 | — | 11.4 -> 12.2 s |
| `review_passes` `brick` `SPARSE=1 BOTH=1` `jumpturn` (9, 50/50) | 9 | 50.0 -> 0.0 | 50.0 -> 5.6 | 0 -> 0 | — | 9.2 -> 10.2 s |
| `review_passes` `brick` `SPARSE=1 BOTH=1` `fifthturn` (9, 50/50) | 9 | 50.0 -> 34.0 | 50.0 -> 35.5 | 123 -> 0 | — | 12.4 -> 13.9 s |
| `hard_passes` full seed 101 (247 passes) | 247 | 15.1 -> 5.5 | 15.1 -> 3.5 | 13 -> 0 | 1/20 -> 0/20 | 1.20 -> 1.97 s |
| `hard_passes` full seeds 101–104 after (988 passes) | 988 | *(seed 101 above)* | 15.1 -> 3.2 | — -> 0 | — -> 0/80 | — -> 1.82 s |
| `hard_passes` `drift`+`good short` seeds 102–103 (184 passes) | 184 | 6.8 -> 0.0 | 6.8 -> 0.0 | 12 -> 0 | 2/40 -> 0/40 | 1.25 -> 1.52 s |
| `hard_passes` `gap`+`good short` all 9 seeds after (1,260 passes) | 1260 | *(s101: 10.2 -> 3.6)* | 10.2 -> 0.1 | *(s101: 13)* -> 0 | *(s101: 1/20)* -> 0/180 | *(s101: 0.90)* -> 1.34 s |
| Probe 2 (thin fins, open rim, holes, glare, plates) | 32 | 0.0 -> 0.0 | 0.0 -> 0.0 | 0 -> 0 | 1 -> 0 | — |
| Probe 3 (90°/180° symmetric flat-faced parts) | 18 | 53.0 -> 42.0 | 53.0 -> 42.1 | 0 -> 0 | — | — |
| Probe 4 (29 cylinders, spheres, plates, rails — all refused) | 29 | 56.5 -> 56.5 | 56.5 -> 56.5 | 0 -> 0 | — | — |
| Probe 5 (12 diverse good passes, seeds 201–212) | 12 | 0.0 -> 0.0 | 0.0 -> 0.0 | 0 -> 0 | 0 -> 0 | — |
| Probe 6 (24 `half-way 10` + 6 `brick fifthturn`) | 30 | 34.9 -> 25.1 | 34.9 -> 8.3 | 114 -> 0 | — | — |
| Probe 7 (`flat_wall`, curved walls, `brick`, `Look` invariants) | 18 | — | — | — | — | — |
| `brick425` (brick at 425 mm, seeds 101–103) | 3 | 49.6 -> 0.0 | 49.6 -> 0.0 | 0 -> 0 | — | — |
| Extra A (18 uncertainty cases) + B (`open_rim_cup`) + D (`heatsink`) | 22 | 29.2 -> 16.4 | 29.2 -> 11.2 | 179 -> 0 | 1 -> 0 | — |

In `hard_passes` full seed 101, flagged faults drop from **22 to 1**; on full seeds 102, 103 and 104 after, flagged
faults are **1, 0, 0** respectively (0 right frames aside and 0/80 good passes changed). Across all 9 seeds of
`hard_passes` `gap` + `good short` (1,260 passes after): `drift` (648) is `8.6 -> 0.0 %`, `first 3` (216) is `2.6 ->
0.1 %`, `half-way 10` (216) is `31.2 -> 0.3 %`, `good short` (180) is `0/180` changed, 0 right frames aside, 0 passes
flagged. (`hard_passes` baseline was run in full on seed 101, on the 92-pass `drift,good short` subset for seeds 102–103,
and 122/140 of `gap,good short` seed 102 before the time limit; all 9 seeds ran in full on `review_passes` before and
after, and all 9 seeds ran on `hard_passes` `gap,good short` after.)

### Everything that got worse or stays open

- **`bracket long 600 drift 3` (seeds 101 and 103):** wrong share `0.0 -> 0.2 %` (1 of 600 frames left unchecked at
  `2.85°` / `2.50°`, vs `0.16°` before on seed 101; seed 102 stayed `0.0 %`, `0.14°`).
- **`block gap * first 3 half` (seeds 102, 106) and `block gap78 first3` (extra A):** left unchanged at `2.3–2.6 %`
  (`No clear gain`) instead of repaired, because only 1 frame moves (`few`) and it cannot be proven wrong on its own
  (the intended trade-off of Fix C so fault-free passes stay bit-identical).
- **`brick` `SPARSE=1` `fifthturn` (seeds 104 and 105, 50/50 split):** after Fix A, seeds 104 and 105 had one side win
  above the 1.5× split bar on sparse flat faces, setting aside 96 and 78 frames from the first half (`wrong 4.2 %` and
  `17.3 %`, vs `0` and `24` aside with `19.8 %` and `47.2 %` wrong before).
- **`block` `sparse 0` `jumpturn` (seeds 101 and 703, 50/50 split):** two congruent 100-frame halves where 1 frame
  crossed over; the check picked the second half (`1.1 %` wrong, 99 frames from the first half aside).
- **`brick` `SPARSE=1` `jumpturn` (seed 703) and `SPARSE=1 BOTH=1` `jumpturn` (seed 702):** refused (`50.0 %` wrong,
  `0` aside) where `c1cc213c` had separated the two halves (`0.0 %` wrong).
- **`bracket sides 2x8 off 1` (seeds 101 and 102):** unchanged from `c1cc213c` (`0.88° -> 0.94°`, 1 flagged fault).
- **Flat-faced 90°/180° symmetric parts without a telling feature (Probe 3):** still cannot be checked by geometry
  alone (`sym_cube`, `twin_brick_pure`, `subtle_block` remain `36–50 %` wrong), and every such pass now carries the
  flat-surface symmetry warning in its summary.
- **Not tested in this sandbox:** the nine private real passes (files not present here), `scancraft-pipeline`
  `track_bench` runtime (compiled cleanly via `cargo check -p scancraft-pipeline --tests`), and UI integration.

Tests on the final code (`b561d4e7`): `CARGO_TARGET_DIR=/tmp/scancraft-target CARGO_INCREMENTAL=0 cargo test --release
-j 4 -p scancraft-refine`, exit code 0, **61 passed, 0 failed** (21 unit tests + 40 tests in `tests/checks.rs`, 233 s,
+28 s over baseline).
