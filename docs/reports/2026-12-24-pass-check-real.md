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

## Third review fixes (2026-12-26, branch `agent/j-20261226-000319-4400`)

The third review found six problems in the pass check. Five are fixed, each with a test that
fails on the code before the fix; one (finding 6) was measured three ways and deliberately
left as it was, with the numbers below. Commits: `6f2a3c97` (findings 2 and 1), `6b3ad6e1`
(findings 3 and 5), `aa7e4d9c` (finding 4). All numbers here are from this sandbox
(simulated passes; the nine private recordings are checked on the owner's side).

### Finding 2 (high): frames kept or moved to a wrong place — fixed

Wrong before: on `brick fifthturn` (half the pass turned 72°) seeds 4411 and 5522, about 27
kept frames ended 90° / 270-370 mm off, moved there by the check itself, verdict Main, text
speaking of "small drift"; on `block sym` one frame stayed 90° off inside a run whose other
frames were set aside. Flat faces fit in several places when the boss is out of view, and
such frames counted as Main.

Fix: a main-part frame the check moved to a new place, or that stays while its neighbours in
time were set aside or moved, counts as Main only when its place is proven against the
settled frames. The proof judges the empty-space view between the frame and six settled
partners at the place the check holds (a fit can slide along a flat face, so the place
itself is judged, not a refined one), summed over the partners, by the check's own
standards. A contradicted frame is set aside, back at its stored place.

Measured (review_passes, before -> after): `brick fifthturn` seed 4411 wrong 20.5 % -> 0.0 %
(73 -> 100 frames set aside), seed 5522 19.8 % -> 0.0 % (74 -> 100); `block sym` seed 4411
0.7 % -> 0.0 % and seed 5522 0.6 % -> 0.0 % (one more frame set aside). The other 26 matrix
cases are unchanged from before. Test `a_half_turned_run_is_set_aside_when_its_place_contradicts_the_settled_frames`
fails before (a frame kept at 89.9° / 333 mm off) and passes after.

What the proof costs (stated plainly): on `hard_passes` the family `block gap N first 3 half`
(a flat block seen with the half camera, first frame stored 3° turned) the old code moved
the frames to the right place on 7 of 741 passes (seeds 4411, 5522, 6633); the new code
refuses on those 7 ("No clear gain") and leaves the one wrong frame at 3.0° / 13.3 mm —
inside the 10° / 40 mm target, but a repair the old code made. On a flat face with the boss
out of view the old "repair" was a fit that happened to land right; the proof cannot exclude
a turned place there, so the check now refuses. The same passes ARE repaired under a
different noise realisation (see "How the numbers were produced" below), so these sit
exactly at the evidence threshold. This is the one target miss of this round; numbers in
"Targets".

### Finding 1 (high): a fault-free small or far pass bent and called "improved" — fixed

Wrong before: on the review's small/far cases (a 28x20x27 mm part, noisy depth, one ring of
100 or 200 frames at 300-380 mm, stored poses exact or jittered by 0.05° / 0.15 mm; seeds
8123, 9077, 31-35 at 380 mm, 2468 at 300 mm and with 200 frames) the worst frame went from
0.08° / 0.25 mm to 1.0-1.5° / 6-9 mm, and more than half the frames were called "weakly
held". The depth noise gives the pair fits a common bias, and the hold-out confirms it
because the hidden links carry the same bias.

Fix: a whole-pass move now needs the stored places to be contradicted beyond what the noise
does to a pair fit of this strength — measured from the scatter of the pair fits themselves
in their weak directions (`Settings::move_noise_ratio`, default 30; the fault-free
small/far passes measure 18-25, a real drift 40-72). Within the noise, the pass is left as
stored. A real drift of the same size on a well-held part is still improved (the `driftturn`
cases below). Test `a_fault_free_small_far_pass_is_left_as_stored` fails before (the pass
moved) and passes after (bit-for-bit as stored).

Measured after: all 18 small/far runs (the review's seeds, exact and jittered) keep every
frame bit-for-bit as stored — wrong 0.0 % -> 0.0 %, p95 identical (0.00°/0.0 mm exact,
0.07°/0.5 mm jittered), worst 0.08° / 0.7 mm, nothing set aside. The real-drift repairs are
unchanged (`driftturn` wrong 49.6 % -> 0.0 % on all six matrix runs, worst after
0.14-0.20° / 0.8-1.2 mm). One more good pass is no longer bent: `hard_passes` seed 5522
`bracket good short 2` was moved by the old code (worst 0.04° -> 0.12°, its GOOD PASS WORSE
flag) and is now left as stored (worst 0.05° / 0.2 mm, "No clear gain").

### Finding 6 (low): an unchecked frame carried further off — measured, deliberately not changed

The review's case (`hard_passes` `bracket long 600 drift 3`, seed 4411): one frame the check
could not check was carried from 2.00° / 8.9 mm off to 2.65° / 11.7 mm. Three ways were
measured (temporary switch, removed after measuring):

| What happens to an unchecked frame | Review's case (wrong % before -> after, worst °/mm) | 18 gap case-runs (seeds 4411/5522/6633) |
| --- | --- | --- |
| Carried on, as today | 33.0 -> 0.2, worst 2.00/8.9 -> 2.65/11.7 | all wrong -> 0.0, no right frame dropped |
| Left where it was stored | 33.0 -> 0.0, worst -> 0.13/0.6 | passes get MORE wrong, e.g. `bracket gap 47 drift 3` 26.5 -> 29.4 % (worst 2.04/9.1 -> 2.95/13.1), `block gap 47 drift 3` 22.2 -> 35.1 % |
| Set aside | 33.0 -> 0.0, worst -> 0.13/0.6 | 14 RIGHT frames dropped per gap case |

Leaving the frame where it was makes already-bad passes worse; setting it aside drops right
frames — both break the owner's rules. Carrying introduces no wrong frame in any run and
drops none; on the review's single case it leaves 0.2 % wrong (the carried frame, still
within the 10° / 40 mm target). So the check keeps carrying, and the summary says when
frames were not checked. **This finding is not fixed** in this run; it stays open with these
numbers. (It is fixed in run 2 — see "Third review fixes, run 2" at the end of this report.)

### Finding 3 (medium): the flat-turn warning on passes left as stored — fixed

Wrong before: "Flat surfaces dominate this pass, so 90- or 180-degree turns cannot be ruled
out" showed on fault-free passes the check left exactly as stored, right after "Nothing to
improve" (the review saw it on 10 of 30 fault-free parts; the baseline `brick twice good`
runs of seeds 4411/5522/6633 all showed it on an unchanged pass).

Fix: the warning is set only when the check changed the pass (frames moved or set aside). A
pass left as stored gets none, however flat the part; a pass the check did change keeps it
(a drift repair on a cube still warns). Test `flat_turn_warning_only_when_the_check_changed_the_pass`:
a fault-free 48-frame brick ring had the warning set before and has none after (fails
before, passes after); the changed-pass half guards against losing the warning altogether.

### Finding 5 (low): untrue or unclear sentences — fixed

Summaries rewritten after `docs/architecture/ui-wording.md`: first what was done and to how
many frames ("Changed. 13 set aside, 40 moved to a better place."), then at most one
sentence on what stays uncertain (flat turns, sparse views, or a weakly held direction, in
that order). "The kept frames already fit each other to within a millimetre" (an untested
claim, printed also after set-asides) is now "Every frame fits its neighbours as stored.";
"free space between the frames" and "predict hidden frames" are gone ("empty space", "the
frames left out of the check"); "0 frames set aside, the places of the others improved" now
counts the moved frames; a warning no longer sits next to "nothing to improve". New test
`summaries_use_plain_words_and_never_contradict_themselves`; the summary tests updated.

### Finding 4 (medium): no progress — fixed

New public entry point `refine_pass_with_progress(stored, settings, cancel, callback)`: the
callback receives the stage ("Reading frames", "Checking frame pairs", "Solving places",
"Weighing hidden frames", "Placing the parts", "Proving kept places", "Summarising",
"Done") and the share done 0.0-1.0. The share never goes backwards (a strict second try
continues in the share the first left), and the callback fires at least every second while
the check works — the hot loops report from inside (per frame read, per pair registered,
per hidden frame in the hold-out, per frame in the kept-place proof). `refine_pass` and
`refine_pass_traced` are unchanged.

Measured on the review's brick ring (200 frames, full resolution, noise; 7.2 s check): 58
reports over 7 stages, largest gap between reports 0.51 s, monotone, ending at Done 1.0.
Cancel: set 200 ms in, the check ended 0.02 s later (target below 1 s). Cancel was already
fast before the change — measured 0.00-0.02 s at offsets 0.2-15 s into a clean 600-frame
pass (22.3 s check) and a contaminated 200-frame pass (9.3 s) — because registration checks
the flag per pair, the solve per round, the hold-out per job and the kept-place proof per
frame; one unchecked stretch (the hold-out's per-hidden-frame loop) got a check too. Test
`progress_is_monotone_and_cancel_ends_the_check_within_a_second` does not compile before
the change (no progress entry point) and passes after.

### Final numbers, before -> after

| case | wrong % stored->after, old code | wrong % stored->after, new code | set aside old->new | far after | worst after deg/mm |
| --- | --- | --- | --- | --- | --- |
| block driftturn seed 4411 | 49.6->0.0 | 49.6->0.0 | 0->0 | 0 | 0.14/0.8 |
| block driftturn seed 5522 | 49.6->0.0 | 49.6->0.0 | 0->0 | 0 | 0.20/0.8 |
| block driftturn seed 6633 | 49.6->0.0 | 49.6->0.0 | 0->0 | 0 | 0.16/0.8 |
| block fifthturn seed 4411 | 50.0->0.0 | 50.0->0.0 | 100->100 | 0 | 0.00/0.0 |
| block fifthturn seed 5522 | 49.9->49.9 | 49.9->49.9 | 0->0 | 100 | 72.00/322.2 |
| block fifthturn seed 6633 | 50.0->0.0 | 50.0->0.0 | 100->100 | 0 | 0.00/0.0 |
| block good seed 4411 | 0.0->0.0 | 0.0->0.0 | 0->0 | 0 | 0.00/0.0 |
| block good seed 5522 | 0.0->0.0 | 0.0->0.0 | 0->0 | 0 | 0.00/0.0 |
| block good seed 6633 | 0.0->0.0 | 0.0->0.0 | 0->0 | 0 | 0.00/0.0 |
| block jumpturn seed 4411 | 50.0->0.0 | 50.0->0.0 | 100->100 | 0 | 0.00/0.0 |
| block jumpturn seed 5522 | 49.9->0.0 | 49.9->0.0 | 100->100 | 0 | 0.00/0.0 |
| block jumpturn seed 6633 | 50.0->0.0 | 50.0->0.0 | 100->100 | 0 | 0.00/0.0 |
| block sym seed 4411 | 29.7->0.7 | 29.7->0.0 | 59->60 | 0 | 0.00/0.0 |
| block sym seed 5522 | 29.7->0.6 | 29.7->0.0 | 59->60 | 0 | 0.00/0.0 |
| block sym seed 6633 | 29.7->0.0 | 29.7->0.0 | 60->60 | 0 | 0.00/0.0 |
| brick driftturn seed 4411 | 49.6->0.0 | 49.6->0.0 | 0->0 | 0 | 0.16/0.9 |
| brick driftturn seed 5522 | 49.6->0.0 | 49.6->0.0 | 0->0 | 0 | 0.14/1.2 |
| brick driftturn seed 6633 | 49.6->0.0 | 49.6->0.0 | 0->0 | 0 | 0.15/1.1 |
| brick fifthturn seed 4411 | 50.0->20.5 | 50.0->0.0 | 73->100 | 0 | 0.17/1.2 |
| brick fifthturn seed 5522 | 50.0->19.8 | 50.0->0.0 | 74->100 | 0 | 0.12/1.0 |
| brick fifthturn seed 6633 | 50.0->50.0 | 50.0->50.0 | 0->0 | 100 | 72.00/322.1 |
| brick good seed 4411 | 0.0->0.0 | 0.0->0.0 | 0->0 | 0 | 0.00/0.0 |
| brick good seed 5522 | 0.0->0.0 | 0.0->0.0 | 0->0 | 0 | 0.00/0.0 |
| brick good seed 6633 | 0.0->0.0 | 0.0->0.0 | 0->0 | 0 | 0.00/0.0 |
| brick jumpturn seed 4411 | 50.0->0.0 | 50.0->0.0 | 100->100 | 0 | 0.00/0.0 |
| brick jumpturn seed 5522 | 50.0->0.0 | 50.0->0.0 | 100->100 | 0 | 0.00/0.0 |
| brick jumpturn seed 6633 | 50.0->0.0 | 50.0->0.0 | 100->100 | 0 | 0.00/0.0 |
| brick sym seed 4411 | 29.2->0.0 | 29.2->0.0 | 60->60 | 0 | 0.00/0.0 |
| brick sym seed 5522 | 29.2->0.0 | 29.2->0.0 | 60->60 | 0 | 0.00/0.0 |
| brick sym seed 6633 | 29.2->0.0 | 29.2->0.0 | 60->60 | 0 | 0.00/0.0 |
| small part, dist/frames | wrong % stored->after, new code | p95 stored->after deg/mm | far after | worst after deg/mm |
| --- | --- | --- | --- | --- |
| seed 8123 dist 380 frames 100 | 0.0->0.0 | 0.00/0.0->0.00/0.0 | 0 | 0.00/0.0 |
| seed 8123 dist 380 frames 100 jitter | 0.0->0.0 | 0.07/0.5->0.07/0.5 | 0 | 0.08/0.6 |
| seed 9077 dist 380 frames 100 | 0.0->0.0 | 0.00/0.0->0.00/0.0 | 0 | 0.00/0.0 |
| seed 9077 dist 380 frames 100 jitter | 0.0->0.0 | 0.07/0.5->0.07/0.5 | 0 | 0.08/0.6 |
| seed 31 dist 380 frames 100 | 0.0->0.0 | 0.00/0.0->0.00/0.0 | 0 | 0.00/0.0 |
| seed 31 dist 380 frames 100 jitter | 0.0->0.0 | 0.07/0.5->0.07/0.5 | 0 | 0.08/0.6 |
| seed 32 dist 380 frames 100 | 0.0->0.0 | 0.00/0.0->0.00/0.0 | 0 | 0.00/0.0 |
| seed 32 dist 380 frames 100 jitter | 0.0->0.0 | 0.07/0.5->0.07/0.5 | 0 | 0.08/0.7 |
| seed 33 dist 380 frames 100 | 0.0->0.0 | 0.00/0.0->0.00/0.0 | 0 | 0.00/0.0 |
| seed 33 dist 380 frames 100 jitter | 0.0->0.0 | 0.07/0.5->0.07/0.5 | 0 | 0.08/0.7 |
| seed 34 dist 380 frames 100 | 0.0->0.0 | 0.00/0.0->0.00/0.0 | 0 | 0.00/0.0 |
| seed 34 dist 380 frames 100 jitter | 0.0->0.0 | 0.07/0.5->0.07/0.5 | 0 | 0.08/0.6 |
| seed 35 dist 380 frames 100 | 0.0->0.0 | 0.00/0.0->0.00/0.0 | 0 | 0.00/0.0 |
| seed 35 dist 380 frames 100 jitter | 0.0->0.0 | 0.07/0.5->0.07/0.5 | 0 | 0.08/0.6 |
| seed 2468 dist 300 frames 100 | 0.0->0.0 | 0.00/0.0->0.00/0.0 | 0 | 0.00/0.0 |
| seed 2468 dist 300 frames 100 jitter | 0.0->0.0 | 0.07/0.4->0.07/0.4 | 0 | 0.08/0.5 |
| seed 2468 dist 380 frames 200 | 0.0->0.0 | 0.00/0.0->0.00/0.0 | 0 | 0.00/0.0 |
| seed 2468 dist 380 frames 200 jitter | 0.0->0.0 | 0.07/0.5->0.07/0.5 | 0 | 0.08/0.6 |

| hard_passes suite (247 passes per seed) | fault flags old->new | more wrong | repaired lost | p95 worse | right lost | far after (new vs old) |
| --- | --- | --- | --- | --- | --- | --- |
| hard_passes seed 4411 (247 passes) | 0->0 | 1 | 1 | 0 | 0 | 5 (new vs old: 0) |
| hard_passes seed 5522 (247 passes) | 1->0 | 4 | 4 | 0 | 0 | 6 (new vs old: 0) |
| hard_passes seed 6633 (247 passes) | 1->1 | 2 | 2 | 0 | 0 | 4 (new vs old: 0) |

### Fresh seeds 9001/9002/9003 (chosen after the code was finished)

The fixes generalise to seeds nobody used while coding: all six fault-free `good` runs are left exactly as stored, all six `sym` and all six `driftturn` runs are repaired identically to the old code (driftturn worst after 0.13-0.18° / 0.9-1.2 mm), and two more cases of the finding-2 bug are fixed — `brick fifthturn` 9002/9003, where the old code left 19.1/21.8 % wrong with the text "small drift may remain" and the new code reaches 0.0 % (100 set aside, none of them right). The fresh refusals are honest: the check moves nothing there (UNCHANGED) and the far frames were wrong as stored. `block jumpturn`/`block fifthturn` 9002 are the sharp case: the old code reached wrong 50.0 -> 1.0 % by setting aside 99 frames that scored RIGHT as stored; the new code refuses and sets aside nothing — discarding right-scoring frames to make a pass look consistent is what the owner's rules forbid. The scorer re-anchors (best-anchor rule), so the old "1.0 %" there is consistency up to a global pose, not proof the old choice was the true one.

| case | wrong % old code stored->after | wrong % new code stored->after | set aside new (right) | far after new | worst after new deg/mm | decision new |
| --- | --- | --- | --- | --- | --- | --- |
| block twice good seed 9001 sparse 0 | 0.0->0.0 | 0.0->0.0 | 0 (right 0) | 0 | 0.00/0.0 | UNCHANGED: Every frame fits its neighbours as stored |
| block twice good seed 9002 sparse 0 | 0.0->0.0 | 0.0->0.0 | 0 (right 0) | 0 | 0.00/0.0 | UNCHANGED: Every frame fits its neighbours as stored |
| block twice good seed 9003 sparse 0 | 0.0->0.0 | 0.0->0.0 | 0 (right 0) | 0 | 0.00/0.0 | UNCHANGED: Every frame fits its neighbours as stored |
| block twice sym seed 9001 sparse 0 | 29.7->0.0 | 29.7->0.0 | 60 (right 0) | 0 | 0.00/0.0 | changed aside-only |
| block twice sym seed 9002 sparse 0 | 29.7->0.0 | 29.7->0.0 | 60 (right 0) | 0 | 0.00/0.0 | changed aside-only |
| block twice sym seed 9003 sparse 0 | 29.7->0.0 | 29.7->0.0 | 60 (right 0) | 0 | 0.00/0.0 | changed aside-only |
| block twice jumpturn seed 9001 sparse 0 | 50.0->50.0 | 50.0->50.0 | 0 (right 0) | 100 | 90.00/387.6 | UNCHANGED: The kept part of the scan contradicts itself, and |
| block twice jumpturn seed 9002 sparse 0 | 50.0->1.0 | 50.0->50.0 | 0 (right 0) | 100 | 90.00/387.6 | UNCHANGED: The scan falls into parts that contradict each ot |
| block twice jumpturn seed 9003 sparse 0 | 50.0->50.0 | 50.0->50.0 | 0 (right 0) | 100 | 90.00/387.6 | UNCHANGED: The kept part of the scan contradicts itself, and |
| block twice driftturn seed 9001 sparse 0 | 49.6->0.0 | 49.6->0.0 | 0 (right 0) | 0 | 0.14/1.2 | changed+moved |
| block twice driftturn seed 9002 sparse 0 | 49.6->0.0 | 49.6->0.0 | 0 (right 0) | 0 | 0.15/0.9 | changed+moved |
| block twice driftturn seed 9003 sparse 0 | 49.6->0.0 | 49.6->0.0 | 0 (right 0) | 0 | 0.15/1.0 | changed+moved |
| block twice fifthturn seed 9001 sparse 0 | 50.0->50.0 | 50.0->50.0 | 0 (right 0) | 100 | 72.00/322.2 | UNCHANGED: The kept part of the scan contradicts itself, and |
| block twice fifthturn seed 9002 sparse 0 | 50.0->1.0 | 50.0->50.0 | 0 (right 0) | 100 | 72.00/322.2 | UNCHANGED: The scan falls into parts that contradict each ot |
| block twice fifthturn seed 9003 sparse 0 | 50.0->0.0 | 50.0->0.0 | 100 (right 0) | 0 | 0.00/0.0 | changed aside-only |
| brick twice good seed 9001 sparse 0 | 0.0->0.0 | 0.0->0.0 | 0 (right 0) | 0 | 0.00/0.0 | UNCHANGED: Every frame fits its neighbours as stored |
| brick twice good seed 9002 sparse 0 | 0.0->0.0 | 0.0->0.0 | 0 (right 0) | 0 | 0.00/0.0 | UNCHANGED: Every frame fits its neighbours as stored |
| brick twice good seed 9003 sparse 0 | 0.0->0.0 | 0.0->0.0 | 0 (right 0) | 0 | 0.00/0.0 | UNCHANGED: Every frame fits its neighbours as stored |
| brick twice sym seed 9001 sparse 0 | 29.2->0.0 | 29.2->0.0 | 60 (right 0) | 0 | 0.00/0.0 | changed aside-only |
| brick twice sym seed 9002 sparse 0 | 29.2->0.0 | 29.2->0.0 | 60 (right 0) | 0 | 0.00/0.0 | changed aside-only |
| brick twice sym seed 9003 sparse 0 | 29.2->0.0 | 29.2->0.0 | 60 (right 0) | 0 | 0.00/0.0 | changed aside-only |
| brick twice jumpturn seed 9001 sparse 0 | 50.0->0.0 | 50.0->0.0 | 100 (right 0) | 0 | 0.00/0.0 | changed aside-only |
| brick twice jumpturn seed 9002 sparse 0 | 50.0->0.0 | 50.0->0.0 | 100 (right 0) | 0 | 0.00/0.0 | changed aside-only |
| brick twice jumpturn seed 9003 sparse 0 | 50.0->0.0 | 50.0->0.0 | 100 (right 0) | 0 | 0.00/0.0 | changed aside-only |
| brick twice driftturn seed 9001 sparse 0 | 49.6->0.0 | 49.6->0.0 | 0 (right 0) | 0 | 0.13/0.9 | changed+moved |
| brick twice driftturn seed 9002 sparse 0 | 49.6->0.0 | 49.6->0.0 | 0 (right 0) | 0 | 0.15/1.0 | changed+moved |
| brick twice driftturn seed 9003 sparse 0 | 49.6->0.0 | 49.6->0.0 | 0 (right 0) | 0 | 0.18/1.1 | changed+moved |
| brick twice fifthturn seed 9001 sparse 0 | 50.0->50.0 | 50.0->50.0 | 0 (right 0) | 100 | 72.00/322.1 | UNCHANGED: The kept part of the scan contradicts itself, and |
| brick twice fifthturn seed 9002 sparse 0 | 50.0->19.1 | 50.0->0.0 | 100 (right 0) | 0 | 0.14/0.7 | changed+moved |
| brick twice fifthturn seed 9003 sparse 0 | 50.0->21.8 | 50.0->0.0 | 100 (right 0) | 0 | 0.21/1.0 | changed+moved |

Fresh seeds on the small-part cases (the old binary predates the `--parts small` mode, so no old column):

| case | wrong % stored->after | set aside (right) | p95 after deg/mm | far after | worst after deg/mm | decision |
| --- | --- | --- | --- | --- | --- | --- |
| small twice good seed 9001 sparse 0 dist 380 frames 100 | 0.0->0.0 | 0 (right 0) | 0.00/0.0 | 0 | 0.00/0.0 | UNCHANGED: No clear gain |
| small twice good seed 9001 sparse 0 dist 380 frames 100 jitter | 0.0->0.0 | 0 (right 0) | 0.07/0.5 | 0 | 0.08/0.6 | UNCHANGED: No clear gain |
| small twice good seed 9002 sparse 0 dist 380 frames 100 | 0.0->0.0 | 0 (right 0) | 0.00/0.0 | 0 | 0.00/0.0 | UNCHANGED: No clear gain |
| small twice good seed 9002 sparse 0 dist 380 frames 100 jitter | 0.0->0.0 | 0 (right 0) | 0.07/0.5 | 0 | 0.08/0.6 | UNCHANGED: No clear gain |
| small twice good seed 9003 sparse 0 dist 380 frames 100 | 0.0->0.0 | 0 (right 0) | 0.00/0.0 | 0 | 0.00/0.0 | UNCHANGED: No clear gain |
| small twice good seed 9003 sparse 0 dist 380 frames 100 jitter | 0.0->0.0 | 0 (right 0) | 0.07/0.5 | 0 | 0.08/0.6 | UNCHANGED: No clear gain |


### How the numbers were produced (read this before comparing single runs)

- `review_passes` and `hard_passes` were run as full matrices/seeds on the old binaries
  (base `agent/j-20261225-140804-aea0`, kept in `/tmp/baseline-bin`) and on the final
  binaries, same commands. `hard_passes.rs` is untouched by this branch and the shared
  `support/parts.rs` / `support/score.rs` diffs are pure additions (a new `small_part`
  shape; new `p95`/`far` score fields computed from the already-existing error list), so
  old and new full runs see byte-identical simulated depth and score the same way.
- The check itself is deterministic: the same isolated run repeated 3 times gives
  bit-identical results.
- One pre-existing quirk of the `hard_passes` harness: its picture cache seeds the simulated
  noise with the cache size at insertion time, so a pass run with `--only` gets a different
  noise realisation than the same pass inside a full seed run. Single-pass re-runs are
  therefore NOT comparable to full-run rows; the old-vs-new full-run comparisons above are.
  This quirk is what makes the 5 `gap first 3 half` refusals look contradictory when
  re-run in isolation (they repair there) — they sit at the evidence threshold.
- Fresh seeds 9001, 9002, 9003 (verified unused anywhere in the repository before the run)
  were chosen after the code was finished and run on BOTH the old and the final binaries
  (full matrix, 30 runs each; the old binary predates the `--parts small` mode, so the
  fresh small-part rows have no old column). Note the harness scores with a best-anchor
  rule: a global transform shared by all kept frames is absorbed, so "wrong" measures
  consistency up to one global pose, and the "(right N)" column counts set-aside frames
  that scored right as stored under the before-anchor.

### Targets

- **No kept frame more than 10° / 40 mm off in any run — met everywhere the check acted;
  the only violations are pre-existing honest refusals, bit-identical to the old code.**
  `review_passes`: `block fifthturn` seed 5522 and `brick fifthturn` seed 6633 refuse with
  "The kept part of the scan contradicts itself, and no side is clearly the right one"
  (100 kept frames at 72.0° / 322 mm, wrong 49.9 % and 50.0 % before and after — identical
  to the old code; the check moved nothing there). `hard_passes`: the `free ball` /
  `free cylinder` passes (a free ball looks the same turned) and `bracket gap 47 half-way 10`
  refuse with "The shape does not hold the scan" — 15 passes across seeds
  4411/5522/6633, every one with worst °/mm after bit-identical to the old code. On the
  fresh seeds, six more runs refuse UNCHANGED (`block jumpturn` 9001/9002/9003, `block
  fifthturn` 9001/9002, `brick fifthturn` 9001; far 100, worst 72-90° / 322-388 mm, wrong
  identical to stored — the check moved nothing there; the old code refuses identically on
  9001/9003 and on `brick fifthturn` 9001). In every other run of every suite the worst
  kept frame after the check is within 0.2° / 1.2 mm (review matrix) and no run has kept
  frames beyond 10° / 40 mm except these refusals.
- **No right frame set aside — met.** 0 right frames set aside in all 30 review-matrix runs
  and 0 right-frame fault flags in `hard_passes` seeds 4411, 5522, 6633 (741 passes).
- **No pass worse than stored by more than 0.1° / 0.3 mm at 95 % — met.** 0 of 30 review
  runs and 0 of 247 hard passes per seed (4411, 5522, 6633) exceed it; the small-part cases
  keep their p95 bit-identical (0.00/0.0 and 0.07/0.5 before and after).
- **What is repaired today is still repaired — NOT fully met, 7 passes of 741 (plus 2 fresh
  review cases, see below).** All review-matrix repairs on the known seeds are kept
  (`driftturn`, `jumpturn`, `sym` and the separable `fifthturn` cases reach wrong 0.0 % as
  before). In `hard_passes`, 7 passes of the family `block gap N first 3 half` (seed 4411:
  `gap 187`; seed 5522: `gap 94/117/140/187`; seed 6633: `gap 62/78`) were moved to the
  right place by the old code (wrong 2.5 % -> 0.0 %, worst -> 0.3° / 1.6 mm) and are now
  refused ("No clear gain"), leaving one wrong frame at 3.0° / 13.3 mm — within the
  10° / 40 mm target, no right frame dropped, p95 unchanged. Cause: the finding-2 proof
  cannot exclude a turned place on a flat block face with the boss out of view, and the old
  repair there was a fit that happened to land right. On the fresh seeds, `block jumpturn`
  and `block fifthturn` seed 9002 show the same trade-off in a sharper form: the old code
  reached wrong 50.0 -> 1.0 % by setting aside 99 frames that scored RIGHT as stored
  (the harness's "(right 99)" column), while the new code refuses and sets aside nothing.
  Discarding frames that score right to make a pass look consistent is exactly what the
  owner's rules forbid, so the new refusal is counted as honest, not as a regression — but
  it is listed here so the trade-off is visible. Refusing honestly instead of guessing was
  the owner's rule for exactly this situation; the miss is stated with numbers rather than
  tuned away. No pass is MORE wrong after than before beyond these cases.

### What stays open

- Finding 6 is not fixed in this run (measured above): an unchecked frame can still be carried
  further off than it was stored; the alternatives measured worse against the owner's rules.
  Fixed in run 2 — see "Third review fixes, run 2" at the end of this report.
- The 7 `block gap N first 3 half` repairs listed under "Targets" are lost; recovering them
  needs evidence that separates a flat-face fit from a turned place without guessing.
- Pre-existing, bit-identical before and after this work: `hard_passes` seed 6633
  `bracket sides 2x8 off 1` keeps its GOOD PASS WORSE flag (the check moves the pass; the
  worst frame goes 0.875° -> 0.936° while its mm improves 3.83 -> 3.75; 8 of 16 frames are
  not checked). Seed 5522's old flag (`bracket good short 2`) is gone — that pass is now
  left as stored.
- The nine private real passes are checked on the owner's side; not run here.
- No button in the app yet; the progress callback is library-only so far.
- Pre-existing, unchanged by this work: on `block jumpturn` two congruent halves can still
  be told apart only by one crossing frame (the check picks one half; see "Independent
  review fixes" above), flat-faced 90°/180° symmetric parts without a telling feature still
  cannot be checked by geometry alone, and the `hard_passes` picture-cache noise quirk
  described above makes single-pass re-runs incomparable to full runs.

Tests on the final code (`aa7e4d9c`; the commits after it touch only this report and
`AGENTS.md`): `cargo test --release -j 4 -p scancraft-refine -- --skip discovery`,
exit code 0, 21 unit tests + 45 tests in `tests/checks.rs` pass (re-run 03:49-04:00 UTC on
the final binaries, 677 s while the benchmark matrix shared the machine; the same suite
passed in 313 s uncontended earlier on the same commit).

## Third review fixes, run 2 (2026-12-26, branch `agent/j-20261226-000319-4400`)

Run 2 fixed finding 6, the one finding run 1 left open. Commit `7a2411b1` (fix and test),
then this section. "Before" below is the code run 1 finished on (`ebaa9a97`: findings 1-5
fixed, finding 6 open); "after" is `7a2411b1`. All numbers are from this sandbox (simulated
passes; the nine private recordings are checked on the owner's side).

### Finding 6 (low): an unchecked frame carried further off — fixed

Wrong before: a group the check could not place was carried by the *first listed* candidate
place, even when its own stored place fit the settled frames better. The review's case
(`hard_passes` `bracket long 600 drift 3`, seed 4411): one unchecked frame was carried from
2.00° / 8.9 mm off to 2.67° / 12.0 mm, verdict "not checked", and the summary did not say it
moved. Run 1 measured three global responses (always carry / always stay / always set aside):
staying makes the gap passes more wrong (26.5 -> 29.4 %), setting aside drops 14 right frames
per gap case — both break the owner's rules.

Fix — a fourth way, per group, by evidence: in `places()` the candidate places are now ordered
non-contradicted first and, among them, by how well the evidence fits (best first, stable
sort). A frame whose stored place fits the settled frames best stays bit for bit; a frame
whose stored place fits badly is still carried to the place that fits and repaired; places
that contradict keep their listed order, and silent ties (nothing judged) keep theirs, so a
group with no evidence either way still follows the main part it was stored against and the
gap repairs are unchanged. The verdict reason says when a frame stays ("It fits the rest of
the pass best where it was stored, so it stays there."), and the summary counts those frames
separately from the ones that could not be checked: "Changed. 197 frames moved to a better
place, 1 frame not checked, 1 frame left where it was stored."

Test first: `unchecked_frame_stays_where_stored_when_that_place_fits_best` (200-frame bracket
ring, stored drift 0.015°/frame; frame 0 unlinked and stored exactly right, frame 138 unlinked
and stored 2.1° off by the drift). On the old code it fails — frame 0 is carried from
0.00° / 0.00 mm to 2.69° / 12.18 mm — and on the fixed code it passes: frame 0 stays bit for
bit with the stayed reason and the summary clause, frame 138 is still carried to the place
that fits and repaired (2.07° / 9.90 mm -> 0.08° / 0.85 mm), and the main part's drift is
still repaired (worst 2.99° -> 0.18°).

Measured, before -> after:

- The review's case, full `hard_passes` run seed 4411: before, wrong went 33.02 % -> 0.19 %
  and the worst kept frame 2.00° / 8.9 mm -> 2.67° / 11.96 mm; after, wrong goes
  33.02 % -> 0.0 % and the worst kept frame 2.00° / 8.9 mm -> 0.16° / 0.64 mm.
  (A `--only "long 600"` spot check on both binaries, same
  noise realisation: before 2.00/8.9 -> 2.65/11.7, wrong 33.0 -> 0.2 %; after 2.00/8.9 ->
  0.13/0.6, wrong 33.0 -> 0.0 %. `--only` runs see a different noise than full runs — the
  harness's picture-cache quirk — so only same-mode comparisons are valid.)
- `hard_passes` seeds 4411, 5522, 6633 (741 passes): exactly **one** pass changes — the
  review's case above. Every other pass is bit-identical: 0 passes more wrong, 0 repairs
  lost, 0 passes with surface p95 worse by more than 0.3 mm, 0 right-frame flags, and the 15
  passes with a kept frame beyond 10° / 40 mm are the same pre-existing honest refusals as
  before (free ball / free cylinder, `bracket gap 47 half-way 10`), 0 new.
- `review_passes` matrix, block and brick x good/sym/jumpturn/driftturn/fifthturn x seeds
  4411/5522/6633 (30 runs): 0 cases changed, every number identical. The 2 runs with kept
  frames beyond 10° / 40 mm (`block fifthturn` 5522, `brick fifthturn` 6633) are the same
  pre-existing honest refusals, bit-identical; 0 right frames set aside everywhere.
- The small/far cases of finding 1 (18 runs): every number identical — the finding-1 fix is
  untouched (wrong 0.0 % -> 0.0 %, p95 bit-identical, worst unchanged). Two Unchanged-pass
  summaries change wording (below).
- Fresh seeds 6111, 7222, 8333 (chosen after the code was finished; never used before):
  the 30-run review matrix and the 6 small/far runs are **byte-identical** between before
  (`ebaa9a97`, rebuilt for this comparison) and after — the fix changes nothing there. The
  flagged runs on these seeds are pre-existing and identical on both sides (see Targets).
  A fresh `hard_passes` run (seed 6111, 247 passes) likewise changes exactly **one** pass —
  `bracket long 600 drift 3` again: before, worst kept frame 2.00° / 8.9 mm -> 2.74° / 12.01 mm
  and wrong 33.02 -> 0.19 %; after, -> 0.19° / 0.61 mm and wrong -> 0.0 %. The other 246
  passes are bit-identical: 0 more wrong, 0 repairs lost, 0 p95 worse, 0 right-frame flags,
  and the 4 far passes are the same pre-existing free ball / free cylinder refusals, 0 new.

One wording consequence, stated plainly: on two fault-free small/far runs (`small good` seed
34 and seed 2468, 100 frames at 380 mm, decision Unchanged) the summary drops the clause
"and 1 frame could not be checked against the rest of the pass". That frame was judged
against the rest (300+ judged pairs) and fits as stored — it now carries the stayed reason —
so the old clause was untrue for it. Before: "Unchanged. Every frame fits its neighbours as
stored, but some frames have too few depth points, so empty space could not be checked
everywhere and 1 frame could not be checked against the rest of the pass." After: the same
sentence without the last clause. No number changes on those runs.

The before/after numbers in one table ("before" = `ebaa9a97`, "after" = `7a2411b1`):

| Suite | Runs | Changed by this fix | Before -> after |
| --- | --- | --- | --- |
| `review_passes` block/brick x 5 faults x seeds 4411/5522/6633 | 30 | 0 cases | every number identical; all repairs kept (`driftturn` wrong 49.6 -> 0.0 % as before); 0 right frames set aside; 2 far runs are the same pre-existing refusals |
| `hard_passes` seeds 4411/5522/6633 | 741 passes | 1 pass (the review's case) | `bracket long 600 drift 3` seed 4411: worst kept frame before 2.00°/8.9 mm -> 2.67°/11.96 mm, after 2.00°/8.9 mm -> 0.16°/0.64 mm; wrong before 33.02 -> 0.19 %, after 33.02 -> 0.0 %; all other 740 passes bit-identical, 0 repairs lost, 0 p95 worse, 0 new far passes |
| small/far cases of finding 1 (seeds 8123, 9077, 31-35, 2468) | 18 | 0 numbers; 2 summary wordings | every frame bit-for-bit as stored, p95 identical (finding 1 untouched); 2 Unchanged summaries drop an untrue clause (above) |
| fresh seeds 6111/7222/8333, review matrix | 30 | 0 cases | byte-identical before/after; pre-existing flagged runs identical on both sides (Targets below) |
| fresh seeds 6111/7222/8333, small/far | 6 | 0 | byte-identical before/after; all bit-for-bit as stored |
| fresh seed 6111, `hard_passes` | 247 passes | 1 pass (same family as the review's case) | `bracket long 600 drift 3`: worst kept frame before 2.00°/8.9 mm -> 2.74°/12.01 mm, after -> 0.19°/0.61 mm; wrong before 33.02 -> 0.19 %, after -> 0.0 %; other 246 passes bit-identical, 0 new far passes |

### Targets (run 2)

- **No kept frame more than 10° / 40 mm off — met everywhere the check acted on the known
  seeds; the violations are pre-existing and bit-identical before and after this fix.**
  Known seeds: the 2 review-matrix refusals and the 15 `hard_passes` refusals listed above
  (the check moved nothing there). Fresh seeds: three honest refusals (`block jumpturn` 6111
  worst 90.0°/387.6 mm, `block fifthturn` 7222 72.0°/322.2 mm, `brick fifthturn` 7222
  72.0°/322.1 mm — wrong identical to stored, bit-identical before/after), and two runs
  where the check *acts* on a congruent-halves pass: `brick fifthturn` 6111 keeps frames at
  worst 90.08°/407.3 mm (wrong 50.0 -> 48.2 %, 70 set aside of which 33 score right) and
  `brick fifthturn` 8333 at 90.09°/407.4 mm (wrong 50.0 -> 49.1 %, 72 set aside of which 35
  score right). Both are bit-identical before and after this fix, and the pre-run-1 code
  shows the same shape (67/64 set aside, 33/35 scoring right, same worst) — the known
  congruent-halves limit, not a regression of this round. Stated with numbers rather than
  tuned away.
- **No right frame set aside — met on all known seeds** (0 in 30 review runs, 0 right-frame
  flags in 741 hard passes). On the fresh seeds the two `brick fifthturn` runs above set
  aside 33/35 frames that score right under the harness's best-anchor rule — bit-identical
  before and after this fix; with two congruent halves either half scores right relative to
  the other, which is the same open limit.
- **No pass worse than stored by more than 0.1° / 0.3 mm at 95 % — met.** 0 of 30 review
  runs, 0 of 741 hard passes, 0 of 18 small/far runs; the small/far p95 stays bit-identical.
- **What is repaired today is still repaired — met.** All review-matrix repairs are
  identical; in `hard_passes` 0 repairs are lost (the 7 `block gap N first 3 half` refusals
  from run 1 stay refused — no new losses), and the review's own case improves from 0.19 %
  wrong to 0.0 %.

### What stays open (after run 2)

- The congruent-halves ambiguity on the fresh seeds (numbers above): two halves that fit
  each other turned cannot be told apart from geometry alone; the check picks one. Pre-
  existing, unchanged by this round.
- The 7 `block gap N first 3 half` honest refusals from run 1 (finding 2) — unchanged.
- `hard_passes` seed 6633 `bracket sides 2x8 off 1` keeps its GOOD PASS WORSE flag,
  bit-identical before and after (worst 0.875° -> 0.936° while mm improves 3.83 -> 3.75;
  8 of 16 frames not checked). Silent carry ties keep the listed order by design; changing
  that was measured in run 1 to make gap passes worse.
- The nine private real passes are checked on the owner's side; not run here.
- No button in the app yet; the check is library-only so far.

Tests on the fixed code (`7a2411b1`): `cargo test --release -j 4 -p scancraft-refine -- --skip
discovery`, exit code 0 — 21 unit tests + 46 tests in `tests/checks.rs` pass (317 s), run
before the benchmark matrix on the same commit.
