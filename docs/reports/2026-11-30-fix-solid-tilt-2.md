# Make Solid's scan-offset correction must never be worse than `main` on the real scans (2026-11-30, chain fix-solid-tilt-2)

Branch `agent/j-20261130-173821-b269`. It starts from `main` `8bb9448` and merges round 1
(`agent/j-20261130-105657-11a1`, merge commit `d819993`; reports `2026-11-29-solid-tilt.md` and
`2026-11-30-fix-solid-tilt.md`). Scope: `crates/scancraft-mesh/src/solid/prep.rs` (offset code),
`solid.rs` (call site, config and report fields), `solid/tests_offsets.rs`.

Commits: `d819993` (merge of round 1), `fad8006` (the fallback), `180e14d` (the fallback's sample
count, plus this report; every number below unless said otherwise). Data is outside the
repository: `$HOME/synth` (34 scenes, generated with `synth_scenes`),
`$HOME/testdata/revo-shell-v1` (`tools/testdata/fetch.sh`), output in `$HOME/eval`.

| name | commit | what |
| --- | --- | --- |
| base | `8bb9448` (`main`) | offset-only equalisation (`equalise_scan_offsets`), no tilt |
| round 1 | `d819993` | the tilt fit with the pair check, no fallback |
| this build | `180e14d` (`fad8006` + the sample count) | round 1 + the offset-only fallback for refused scans |

## 1. What changed

1. **`prep::fallback_offsets`** (`OffsetConfig::fallback_offset`, default on). After the rounds, a
   scan whose full correction was refused - `misalignment`, a cap ("would move the scan's far
   points by"), the lever-arm limit, a motion no direction of which the overlap fixes, or the pair
   check ending in "left alone" - gets the old offset-only correction of `equalise_scan_offsets`
   on `main`: the median offset of the scan's overlap samples along its normals (base's pooled
   median over *all* its samples, with a pair whose median is beyond `max_mm` not counted as a
   partner), one scan at a time, the scan with the most partners first (then the fewest points,
   then the largest offset), a moved scan a fixed reference for the rest (base's
   `mine.iter().all(|p| moved(p.0.1))` rule). Each refused scan is tried once; a scan whose shift
   the pair check declines is not tried again and does not use up another scan's turn (base
   applied at most four shifts, its loop's bound). The shift is `p' = p + n * (-median)` (base
   does `p -= n * median`): no rotation, no translation vector, so a fallback correction has an
   identity rotation and zero translation in `scan_corrections`. It is off when `bias` is off
   (`equalise_bias = false`, "rigid only"), because the shift is a depth bias.
   - It is applied only when **the whole pairs** pass the pair check (mean and RMS within
     `pair_tolerance_mm` = 0.03 mm of their first-round values). It is *not* judged by the per-cell
     check; see section 2 for why, and every cell it moves the other way is counted in the report
     line.
   - Recorded in `SolidReport::scan_skips`, e.g.
     `no full correction was kept (see above): the median offset of -0.152 mm along its normals was
     applied instead (the offset-only rule) (it takes the local offset in 70 cells up by up to
     0.15 mm near (64, 59, 455), where the scan is already in place)`, and in `scan_corrections`.
   - `SolidConfig::offset_fallback` (default on) and `SolidConfig::offset_fallback_check`
     (default on) carry the two switches; `offset_checks = false` (the first build's comparison
     mode) turns the fallback off as well.
   - One deliberate difference from `main`'s rule besides the pair gate: the **anchor never
     moves**. Base had no anchor and could move the reference pass; on the real scans it did not -
     S3 has two partners, S1 one (S1-S2 has 474 samples, under the 500 of base's rule), and after
     S3 moves S1's only remaining partner has moved.
2. **The misalignment line** now says where the translation points:
   `fitted 0.09 deg, translation 0.41 mm (-0.01 mm along the overlap's normals, 0.41 mm across
   them), bias 0.13 mm (limits 0.6 deg, 0.4 mm)`. This is what answers goal 2 (section 3).
3. Otherwise unchanged: the fit, the pair check, the lever-arm limit and the rounds are round 1's.

## 2. Real scans (the acceptance table)

`SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt SCANCRAFT_SOLID_OUT=$HOME/eval/<name>
cargo test --release -p scancraft make_solid_of_the_revo_scans_end_to_end -- --ignored --nocapture`
(Import, Align All, Accept, Make Solid with the app defaults, ~2 min each; this build was run
three times before the review fixes, `$HOME/eval/{final,final2,final3}` on `e10a28a`, `180e14d`
and `315c587`, with identical topology and pair numbers; `final3` has the fallback's own RMS in
`scan_corrections`, and twice after them, `$HOME/eval/{review-fixes,review-fixes2}`, identical to
each other).

| | base `8bb9448` | round 1 `d819993` | this build (review fixes) |
| --- | --- | --- | --- |
| genus (1 component, watertight) | **10** | 17 | **10** |
| components | 1 | 1 | 1 |
| self-intersections / folded edges before repair | 48 / 123 | 48 / 104 | 48 / 122 |
| after repair | **0 / 0** | 0 / 0 | **0 / 0** |
| wall median | 3.018 mm | 3.078 mm | 3.018 mm |
| holes filled | 134 | 150 | 134 |
| correction applied | S3 -0.152 mm (`scan_shifts_mm`) | none | S3 -0.152 mm (offset-only fallback: bias -0.1519 mm, overlap RMS 0.161 -> 0.105 mm over 107 801 samples) |

The review changed the fallback's medians from "samples within `max_mm`, pooled" to `main`'s
"all samples, the pair's median within `max_mm`" (review fixes, section 9), which moves S3's
shift from -0.1518 to -0.1519 mm and the sample count from 107 670 to 107 801; the solid's
triangle count changes by 6 (2 623 844 -> 2 623 838) and its *pre-repair* defect count from
45 / 117 to 48 / 122. Every acceptance number (genus, components, watertight, post-repair
defects, wall, holes) is unchanged, as are all pair numbers to the printed precision.

Pair offsets before -> after (mm; `SolidReport::scan_pairs`, signed `a` above `b`). Base's report
from `main` has no pair fields; it moves S3 by the same -0.152 mm on the same input, and the
fallback with `offset_fallback_check = false` (base's rule without the pair gate) gives the same
solid as this build's: re-measured after the review fixes (`$HOME/eval/review-nocheck`) the report
is equal in every field but the timings and the solid PLY is byte-identical. So "base" below is
measured on base's cloud:

| pair | samples | mean before | RMS before | mean after | RMS after | worst cell before -> after |
| --- | --- | --- | --- | --- | --- | --- |
| 1-2 | 474 | -0.021 | 0.155 | -0.021 | 0.155 | 0.208 -> 0.208 |
| 1-3 | 62 589 | -0.091 | 0.123 | **+0.057** | **0.100** | 0.237 -> 0.282 |
| 2-3 | 154 787 | -0.139 | 0.175 | **+0.006** | **0.099** | 0.251 -> 0.346 |

Round 1 applied nothing, so its "after" equals "before".

* S3's correction is base's (same -0.152 mm along the normals), and the pairs after are base's.
* No pair's mean or RMS is worse than base's (they are the same numbers). Against round 1 both
  inside pairs are much better (2-3 RMS 0.175 -> 0.099).
* **The cell check is what the fallback does not apply** (section 1). It cannot: base's own
  correction moves 70 cells of pairs 1-3 / 2-3 the other way by up to 0.15 mm, because the
  disagreement between the passes varies over the part and a constant shift trades one region
  against another. With the cell check on the shift is refused and the solid stays at round 1's
  genus 17 (that was the first attempt, `$HOME/eval/r1`). The whole pairs *improve* by more than
  the cells get worse (2-3 RMS -0.076 mm; its worst cell |mean| 0.251 -> 0.346 mm), and the solid is base's
  (genus 10 against 17). The report line states the local cost, so the trade is visible.
* **A partial shift does not help.** Tried with a temporary scale on the shift (env knob, and the
  same e2e command; not committed) to see whether the part of the shift the cell check would allow
  is enough:

  | S3 shift (mm) | genus | wall median | pair 1-3 RMS after | pair 2-3 RMS after |
  | --- | --- | --- | --- | --- |
  | 0 (round 1) | 17 | 3.078 | 0.123 | 0.175 |
  | -0.076 (half) | **18** | 3.048 | 0.084 | 0.123 |
  | -0.114 (3/4) | 12 | 3.033 | 0.084 | 0.106 |
  | -0.152 (base) | **10** | 3.018 | 0.100 | 0.099 |

  The cell check (0.08 mm into a cell) would allow at most about half the shift, and half gives
  genus 18 - worse than doing nothing. Only base's full shift reaches 10, so a cell-gated fallback
  cannot be no worse than base; the pair gate plus a reported local cost is the compromise.
* Why this is "never worse than base" rather than "the old rule again": the fallback only fires
  where the fitted correction was refused; everywhere else round 1's correction stands, and the
  pair check still guards the fallback's own shift against making a whole pair worse.
* S2 is refused by the pair check on the real part and gets **no** fallback, exactly as base: after
  S3 moves, S2's only pair with enough samples (S2-S3) has a moved partner (S2-S1 has 474 samples,
  under the 500 of base's rule), so base's selection rule leaves it where it is. Both scans'
  refusals remain in `scan_skips`.
* Not measured: the bracket screw hole's free radius. The repository has no tool for it (the
  1.44 mm number in AGENTS.md was measured outside the repository); `solid.ply` and
  `solid_report.json` are written next to each other in `$HOME/eval/<name>` for whoever has that
  tool.

## 3. Goal 2: why S3's fit has a 0.41 mm translation

S3's correction is refused by the cap, not by the pair check:

```
scan 3: misalignment, not a bias: fitted 0.09 deg, translation 0.41 mm
        (-0.01 mm along the overlap's normals, 0.41 mm across them), bias 0.13 mm
        (limits 0.6 deg, 0.4 mm)
```

Fit components, from a temporary debug print in `admit` (removed again; the same numbers are in
the message for S3). Round 0, app defaults, real scans:

| scan | fit stage | rotation | translation T (mm) | \|T\| | along the overlap's mean normal | across | bias | field RMS |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 3 | first candidate | 0.04 deg | (+0.152, +0.165, -0.019) | 0.225 | +0.035 | 0.222 | -0.092 | 0.086 |
| 3 | refit with pair 2 pinned | 0.05 deg | (+0.154, +0.146, +0.004) | 0.212 | +0.018 | 0.211 | -0.088 | 0.084 |
| 3 | last candidate (refused) | 0.09 deg | (+0.330, +0.251, -0.019) | **0.415** | **-0.013** | **0.415** | **-0.130** | 0.157 |
| 2 | first candidate | 0.06 deg | (-0.221, -0.015, +0.035) | 0.224 | +0.131 | 0.182 | -0.052 | 0.084 |
| 2 | after halving the tilt | 0.03 deg | (-0.201, +0.017, +0.053) | 0.208 | +0.148 | 0.146 | -0.066 | 0.080 |
| 2 | tilt dropped | 0 | (-0.173, +0.063, +0.065) | 0.195 | +0.170 | 0.096 | -0.083 | 0.079 |

(Overlap 184 910 samples for S3, 155 261 for S2, 7 directions observed in the full fit; the mean
normal of S3's overlap is (-0.61, +0.76, +0.23), its mean sample offset +0.131 mm.)

**It is not the bias showing up as translation along the overlap normal.** The translation is
almost entirely *across* the overlap's mean normal (0.415 of 0.415 mm), and the depth bias is a
separate term (-0.130 mm) of the size the pair offsets ask for (-0.09 / -0.14 mm pair means).

**Is it a real rigid offset?** The evidence says mostly no: it is a weakly observed direction the
fit spends residuals on. It changes by a factor of two between refits of the same overlap when
only the pair weighting changes (0.225 -> 0.212 -> 0.415) though the data did not change; a real
0.41 mm rigid shift would show up as offsets of that size along the normals somewhere, and the
pair offsets are 0.09-0.17; and it leaves the field RMS at 0.157 mm. A translation across the
normals is constrained only through the spread of the sample normals and the curvature, so a
185 k-sample overlap passes the `OBSERVED_SIGMA_MM` test for such a direction and the
minimum-norm solve still gives it a value.

**Can the bias part be kept when the rigid part is over the cap?** Yes, and that is the right
partial correction: the bias is the term that matches the observed pair offsets, and the pair
offsets are exactly what the wall thickness and the handles are made of. This build keeps the
depth part - as base's median along the normals (-0.152 mm), not the fitted bias alone (-0.130 mm),
because that reproduces base's solid exactly and the acceptance is defined against base. A
`bias only` refit (no rotation, no translation) would be the natural variant if a future round
wants the fitted value instead of the median; it is not implemented.

Two observations for a later round (not changed here):
* the `max_mm` cap on |translation| measures a quantity the overlap does not really fix. A cap on
  the translation *along* the overlap's normals (where it competes with the bias) plus a limit on
  the *across* translation (the one that can slide a scan against another) would describe the
  problem better than one length of the whole vector.
* the fit's `OBSERVED_SIGMA_MM` test is weak on a large overlap: a direction fixed to only
  ~0.03 mm per sample can still carry 0.4 mm of translation. Weighting the translation by the
  distance over which it is observed (a lever-arm argument, like the tilt's) would stop it.

## 4. Must not regress (`synth_eval --truth-isolation --no-align`, 34 scenes)

`$HOME/target{,-base,-r1}/release/examples/synth_eval $HOME/synth $HOME/eval/synth-<name> "" --truth-isolation --no-align`,
compared with `$HOME/eval/compare.py` (solid columns: rms, p99, t->o, miss, probes, features,
topology).

* **round 1 -> this build: all 34 scenes identical, 0 changed.** That covers the 30 old scenes,
  `shell_three_pass`, `flat_two_pass_tilt`, `flat_two_pass_offset` and every single-pass scene.
  The fallback never fires on these scenes: no scene has a scan refused for a reason that is not
  "below the tolerance", and a scan that is refused *and* already corrected is not a fallback
  case.
* **base -> this build: 29 of 34 identical, 5 changed, none worse**:

| scene | base (solid) | this build (solid) |
| --- | --- | --- |
| flat_two_pass_offset | rms 0.048, 85/90 probes, 9/10 feat | rms 0.042, 85/90, 9/10 |
| flat_two_pass_tilt | 0.087, 53/90, 5/10 | **0.031, 84/90, 9/10** |
| flat_vents | 0.072, 91/122, 1/12 | **0.030, 112/122, 6/12** |
| shell_three_pass | genus **4**, 22/135, 0/18 | **genus 2**, 90/135, 8/18 |
| shell_two_pass | 0.132, 26/135, 0/18 | **0.039, 104/135, 8/18** |

* `shell_three_pass`: genus **2** (round 1: 2, base: 4), watertight, 3 components (the two inside
  passes' tables). `synth_solid_corrections $HOME/synth shell_three_pass --truth-isolation` gives
  the *same output* on round 1 and this build - pair 2-3 RMS 0.092 -> **0.040**, pair 1-2 mean
  0.028 -> 0.008, pair 1-3 RMS 0.049, genus 2, defects (1, 57) -> (0, 0), wall 2.469 mm.
* `flat_two_pass_tilt` (0.031 rms, 84/90) and `flat_two_pass_offset` (0.042, 85/90) still handled.
* `synth_solid_topology $HOME/synth <multi-pass scenes>`: identical to round 1 on all 8 scenes
  (genus / defects / wall; only the seconds differ).
* Fault-free and app-isolation runs were not repeated here: the fallback cannot fire on them
  (same argument), and the round-1 report has those numbers.

## 5. Tests (`solid/tests_offsets.rs`)

* **`a_scan_whose_full_correction_is_refused_still_gets_the_offset_only_shift` (new).** A pass
  0.12 mm above the anchor at the middle of the overlap (the gap runs -0.16..+0.40 mm) and turned
  0.8 degrees (over the cap): the fit is refused as a misalignment, the fallback moves the scan
  down by its median (0.106 mm) along its normals with no rotation, the pair's |mean| more than
  halves and its RMS does not grow, and the skip is reported. The anchor does not move and the
  refused scan has exactly one correction. With `fallback_offset: false` nothing is moved (round
  1's behaviour), and so with `bias: false` (the shift is a depth bias). Through `build_solid`,
  `SolidConfig::{offset_fallback, equalise_bias, offset_checks} = false` each give no correction,
  so the app's switches reach the offsets.
  On round 1's code (`d819993`) this scenario is not expressible as written (no `fallback_offset`
  / `offset_fallback` fields). Checked against the old code instead: the same scene pasted as a
  test into a worktree at `d819993` (`cargo test --release -p scancraft-mesh --lib probe_round1`)
  gives `corrections []` and the skip
  `misalignment, not a bias: fitted 0.80 deg, translation 0.01 mm, bias 0.10 mm` - no correction,
  which is what the new test asserts against (its "the offset-only fallback was not applied"
  assertion fails on that code).
* **`an_offset_only_shift_that_would_worsen_a_pair_is_left_alone` (new).** A refused pass whose
  median offset is +0.1 mm but whose mean is -0.1 mm: the pair check declines the shift (it would
  take the pair's |mean| from 0.1 to 0.2 mm), the scan does not move, and the message says so
  without the local-cost clause. With `fallback_check: false` the same shift is applied, which
  covers the comparison mode.
* **`a_corrected_scan_does_not_also_get_the_offset_only_shift` (new).** Three scans: one gets the
  full correction, one is refused and gets the fallback, the anchor stays where it is; the
  corrected scan has exactly one correction and no "offset-only rule" line.
* The 17 existing offset tests pass unchanged: none of their scenes has a scan that is both
  refused and sits on one side of everything it overlaps (`samples_towards_a_scan_that_does_not_move...`
  and the other refused-scan scenes are planes through the origin of their overlap, median 0).
* `cargo test --release -p scancraft-mesh --lib tests_offsets`: **20 passed, 0 failed.**
* `cargo test --release -p scancraft-mesh --lib`: 143 passed, 0 failed, 3 ignored.
* `cargo test --release -p scancraft-mesh -p scancraft-synth`: 143 + 29 passed, 0 failed, 5 ignored.
* `cargo test --release --workspace --no-fail-fast` (this run's code): **732 passed, 0 failed,
  22 ignored** (52 suites, doc-tests included; 730 before, +2 for the new tests). The app crate
  was then re-run on the final tree (after a temporary probe line was reverted): 191 passed,
  0 failed, 6 ignored, plus `e2e_pipeline_test` 1 passed. No compiler warnings from
  `scancraft-mesh` (only the three pre-existing workspace-manifest warnings).

## 6. How to rerun

```text
. ~/.cargo/env; export CARGO_TARGET_DIR=$HOME/target
bash tools/testdata/fetch.sh --dest $HOME/testdata
cargo run --release -j$(nproc) -p scancraft-synth --example synth_scenes -- $HOME/synth     # ~5 min, 430 MB
SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt SCANCRAFT_SOLID_OUT=$HOME/eval/mine \
  cargo test --release -p scancraft make_solid_of_the_revo_scans_end_to_end -- --ignored --nocapture
cargo build --release -p scancraft-synth --examples
$HOME/target/release/examples/synth_eval $HOME/synth $HOME/eval/synth-mine "" --truth-isolation --no-align
$HOME/target/release/examples/synth_solid_corrections $HOME/synth shell_three_pass --truth-isolation
$HOME/target/release/examples/synth_solid_topology $HOME/synth two_pass,box_edges,flat_vents,perforated_grille,plate_screws,shell_three
python3 $HOME/eval/compare.py $HOME/eval/synth-r1/results.txt $HOME/eval/synth-mine/results.txt
```

Base and round 1 binaries: `git worktree add ../wt-base 8bb9448` (`../wt-r1 d819993`), copy
`crates/scancraft-synth/src/{scene,scenes}.rs` from the branch head into the base worktree (base
does not know `shell_three_pass` and `synth_eval` would stop on its `truth.json`), give each its
own `CARGO_TARGET_DIR`, build `-p scancraft -p scancraft-synth --examples --tests`. The solid's
pair stats for base's cloud come from this build with `SolidConfig::offset_fallback_check = false`
(the shift is computed before the check, so the cloud is base's; `$HOME/eval/nocheck`). 34 scenes
are on disk; `synth_eval` prints one line per scene into `results.txt`.

## 7. Time

The app e2e takes 120-132 s (base 125 s, round 1 131 s, this build 119 / 132 s - the scenes run
one at a time but the times include the test's own project save and reopen). `synth_eval`, 34
scenes, one at a time: about 10 minutes of wall clock per build (dominated by Reconstruct + Make
Solid per scene). The fallback adds one `offset_samples` per moved scan when something was
refused, i.e. nothing on the synthetic scenes (never refused) and one call on the real scans -
below the noise of these runs.

## 8. Open problems

* **The fallback is ordered after the rounds.** Scans fitted towards a refused scan pull towards
  its *uncorrected* position, and the fallback then moves it. Base has the same property (its
  moved scans are "references from then on"), but not in the same order: in
  `samples_towards_a_scan_that_does_not_move_pull_all_the_way` base ends with the second pass
  0.24 mm off and this build with 0.14 mm, while a fit that saw the fallback first would end at 0.
  On the real scans this cannot matter for the result (nothing is fitted towards S3 - S2 is
  refused as well), but it is the next thing to make right if refusals become common.
* **The cell check does not guard the fallback.** The pair-level check is the only gate; a
  constant shift can raise a 20 mm cell by up to the shift (here 70 cells, worst +0.15 mm, worst
  cell 0.346 mm). It is reported, not prevented. Section 2 shows why the cell gate cannot be
  kept for a constant shift: the largest shift it allows (about half) gives genus 18, worse than
  the 17 of no shift. A different rule (a cell may rise by what the pair's RMS gains, or up to the
  pair's previous worst cell) would still have to let the *full* shift through on this part to
  reach 10.
* `fallback_offsets` counts the samples of the moved scan only (`ScanCorrection::samples`), not
  the pair check's groups.
* The fit's weak-direction problem (section 3) is untouched: a scan can still spend 0.4 mm of
  translation in a direction its overlap barely fixes, which is what makes S3 hit the cap.
* The app does not show `scan_skips` / `scan_pairs` (unchanged from round 1; out of scope).
* **Pre-existing flaky test, not touched here:** `scancraft-synth`'s
  `eval_tests::cut_out_marker_sites_are_filled` failed once in a workspace run with
  `run: "Truncated file: PLY: element 'vertex' claims 31490 records, file too short"`. It and
  `mini_plate_markers_flush_slot_open` both build a scene called `mini_plate` and `tmp_dir` keys
  the folder by scene name + process id, so the two tests (parallel threads of one binary) write
  and remove the same folder. It passes on its own, single-threaded and in three parallel
  reruns (`-p scancraft-synth --lib eval_tests`). Not this change's (no synthetic scene is
  refused, so no fallback runs there); `eval_tests.rs` is outside this job's scope.

## 9. Review fixes (run 2)

Two independent reviews (a code review and a measurement re-check) checked the round-1 change.
Each finding below was checked against the code and the measurements first; `fixed` means the
code or the text changed and a test covers the behaviour where it is a behaviour bug.

### Code review

1. **medium - `fallback_offsets` ignored `cfg.bias`.** Fixed. Reproduced: a refused scan got a
   pure depth-bias shift with `equalise_bias = false` ("rigid only"). The function now returns
   early when `!cfg.bias` (`prep.rs`, and the `OffsetConfig::fallback_offset` /
   `SolidConfig::equalise_bias` docs say so). The fallback test runs the same scene with
   `bias: false` and through `SolidConfig { equalise_bias: false }` and expects no correction.
2. **low - the fallback was not exactly `main`'s rule.** Fixed, both parts. The pair and pooled
   medians are now over *all* the scan's samples, and a pair whose median is beyond `max_mm` is
   no partner, exactly as base; the per-sample `max_mm` filter is gone. A scan the pair check
   declines is put in a `tried` set and not tried again, so a decline neither uses up another
   refused scan's turn nor counts as a moved reference; the loop runs at most once per refused
   scan (base's loop bound was a fixed four). The doc comment now states the remaining
   differences (anchor, pair gate, one attempt per scan) instead of "only". On the real scans
   this moves S3's shift from -0.1518 to -0.1519 mm (section 2); no acceptance number changes.
3. **low - refusal detection coupled to the message wording, and one refusal missed.** Fixed.
   One helper, `prep::is_refusal`, is used for both the skip-list pruning and the `refused` set;
   it also matches `no direction of the motion is fixed by the overlap`, which the fallback used
   to miss (the doc listed it). The helper's comment names the messages it matches.
4. **low - test coverage.** Fixed. New/updated tests (section 5): the declined shift and the
   `fallback_check = false` comparison (`an_offset_only_shift_that_would_worsen_a_pair_is_left_alone`),
   the anchor staying put and exactly one correction, a corrected scan not also getting the
   fallback (`a_corrected_scan_does_not_also_get_the_offset_only_shift`), the `bias` and
   `offset_checks` switches reaching the fallback, and the comment's gap range (the gap runs
   -0.16..+0.40 mm over the overlap, not "0.12 mm at the near end").
5. **low - commit author of two merge commits.** Not fixable here. `150d308` and `d819993` are
   already pushed; AGENTS.md wants `Pixelplanet <Pixelplanet@users.noreply.github.com>`, but
   changing them needs a history rewrite and a force-push, which this job's rules forbid. Every
   commit written in this run uses the required author and trailer.

### Measurement re-check

1. **medium - the pair gate and its refusal path had no test.** Fixed, same test as code
   finding 4: the gate declines a shift that would take a pair's mean from 0.1 to 0.2 mm
   (limit +0.03), the declined scan does not move, and with `fallback_check = false` the same
   shift is applied.
2. **low - the gate's refusal message carried the local-cost clause.** Fixed: the clause is
   computed only after the gate has passed. The decline test asserts the message does not
   contain "it takes the local offset".
3. **low - the `fallback_offsets` doc overstated parity.** Fixed with code finding 2; the doc now
   lists what is and is not base's rule.
4. **low - the report's example misalignment line had the wrong sign on the along-normal part.**
   Fixed in sections 1 and 3: the fit's translation is `-0.01 mm along` the overlap's normals
   (0.41 mm across), as the report's own table and `$HOME/eval/review-fixes/solid_report.json`
   show.

### Re-measured after the fixes

* Real scans (`make_solid_of_the_revo_scans_end_to_end`, app defaults): sections 2's table, run
  twice (`$HOME/eval/review-fixes`, `review-fixes2`, identical reports). Genus 10, 1 component,
  watertight, 0/0 after repair, wall 3.018 mm, 134 holes; S3 shifted -0.152 mm by the
  offset-only fallback; S2 still gets nothing. The only changes against `final3` are the
  fallback's own numbers (bias -0.1519 mm over 107 801 samples, RMS 0.1612 -> 0.1048), six
  triangles, and the pre-repair defect count (45/117 -> 48/122) from the 0.0001 mm different
  shift.
* `offset_fallback_check = false` on the same app run (`$HOME/eval/review-nocheck`; temporary env
  override in the app's call site, reverted) gives the same solid report as the gate-on run in
  every field but the timings - the shift passes the gate, so the cloud is the same.
* Synthetic, 34 scenes (`synth_eval --truth-isolation --no-align`): **identical to the round-1
  build on all 34**, and against `main` **29 identical, the same 5 improved scenes as section 4,
  none worse**; `synth_solid_corrections shell_three_pass` gives the section 4 numbers, and
  `synth_solid_topology` gives the same topology on its 8 scenes (only the seconds differ).
* Tests: `scancraft-mesh` lib 143 passed, 3 ignored; `scancraft-synth` 29 passed, 2 ignored;
  workspace run in section 5.
