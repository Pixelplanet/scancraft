# Automatic isolation: no false "not sure" on a real table, no default cut of a doubtful pass (chain fix-clean-iso)

Branch `agent/j-20261130-105702-4f8b`, job j-20261130-105702-4f8b, 2026-11-30. Follows
`docs/reports/2026-11-29-clean-isolation.md` (the first clean-iso build, merged into this branch as
`3ffb144`; read its §2 and §6 first). No scanner, no GUI: everything ran headless on the synthetic
scenes. "main" below is `98ee5cc` (the base the reviewers diff against is main plus that merge).

| Name | Commit | What |
| --- | --- | --- |
| **main** | `98ee5cc` | before the first clean-iso build; measured in a separate worktree, own target dir |
| **merged** | `3ffb144` | main + the first clean-iso build (what this job started from) |
| **after** | `9a8347c` (algorithm and app) / `0b6d332` (only `synth_isolation` output changed) | this job |

## 1. What was wrong and what changed

### 1.1 False `OnlyThePlane` on a real table (`scancraft-fusion/src/segment.rs`)

`unsure_support` flagged a plane taken as table when the pass kept < 30 % **and** less than 2 % of
the pass was "other" (left out besides the plane). That asks whether *clutter* is present, so a real
table with little clutter (raw pass S2: table 72 %, part 27 %, other 1.3 %) was "not sure", and so
was a part alone on a bare table. Comparing "other" with "kept" would have silenced S2 for the same
reason (its clutter) and not the bare table.

New rule: a plane that keeps < 30 % of the pass is unsure only when it **does not reach beyond the
kept piece**: `PlaneEvidence::outside_share()` (share of the plane's band outside the convex hull of what
stands on it; first build of this job: outside the silhouette, see §5) below
`TABLE_OUTSIDE_SHARE = 0.75`. A table lies mostly beside the part; the face or base of a plate lies
under it. (The numbers in this section and §3 are the silhouette-based ones of commit `83dbff8`; §5 has the hull-based ones.) Clutter is no longer used.

Measured (`$HOME/eval/after/iso/isolation.txt`, lines "raw plane" / "part-only plane"):

| Case | kept | outside share | before | after |
| --- | ---: | ---: | --- | --- |
| `cylinder_r15_bare_table` raw (new) | 28.3 % | 0.81 | `OnlyThePlane` | sure |
| `dome_bare_table` raw (new) | 25.2 % | 0.87 | `OnlyThePlane` | sure |
| fusion test: dome on a 300 mm bare table (part 26 % of the points) | 26 % | 0.95 | `OnlyThePlane` | sure |
| fusion test: ribs on a 240 mm table (`the_same_ribs_...`) | ribs only | ≥ 0.75 (asserted via `unsure == None`) | | sure |
| fusion test: ribs on their own 80 mm plate, sides not seen (`a_plate_whose_sides_...`) | ribs only | 0.68 | `OnlyThePlane` | `OnlyThePlane` (still flagged) |
| `perforated_grille` 1 part-only | 27.7 % | 0.49 | `OnlyThePlane` | `OnlyThePlane` (still flagged) |
| 30 original scenes, raw passes | 23-100 % | 0.65-1.00 | no flag | no flag |

Sensitivity (throwaway test, dome 80 x 60 x 50 on a square bare table of `t` mm): t = 170 mm: part
65 % of the points, outside 0.74; 180: 60 %, 0.79; 200: 51 %, 0.85; 260: 33 %, 0.93; 300: 26 %, 0.95;
400: 15 %, 0.97. The rule only matters below 30 % kept, i.e. t ≳ 255 mm, where a table is at 0.92 or more:
a real table is far from the 0.75 line, and a face the part stands on is not (0.49-0.68).

### 1.2 Default for a doubtful plane (`whole_by_default`, `isolation.rs`, synth mirror)

`scancraft_fusion::whole_by_default(unsure, kept, total)`: true for `OnlyThePlane` / `PlateEdge` when
less than half the pass (`WHOLE_BELOW_SHARE = 0.5`) would be kept. `isolation::from_segmentation`
then returns the whole pass (`object` all true, `support: None`, `unsure` kept) so Merge, Align and
Make Solid take every point and Align's table veto is not applied on a doubtful plane. The user cuts with
Plane Cut / Isolate Object, or confirms with Keep Whole Pass. `CloseCall` and `LyingFlat` already took
the larger choice and are unchanged. `app_pipeline::isolate_checked` (the synth mirror) does the same.

`perforated_grille` part-only pass 1: **Merge takes 27 446 of 27 446** (main: whole by the old fallback;
merged: 7 594 = 27.7 %); still flagged "not sure". Clean's pill says "Merge takes the whole pass · not
sure for Scan 1" (nothing is red), the Object row "Whole pass (not sure of a table)" with the note
"Not sure there is a table: only a plane stands apart, it may be the part's own base. Merge takes the
whole pass". The mask file format is unchanged (the unsure byte is kept; `kept == len` with an unsure
state is the whole-by-default case).

### 1.3 Wording (`isolation.rs`, `ui_panels.rs`, `app_clean.rs`; the glossary `docs/architecture/ui-wording.md` has no entry for these texts and is unchanged)

- Notes start in upper case ("Not sure: …"); `unsure_text(u, whole)` has a text for the kept-whole case.
- The Object row says "· on a table" only for a sure choice (it contradicted the note for
  `OnlyThePlane` / `PlateEdge`); a doubtful whole pass reads "Whole pass (not sure of a table)".
  "whole pass (no object told apart)" is capitalised like the other row values.
- The row is one line and used to be ellipsised with no way to read it: it now carries the full text as
  its tooltip.
- `unsure_isolations()` lists doubtful whole passes too (before: only passes that leave points out),
  and the pill also shows when nothing is red.

## 2. Tests

| Where | Test | Fails on the old code? |
| --- | --- | --- |
| fusion | `a_part_alone_on_a_bare_table_is_not_unsure` (dome on a bare table, 70 % table; also 220 mm table, with and without an up hint) | **yes**: `OnlyThePlane` (outside 0.95) when the clause is the old "other < 2 %" |
| fusion | `the_same_ribs_on_a_plate_without_a_table_stay_unsure` (pair: plate alone flagged, the same ribs on a 240 mm table sure) | the second half fails on the old rule |
| fusion | `an_unsure_plane_that_would_take_most_of_the_pass_keeps_the_whole_pass_by_default` | new API |
| fusion | existing `a_plate_whose_sides_are_not_seen_...`, `a_flat_mat_...`, PlateEdge, LyingFlat, CloseCall | still pass |
| app | `a_part_alone_on_a_bare_table_is_a_sure_choice_in_clean` (ribs on a 141 mm table, about 94 % of the pass, the part 6 %: sure mask, red pill, "· on a table", ribs only) | **yes**: with `TABLE_OUTSIDE_SHARE` set to 2.0 (always unsure when < 30 % is kept, as the old clause was for a pass without clutter) it fails with `Some(OnlyThePlane)` |
| app | `clean_shows_an_unsure_isolation_and_keep_whole_pass_sets_the_object` rewritten: nothing left out (was "left out > half"), Merge takes every point, no `support`, pill "Merge takes the whole pass · not sure for Scan 1", row "Whole pass (not sure of a table)", note text, Keep Whole Pass, save/reopen, undo gives the unsure state back | new behaviour |

Counts (`cargo test --release --workspace`, 52 test binaries): **695 passed, 0 failed, 22 ignored**. In an earlier full run `a_pass_whose_object_you_set_keeps_all_its_points_through_merge` hit the 20 s `finish_job` limit under load (the flake the first report names); it passes alone and in the final run. No compiler warnings in `scancraft-fusion`, `scancraft-synth`, `scancraft` apart from the workspace's own unused-dependency lints.

A first version of the app bare-table test used a table so large that the part was under the app's 5 % object floor (everything kept as "no object told apart") and so never exercised the rule; fixed (141 mm table, part 6 %) and checked against the old behaviour as in the table.

## 3. Measurements, main / merged / after

Commands (`. ~/.cargo/env; export CARGO_TARGET_DIR=$HOME/target`; data from
`cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth`, 33 scenes now):

```text
S=$(ls -d $HOME/synth/*/ | xargs -n1 basename | paste -sd, -)
cargo run --release -p scancraft-synth --example synth_isolation -- $HOME/synth $HOME/eval/after/iso          # kept (app default), unsure, plane evidence per pass
SCANCRAFT_SYNTH_DATA=$HOME/synth SCANCRAFT_CLEAN_EVAL_OUT=$HOME/eval/after/clean SCANCRAFT_CLEAN_EVAL_SCENES=$S \
  cargo test --release -p scancraft -- --ignored clean_eval_p1 --nocapture --test-threads 1                  # P1
cargo run --release -p scancraft-synth --example synth_plane_cut -- $HOME/synth $HOME/eval/after/pc
cp $CARGO_TARGET_DIR/release/examples/synth_eval $HOME/bin/synth_eval_after
$HOME/bin/synth_eval_after $HOME/synth $HOME/eval/after/eval --no-align
```

main was run the same way in a worktree of `98ee5cc` with `CARGO_TARGET_DIR=$HOME/target-base`
(`synth_isolation` does not exist there; the merged build's `synth_isolation` output is in
`$HOME/eval/merged/iso`). Outputs: `$HOME/eval/{base (= main),merged,after}/{clean,pc,iso,eval}`.

### 3.1 P1 (part-only passes: what Merge takes), `clean_eval_p1`

Differences only (33 scenes, 40 passes; every other pass is 100 % in all three):

| Scene, pass | Part | main | merged | after |
| --- | ---: | ---: | ---: | ---: |
| `perforated_grille` 1 | 27 446 | 27 446 (fallback) | **7 594 (27.7 %), unsure** | **27 446 (100 %), unsure (OnlyThePlane)** |
| `ball_r15_marker_holes` | 48 356 | 10 632 | 48 356 | 48 356 |
| `ball_r15_markers` | 18 815 | 4 338 | 18 815 | 18 815 |
| `dome_density_steps` | 39 239 | 29 048 | 39 239 | 39 239 |
| `dome_r60_noise_010` | 27 635 | 23 684 | 27 634 | 27 634 (one point, a flat 1-point piece) |
| `grazing_cylinder_r30` | 22 790 | 9 775 | 22 790 | 22 790 |
| `plate_screws_bosses_ribs` 2 | 42 641 | 7 144 | 42 641 | 42 641 |
| `thin_fins` | 33 200 | 4 138 | 33 200 | 33 200 |
| the new `dome_bare_table`, `cylinder_r15_bare_table`, `flat_plate_bare_table` | 27 624 / 21 331 / 41 186 | 100 % | 100 % | 100 % (dome 27 623) |

The "merged:" columns (auto / set / whole) agree for every scene (the first build had one difference,
`perforated_grille`).

### 3.2 Raw passes (`synth_isolation`, table and clutter in)

| Scene | Part kept | Table + clutter kept | Kept of pass | merged flag | after flag |
| --- | ---: | ---: | ---: | --- | --- |
| `cylinder_r15_bare_table` (new) | 21 331 / 21 331 | 309 / 55 060 | 28.3 % | **OnlyThePlane** | none |
| `dome_bare_table` (new) | 26 517 / 27 624 | 8 / 77 727 | 25.2 % | **OnlyThePlane** | none |
| `flat_plate_bare_table` (new) | 41 186 / 41 186 | 70 309 / 70 309 | 100 % | none | none |
| 30 original scenes | as in the first report §3.2 | | | none | none |

Unsure flags over all 33 raw passes: merged 2, after **0**. Over the 40 part-only passes: merged 1
(`perforated_grille` 1), after 1 (same pass, now kept whole).

### 3.3 `synth_plane_cut`

**16 of 16 checked passes pass**, as on main and merged; the "After" lines are identical to main
(`diff` of the two `results.txt`, timing lines removed, shows only "Before A / Before B" rows, which are the
first build's changes). The new bare-table scenes: Plane Cut keeps the part (cylinder 21 268-21 230 of
21 331 for 0.3-1.0 mm margins, dome 26 975-25 993 of 27 624, plate 40 782-40 128 of 41 186) and no table.

### 3.4 `synth_eval --no-align` (default isolation, Reconstruct and Make Solid)

Identical to main on 28 of 33 scenes (topology, probes, errors; only the timing columns differ). The
five that differ are the first build's, with the same numbers as its report §3.3 (isolation kept
`ball_r15_marker_holes` 10 632 → 48 356, `perforated_grille` 5 648 / 5 641 → 28 197 / 40 236 (raw
passes), `plate_screws_bosses_ribs` 5 719 → 42 579, `relief_fine` 14 434 → 102 323, `flat_vents` whole →
60 850 / 62 435; Make Solid `flat_vents` c4 g65 → c17 g7 [g5], `plate_screws_bosses_ribs` c5 g2 → c4 g5
[g5]). The three new scenes behave as the original raw scenes (dome c1 g0, cylinder g0, plate g0 solids).
This job changes no label of a raw pass, only the flag and the default of a part-only pass, so
`synth_eval` (raw passes) is expected to equal the merged build's.

## 4. Open problems

1. **Thresholds from synthetic scenes.** `TABLE_OUTSIDE_SHARE = 0.75` sits between 0.68 (a plate alone)
   and 0.81 (a table seen only 28 mm round the part; hull measure after the fix, §5: plate face 0.39, tables 0.84-0.93 where the part is under 30 %); a real table is expected at ≥ 0.9 (S2: 72 % of
   the points are table, the part's silhouette is a small share of the plane) but it was **not run on a
   real raw pass**. First check on the original PC: S2 (must be sure), then S3 and S1 (`synth_isolation`
   takes any PLY pass directory in the synth layout; `evidence()` prints `outside` per pass).
2. **A part-only plate with sparse ribs on an oversized plane** (outside share ≥ 0.75, e.g. ribs at the
   middle of a very large plate) is taken for a table and cut to the ribs without a flag. The geometry
   cannot tell it from a part on a table; the red preview in Clean shows the cut.
3. `flat_plate_bare_table` (a plate lying on a bare table) and the clutter variants (`flat_markers`,
   `flat_vents`): the largest plane is the plate's top (the table lies 4 mm below it, `walled` 1.0), so the
   plane is rejected and **the whole raw pass, table included, is kept** (as on main). Plane Cut is the
   route; not changed here.
4. `perforated_grille` raw pass 1 keeps 16 685 of 27 446 part points (61 %) and 30.1 % of the pass, just above the
   30 % line; if it were below it, the new rule (outside 0.66) would flag it. Unchanged from the first build.
5. `PlateEdge` with kept < 50 % has a unit test for `whole_by_default` only: no synthetic pass is flagged
   `PlateEdge`.
6. The Clean pill, Object row, note and tooltip were checked by app tests (text, state), not on screen.
   Merge's own status line still does not name unsure passes (first report §5.2).
7. "Keep Whole Pass" on a pass that is already kept whole only sets the object (confirms it, silences the
   note); the button label could be "Confirm Whole Pass" in that case.

## 5. Review fixes (run 2 of the job)

Two reviewers (a code review and a measurement re-check) found five problems each (same five, seen from two sides). Verdicts:

| # | Finding | Verdict |
| --- | --- | --- |
| 1 (high, both) | `--help/` (118 MB, 76 generated scene files) committed in `4e740fb` | **Holds. Fixed in the tree, not in the history.** The folder was `synth_scenes --help` taken as the output folder. Removed (`git rm`), `synth_scenes` now answers `-h`/`--help` and refuses any other argument starting with `-`, `.gitignore` has `/--*/`. The commit `4e740fb` is already pushed and rules forbid a force-push, so the 118 MB stay in this branch's history: **merge the branch squashed** (or rewrite `4e740fb` before merging, `git rebase -i 3ffb144`, drop the folder from that commit). |
| 2 (medium, code review) | `unsure_support`: a part-only plate with sparse features (outside share measured against the *silhouette*) gets > 0.75 and is cut without a flag | **Holds.** Fixed for the part of it that geometry can tell: the share is now measured against the **convex hull** of the kept piece (`PlaneEvidence::band_outside_hull`, `outside_share()`), because features of a plate (ribs, bosses, a web) are spread over it while a table reaches beyond them. New fusion test `a_web_spread_over_a_plate_keeps_it_unsure_and_the_same_web_on_a_table_does_not`: a 400 mm plate with a Z of ribs (silhouette outside share 0.80, so the first build said "table" and cut to the ribs unflagged; hull share 0, flagged `OnlyThePlane`) and the same part on a 1100 mm table (sure). It fails on the silhouette measure. Not fixable: a small feature in the middle of a plate far larger than it (one boss on a big plate), or one thin rib, has a small hull and is a part on a table to every measure; still in §4.2. The reviewer's "plate ends at its edge, a table does not" cannot be seen in a part-only pass without a wall under the edge (that case is `PlateEdge`), so the band's reach beyond the footprint is not used. |
| 3 (low, code review; medium, measurement #2) | The 0.75 line has little headroom; the "real tables 0.81-1.00" claim is wrong (15 raw `TABLE` planes at 0.65-0.76); a real table with clutter below 30 % kept is untested | **Holds in part.** The claim was wrong: tables of raw passes with the part kept ≥ 30 % are 0.65-0.76 by silhouette (0.67 and up by hull) and are safe only because the 30 % gate is not reached. The rule matters only below 30 % kept; there the synthetic tables are 0.84 (cylinder, seen 28 mm round the part) to 0.93 (dome scenes, with clutter too) by hull, and the plate faces alone lower (`perforated_grille` part-only 1: 0.49 by silhouette, 0.39 by hull; the 80 mm ribs plate 0.68 by silhouette, flagged under both). Headroom of the weakest table is 0.09 (was 0.06). No scene has a clutter table below the line with kept < 30 % other than the dome scenes (0.93). Boundary test added: `the_table_decision_follows_the_hull_share_near_the_line` (dome on tables 170-300 mm, verdict equals "kept < 30 % and share < 0.75" and flips at most once). A hull slack of two silhouette cells (8 mm) was tried and rejected: it dropped the cylinder table to 0.75, the line. Doc of `TABLE_OUTSIDE_SHARE` corrected. Real scans remain unmeasured (§4.1). |
| 4 (low, code review) | Stale docs: `Unsure::OnlyThePlane` and module item 7 still describe the clutter rule; `unsure_text(OnlyThePlane, false)` unreachable | **Holds.** Docs rewritten to the plane-reach rule. The `(OnlyThePlane, false)` text stays (a mask cut by hand, or from a later setting) with a comment that the default never produces it. |
| 5 (low, code review) | `MASK_VERSION` not bumped | **Holds.** Bumped to 3; the test `a_mask_is_saved_with_its_unsure_state_and_an_old_one_is_computed_again` also checks a version-2 file is read as "compute again". |
| m3 (low, measurement) | The report names `ui-wording.md` as changed | **Holds.** Wrong statement; corrected in §1.3 (the glossary has no entry for these texts). |
| m4 (low, measurement) | `synth_plane_cut` "Before A": table + clutter kept goes up against main where the part is kept ≥ 90 % | **Not a problem of this job**, true and not mentioned before: first == after == this run; from the first build (clutter pieces within the join gap join the part; main had cut the whole part away there). The "After" rows (the checked result of Plane Cut) are identical to main. |
| m5 (low, measurement) | "Keep Whole Pass" on a whole unsure pass only confirms; `PlateEdge` + whole default has only a unit test | Acknowledged in §4.5 and the first run's notes; unchanged. Still flagged after this fix: `perforated_grille` part-only 1 (`OnlyThePlane`, hull share 0.39, whole by default), the plate with a web, the ribs plate, all `PlateEdge` unit tests. |

### Measurements after the fix (same commands as §3, output in `$HOME/eval/fix/{iso,clean,pc,eval}`)

- `synth_isolation` (33 scenes): flags unchanged, 0 of 33 raw passes flagged, part-only 1 (`perforated_grille`). Outside shares are now hull-based (raw `TABLE` planes with kept < 30 %: bare cylinder table 0.84, dome scenes 0.93; the plate face of `perforated_grille` part-only 1 0.39).
- `clean_eval_p1`: identical to §3.1 (40 passes).
- `synth_plane_cut`: 16 of 16 pass, results identical to §3.3.
- `synth_eval --no-align`: identical to §3.4 on all 33 scenes (timings aside).
- Tests: `cargo test --release -p scancraft-fusion -p scancraft -p scancraft-synth`: fusion 41 (was 39), scancraft 179 passed / 6 ignored, synth 29 + 1, all pass.
