# Automatic object isolation must not cut passes that are already clean (chain clean-iso)

Branch `agent/j-20261129-142359-4348`, job j-20261129-142359-4348, 2026-11-29. Task: `docs/open-issues.md`
§2.6 item 1 and §2.7 item 7, `docs/architecture/clean-step.md` §4 P1. No scanner, no GUI: everything
below ran headless on the 30 synthetic scenes (`crates/scancraft-synth`).

Commits (measurements named after the commit they were run on):

| Name | Commit | What |
| --- | --- | --- |
| **base** | `eabc025` (main) | before any change; run from a separate worktree with its own target dir |
| **after** | `07d4a49` | all algorithm changes; the later commits only move the pill and Object row text into testable helpers and add tests |

## 1. What was wrong (diagnosis)

`isolation::mask_for` → `segment()` → `segment_object` takes the largest plane as the table (step 1
of `segment.rs`) and accepts it when enough band points lie outside the chosen object's silhouette
and little lies below (step 6). On a pass that holds only the part the "plane" is one of two things:

1. **A face of the part: a plate.** `ball_r15_*` (plate under the ball), `thin_fins`,
   `plate_screws_bosses_ribs` pass 2 (turned over onto its top). The plate's own side shows under
   its edge. Step 6 measures the silhouette of the *chosen piece* only, so the plate looks like a
   table with something small on it.
2. **A chord or tangent band of a curved part.** `dome_density_steps`, `dome_r60_noise_010`,
   `grazing_cylinder_r30`: the best plane (±1.5 mm band, normals within 37°) lies tangent on a flank
   of the dome / cylinder; the band is spread over the whole 3 mm, and the band lies on the outline
   of the part, so it counts as "outside the silhouette".

What the old code dropped of each part-only pass (`synth_isolation`, base; support = points in the
plane's band, below = more than 1.5 mm below it, other = above the band but not joined):

| Scene, pass | Part points | Kept (base) | Support / below / other dropped | Plane (after run's evidence) |
| --- | ---: | ---: | --- | --- |
| `thin_fins` | 33 200 | 12.5 % | 17 852 / 1 214 / 9 996 (3 plane-like pieces: the fins, largest 3 521) | plate top: band 18 440, flat 0.88, **walled 1.00** |
| `plate_screws_bosses_ribs` 2 | 42 641 | 16.8 % | 33 732 / 643 / 1 122 | plate bottom: band 36 117, flat 0.93, **walled 1.00** |
| `ball_r15_markers` | 18 815 | 23.1 % | 13 394 / 1 083 / 0 | plate: band 14 005, flat 0.92, **walled 1.00** |
| `ball_r15_marker_holes` | 48 356 | 22.0 % | 33 664 / 4 060 / 0 | plate: band 35 924, flat 0.89, **walled 0.91** |
| `grazing_cylinder_r30` | 22 790 | 42.9 % | 8 007 / 0 / 5 008 (one plane-like piece) | flank band 8 100, **flat 0.48** |
| `dome_density_steps` | 39 239 | 74.0 % | 9 478 / 713 / 0 | flank band 10 071, **flat 0.26** |
| `dome_r60_noise_010` | 27 635 | 85.7 % | 3 926 / 24 / 1 | flank band 4 209, **flat 0.25** |
| `shell_two_pass` | | 100 % | 0 / 0 / 0 | no plane accepted |

(`flat` = largest share of the band inside one 0.625 mm slice; `walled` = share of the band's
boundary cells with points 1.5-12 mm below them.) Full per-pass lines, with the plane tried for the
part-only and the raw pass: `$HOME/eval/after/iso/isolation.txt`.

For raw passes (table in) the same two numbers separate cleanly from every real table in the 30
scenes: raw table planes have `flat` ≥ 0.73 (lowest: `perforated_grille` pass 1, whose fitted plane
sits 0.5 mm off the surface; the slice may sit anywhere in the band for that reason) and `walled` ≤ 0.31
(`thin_fins`, the table slab's edge seen all round), mostly 0. Plates have `walled` 0.90-1.00 and
curved bands `flat` 0.25-0.48.

### Isolate Object (§2.7 item 7)

Reproduced. It is not a boss of the part: on `plate_screws_bosses_ribs` pass 1 (plate lying on the
table) the Isolate Object tool without a click (`isolation::segment_with_seeds` → `segment_cloud` →
`segment_object`) and the import isolation ("Before A" of `synth_plane_cut`) keep **0 of 32 476 part
points and 5 719 table/clutter points** (label 2): a plate lying on a table is "plane-like", which
`choose_object` never takes as the object, so a clutter piece wins. The cut path
(`segment_on_table`) has had the "lying flat on the table" exception since Plane Cut; the uncut path
had not. Fixed the same way (see 2.3). `perforated_grille` (both passes, and the shifted-block
variants) and `relief_fine` had the same cause.

## 2. What changed

### 2.1 `scancraft-fusion/src/segment.rs`

- **`segment_object_checked`** (returns `Checked { segmentation, plane: Option<PlaneEvidence>,
  unsure: Option<Unsure> }`); `segment_object` is its `.segmentation`, so every caller (app,
  `scancraft-segment` fallback, `merge_ply`, the synth mirror) gets the new labels. Signature of
  `segment_object`, `SegmentConfig` defaults, `filled_silhouette`, `find_table`, `segment_on_table`
  unchanged (Plane Cut results identical: section 4).
- A plane is **no support** when it is not flat (`MIN_FLAT_SHARE` 0.6: the largest share of its band
  within a 0.625 mm slice) or when a wall shows under its boundary (`MAX_WALLED` 0.5 with at least
  `MIN_WALL_CELLS` = 8 boundary cells). The pass is then split without a plane (kept whole when it is
  one piece).
- **Lying flat**: a plane-like piece lying on the accepted support plane (thinnest axis within 25° of
  its normal, lowest point within 12 mm, covering ≥ 50 % of its filled 4 mm footprint so a ring of
  wall does not count) may be the object, as after a cut.
- **`Unsure`** (shown in Clean): `PlateEdge` (the plane is accepted but `walled` ≥ 0.4),
  `OnlyThePlane` (accepted, less than 30 % of the pass kept and less than 2 % of it left out besides
  the plane: a plate or base with no table looks the same) and `CloseCall` (the best piece beat the
  best piece left out by less than 1.5×; without seeds).

### 2.2 App

- `ObjectMask::unsure` (new field), set by `isolation::segment_with_margin` for uncut passes; a pass
  cut by Plane Cut keeps its own margin (`UNSURE_MARGIN`, unchanged), a pass whose object is set has
  none.
- **Saved masks**: `MASK_VERSION` 1 → 2 (one byte for the unsure state). Masks written by the old
  algorithm are not read (`from_bytes` returns `None`), so every old project computes its masks again
  with the new rules the first time they are needed. Chosen over an algorithm id in the key because
  the format needed a byte anyway. Test: `a_mask_is_saved_with_its_unsure_state_and_an_old_one_is_computed_again`.
- **Clean shows it before Merge uses the mask**: the pill "Red: Merge will leave these out · N points"
  becomes a warning "… · not sure for Scan 2" / "… · not sure for 3 passes" (`auto_isolation_pill`);
  the "Object" row of "Selected pass" shows the reason in the warning colour (`isolation::unsure_text`)
  and a **Keep Whole Pass** button (`keep_whole_pass`: the pass's own points become its cleaned
  surface and `object_set` is set; one undo step "Keep Whole Pass"; saved like any set object).
- `app_pipeline::isolate_checked` mirrors the app in `scancraft-synth` (`isolate` is its first value,
  no field added to `Isolation`); `clean_eval_p1` prints the unsure / fallback flag per pass.

### 2.3 What is deliberately not done

- Merge's own status message (`app_project.rs::merge_passes`) is out of scope tonight: **follow-up
  "Merge status names unsure passes"**: when Merge runs on a pass with `ObjectMask::unsure`, say so
  in its status line (the Align stage shows nothing either).
- Align's table veto for passes with the object set but no Plane Cut (§2.7 item 7, other half) is
  untouched.

## 3. Results

### 3.1 P1 "merge in (auto)": part-only passes (`clean_eval_p1`, all 30 scenes)

Base: `$HOME/eval/base/clean/p1_object_set.txt`; after: `$HOME/eval/after/clean/p1_object_set.txt`.

| Scene, pass | Part points | Base kept | After kept | After state |
| --- | ---: | ---: | ---: | --- |
| `thin_fins` | 33 200 | 4 138 (12.5 %) | 33 200 (100 %) | |
| `plate_screws_bosses_ribs` 2 | 42 641 | 7 144 (16.8 %) | 42 641 (100 %) | |
| `ball_r15_markers` | 18 815 | 4 338 (23.1 %) | 18 815 (100 %) | |
| `ball_r15_marker_holes` | 48 356 | 10 632 (22.0 %) | 48 356 (100 %) | |
| `grazing_cylinder_r30` | 22 790 | 9 775 (42.9 %) | 22 790 (100 %) | |
| `dome_density_steps` | 39 239 | 29 048 (74.0 %) | 39 239 (100 %) | |
| `dome_r60_noise_010` | 27 635 | 23 684 (85.7 %) | 27 634 (99.996 %) | one point (a flat 1-point piece) |
| `shell_two_pass` 1, 2 | 66 325, 97 795 | 100 % | 100 % | |
| `perforated_grille` 1 | 27 446 | 100 % (fallback) | 7 594 (27.7 %) | **unsure (OnlyThePlane)** |
| 27 other passes (37 in all) | | 100 % | 100 % | 13 of them by "fallback" (flat plates: no object told apart, as before) |

`perforated_grille` pass 1 is a plate with perforations scanned from above: its largest plane has no
wall under its edge and nothing is left out but the plane, so it is exactly the ambiguous case; the
mask keeps 27.7 % and says "not sure" in Clean (pill, Object row, Keep Whole Pass). Before it was
whole only because the old code found no object (fallback). The merged-point counts per scene
(auto / set / whole) now agree for all scenes except this one.

### 3.2 synth_plane_cut ("Before A" = the import isolation, "After" = Plane Cut + isolation)

`$HOME/eval/base/pc/results.txt` against `$HOME/eval/after/pc/results.txt`.

- **After, every pass: identical** (the Summary's last column, and the Verdict: **16 of 16 passes pass**,
  diff of the two Verdict sections is empty).
- **Before A, rows that changed** (part kept / table and clutter kept; "-" = same):

| Pass | Base | After | Note |
| --- | --- | --- | --- |
| `ball_r15_marker_holes` 1 (no table) | 10 632 / 0 | 48 356 / 0 | plate no longer cut |
| `flat_vents` 1 | 48 008 / 84 500 (fallback: everything) | 48 002 / 12 848 | table now dropped; **6 part points lost** |
| `flat_vents` 2 | 49 369 / 84 969 (fallback) | 49 357 / 13 078 | table now dropped; **12 part points lost** |
| `perforated_grille` 1 | 0 / 5 648 | 16 685 / 11 512 | plate lying on the table is the object (unsure on the part-only pass) |
| `perforated_grille` 2 | 0 / 5 641 | 27 486 / 12 750 | |
| `plate_screws_bosses_ribs` 1 | 0 / 5 719 | 32 476 / 10 103 | the Isolate Object case |
| `relief_fine` 1 | 0 / 14 434 | 72 215 / 30 108 | |
| `perforated_grille`, block -4 mm, passes 1 / 2 | 27 159 / 12 880, 27 348 / 12 725 | - | unchanged |
| `perforated_grille`, block +4 mm, pass 1 / 2 | 0 / 5 651, 0 / 5 566 | 26 977 / 8 100, 27 497 / 11 998 | no longer depends on where the block stands |

"Table and clutter kept" rises on the rows where part kept was 0 (the clutter piece is joined to the plate
within 6 mm, the known contact-piece problem of open-issues §2.5); it falls on `flat_vents`. On all
passes where part kept was ≥ 90 % and a table is found, nothing changed: `box_edges` 34 999 / 9 465
and 33 805 / 9 236, `cylinder_r15_markers` 21 095 / 8 865, `cup_rim_partial` 63 048 / 941,
`shell_on_rim` 66 179 / 10 915, `shell_two_pass` pass 2 97 795 / 8 904, `ball_r15_markers` 18 813 /
11 257, `thin_fins` 33 200 / 11 075. **The one place where "part kept must not fall" is not met is
`flat_vents`: 6 and 12 of about 48 000 part points (0.01 %)**, in exchange for dropping 72 000 table
and clutter points that the old code kept (its fallback kept everything). Before B (old Remove
Plane + isolation) also changed on the passes above (it runs the same isolation).

### 3.3 synth_eval (`--no-align`), Isolation section and Make Solid

`$HOME/eval/base/eval/results.txt` against `$HOME/eval/after/eval/results.txt` (every scene run). 25
scenes unchanged; 5 differ, all because the isolation now keeps the part:

| Scene | Isolation kept (base → after) | Make Solid components / genus (truth), base → after | Solid o→t rms / p99, probes |
| --- | --- | --- | --- |
| `ball_r15_marker_holes` | 10 632 → 48 356 of 48 356 | g0 → g0 [g0] | 0.106 / 0.563 → 0.069 / 0.264; probes 48 → 62 of 72 |
| `plate_screws_bosses_ribs` | 5 719 → 42 579 of 110 943 (pass 1) | c5 g2 → c4 g5 [g5] | 0.235 / 0.752 → 0.056 / 0.114; probes 18 → 68 of 75 |
| `perforated_grille` | 5 648 / 5 641 → 28 197 / 40 236 | (empty mesh) g0 → c9 g108 [g141] | probes 282 → 221 of 283 (base: empty mesh, "100 % miss") |
| `relief_fine` | 14 434 → 102 323 | (empty mesh) g0 → g2 [g0] | probes 0 → 43 of 53 |
| `flat_vents` | everything (fallback) → 60 850 / 62 435 | **c4 g65 → c17 g7 [g5]** | rms 0.120 → 0.075; probes 70 → 72 of 122 |

**Not met: "Make Solid components / genus not worse on any scene" for `flat_vents`.** Its genus is
much better (65 → 7 against 5) but its components rise from 4 to 17: the isolation now keeps the part
plus the clutter pieces within the join gap (12 848 points), and Make Solid builds the extra
pieces. That is the known contact-piece problem (§2.5: `box_edges` 5 components, `cylinder_r15_markers`
5), now also seen where the old code had given up and kept the whole table. Not touched here.
`perforated_grille` and `relief_fine` had empty meshes before (their "g0" was an empty solid), so
their topology cannot be called worse.

### 3.4 Tests

| Where | Test | Fails on the old code? |
| --- | --- | --- |
| fusion | `a_plate_with_bosses_and_no_table_is_kept_whole` (kept 21 % before) | yes (flat / wall checks switched off) |
| fusion | `a_cylinder_lying_alone_is_kept_whole` (plain and density steps; 43 % before) | yes |
| fusion | `a_flat_plate_lying_on_the_table_is_the_object` (plate kept 0 before) | yes (new rule switched off) |
| fusion | `a_plate_whose_sides_are_not_seen_is_unsure_not_silently_cut` (OnlyThePlane, PlateEdge, a table with clutter is sure) | new API |
| fusion | `a_dome_alone_is_kept_whole_whatever_its_density_and_noise` | **no: passes on the old code too.** A synthetic cap does not reproduce the tangent-flank plane of the scene (RANSAC prefers the ring round the dome and rejects it by "below"); the scene's own regression is the P1 table above (`dome_density_steps`, `dome_r60_noise_010`) |
| fusion | existing table / turntable / board / `an_isolated_object_is_not_cut_by_its_own_face` / cut tests | still pass |
| app `isolation.rs` | `isolate_object_without_a_click_takes_a_flat_plate_lying_on_the_table` (the tool's first guess and the mask) | see below |
| app `isolation.rs` | `a_mask_is_saved_with_its_unsure_state_and_an_old_one_is_computed_again` | new format |
| app `app.rs` | `the_automatic_isolation_does_not_cut_a_clean_pass_of_a_plate` (kept 2 440 of 9 872 before; mask cached) | yes |
| app `app.rs` | `clean_shows_an_unsure_isolation_and_keep_whole_pass_sets_the_object` (pill text, Object row text, Keep Whole Pass, saved and reopened, undo) | new API |
| app `app.rs` | `clean_shows_what_the_automatic_isolation_leaves_out_of_merge`: a table with clutter gives a sure pill | extended |

"Old code" for the fusion tests: `$HOME/oldcheck.sh`-style run: the new `segment.rs` with the flat and
wall limits (and for the plate test the lying rule) switched off by constants, in a separate worktree
of `eabc025` with its own target dir. On the old code `isolate_object_without_a_click_takes_a_flat_plate_lying_on_the_table` fails
("plate kept 0 of 6 279"), run in that worktree with `CARGO_TARGET_DIR=$HOME/target-base`;
`the_automatic_isolation_does_not_cut_a_clean_pass_of_a_plate` fails too (2 440 of 9 872 kept).

**Counts** (`cargo test --release --workspace`, on the commit that carries this report): **675
passed, 0 failed, 21 ignored** over 51 test binaries; no compiler warnings in `scancraft-fusion`,
`scancraft-synth` or `scancraft` (only the workspace's own "unused dependency" lints). Before: the
crates I touched had fusion 28 and scancraft 171 unit tests (+1 e2e, 6 ignored); now fusion 33 and scancraft 176 (+1 e2e, 6 ignored: the clean_eval and live tests).

## 4. Commands (all with `. ~/.cargo/env; export CARGO_TARGET_DIR=$HOME/target`)

```text
cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth
S=$(ls -d $HOME/synth/*/ | xargs -n1 basename | paste -sd, -)
# base: on eabc025 (git worktree add $HOME/base-wt eabc025 --detach), same commands in that tree
SCANCRAFT_SYNTH_DATA=$HOME/synth SCANCRAFT_CLEAN_EVAL_OUT=$HOME/eval/after/clean SCANCRAFT_CLEAN_EVAL_SCENES=$S \
  cargo test --release -p scancraft -- --ignored clean_eval_p1 --nocapture --test-threads 1
cargo run --release -p scancraft-synth --example synth_plane_cut -- $HOME/synth $HOME/eval/after/pc
cargo run --release -p scancraft-synth --example synth_isolation -- $HOME/synth $HOME/eval/after/iso [scene,scene]
cp $CARGO_TARGET_DIR/release/examples/synth_eval $HOME/bin/synth_eval_after   # a copy: it re-runs itself per scene
$HOME/bin/synth_eval_after $HOME/synth $HOME/eval/after/eval --no-align
```

`synth_isolation` (new, about 30 s): per pass of every scene, the part-only pass (labels 0 and 1) and
the raw pass through `segment_object_checked`, with what was dropped (support / below / other), the
unsure state and the evidence of the plane tried (`part-only plane:` / `raw plane:` lines). It runs
the isolation without the app's fallback; the "kept %" column applies the app's 200 points / 5 %
fallback rule (shown as 100 %, and "other" then holds the dropped points).

Outputs: base `$HOME/eval/base/{clean,pc,iso,eval}`, after `$HOME/eval/after/{clean,pc,iso,eval}`
(plus `commit.txt`); `$HOME/eval/*/eval/results.txt` for the Isolation and Make Solid sections.
(Do not share one `CARGO_TARGET_DIR` between two worktrees: cargo then reuses the other tree's
workspace-crate artifacts by file time.)

## 5. Open problems

1. **Thresholds are tuned on the synthetic scenes only.** `walled` (reject 0.5, unsure 0.4) and `flat`
   (0.6) sit in the gaps of the 30 scenes (tables ≤ 0.31 / ≥ 0.73, plates ≥ 0.90, curved ≤ 0.48), not
   checked on a real raw scan (the three Revo scans are on the original PC): `Scans\` S3 isolation
   (335 321 of 642 638 points, 52 %) is the first thing to repeat. A real table scanned all round with
   its edge visible (a turntable, a thick board) could be taken for a plate and kept in the object;
   Plane Cut (`find_table`, which handles boards and turntables) is the app's answer to those, and
   the red preview in Clean shows it either way.
2. **Merge status names unsure passes** (follow-up, `app_project.rs::merge_passes`, out of scope).
3. Flat parts with no wall, nothing standing on them and no table (`flat_plain`, `flat_markers`, ...)
   still end in the old "no object told apart" fallback (whole pass); they are not unsure, since all
   of the pass is kept. A flat plate with small relief kept more than 5 % would be cut and, if less
   than 30 % is kept, flagged `OnlyThePlane` (`perforated_grille` 1).
4. `flat_vents` Make Solid: 17 components (section 3.3), the clutter pieces joined to the part.
5. `OnlyThePlane` also fires on a raw pass of a small part on a table with nothing else on it (no
   clutter); in the 30 scenes no raw pass is flagged, because clutter is always left out.
6. Part points lost on `flat_vents` Before A (6 and 12) and 1 on `dome_r60_noise_010` (single stray
   plane-like point); not investigated.

## 6. Review fixes (code review of 45f738e)

Measurements after the fixes (`$HOME/eval/rev/{clean,pc,iso}`, same commands as section 4): P1, the
synth_plane_cut Summary and Verdict (16 of 16), and the `synth_isolation` table are **identical** to
the "after" run (the fixes change no label of an unseeded pass, only the unsure flag and seeded
picks); `synth_eval` was not run again for that reason.

| # | Finding | Verdict | Evidence |
| --- | --- | --- | --- |
| 1 | The flat / wall rejection also applies to seeded picks (a click on the part on a table whose edge shows) | **Holds, fixed.** The rejection is applied only when there are no seeds; with seeds the plane is judged as before | `a_click_keeps_a_table_whose_edge_shows_as_a_table`: slab with scanned 5 mm sides all round (walled 1.0) and a box; without a click the plane is not a support (documented), with a click the slab is support and kept ≤ 1 %. It fails with the old seeded behaviour (checked by switching the seed exemption off in a worktree) |
| 2 | A flat plane-like piece lying on the plane (a thick mat) may win on size and throw the part out | **Holds, mitigated, not eliminated.** New `Unsure::LyingFlat`: a lying flat piece was taken and a piece that is not flat, not joined to it, has at least 20 % of its size (`LYING_RIVAL_SHARE`). Saved as value 4 of the unsure byte; text "a mat beside the part looks the same". Labels are unchanged: the mat is still taken | `a_flat_mat_beside_the_part_is_taken_but_marked_unsure` (mat 120 x 100 x 4 mm, box 40 mm: box has 0.65 of its size; the click on the box still wins). No raw pass of the 30 scenes is flagged (clutter within the 6 mm join gap joins the plate; the rest is under 20 %), so plates on tables stay sure. **Still open**: a part under 20 % of a mat's size is silent; a real scan is the only way to know how often that happens |
| 3 | Two `UNSURE_MARGIN` constants with different meanings | **Holds, fixed.** The fusion one is private and named `CLOSE_CALL_SIZE_RATIO` | |
| 4 | The dome test cannot fail on the bug | **Holds, fixed.** The old test is marked a regression guard (comment says it passes on the old code); new `a_dome_flank_scanned_alone_is_kept_whole` (sphere R 60, polar 25-50 degrees, 100 degrees azimuth) gets a tangent plane (flat 0.29) and **fails on the old acceptance** ("kept 0", i.e. the object is empty and the app would fall back) | the test with the flat and wall limits switched off in a worktree of the new code |
| 5 | The unsure state is visible only in Clean | **Not a defect of this diff, out of scope.** Merge's status line is in `app_project.rs` (forbidden tonight). Kept as the first follow-up (section 5, item 2) | |

Tests after the fixes: fusion 36 passed (28 at base), scancraft 176 passed + 6 ignored;
the suites of scancraft-synth, scancraft-segment and scancraft-align in the same run all pass; 0 failures except a timing flake: `a_pass_whose_object_you_set_keeps_all_its_points_through_merge`
hit the 20 s limit of `finish_job` in 3 full runs of the app test binary and passed alone (0.1 s),
with `--test-threads=2`, on the previous commit and in a later full run. It has no code in
common with the change (a pass with the object set is never segmented); not investigated further.
