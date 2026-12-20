# Aligning the two faces of a thin wall that share no surface (2026-12-15)

Branch `agent/j-20261215-205250-306a` from `agent/hybrid-color`. Scope: `crates/scancraft-align`
(the through-wall search, the graph rule, synthetic sheets, tests), `apps/scancraft` (Align Pass /
Align All state and wording), docs. Marker detection is untouched; the bottom passes' false marker
detections are not used anywhere.

## 1. The failure and the idea

A thin bent shell (the owner's: a shallow V, about 190 x 165 mm, wall 3.7 mm) is scanned once from
above and twice from below. The top pass sees only the top face, the bottom passes only the
bottom face, the rim is barely scanned. Bottom onto bottom is Good, bottom onto top was Fair at
score 0.004 and ambiguity 0.7: the two passes share no surface, and the ordinary search can only
find a flank of one lying on a flank of the other.

By hand it works: move the bottom points inwards along their normals by the thickness t
(`p - t * n`, normal flipped) and run the ordinary search. That is now automatic, in
`align_robust` and so in Align Pass and Align All.

## 2. What changed (library)

| Where | What |
| --- | --- |
| `crates/scancraft-align/src/thin_wall.rs` (new) | `ThinWallConfig`, `ThroughWall` (thickness, spread, both pairing fractions, how many of the thicknesses tried found it, `solid()`), `offset_inwards` (`p - n t`, normals flipped: the pose found for the offset cloud is also the pose of the real source), `find_poses` (feature + RANSAC + ICP per thickness 2 / 4 / 6.5 mm and per direction), `supporters`, `profile_thickness`, `settle_slide` |
| `src/global.rs` `align_robust` (from the `let ordinary = finish(...)` line, about 680) | the ordinary result is computed as before; the wall path runs only when the ordinary result is **not** Good and consistent, or is but covers less than 0.6 of the pass *and* there is a sign of a thin wall (both passes sheet-like, or a result pairing them as two faces; section 8), and its result replaces the ordinary one only when it is Good, scores at least 1.5 times the ordinary best, pairs at least 0.2 of both passes (and at least 0.6 when the ordinary result was Good and consistent); `RobustConfig::thin_wall: Option<ThinWallConfig>` (`None` switches it off) and `Candidate::through_wall` |
| `src/quality.rs` | `match_surfaces` extracted; `weakest_motion` (the way a bent sheet slides along itself) and `contact_fraction`; `Shell::is_wall` takes 0.8-8 mm (`WALL_MIN_MM` / `WALL_MAX_MM`; it was 1-6 and refused a 6 mm wall that measures 6.1) |
| `src/graph.rs` | `GraphEdge::through_wall`; in the tree an overlap outranks a through-wall edge (`priority`); a loop with a through-wall edge on it (closing or in the tree) has to close within 1 deg / 0.5 mm (`max_wall_cycle_*`, the ordinary limits are 3 deg / 5 mm); `measure_edges` runs the wall search only between groups of passes the settled ordinary edges leave apart (section 7) |
| `src/synthetic.rs` | `thin_sheet`, `thin_sheet_passes` (V fold with a rounded crease and a curved shell, any wall thickness, top face only / bottom face only, noise along the line of sight and normals about 4 deg off as in `scancraft-synth`) |
| `tests/thin_wall.rs`, `tests/real_data_wall.rs` (new) | the checks of section 4 |

### How a wall hypothesis is judged

1. For each start thickness (2 / 4 / 6.5 mm) and each direction: offset the source inwards, flip
   its normals, run the coarse feature search and ICP against the target, move the pose back to
   the real source.
2. Keep the poses whose real faces measure as a wall (`Quality::wall()`: a narrow peak 0.8-8 mm
   behind the target, no piercing) over at least 0.2 of both passes. `supporting` counts how many
   of the three start thicknesses found the same pose (within 3 deg / 5 mm).
3. **Thickness.** On a smooth shell pose and thickness trade off along the surface normal, so the
   fit is not left to estimate it: `profile_thickness` holds the thickness at 0.8, 1.2, ... 8 mm,
   fits the pose at each and takes the thickness whose pairs agree best (then 0.1 mm steps).
4. **Slide.** On a fold the pose also slides along the crease without any pair noticing;
   `settle_slide` moves along the weakest motion and takes the position where the passes' outlines
   cover each other best (a narrow sideways window: a pass's edge must have the other face behind
   it).
5. **Two measures of the thickness must agree** (the thickness the pose was fitted with and the
   median gap of the paired faces at the end, within 0.6 mm). This is the check that turned the
   real S2 -> S1 from a confident wrong placement (6.46 mm wall, 7.9 mm off) into the right one
   (2.84 mm, section 4.3). A slide that changes the thickness by more than 0.6 mm is refused.
6. Only a **Good** wall result is offered. (An Uncertain one replaced the correct but weak overlap
   of `perforated_grille_same_side`, a same-side pair with a regular hole pattern, before this
   rule.)
7. Candidates of one slide family are pruned to the best and its closest twin of the other
   direction, so a slid copy is not reported as a rival, and the result is marked
   `through_wall` with the measured thickness. The both-directions agreement and the ambiguity
   ratio work as before.

## 3. What the app shows (`apps/scancraft/src`)

- **Align card (preview)**: the row "Found by: Through the wall" replaces "Runs"; the line "Placed
  as the other side of a 3.7 mm wall" (`ui_panels.rs::through_wall_line`); the tooltip gives the
  thickness, spread, the share paired in both directions and how many thicknesses found it and
  says to check the result in the view / use Point Pairs (`through_wall_tip`). Accepting: "Aligned
  Scan 2 as the other side of a 3.7 mm wall".
- **Align All**: the same line in the pass rows, pair rows and the selected-pass card; the message
  lists "placed as the other side of a wall: Pass (3.7 mm wall)" (`alignment.rs::Placement` /
  `EdgeReport::through_wall`, `app_project.rs`).
- **A weak through-wall placement stays a guess** (`PlacementDoubt::weak_wall`, saved as an
  optional pass field with the wall, only valid while the pass is at the pose it was saved at):
  found with one of three thicknesses only (`ThroughWall::solid`), or under half of a pass paired,
  or not a Good fit. It is Fair, never Good, shown in the warning colour: "weak match through a
  wall" / "Weak match through a wall · not a confident result", and the status says "Pass 2 is
  placed through a wall on weak evidence · check it before Merge".
- Wording: `docs/architecture/ui-wording.md`. Tests: `align_pass_through_a_wall_says_so_and_a_weak_one_stays_a_guess`,
  `align_all_through_a_wall_keeps_the_thickness_and_a_weak_one_stays_a_guess`,
  `a_through_wall_placement_round_trips_and_only_counts_at_the_pose_it_was_saved_with`.

## 4. Measurements

All numbers from release builds on the agent pool sandbox; the "base" is `agent/hybrid-color`
(`d79bee9`'s parent) in a separate worktree and build directory.

### 4.1 Synthetic thin sheets (`tests/thin_wall.rs`, analytic generators)

Bottom pass (source) onto the top pass, no rim, 0.06 mm noise, normals about 4 deg off, `align_robust`
with the default config. Base: the ordinary search is wrong on every one (the control
`the_ordinary_search_does_not_find_the_wall_placement` runs `thin_wall: None` on the V fold: Good,
consistent, 180 deg / 155 mm wrong, score 0.30 - flank on flank).

| Scene | Wall | Rotation error | Displacement error | Measured thickness | Verdict | Ambiguous |
| --- | --- | --- | --- | --- | --- | --- |
| V fold | 2.0 mm | 0.00 deg | 0.03 mm | 1.97 | Good, consistent | no |
| V fold | 3.7 mm | 0.00 deg | 0.11 mm | 3.71 | Good, consistent | no |
| V fold | 6.0 mm | 0.00 deg | 0.33 mm | 6.12 | Good, consistent | no |
| Dome | 2.0 mm | 0.01 deg | 0.04 mm | 1.98 | Good, consistent | no |
| Dome | 3.7 mm | 0.02 deg | 0.13 mm | 3.74 | Good, consistent | no |
| Dome | 6.0 mm | 0.07 deg | 0.27 mm | 6.16 | Good, consistent | no |

Limits 1 deg / 1 mm / 0.3 mm thickness: all within (the 6 mm thickness is read 0.12-0.16 mm too thick
by the pair median, inside 0.3). Two unrelated parts (dome bottom against the V fold's top):
`through_wall` stays `None`, and the result is identical to `thin_wall: None` (an ordinary
"Good" at score 0.008, which is the base's behaviour for that pair and is not changed here).
The wall path costs 55-95 s per pair on these 58 k-point clouds when the ordinary search cannot
settle (it adds nothing when the ordinary result is Good and consistent over most of the pass).

### 4.2 `scancraft-synth` alignment scenes (`synth_align`, 15 passes, no truth isolation)

Base against this branch, rotation / displacement error and verdict. Identical rows are listed
once.

| Scene (pass) | Base | This branch |
| --- | --- | --- |
| `shell_two_pass` (2) | 179.8 deg / 63.0 mm, Uncertain, ambiguous | **0.24 deg / 0.18 mm, Good**, ambiguous 0.81 |
| `shell_three_pass` (3) | 180.0 deg / 89.5 mm, Uncertain | **0.15 deg / 0.13 mm, Good** |
| `perforated_grille_same_side` | 0.05 deg / 0.11 mm, Uncertain | 0.05 deg / 0.11 mm, Uncertain (an intermediate version, with Uncertain wall results allowed, turned it into 179.9 deg / 40.6 mm: fixed by "only a Good wall result") |
| `align_no_overlap`, `align_rim_trimmed`, `box_edges`, `flat_two_pass_offset`, `flat_two_pass_tilt`, `flat_vents`, `flat_vents_same_side`, `heldout_faces_a`, `heldout_faces_b`, `perforated_grille`, `plate_screws_bosses_ribs`, `shell_three_pass` (2) | unchanged | identical (same error, verdict and ambiguity) |

Passes more than 5 deg off: 10 of 15 on the base, 8 of 15 now (the remaining ones are the known
half turns of the plates and `shell_three_pass` 2, which are the same on the base).
`cargo test --release -p scancraft-synth`: see section 5.

### 4.3 The real Revo shell scans (`revo-shell-v1`)

`real_data` (7 tests) and `real_data_trim` pass with their limits unchanged, and every
marker-fit number is identical to the base: S1 <-> S3 0.272 deg / 0.632 mm and S2 <-> S3
0.100 deg / 0.182 mm (reference S2), the trimmed-rim case unchanged (see section 5 for the final
log). What is new is the S1 <-> S2 edge. S1 (outside) and S2 (inside) touch only along a
barely scanned rim; on the base `align_robust` gives **Poor** (176 deg / 157 mm off, `Rejected(Poor)`
in Align All) and S2 is placed through S3.

`tests/real_data_wall.rs` (ignored, needs the set) runs `align_robust` on S2 -> S1 and S3 -> S1 with and
without the wall path and compares with the built-in verified transform (which itself is
1.2 deg / 2.7 mm from Revo's marker fit):

| Pair | Wall path | Result | From the verified transform |
| --- | --- | --- | --- |
| S2 -> S1 | off (base) | Poor, no placement | 176 deg / 157 mm |
| S2 -> S1 | on | Good, consistent, **through a 2.84 mm wall** (spread 0.08, pairs 0.84 / 0.86, 2 of 3 thicknesses), 117 s | **1.09 deg / 2.51 mm** (the Align All route through S3 is 1.15 deg / 2.67 mm) |
| S3 -> S1 | off / on | Good, consistent, no wall path, identical | 0.25 deg / 1.53 mm |

An early version of the path gave S2 -> S1 a Good, "solid" wall of 6.46 mm, 1.64 deg / 7.9 mm off:
on this part the thickness profile has a broad valley (residual 0.24-0.25 mm from 3.2 to 4.8 mm) and
the slide search moved the pose along the surface normal. The rule "the fitted and the measured
thickness agree within 0.6 mm" removes it; the profile contrast (residual at +-1.2 mm over the
minimum, 1.1-1.3 on every case, correct or not) does not separate the cases and is not used.
In Align All (all `real_data` references S1, S2, S3, the fused clouds and the whole scene) the
S1 -> S2 edge is now **Kept, Good, consistent** (score 0.49-0.52, both directions find the same pose
to 0.001 mm) where the base had `Rejected(Poor)`, and it closes the loop S1-S3-S2 within the
through-wall limit of 1 deg / 0.5 mm. The tree is unchanged (S1-S3 and S2-S3: an overlap outranks a
through-wall edge), so every pose and every marker-fit number is identical to the base. The first
version without these two graph rules put S1 and S2 1.2 deg / 2.3 mm off the marker fit through the
through-wall edge and failed two `real_data` tests, and it made
`connects_inside_and_outside_scans_of_a_shell` place pass 1 1.18 mm off through a wall measured
4.0 mm instead of 3.0 mm; that test is why the loop limit is 0.5 mm.

In `real_data_trim` (S1's rim trimmed, S2 as the reference) the S2 -> S1 edge is Good and consistent
in both directions but `Rejected(Cycle)`: against the S2-S3-S1 route it is off by more than 1 deg /
0.5 mm. S1 is placed exactly as on the base (`339.63, -127.02, 800.46`, through S3).

Real-data tests, base against this branch (each passes on both): `real_data` 7 tests (base 541 s,
now 770-1010 s: S1 <-> S2 now runs the wall search in each Align All, about 100 s each, on a loaded
machine), `real_data_trim` 1, `symmetric_plate` 3, `turned_over_plate` 2. Marker-fit numbers
(rotation / offset of the pose from the fit of Revo's shared markers), base = this branch:
S1 <-> S3 0.272 deg / 0.632 mm (reference S2), 0.199 deg / 0.440 mm (fused clouds), 0.272 / 0.632
(reference S3 and S1); S2 <-> S3 0.100 deg / 0.182 mm, 0.093 / 0.203 mm; whole-scene case
S1 <-> S3 0.094 deg / 0.575 mm, unchanged.

## 5. Verification

Final code (`ab450ac` library, app unchanged since `3cdc9b1`):

- `SCANCRAFT_ALIGN_DATA=<revo-shell-v1 list> cargo test --release --no-fail-fast -p scancraft-align -- --include-ignored --nocapture`:
  lib 92 passed (base 89; +3 `thin_wall` unit tests), `real_data` 7 passed, `real_data_trim` 1,
  `real_data_wall` 1 (new, ignored), `symmetric_plate` 3, `thin_wall` 4 (new), `turned_over_plate` 2; 0 failed.
- `cargo test --release --no-fail-fast -p scancraft-synth`: lib 34 passed, 2 ignored, 0 failed; the
  ignored `align_two_face` test (`--ignored`) passes; `synth_align` table in section 4.2.
- `cargo test --release --no-fail-fast -p scancraft --bin scancraft -- --skip discovery`: 634 passed,
  3 failed, 28 ignored in the full run; the 3 (`a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files`,
  `review_no_reprojection_on_ui`, `turntable_passes_with_feature_and_marker_tracking_record_...`) timed out
  waiting for simulator frames while the machine was loaded and **pass alone** (3 passed, 69 s). An earlier
  full run had one other load failure (`a_continued_pass_replays_each_session...`), also passing alone.
- Test additions: 4 in `tests/thin_wall.rs`, 3 unit tests in `thin_wall.rs`, 1 ignored real-data
  test, 3 app tests; graph changes are covered by `connects_inside_and_outside_scans_of_a_shell` and the
  real-data tests.

## 6. Limits and open points

- Pose and thickness trade off along the surface normal of a smooth shell. The two-measure
  agreement and the outlines pin them on the synthetic sheets (which have a cut corner, an
  off-centre crease or cubic terms to break the dome's and the wedge's symmetries; a perfectly
  symmetric dome stays ambiguous) and on the real shell, but a sheet with no asymmetry at all and
  no outline cannot be pinned: such a result would show as ambiguous, a guess in the app.
- The owner's own data was not available: the tests are analytic sheets modelled on the brief
  (shallow V, 190 x 165 mm, 3.7 mm) plus the real Revo shell. Please try the owner's three passes.
- Time: 55-120 s per pair that needs the wall path on 60 k-point passes (parallel, `rayon`), on top
  of the ordinary search. Nothing is added when the ordinary result is Good, consistent and covers
  at least 0.6 of the pass.
- Not done (tool ideas, docs only): AI alignment fallback, AI point placement, user alignment
  tools (manual placement, flip 180 degrees, "two sides of a wall" pair, point picking) and point
  cloud repair tools: `docs/open-issues.md` section 4.14 and `docs/architecture/ai-agent-tools.md`
  section 2.5 (the flip request is also in section 2.10).

## 7. Review (second run)

An independent review of the first run found 10 points (4 medium, 6 low). Each was checked against
the code; all held in some form. Fixed, with the test that covers it:

| # | Finding | Check and fix | Test |
| --- | --- | --- | --- |
| 1 | The expensive refinement (`profile_thickness`, `settle_slide`) ran on every raw wall pose before duplicates were dropped | Checked: the review's premise ("one pose found six times") is not what the sheets show: the six coarse poses of a V fold differ by 2-11 mm along the fold (the thickness / pose trade-off), so a 1.5 deg / 2 mm dedup would merge none. Poses that agree within the supporters' limits (3 deg / 5 mm, per direction) are now one hypothesis, refined once from the best copy; the polished results are still de-duplicated. V fold: 6 poses, 3 refined (was 6) | `tests/thin_wall.rs::the_refinement_runs_once_per_distinct_pose`, `RobustAlignment::wall_search` (`WallSearch`: poses, walls, distinct, polished) |
| 2 | Align All ran the full wall search for every unsettled pair (most of the n(n-1)/2 pairs of a project) | `measure_edges` is two-phase: the ordinary search for every pair, then the wall search only for pairs *between* groups of passes that the settled ordinary edges (Good, consistent, contact >= 0.6) leave apart, per pair of groups until one pair is placed Good and consistent (`wall_search_groups`, `GraphEdge::wall_search`). Pairs inside a group, and unrelated pairs of a connected project, never pay. Not looked for any more: a through-wall edge between passes that are connected anyway (it only added a loop check) | `graph::tests::the_wall_search_is_planned_only_for_pairs_between_groups_of_passes`; `connects_inside_and_outside_scans_of_a_shell` asserts no wall search ran for its connected 0-1 pair |
| 3 | `align_robust` returned `Err` before the wall path when every ordinary run failed | The wall path now also runs when the ordinary search found nothing (candidates are the wall results only); `Err` only if that finds nothing too. Old code: `Err` (test panics "not placed") | `tests/thin_wall.rs::a_wall_pair_is_placed_when_the_ordinary_search_finds_nothing` (ordinary feature grid made 40 times too coarse; V fold and dome placed within 0.1 deg / 0.3 mm) |
| 4 | A pass hanging below a weak-wall pass in Align All showed as confident | The weak-wall doubt is inherited down the tree like an ambiguity (`align_all_doubt` walks the parents); the status names the dependent pass | `app::tests::align_all_a_pass_below_a_weak_wall_is_a_guess_and_one_below_a_solid_wall_is_not` and the changed assertions of `align_all_through_a_wall_keeps_the_thickness_and_a_weak_one_stays_a_guess` (failed before) |
| 5 | Unrefined wall placements (beyond `polish`) were re-added to the result list | Dropped (the config documentation always said so). Unreachable with the default config, which refines at most 6 | `tests/thin_wall.rs::only_refined_wall_placements_are_offered` (`polish: 1`; **passes on the old code too**: it pins the rule, it does not show a failure) |
| 6 | The refine step checked only that a wall exists; the 1.5 x score floor compared scores at different fine tolerances | A refinement must still pair >= `min_wall_fraction` of both passes, every offered wall pairs that much, and wall candidates are scored at the shared fine tolerance of the ordinary results (their own when there are none) before the floor test (`Candidate::at_tolerance`) | covered by `thin_wall.rs` and `real_data_wall` (numbers unchanged); no separate failing test |
| 7 | The tight 1 deg / 0.5 mm loop limit applied only when the closing edge was through-wall | Applied when any edge of the loop is | `graph::tests::a_loop_through_a_wall_tree_edge_closes_within_the_tight_limits` (failed before: a wall tree edge 2 mm off passed the 5 mm limit) |
| 8 | A pass switched to its rival in Align All was saved as "placed through a wall" with the best pose's thickness | `Placement::shown_wall` is `None` once the rival is chosen; accept uses it | `app::tests::align_all_a_pass_switched_to_its_rival_is_not_saved_as_placed_through_a_wall` (failed before) |
| 9 | `supporting` counted at the coarse pose, kept after a slide of up to 8 mm | Recounted at the final pose against the coarse poses | `tests/thin_wall.rs::the_supporters_are_counted_at_the_final_pose` (equality with the recount; on the sheets here it held before as well) |
| 10 | "Fails on the base" was compile-only | Comment corrected: the `thin_wall: None` control is the base's behaviour | wording only |

Cost: the real-data suite (`real_data`, 7 tests) ran 690 s (770-1010 s in section 4.3, base 541 s)
on the 6-core pool machine. Nothing else in the numbers moved: the real S2 -> S1 is the same
1.09 deg / 2.51 mm through a 2.84 mm wall with 2 supporting thicknesses, S3 -> S1 and every marker-fit
number are unchanged, the synthetic sheets are within 0.07 deg / 0.33 mm as before.

Verification (final code): `cargo test --release --no-fail-fast -p scancraft-align -- --include-ignored`
with `SCANCRAFT_ALIGN_DATA` = `revo-shell-v1`: lib 94 passed (+2 graph tests), `real_data` 7,
`real_data_trim` 1, `real_data_wall` 1, `symmetric_plate` 3, `thin_wall` 8 (+3 new, one of them the
refinement count), `turned_over_plate` 2; 0 failed. `-p scancraft-synth`: 34 passed, 2 ignored;
`align_two_face --ignored` passes. App (`--skip discovery`): 633 passed in the full run, which had 6
timeouts of simulator capture tests ("scanner stopped sending frames"), all six pass when re-run
alone; none touches alignment.

## 8. Second review round (wall search only on evidence, shared ordinary results)

A second independent check found the thin-wall work sound but too eager and too repetitive. All
seven points held; fixed as follows.

| # | Point | Fix | Test |
| --- | --- | --- | --- |
| 1 (high) | The wall search ran for every Good, consistent result over less than 0.6 of the pass, i.e. for ordinary partial overlaps (a turntable pass 40 % over the last) | `thin_wall::wanted`: the search runs when the ordinary result is not Good and consistent (as before), or is but covers < 0.6 **and** shows a sign of a thin wall: both passes sheet-like (`sheet_likeness` <= 0.3: V fold 0.20, dome 0.16, the Revo shell passes 0.36-0.48, solid test part 0.55-0.63) or one ordinary result pairs the passes as two faces of a wall over >= 0.15 of both. Not usable: "the passes face opposite ways", because each pass is in its own frame (V fold: dominant-direction dot +0.74 although one is the top and one the bottom) | `tests/thin_wall.rs::a_good_partial_overlap_of_an_ordinary_part_does_not_run_the_wall_search`, `a_good_partial_overlap_of_two_sheets_still_runs_the_wall_search`, `thin_wall::tests::sheets_are_flat_and_solids_are_not`; the sheets of the first-round tests (2 / 3.7 / 6 mm, Good over 0.4-0.5) are still placed |
| 2 (medium) | Align All phase 2 repeated the ordinary search; sequential over every pair between two groups | `align_robust` is split into `align_ordinary` and `align_walls` (continues from the ordinary result: candidates, outline checks and fine matches are reused). `measure_edges` keeps phase 1's results, plans the pairs (`wall_search_groups`: only edges whose ordinary result leaves room for a wall do not connect), orders them by likeness in size, takes at most `GraphConfig::max_wall_pairs` (4) per pair of groups, runs `wall_batch` (2) at a time in parallel and stops after a batch with a Good, consistent edge | `tests/thin_wall.rs::align_all_runs_the_wall_search_for_one_batch_of_cross_pairs` (two tops + two bottoms: one batch, only cross pairs, connected; `max_wall_pairs: 1, wall_batch: 1` searches exactly one), `graph::tests::the_wall_search_is_planned_only_for_pairs_between_groups_of_passes` |
| 3 (low) | A loop with a through-wall tree edge that closes by the ordinary limits and fails only the tight ones could drop the exact ordinary closing edge | the blame for such a loop falls on its through-wall edges alone | `graph::tests::a_loop_through_a_wall_tree_edge_closes_within_the_tight_limits` (now: the wall edge is rejected, the exact edge stays, pass 1 lands where the exact edges put it) |
| 4 (low) | The Align All card read `p.through_wall` | `ui_panels::placement_wall_line` uses `Placement::shown_wall()` | `app::tests::the_align_all_card_names_a_wall_only_while_the_placement_through_it_is_shown` |
| 5 (low) | A pass that only hangs on a weak wall said "placed through a wall on weak evidence" | label, headline, tip and status say "hangs on a pass placed through a wall on weak evidence" (`PlacementDoubt::label_for` / `headline_for`; the pass's own `wall` decides) | app tests `align_all_a_pass_below_a_weak_wall...`, `align_all_through_a_wall_keeps_the_thickness...` |
| 6 (low) | `Shell::is_wall` widened from 1-6 to 0.8-8 mm for every evaluation | kept (the 6 mm sheets measure 6.1 mm and need it) and **measured**: over every quality (both directions) of every ordinary candidate of the pairs below, how many shells are a wall in the wide band and not in the old one: **0 of 476** (367 with a shell) | `tests/wall_band.rs` (ignored; 5 synthetic sheets, 4 real Revo pairs, 17 `scancraft-synth` scenes with `SYNTH=<dir>`; 3 flat-plate scenes gave no ordinary result and are not counted) |
| 7 (low) | Two tests could not fail on the old code | `only_refined_wall_placements_are_offered` now compares the offered placements with the refined ones (`WallSearch::refined`; with the old re-adding of unrefined placements restored it fails on Dome 2 mm); `the_supporters_are_counted_at_the_final_pose` uses the probe of the code (`WallSearch::probe`) and tight agreement limits (0.2 deg / 0.5 mm), where the old count (taken at the coarse pose, at least 1) is 1 and the new one 0 on the dome | `tests/thin_wall.rs` |

### Timing (6-core pool machine, wall clock, one run each, nothing else running)

"before" is the previous commit (`ce63c17`), "after" this one; `tests/wall_timing.rs` (ignored)
runs the same cases in both trees (it only uses API both have). Without = `thin_wall: None`.

| Case (wall-clock, with wall search \| `thin_wall: None`) | before (`ce63c17`) | after |
| --- | --- | --- |
| Align Pass, solid part, partial overlap (Good, 0.56 of the pass), 4 k pts | 1 \| 0 s | 1 \| 0 s |
| Align Pass, dense solid partial overlap (contact 0.59), 21 k pts | **11 \| 7 s** | **7 \| 7 s** |
| Align All, turntable 5 passes 40 deg apart (partial overlaps), 4 k pts | 3 \| 3 s | 3 \| 3 s |
| Align All, turntable 4 passes 80 deg apart | 2 \| 2 s | 2 \| 2 s |
| Align All, dense turntable 5 passes 40 deg apart, 21 k pts | 49 \| 48 s | 48 \| 48 s |
| Align Pass, V fold 2 mm (placed through the wall in both) | 24 \| 13 s | 22 \| 12 s |
| Align Pass, V fold 3.7 mm | 24 \| 11 s | 26 \| 10 s |
| Align Pass, V fold 6 mm | 43 \| 14 s | 33 \| 12 s |
| Align Pass, dome 3.7 mm | 24 \| 11 s | 23 \| 11 s |
| Align All, V fold, 2 tops + 2 bottoms (1 wall edge) | 75 \| 48 s | 72 \| 48 s |
| Align Pass, real S2 -> S1 (Good through a 2.84 mm wall; Poor without) | 90 \| 58 s | 88 \| 57 s |
| Align Pass, real S3 -> S1 | 12 \| 11 s | 12 \| 12 s |
| Align Pass, real S3 -> S2 | 11 \| 11 s | 11 \| 11 s |
| Align All, real S1, S2, S3 | 79 \| 86 s | 73 \| 87 s |

All results are unchanged between before and after (same verdicts, wall true only for the
sheets and S2 -> S1). Single runs, so differences of 2-3 s are noise (the 43 s of V fold 6 mm is
probably one such run); the clear change is the dense partial overlap (+4 s before, +0 s now).
The synthetic passes have 4-21 k points, the real ones about 60 k.

Reading: where the wall search is needed (sheets, the real S2 -> S1) the time is about the same
(the saving from reusing the ordinary result is the ordinary search's share of the second run:
a few seconds on the sheets, nothing visible on the real pair, whose Poor ordinary result needs
the longer search anyway); where it is not needed (a Good, consistent partial overlap of an
ordinary part) the "after" time equals the time without the wall search, and the "before" time
had the full search added (here +4 s on 22 k-point passes; the search grows with the point count,
60 k-point passes took 55-120 s in the first round). Align All on the real scans did not use the
wall search before either (S3 settles both other pairs); on a turntable project it costs nothing.

### Verification

- `cargo test --release --no-fail-fast -p scancraft-align -p scancraft-synth -- --include-ignored
  --skip wall_timing` with `SCANCRAFT_ALIGN_DATA` on the fetched `revo-shell-v1` and `SYNTH` on
  generated scenes: lib 95 passed; `real_data` 7 passed (577 s); `real_data_trim` 1; `real_data_wall`
  1 (S2 -> S1 still through the wall); `symmetric_plate` 3; `thin_wall` 11; `turned_over_plate` 2;
  `wall_band` 1 (0 differences); `align_two_face` 1; scancraft-synth 35 passed, 1 failed:
  `known_failure_strays_are_dropped`, an `#[ignore]`d documented known failure that only ran
  because of `--include-ignored` (unrelated, unchanged).
- `cargo test --release --no-fail-fast -p scancraft --bin scancraft -- --skip discovery`: 639
  passed, 1 failed (`a_new_pass_hides_the_earlier_ones_but_continuing_does_not`, a capture test
  that times out under load; passes alone in 1.9 s).
