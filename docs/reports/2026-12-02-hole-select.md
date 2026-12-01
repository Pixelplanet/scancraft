# Choosing which holes to fill: Fill Holes and Make Solid (2026-12-01/02, chain hole-select)

Branch `agent/j-20261201-202350-71ca`, based on `dev` at `e4224aa`. Scope: `holes.rs`, the hole
filling of Make Solid (`solid/holes.rs`, `solid.rs`), the app's Fill Holes and Make Solid cards and
their viewport picking, tests, `docs/architecture/ui-wording.md`.

## What was reported

Fill Holes and Make Solid close openings the scan clearly shows, e.g. the screw holes in the two
mounting brackets at the rim of the Revo shell part. The user asked to choose: "some kind of fill
holes brush or select tool so we don't fill everything everywhere". The analysis of
`docs/reports/2026-12-01-solid-holes.md` shows why Make Solid needs more than skipping the filler:
the Poisson solve closes a small hole through a thin wall whose bore wall was never scanned, so a
kept hole must be cut back open after the solve.

## Fill Holes: hole by hole

`scancraft_mesh::HoleFiller::fill_indices(&mut mesh, &[usize])` fills only the holes at those
indices (the order of `find_holes`); `fill` and the new `fill_where` share all patch code, so the
patch of a chosen hole is the same as before.

The app keeps the choice in `HolePreview` (`selected`, `manual`, `revision`):

* the size limit and "Keep the largest opening" are the **starting choice**;
* clicking a hole's outline in the view (`ui_viewport::fill_hole_picks`, nearest outline vertex
  within 6 px, front-most) or its row in the card toggles it; the choice then stays when the
  sliders move;
* **Fill all** / **Keep all** choose every hole (the border included: Fill all closes the mesh);
* the card lists holes largest first ("Hole 4 · 31 mm rim · 5.0 mm across"), the outline is redrawn
  per hole (orange filled, grey kept open), and Apply runs `fill_indices` on the chosen ones as one
  undo step. "No hole is marked to fill: click a hole in the view, or Fill all" when nothing is
  chosen.

## Make Solid: kept-open sites

`scancraft_mesh::solid::KeepOpenSite { centre, normal, radius_mm }` and
`SolidConfig::keep_open: Vec<KeepOpenSite>` (empty by default).

1. **Skip the filler there.** Hole-fill points within a site's cylinder (radius + 0.5 mm, wall
   thickness + 1.5 mm either way along the normal) are dropped before the solve.
2. **Cut after the solve.** `holes::cut_keep_open` sets every band node within the site's cylinder
   to χ = 0 (radius, ±(wall + 1.5 mm) along the normal, both directions so a site on the far face
   or a flipped normal still goes through). Welded marching cubes then makes the bore wall, and
   the surface stays closed by construction; the rest of the pipeline (components, slivers,
   smoothing, repair) runs as before.
3. `keep_open_skipped_fill` and `keep_open_cut_nodes` go into `SolidReport` (JSON keys only when
   nonzero, so a run without sites writes the same report as before).

App side: the Make Solid card has **Keep open** — a click on the points in the view marks a place.
The click is the cursor's point on the sheet's plane through the picked point (so a click into a
hole's middle marks the middle, not the rim point it was nearest to); the sheet normal is the mean
normal of the points within 0.8 mm of the picked point; the radius is the card's (0 = measured:
`solid::free_radius_mm`, the distance in the sheet's plane to the nearest scanned point, i.e. the
hole's free radius, kept to 1–12 mm). Rings of that radius are drawn in the view, the card lists
them ("Opening 1 · 2.6 mm radius") with Remove buttons, and they are saved with the project in
`settings.processing.solid_keep_open` (optional; absent reads as none) and swapped with their tab.

## Measurements

### Synthetic (mesh crate tests)

* `a_kept_site_cuts_a_round_opening_through_the_wall`: a 5 mm hole through a 3 mm wall on a 0.6 mm
  grid, both faces and sides, the bore wall not scanned. Without a site the solve closes it
  (genus 0, watertight). With a kept site (centre on the face, radius 2.5 mm) the solid is
  watertight, manifold, 1 component, genus 1 (one handle more), the opening 5.22 mm and 5.22 mm
  across (target 5.0), no self-intersections or folds; 2 783 nodes cut, 0 fill points skipped.
* `kept_sites_that_are_unusable_change_nothing`: a site with no normal, no radius or a NaN centre
  is ignored and the solid is the same mesh.
* `free_radius_reads_a_holes_radius_from_its_points`: clicks within 1 mm of the middle read the
  hole's radius (2.5 ± 0.7) with the points on both faces; over solid plate a point spacing;
  far from the sheet nothing.
* `only_the_chosen_holes_are_filled` (holes.rs): 3 holes, only the chosen one is patched, the other
  two keep their perimeters; nothing chosen adds no triangles; an index past the end is ignored.

App tests (headless, synthetic scenes): `fill_holes_closes_only_the_holes_chosen_in_the_view`,
`keeping_every_hole_fills_nothing`, `the_size_limit_is_the_starting_choice_until_a_hole_is_picked`,
`make_solid_keeps_the_places_marked_open` (a 5 mm dark hole through a 3 mm plate: closed without a
mark, 5 mm across and watertight with one, radius estimated 2.5 mm, status "1 place kept open"),
`kept_open_places_survive_save_and_reopen`, `a_project_saved_before_kept_open_places_opens_with_none`.

### Real scans (revo-shell-v1, app path and exact replay)

Test data `tools/testdata/fetch.sh --dest $HOME/testdata`; the app e2e
(`make_solid_of_the_revo_scans_end_to_end`, app defaults, cell 0.4 mm) with
`SCANCRAFT_SOLID_DUMP` writes the exact Make Solid input (`input.ply` 812 695 points,
`markers.csv`), and `examples/solid_ply` replays it (the report of `2026-12-01-solid-holes.md`
shows the replay is exact). Numbers below are from the replay of that one dump, so the two rows
differ only by the kept site.

| run (this branch, commit `0bfd45f`; the mesh code did not change after it) | genus | components | watertight | vertices | triangles | holes / fill pts | free radius at the hole (solid_probe) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| no kept site | **10** | 1 | yes | 1 311 901 | 2 623 838 | 134 / 8 679 | **0.00 mm** (crossings −0.92, −5.36 mm) |
| kept site, radius 2.6 mm | **11** | 1 | yes | 1 312 042 | 2 624 124 | 134 / 8 606 (73 skipped) | **2.50 mm** (axis crossings −4.66, −5.17 mm: through the wall) |

* Kept-site run: manifold, self-intersections 48 → 0, folded edges 115 → 0 (baseline 122 → 0), so
  no defect was added; `keep_open_cut_nodes` 3 000.
* The no-site replay reproduces the baseline of `2026-12-01-solid-holes.md` exactly (1 311 901
  vertices, 2 623 838 triangles, genus 10, 134 holes / 8 679 fill points), and comparing the same
  dump replayed by a `dev` (`e4224aa`) build of `solid_ply` with this branch's build leaves every
  one of the 735 report values equal except the config text (the new `keep_open: []` field) and
  the timings: a build without kept sites is unchanged. The code path is unchanged when
  `keep_open` is empty and the two new report keys are only written when nonzero.
* Site and normal: centre (39.5, 29.7, 521.4) from the solid-holes report; the sheet normal is the
  mean of the points within 3.5 mm, (0.287, 0.739, 0.610). S2 and S3 disagree there by up to about
  40° (two clusters in the point normals, as the solid-holes report says), but the cut goes through
  the wall anyway: the axis crossings are on both sides of the mid-thickness.
* Free radius with the site's radius estimated from the points instead: the merged scans show a gap
  of 1.69 mm radius at that centre (S3 has points 1.7 mm from it), so the automatic radius is
  1.69 mm and `solid_probe` reads 1.50 mm free. The user sets the card's Opening radius (2.6 mm
  here) when the scan's gap is smaller than the hole really is.
* With the automatic radius (1.70 mm, sheet normal (0.287, 0.739, 0.610), the fixed estimator):
  genus 11, 1 component, watertight, manifold, 1 312 126 vertices / 2 624 292 triangles, defects
  49 -> 0 / 119 -> 0, probe 1.50 mm.
* The app e2e with `SCANCRAFT_KEEP_OPEN=39.5,29.7,521.4` passed end to end: watertight,
  1 component, genus 11, 1 312 116 vertices / 2 624 272 triangles, probe 1.50 mm (it ran with the
  2.5 mm normal neighbourhood, before it was widened to 3.5 mm, hence the slightly different
  numbers from the replay above).
* Dev comparison: see the bullet on the no-site replay. Command used for the baseline build:
  `git worktree add /tmp/devbase e4224aa && CARGO_TARGET_DIR=/tmp/target-dev cargo build
  --release -p scancraft-mesh --example solid_ply` in the worktree, then `solid_ply` on the same
  `input.ply` with the same `SCANCRAFT_MESH_MARKERS`.

Tests against the old code: the new tests call APIs that do not exist before this branch
(`fill_indices`, `KeepOpenSite`, `keep_open_site`, `add_keep_open_site`, `HolePreview::chosen`), so
they cannot run on `dev` as they are; the one behaviour they pin that is expressible on `dev` —
"a 5 mm hole through a 3 mm wall whose bore was not scanned is closed without a kept site" — is
asserted inside `a_kept_site_cuts_a_round_opening_through_the_wall` and holds on `dev` (the
solid-holes report measured it). Nothing on the old code paths changes with no site marked, as the
identical `dev` replay of the dump shows.

### Full workspace tests and evaluation

* `cargo test --release --workspace` (`-j3`, commit `893b426` + doc edits): **802 passed, 0 failed,
  22 ignored** over 52 test binaries (app alone: 247 passed, 6 ignored).
* `tools/eval/run.sh --out $HOME/eval/full --full --real` (commit `8205cb4`, dirty flag set: the
  later commits touch only the app's picking, `--auto` steps and docs): 34 synthetic scenes,
  47 plane-cut passes, 43 isolation passes and the real-scan app e2e ran. The failures it lists
  are the known ones of `docs/open-issues.md` §2.5 (marker sites, thin fins, rims and bosses);
  nothing in this change runs on those paths without kept sites. The real-scan solid in the same
  run is the baseline: genus 10, 1 component, manifold, 134 holes, folded edges 122 → 0,
  2 623 838 triangles. No dev evaluation of the synthetic scenes was run (the chain had no
  baseline step).

## Review fixes (run 2, 2026-12-01)

The chain's code reviewer found 7 problems (0 high, 3 medium, 4 low), all in the app wiring of
the kept-open places. Each was checked against the code first; verdicts:

1. **medium, fixed.** Auto Orient / Datums / Scale called `move_project_frame`/`scale_pass`, which
   moved the passes, merged model and mesh but left `solid_keep` where it was and kept the old
   `solid_picking` points. `move_project_frame` now moves every site (centre through the frame
   transform, normal by its rotation) and re-reads the click targets; `scale_pass` clears the
   sites (a scaled pass moves the points under them; the toast says how many) and clears the
   picking. `Snapshot` now holds `solid_keep`, so Undo of either step puts the sites back with the
   old frame/points (before, the sites were never in the history at all).
   Tests: `kept_open_places_move_with_the_project_frame_and_come_back_on_undo`,
   `scaling_a_pass_clears_the_kept_open_places_and_undo_brings_them_back`.
2. **medium, fixed.** `swap_project` swapped `solid_keep` and `tool` but not `solid_picking` (app
   level), so a tab with Make Solid open clicked on the other project's points. The swap drops the
   copy and `start_solid_picking()` reads the new tab's own points when its tool is Make Solid.
   Test: `swapping_tabs_rebuilds_the_make_solid_click_targets` (two tabs, both with Make Solid
   open, back and forth). The same copy is now also dropped whenever the points change
   (`invalidate_results`, Clear Session) and is re-read on the next click in the view when it is
   missing, so cleaning or re-aligning with the card open cannot mark a place on stale points.
3. **medium, fixed.** The status appended " · N place(s) kept open" from the number of sites asked
   for. It now uses `report.keep_open_cut_nodes`: with no band node cut it says " · no place could
   be cut open: the marks are outside the solid". (The count still cannot tell one unusable site
   from another when at least one other site cut; that needs per-site counts from the solver.)
   Test: `a_stale_kept_open_mark_reports_that_it_could_not_cut` (a mark 80 mm off the part).
4. **low, fixed.** A plain click on the Make Solid card's points always added a site; over solid
   surface the measured "free radius" is the point spacing, clamped to 1 mm, so a stray click cut
   a silent 1 mm bore. With no Opening radius set, a click whose free radius is below
   max(2 × point spacing, 1 mm) is now refused with "No hole found here: set an Opening radius to
   mark one"; with a radius set it still marks. The card's slider also snaps a value in (0, 1) mm
   to 1 mm instead of showing 0.4 while the site gets 1.000. Fixing this exposed that
   `scancraft_mesh::solid::free_radius_mm` returned `None` for a click that landed exactly on a
   scanned point (`best > 1e-3` rejected the point itself instead of skipping it); it now skips
   points within 1 µm of the click and reads the next one, with a unit test.
   Tests: `a_click_on_solid_surface_marks_nothing_without_a_radius`,
   `free_radius_skips_the_point_the_click_landed_on`.
5. **low, fixed.** Marking or removing a site did not bump `next_generation`, so a project whose
   only change was the marks looked saved and closing it dropped them without the Save question.
   Both now call `generation()`. Test: `marking_a_kept_open_place_is_an_unsaved_change`.
6. **low, not a problem (refuted).** The message "No hole is marked to fill…" with an empty hole
   list is unreachable through the tool: Fill Holes is blocked with "The mesh has no holes" when
   `analysis.open_edges == 0` (`app.rs`, `tool_blocked`), and `run_tool` returns on any blocked
   tool before the job; `HoleFiller::find_holes` returns no loop only when there are no boundary
   half-edges, which is what `open_edges == 0` means. The job now distinguishes the case anyway
   ("The mesh has no holes") as a cheap guard.
7. **low, fixed.** `keeping_every_hole_fills_nothing` asserted "no toast or empty timeline", which
   passes if either holds; it now compares the timeline length before and after. The dead
   `pts.clear()` and its comment in `free_radius_reads_a_holes_radius_from_its_points` are gone
   (and `mut` on `pts`). The round-trip tests stay; the new tests above cover findings 1–3 and 5.

Re-run after the fixes: `cargo test --release -p scancraft -- kept`, `-- swapping_tabs`,
`-- a_click_on_solid_surface`, `-- scaling_a_pass_clears`; the whole app suite (253 passed, 6
ignored); the mesh library suite (150 passed, 3 ignored); and the real-scan e2e with
`SCANCRAFT_KEEP_OPEN=39.5,29.7,521.4` (passed: watertight, manifold, 1 component, genus 11,
2 624 292 triangles, `keep_open_cut_nodes` 1 290, 68 fill points skipped — the same kept-open
solid as the automatic-radius row of the table above). The report file keeps its
`2026-12-02` name (the job was started late on 2026-12-01) so existing links stay valid.

## How to rerun

```text
cargo test --release -p scancraft-mesh --lib holes
cargo test --release -p scancraft-mesh --lib kept_site
cargo test --release -p scancraft -- hole
cargo test --release -p scancraft -- make_solid_keeps_the_places
```

Real scans:

```text
bash tools/testdata/fetch.sh --dest $HOME/testdata
SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt SCANCRAFT_SOLID_OUT=$HOME/eval/e2e \
  SCANCRAFT_SOLID_DUMP=$HOME/eval/dump SCANCRAFT_KEEP_OPEN=39.5,29.7,521.4 \
  cargo test --release -p scancraft make_solid_of_the_revo_scans_end_to_end -- --ignored --nocapture
```

`SCANCRAFT_KEEP_OPEN` (new, optional) takes `x,y,z[,radius]` (several with `;`) in the e2e frame;
`solid_ply` takes the same as `KEEP_OPEN`.

## Open problems

* The Fill Holes "brush" is a click-to-toggle selection (outline or row), not a painted mask.
  Holes are not labelled in the view beyond the size of the 24 largest; the card lists all.
* Make Solid's cut is symmetric along the site's normal (wall + 1.5 mm each way); a neighbouring
  wall within that reach and the opening's radius would be cut too. Not seen on the test scenes.
* The radius estimated from the points is the *visible* gap in the merged scans: at the bracket
  hole S3 has points 1.7 mm from the centre, so the estimate is 1.7 mm although the screw hole is
  ~2.6 mm. The card's Opening radius overrides it.
* Kept sites live in the project frame. Auto Orient / Datums move them with the frame, Scale
  from Lengths on a pass clears them (Undo restores), but cleaning or re-aligning a single pass
  afterwards still leaves the sites where they were; a site that no longer meets the solid is
  refused loudly by the status line (finding 3 above), not silently "kept open".
* Not opened in a window (no display in the sandbox): the card layout, the rings and the hole
  outlines are checked only by the app's headless tests and by compiling the viewport code.

## Changes in this branch

Seven commits on `agent/j-20261201-202350-71ca` over `dev` `e4224aa`:

* `62bde9d` mesh: `HoleFiller::fill_indices` / `fill_where`; `solid::KeepOpenSite`,
  `SolidConfig::keep_open`, `cut_keep_open`, the hole-fill skip, report fields; tests.
* `33037e0` app: Fill Holes hole picker (selection state, card list, buttons, viewport outlines
  and click, `fill_indices` on Apply); tests.
* `dee02d3` app: Make Solid keep-open tool (picking, rings, card list, save/load, tab swap);
  tests.
* `8205cb4` `solid_ply` `KEEP_OPEN` and the e2e `SCANCRAFT_KEEP_OPEN`, `solid::keep_open_site`;
  wording entries; this report's skeleton.
* `0bfd45f` hole size labels in the view, `--auto` steps, the estimate's normal fallback,
  measurements and open problems in this report.
* `893b426` the picker falls back to the working cloud when no pass is placed.
* `48eda30` this report's workspace and evaluation results.

Run 2 (review fixes) adds one fix commit on top, `dd0673b` "app/mesh: keep kept-open places in
step with the project (review fixes)", plus documentation commits that record the verdicts and
results. The fixes and verdicts are in "Review fixes" above.

Not touched: `AGENTS.md`, `docs/HANDOFF.md`, `docs/open-issues.md`,
`docs/architecture/clean-step.md`; the Save dialog, the top bar / AI files, the Connect stage, the
driver crates and Reconstruct.
