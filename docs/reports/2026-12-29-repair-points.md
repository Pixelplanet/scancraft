# Repair marked points by hand: Flatten, Smooth, Fill Gap, and three Select Points faults (2026-12-29)

Status: done (branch `agent/j-20261229-223939-fded`).

The owner: *"when cleanup or meshing does not work I want tools to fix the points myself"*
(`docs/open-issues.md` §4.14 item 4). Select Points (`docs/reports/2026-12-28-select-points.md`)
marks points by hand and can only delete them. This adds three repair actions to the same tool —
**Flatten** (onto a fitted plane or cylinder), **Smooth** (noise out along the normals) and
**Fill Gap** (points inside the marks, continuing the surroundings) — each a preview first, then
Apply as one undo step, and fixes three small faults of the tool.

## Checklist

- [x] 1. Flatten: the marked points move onto a surface fitted to them, plane or cylinder (the
  user picks; Auto may suggest). `scancraft-align/src/fit.rs` fits are reused. A fit that does
  not hold is refused with a plain sentence with numbers in it.
- [x] 2. Smooth: the noise comes out of the marked points along their normals, one strength
  setting. A flat, round or curved patch must not shrink, bulge or get a step at the edge of the
  marked area; real edges and steps inside the area stay.
- [x] 3. Fill Gap: the user marks the points around a gap (or across it); the gap inside is
  filled with points that continue the surroundings, at their spacing, with normals and colour.
  Never outside the marked area, never across two separate layers. Filled points are remembered
  as filled (saved with the pass, survives save, open and undo), shown in their own colour while
  the tool is open, and do not count for alignment quality.
- [x] 4. Each action is a preview first (what moves how far, how many points come), then Apply as
  ONE undo step. Points that are not marked stay bit for bit the same. Works on clouds without
  normals too (estimated). 5 million points stay usable: preview under one second for 200 000
  marked points in release.
- [x] 5. Three small faults: the brush size is kept for the session; "Rectangle" is not cut off
  in the row of four buttons at the normal card width; after Apply the tool stays open with an
  empty selection.
- [x] 6. Every new command also as an `--auto` step, and screenshots of the card in all states
  with the simulator project, looked at.
- [x] 7. Measured on synthetic patches with known truth (plane, cylinder r = 20 mm, a gentle
  double curve; noise 0.05 and 0.15 mm; a 0.5 mm step inside; a 6 mm and a 15 mm gap): distance
  to the truth before and after, inside and at the border of the area. Table below.
- [x] Final checks: all tests of the crates touched, all app tests
  (`cargo test --release -p scancraft -- --skip discovery`), `cargo check --target
  x86_64-pc-windows-gnu -p scancraft --tests`; AGENTS.md session line; open-issues §4.14 up to
  date; everything committed and pushed.

## Measurements

Synthetic patches with known truth, 0.3 mm pitch, white noise along the normal, marks a square
in the middle of the patch (so unmarked points surround the marked area). `repair_table`
(`cargo test --release -j 4 -p scancraft-align repair_table -- --ignored --nocapture`) prints
this table; RMS / worst are distances to the truth surface in mm, "inside" and "border" are the
after-RMS of the marked points deeper than 2 mm inside the marked area's edge and in its outer
2 mm.

| case | before RMS | after RMS | before worst | after worst | inside after RMS | border after RMS |
| --- | --- | --- | --- | --- | --- | --- |
| flatten plane noise 0.05 | 0.050 | 0.001 | 0.174 | 0.002 | 0.001 | 0.001 |
| smooth plane noise 0.05 | 0.050 | 0.017 | 0.174 | 0.059 | 0.017 | 0.016 |
| flatten cylinder r 20 noise 0.05 | 0.050 | 0.001 | 0.226 | 0.002 | 0.001 | 0.001 |
| smooth cylinder r 20 noise 0.05 | 0.050 | 0.016 | 0.226 | 0.065 | 0.016 | 0.016 |
| smooth double curve noise 0.05 | 0.050 | 0.016 | 0.160 | 0.060 | 0.017 | 0.016 |
| smooth 0.5 mm step noise 0.05 | 0.050 | 0.033 | 0.178 | 0.228 | 0.036 | 0.027 |
| fill gap 6 mm noise 0.05 (299 points) | - | 0.005 | - | 0.006 | mean 0.005 | - |
| fill gap 15 mm noise 0.05 (1845 points) | - | 0.002 | - | 0.003 | mean 0.002 | - |
| flatten plane noise 0.15 | 0.151 | 0.003 | 0.521 | 0.007 | 0.002 | 0.004 |
| smooth plane noise 0.15 | 0.151 | 0.046 | 0.521 | 0.161 | 0.047 | 0.044 |
| flatten cylinder r 20 noise 0.15 | 0.150 | 0.003 | 0.677 | 0.006 | 0.002 | 0.003 |
| smooth cylinder r 20 noise 0.15 | 0.150 | 0.044 | 0.677 | 0.168 | 0.045 | 0.043 |
| smooth double curve noise 0.15 | 0.151 | 0.044 | 0.480 | 0.151 | 0.045 | 0.043 |
| smooth 0.5 mm step noise 0.15 | 0.151 | 0.055 | 0.535 | 0.301 | 0.058 | 0.049 |
| fill gap 6 mm noise 0.15 (242 points) | - | 0.016 | - | 0.019 | mean 0.015 | - |
| fill gap 15 mm noise 0.15 (1499 points) | - | 0.005 | - | 0.007 | mean 0.005 | - |

Notes:

- Flatten moves the marks exactly onto the fitted surface (RMS to the truth = the fit's own
  error, ~0.001-0.003 mm on these patches).
- Smooth cuts the noise to about a third (0.05 → 0.017, 0.15 → 0.046) with the border the same
  as the inside (no step at the edge of the marked area) and no shrink on the cylinder (the
  signed radius error stays under 0.01 mm, pinned by `smooth_does_not_shrink_a_cylinder`).
- The step row's truth is the two-level surface (0 / +0.5 mm); the step height itself is pinned
  by `smooth_keeps_a_step_inside_the_area`: at least 0.47 mm of the 0.5 mm stays at 0.05 mm
  noise, at least 0.35 mm at 0.15 mm noise, measured clear of the smoothing radius around the
  step (within ~r of the edge a neighbourhood spans both sides and the edge rounds off — the
  planner's correction, confirmed).
- Fill: the new points sit on the truth within 0.02 mm RMS (target 0.05) and 0.02 mm worst
  (target 0.1), at the surroundings' spacing (nearest-neighbour median 0.15-0.45 mm against the
  0.3 mm pitch, pinned), nothing outside the marks, and on the cylinder r 20 within 0.1 mm RMS
  (`fill_continues_a_cylinder_gap`).

## Design

The maths lives in the new egui-free `crates/scancraft-align/src/repair.rs` (`flatten`, `smooth`,
`fill`, plus `fit.rs`'s new `plane_of` / `cylinder_of` robust fits over a whole marked set). The
app wires it through the existing Clean proposal path (`removal.rs` `Spec::Select` → `decide` →
`JobResult::Cleaned`), so the preview, the one undo step and the save flow are the tool's own.

- **Select Points gains an action row**: Delete / Flatten / Smooth / Fill Gap, then the action's
  setting (Flatten: Auto / Plane / Cylinder; Smooth: Strength 1-6, default 3; Fill: Widest gap
  1-30 mm, default 20). "What goes" (marked / everything else) shows for Delete only.
- **Outcome::Repair** carries the repaired cloud (original points in their order, moved ones at
  their new places, filled points appended), the moved list with distances, the added count and
  the median / largest move. `changes()` and `result()` read it (a length comparison cannot see
  a move). A repair that does not hold returns its sentence from `decide`, which refuses the
  whole proposal: the card's count line shows the sentence (`proposal_failed`) and Apply is
  blocked with "The preview was refused: see the message in the card".
- **Preview colours**: deleted points red (the existing removal mark, through the shader in every
  shading mode), every marked point in the move colour at a floor of 0.30 (so the marked area
  stays visible even where nothing moves far), movers shading up by distance (full orange at
  0.5 mm; the floor and the distance tint compose to 0.30 + 0.70 x k), filled points teal
  (`confidence == 0.0`) in every Select preview, Delete included. A part that paints into the
  colour bytes carries `shows_colours`; while such a Select preview is shown `display_shading`
  returns `Vertex` (the lit shading ignores vertex colours), so the tints are visible without
  switching the view by hand. A plain Delete preview (no filled points) keeps the user's shading.
- **Filled flag**: a filled point carries `confidence == 0.0` exactly. `project.rs::write_cleaned`
  writes 0 observations for it (the old clamp to ≥1 would lose the flag); `read_cleaned` needs no
  change. `app_project.rs::pass_input` computes the isolation mask on ALL points, applies it, and
  drops the filled points after (the mask's labels index the full cloud), so filled points do not
  count for alignment quality. `surfels()` (Merge) is unchanged.
- **Clouds without normals**: `removal.rs::repair_normals` judges the whole cloud with the orient
  tools' own test (`app_orient::with_real_normals`): real normals are read as they are; when they
  are placeholders, normals are estimated near the marks only (marks' box + 30 mm) and filled
  points store the `[0, 0, 1]` placeholder like their neighbours, so the helper keeps recognising
  the cloud. Moved points keep their stored normals untouched.
- **Flatten**: robust plane / cylinder fits over at most 5 000 evenly picked marks (3 rounds
  dropping beyond 3σ). Auto picks the cylinder when its RMS is clearly smaller (0.975x). Refused
  when under 80 % of the marks lie on the surface or they bend over 0.15 mm off it (shape error:
  per 1.5 mm cell the squared mean residual minus variance/n, noise removed). Marks over 2 mm off
  stay and are counted as left.
- **Smooth**: per marked point one neighbour gather within r = max((3 + strength) x pitch, 5σ);
  the frame normal is the neighbours' average over those facing as the point does; a height
  quadric fits all neighbours facing the same way (weight (1 - d²/r²)², robust in height at
  4σ / 2.8σ / 2σ with σ capped at 2.5x the noise estimate so a step inside the radius cannot
  inflate σ and hide itself); the point moves to the quadric's height at its own place. Points
  with under 12 neighbours or a move over 6σ stay. Pitch = median sqrt(π/12) x 12th-neighbour
  distance; σ = 1.4826 x MAD of sampled quadric residuals. A flat cell grid (counting sort) and
  rayon keep 200 k marked points under a second.
- **Fill Gap**: the frame is the marks' mean normal (marks facing over 60° away or backwards are
  refused). Gap cells are empty raster cells (cell = pitch) inside the marks' box with marks on
  both sides on ≥3 of 8 lines through the cell, the two sides within Widest gap — so nothing
  outside the marks fills. Per connected gap: the marks within 5 mm fit a robust height polynomial
  (quadric; cubic when the band is ≥3 mm and clearly better, with an anti-oscillation guard);
  refused when the marks bend over 0.15 mm off the fit or lie on two layers (pieces close in 2D at
  a consistent height offset). New points every pitch/4, nearest the rim first, accepted at
  0.8 x pitch from every existing and accepted point (the surroundings' density), at most
  200 000, with the surface normal, the colour of the 4 nearest marks, and confidence 0.0.

### Deviations from the plan (and why)

- **A refusal refuses the whole proposal**, not one part: the plan had a per-part refusal string.
  One sentence for the whole action is simpler and honest — the user marked one area across the
  shown targets; if the fit does not hold there, nothing moves. The card shows the sentence and
  Apply is blocked.
- **Fill's layer check** compares pieces close in 2D (≤2 pitches) at a consistent height offset
  (|median Δh| > 0.5 mm and > 3x MAD) instead of the plan's plain-quadric E thresholds; the E
  check stays at 0.15 mm flat.
- **Fill's polynomial** is a quadric, with a cubic only when the marked band is ≥3 mm wide, the
  cubic's RMS is under 0.8x the quadric's, and its heights over the gap cells stay within
  max(1 mm, 4x RMS) of the quadric's (anti-oscillation). No quartic.
- **Smooth averages the frame normal once** per marked point (the plan had two rounds over all
  near points); the facing test reads the raw normals. Cost, not quality, decided this.
- **The 0.5 mm step** keeps ≥0.47 mm at 0.05 mm noise and ≥0.35 mm at 0.15 mm, measured clear of
  the smoothing radius around the step (the planner's correction; within ~r of the edge a
  neighbourhood spans both sides and the edge rounds off).
- **Preview colours** are set directly on the GPU points' colour bytes, so they show in the
  colour view mode (the removal red shows in every mode through the shader's mark).

## Speed (release, 4 cores, otherwise idle machine)

`select_repair_speed` (ignored app test, `cargo test --release -j 4 -p scancraft
select_repair_speed -- --ignored --nocapture --skip discovery`) marks 200 226 points and times
the whole app preview (`removal::compute`, normals and GPU layer included) beside the library
maths alone:

| cloud | marked | Delete | Flatten | Smooth | Fill Gap |
| --- | --- | --- | --- | --- | --- |
| 990 990 points | 200 226 | 26 ms | 79 ms | 502 ms | 303 ms |
| 4 961 726 points | 200 226 | 215 ms | 609 ms | 907 ms | 567 ms |

Library alone on the 5 M cloud: flatten 116 ms, smooth 574 ms, fill 503 ms. Every repair action
previews 200 k marked points in under one second on 5 M points, as the brief asks. Known limit:
on a cloud whose normals are all placeholders (`[0,0,1]`, old projects and imports) Smooth
first estimates normals near the marks and took 3.9 s at 1 M points; new saves carry real
normals, so this hits old data only.

## Checks (each fix proven by switching it off)

- M1 `write_cleaned` without the filled-flag write -> `select_fill_survives_save_and_open` fails
  (0 filled points after a reopen instead of 164).
- M2 `pass_input` without dropping filled points -> `select_fill_adds_points...` fails (40 224
  points reach alignment, the filled ones included).
- M3 the repair arm replaced by Delete -> all five repair app tests fail.
- M4 Smooth's sigma cap removed -> `smooth_keeps_a_step_inside_the_area` still passes: the cap
  only affects step-adjacent points the test measures clear of by design. Unpinned guard,
  documented here.
- M5 Fill's two-layer refusal off -> `fill_refuses_marks_on_two_layers` fails.
- M6 Fill's both-sides gap-cell guard off -> the old ring test still passed (a test gap); the new
  `fill_never_fills_outside_the_marks` fails without the guard and passes with it (commit
  `db61c2fd`).
- M7 the mark-tint floor removed -> `select_repair_preview_paints_the_marks_and_keeps_the_rest`
  fails (marked points keep their own colour).
- M8 the too-few-marks soft skip reverted -> `select_repair_leaves_a_shown_pass_with_too_few_marks_as_it_is`
  fails (no proposal at all: the stray marks on the pass behind hard-refuse it).
- M9 the `display_shading` vertex-colour force removed -> the same test fails at its shading
  assertion (left `Lit`, right `Vertex`).
- M10 `Part::shows_colours` forced false at the construction -> `select_repair_delete_preview_shows_filled_points_teal`
  fails (its flag and shading assertions) and the repair test's shading assertion fails with it.

## Fixes the screenshots exposed (found by looking at the app, not by reading code)

- **A shown pass with too few marks left the whole preview refused.** Front-only marking hits
  one pass; a pass behind it keeps a few stray marks, and its part hard-refused the proposal
  ("at least 60 points; 2 marked"), so nothing previewed at all. Now a target below the
  action's minimum (flatten 30, smooth 12, fill 60) is left as it is — the card lists it under
  "Left as it is" — and the marked pass previews normally (`decide` returns the soft skip
  instead of running the library). Test: `select_repair_leaves_a_shown_pass_with_too_few_marks_
  as_it_is`.
- **The repair preview's colours were invisible in the default view.** The default point
  shading (`Lit`) ignores vertex colours — the Delete red shows in every mode because it goes
  through the shader's removal-mark pass, but the orange/teal tints live in the points' colour
  bytes. A Select part that paints colours now carries `shows_colours`, and `display_shading`
  returns `Vertex` while such a preview is shown — repair previews and Delete previews on a pass
  with filled points alike (a Delete preview without filled points keeps the user's shading).
  Tests: the shading assertions in `select_repair_leaves_a_shown_pass_with_too_few_marks_as_it_is`
  and `select_repair_delete_preview_shows_filled_points_teal`.
- Known limit, stated plainly: a REFUSED repair shows its sentence in the card and the status
  bar but paints no marks (no layer is produced); the marks appear as soon as a preview holds.
  And with a repair action and no marks (right after Apply) every target is below the action's
  minimum, so no preview is up and filled points render as ordinary points until the next mark —
  with the Delete action they show teal while the tool sits idle. Making filled points teal
  whenever the tool is open, preview or not, is an open point (open-issues §4.14).

## Screenshots (all looked at; the committed ones in `docs/design/repair-points/`)

Taken in one `--auto` run on the simulator demo project (`--demo-project`, its fake RGB keyframes
stripped in a scratch copy so the vertex shading shows the points' own grey instead of the demo's
orange ellipse), Xvfb + llvmpipe, 1600x1000 unless noted. The card in its states:

- `S01_flatten_auto.png` — Flatten with **Auto**: the marked disc orange on the grey model,
  "Moves 424 points, median 0.01, largest 0.09 mm", the pass behind listed under "Left as it is
  (too few marks to flatten)".
- `S04_smooth.png` — **Smooth** with Strength 4: "Moves 425 points, median 0.01, largest 0.07 mm".
- `S05_fill_refusal.png` — **Fill Gap** on marks that span two faces: "The marked points face
  different ways: mark one gap at a time." in the card and the status bar.
- `S06_delete.png` — **Delete**: the red band through the shader's mark pass, "Deletes 5,087 of
  90,014 points" with per-pass counts; the lit shading is kept (this cloud has no filled points).
- `S07_brush_kept.png` — after closing and reopening the tool: Brush mode, **Size 40 px kept for
  the session**, the marks dropped.
- `S08_dome_refusal.png` — Flatten (Plane) on the dome: "The marked points are not flat: they bend
  3.01 mm off the best plane. Mark a smaller area or choose Cylinder."
- `S09_after_apply.png` — after Apply: the tool **stays open**, "Marked 0 points", the status bar
  names the move ("Pass 1: moved 424 points, median 0.01, largest 0.09 mm").
- `S10_fill_preview.png` — Fill Gap round a hole deleted first: the ring marks orange, the 375 new
  points **teal** inside, "Fills with 375 new points".
- `S11_fill_applied.png` — after the fill's Apply, with Delete and no marks: the filled disc still
  teal while the tool sits idle, "Deletes 0 of 90,023 points" (the pass grew by the 375 points).
- `S12_narrow.png` — 1100x700 window: "Rectangle" and all four action names fully visible in their
  rows.

Also taken and looked at, not committed to keep the folder small: `S02_flatten_plane.png` and
`S03_flatten_cylinder.png` (the Plane / Cylinder rows, both previewing on the flat spot).

## Verification (final, on the committed tree `e7c95fba`)

- `cargo test --release -j 4 -p scancraft-align -p scancraft-ui -- --skip discovery`: 235 passed,
  0 failed, 31 ignored (exit 0; the ignored are the real-data and live-scanner tests).
- `cargo test --release -j 4 -p scancraft -- --skip discovery` (full app suite, 1364 tests):
  1320 passed, 1 failed, 43 ignored. The one failure,
  `only_object_tests::a_panic_in_not_the_object_mode_takes_the_click_mode_back_and_the_picture_chooses_again`,
  is an AI Object test untouched by this change; re-run alone it passes (1 passed, exit 0) — a load
  flake under the 4-thread suite. All Select Points and repair tests pass.
- `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: exit 0.
- Mutation proofs M1–M10 above; each new test seen failing with its fix reverted.
- Ignored measurements: `repair_table` (scancraft-align) and `select_repair_speed` (app) — the
  numbers in the Measurements and Speed sections above.
- Screenshots: one `--auto` run, all 12 looked at (section above).

## After the review (2026-12-30)

The independent review of this work found 6 problems (1 high, 2 medium, 3 low; its branch
`agent/j-20261229-223940-17a6`). All six held in the code. Each is fixed with a regression test
seen failing on the previous code (fix reverted, test run, fix restored): the library tests in
`82053da4`, the app test in `592e997e`.

1. **High — a surface behind the gap blocked the fill.** Held: a raster cell counted as
   occupied when *any* near point projected near it, with no height, facing or layer check, so
   a back face, a table under the part or an opposite wall refused the fill or cut it short —
   and the message's advice ("widen Widest gap") made it worse by searching deeper. Fixed:
   occupancy now reads a reference surface — one robust quadric fitted over all the marks; a
   near point occupies its cell only within `tol_h` (0.75-2 mm, from the fit's RMS) of that
   surface, and the exact distance check runs only against on-surface points. A face behind the
   gap sits off the reference surface and no longer blocks anything. Test:
   `fill_ignores_the_surface_behind_the_gap` (plate with a back face 1.5/3 mm behind, gaps
   6/15 mm, even and jittered points: every case refused or half-filled before; now fills
   inside the gap on the front face, |z| < 0.2 mm).

2. **Medium — minutes-long previews on uneven points, points added where there is no gap.**
   Held: the same root cause — on unevenly spaced points many cells inside intact surface hold
   no projecting point and read as "gap", joining into huge components; the per-component loops
   (cells x neighbourhood, piece pairs, marks x cells) then took minutes (the reviewer measured
   234 s for 197 k marks) and added points all over the marked area. Fixed by the same occupancy
   change: intact surface blocks its cells, so no false components exist. (The proposal job
   still has no cancel of its own; with the false components gone there is no minutes-long job
   left to cancel.) Test: `fill_on_uneven_points_stays_in_the_gap_and_is_fast` (jittered 0.3 mm
   grid, 10 mm round hole: every filled point inside the real gap and within 0.15 mm of the
   surface, under 10 s).

3. **Medium — two layers bridged with a ramp.** Held: the layer check compared only pieces that
   overlap in the picture, and the cubic fitted an S-shaped ramp between two levels that passed
   the 0.15 mm shape check. Fixed: (a) for every gap cell the height difference of the marks on
   each qualifying line is collected in two orientations (the line's canonical direction, and
   away from the frame's origin); a component whose sides differ by a consistent median over
   0.3 mm (at least 80 % of the clear samples sharing its sign) is refused — "The marked points
   lie on two levels X mm apart: mark one level's gap at a time."; (b) the shape error is
   computed against the quadric first, and the cubic is accepted only when clearly better and
   within 0.5 + 2 rms of the quadric over the gap cells (was 1.0 + 4 rms), so a ramp can no
   longer rescue a step. Tests: `fill_refuses_a_step_across_the_gap` (slots of 6/10 mm with
   0.5-5 mm steps and round boss-in-plate annuli of 6/10 mm with 2-5 mm steps: every case
   bridged before, all refused with numbers now).

4. **Low — "Two faces are marked" on clouds without normals.** Held: the estimated normals
   carry mixed signs on open wavy or saddle-shaped sheets and the fill trusted the signs.
   Fixed: with `real_normals == false` the frame comes from the marked points — the smallest
   eigenvector of their covariance, oriented by the mean normal — and the sign checks are
   skipped; the height checks still refuse a genuinely two-faced marking. Tests:
   `fill_works_with_estimated_normals_of_mixed_sign` (saddle with the sign flipped on one half:
   refused before, fills on the truth now) and `fill_still_refuses_two_faces_without_real_normals`
   (front and back rings marked together, all normals the same way: still refused, "two layers" /
   "two levels").

5. **Low — open air beside an inner corner filled.** Held: 3 of 8 lines was enough, and the
   empty quadrant beside an inner corner has exactly 3 qualifying axes. Fixed: 4 of 8 lines.
   Test: `fill_leaves_the_air_beside_an_inner_corner_empty` (L-shaped plate, the surface round
   the corner marked up to 14 mm along both edges, nothing missing: points in the empty quadrant
   before, none now).

6. **Low — filled points lose their teal right after Apply.** Held: Apply clears the marks, so
   no preview is computed and the new points drew in their own colours while the tool sat on
   Fill Gap with an empty selection. Fixed: the tool keeps a per-target teal layer
   (`SelectState::teal`, rebuilt only when a target's generation or point count changes) that
   paints the filled points (confidence 0) teal; the viewport draws it as a fallback beside the
   proposal layer, for passes and the merged model alike, and `display_shading` takes the vertex
   shading while it shows (the teal lives in the colour bytes). Test:
   `select_fill_keeps_the_filled_points_teal_after_apply` — seen failing without the fix
   ("filled point N is not teal after Apply"), passing with it; after Apply, tool open, no
   marks: the drawn layer shows every filled point teal and the original points bit for bit
   their own colours, the shading is Vertex; closing the tool returns the pass's own layer and
   the user's shading.

**Known limits, kept and stated here so the next review does not re-find them:**

- A step under about 0.3 mm (the scan noise) across the gap can still be bridged — it is
  indistinguishable from curvature.
- A slot gap wider than about 10 mm at the default Widest gap (20 mm) can still answer "No gap
  inside the marks": only 2-3 of the 8 lines find marks on both sides within the widest.
  Pre-existing line-rule limit, unchanged by this round.
- A wall thinner than the height tolerance (0.75-2 mm) directly behind the gap can still block
  cells: it lies within `tol_h` of the reference surface.
- The two-levels check needs at least 2 mark pieces; a single connected ring of marks around a
  round gap is one piece and is judged by the shape check alone.
- The reviewer's real-scan numbers (`revo-shell-v1` S1) and his exact app scenario (3 mm plate,
  6 mm front gap) were not re-run; the library probes above cover the same mechanisms, and the
  app reads the same `fill` through `removal::decide`.

**Verification (this round):**

- `cargo test --release -p scancraft-align --lib repair::`: 19 passed, 0 failed, 2 ignored; all
  six new regression tests seen failing on the pre-fix code with the review's symptoms.
- App test `select_fill_keeps_the_filled_points_teal_after_apply`: failed without the fix
  ("filled point 40224 is not teal after Apply", exit 101), passed with it (exit 0).
- `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: exit 0.
- Ignored speed test `repair::speed_tests::repair_speed` (release, this machine): fill on the
  1 M-point plane (198 k marked) 192 ms, on the 5 M-point plane 302 ms — the regular-grid speed
  claim holds with the new occupancy rule.
- Full suite `cargo test --release -j4 --no-fail-fast -p scancraft-align -p scancraft-io -p scancraft -- --skip discovery`:
  exit 0, 1696 passed, 0 failed (app 1322 passed / 43 ignored, scancraft-align 142 + 24 + 16 +
  11 + 19 + 2 + 1 passed, scancraft-io 155 passed; the ignored are the real-data, live-scanner
  and speed tests).
- Not tried on a real scanner or in a real window; simulator and synthetic scenes only.

## After the second review (2026-12-30, run 5)

The second review re-checked `82053da4`..`34a06626` and found 4 points (2 medium, 2 low).
All four held and are fixed in `crates/scancraft-align/src/repair.rs` (`fill`), each with a
regression test in `repair::tests`.

**1 (medium) One global quadric for occupancy: false gap cells on curved marks, minutes-long
runtimes.** Replaced by a local reference field: nodes on a grid over the marks, each a robust
quadric over the marks around it (adaptive radius, tolerance `clamp(3*rms, 0.75, 2.0) mm`,
built in parallel); a cell is occupied when its points lie on their nearest node's surface.
Per-component work hoisted out of the component loop (piece-linking grid, seen-stamps, line
hits bucketed per component) and the band scan windowed per mark instead of O(marks x cells).
Measured (release, probe scenes): intact sphere caps R 40-120 and waves (ring or disc marks,
no gap) now answer "No gap inside the marks" in 0.19-0.69 s with 0 points added; the review
measured 3.2-56 s and 441-2708 spurious points on his scenes. Honest limit: my synthetic
intact-curved scenes do not reproduce his spurious fill on the pre-fix code (it refuses them
too), so the fail-on-old proof for this point is his measurement, not my test; the new test
`fill_adds_nothing_on_an_intact_curved_surface` pins the behavior (nothing added, < 10 s).

**2 (medium) The raw-height two-levels check false-refused smooth curved parts with unequal
mark bands.** Cross-piece lines now compare each side's own robust quadric extrapolated to the
gap cell's centre (the frame tilt and curvature cancel because each fit carries its trend);
same-piece lines keep the raw fallback. Measured: 28 smooth scenes (cylinders R 15-40, domes
R 20-40, 6 mm slots and round gaps with a 1 mm ring break, band pairs 3-8 mm unequal) all fill
in 0.03-0.09 s; the new test `fill_continues_a_curved_slot_with_uneven_mark_bands` fails on
the pre-fix code with his symptom ("two levels 1.0 mm apart" on a smooth R 20 slot).

**3 (low) Rotated inner corners still filled air.** Gap cells now need 5 of the 8 fixed
directions (was 4) and components under 4 cells are dropped. Measured: rotations 0-45 deg in
1 deg steps, mark radii 10/14/18 mm and a tilted plate (n = (0.3, 0.4, 0.866)) all refuse;
the pre-fix code filled 44-63 points into the open quadrant at rotations 5-35 deg, and the new
test `fill_leaves_the_air_beside_a_rotated_inner_corner_empty` fails there ("a point filled in
the empty quadrant", rot 5 deg). Side effect, stated: at the default widest 20 mm a 15 mm slot
is refused (14 mm fills).

**4 (low) Asymmetric connected steps bridged with a ramp.** Two checks now answer it:
- a dropped-minority check after the shape check: a coherent minority (>= 8 marks, >= 80 %
  same sign) sitting off a tight fit by more than `max(0.6, 6*rms)` mm is a second level;
- for one connected piece of marks (a ring), the lines crossing the gap are judged by their
  raw cell-median height difference corrected by the trend of the marks away from the rim
  (an outer robust quadric): tilt and curvature move both ends of a line together and cancel,
  a step leaves them apart by about the step, whatever the fit made of it.
Measured: 8 scenes x 8 noise seeds (step 2/3 mm, high band 1/1.5 mm, low band 8/10 mm, pitch
1/0.6 mm) — all 64 refuse; the 2 mm step with a 1 mm high band reports "two levels 1.9-2.0 mm
apart" (the true step). The pre-fix code bridged them (18 points, no refusal; the review
measured 308-340 ramping points), and the new test
`fill_refuses_an_asymmetric_step_in_one_connected_ring` fails there. An intermediate
rim-exclusion-stability check (refit without the rim marks, compare predictions) was measured
and rejected: the robust fit absorbs the step into a compromise ramp and the margin was a
coin flip (p75 0.49-0.52 mm against a 0.50 mm bar across seeds).

**Verification (this round):**

- `cargo test --release -p scancraft-align --lib`: 146 passed, 0 failed, 2 ignored (138 s).
- The 4 new tests: 3 seen failing on the pre-fix code `34a06626` with the review's symptoms
  (false refusal, air fill, step bridge); the intact-surface test passes on both (see point 1).
- App tests touching the tool: `cargo test --release -p scancraft --bin scancraft -- select
  fill repair removal`: 54 passed, 0 failed, 2 ignored.
- Standalone probe (`/tmp/probe`, zero repo edits): 28 smooth curved scenes fill, ~90 intact /
  corner / step scenes refuse, 0 bridging anywhere; F4 seed sweep 64/64 refused.
- Not run this round: the full app suite (1322 tests; the previous round's full run was green
  on `34a06626`), a Windows build, a real window, a real scanner, and the review's
  `revo-shell-v1` real-scan scenes (test data not fetched in this sandbox).

**Known limits (unchanged or new):** steps under ~0.3 mm (the scan noise) may still bridge; a
wall thinner than the height tolerance (0.75-2 mm) behind the gap can still block cells; the
one-piece ring check needs >= 24 marks away from the rim and an outer fit RMS <= 0.5 mm, else
it is skipped and the shape check alone judges; components under 4 cells are not filled; a
15 mm slot at the default widest 20 mm is refused.

### Run 5 follow-up (2026-12-30, later the same day): the real scans, and an idea measured and reverted

This addendum supersedes the "test data not fetched in this sandbox" line above: `revo-shell-v1`
was fetched (`tools/testdata/fetch.sh`) and the probe (`/tmp/probe`, zero repo edits) ran the
review's real-scan scenes on `S1 fused` (622 043 pts) and `S2 fused` (262 034 pts) — 5 mark
centres per cloud (centroid-nearest point + ±30 mm x/y), three mark shapes each: an intact disc
r 65 mm (3D distance), a 6 mm slot with 3/7 mm bands, a round gap d 6 mm with a 4 mm ring band.
Old = `34a06626` (probe binary kept), new = `506bfd87`.

**Finding 1 on real data (performance and duplicates).** S1 fused intact discs, old -> new:

| centre | old added / within 0.6 mm / time | new added / within 0.6 mm / time |
| --- | --- | --- |
| c0 | 2708 / 812 (30 %) / 51.9 s | 2050 / 200 (10 %) / 0.85 s |
| c1 | 3978 / 1733 (44 %) / 136.9 s | 2240 / 253 (11 %) / 0.77 s |
| c2 | 2500 / 584 (23 %) / 32.4 s | 2188 / 193 (9 %) / 0.74 s |
| c3 | 2607 / 548 (21 %) / 34.7 s | 2264 / 205 (9 %) / 0.78 s |
| c4 | 4431 / 1261 (28 %) / 69.8 s | 3257 / 333 (10 %) / 1.03 s |

33-178x faster, and the share of added points that duplicate existing surface (within 0.6 mm)
falls from 21-44 % to 9-11 %. The review measured 56 s and > 155 s on his S1 spots; the same
spots now answer in about a second.

**Finding 2 on real data (false refusals).** S2 fused 6 mm slots: old refused all 5 centres
(two faces / faces different ways / bend 0.20-0.38 mm / two levels 0.5 mm); new fills c1 and c4
cleanly (734 and 763 points, under 1 % within 0.6 mm of existing points — the points land in the
slot, not on the surface) and still refuses c0/c2 (genuinely two faces) and c3 (two levels
1.3 mm). Round-gap rings are byte-identical old vs new (10/10 fill both). S1 fused slots refuse
on both codes (the reason moves from "two levels" to the shape check's "bend").

**Open questions (not counted as fixed, not hidden):**

- S2 fused intact discs: new refuses 4 of 5 crude r 65 spots as "two levels 0.9-2.0 mm apart"
  (old refused 3 of 5 at 0.5-2.6 mm and filled c4 with 22 % duplicates). A double-layer probe
  found 0 % of marks with same-facing along-normal neighbours at 0.8-2.5 mm, so this is not two
  parallel faces; whether these crude centroid spots genuinely span two levels of the formed
  shell (rims, bends) or are false refusals is unresolved — it needs a look in the real window
  with hand-placed marks.
- S1 fused intact discs still add ~2000-3300 points, 9-11 % of them within 0.6 mm of existing
  points. On a real scan the disc contains real holes (marker sites), so most additions sit in
  genuinely empty cells; whether every one is wanted is a per-scene judgement (the tool previews
  before Apply).

**Measured and reverted: significance gates on the two-levels refusals.** To stop bent or noisy
single surfaces being called "two levels", the per-piece check's bar was raised to
`max(0.3 mm, 2.5 x median cross-piece fit scatter)` and the one-piece ring check's to
`max(0.3 mm, 2.5 x outer-fit RMS)`. A/B with two verified-distinct probe binaries (md5
`2bc4e6af…` ungated vs `5d4f0a6b…` gated, each rebuilt from its own source and re-verified) over
175 scenes — 28 smooth curved, 53 rotated-corner, 64 step-seed, 30 real-scan: **every
fill/refuse decision identical**, only timings differ. On real data the per-piece fits are tight
(scatter ~ 0), so the bar never rises above 0.3 mm and nothing changes. Reverted as
behavior-neutral complexity; the S2 refusals above persist and are listed as open instead of
being papered over.
