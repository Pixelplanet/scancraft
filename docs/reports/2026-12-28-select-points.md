# Select Points: a Clean tool to mark points by hand and delete them (2026-12-28)

Status: complete — all checklist lines done, tested, committed and pushed (branch `agent/j-20261227-220039-4565`).

The owner: *"when cleanup or meshing does not work I want tools to fix the points myself"*
(`docs/open-issues.md` §4.14 item 4, `docs/architecture/clean-step.md` P6). Loose specks beside
steep edges, or clutter that touches the part, are taken by none of today's Clean tools. This
adds one tool, **Select Points**, on the Clean stage beside Crop Box: mark points by hand
(Brush, Lasso, Rectangle, Piece), see what goes in red through the shared removal preview, and
delete it in one undo step.

## Checklist

- [x] 1. Ways to mark: Brush (round, size on screen, shown at the pointer), Lasso (free line,
  closed by itself), Rectangle, Piece (a click marks the connected piece, points linked within
  1.5 mm as in `segment_on_table`). A drag adds; with a key held it takes away. Also Grow,
  Shrink, Invert, Clear.
- [x] 2. The camera stays usable: left drag marks while the tool is open, everything else keeps
  its meaning, one way to turn the view without leaving the tool, said in one hint line.
- [x] 3. "Front only" (default) or "Through". Front only: a point counts when nothing shown lies
  clearly in front of it in the picture; the back side must not shine through the gaps between
  the front points, also zoomed in far. Hidden passes neither count nor hide anything.
- [x] 4. "What goes": the marked points (default) or everything else, red through the shared
  preview with the count "Deletes 12.3 k of 94 k points". Apply is one undo step; the points
  that stay keep position, normal, colour and observation count bit for bit. Several shown
  passes: each in its own frame; also the merged model when shown. Nothing left in a pass:
  refused with a plain reason.
- [x] 5. "Object set by you" (`PassMeta::object_set`): only "Everything else" sets it.
- [x] 6. Ctrl+Z and a button take back the last stroke while the tool is open and has strokes;
  after that Undo works as before. Leaving the tool drops the marks without touching a point.
  Marks survive turning the view and go when the shown passes change (said in the card).
- [x] 7. Speed: a brush step on 2 M points at most 30 ms, a lasso on 5 M at most 1 s in the
  background while the view goes on; marks right on a pass of more than 5.6 M points (drawn in
  parts, open-issues 4.22). Numbers measured and in this report with the machine they come from.
- [x] 8. The geometry (stroke shapes, front test, piece, grow/shrink) in functions without egui,
  tested on scenes from `crates/scancraft-synth` (labels known): a brush over a speck cloud
  before a wall takes the specks and none of the wall behind them at Front only; the back of a
  cup is not marked from the front; Piece takes a marker block and not the part 3 mm beside it.
- [x] 9. `--auto` steps for marking and applying; screenshots under Xvfb at 1600x1000 and
  1024x700 (the card, a brush stroke, a lasso, the result); each picture looked at and what is
  cut off, overlaps or reads badly corrected; final ones in `docs/design/select-points/`
  (small PNG).
- [x] 10. Docs: `clean-step.md` (table of tools, P6), `ui-wording.md`, open-issues §4.14 item 4
  (done, still open).
- [x] Final checks: all app tests (`cargo test --release -p scancraft -- --skip discovery`), the
  tests of every other crate touched, `cargo check --target x86_64-pc-windows-gnu -p scancraft
  --tests`; AGENTS.md session line; result.md; everything committed and pushed.

## Design

*(The front test described here was replaced on 2026-12-29: see "Third review: real scans".)*

- **One tool, `Tool::SelectPoints`**, on the Clean stage beside Crop Box (`apps/scancraft/src/model.rs`, ribbon in `ui_shell.rs`, card in `ui_panels.rs::select_form`).
- **The geometry is egui-free** in `apps/scancraft/src/select.rs`: `View` (project / mm-per-point), `front_test` (the visibility flag every stroke reads), `ScreenMask` (circle-free rectangle and even-odd self-closing polygon rasterised on a 2-point cell grid), `apply_circle` / `apply_mask` (the strokes), `nearest_markable` (the Piece click), `connected_piece`, `grow_marks` / `shrink_marks`, and `NeighbourGrid` (flat head/next lists over a uniform grid).
- **The front test** (`front_test`) works in three phases over ALL shown targets together: (A) project every point, estimate its local spacing from a grid over its own target, and give it a splat disc of `0.75 x spacing / mm-per-point + half the drawn point size` (clamped to 1.5..1024 points) carrying its **tangent plane** (the depth gradient measured from the normal by projecting two small steps in the plane; nearly edge-on past `GRAZE_TAN` ≈ 80° from face-on, or with no usable normal, the disc falls back to a constant depth); (B) splat every disc into one shared depth buffer (per-thread buffers, then min) — the depth written per cell is the plane's depth at the cell centre, and the buffer keeps the closest splat's plane (depth + gradient) per cell; (C) a point is **visible** when that plane, evaluated at the point's **exact screen position**, is not closer than its own depth minus `FRONT_BASE_MM` (0.3 mm) — a flat margin for every slant, with no facing rule and no slope term (a splat from the same surface measures the point's own depth exactly, so a surface never hides itself, whichever side it is seen from). Hidden passes are not inputs at all, so they neither count nor hide. The disc radius is in world mm (0.75 x the local spacing), so it covers the sampling gaps between front points at any zoom; the 1024-point cap is only reached at view heights under ~0.1 mm, where the points on screen fall as the square of the radius and the splat cost stays bounded. (This is the second-review fix; the first review's version used flat discs with a per-point tolerance of `0.3 mm + disc radius x gradient`, base only for back-facing and near-edge-on points — see "Second review" below.)
- **Marks** are one bit per point of each shown target, in the target's own point order (the order `removal::decide` reads the surface in — the same invariant the other Clean tools rely on). They live in `SelectState` (`app_select.rs`) and survive camera turns; the view cache a stroke reads is keyed by the camera and the shown targets and rebuilds in a background job 150 ms after the camera rests; strokes are refused while it is stale ("Updating the view…").
- **Strokes**: Brush dabs run synchronously through `apply_circle` (one undo entry per drag); Lasso, Rectangle, Piece, Grow and Shrink run as background jobs returning per-target `StrokeChange`s, applied on the UI thread. One stroke job at a time. The undo stack holds up to 64 strokes (Changes / Invert / Clear); Ctrl+Z (`undo_or_stroke`) takes the last one while the tool is open and has strokes, otherwise the app's own Undo runs.
- **The camera while the tool is open** (`ui_viewport.rs::select_handles`): left drag marks, Shift+left drag erases, **Ctrl+left drag orbits** (the one way to turn the view), right/middle drag pans, the wheel zooms, double-click fits — everything else keeps its meaning through `camera_input`. A left drag the tool refuses (view still updating) is swallowed, never given to the camera; a release always ends a stroke, whatever the modifiers.
- **The preview and Apply go through the shared Clean proposal**: `Spec::Select { marks: Arc<SelectMarks> }` in `removal.rs`, so the red tint, the count ("Deletes 12.3 k of 94 k points") and Apply are exactly what the other Clean tools use. The proposal key hashes the marks' version, the What-goes choice and each target's mark count — never the bits themselves. `apply_select` refuses with a plain reason when a target would be left with no points; only **Everything else** sets `PassMeta::object_set` (`decides_object`).
- **Piece** marks the connected piece of the front-most markable point within 6 points of the click, links within 1.5 mm (`LINK_MM`, as `segment_on_table`), among the points at least 0.5 mm above the target's table (`find_table`; with no table, among all points) — the table itself is never part of a piece.
- **Script steps** (`dev.rs`): `selmode:<brush|lasso|rectangle|piece>`, `selbrush:<px>`, `selfront:<on|off>`, `selgoes:<marked|else>`, `seldrag:<x>,<y>,<dx>,<dy>[:shift]`, `sellaso:<x>,<y>,<r>[:shift]` (a circular 16-point lasso), `selclick:<x>,<y>[:shift]`, `selgrow`, `selshrink`, `selinvert`, `selclear`, `selundo`, `selapply`. The step gate holds marking steps until the view cache is ready and every step while a stroke job runs.

## Measurements

Machine: 4-core Intel(R) Xeon(R) Processor (virtual machine), 7 GB RAM, Linux, release build
(`CARGO_INCREMENTAL=0`, thin LTO), measured with the ignored test `experiment_speed`
(`apps/scancraft/src/select_tests.rs`) on synthetic wavy sheets seen from 300 mm at 1600x1000.

| Points | front_test (view cache build) | Brush dab (Front only) | Lasso (32-point polygon) | Mark correctness |
| --- | --- | --- | --- | --- |
| 2.0 M | 581 ms (515 before the second-review fix) | **1.6 ms** (limit 30 ms) | 6 ms | 0 points different from the direct projection |
| 5.0 M | 1827 ms (1476) | 4.2 ms | **14 ms** (limit 1 s) | 0 points different |
| 6.0 M (> 5.6 M, drawn in parts) | 3184 ms (2469) | 4.6 ms | 13 ms | 0 points different |

- The brush step and the lasso are far inside the brief's limits (19x and 71x under). Both run
  over the cached view; the lasso and the other mask strokes run in a background job while the
  view keeps rendering.
- The view cache build (front_test) is the dominant cost: 0.6 s at 2 M points, 3.2 s at 6 M. The
  second-review fix (discs carry their tangent plane, 3 f32 per cell instead of 1) grew it by
  13-29 % over the first-fix numbers in brackets; it runs in a background job after the camera
  rests (150 ms debounce), and while it runs strokes are refused with "Updating the view…". On
  very large passes a camera turn therefore costs a short pause before marking can continue —
  recorded as a known limit below.
- Marks on a pass of more than 5.6 M points (drawn in parts, open-issues 4.22): the marks index
  the target's own point order, never GPU buffer indices, so the drawing split cannot move them;
  the 6 M row above checks the mark-to-point mapping index for index against a direct
  projection (0 wrong).

Geometry measurements on the synth scenes (labels: 0 part, 1 sticker, 2 table/clutter, 3 stray),
from the tests in `select_tests.rs`:

- **Speck cloud before a wall** (`brush_over_specks_before_a_wall_takes_the_specks_and_not_the_wall`,
  flat_laser_strays, camera inside the plate looking up at the top face through the stray
  lattice): a 64-point brush at the densest stray spot marks 2 specks and **0 of the 3 wall
  points under it** at Front only; Through marks all 3. Every wall point under the brush is
  hidden behind the specks' discs.
- **No shine-through, zoomed in far** (`the_back_does_not_shine_through_the_gaps_even_zoomed_in_far`,
  same scene from above, brush scaled to a fixed 0.3 mm world radius, aimed at the top-face point
  with the deepest stray behind it): at view heights 33, 6, 1.5 and 0.6 mm, every stray clearly
  behind the top face (>= 0.6 mm below the aim point) under the brush is hidden and unmarked at
  Front only, while Through marks them. Strays inside the "clearly in front" margin (0.3 mm,
  measured on the occluding surface's splat plane at the point's exact screen position) are not
  hidden by design — "clearly in front" is what the margin means; their count is printed by the
  test.
- **Cup** (`the_back_of_a_cup_is_not_marked_from_the_front`, cup_rim_partial, horizontal camera):
  of the 20 301 back-outer-wall points below the rim, 25 (0.12 %) are visible from the front
  (through holes of the partial scan) and marked at Front only; Through marks all 20 301. The
  front wall: 5703 of 19 683 marked (8442 before any review fix, 6261 after the first — the
  foreshortened flanks, see "Second review"). Front only never marks a hidden point (asserted
  over every point).
- **Piece** (`piece_takes_the_marker_block_and_not_the_part_beside_it`, cut_join_table): the
  piece from a block-top click is 1 814 points, all label 2 (block, foam, stickers), bbox
  x 5.0..19.1, y -35.1..-25.0, z 0.5..15.8 — no part point across the gap, at the scene's 6 mm
  and at 3 mm (block and foam moved closer). Without the table exclusion the same click floods
  82 038 points including the part — why the exclusion exists.

## Verification

- **Geometry and app tests** (`cargo test --release -p scancraft select_tests:: -- --skip discovery`):
  10 passed, 0 failed — the four geometry tests on synth scenes (speck cloud before a wall, cup
  back, no shine-through at four zoom levels, Piece on the marker block at 6 mm and 3 mm gaps),
  and six app tests (mark and apply deletes exactly the marked; Everything else sets the object;
  refuses when nothing would be left; Ctrl+Z takes back the last stroke; marks survive a camera
  turn and go with the shown passes; the lasso marks in a background job). The ignored
  `experiment_speed` test prints the speed numbers above.
- **Screenshots** (point 9): eight pictures under Xvfb (software Vulkan/lavapipe), 1600x1000 and
  1024x700, on the two-pass demo project, driven by the `--auto` steps `selbrush`, `seldrag`,
  `sellaso`, `selclear`, `selmode`, `selapply` and `cardscroll` (new: scrolls the properties
  card's body, same pattern as `setupscroll`). Every picture was looked at; what read badly was
  fixed and re-shot: the Input row ellipsized ("Pass 1, Pass 2 (flipped) · 9…") and now names the
  targets only, the Per pass row ellipsized ("Pass 2 (flip…") and now wraps like the Preview row,
  and a stray hover tooltip in the narrow shots was parked away with a `hover` step. Accepted as
  pre-existing responsive behaviour, noted in the pictures: at 1024x700 the ribbon moves the tool
  buttons into its More menu and the card body scrolls (the scroll clamps at its maximum, so a
  sliver of the row above "Undo last stroke" stays cut at the card's top edge). Finals (pngquant)
  in `docs/design/select-points/`: `select-points-{card,brush,lasso,result}-{1600,1024}.png`.
- **Full app suite** (`cargo test --release -p scancraft -- --skip discovery`, release,
  `CARGO_INCREMENTAL=0`, -j 4): **1172 passed, 0 failed, 42 ignored** in the app binary plus the
  e2e pipeline test (1 passed), exit 0. No crate outside `apps/scancraft` was touched, so no
  other crate's tests were due. **Windows cross-check**
  (`cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`): exit 0, no errors.
- **Second review** (findings A and B, the front test's flat discs): fixed at the root and
  re-verified — see "Second review" below (app binary 1184 passed, 0 failed; module 22 passed;
  Windows cross-check exit 0).

## Open issues

- **Front only after the review fixes** (see "After the review" and "Second review"): a visible
  surface steeper than ~80° from face-on marks only its front edge (constant-depth fallback past
  `GRAZE_TAN`), and on a curved wall's foreshortened flanks (~50-70° from face-on) the flat
  0.3 mm margin no longer excuses the neighbouring turns of the same surface that stack into one
  cell — measured on a cylinder: 0-50° from face-on identical and complete, 50-60° 3206 of 3388,
  60-70° 1130 of 3388, past 70° none (both old and new). On the synth cup: front wall 5703 of
  19 683 marked (8442 originally, 6261 after the first fix), back wall visible 25 of 20 301.
  There is no facing rule any more, so noisy real normals near a silhouette can no longer flip a
  point back-facing — but a wrong normal still tilts its disc's plane. Watch this on the first
  real noisy pass.
- **Not tried on a real scanner.** This sandbox has no scanner; the front test, the strokes and
  Apply are proven on `scancraft-synth` scenes, simulator passes and the demo project. The first
  live run should watch the front test on a real noisy pass (real normals are noisier than the
  synth scenes') and the view-cache pause on a large pass.
- **The "clearly in front" margin is by design**: a point less than 0.3 mm (`FRONT_BASE_MM`)
  behind a shown surface can still count as visible at Front only — measured on the occluding
  surface's own splat plane at the point's exact screen position, so the margin no longer grows
  with the slant, the pitch or the view distance (second-review finding B). The shine-through
  test aims past the margin; strays inside it are counted and printed, not asserted away.
- **The view cache rebuild is the dominant cost** (0.6 s at 2 M points, 3.2 s at 6 M, measured
  above). It runs in a background job 150 ms after the camera rests; while it is stale, strokes
  are refused with "Updating the view…". On very large passes a camera turn therefore costs a
  short pause before marking can continue.
- **Piece relies on the table exclusion** (`find_table`; points at least 0.5 mm above the table
  plane link into the piece). With no table found, the piece can flood across the scene (measured:
  the same click marks 82 038 points including the part, against 1 814 with the exclusion).
- **One stroke job at a time**; Lasso, Rectangle, Piece, Grow and Shrink run in the background
  while the view keeps rendering, Brush dabs run synchronously (measured 1.6-4.6 ms per dab).
- Not in this task (per the brief): flatten, smooth, move points along the normal, fill a gap,
  painting on a mesh — still open in `docs/open-issues.md` §4.14 item 4.

## After the review

The independent review of `35fb1d06..117b0182` (8 findings: 2 high, 2 medium, 4 low) checked out
against the code — **all eight held**, and all eight are fixed on this branch, each with a
regression test in `apps/scancraft/src/select_tests.rs`. **Every one of the nine new tests was run
against the unfixed source (HEAD `117b0182`, fixes reverted, tests kept) and fails there**, with
the failure message quoted below; with the fixes the module is 19 passed, 0 failed, 1 ignored.

1. **HIGH — the "Select Points" ribbon button did nothing** (`ui_shell.rs`): the button was added
   with id `"select"` but `ribbon()`'s match had no arm for it, so it fell through to `_ => {}`.
   Fixed as a **toggle** (a second click closes the card instead of reopening the tool over its own
   marks), like Plane Cut. Test `the_ribbon_button_opens_the_tool_and_a_second_click_closes_it`
   clicks the real button headlessly (control: Crop Box opens). On the unfixed source: *"the ribbon
   button opens Select Points: left None"*.
2. **HIGH — Front only marked, and Apply deleted, hidden surfaces seen nearly edge-on**
   (`select.rs`): the tolerance's gradient term was capped only at 50 mm per screen point, so a
   face nearly parallel to the view ray got a margin of many millimetres to centimetres and nothing
   in front of it ever hid it (the review marked 7 / 29 / 93 % of a closed box's four hidden side
   faces at 100 / 250 / 500 mm, invisibly red — the preview draws Select's red points with normal
   depth). Fixed in `front_tolerance`, two guards, base margin (0.3 mm) only for:
   - **back-facing points** (normal away from the camera): the surface turns away behind the point,
     so its own closer neighbours are no reason to excuse it — a hidden face of a closed solid is
     back-facing at *any* tilt, and with the graze guard alone a box seen head-on still kept 5.3 %
     of its side faces at 100 mm. A back-facing point with nothing in front of it (through a hole,
     a one-sided sheet seen from behind) still counts;
   - **nearly edge-on surfaces** (past `GRAZE_TAN` = tan 80° between surface and view ray): the
     span grows without bound and would swallow any real occluder. The old 50 mm-per-point cap on
     the gradient is removed — the *ratio* to `mm_per_px` is the angle, so the cap only broke
     far-zoom slanted faces.
   Measured (test `select_front_only_does_not_mark_the_hidden_sides_of_a_box_seen_head_on`, box
   40x30x40 mm at 0.5 mm pitch, eye slightly off axis so all four side faces are back-facing):
   side faces visible **327 / 324 / 324 of 19 764 (1.7 / 1.6 / 1.6 %)** at 100 / 250 / 500 mm —
   exactly the front-edge row the front face shares (genuinely on the silhouette, inside the
   by-design ~0.3 mm margin) — against **2 082 (10.5 %)** on the unfixed source at 100 mm alone;
   front face 6 561 / 6 561 visible, back face 0. Fin behind a plate
   (`select_front_only_does_not_mark_a_fin_behind_a_plate`): 0 of 861 fin points (unfixed: 287).
   Cup (`the_back_of_a_cup_is_not_marked_from_the_front`): back wall visible **25 of 20 301
   (0.12 %)**, was 328 (1.6 %) before the fixes — what remains shows through real holes of the
   partial scan. On the unfixed source both tests fail (*"no fin point behind the plate counts as
   front: left 287"*, *"at most 5 % of the hidden edge-on side faces … 2082 of 19764"*).
   **Trade-off, measured and accepted:** a *visible* surface steeper than ~80° from face-on (within
   ~10° of the silhouette) now marks only its front edge at Front only, because its self-occlusion
   margin is gone; the cup's front wall marks 6 261 of 19 683 (was 8 442) — the central front
   region (φ < 80°) is unaffected. Noisy real normals near the silhouette can additionally flip a
   point back-facing; the first live run should watch this (see Open issues).
3. **MEDIUM — the tool's state was not swapped with the project tab** (`app_tabs.rs`): `tool` was
   swapped per tab, `select` was not, so after New Project and opening/closing any tool there,
   going back left the Select Points card open over a `None` state — strokes did nothing and left
   drag was swallowed. Fixed: `select` is a `ProjectTab` field, swapped in `swap_project` next to
   `plane_cut`. Test `select_marks_follow_their_project_tab` (unfixed: *"the new tab has no select
   state"* — the old code kept the first tab's state in the new tab).
4. **MEDIUM — a late background stroke landed on the new targets** (`app_select.rs`): the reset
   branch dropped marks, strokes and the cache job but not `stroke_job`; its result then applied
   the old indices to the new marks (the review reproduced a panic; pass ids repeat between tabs,
   so it could also mark wrong points silently). Fixed: the reset drops `stroke_job` too, and a
   result read in the same frame the targets changed is never applied. Test
   `select_a_late_stroke_job_is_dropped_when_the_shown_targets_change` (unfixed: *"the running job
   is dropped with the old targets"*).
5. **LOW — Ctrl+Z during a stroke job undid a project step** (`app_select.rs::undo_or_stroke`): it
   looked only at finished strokes. Fixed: while a stroke job runs or a drag is in progress Ctrl+Z
   does nothing; with finished strokes it still takes back the last one. Test
   `select_ctrl_z_during_a_stroke_job_or_drag_does_not_undo_the_project` (unfixed: *"Ctrl+Z did not
   undo the project step: left 82110 right 81903"* — the apply was undone under the running job).
6. **LOW — a refused Apply closed the card and threw the marks away** (`app.rs`): `run_tool` set
   `tool = None` when spawning the job, before the answer. Fixed: the Select Points arm returns
   after `apply_select()` — the card stays open while the job runs and on a refusal, so the marks
   can be adjusted as the message asks; a **successful** apply closes the card in `poll_jobs`, like
   the other Clean tools. Test `select_a_refused_apply_keeps_the_card_and_the_marks` (unfixed:
   *"the card stays open after a refusal: left None"*).
7. **LOW — double-click no longer fitted the view** (`ui_viewport.rs::select_handles`): egui 0.36.2
   reports the second click of a double-click as `clicked()` too, so the handler dabbed again and
   returned true before `camera_input` saw the double-click. Fixed: `double_clicked()` returns
   false early. Known limit: the *first* click of a double-click still dabs once, as any click
   does. Test `select_double_click_still_fits_the_view` drives `ui_viewport::central` headlessly
   (unfixed: *"the double-click fitted the view (eye … -> …)"* — unchanged).
8. **LOW — zoomed in, the back shone through along the viewport border** (`select.rs::front_test`):
   points whose centre was off screen were not splatted although their discs reach in. Fixed:
   off-screen points keep their projection, are splatted when their disc can reach the viewport (a
   reach bound from the spacing cap skips the rest), and stay unmarkable (phase C sets their x/y
   to NaN). Test `select_front_only_keeps_the_back_plate_hidden_at_the_viewport_border` is
   deterministic (an off-screen front cluster whose discs reach ~15 px in, one on-screen back point
   inside them; a control without the cluster counts as front) — the first version, two full
   plates, passed on the unfixed source by grid-phase luck and was rewritten. Unfixed: *"the
   off-screen cluster's discs reach in and hide the back point (visible true, depth 17.25)"*.

**Verification of the fixes** (this run): `cargo test --release -p scancraft select_tests` —
**19 passed, 0 failed, 1 ignored** (the ignored `experiment_speed`). Fail-without-fix: all nine new
tests reverted-source run above (10 passed / 9 failed there — the 10 are the pre-existing tests).
Full suite (the brief's flow command, `cargo test --release -j4 --no-fail-fast -p scancraft-io
-p scancraft-fusion -p scancraft-render -p scancraft -- --skip discovery`): app binary
**1181 passed, 0 failed, 42 ignored** (1172 before this run + the 9 new tests), e2e 1, fusion 56,
io 146, render 18, exit 0. Windows cross-check
(`cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`): exit 0, no errors.

## Third review: real scans

A third review (of `0343643c..e9c72ddf`, read only) and a check on the owner's own scans came to the
same result: **the flat 0.3 mm margin fails on real data.** On a handheld Hybrid HD pass (1.49 M
points) Front only marked 7 % of the points in view; after a stroke and Apply 94 % of the brushed
surface was still there. A real surface is a layer of points 1 to 3 mm deep whose normals are often
tens of degrees off, not a skin. The synthetic scenes of the first two rounds had neither.

| Finding | Before | Now |
| --- | --- | --- |
| **High**: noisy or slanted surfaces stay unmarked (sheet 0.5 mm pitch, points 0.2 mm off, 200 mm, 30 degrees up) | 50 % lost | 0 % |
| The same with points 1 mm and normals 30 degrees off | 86 % lost | 2.8 % |
| Owner's pass: brushed surface left after 1 / 2 / 3 strokes with Apply | 94 / 89 / 85 % | 19 / 10 / 7 % |
| **Medium**: hidden points marked along silhouettes (closed 2 mm wall, 105 views) | 3.6 % | 0.9 % |
| The same, closed box 30 x 30 x 20 mm | 2.9 % | 0.7 % |

**The rule now** (`front_test`): the depth buffer keeps the closest *point* per cell, its disc flat
again, and a point counts when that front point is no more than `FRONT_BASE_MM` (0.3 mm) closer, or
when it belongs to the same surface: it faces the same way (within 60 degrees of the normal averaged
over the 3 x 3 cells around it) and lies within the depth (`LAYER_MM`, 3 mm) of the front point's plane. That
one rule replaces the tilted discs, the slope terms and their fallbacks. A surface seen closer than
10 degrees to edge-on has no layer (else a box side would mark itself all the way back). Discs are at
least 1.5 x the median spacing wide, because points of a real scan lie strewn and leave gaps.

**What this gives up:** a second sheet less than 3 mm behind the first *that faces the same way* goes
with it: strays behind a top face, two passes a millimetre apart, a label on a box. The far side of a
thin wall faces away and stays. The card therefore has a **Depth** slider under Front only (0.3 to
10 mm, default 3; script step `seldepth:<mm>`): a low depth takes specks that float close to a surface
and leaves the surface (test `brush_over_specks_before_a_wall_takes_the_specks_and_not_the_wall`).

**Still open** (low): a cloud without normals (a PLY loaded without them carries `[0, 0, 1]`
everywhere) has no usable facing, so its walls fall back to the 0.3 mm margin and are marked in part. Steeper than about 70 degrees from face-on a very noisy surface loses points
(18 % at 20 degrees up, 35 % at 15). Checked with a small program on the owner's passes, not in the
app's window.

Tests: `select_front_only_takes_a_noisy_surface_through_its_whole_layer`,
`select_front_only_keeps_the_hidden_face_beside_a_silhouette` (both fail on `e9c72ddf`);
`the_back_does_not_shine_through_the_gaps_even_zoomed_in_far` now looks past a strewn sheet at the
far side of a 1.5 mm wall and a table 6 mm below (its old scene, strays 0.35 to 1.14 mm behind a face,
is the same surface under the new rule).

## Second review

*(Its fix, the tilted discs, was replaced: see "Third review" above.)*

The second review (of `35fb1d06..0343643c`) confirmed findings 1, 3-8 fixed and raised two new
findings in the front test. **Both held**, reproduced here with a probe crate that compiles
`select.rs` standalone (a frozen copy of the unfixed file beside the fixed one, same synthetic
scenes, same cameras):

- **A (high) — Front only marked almost nothing on a tilted surface whose normals face away.**
  A back-facing point got the base 0.3 mm margin only, so on a tilted one-sided sheet seen from
  behind its own neighbours' flat splat discs lay more than 0.3 mm closer across the disc and
  the sheet hid itself. Measured (40x40 mm sheet, 0.5 mm pitch, normals +Z, from below at
  150 mm): **144 of 6561 marked at 45° elevation below, 81 at 30°** (6561 at 60°); at 300 mm and
  1 mm pitch already **339 of 1681 at 60° below**. The same from the front with flipped normals
  (a wall turned 45°: **123 of 6561**). Brush, Lasso and Rectangle then marked almost nothing
  and Piece found no seed.
- **B (low) — steep hidden surfaces within a few mm were still marked.** A front-facing but
  steeply slanted surface behind an occluder was excused by its own slope margin (0.3 mm + disc
  radius x gradient), which grows with pitch and view distance: marked points lay **2.1-10.0 mm
  behind a plate** at slants 70-79° (0.5-1 mm pitch, 200-800 mm), invisibly red, and Apply
  deleted them.

**Root cause**: the splat discs were flat (constant depth). A slanted surface's own span across
its disc then has to be excused by a slope margin — and that same margin excuses real occluders
too (B), while withdrawing it for back-facing points (the first review's fix) makes tilted
back-facing surfaces hide themselves (A). No per-point margin can separate the two.

**Fix** (`apps/scancraft/src/select.rs`): a disc now carries its point's **tangent plane** — the
depth written per cell is the plane's depth at the cell centre (`depth + gradient x offset`, the
gradient measured from the normal by projecting two small steps in the plane). The buffer keeps
the closest splat's **plane** per cell (depth + gradient), and phase C evaluates that plane at
the point's **exact screen position**, not the cell centre. A splat from the same surface then
measures the point's own depth exactly, whatever the slant and whichever side it is seen from,
so a surface never hides itself; a genuinely closer surface hides the point when it lies more
than `FRONT_BASE_MM` (0.3 mm) in front — a **flat margin for every slant**, with no facing rule
and no slope term (`front_tolerance` deleted; `View::eye` removed, now unused). Nearly edge-on
(past `GRAZE_TAN`, ~80° from face-on) or normal-less discs still splat a constant depth, where
the plane's extrapolation across the disc would swing wildly; an edge-on sliver therefore still
marks only its front edge, as before. The buffer now stores 3 f32 per cell instead of 1
(transient, per view-cache build).

Measured with the probe (unfixed | fixed), the same constructions as the new tests:

| Case | Unfixed | Fixed |
| --- | --- | --- |
| Sheet from below, 150 mm, 0.5 mm pitch, 60°/45°/30° elevation | 6561 / **144** / **81** of 6561 | 6561 / 6561 / 6561 |
| Sheet from below, 300 mm, 1 mm pitch, 60°/45°/30° | **339** / **70** / **41** of 1681 | 1681 / 1681 / 1681 |
| Sheet from above (control), 300 mm, 1 mm, 45°/30° | **1653** / **1541** of 1681 | 1681 / 1681 |
| Wall turned 45° from the front, flipped normals | **123** of 6561 | 6561 |
| Steep sheet behind a plate, deepest marked point (6 configs) | **2.08-10.02 mm** | **0.20 mm** (the first row, inside the by-design margin) |
| Steep sheet alone (control), 70-79°, 6 configs | **582-2864** of 861-3321 (14-87 % self-hidden) | all marked |

Three regression tests added to `select_tests.rs`
(`select_front_only_marks_a_one_sided_sheet_seen_from_behind_at_a_tilt`,
`select_front_only_marks_a_tilted_wall_whose_normals_are_flipped`,
`select_front_only_hides_a_steep_sheet_behind_a_plate`). A probe binary running **their exact
assertions against the frozen unfixed `select.rs` fails all three there and passes all three
with the fix** (the tables above are its output).

**Trade-off, measured and accepted** (cylinder R 40 mm, 0.5 mm pitch, from 150 mm, visible
points by angle-from-face-on band, unfixed | fixed): 0-50° identical and complete (3267-3388 of
3388 per 10° band); 50-60° 3388 | 3206; 60-70° 1936 | 1130; 70-90° 0 | 0 (both). On a curved
wall's foreshortened flanks the flat 0.3 mm margin no longer excuses the neighbouring turns of
the same surface that stack into one cell — the region the first review's fix had already
traded. On the synth cup: back wall visible **25 of 20 301** (unchanged), front wall marked
**5703 of 19 683** (was 8442 originally, 6261 after the first fix) — the central front region
is unaffected. Remaining known limit: a placeholder normal like `[0, 0, 1]` on a vertical wall
still describes the wrong plane (123 of 6561 marked, unchanged) — a data problem (imports, old
`merged.ply`), not the front test's.

**Verification of the fix** (this run): full flow command `cargo test --release -j4
--no-fail-fast -p scancraft-io -p scancraft-fusion -p scancraft-render -p scancraft -- --skip
discovery` — app binary **1184 passed, 0 failed, 42 ignored** (1181 before + the 3 new tests),
e2e 1, fusion 56, io 146, render 18, exit 0; the select_tests module alone with `--nocapture`:
**22 passed, 0 failed, 1 ignored** (all pre-existing front-test tests keep their original
thresholds: box sides, fin 0 of 861, cup back wall, shine-through at four zoom levels, border).
Windows cross-check (`cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`): exit 0.
Not tried in a window or on a real scanner.

## After the join: loose specks over the surface (2026-12-29, branch `agent/next-1230`)

Looked at in a window on a real handheld scan (1.49 million points, one brush stroke of 40 px over the desk, Apply): the
stroke still left the desk standing as strewn points. The share left (19 % of the brushed surface in the test before) was
true, but on a scan this dense it covers the whole area again. What was left lay mostly 0.3-3 mm under the closest point and
faced the same way, so it belonged to the surface. It was refused because the rule asked only the **closest point** of the
cell, which on a real scan is often a loose speck over the surface with a normal pointing anywhere.

A hidden point now also counts when the surface **shown around it** takes it in (`in_shown_layer`): 5 x 5 places, 1.5 disc
radii apart; at least 35 % of them face as the point does (60 degrees), their mean normal looks at the eye, and their median
lies no more than Depth over the point. The older rule stays beside it.

| | before | now |
|---|---|---|
| Real scan, points marked by the stroke in the window | 369,486 | 465,011 |
| Real scan, brushed surface left after 1 / 2 / 3 strokes | 18.7 / 10.0 / 6.5 % (*) | 11.4 / 6.8 / 4.4 % |
| Layer 2 mm deep under 3 % loose specks, seen from 60 / 45 / 30 degrees up | 64 / 60 / 48 % marked | 99 / 97 / 92 % |
| Box and walls 1-2 mm, 105 views: hidden but marked | 0.67 / 0.97 / 0.90 % | the same |
| Box and walls 1-2 mm: seen but not marked | 4.8 / 4.1 / 4.8 % | 1.2 / 2.1 / 2.7 % |

(*) The brushed surface is counted from the points marked first, so it is slightly larger in the right column.

New test `select_front_only_takes_the_layer_under_loose_specks`. Not covered: clouds without normals (only the closest layer of
0.3 mm, as before).

### Reviews of that rule: the deck behind a pin (2026-12-29)

An independent review found that the rule marked what a thin thing hides: behind a 2 mm pin or a 1-2 mm wall the same deck
shows on both sides, lies in the hidden points' plane, and fills the 35 %. So what covers the point must now be a speck:

- it stands alone (at least twice the usual spacing of its scan), or
- it lies no more than 1.5 mm over the layer (the median above), and of the 3 x 3 places right beside the point 35 % show
  the layer again.

(The first fix measured the height from the hidden point, Depth + 1 mm, and had no exception for loose specks. A second review
found that pins up to 4 mm high still let the deck through and that a lone speck kept a patch under it unmarked again.)

Hidden deck points marked (18 views from 150-600 mm, 25-65 degrees up; exact truth from the geometry):

| | closest point only | first version | first fix | now |
|---|---|---|---|---|
| Pin 2 x 2 x 10 mm | 1.3 % | 69 % | 5.5 % | 0.7 % |
| Pin 2 x 2 x 4 mm | 5.2 % | - | 40 % | 1.9 % |
| Wall 1 x 8 / 2 x 8 mm | 1.7 / 0.8 % | 30 / 22 % | 2.4 / 0.5 % | 1.9 / 0.2 % |
| Rib 2 x 3 / 2 x 4 mm | 17 / 1.3 % | 98 % / - | 39 / 14 % | 23 / 0.4 % |
| Box 10 mm | 0.8 % | 11 % | 0.6 % | 0.2 % |
| 3 layers with noise: pin 10 / pin 4 mm | 7.8 / 27 % | 56 % / - | 6.2 / 24 % | 4.5 / 13 % |
| 3 layers with noise: walls / ribs 3 and 4 mm | 7.3, 3.9 / 24, 12 % | 21, 13 / 55 % | 8.1, 4.1 / 34, 10 % | 7.9, 3.9 / 26, 9 % |
| Deck in sight but not marked, worst of all scenes | 2.7 % | 1.5 % | 3.0 % | 3.0 % |

| Marked where it should be | closest point only | first version | first fix | now |
|---|---|---|---|---|
| Layer under 3 % loose specks, 3 views | 74 / 67 / 73 % | 99 / 97 / 100 % | 92 / 89 / 93 % | 97 / 94 / 98 % |
| Real scan, one stroke from the front / side / back (1,000 points) | 339 / 368 / 15 | 364 / 409 / 291 | 352 / 396 / 291 | 353 / 398 / 291 |

Looked at in the window with the first fix, on a made-up deck with pins, walls and a box: after one stroke and Apply, exactly
the strips they hide were still there. On the real scan a stroke leaves strewn dark points where it passed (it took 450,843
points; first version 465,011).

Left as they are: a rib or pin no higher than Depth lets part of the deck behind it be marked (a smaller Depth avoids it), as
the closest point alone did. A lone speck some millimetres over the surface hides the patch right under its large disc: a
second stroke after Apply takes it.

New test `select_front_only_leaves_the_deck_behind_pins_and_walls`; the speck test asks for 92 %.
