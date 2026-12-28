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

- **One tool, `Tool::SelectPoints`**, on the Clean stage beside Crop Box (`apps/scancraft/src/model.rs`, ribbon in `ui_shell.rs`, card in `ui_panels.rs::select_form`).
- **The geometry is egui-free** in `apps/scancraft/src/select.rs`: `View` (project / mm-per-point), `front_test` (the visibility flag every stroke reads), `ScreenMask` (circle-free rectangle and even-odd self-closing polygon rasterised on a 2-point cell grid), `apply_circle` / `apply_mask` (the strokes), `nearest_markable` (the Piece click), `connected_piece`, `grow_marks` / `shrink_marks`, and `NeighbourGrid` (flat head/next lists over a uniform grid).
- **The front test** (`front_test`) works in three phases over ALL shown targets together: (A) project every point, estimate its local spacing from a grid over its own target, and give it a splat disc of `0.75 x spacing / mm-per-point + half the drawn point size` (clamped to 1.5..1024 points) and a tolerance of `0.3 mm + disc radius x the depth gradient of its tangent plane`; (B) splat every disc into one shared depth buffer (per-thread buffers, then min); (C) a point is **visible** when the buffer at its cell is not closer than its own depth minus its tolerance. Hidden passes are not inputs at all, so they neither count nor hide. The disc radius is in world mm (0.75 x the local spacing), so it covers the sampling gaps between front points at any zoom; the 1024-point cap is only reached at view heights under ~0.1 mm, where the points on screen fall as the square of the radius and the splat cost stays bounded.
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
| 2.0 M | 515 ms | **1.8 ms** (limit 30 ms) | 4 ms | 0 points different from the direct projection |
| 5.0 M | 1476 ms | 4.2 ms | **13 ms** (limit 1 s) | 0 points different |
| 6.0 M (> 5.6 M, drawn in parts) | 2469 ms | 4.2 ms | 16 ms | 0 points different |

- The brush step and the lasso are far inside the brief's limits (16x and 77x under). Both run
  over the cached view; the lasso and the other mask strokes run in a background job while the
  view keeps rendering.
- The view cache build (front_test) is the dominant cost: 0.5 s at 2 M points, 2.5 s at 6 M. It
  runs in a background job after the camera rests (150 ms debounce); while it runs, strokes are
  refused with "Updating the view…". On very large passes a camera turn therefore costs a short
  pause before marking can continue — recorded as a known limit below.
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
  Front only, while Through marks them. Strays inside the "clearly in front" margin (0.3 mm base
  plus the disc's tilt term, up to ~0.3 mm more on noisy normals, so ~0.6 mm) are not hidden by
  design — "clearly in front" is what the margin means; their count is printed by the test.
- **Cup** (`the_back_of_a_cup_is_not_marked_from_the_front`, cup_rim_partial, horizontal camera):
  of the 20 301 back-outer-wall points below the rim, 328 (1.6 %) are visible from the front
  (through holes of the partial scan) and marked at Front only; Through marks all 20 301. The
  front wall: 8 442 of 19 683 marked. Front only never marks a hidden point (asserted over every
  point).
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

## Open issues

- **Not tried on a real scanner.** This sandbox has no scanner; the front test, the strokes and
  Apply are proven on `scancraft-synth` scenes, simulator passes and the demo project. The first
  live run should watch the front test on a real noisy pass (real normals are noisier than the
  synth scenes') and the view-cache pause on a large pass.
- **The "clearly in front" margin is by design**: a point less than ~0.6 mm behind a shown surface
  (0.3 mm base + the splat disc's tilt term, up to ~0.3 mm more on noisy normals) can still count
  as visible at Front only. The shine-through test aims past the margin; strays inside it are
  counted and printed, not asserted away.
- **The view cache rebuild is the dominant cost** (0.5 s at 2 M points, 2.5 s at 6 M, measured
  above). It runs in a background job 150 ms after the camera rests; while it is stale, strokes
  are refused with "Updating the view…". On very large passes a camera turn therefore costs a
  short pause before marking can continue.
- **Piece relies on the table exclusion** (`find_table`; points at least 0.5 mm above the table
  plane link into the piece). With no table found, the piece can flood across the scene (measured:
  the same click marks 82 038 points including the part, against 1 814 with the exclusion).
- **One stroke job at a time**; Lasso, Rectangle, Piece, Grow and Shrink run in the background
  while the view keeps rendering, Brush dabs run synchronously (measured 1.8-4.2 ms per dab).
- Not in this task (per the brief): flatten, smooth, move points along the normal, fill a gap,
  painting on a mesh — still open in `docs/open-issues.md` §4.14 item 4.
