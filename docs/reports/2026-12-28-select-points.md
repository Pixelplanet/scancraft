# Select Points: a Clean tool to mark points by hand and delete them (2026-12-28)

Status: in progress (branch `agent/j-20261227-220039-4565`).

The owner: *"when cleanup or meshing does not work I want tools to fix the points myself"*
(`docs/open-issues.md` §4.14 item 4, `docs/architecture/clean-step.md` P6). Loose specks beside
steep edges, or clutter that touches the part, are taken by none of today's Clean tools. This
adds one tool, **Select Points**, on the Clean stage beside Crop Box: mark points by hand
(Brush, Lasso, Rectangle, Piece), see what goes in red through the shared removal preview, and
delete it in one undo step.

## Checklist

- [ ] 1. Ways to mark: Brush (round, size on screen, shown at the pointer), Lasso (free line,
  closed by itself), Rectangle, Piece (a click marks the connected piece, points linked within
  1.5 mm as in `segment_on_table`). A drag adds; with a key held it takes away. Also Grow,
  Shrink, Invert, Clear.
- [ ] 2. The camera stays usable: left drag marks while the tool is open, everything else keeps
  its meaning, one way to turn the view without leaving the tool, said in one hint line.
- [ ] 3. "Front only" (default) or "Through". Front only: a point counts when nothing shown lies
  clearly in front of it in the picture; the back side must not shine through the gaps between
  the front points, also zoomed in far. Hidden passes neither count nor hide anything.
- [ ] 4. "What goes": the marked points (default) or everything else, red through the shared
  preview with the count "Deletes 12.3 k of 94 k points". Apply is one undo step; the points
  that stay keep position, normal, colour and observation count bit for bit. Several shown
  passes: each in its own frame; also the merged model when shown. Nothing left in a pass:
  refused with a plain reason.
- [ ] 5. "Object set by you" (`PassMeta::object_set`): only "Everything else" sets it.
- [ ] 6. Ctrl+Z and a button take back the last stroke while the tool is open and has strokes;
  after that Undo works as before. Leaving the tool drops the marks without touching a point.
  Marks survive turning the view and go when the shown passes change (said in the card).
- [ ] 7. Speed: a brush step on 2 M points at most 30 ms, a lasso on 5 M at most 1 s in the
  background while the view goes on; marks right on a pass of more than 5.6 M points (drawn in
  parts, open-issues 4.22). Numbers measured and in this report with the machine they come from.
- [ ] 8. The geometry (stroke shapes, front test, piece, grow/shrink) in functions without egui,
  tested on scenes from `crates/scancraft-synth` (labels known): a brush over a speck cloud
  before a wall takes the specks and none of the wall behind them at Front only; the back of a
  cup is not marked from the front; Piece takes a marker block and not the part 3 mm beside it.
- [ ] 9. `--auto` steps for marking and applying; screenshots under Xvfb at 1600x1000 and
  1024x700 (the card, a brush stroke, a lasso, the result); each picture looked at and what is
  cut off, overlaps or reads badly corrected; final ones in `docs/design/select-points/`
  (small PNG).
- [ ] 10. Docs: `clean-step.md` (table of tools, P6), `ui-wording.md`, open-issues §4.14 item 4
  (done, still open).
- [ ] Final checks: all app tests (`cargo test --release -p scancraft -- --skip discovery`), the
  tests of every other crate touched, `cargo check --target x86_64-pc-windows-gnu -p scancraft
  --tests`; AGENTS.md session line; result.md; everything committed and pushed.

## Design

(to be filled in as built)

## Measurements

(to be filled in)

## Verification

(to be filled in)

## Open issues

(to be filled in)
