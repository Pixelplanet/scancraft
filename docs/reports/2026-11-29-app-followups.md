# App follow-ups after the overnight jobs (2026-11-29, branch `agent/j-20261129-092924-81a7`)

Scope: `apps/**` and `crates/scancraft-render/**` only. Four tasks, one commit each, in this order.
No display and no GPU in the sandbox: nothing below was looked at on screen; the `--auto` lines at
the end are for the screenshot check on Windows.

## 1. Marker rule (`app_project.rs::markers_on_surface`)

* The body is now `scancraft_mesh::solid::marker_sites` (code from `marker-sites.md`); the signature
  is unchanged. A listed marker is a site when a point lies within 3 mm **or** it sits over a round,
  sticker-sized cut-out of the sheet (Revo's Fused export). The app-side `MARKER_ON_SURFACE_MM` and
  `MIN_STICKER_RADIUS_MM` are gone (same values live in `scancraft_mesh::solid::sites`).
* Callers: `placed_markers` (Make Solid's inputs through `solid_points`, Reconstruct's listed markers
  through `listed_markers`) and `marker_use` (the interface's count, on the scan and on the object)
  all call `markers_on_surface`, so all three get the new rule; no other call sites exist.
* Tests: `markers_on_surface_matches_a_brute_force_search` still checks the plain case against the
  brute-force 3 mm oracle (it passes unchanged: on a dense sheet the new rule agrees with it). New
  `markers_on_surface_accepts_a_sticker_sized_cutout_and_rejects_other_holes`: a 5.5 mm hole in a
  plate (nothing within 3 mm, so the old rule gives `None` by construction) is a site with the plate
  normal; a 9 mm hole, a 1 mm marker and an empty cloud are not.
* Not changed: `marker_use`'s cache key hashes centre and normal but not the radius (a radius edit
  would not refresh the count; markers are not edited in the app today).

## 2. Removal preview visible through the surface (`scancraft-render`)

* New second pass for marked points (`vs_points_marked` in `scene.wgsl`, `marked_pipeline`): drawn
  after the normal points of every non-overlay layer when `SceneFrame::removal_colour` is set,
  1.5 x the point size + 1 px, opaque, in the removal colour, **pulled 3 mm towards the eye**
  (`SceneFrame::removal_see_through_mm`, default `REMOVAL_SEE_THROUGH_MM`), depth-tested but not
  written. Remove Strays marks points 0.4-1.6 mm behind the surface, so they now show as red dots on
  top. A bounded lift instead of "no depth test" on purpose: Isolate Object marks the table and
  everything but the object; without a depth test the table behind the part would be painted over
  the part. With the 3 mm lift only marked points within 3 mm behind the visible surface show.
* Unmarked points collapse to nothing in the vertex stage (all six corners at one clip position
  outside the view), so the normal pass and its colours are untouched. Cost: when a removal preview is
  shown, the marks pass issues one more instanced draw per layer (vertex work only for unmarked points);
  no CPU copies, no extra buffers. Plane Cut's uniform tint is unchanged (it tints a half-space of the
  points that are visible anyway; its marks pass is not drawn without `removal_colour`).
* Uniform building moved into `frame_uniforms` so it can be tested. Tests: the shader still validates
  (naga); the marks entry point exists and reads the switch, mark, lift and colour while the plain
  points shader does not read the lift; the lift / switch reach the uniforms (clamped at 0).
* **Not verified on a GPU**: only parse/validation and uniform tests exist (no adapter here).

## 3. Plane Cut toast (`ui_viewport.rs::toast`, `app.rs`)

* Layout: message on top (wraps at 520 pt), the buttons in a row below, right-aligned
  (Choose Object, Undo, close). The toast is as wide as the longer of the message and the button row
  (button widths measured the way `kit::button` sizes them), so the buttons never share a row with
  the message and cannot overlap at any length. The old row (`horizontal` with a wrapped label and
  `set_max_width`) made the label take the whole 520 pt and put the buttons past it.
* Undo: the click now goes through `ScanCraftApp::undo_from_toast`; `restore()` (every history move:
  the toast's Undo, Ctrl+Z, the History timeline) drops the toast, its choice and its note, because
  they describe the state that was left. I could not reproduce "toast stays after Undo" without a window:
  the old UI code did clear it after the click, so the likely causes are the overlapping widgets (the
  kit button id includes its rectangle, so a shifting toast loses the click) and Ctrl+Z / the timeline,
  which never closed it. Both are covered, but the original symptom is unconfirmed.
* Undo takes back only the last step: after Plane Cut + Isolate Object that is "Isolate Object"; the
  cut stays (the status line says "Undid Isolate Object").
* Test: `undo_in_the_plane_cut_toast_closes_it_and_takes_back_the_isolation_only` (via the toast and
  via plain `undo()`); the first variant does not compile on the old code (no `undo_from_toast`) and the plain-`undo()` variant would fail there (nothing closed the toast); I did not run the old code.

## 4. Alignment ambiguity (`alignment.rs`, `model.rs`, `app_project.rs`, `ui_panels.rs`, `dev.rs`)

* `AlignCheck` carries `ambiguity: Option<AlignAmbiguity>` (ratio, rival alignment, agreement).
  `alignment::placements(&RobustAlignment, source points, object_only)` builds the list the preview
  steps through: the best first, then feature runs at other poses and the symmetric alternatives that
  are not Poor, best score first, at most 8, each a distinct pose (1.5 deg / 2 mm), each an
  `AlignOption { alignment, check, score_ratio, symmetry }` with its own check. `JobResult::Aligned`
  and `AlignPreview` hold them (`placements`, `shown`).
* "Runs: N of M agree" is per placement: for an alternative, N counts the feature runs within
  3 deg / 5 mm of *that* placement (the library's `agreeing` is kept for the best; report §5 of
  `align.md`), and "Both ways" uses its own closest result found the other direction.
* `checked_verdict`: an ambiguous result is at most "Uncertain", never Good (every placement
  carries the flag, also the alternatives).
* Card: a warning line "Ambiguous · another placement fits almost as well (87 %)" with a tooltip
  (what it means, the rival's distance and RMS, what decides it: markers, a table cue, Point Pairs),
  a "Placement" row ("Best of 5 placements" / "Alternative 2 of 4 · 87 %", tooltip says how it was
  found) and a "Next Placement" button (after the last the best again). The viewport preview and
  the status line follow; Accept (`accept_preview`) takes the shown one (undo label "Align <pass>").
  The pass message after Align Pass says when the result is ambiguous.
* `--auto`: `altnext`, `alt:<n>` (0 = best); `align` / `accept` work with them.
* **Align All: not possible with the public API.** `GraphEdge` / `GraphResult` carry no ambiguity or
  alternatives (`GraphEdge::new` reads `RobustAlignment` and drops them). To show it the app would
  have to run `align_robust` again per used pair (3-20 s each) or `scancraft-align` would have to keep
  `ambiguity` on `GraphEdge`; the second is the suggestion (needs a change in `scancraft-align`).
* Tests (`app.rs`): a symmetric pair (bare 100 x 80 mm plate halves, as in
  `scancraft-align/tests/symmetric_plate.rs`) gives placements whose check has the flag, distinct
  poses, per-placement `agreeing` equal to a direct count, the rival among them, never plain Good;
  `checked_verdict` unchanged for a clear result; stepping updates the preview layer, check, status and
  wraps, Accept places the pass with the shown transform and records "Align Scan 2"; point pairs have
  nothing to step through; **end to end through `align_auto`** on the two plate halves: flag, more than
  one placement, "another fits almost as well" message, step and accept.

## Measurements

Test counts are in `result.md`. Nothing here changes alignment, meshing or tracking results (the app
only reads fields the library already returned), so there are no before/after quality numbers; the
one marker-rule effect (cut-outs of Revo's Fused export now count) is measured in `marker-sites.md`
(Reconstruct sites passing 53 -> 96 of 119, those gains "only show in the app after this change").

## Local screenshot check (Windows; `<synth>` = the `synth_scenes` output)

1. Marker rule: cut-outs now count as listed markers (the Make Solid card's marker count and the sites
   in the solid):
   `scancraft --new-instance --auto "import:<synth>/flat_marker_holes/pass-1/flat_marker_holes-pass-1.ply,wait:30,stage:mesh,tool:makesolid,shot:markers-before-apply.png,apply,wait:60,shot:solid.png,quit"`
   (before this branch the count in the card ignores the 8 cut-outs).
2. Removal preview hidden strays: `scancraft --new-instance --auto "import:<scan with laser strays>,wait:30,stage:clean,strays,wait:60,shot:strays.png,quit"`
   (red dots visible on the surface; before they were hidden behind it).
3. Plane Cut toast: `scancraft --new-instance --auto "import:<synth>/plate_screws_bosses_ribs/pass-1/plate_screws_bosses_ribs-pass-1.ply,wait:30,stage:clean,removeplane,wait:60,shot:toast.png,undo,wait:10,shot:after-undo.png,quit"`
   (message on top, three buttons below, none overlapping; after `undo` no toast. Use a narrow
   window with `size:700,500` before the shot to see the wrapping.)
4. Alignment ambiguity: `scancraft --new-instance --auto "import:<synth>/flat_two_pass_offset/pass-1/flat_two_pass_offset-pass-1.ply,import:<synth>/flat_two_pass_offset/pass-2/flat_two_pass_offset-pass-2.ply,wait:30,stage:align,align,wait:30,shot:best.png,altnext,wait:10,shot:alt1.png,altnext,wait:10,shot:alt2.png,accept,wait:10,shot:accepted.png,quit"`
   `flat_two_pass_offset` is *clear* in the library's table (no warning expected there, one placement
   offered unless the search finds others). The scenes it flags as ambiguous are `box_edges`,
   `flat_vents`, `plate_screws_bosses_ribs` and `perforated_grille` (`align.md` §3): use their
   `pass-1` / `pass-2` files in the same line to see the warning, the Placement row and Next
   Placement. If `align` aligns the wrong pass, add `select:2` before it.

## Open

* Align All shows no ambiguity (see 4). Suggested: `GraphEdge` keeps `ambiguity` in `scancraft-align`.
* The marks pass cost doubles the vertex work of marked clouds during a removal preview (millions of
  points: untested on a real GPU); if it shows up, a per-layer "has marks" flag would skip layers
  without any.
* The lift of 3 mm is a constant; strays further behind the surface than that stay hidden.

## Review fixes

1. Isolate Object's red table bled through thin parts - confirmed (plate 4 mm: ribs and relief were buried under a solid red slab). The see-through lift is now off by default (`SceneFrame::removal_see_through_mm = 0`, marks pass skipped) and only Remove Strays asks for it (2 mm, `REMOVAL_SEE_THROUGH_MM`). Isolate Object, auto-isolation, Crop, Downsample and Outliers draw the plain tint with normal depth (Outliers decided: its points are isolated, not hidden behind a surface).
2. An alternative placement could show Good - confirmed. `alignment::placement_verdict(quality, check, index)` caps index > 0 at Fair; used by the card and the status line, which now says "an alternative, not a confident result".
3. Shader tests - confirmed weak. Added a CPU mirror of the marked-vertex lift (lifted depth nearer than plain) and `marks_pass_wanted` tests for the switch. Also fixed the existing shader-source test failing on CRLF checkouts.
4. Nits: (a) layers without marked points are skipped in the marks pass (`PointSlot::has_marks`, set on upload); (b) `toast_button_width` removed, `kit::button_width` is shared; (c) `marker_use` key includes `radius_mm`.
5. Screenshot nits: (a) the cause was `kit::button` sizing its face with `button_padding` (4 px) while painting into a `space_8` inset, so every kit button was 8 px too narrow; fixed in `button_width`. (b) One scheme: "Placement 2 of 8 . 75 %" / "1 of 8 . best" in card and status. (c) A placement from the symmetry search shows "Found by: Symmetry search" with a tooltip instead of "Runs 0 of 6 agree".

