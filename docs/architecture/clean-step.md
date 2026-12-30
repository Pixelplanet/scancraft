# The Clean step (2026-11-28)

Status: Plane Cut is built and reviewed (branch `agent/clean-plane`); the other proposals in §4
are not built. Numbers come from the synthetic scenes (`crates/scancraft-synth`, exact labels)
and the real Revo shell scan S3. Nothing here has been checked on screen yet.

## 1. What the Clean step is for

Clean removes what is not the part, or not a good measurement of it, **before** merging and
meshing: the table or turntable, clutter (marker blocks, cans, boards), laser strays, layers
behind the surface, misregistered overlaps. Whatever Clean leaves, the meshers have to hide with
smoothing, wide support radii and hole filling, and that is where holes close, relief flattens
and fills sit off the surface (`docs/open-issues.md` §2.5).

Rules every Clean tool should follow:

- It works on each shown pass in its own frame (the merged model too, when it is shown), never on
  hidden ones.
- It shows what it will delete before it deletes it (red over the normal colours) and says how
  much ("Deletes 12.3 k of 94 k points").
- Apply is one undoable step; Reset Cleaning goes back to the scanned or imported surface.
- What it decides is kept with the pass, so Merge, Align and Make Solid do not decide it again
  out of sight.

Today only Plane Cut and Isolate Object meet all four. Making the others meet them is the work
ranked in §4.

## 2. The tools

| Tool | What it does | Preview | Known limits |
| --- | --- | --- | --- |
| **Plane Cut** (new) | Deletes everything below a plane (up to a margin above it). The plane starts on the table found in the shown passes. Then Isolate Object runs on what stood on it. | Red tint, amber for kept points within 1 mm above the margin, exact count | §3.4 |
| **Isolate Object** | Splits the pass into object, support and other; a click picks or excludes a piece. After a Plane Cut it works on the pieces that stood on the cut table (`segment_on_table`), otherwise it searches the table itself (`segment_object`). | Green / grey / red | One shown pass at a time. Without a cut a plate lying on the table is never the object, and a 6 mm join pulls in clutter (§2.5 problem 1). |
| **AI Object** (`Tool::AiSegment`; was "AI Segment") | One box round the object in a colour picture (clicks correct it): SAM 2.1 follows it through all pictures of the pass and their masks are voted onto the points; pictures it was not found in have no vote. | Red tint, counts (also of the points in no picture), beside the picture | Needs colour pictures (imported passes have none). Works on one pass at a time (the selected one). |
| **Remove Outliers** | Statistical filter, 16 neighbours, 1.2 σ (12 / 3 σ since P8). Unlike Merge's step it also takes faces scanned more sparsely than the rest (open-issues §2.11). | None | Drops 7.6-11.1 % of true part points, 85-99 % of the points on open edges and hole rims, but only 3-16 % of the strays. |
| **Crop Box** | Keeps a numeric box (project frame). | None (the box is not drawn) | Hard to use without seeing the box. |
| **Select Points** (new, 2026-12-28) | Marks points by hand — Brush (round, size on screen), Lasso (free line, closed by itself), Rectangle, Piece (a click marks the connected piece, links within 1.5 mm, without the table) — and deletes the marked points or everything else. A drag adds, Shift+drag takes away; Ctrl+drag turns the view; Grow / Shrink / Invert / Clear; Ctrl+Z takes back the last stroke. Front only (default: nothing shown lies clearly in front; takes the front surface through its layer, Depth 0.3-10 mm, default 3) or Through. Since 2026-12-29 it also repairs: **Flatten** (onto a fitted plane or cylinder, Auto suggests; a fit that does not hold is refused with numbers), **Smooth** (noise out along the normals, one strength) and **Fill Gap** (points inside the marks continuing the surroundings, remembered as filled, excluded from alignment). | Red tint through the shared preview, exact count ("Deletes 12.3 k of 94 k points"). Repair previews: marked points orange, brighter by how far they move; filled points teal. | Marks are per shown target in its own point order and go when the shown passes change. The view cache rebuilds after the camera rests (0.5 s at 2 M points, 2.5 s at 6 M); strokes wait for it. Not tried on a real scanner. |
| **Downsample** | 0.8 mm voxel average. | None | Coarser than the merge pitch (0.5 mm) and the meshers' spacing: it only flattens relief. |
| **Reset Cleaning** | Back to the scanned or imported surface; clears the pass's table cut. | – | – |

Plane Cut replaced **Remove Plane** (RANSAC, largest plane, keep what is more than 2 mm above
it, no preview). At its defaults Remove Plane deleted the whole 2 mm grille (0 of 27 446 part
points kept), 88 % of `flat_vents` pass 2 and 84 % of `plate_screws_bosses_ribs` pass 2, always
left the marker blocks (8-10 k points), and on a pass with no table cut into the part's own face
(`flat_plain` kept 3.4 %).

Not a tool, but Clean work done out of sight: the **automatic isolation** (`isolation::mask_for`,
used by `pass_input` at Align and Merge and by `solid_surfels` at Make Solid) segments every pass
again after each clean unless "whole scene" is on. For a pass cut by Plane Cut it uses the cut
table and agrees with what the user saw; for every other pass it runs `segment_object` and can
cut a clean pass (§4, P1). Merge, Reconstruct's preparation and Make Solid's preparation also
drop strays, ghost layers and covered layers on their own, each differently, and the user never
sees those decisions.

## 3. Plane Cut

### 3.1 How it is used

- **Open:** Clean stage, Filter group, Plane Cut. A job ("Finding the table") fits the table under
  all shown passes together, and under each one alone for the "different tables" warning.
- **Move:** the arrow (at the corner of the plane nearest the camera, so it is not drawn over the
  part) moves the plane along its normal; the Up and Down arrow keys move it up and down by
  0.1 mm (Shift: 1 mm), whichever side is deleted. The two rings, marked with their axis, raise
  the plane's +X and +Y edges (fields "Tilt X" and "Tilt Y"; on a wall the names follow the axes
  the edges point along). Offset, tilt and margin can be typed in the card.
- **Flip** deletes what is above the plane instead; the messages and the disabled-Apply reason
  then say "above".
- **Pick surface in the view**: the next click puts the plane on the flat spot under the cursor
  (a 0.3 mm plane fit that must pass within 2 mm of the click). It stays on until a pick works.
- **Find Table** fits the plane to the table again (offset and tilt back to 0).
- **Margin** (0.5 mm, 0-3): also deletes this much above the plane, so what stood on the table
  comes apart from it.
- **Then isolate the object** (on): Isolate Object runs right after the cut as a second undo
  step; the toast offers Choose Object for 20 s (only with the cut pass alone shown; nothing is
  undone otherwise).
- **Shown passes change while the card is open** (a pass shown, hidden or added): the table is
  looked for again on what is shown now; a plane the user placed stays where it is and the count
  and the warning are made for the new set. Apply waits for that ("Finding the table…").

### 3.2 Where the plane starts (`scancraft_fusion::find_table`)

1. The largest plane (RANSAC on a 3 mm sample). With an up hint (+Z in the project frame) planes
   facing it are preferred unless one twice as large faces elsewhere.
2. Its side: along the hint when the plane faces it, else the side with more points over the
   plane's own footprint. (Before the review it was the side with more points overall, so a
   turntable top with the desk and its own wall in view came out facing down and Apply deleted
   the part.)
3. The lowest flat surface: when a flat surface lies more than 1.5 mm below the plane, holds 15 %
   of its inliers and reaches under its middle, the plane was the top of a flat part lying on the
   table and the lower surface is taken. Not when something tall (more than 10 mm, at least 200
   points and 5 % of the plane's inliers) stands on the plane: then it is a board or a turntable
   under the object and stays.
4. Is it a table? It must hold 10 % of the sample, have 1 % of the points more than 2 mm above
   it, reach beyond what stands on it, and have at most 25 % of the points more than 2 mm below
   it. More may lie below only beside a flat plane (RMS within 1 mm under 0.3 mm), not under it
   (at most 5 % under its footprint), and at least 25 % of the points below the plane must lie
   outside its footprint: a support has its surroundings beside it. The desk round a turntable
   and the turntable's side wall are beside its top; the body below the top face of an object
   scanned without a table projects onto that face's own outline, and a bump standing on the face
   can leave far more than 15 % of the points off the plane on the kept side, so counting the
   kept side alone did not tell such a face from a table. Measured beside shares: demo project's
   block 18 % (refused), plate on a table 34 %, turntable with the desk and its wall in view 44 %
   (both kept). A curved surface's best plane is not flat and gets no such exception
   (`saddle_marker_holes` would otherwise lose 93 k of 161 k points).
5. No table: the plane starts at the grid (the lowest point, normal +Z) with a warning.
6. **Safety net** (the app, `plane_cut.rs::start`, not `find_table`): the cut is measured at the
   current margin, with the points' normals. If it would delete more than half of the shown points
   and more than 60 % of those are the scan's own body below the plane — more than 3 mm down and
   not on a surface parallel to the plane (|cos| < 0.9) — the plane is taken for the flat top of
   an object, not a table: it starts at the grid with the card saying "The cut would delete most of
   the scan: the plane starts at the grid instead". Find Table (the user's own request) skips the
   net and places the plane on the face anyway; the card's Deletes count then shows what the cut
   takes. This catches the case `find_table` still gets
   wrong: a flat top whose body widens below it puts its sides beside the face, so the beside rule
   accepts it (measured 83 % of the scan deleted, 78 % of that body; compare 0-0.2 % for the
   tables of the synthetic scenes and the real Revo scans). Points parallel to the plane below it
   are not body: that is the desk round a turntable (or a board's table), another support the cut
   may take with the turntable. Without that, a turntable with the desk all round crossed 60 %
   (60.2 % deep) and was refused; with it the same scene is 32 % body and stays a table.

### 3.3 What is kept after the cut (`segment_on_table`)

- Pieces are points linked within 1.5 mm (point to point, not grid cells, so the result does not
  depend on how the part is turned against the grid).
- A piece **stands on the table** when at least 20 points and 0.2 % of its points lie within
  1 mm above the margin. Such a piece is another object (a marker block, a can) and never joins
  the part, however close. A piece that dips to the cut at a few points only (a part resting on a
  contour, split from the rest by a scan gap) is a fragment and joins the part within 2 mm, flat
  or not. (Before the review a piece whose lowest point was within 1 mm above the margin counted
  as standing; on S3 that dropped a 133 k-point half of the shell, 43 % of the part.)
- A flat piece lying on the table (a plate) may be the object; otherwise plane-like pieces (walls,
  boards on edge) are not.
- Without a click the largest piece near the scan's centre wins (points / (1 + (d / R)^2)). The
  toast says "not sure" when it beats the next piece that did not join it by less than 1.5x.
- The cut is saved with the pass (pass frame) **only when the plane is a table**: not flipped, not
  tilted, not moved below its start, and started on a table, the lowest flat surface or a picked
  surface. Any other cut (grid start, flipped, tilted, moved down) keeps the table an earlier cut
  left, or none; isolation then searches the table as on import. (Before the review a flipped cut
  was saved as the pass's table and every later Merge, Align and Make Solid kept the whole real
  table: 53 856 table points in the reproduction.)

### 3.4 Measured

Synthetic passes as imported (`synth_plane_cut`, `E:\Claude\eval\clean-plane\synth-final\results.txt`):
part points kept (of all part points), then table and clutter points kept.

| Pass | Import isolation | Old Remove Plane + isolation | Plane Cut 0.5 mm + isolation |
| --- | --- | --- | --- |
| `perforated_grille` top | 0 of 27 446, 5 648 | 0, 4 099 | 25 844, 0 |
| `relief_fine` | 0 of 72 215, 14 434 | 0, 12 582 | 71 043, 0 |
| `plate_screws_bosses_ribs` top | 0 of 32 476, 5 719 | 0, 4 255 | 32 376, 0 |
| `flat_vents` top | everything (84 500 table) | 0, 4 765 | 46 804, 0 |
| `flat_markers` | everything (76 957 table) | 0, 4 989 | 36 008, 0 |
| `box_edges` upright | 34 999, 9 465 | 33 579, 7 474 | 34 768, 0 |
| `cylinder_r15_markers` | 21 095, 8 865 | 20 952, 7 344 | 21 034, 0 |
| `shell_on_rim` | 66 179, 10 915 | 63 756, 8 339 | 65 414, 0 |
| grille, block 1.8 mm from the plate | 27 159, 12 880 | 0, 4 099 | 25 628, 0 |

All 16 checked passes pass (part >= 98 % of what is above the margin, no clutter piece, the same
choice at 0.3 / 0.5 / 1.0 mm and with the marker block moved 4 mm either way). Make Solid (pieces /
genus, truth in brackets): `box_edges` 5 / 11 -> 1 / 0 (1 / 0), `flat_vents` 5 / 75 -> 1 / 5
(1 / 5), `perforated_grille` 1 / 0 -> 1 / 141 (1 / 141).

Real Revo inside scan S3 (`raw_preview.ply`, 642 638 points, `synth_plane_cut --real`):

| | Points kept | Of the import isolation's object |
| --- | --- | --- |
| Import isolation | 335 321 | – |
| Plane Cut before the review | 191 647 ("not sure", 1.26) | 57 % |
| Plane Cut after the review | 333 953 (sure, 14.1) | 99.6 % |

Unit tests in `segment.rs` with turntable and board scenes: a turntable top (R 60 / R 100, 30 mm
high) with the front half of the desk and of its wall in view stays facing up with and without an
up hint, and the cut keeps the object and none of the turntable; a disc (R 100, 2 / 3 / 6 / 25 mm
high) under a 40 mm box with a 20 mm ring of table is the table (before: the table below it, or
none, and the disc stayed attached to the box).

### 3.5 Known limits

- When the desk round a turntable is a larger plane than the turntable top, the plane starts on
  the desk and the turntable stays attached to the object. Pick Surface on the turntable top.
- A board or turntable is told from a flat part by what stands on it (10 mm, 5 % of its inliers).
  A plate part carrying something taller would be taken as a board and cut; the red tint shows it.
- A scan with no table whose base is a plate (`ball_r15_marker_holes`): the plate is taken as the
  table. A pass with no table at all starts at the grid and loses its lowest 0.5 mm.
- A support is told from an object's own face only by what lies below it. A scan that shows
  hardly any desk beyond the board/turntable (so under 25 % of what lies below is beside it) is
  refused as a table: the plane starts at the grid. Measured on the test turntables: a 10-15 mm
  ring of desk round a R 100 turntable is refused (beside 9-21 %), 20 mm is accepted (beside
  30 %); at 5 mm the desk, wall and turntable are under 25 % of the scan, so the general "much
  below" check does not fire and the top is accepted again. A refused support still gets a
  usable start: the grid cut deletes only the desk's own surface and the wall's bottom row (11 %
  of that scene, nothing of the part standing 30 mm higher), so nothing is lost; Find Table
  cannot find the turntable either, so Pick Surface places the plane on its top. Pinned by
  `segment.rs::a_turntable_with_only_a_10_to_15_mm_desk_ring_is_refused_the_small_desk_ring_trade_off`
  and the app test `plane_cut_on_a_turntable_with_a_thin_desk_ring_starts_at_the_grid_and_keeps_the_part`.
- A table-less object whose body widens below its flat top can pass every `find_table` check
  (its sides project beside the face, so the beside rule accepts it). The safety net of §3.2.6
  refuses the plane and starts at the grid instead; Find Table still places it on the face. A body
  whose points below its top are mostly a surface parallel to it (a stack of plates) is not
  caught: it looks like a board under another support.
- The plane's position is not on the undo stack (Find Table resets it; the fields can be typed).
- Not seen on screen: the plane, its handles, the tint, the ring labels, the drag feel.

## 4. What to build next, ranked

From the read-only audit of 2026-11-28 (`E:\Claude\eval\clean-plane\audit\`). Every proposal
uses P0's preview.

**P1. The object choice is the user's, and visible** (small, 1 day; build first). Once a tool that
decides the object (Plane Cut, Isolate Object, AI Object, Crop, a brush) has cleaned a pass, mark
it "object set by you" and skip automatic isolation for it at Align, Merge and Make Solid. Show
the automatic mask of the other passes in Clean as a red proposal ("Merge will leave these out").
Today `mask_for` cuts clean passes: on passes holding only the part it keeps 12.6 % of
`thin_fins`, 16.8 % of `plate_screws_bosses_ribs` pass 2, 22-23 % of `ball_r15`, 42.9 % of
`grazing_cylinder_r30`, 74 % of `dome_density_steps`, 85.7 % of `dome_r60_noise_010`; it dropped
the plate under `ball_r15_marker_holes` (37 724 points) and cut the 12 mm hole round S2-M13. A
pass cut by Plane Cut is already safe (its mask uses the cut table); P1 covers the rest. Reset
Cleaning must clear the flag; older projects keep today's behaviour.

**P0. One removal preview for every Clean tool** (medium, 2-3 days; build with P1). A shared
proposal (target, one bit per point, label) tinted red through the GPU tint Plane Cut added,
recomputed in the background when a setting changes, applied through `apply_cleaned`. Remove
Outliers, Crop and Downsample apply blind today; Isolate Object should show everything that goes
in red too. With several passes shown, show the total.

**P4. Remove Strays per pass** (small-medium, 2 days with P0). Make Solid's `drop_behind_strays`
(made public) on each shown pass's own points, with the preview; on by default for laser-line
passes. Per pass it finds 2 582 of 2 735 strays (94 %) on `flat_laser_strays` for 306 part points
(0.8 %) and 1 238 of 1 563 (79 %) on `shell_two_pass` pass 2 for 1 468 part points (1.5 %), where
Reconstruct, which works on the merged model, keeps 96 %. Removing them in Clean would let
Reconstruct's "Suppress scan artefacts" default to off (and lose its relief cost on thin walls)
and stop Make Solid measuring strays as the wall (on the 4 mm plate its thickness map is built
from strays, 0.89 mm). Check the 1.5 % on the shell before shipping (bosses, pilot walls, the
second face of thin walls are the suspects).

**P8. Fix the existing tools** (small, 1 day). Remove Outliers at the merge's 12 / 3 σ (or
`drop_isolated`) with a preview; move Downsample out of Clean or warn that it is coarser than the
merge pitch; draw the Crop box with handles and the outside in red.

**P5. Check Overlap before Merge** (medium, 2 days, plus 1-2 for the refine; Align stage, where
"Deviation" is a disabled placeholder). A colour map per pass of its signed offset from the other
passes' sheets (same-facing neighbours within 1 mm), and per pair the median offset and a plane fit
of the offset. It measures the synthetic faults well: `flat_two_pass_offset` -0.126 mm
(Reconstruct keeps -0.12 of it), `flat_two_pass_tilt` 0.240° (truth 0.25°, 0.335 mm over 80 mm). Fixes: shift a pass along its normals, refine on the overlap only (tilt), or use the
better pass where both cover (`drop_covered_layers` / `drop_rough_layers` as a proposal). Group
faces by facing first: on the shell one fit gives -0.067 for -0.075 outside / -0.142 inside.

**P3. Marker Sites per pass** (large, 4-6 days, mostly UI). List the listed and detected stickers
per pass, draw cut, halo and fill, choose Fill / Keep / Leave Open per site, Add Site by click,
turn listed markers with no surface into "cut-outs to fill" (Reconstruct leaves all 45 Fused
cut-outs open). Whether a per-pass fill closes the empty halos better than Reconstruct (17 of 21
left 29 % open in the median) needs a test.

**P6. Brush and lasso** — **done 2026-12-28 as Select Points** (branch `agent/j-20261227-220039-4565`, [report](../reports/2026-12-28-select-points.md)): Brush / Lasso / Rectangle / Piece, a drag adds and Shift+drag takes away, Front only (a shared depth-buffer front test over all shown targets, discs grown from the local spacing so the back does not shine through the sampling gaps, also zoomed in far) or Through, Grow / Shrink / Invert / Clear, Ctrl+Z for the last stroke, Apply as one undo step through the shared removal preview. "Everything else" sets `PassMeta::object_set`; deleting marked specks does not. Extended 2026-12-29 (branch `agent/j-20261229-223939-fded`, [report](../reports/2026-12-29-repair-points.md)): Flatten / Smooth / Fill Gap as actions of the same tool, each a preview then one undo step; filled points carry confidence 0.0, survive save/open/undo and are dropped from the alignment input. Open: not tried on a real scanner; the view-cache rebuild pause on very large passes; Piece's table exclusion.

**P7. Point quality map** (medium): observation count (needs the PLY `quality` kept on import
instead of `FIXED_OBSERVATIONS = 2`), "seen through" by a later view, best viewing angle, normal
disagreement. A single measure is weak: count <= 1 catches every synthetic stray but also 20-32 %
of part points.

Order: **P1 -> P0 -> P4 -> P8 -> P5 -> P3 -> P7** (P6 is done, see above).

What Clean cannot fix: holes and slots narrowing in the meshers (Reconstruct closes 93 of 99
holes of 1.5 mm even with label isolation), relief flattening (19-41 % kept), capped boss pilots,
edge rounding. Whether clean input lets the meshers run with a smaller support radius is untested;
the cheap check is `synth_eval --truth-isolation` with the strays also dropped by label and the
pass faults removed, at `--detail 2.35` and lower.
