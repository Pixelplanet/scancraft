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

(to be filled: synthetic plus the real Revo scans)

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

(to be filled)
